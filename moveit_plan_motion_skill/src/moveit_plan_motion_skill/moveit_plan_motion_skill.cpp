// Copyright 2026 Intrinsic Innovation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "moveit_plan_motion_skill.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>

#include "absl/log/log.h"
#include "absl/status/status.h"
#include "absl/strings/str_cat.h"
#include "absl/time/clock.h"
#include "geometry_msgs/msg/pose.hpp"
#include "intrinsic/math/pose3.h"
#include "intrinsic/math/proto_conversion.h"
#include "intrinsic/util/status/status_builder.h"
#include "intrinsic/util/status/status_macros.h"
#include "intrinsic/world/objects/frame.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_ids.h"
#include "intrinsic/world/objects/transform_node.h"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace ai::intrinsic::skills::moveit {

namespace {

using PlanMotionAction = moveit_planning_interfaces::action::PlanMotion;
using PlanMotionClient = rclcpp_action::Client<PlanMotionAction>;
using MoveItErrorCodes = moveit_msgs::msg::MoveItErrorCodes;

constexpr double kDefaultTimeoutMs = 10000.0;
constexpr double kMaxTimeoutMs = 300000.0;
constexpr char kDefaultActionName[] = "motion_planning/plan_motion";

absl::Status MakeSkillError(uint32_t code, absl::StatusCode generic_code,
                            absl::string_view title,
                            absl::string_view message) {
  ::intrinsic::StatusBuilder::ExtendedStatusOptions opts;
  opts.title = std::string(title);
  opts.user_message = std::string(message);
  opts.timestamp = absl::Now();
  opts.generic_code = generic_code;
  return ::intrinsic::StatusBuilder(kSkillComponentId, code, opts);
}

geometry_msgs::msg::Pose Pose3dToRosPose(const ::intrinsic::Pose3d& pose) {
  geometry_msgs::msg::Pose out;
  out.position.x = pose.translation().x();
  out.position.y = pose.translation().y();
  out.position.z = pose.translation().z();
  out.orientation.x = pose.quaternion().x();
  out.orientation.y = pose.quaternion().y();
  out.orientation.z = pose.quaternion().z();
  out.orientation.w = pose.quaternion().w();
  return out;
}

std::string ExtractObjectRefName(
    const intrinsic_proto::world::ObjectReference& ref) {
  if (ref.has_by_name() && !ref.by_name().object_name().empty()) {
    return ref.by_name().object_name();
  }
  return ref.id();
}

absl::StatusOr<std::string> ExtractObjectOrEntityName(
    const intrinsic_proto::world::ObjectOrEntityReference& ref) {
  if (ref.has_object()) {
    return ExtractObjectRefName(ref.object());
  }
  if (ref.has_object_with_filter()) {
    return ExtractObjectRefName(ref.object_with_filter().reference());
  }
  if (ref.has_entity()) {
    return ref.entity().id();
  }
  return absl::InvalidArgumentError(
      "CollisionRule contains an empty ObjectOrEntityReference.");
}

void TryCancelGoal(const PlanMotionClient::SharedPtr& client,
                   const PlanMotionClient::GoalHandle::SharedPtr& handle,
                   absl::string_view context_label) {
  if (!client || !handle) {
    return;
  }
  try {
    client->async_cancel_goal(handle);
  } catch (const std::exception& e) {
    LOG(WARNING) << context_label << " async_cancel_goal ignored: " << e.what();
  }
}

absl::Status WaitForActionServer(
    const PlanMotionClient::SharedPtr& client, const std::string& action_name,
    std::chrono::milliseconds plan_budget,
    ::intrinsic::skills::SkillCanceller& canceller) {
  const auto connect_deadline =
      std::chrono::steady_clock::now() +
      std::min(plan_budget, std::chrono::milliseconds(5000));
  while (!client->action_server_is_ready()) {
    if (canceller.cancelled()) {
      return absl::CancelledError("MoveIt motion planning canceled.");
    }
    if (std::chrono::steady_clock::now() >= connect_deadline) {
      return MakeSkillError(
          kServiceUnavailableErrorCode, absl::StatusCode::kUnavailable,
          "MoveIt Planning Service Unavailable",
          absl::StrCat("Action server not reachable: ", action_name));
    }
    client->wait_for_action_server(std::chrono::milliseconds(50));
  }
  return absl::OkStatus();
}

absl::StatusOr<PlanMotionClient::GoalHandle::SharedPtr> WaitForGoalHandle(
    const PlanMotionClient::SharedPtr& client, const std::string& action_name,
    const PlanMotionAction::Goal& goal,
    ::intrinsic::skills::SkillCanceller& canceller) {
  struct EarlyCancelState {
    std::mutex mutex;
    bool canceled = false;
    PlanMotionClient::GoalHandle::SharedPtr handle;
  };
  auto cancel_state = std::make_shared<EarlyCancelState>();
  PlanMotionClient::SendGoalOptions send_options;
  send_options.goal_response_callback =
      [client, cancel_state](
          const PlanMotionClient::GoalHandle::SharedPtr& accepted_handle) {
        bool should_cancel = false;
        {
          std::lock_guard<std::mutex> lock(cancel_state->mutex);
          cancel_state->handle = accepted_handle;
          should_cancel = cancel_state->canceled;
        }
        if (should_cancel) {
          TryCancelGoal(client, accepted_handle, "Early");
        }
      };

  auto trigger_early_cancel = [&]() {
    PlanMotionClient::GoalHandle::SharedPtr handle_to_cancel;
    {
      std::lock_guard<std::mutex> lock(cancel_state->mutex);
      cancel_state->canceled = true;
      handle_to_cancel = cancel_state->handle;
    }
    TryCancelGoal(client, handle_to_cancel, "Early");
  };

  auto goal_future = client->async_send_goal(goal, send_options);
  const auto send_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (goal_future.wait_for(std::chrono::milliseconds(20)) !=
         std::future_status::ready) {
    if (canceller.cancelled()) {
      trigger_early_cancel();
      return absl::CancelledError("MoveIt motion planning canceled.");
    }
    if (std::chrono::steady_clock::now() >= send_deadline) {
      trigger_early_cancel();
      return MakeSkillError(
          kServiceUnavailableErrorCode, absl::StatusCode::kDeadlineExceeded,
          "MoveIt Planning Service Unavailable",
          absl::StrCat("Timed out sending goal to: ", action_name));
    }
  }

  PlanMotionClient::GoalHandle::SharedPtr goal_handle = goal_future.get();
  if (!goal_handle) {
    return MakeSkillError(
        kServiceUnavailableErrorCode, absl::StatusCode::kFailedPrecondition,
        "MoveIt Planning Service Unavailable",
        absl::StrCat("PlanMotion goal rejected by: ", action_name));
  }
  return goal_handle;
}

absl::StatusOr<PlanMotionAction::Result::SharedPtr> WaitForResult(
    const PlanMotionClient::SharedPtr& client, const std::string& action_name,
    const PlanMotionClient::GoalHandle::SharedPtr& goal_handle,
    std::chrono::milliseconds plan_budget,
    ::intrinsic::skills::SkillCanceller& canceller) {
  auto result_future = client->async_get_result(goal_handle);
  const auto result_deadline =
      std::chrono::steady_clock::now() + plan_budget + std::chrono::seconds(5);
  while (result_future.wait_for(std::chrono::milliseconds(20)) !=
         std::future_status::ready) {
    if (canceller.cancelled()) {
      TryCancelGoal(client, goal_handle, "Cancel");
      return absl::CancelledError("MoveIt motion planning canceled.");
    }
    if (std::chrono::steady_clock::now() >= result_deadline) {
      TryCancelGoal(client, goal_handle, "Timeout");
      return MakeSkillError(
          kPlanningErrorCode, absl::StatusCode::kDeadlineExceeded,
          "Generic Motion Planning Error",
          absl::StrCat("Timed out waiting for PlanMotion result from: ",
                       action_name));
    }
  }

  const PlanMotionClient::WrappedResult wrapped = result_future.get();
  if (wrapped.code == rclcpp_action::ResultCode::CANCELED) {
    return absl::CancelledError("MoveIt motion planning canceled.");
  }
  if (!wrapped.result) {
    return MakeSkillError(kPlanningErrorCode, absl::StatusCode::kInternal,
                          "Generic Motion Planning Error",
                          "PlanMotion returned an empty result.");
  }
  return wrapped.result;
}

// Process-wide ROS 2 runtime shared across stateless Skill instances.
class RosActionRuntime {
 public:
  static RosActionRuntime& Instance() {
    static RosActionRuntime* runtime = new RosActionRuntime();
    return *runtime;
  }

  PlanMotionClient::SharedPtr GetClient(const std::string& action_name) {
    std::lock_guard<std::mutex> lock(mutex_);
    EnsureInitializedLocked();
    if (auto it = clients_.find(action_name); it != clients_.end()) {
      return it->second;
    }
    auto client =
        rclcpp_action::create_client<PlanMotionAction>(node_, action_name);
    clients_.emplace(action_name, client);
    return client;
  }

  absl::StatusOr<PlanMotionAction::Result::SharedPtr> SendGoalAndWait(
      const std::string& action_name, const PlanMotionAction::Goal& goal,
      double timeout_ms, ::intrinsic::skills::SkillCanceller& canceller) {
    PlanMotionClient::SharedPtr client = GetClient(action_name);
    const double bounded_ms = (std::isfinite(timeout_ms) && timeout_ms > 0.0)
                                  ? std::min(timeout_ms, kMaxTimeoutMs)
                                  : kDefaultTimeoutMs;
    const std::chrono::milliseconds plan_budget(
        std::max<int64_t>(1, static_cast<int64_t>(std::ceil(bounded_ms))));

    INTR_RETURN_IF_ERROR(
        WaitForActionServer(client, action_name, plan_budget, canceller));
    INTR_ASSIGN_OR_RETURN(
        const PlanMotionClient::GoalHandle::SharedPtr goal_handle,
        WaitForGoalHandle(client, action_name, goal, canceller));
    return WaitForResult(client, action_name, goal_handle, plan_budget,
                         canceller);
  }

 private:
  RosActionRuntime() = default;

  void EnsureInitializedLocked() {
    if (node_) {
      return;
    }
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("moveit_plan_motion_skill_client");
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([exec = executor_]() { exec->spin(); });
    spin_thread_.detach();
  }

  std::mutex mutex_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::unordered_map<std::string, PlanMotionClient::SharedPtr> clients_;
};

uint8_t MapMotionType(MoveItPlanMotionParams::MotionType motion_type) {
  switch (motion_type) {
    case MoveItPlanMotionParams::LINEAR:
      return PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    case MoveItPlanMotionParams::JOINT:
      return PlanMotionAction::Goal::MOTION_TYPE_JOINT;
    case MoveItPlanMotionParams::ANY:
    default:
      return PlanMotionAction::Goal::MOTION_TYPE_ANY;
  }
}

PlanMotionAction::Goal BuildGoalDefaults(const MoveItPlanMotionParams& params,
                                         absl::string_view world_id,
                                         double& out_timeout_ms) {
  PlanMotionAction::Goal goal;
  goal.world_id = std::string(world_id);
  goal.robot_object_name = ExtractObjectRefName(params.robot());
  if (goal.robot_object_name.empty()) {
    goal.robot_object_name = "ur_module";
  }
  goal.group_name = (params.has_group_name() && !params.group_name().empty())
                        ? params.group_name()
                        : "ur_manipulator";
  goal.tool_frame = (params.has_tool_frame() && !params.tool_frame().empty())
                        ? params.tool_frame()
                        : "hande_tcp";
  goal.tool_frame_offset.orientation.w = 1.0;

  out_timeout_ms =
      (params.has_timeout_ms() && std::isfinite(params.timeout_ms()) &&
       params.timeout_ms() > 0.0)
          ? std::min(params.timeout_ms(), kMaxTimeoutMs)
          : kDefaultTimeoutMs;
  goal.timeout_sec = out_timeout_ms / 1000.0;
  if (params.has_planning_pipeline()) {
    goal.planning_pipeline = params.planning_pipeline();
  }
  if (params.has_planner_id()) {
    goal.planner_id = params.planner_id();
  }
  if (params.has_num_planning_attempts() &&
      params.num_planning_attempts() > 0) {
    goal.num_planning_attempts = params.num_planning_attempts();
  }
  goal.motion_type = MapMotionType(params.motion_type());
  return goal;
}

absl::Status ResolveMovingFrame(
    const intrinsic_proto::world::TransformNodeReference& moving_ref,
    const ::intrinsic::world::KinematicObject& robot_ko,
    ::intrinsic::world::ObjectWorldClient& object_world,
    PlanMotionAction::Goal& goal) {
  if (moving_ref.transform_node_reference_case() ==
      intrinsic_proto::world::TransformNodeReference::
          TRANSFORM_NODE_REFERENCE_NOT_SET) {
    return absl::OkStatus();
  }
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::world::Frame flange_frame,
                        robot_ko.GetSingleIsoFlangeFrame());
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::world::TransformNode moving_node,
                        object_world.GetTransformNode(moving_ref));
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::Pose3d flange_t_moving,
                        object_world.GetTransform(flange_frame, moving_node));
  goal.tool_frame = "flange";
  goal.tool_frame_offset = Pose3dToRosPose(flange_t_moving);
  return absl::OkStatus();
}

absl::Status ResolveCartesianGoal(
    const CartesianPoseTarget& cart,
    const ::intrinsic::world::KinematicObject& robot_ko,
    ::intrinsic::world::ObjectWorldClient& object_world,
    PlanMotionAction::Goal& goal) {
  goal.target_type = PlanMotionAction::Goal::TARGET_TYPE_CARTESIAN_POSE;
  INTR_RETURN_IF_ERROR(
      ResolveMovingFrame(cart.moving_frame(), robot_ko, object_world, goal));
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::world::TransformNode target_node,
                        object_world.GetTransformNode(cart.target_frame()));
  INTR_ASSIGN_OR_RETURN(::intrinsic::Pose3d root_t_target,
                        object_world.GetTransform(target_node));
  if (cart.has_target_frame_offset()) {
    INTR_ASSIGN_OR_RETURN(
        const ::intrinsic::Pose3d target_t_offset,
        intrinsic_proto::FromProtoNormalized(cart.target_frame_offset()));
    root_t_target = root_t_target * target_t_offset;
  }
  goal.target_pose.header.frame_id = "world";
  goal.target_pose.pose = Pose3dToRosPose(root_t_target);
  return absl::OkStatus();
}

absl::Status ResolveRelativeCartesianGoal(
    const RelativeCartesianPoseTarget& rel,
    const ::intrinsic::world::KinematicObject& robot_ko,
    ::intrinsic::world::ObjectWorldClient& object_world,
    PlanMotionAction::Goal& goal) {
  goal.target_type =
      PlanMotionAction::Goal::TARGET_TYPE_RELATIVE_CARTESIAN_POSE;
  INTR_RETURN_IF_ERROR(
      ResolveMovingFrame(rel.moving_frame(), robot_ko, object_world, goal));
  INTR_ASSIGN_OR_RETURN(
      const ::intrinsic::Pose3d rel_pose,
      intrinsic_proto::FromProtoNormalized(rel.relative_pose()));
  goal.relative_pose = Pose3dToRosPose(rel_pose);
  if (!rel.has_reference_frame()) {
    return absl::OkStatus();
  }
  const bool is_root_ref =
      rel.reference_frame().has_by_name() &&
      rel.reference_frame().by_name().has_object() &&
      rel.reference_frame().by_name().object().object_name() == "root";
  if (is_root_ref) {
    goal.relative_reference_frame = "world";
    return absl::OkStatus();
  }
  // Convert arbitrary reference_frame delta into world frame via ObjectWorld
  // so Preview works without /tf.
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::world::TransformNode ref_node,
                        object_world.GetTransformNode(rel.reference_frame()));
  INTR_ASSIGN_OR_RETURN(const ::intrinsic::Pose3d root_t_ref,
                        object_world.GetTransform(ref_node));
  const ::intrinsic::Pose3d world_delta(
      root_t_ref.so3() * rel_pose.so3() * root_t_ref.so3().inverse(),
      root_t_ref.so3() * rel_pose.translation());
  goal.relative_reference_frame = "world";
  goal.relative_pose = Pose3dToRosPose(world_delta);
  return absl::OkStatus();
}

absl::Status ResolveTargetIntoGoal(
    const MoveItPlanMotionParams& params,
    const ::intrinsic::world::KinematicObject& robot_ko,
    ::intrinsic::world::ObjectWorldClient& object_world,
    PlanMotionAction::Goal& goal) {
  switch (params.target_case()) {
    case MoveItPlanMotionParams::kJointPosition:
      goal.target_type = PlanMotionAction::Goal::TARGET_TYPE_JOINT;
      goal.goal_joint_positions.assign(params.joint_position().joints().begin(),
                                       params.joint_position().joints().end());
      if (goal.goal_joint_positions.empty()) {
        return absl::InvalidArgumentError(
            "joint_position target must not be empty.");
      }
      return absl::OkStatus();
    case MoveItPlanMotionParams::kCartesianPose:
      return ResolveCartesianGoal(params.cartesian_pose(), robot_ko,
                                  object_world, goal);
    case MoveItPlanMotionParams::kRelativeCartesianPose:
      return ResolveRelativeCartesianGoal(params.relative_cartesian_pose(),
                                          robot_ko, object_world, goal);
    case MoveItPlanMotionParams::TARGET_NOT_SET:
    default:
      return absl::InvalidArgumentError(
          "MoveItPlanMotionParams must specify a target.");
  }
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>> BuildValidatedResult(
    const PlanMotionAction::Result& action_result, bool is_linear) {
  INTR_RETURN_IF_ERROR(MoveItErrorCodeToStatus(
      action_result.error_code.val, action_result.error_message, is_linear));
  INTR_ASSIGN_OR_RETURN(std::unique_ptr<MoveItPlanMotionResult> skill_result,
                        BuildSkillResult(action_result));
  return skill_result;
}

}  // namespace

absl::Status PopulateCollisionSettings(
    const intrinsic_proto::world::CollisionSettings& settings,
    PlanMotionAction::Goal& goal) {
  goal.disable_collision_checking = settings.disable_collision_checking();
  if (settings.has_minimum_margin()) {
    return absl::UnimplementedError(
        "Custom CollisionSettings.minimum_margin is not supported by MoveIt.");
  }
  for (const auto& rule : settings.collision_rules()) {
    if (!rule.has_collision_action()) {
      continue;
    }
    if (rule.collision_action().has_margin()) {
      return absl::UnimplementedError(
          "Custom pairwise collision margins are not supported by MoveIt.");
    }
    if (!rule.collision_action().is_excluded()) {
      return absl::UnimplementedError(
          "Non-exclusion CollisionAction rules are not supported by MoveIt.");
    }
    for (const auto& lhs : rule.left()) {
      INTR_ASSIGN_OR_RETURN(std::string a, ExtractObjectOrEntityName(lhs));
      for (const auto& rhs : rule.right()) {
        INTR_ASSIGN_OR_RETURN(std::string b, ExtractObjectOrEntityName(rhs));
        moveit_planning_interfaces::msg::CollisionExclusionPair pair;
        pair.object_a = a;
        pair.object_b = b;
        goal.excluded_collision_pairs.push_back(std::move(pair));
      }
    }
  }
  return absl::OkStatus();
}

absl::Status MoveItErrorCodeToStatus(int32_t moveit_error_code,
                                     absl::string_view error_message,
                                     bool is_linear_motion) {
  const std::string detail =
      error_message.empty()
          ? absl::StrCat("MoveIt error code: ", moveit_error_code)
          : std::string(error_message);
  switch (moveit_error_code) {
    case MoveItErrorCodes::SUCCESS:
      return absl::OkStatus();
    case MoveItErrorCodes::PREEMPTED:
      return absl::CancelledError(detail);
    case MoveItErrorCodes::START_STATE_IN_COLLISION:
    case MoveItErrorCodes::GOAL_IN_COLLISION:
    case MoveItErrorCodes::INVALID_MOTION_PLAN:
      return MakeSkillError(kCollisionErrorCode,
                            absl::StatusCode::kFailedPrecondition,
                            "Collision Error", detail);
    case MoveItErrorCodes::NO_IK_SOLUTION:
      return MakeSkillError(kIkErrorCode, absl::StatusCode::kNotFound,
                            "Inverse Kinematics (IK) Error", detail);
    case MoveItErrorCodes::START_STATE_INVALID:
    case MoveItErrorCodes::GOAL_STATE_INVALID:
      return MakeSkillError(kJointLimitErrorCode,
                            absl::StatusCode::kInvalidArgument,
                            "Joint Limit Error", detail);
    case MoveItErrorCodes::INVALID_GROUP_NAME:
    case MoveItErrorCodes::INVALID_LINK_NAME:
    case MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS:
    case MoveItErrorCodes::UNRECOGNIZED_GOAL_TYPE:
      return MakeSkillError(kPlanningErrorCode,
                            absl::StatusCode::kInvalidArgument,
                            "Generic Motion Planning Error", detail);
    case MoveItErrorCodes::TIMED_OUT:
      return MakeSkillError(kPlanningErrorCode,
                            absl::StatusCode::kDeadlineExceeded,
                            "Generic Motion Planning Error", detail);
    case MoveItErrorCodes::PLANNING_FAILED:
    default:
      if (is_linear_motion) {
        return MakeSkillError(kLinearCartesianErrorCode,
                              absl::StatusCode::kFailedPrecondition,
                              "Linear Cartesian Path Planning Error", detail);
      }
      return MakeSkillError(kPlanningErrorCode, absl::StatusCode::kInternal,
                            "Generic Motion Planning Error", detail);
  }
}

absl::StatusOr<std::unique_ptr<MoveItPlanMotionResult>> BuildSkillResult(
    const PlanMotionAction::Result& action_result) {
  const auto& traj = action_result.trajectory;
  if (traj.joint_names.empty()) {
    return MakeSkillError(kPlanningErrorCode, absl::StatusCode::kInternal,
                          "Generic Motion Planning Error",
                          "MoveIt returned empty joint_names.");
  }
  if (traj.points.empty()) {
    return MakeSkillError(kPlanningErrorCode, absl::StatusCode::kInternal,
                          "Generic Motion Planning Error",
                          "MoveIt returned an empty waypoint sequence.");
  }
  const std::size_t dof = traj.joint_names.size();
  auto out = std::make_unique<MoveItPlanMotionResult>();
  out->set_planning_time_sec(action_result.planning_time_sec);
  for (const auto& name : traj.joint_names) {
    out->add_joint_names(name);
  }
  // Only positions are copied; JointTrajectory timing fields are not used.
  for (std::size_t i = 0; i < traj.points.size(); ++i) {
    const auto& pt = traj.points[i];
    if (pt.positions.size() != dof) {
      return MakeSkillError(
          kPlanningErrorCode, absl::StatusCode::kInternal,
          "Generic Motion Planning Error",
          absl::StrCat("MoveIt waypoint ", i, " has ", pt.positions.size(),
                       " positions, expected ", dof, " (joint_names size)."));
    }
    auto* joint_vec = out->mutable_path()->add_waypoints();
    for (double pos : pt.positions) {
      joint_vec->add_joints(pos);
    }
  }
  return out;
}

std::unique_ptr<::intrinsic::skills::SkillInterface>
MoveItPlanMotionSkill::CreateSkill() {
  return std::make_unique<MoveItPlanMotionSkill>();
}

absl::StatusOr<intrinsic_proto::skills::Footprint>
MoveItPlanMotionSkill::GetFootprint(
    const ::intrinsic::skills::GetFootprintRequest& /*request*/,
    ::intrinsic::skills::GetFootprintContext& /*context*/) const {
  intrinsic_proto::skills::Footprint footprint;
  footprint.set_lock_the_universe(false);
  return footprint;
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>>
MoveItPlanMotionSkill::Preview(
    const ::intrinsic::skills::PreviewRequest& request,
    ::intrinsic::skills::PreviewContext& context) {
  INTR_ASSIGN_OR_RETURN(auto params, request.params<MoveItPlanMotionParams>());
  return PlanImpl(params, context.object_world(), context.canceller());
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>>
MoveItPlanMotionSkill::Execute(
    const ::intrinsic::skills::ExecuteRequest& request,
    ::intrinsic::skills::ExecuteContext& context) {
  INTR_ASSIGN_OR_RETURN(auto params, request.params<MoveItPlanMotionParams>());
  return PlanImpl(params, context.object_world(), context.canceller());
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>>
MoveItPlanMotionSkill::PlanImpl(
    const MoveItPlanMotionParams& params,
    ::intrinsic::world::ObjectWorldClient& object_world,
    ::intrinsic::skills::SkillCanceller& canceller) {
  canceller.Ready();
  if (canceller.cancelled()) {
    return absl::CancelledError("MoveIt motion planning canceled.");
  }

  double timeout_ms = kDefaultTimeoutMs;
  PlanMotionAction::Goal goal =
      BuildGoalDefaults(params, object_world.GetWorldID(), timeout_ms);

  INTR_ASSIGN_OR_RETURN(const ::intrinsic::world::KinematicObject robot_ko,
                        object_world.GetKinematicObject(params.robot()));
  // Always resolve the canonical ObjectWorld name (handles ObjectReference.id).
  if (!robot_ko.Name().empty()) {
    goal.robot_object_name = robot_ko.Name().value();
  }

  if (params.has_start_joint_positions() &&
      params.start_joint_positions().joints_size() > 0) {
    goal.start_joint_positions.assign(
        params.start_joint_positions().joints().begin(),
        params.start_joint_positions().joints().end());
  } else {
    const ::intrinsic::eigenmath::VectorXd world_q = robot_ko.JointPositions();
    goal.start_joint_positions.assign(world_q.data(),
                                      world_q.data() + world_q.size());
  }

  if (params.has_collision_settings()) {
    INTR_RETURN_IF_ERROR(
        PopulateCollisionSettings(params.collision_settings(), goal));
  }
  INTR_RETURN_IF_ERROR(
      ResolveTargetIntoGoal(params, robot_ko, object_world, goal));

  const std::string action_name =
      (params.has_action_name() && !params.action_name().empty())
          ? params.action_name()
          : kDefaultActionName;
  INTR_ASSIGN_OR_RETURN(const PlanMotionAction::Result::SharedPtr action_result,
                        RosActionRuntime::Instance().SendGoalAndWait(
                            action_name, goal, timeout_ms, canceller));
  const bool is_linear =
      goal.motion_type == PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
  return BuildValidatedResult(*action_result, is_linear);
}

}  // namespace ai::intrinsic::skills::moveit
