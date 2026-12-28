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

#include "moveit_planning_service/motion_planning_pipeline.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <map>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/planning_interface/planning_request.hpp>
#include <moveit/planning_interface/planning_response.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/utils/moveit_error_code.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <string>
#include <thread>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <utility>
#include <vector>

#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/string_view.h"

namespace moveit_planning_service {

using ::moveit::core::JointModelGroup;
using ::moveit::core::RobotModelConstPtr;
using ::moveit::core::RobotState;
using ::moveit_msgs::msg::DisplayTrajectory;
using ::trajectory_msgs::msg::JointTrajectory;
using ::trajectory_msgs::msg::JointTrajectoryPoint;

namespace {

using MoveItErrorCodes = moveit_msgs::msg::MoveItErrorCodes;
using PlanMotionGoal = MotionPlanningPipeline::PlanMotionAction::Goal;

// Conservative scaling keeps Pilz 0.1 s samples <= 0.02 m (LIN) and
// <= 0.063 rad (PTP); timing is stripped before returning geometric waypoints.
constexpr double kPilzScalingFactor = 0.2;
// Maximum per-joint angular spacing for dense post-Pilz collision validation.
constexpr double kPilzDenseValidationStepRad = 0.02;
constexpr double kMinPlanningTimeoutSec = 0.1;
constexpr double kMaxPlanningTimeoutSec = 300.0;
constexpr double kDefaultPlanningTimeoutSec = 5.0;

// Geometric-only response adapters: omit AddTimeOptimalParameterization,
// AddRuckigTrajectorySmoothing, and DisplayMotionPath.
constexpr std::array<absl::string_view, 1> kGeometricResponseAdapters = {
    "default_planning_response_adapters/ValidateSolution",
};

constexpr std::array<absl::string_view, 4> kDefaultRequestAdapters = {
    "default_planning_request_adapters/ResolveConstraintFrames",
    "default_planning_request_adapters/ValidateWorkspaceBounds",
    "default_planning_request_adapters/CheckStartStateBounds",
    "default_planning_request_adapters/CheckStartStateCollision",
};

template <std::size_t N>
std::vector<std::string> ToStringVector(
    const std::array<absl::string_view, N>& items) {
  std::vector<std::string> out;
  out.reserve(N);
  for (absl::string_view item : items) {
    out.emplace_back(item);
  }
  return out;
}

bool IsIdentityOffset(const Eigen::Isometry3d& iso) {
  return iso.translation().norm() < 1e-6 &&
         Eigen::AngleAxisd(iso.linear()).angle() < 1e-6;
}

bool IsFinitePose(const geometry_msgs::msg::Pose& p) {
  return std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
         std::isfinite(p.position.z) && std::isfinite(p.orientation.x) &&
         std::isfinite(p.orientation.y) && std::isfinite(p.orientation.z) &&
         std::isfinite(p.orientation.w);
}

std::string FormatMoveItError(const moveit::core::MoveItErrorCode& code) {
  std::string out = moveit::core::errorCodeToString(code);
  if (!code.message.empty()) {
    absl::StrAppend(&out, " (", code.message, ")");
  }
  return out;
}

absl::StatusOr<std::vector<int>> ResolveCanonicalVariableIndices(
    const moveit::core::RobotModelConstPtr& model,
    const std::vector<std::string>& canonical_joint_names) {
  std::vector<int> var_indices;
  var_indices.reserve(canonical_joint_names.size());
  for (const std::string& joint_name : canonical_joint_names) {
    const auto* jm = model->hasJointModel(joint_name)
                         ? model->getJointModel(joint_name)
                         : nullptr;
    if (jm == nullptr || jm->getVariableCount() != 1) {
      return absl::InvalidArgumentError(absl::StrCat(
          "Canonical joint '", joint_name, "' missing or non-1-DOF in model."));
    }
    var_indices.push_back(jm->getFirstVariableIndex());
  }
  return var_indices;
}

double MaxJointPositionDiff(const std::vector<double>& a,
                            const std::vector<double>& b) {
  double max_diff = 0.0;
  for (std::size_t j = 0; j < a.size(); ++j) {
    max_diff = std::max(max_diff, std::abs(a[j] - b[j]));
  }
  return max_diff;
}

absl::StatusOr<std::vector<std::string>> ResolvePlannerPluginNames(
    const rclcpp::Node::SharedPtr& node, const std::string& pipeline_name) {
  auto planner_plugins = node->get_parameter_or<std::vector<std::string>>(
      pipeline_name + ".planning_plugins", {});
  if (!planner_plugins.empty()) {
    return planner_plugins;
  }
  if (pipeline_name == "motion_ompl" || pipeline_name == "ompl") {
    return std::vector<std::string>{"ompl_interface/OMPLPlanner"};
  }
  if (pipeline_name == "pilz_industrial_motion_planner") {
    return std::vector<std::string>{
        "pilz_industrial_motion_planner/CommandPlanner"};
  }
  return absl::InvalidArgumentError(
      absl::StrCat("Unknown planning pipeline: ", pipeline_name));
}

class ContextCancelWatcher {
 public:
  ContextCancelWatcher(const planning_interface::PlanningContextPtr& context,
                       const std::atomic<bool>& cancel_requested)
      : watcher_([this, context, &cancel_requested]() {
          WatchLoop(context, cancel_requested);
        }) {}

  ~ContextCancelWatcher() { Stop(); }

  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (finished_) {
        return;
      }
      finished_ = true;
    }
    cv_.notify_one();
    if (watcher_.joinable()) {
      watcher_.join();
    }
  }

 private:
  void WatchLoop(const planning_interface::PlanningContextPtr& context,
                 const std::atomic<bool>& cancel_requested) {
    std::unique_lock<std::mutex> lock(mu_);
    while (!finished_) {
      if (cancel_requested.load()) {
        lock.unlock();
        // Terminate only this request's PlanningContext (never process-wide
        // PlannerManager::terminate()). Repeat until solve() finishes in case
        // cancel arrived before OMPL initialized ptc_.
        context->terminate();
        lock.lock();
        if (finished_) {
          return;
        }
      }
      cv_.wait_for(lock, std::chrono::milliseconds(10),
                   [this]() { return finished_; });
    }
  }

  std::mutex mu_;
  std::condition_variable cv_;
  bool finished_ = false;
  std::thread watcher_;
};

absl::Status ApplyRequestAdapters(
    const std::string& pipeline_name,
    const std::vector<planning_interface::PlanningRequestAdapterConstPtr>&
        adapters,
    const planning_scene::PlanningSceneConstPtr& scene,
    planning_interface::MotionPlanRequest& adapted_req,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  for (const auto& adapter : adapters) {
    if (cancel_requested.load()) {
      out_moveit_code = MoveItErrorCodes::PREEMPTED;
      return absl::CancelledError("Motion planning canceled.");
    }
    const moveit::core::MoveItErrorCode status =
        adapter->adapt(scene, adapted_req);
    if (!status) {
      out_moveit_code = status.val;
      return absl::InternalError(absl::StrCat(
          "Pipeline '", pipeline_name, "' request adapter '",
          adapter->getDescription(), "' failed: ", FormatMoveItError(status)));
    }
  }
  return absl::OkStatus();
}

planning_interface::PlannerManagerPtr SelectPlannerManager(
    const std::vector<planning_interface::PlannerManagerPtr>& planners,
    const planning_interface::MotionPlanRequest& req) {
  for (const auto& planner : planners) {
    if (planner && planner->canServiceRequest(req)) {
      return planner;
    }
  }
  return nullptr;
}

absl::StatusOr<planning_interface::PlanningContextPtr> CreatePlanningContext(
    const std::string& pipeline_name,
    const planning_interface::PlannerManagerPtr& planner,
    const planning_scene::PlanningSceneConstPtr& scene,
    const planning_interface::MotionPlanRequest& req,
    int32_t& out_moveit_code) {
  moveit_msgs::msg::MoveItErrorCodes context_error;
  context_error.val = MoveItErrorCodes::SUCCESS;
  planning_interface::PlanningContextPtr context;
  try {
    context = planner->getPlanningContext(scene, req, context_error);
  } catch (const std::exception& e) {
    out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
    return absl::InternalError(
        absl::StrCat("Pipeline '", pipeline_name,
                     "' getPlanningContext threw exception: ", e.what()));
  }
  if (!context) {
    out_moveit_code = (context_error.val != MoveItErrorCodes::SUCCESS &&
                       context_error.val != MoveItErrorCodes::UNDEFINED)
                          ? context_error.val
                          : MoveItErrorCodes::PLANNING_FAILED;
    return absl::InternalError(absl::StrCat(
        "Pipeline '", pipeline_name, "' failed to create planning context: ",
        FormatMoveItError(context_error)));
  }
  return context;
}

absl::Status ApplyResponseAdapters(
    const std::string& pipeline_name,
    const std::vector<planning_interface::PlanningResponseAdapterConstPtr>&
        adapters,
    const planning_scene::PlanningSceneConstPtr& scene,
    const planning_interface::MotionPlanRequest& req,
    planning_interface::MotionPlanResponse& res,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  for (const auto& adapter : adapters) {
    if (cancel_requested.load()) {
      out_moveit_code = MoveItErrorCodes::PREEMPTED;
      return absl::CancelledError("Motion planning canceled.");
    }
    try {
      adapter->adapt(scene, req, res);
    } catch (const std::exception& e) {
      out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
      return absl::InternalError(absl::StrCat(
          "Pipeline '", pipeline_name, "' response adapter '",
          adapter->getDescription(), "' threw exception: ", e.what()));
    }
    if (res.error_code.val != MoveItErrorCodes::SUCCESS) {
      break;
    }
  }
  return absl::OkStatus();
}

absl::Status ValidateCartesianJointJumps(
    const std::vector<moveit::core::RobotStatePtr>& traj_states,
    const std::vector<int>& var_indices, double max_joint_jump_rad,
    int32_t& out_moveit_code) {
  for (std::size_t i = 0; i + 1 < traj_states.size(); ++i) {
    const double max_delta = MotionPlanningPipeline::MaxStateJointDelta(
        *traj_states[i], *traj_states[i + 1], var_indices);
    if (max_delta > max_joint_jump_rad) {
      out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
      return absl::InternalError(absl::StrFormat(
          "Cartesian path exceeded joint jump limit (%.3f rad > %.3f rad) "
          "between waypoints %zu and %zu.",
          max_delta, max_joint_jump_rad, i, i + 1));
    }
  }
  return absl::OkStatus();
}

struct PlanError {
  int32_t code = MoveItErrorCodes::SUCCESS;
  std::string message;
  bool ok() const { return code == MoveItErrorCodes::SUCCESS; }
};

PlanError ValidateAndClampStartState(
    const PlanMotionGoal& goal, planning_scene::PlanningScene& scene,
    const moveit::core::JointModelGroup* arm_jmg, const std::string& arm_group,
    const std::vector<std::string>& canonical_joint_names,
    const WorldJointPositionLimits& world_joint_limits,
    const std::function<std::string(const moveit::core::RobotState&)>&
        format_pairs) {
  if (const absl::Status world_lim_status =
          MotionPlanningPipeline::ValidateAndClampStartJointLimits(
              scene, canonical_joint_names, world_joint_limits);
      !world_lim_status.ok()) {
    return {MoveItErrorCodes::START_STATE_INVALID,
            std::string(world_lim_status.message())};
  }
  const auto& start_state = scene.getCurrentState();
  if (!start_state.satisfiesBounds(arm_jmg)) {
    return {MoveItErrorCodes::START_STATE_INVALID,
            "Start state violates joint bounds."};
  }
  if (!goal.disable_collision_checking &&
      scene.isStateColliding(start_state, arm_group)) {
    const std::string pairs = format_pairs(start_state);
    return {MoveItErrorCodes::START_STATE_IN_COLLISION,
            pairs.empty()
                ? "Start state is in collision."
                : absl::StrCat("Start state is in collision: ", pairs)};
  }
  return {};
}

planning_interface::MotionPlanRequest BuildBaseMotionPlanRequest(
    const PlanMotionGoal& goal, const std::string& arm_group,
    const moveit::core::RobotState& start_state) {
  planning_interface::MotionPlanRequest req;
  req.group_name = arm_group;
  req.allowed_planning_time =
      (std::isfinite(goal.timeout_sec) && goal.timeout_sec > 0.0)
          ? std::clamp(goal.timeout_sec, kMinPlanningTimeoutSec,
                       kMaxPlanningTimeoutSec)
          : kDefaultPlanningTimeoutSec;
  req.num_planning_attempts =
      goal.num_planning_attempts > 0 ? goal.num_planning_attempts : 1;
  req.max_velocity_scaling_factor = 1.0;
  req.max_acceleration_scaling_factor = 1.0;
  moveit::core::robotStateToRobotStateMsg(start_state, req.start_state,
                                          /*copy_attached_bodies=*/true);
  return req;
}

PlanError BuildJointGoalConstraint(
    const PlanMotionGoal& goal,
    const std::vector<std::string>& canonical_joint_names,
    const moveit::core::RobotState& start_state,
    const moveit::core::JointModelGroup* arm_jmg,
    planning_interface::MotionPlanRequest& req) {
  if (goal.goal_joint_positions.size() != canonical_joint_names.size()) {
    return {MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS,
            "goal_joint_positions length mismatch."};
  }
  moveit::core::RobotState goal_state(start_state);
  for (std::size_t i = 0; i < canonical_joint_names.size(); ++i) {
    if (!std::isfinite(goal.goal_joint_positions[i])) {
      return {MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS,
              "goal_joint_positions contains non-finite value."};
    }
    goal_state.setJointPositions(canonical_joint_names[i],
                                 &goal.goal_joint_positions[i]);
  }
  goal_state.update();
  if (!goal_state.satisfiesBounds(arm_jmg)) {
    return {MoveItErrorCodes::GOAL_STATE_INVALID,
            "Goal joint positions violate joint limits."};
  }
  const double joint_tol =
      goal.goal_joint_tolerance > 0.0 ? goal.goal_joint_tolerance : 1e-4;
  req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(goal_state, arm_jmg,
                                                      joint_tol));
  return {};
}

PlanError ResolveCartesianTargetPose(
    const PlanMotionGoal& goal,
    const moveit::core::RobotModelConstPtr& robot_model,
    const planning_scene::PlanningScene& scene,
    const Eigen::Isometry3d& base_link_t_root, Eigen::Isometry3d& out_target) {
  if (!IsFinitePose(goal.target_pose.pose)) {
    return {MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS,
            "target_pose contains non-finite values."};
  }
  const Eigen::Isometry3d raw_target =
      MotionPlanningPipeline::PoseMsgToIsometry(goal.target_pose.pose);
  const std::string& frame = goal.target_pose.header.frame_id;
  if (frame.empty() || frame == "world" || frame == "root") {
    out_target = base_link_t_root * raw_target;
    return {};
  }
  if (frame == robot_model->getModelFrame()) {
    out_target = raw_target;
    return {};
  }
  if (scene.knowsFrameTransform(frame)) {
    out_target = scene.getFrameTransform(frame) * raw_target;
    return {};
  }
  return {MoveItErrorCodes::FRAME_TRANSFORM_FAILURE,
          absl::StrCat("Unknown target_pose frame_id: ", frame)};
}

PlanError ResolveRelativeCartesianTargetPose(
    const PlanMotionGoal& goal,
    const moveit::core::RobotModelConstPtr& robot_model,
    const moveit::core::RobotState& start_state,
    const moveit::core::LinkModel* tool_link, const std::string& tool_link_name,
    const Eigen::Isometry3d& link_offset,
    const Eigen::Isometry3d& base_link_t_root, Eigen::Isometry3d& out_target) {
  if (!IsFinitePose(goal.relative_pose)) {
    return {MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS,
            "relative_pose contains non-finite values."};
  }
  const Eigen::Isometry3d start_moving =
      start_state.getGlobalLinkTransform(tool_link) * link_offset;
  const Eigen::Isometry3d delta =
      MotionPlanningPipeline::PoseMsgToIsometry(goal.relative_pose);
  const std::string& ref = goal.relative_reference_frame;
  if (ref.empty() || ref == tool_link_name) {
    out_target = start_moving * delta;
    return {};
  }
  if (ref == "world" || ref == "root") {
    Eigen::Isometry3d root_t_moving = base_link_t_root.inverse() * start_moving;
    root_t_moving.translation() += delta.translation();
    root_t_moving.linear() = delta.linear() * root_t_moving.linear();
    out_target = base_link_t_root * root_t_moving;
    return {};
  }
  if (ref == robot_model->getModelFrame()) {
    out_target = start_moving;
    out_target.translation() += delta.translation();
    out_target.linear() = delta.linear() * out_target.linear();
    return {};
  }
  return {MoveItErrorCodes::FRAME_TRANSFORM_FAILURE,
          absl::StrCat("Unsupported relative_reference_frame: ", ref)};
}

PlanError PopulateGoalConstraints(
    const PlanMotionGoal& goal,
    const std::vector<std::string>& canonical_joint_names,
    const moveit::core::RobotModelConstPtr& robot_model,
    const planning_scene::PlanningScene& scene,
    const moveit::core::JointModelGroup* arm_jmg,
    const moveit::core::LinkModel* tool_link, const std::string& tool_link_name,
    const Eigen::Isometry3d& link_offset,
    const Eigen::Isometry3d& base_link_t_root,
    planning_interface::MotionPlanRequest& req,
    Eigen::Isometry3d& base_link_t_moving_target, bool& has_cartesian_target) {
  has_cartesian_target = false;
  if (goal.target_type == PlanMotionGoal::TARGET_TYPE_JOINT) {
    return BuildJointGoalConstraint(goal, canonical_joint_names,
                                    scene.getCurrentState(), arm_jmg, req);
  }
  PlanError err;
  if (goal.target_type == PlanMotionGoal::TARGET_TYPE_CARTESIAN_POSE) {
    err = ResolveCartesianTargetPose(goal, robot_model, scene, base_link_t_root,
                                     base_link_t_moving_target);
  } else if (goal.target_type ==
             PlanMotionGoal::TARGET_TYPE_RELATIVE_CARTESIAN_POSE) {
    err = ResolveRelativeCartesianTargetPose(
        goal, robot_model, scene.getCurrentState(), tool_link, tool_link_name,
        link_offset, base_link_t_root, base_link_t_moving_target);
  } else {
    return {MoveItErrorCodes::UNRECOGNIZED_GOAL_TYPE,
            "Unsupported target_type."};
  }
  if (!err.ok()) {
    return err;
  }
  has_cartesian_target = true;
  const double pos_tol = goal.goal_position_tolerance_m > 0.0
                             ? goal.goal_position_tolerance_m
                             : 1e-3;
  const double ori_tol = goal.goal_orientation_tolerance_rad > 0.0
                             ? goal.goal_orientation_tolerance_rad
                             : 1e-2;
  // Convert desired moving_frame pose to tool_link pose for OMPL/Pilz goals.
  const Eigen::Isometry3d base_link_t_link_target =
      base_link_t_moving_target * link_offset.inverse();
  geometry_msgs::msg::PoseStamped goal_ps;
  goal_ps.header.frame_id = robot_model->getModelFrame();
  goal_ps.pose =
      MotionPlanningPipeline::IsometryToPoseMsg(base_link_t_link_target);
  req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(tool_link_name, goal_ps,
                                                      pos_tol, ori_tol));
  return {};
}

bool IsSupportedLinearPipeline(absl::string_view pipeline_name) {
  return pipeline_name.empty() || pipeline_name == "cartesian" ||
         pipeline_name == "pilz_industrial_motion_planner";
}

std::string ResolveFreePipelineName(const PlanMotionGoal& goal) {
  if (!goal.planning_pipeline.empty()) {
    return goal.planning_pipeline == "ompl" ? "motion_ompl"
                                            : goal.planning_pipeline;
  }
  return goal.motion_type == PlanMotionGoal::MOTION_TYPE_JOINT
             ? "pilz_industrial_motion_planner"
             : "motion_ompl";
}

void ConfigureFreePipelineRequest(const PlanMotionGoal& goal,
                                  const std::string& pipeline_name,
                                  planning_interface::MotionPlanRequest& req) {
  req.pipeline_id = pipeline_name;
  if (!goal.planner_id.empty()) {
    req.planner_id = goal.planner_id;
  } else if (pipeline_name == "pilz_industrial_motion_planner") {
    req.planner_id = "PTP";
  }
  if (pipeline_name == "pilz_industrial_motion_planner") {
    req.max_velocity_scaling_factor = kPilzScalingFactor;
    req.max_acceleration_scaling_factor = kPilzScalingFactor;
  }
}

planning_scene::PlanningSceneConstPtr CreateBaseScene(
    const RobotModelConstPtr& robot_model, double robot_collision_padding_m) {
  auto scene = std::make_shared<planning_scene::PlanningScene>(robot_model);
  if (std::isfinite(robot_collision_padding_m) &&
      robot_collision_padding_m > 0.0) {
    // Pad only robot-vs-world CollisionEnv on non-root links so OMPL/Pilz
    // maintain clearance from obstacles and enclosure walls without pushing
    // base_link into its mounting surface or triggering self-collisions.
    const std::string& root_link = robot_model->getRootLinkName();
    std::map<std::string, double> padding_map;
    for (const std::string& link_name : robot_model->getLinkModelNames()) {
      if (link_name != root_link) {
        padding_map.emplace(link_name, robot_collision_padding_m);
      }
    }
    scene->getCollisionEnvNonConst()->setLinkPadding(padding_map);
  }
  return scene;
}

}  // namespace

MotionPlanningPipeline::MotionPlanningPipeline(
    rclcpp::Node::SharedPtr node,
    PlanningSceneClient::SharedPtr planning_scene_client,
    std::shared_ptr<MoveitSceneSynchronizer> scene_synchronizer,
    std::shared_ptr<ObjectWorldStub> object_world_stub,
    MotionPlanningPipelineConfig config,
    moveit::core::RobotModelConstPtr robot_model,
    std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader)
    : node_(std::move(node)),
      planning_scene_client_(std::move(planning_scene_client)),
      scene_synchronizer_(std::move(scene_synchronizer)),
      object_world_stub_(std::move(object_world_stub)),
      config_(std::move(config)),
      robot_model_loader_(std::move(robot_model_loader)),
      robot_model_(std::move(robot_model)) {
  if (node_ && !config_.display_planned_path_topic.empty()) {
    display_path_pub_ = node_->create_publisher<DisplayTrajectory>(
        config_.display_planned_path_topic, rclcpp::QoS(1));
  }
  if (!robot_model_ && robot_model_loader_) {
    robot_model_ = robot_model_loader_->getModel();
  }
  if (robot_model_) {
    base_scene_ =
        CreateBaseScene(robot_model_, config_.robot_collision_padding_m);
  }
}

planning_scene::PlanningSceneConstPtr MotionPlanningPipeline::GetBaseScene() {
  std::lock_guard<std::mutex> lock(robot_model_mutex_);
  if (!robot_model_ && node_) {
    try {
      robot_model_loader_ =
          std::make_shared<robot_model_loader::RobotModelLoader>(
              node_, "robot_description");
      robot_model_ = robot_model_loader_->getModel();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "Failed to load RobotModel: %s",
                   e.what());
    }
  }
  if (robot_model_ && !base_scene_) {
    base_scene_ =
        CreateBaseScene(robot_model_, config_.robot_collision_padding_m);
  }
  return base_scene_;
}

moveit::core::RobotModelConstPtr MotionPlanningPipeline::GetRobotModel() {
  const planning_scene::PlanningSceneConstPtr base_scene = GetBaseScene();
  return base_scene ? base_scene->getRobotModel() : nullptr;
}

absl::Status MotionPlanningPipeline::ExtractCanonicalGeometricWaypoints(
    const robot_trajectory::RobotTrajectory& trajectory,
    const std::vector<std::string>& canonical_joint_names,
    trajectory_msgs::msg::JointTrajectory& out_trajectory, double epsilon_rad) {
  out_trajectory = JointTrajectory();
  if (canonical_joint_names.empty()) {
    return absl::InvalidArgumentError(
        "canonical_joint_names must not be empty.");
  }
  const std::size_t count = trajectory.getWayPointCount();
  if (count == 0) {
    return absl::InternalError("Planned trajectory contains zero waypoints.");
  }

  const absl::StatusOr<std::vector<int>> indices =
      ResolveCanonicalVariableIndices(trajectory.getRobotModel(),
                                      canonical_joint_names);
  if (!indices.ok()) {
    return indices.status();
  }
  const std::vector<int>& var_indices = *indices;
  const std::size_t dof = var_indices.size();

  out_trajectory.joint_names = canonical_joint_names;
  out_trajectory.points.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const moveit::core::RobotState& state = trajectory.getWayPoint(i);
    // Timing and dynamics fields (velocities, accelerations, effort,
    // time_from_start) are intentionally left empty and not used.
    JointTrajectoryPoint pt;
    pt.positions.resize(dof);
    for (std::size_t j = 0; j < dof; ++j) {
      pt.positions[j] = state.getVariablePosition(var_indices[j]);
    }
    if (out_trajectory.points.empty() ||
        MaxJointPositionDiff(pt.positions,
                             out_trajectory.points.back().positions) >
            epsilon_rad) {
      out_trajectory.points.push_back(std::move(pt));
    } else if (i + 1 == count) {
      // Keep the exact final waypoint even if close to its predecessor.
      out_trajectory.points.back() = std::move(pt);
    }
  }
  return absl::OkStatus();
}

absl::Status MotionPlanningPipeline::InitializePipelines() {
  const RobotModelConstPtr robot_model = GetRobotModel();
  if (!robot_model) {
    return absl::FailedPreconditionError(
        "RobotModel unavailable for eager pipeline initialization.");
  }
  const absl::StatusOr<std::shared_ptr<LoadedPipeline>> ompl =
      GetOrCreatePipeline("motion_ompl", robot_model);
  if (!ompl.ok()) {
    return ompl.status();
  }
  const absl::StatusOr<std::shared_ptr<LoadedPipeline>> pilz =
      GetOrCreatePipeline("pilz_industrial_motion_planner", robot_model);
  if (!pilz.ok()) {
    return pilz.status();
  }
  return absl::OkStatus();
}

absl::StatusOr<std::shared_ptr<MotionPlanningPipeline::LoadedPipeline>>
MotionPlanningPipeline::GetOrCreatePipeline(
    const std::string& pipeline_name,
    const moveit::core::RobotModelConstPtr& robot_model) {
  std::lock_guard<std::mutex> lock(pipelines_mutex_);
  if (auto it = pipelines_.find(pipeline_name); it != pipelines_.end()) {
    return it->second;
  }
  if (!node_) {
    return absl::FailedPreconditionError(
        "ROS node is unavailable for loading planning plugins.");
  }

  const absl::StatusOr<std::vector<std::string>> planner_plugins =
      ResolvePlannerPluginNames(node_, pipeline_name);
  if (!planner_plugins.ok()) {
    return planner_plugins.status();
  }
  const auto request_adapter_names =
      node_->get_parameter_or<std::vector<std::string>>(
          pipeline_name + ".request_adapters",
          ToStringVector(kDefaultRequestAdapters));

  try {
    EnsurePluginLoadersInitializedLocked();
    const absl::StatusOr<std::shared_ptr<LoadedPipeline>> loaded =
        LoadPipelineLocked(pipeline_name, robot_model, *planner_plugins,
                           request_adapter_names);
    if (!loaded.ok()) {
      return loaded.status();
    }
    pipelines_.emplace(pipeline_name, *loaded);
    return *loaded;
  } catch (const std::exception& e) {
    return absl::InternalError(
        absl::StrCat("Failed to load plugins for pipeline '", pipeline_name,
                     "': ", e.what()));
  }
}

void MotionPlanningPipeline::EnsurePluginLoadersInitializedLocked() {
  if (!planner_loader_) {
    planner_loader_ = std::make_unique<
        pluginlib::ClassLoader<planning_interface::PlannerManager>>(
        "moveit_core", "planning_interface::PlannerManager");
  }
  if (!request_adapter_loader_) {
    request_adapter_loader_ = std::make_unique<
        pluginlib::ClassLoader<planning_interface::PlanningRequestAdapter>>(
        "moveit_core", "planning_interface::PlanningRequestAdapter");
  }
  if (!response_adapter_loader_) {
    response_adapter_loader_ = std::make_unique<
        pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter>>(
        "moveit_core", "planning_interface::PlanningResponseAdapter");
  }
}

absl::StatusOr<std::shared_ptr<MotionPlanningPipeline::LoadedPipeline>>
MotionPlanningPipeline::LoadPipelineLocked(
    const std::string& pipeline_name,
    const moveit::core::RobotModelConstPtr& robot_model,
    const std::vector<std::string>& planner_plugins,
    const std::vector<std::string>& request_adapter_names) {
  auto loaded = std::make_shared<LoadedPipeline>();
  loaded->name = pipeline_name;
  for (const std::string& plugin_name : planner_plugins) {
    auto planner = planner_loader_->createSharedInstance(plugin_name);
    if (!planner || !planner->initialize(robot_model, node_, pipeline_name)) {
      return absl::InternalError(
          absl::StrCat("Failed to initialize planner plugin '", plugin_name,
                       "' for pipeline '", pipeline_name, "'."));
    }
    loaded->planners.push_back(std::move(planner));
  }
  for (const std::string& adapter_name : request_adapter_names) {
    if (auto adapter =
            request_adapter_loader_->createSharedInstance(adapter_name)) {
      adapter->initialize(node_, pipeline_name);
      loaded->request_adapters.push_back(std::move(adapter));
    }
  }
  // Load geometric-only response adapters (ValidateSolution) without altering
  // ompl.response_adapters used by MTC GraspPlanningPipeline.
  for (absl::string_view adapter_name : kGeometricResponseAdapters) {
    if (auto adapter = response_adapter_loader_->createSharedInstance(
            std::string(adapter_name))) {
      adapter->initialize(node_, pipeline_name);
      loaded->response_adapters.push_back(std::move(adapter));
    }
  }
  return loaded;
}

absl::Status MotionPlanningPipeline::SolvePlanningContext(
    const planning_interface::PlanningContextPtr& context,
    const std::atomic<bool>& cancel_requested,
    planning_interface::MotionPlanResponse& res, int32_t& out_moveit_code) {
  if (!context) {
    out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
    return absl::InvalidArgumentError("PlanningContext is null.");
  }
  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Motion planning canceled before solve.");
  }

  ContextCancelWatcher watcher(context, cancel_requested);
  try {
    context->solve(res);
  } catch (const std::exception& e) {
    watcher.Stop();
    out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
    return absl::InternalError(
        absl::StrCat("PlanningContext::solve threw exception: ", e.what()));
  } catch (...) {
    watcher.Stop();
    out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
    return absl::InternalError(
        "PlanningContext::solve threw an unknown exception.");
  }
  watcher.Stop();

  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Motion planning canceled.");
  }
  out_moveit_code = res.error_code.val;
  return absl::OkStatus();
}

absl::StatusOr<robot_trajectory::RobotTrajectoryPtr>
MotionPlanningPipeline::PlanWithPipeline(
    const std::shared_ptr<LoadedPipeline>& pipeline,
    const planning_scene::PlanningSceneConstPtr& scene,
    const planning_interface::MotionPlanRequest& req,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Motion planning canceled before start.");
  }

  planning_interface::MotionPlanRequest adapted_req = req;
  const absl::Status req_status =
      ApplyRequestAdapters(pipeline->name, pipeline->request_adapters, scene,
                           adapted_req, cancel_requested, out_moveit_code);
  if (!req_status.ok()) {
    return req_status;
  }

  const planning_interface::PlannerManagerPtr selected_planner =
      SelectPlannerManager(pipeline->planners, adapted_req);
  if (!selected_planner) {
    out_moveit_code = MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
    return absl::InternalError(
        absl::StrCat("Pipeline '", pipeline->name,
                     "' has no planner plugin able to service request."));
  }

  const absl::StatusOr<planning_interface::PlanningContextPtr> context =
      CreatePlanningContext(pipeline->name, selected_planner, scene,
                            adapted_req, out_moveit_code);
  if (!context.ok()) {
    return context.status();
  }

  planning_interface::MotionPlanResponse res;
  const absl::Status solve_status =
      SolvePlanningContext(*context, cancel_requested, res, out_moveit_code);
  if (!solve_status.ok()) {
    return solve_status;
  }

  if (res.error_code.val == MoveItErrorCodes::SUCCESS && res.trajectory &&
      !res.trajectory->empty()) {
    const absl::Status resp_status = ApplyResponseAdapters(
        pipeline->name, pipeline->response_adapters, scene, adapted_req, res,
        cancel_requested, out_moveit_code);
    if (!resp_status.ok()) {
      return resp_status;
    }
  }

  out_moveit_code = res.error_code.val;
  if (res.error_code.val != MoveItErrorCodes::SUCCESS || !res.trajectory ||
      res.trajectory->empty()) {
    return absl::InternalError(
        absl::StrCat("Pipeline '", pipeline->name,
                     "' failed: ", FormatMoveItError(res.error_code)));
  }
  return res.trajectory;
}

absl::StatusOr<robot_trajectory::RobotTrajectoryPtr>
MotionPlanningPipeline::PlanLinearCartesian(
    const planning_scene::PlanningSceneConstPtr& scene,
    const moveit::core::JointModelGroup* arm_jmg,
    const moveit::core::LinkModel* link,
    const Eigen::Isometry3d& base_link_t_target,
    const Eigen::Isometry3d& link_offset, double step_m,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  constexpr double kMinCartesianStepM = 0.001;
  constexpr double kMaxCartesianStepM = 0.02;
  constexpr double kMaxCartesianJointJumpRad = 0.5;
  const double clamped_step =
      (std::isfinite(step_m) && step_m > 0.0)
          ? std::clamp(step_m, kMinCartesianStepM, kMaxCartesianStepM)
          : 0.01;
  moveit::core::MaxEEFStep max_step(clamped_step);
  moveit::core::CartesianPrecision precision;
  precision.translational = 0.001;
  precision.rotational = 0.01;
  precision.max_resolution = 1e-5;

  std::string last_collision_pairs;
  moveit::core::GroupStateValidityCallbackFn validity_cb =
      [&scene, &cancel_requested, &last_collision_pairs](
          RobotState* state, const JointModelGroup* group,
          const double* joint_values) -> bool {
    if (cancel_requested.load()) {
      return false;
    }
    state->setJointGroupPositions(group, joint_values);
    state->update();
    if (scene->isStateColliding(*state, group->getName())) {
      last_collision_pairs =
          FormatCollidingPairs(*scene, *state, group->getName());
      return false;
    }
    last_collision_pairs.clear();
    return true;
  };

  // computeCartesianPath takes a mutable RobotState* and updates it during IK.
  RobotState mutable_start_state(scene->getCurrentState());
  std::vector<moveit::core::RobotStatePtr> traj_states;
  const moveit::core::CartesianInterpolator::Percentage fraction =
      moveit::core::CartesianInterpolator::computeCartesianPath(
          &mutable_start_state, arm_jmg, traj_states, link, base_link_t_target,
          /*global_reference_frame=*/true, max_step, precision, validity_cb,
          kinematics::KinematicsQueryOptions(),
          kinematics::KinematicsBase::IKCostFn(), link_offset);

  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Linear Cartesian planning canceled.");
  }
  if (static_cast<double>(fraction) < 0.999 || traj_states.empty()) {
    out_moveit_code = MoveItErrorCodes::PLANNING_FAILED;
    const std::string detail =
        last_collision_pairs.empty()
            ? " No collision reported (IK or joint-limit stop)."
            : absl::StrCat(" Blocked by collision: ", last_collision_pairs,
                           ".");
    return absl::InternalError(absl::StrFormat(
        "Cartesian interpolation achieved only %.1f%% (required >= 99.9%%).%s",
        static_cast<double>(fraction) * 100.0, detail));
  }

  const absl::Status jump_status =
      ValidateCartesianJointJumps(traj_states, arm_jmg->getVariableIndexList(),
                                  kMaxCartesianJointJumpRad, out_moveit_code);
  if (!jump_status.ok()) {
    return jump_status;
  }

  auto traj = std::make_shared<robot_trajectory::RobotTrajectory>(
      scene->getRobotModel(), arm_jmg);
  for (const auto& state : traj_states) {
    traj->addSuffixWayPoint(*state, /*dt=*/0.0);
  }
  const absl::Status dense_status = ValidateTrajectoryDenseCollisions(
      *scene, *traj, arm_jmg, kPilzDenseValidationStepRad, cancel_requested,
      out_moveit_code);
  if (!dense_status.ok()) {
    return dense_status;
  }
  out_moveit_code = MoveItErrorCodes::SUCCESS;
  return traj;
}

absl::Status MotionPlanningPipeline::PopulateContextToolAndGoal(
    const PlanMotionAction::Goal& goal, const std::string& arm_group,
    const Eigen::Isometry3d& base_t_root, PreparedPlanContext& ctx,
    int32_t& out_moveit_code) {
  const std::string tool_link_name =
      goal.tool_frame.empty() ? config_.default_tool_frame : goal.tool_frame;
  ctx.tool_link = ctx.robot_model->hasLinkModel(tool_link_name)
                      ? ctx.robot_model->getLinkModel(tool_link_name)
                      : nullptr;
  if (goal.target_type != PlanMotionGoal::TARGET_TYPE_JOINT && !ctx.tool_link) {
    out_moveit_code = MoveItErrorCodes::INVALID_LINK_NAME;
    return absl::InvalidArgumentError(
        absl::StrCat("Unknown tool_frame link: ", tool_link_name));
  }
  if (!IsFinitePose(goal.tool_frame_offset)) {
    out_moveit_code = MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
    return absl::InvalidArgumentError(
        "tool_frame_offset contains non-finite values.");
  }
  ctx.link_offset = PoseMsgToIsometry(goal.tool_frame_offset);
  ctx.req =
      BuildBaseMotionPlanRequest(goal, arm_group, ctx.scene->getCurrentState());
  if (const PlanError goal_err = PopulateGoalConstraints(
          goal, config_.canonical_joint_names, ctx.robot_model, *ctx.scene,
          ctx.arm_jmg, ctx.tool_link, tool_link_name, ctx.link_offset,
          base_t_root, ctx.req, ctx.base_link_t_moving_target,
          ctx.has_cartesian_target);
      !goal_err.ok()) {
    out_moveit_code = goal_err.code;
    return absl::InvalidArgumentError(goal_err.message);
  }
  if (goal.target_type == PlanMotionGoal::TARGET_TYPE_JOINT &&
      !ctx.world_joint_limits.min_positions.empty()) {
    JointTrajectory goal_check;
    goal_check.joint_names = config_.canonical_joint_names;
    JointTrajectoryPoint goal_pt;
    goal_pt.positions = goal.goal_joint_positions;
    goal_check.points.push_back(std::move(goal_pt));
    if (const absl::Status goal_lim_status =
            ValidateTrajectoryJointLimits(goal_check, ctx.world_joint_limits);
        !goal_lim_status.ok()) {
      out_moveit_code = MoveItErrorCodes::GOAL_STATE_INVALID;
      return goal_lim_status;
    }
  }
  return absl::OkStatus();
}

absl::StatusOr<MotionPlanningPipeline::PreparedPlanContext>
MotionPlanningPipeline::PreparePlanContext(
    const PlanMotionAction::Goal& goal,
    const std::atomic<bool>& cancel_requested,
    const StageFeedbackCallback& feedback_cb, int32_t& out_moveit_code) {
  if (feedback_cb) {
    feedback_cb("loading_model");
  }
  const planning_scene::PlanningSceneConstPtr base_scene = GetBaseScene();
  const RobotModelConstPtr robot_model =
      base_scene ? base_scene->getRobotModel() : nullptr;
  if (!base_scene || !robot_model) {
    out_moveit_code = MoveItErrorCodes::FAILURE;
    return absl::FailedPreconditionError("RobotModel could not be loaded.");
  }

  const std::string arm_group =
      goal.group_name.empty() ? config_.default_group_name : goal.group_name;
  const JointModelGroup* arm_jmg =
      robot_model->hasJointModelGroup(arm_group)
          ? robot_model->getJointModelGroup(arm_group)
          : nullptr;
  if (!arm_jmg) {
    out_moveit_code = MoveItErrorCodes::INVALID_GROUP_NAME;
    return absl::InvalidArgumentError(
        absl::StrCat("Unknown group: ", arm_group));
  }
  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Goal canceled before scene construction.");
  }

  if (feedback_cb) {
    feedback_cb("building_scene");
  }
  absl::StatusOr<SceneBuildResult> scene_result =
      BuildSceneForRequest(goal, base_scene);
  if (!scene_result.ok()) {
    out_moveit_code = MoveItErrorCodes::FAILURE;
    return scene_result.status();
  }
  ApplyCollisionExclusions(goal, robot_model, arm_group, *scene_result->scene,
                           scene_result->id_to_scene_names);
  if (cancel_requested.load()) {
    out_moveit_code = MoveItErrorCodes::PREEMPTED;
    return absl::CancelledError("Goal canceled before planning.");
  }
  const auto format_pairs = [&](const moveit::core::RobotState& st) {
    return FormatCollidingPairs(*scene_result->scene, st, arm_group);
  };
  if (const PlanError start_err = ValidateAndClampStartState(
          goal, *scene_result->scene, arm_jmg, arm_group,
          config_.canonical_joint_names, scene_result->world_joint_limits,
          format_pairs);
      !start_err.ok()) {
    out_moveit_code = start_err.code;
    return absl::FailedPreconditionError(start_err.message);
  }

  PreparedPlanContext ctx;
  ctx.robot_model = robot_model;
  ctx.scene = std::move(scene_result->scene);
  ctx.arm_jmg = arm_jmg;
  ctx.world_joint_limits = std::move(scene_result->world_joint_limits);
  const absl::Status goal_status = PopulateContextToolAndGoal(
      goal, arm_group, scene_result->base_link_t_root, ctx, out_moveit_code);
  if (!goal_status.ok()) {
    return goal_status;
  }
  return ctx;
}

absl::StatusOr<robot_trajectory::RobotTrajectoryPtr>
MotionPlanningPipeline::TryPlanWithPilzLin(
    const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  const absl::StatusOr<std::shared_ptr<LoadedPipeline>> pilz =
      GetOrCreatePipeline("pilz_industrial_motion_planner", ctx.robot_model);
  if (!pilz.ok()) {
    return pilz.status();
  }
  ctx.req.pipeline_id = "pilz_industrial_motion_planner";
  ctx.req.planner_id = goal.planner_id.empty() ? "LIN" : goal.planner_id;
  ctx.req.max_velocity_scaling_factor = kPilzScalingFactor;
  ctx.req.max_acceleration_scaling_factor = kPilzScalingFactor;
  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> traj = PlanWithPipeline(
      *pilz, ctx.scene, ctx.req, cancel_requested, out_moveit_code);
  if (!traj.ok()) {
    return traj.status();
  }
  const absl::Status pilz_status =
      ValidatePilzTrajectory(ctx, *(*traj), cancel_requested, out_moveit_code);
  if (!pilz_status.ok()) {
    return pilz_status;
  }
  return std::move(*traj);
}

absl::StatusOr<robot_trajectory::RobotTrajectoryPtr>
MotionPlanningPipeline::ExecuteLinearMotionPlan(
    const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  if (!IsSupportedLinearPipeline(goal.planning_pipeline)) {
    out_moveit_code = MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
    return absl::InvalidArgumentError(
        absl::StrCat("Unsupported planning_pipeline '", goal.planning_pipeline,
                     "' for MOTION_TYPE_LINEAR; expected '', 'cartesian', or "
                     "'pilz_industrial_motion_planner'."));
  }
  const Eigen::Isometry3d start_moving =
      ctx.scene->getCurrentState().getGlobalLinkTransform(ctx.tool_link) *
      ctx.link_offset;
  const double rot_angle =
      Eigen::AngleAxisd(start_moving.linear().transpose() *
                        ctx.base_link_t_moving_target.linear())
          .angle();
  const bool use_direct_cartesian =
      !IsIdentityOffset(ctx.link_offset) && rot_angle >= 1e-4;

  if (!use_direct_cartesian && goal.planning_pipeline != "cartesian") {
    absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> pilz_traj =
        TryPlanWithPilzLin(goal, ctx, cancel_requested, out_moveit_code);
    if (pilz_traj.ok() || cancel_requested.load()) {
      return pilz_traj;
    }
  }
  return PlanLinearCartesian(ctx.scene, ctx.arm_jmg, ctx.tool_link,
                             ctx.base_link_t_moving_target, ctx.link_offset,
                             goal.cartesian_step_m, cancel_requested,
                             out_moveit_code);
}

absl::Status MotionPlanningPipeline::ValidatePilzTrajectory(
    const PreparedPlanContext& ctx,
    const robot_trajectory::RobotTrajectory& trajectory,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) const {
  const absl::Status dense_status = ValidateTrajectoryDenseCollisions(
      *ctx.scene, trajectory, ctx.arm_jmg, kPilzDenseValidationStepRad,
      cancel_requested, out_moveit_code);
  if (!dense_status.ok()) {
    return dense_status;
  }
  if (!ctx.has_cartesian_target ||
      ctx.world_joint_limits.min_positions.empty()) {
    return absl::OkStatus();
  }
  JointTrajectory pilz_check;
  const absl::Status ext_status = ExtractCanonicalGeometricWaypoints(
      trajectory, config_.canonical_joint_names, pilz_check);
  if (!ext_status.ok()) {
    out_moveit_code = MoveItErrorCodes::FAILURE;
    return ext_status;
  }
  const absl::Status lim_status =
      ValidateTrajectoryJointLimits(pilz_check, ctx.world_joint_limits);
  if (!lim_status.ok()) {
    out_moveit_code = MoveItErrorCodes::GOAL_STATE_INVALID;
    return lim_status;
  }
  return absl::OkStatus();
}

absl::StatusOr<robot_trajectory::RobotTrajectoryPtr>
MotionPlanningPipeline::ExecuteFreeMotionPlan(
    const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  const std::string pipeline_name = ResolveFreePipelineName(goal);
  const absl::StatusOr<std::shared_ptr<LoadedPipeline>> pipe =
      GetOrCreatePipeline(pipeline_name, ctx.robot_model);
  if (!pipe.ok()) {
    out_moveit_code = MoveItErrorCodes::FAILURE;
    return pipe.status();
  }
  ConfigureFreePipelineRequest(goal, pipeline_name, ctx.req);
  // Only OMPL accepts joint path_constraints; Pilz rejects non-empty
  // path_constraints and relies on post-plan ValidateTrajectoryJointLimits.
  if (pipeline_name == "motion_ompl") {
    PopulateWorldJointPathConstraints(ctx.robot_model,
                                      config_.canonical_joint_names,
                                      ctx.world_joint_limits, ctx.req);
  }
  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> traj = PlanWithPipeline(
      *pipe, ctx.scene, ctx.req, cancel_requested, out_moveit_code);
  if (traj.ok() && pipeline_name == "pilz_industrial_motion_planner") {
    const absl::Status pilz_status = ValidatePilzTrajectory(
        ctx, *(*traj), cancel_requested, out_moveit_code);
    if (!pilz_status.ok()) {
      traj = pilz_status;
    }
  }
  if (traj.ok() || cancel_requested.load() ||
      goal.motion_type != PlanMotionGoal::MOTION_TYPE_JOINT ||
      !goal.planning_pipeline.empty()) {
    return traj;
  }
  // Fallback from Pilz PTP to motion_ompl when PTP collides or fails.
  const absl::StatusOr<std::shared_ptr<LoadedPipeline>> ompl =
      GetOrCreatePipeline("motion_ompl", ctx.robot_model);
  if (!ompl.ok()) {
    return traj;
  }
  ctx.req.pipeline_id = "motion_ompl";
  ctx.req.planner_id.clear();
  ctx.req.max_velocity_scaling_factor = 1.0;
  ctx.req.max_acceleration_scaling_factor = 1.0;
  PopulateWorldJointPathConstraints(ctx.robot_model,
                                    config_.canonical_joint_names,
                                    ctx.world_joint_limits, ctx.req);
  return PlanWithPipeline(*ompl, ctx.scene, ctx.req, cancel_requested,
                          out_moveit_code);
}

void MotionPlanningPipeline::PublishDisplayTrajectory(
    const PlanMotionAction::Goal& goal, const PreparedPlanContext& ctx,
    const robot_trajectory::RobotTrajectory& trajectory) const {
  if (!display_path_pub_) {
    return;
  }
  // Keep isolated --simulation_mode=preview worlds out of live RViz previews.
  if (!goal.world_id.empty() && goal.world_id != "world") {
    return;
  }
  DisplayTrajectory display_msg;
  display_msg.model_id = ctx.robot_model->getName();
  display_msg.trajectory_start = ctx.req.start_state;
  moveit_msgs::msg::RobotTrajectory traj_msg;
  trajectory.getRobotTrajectoryMsg(traj_msg);
  display_msg.trajectory.push_back(std::move(traj_msg));
  display_path_pub_->publish(display_msg);
}

void MotionPlanningPipeline::PlanMotion(
    const PlanMotionAction::Goal& goal, PlanMotionAction::Result& result,
    const std::atomic<bool>& cancel_requested,
    const StageFeedbackCallback& feedback_cb) {
  const auto t_start = std::chrono::steady_clock::now();
  auto finish_error = [&](int32_t code, const std::string& msg) {
    result.error_code.val = code;
    result.error_message = msg;
    result.planning_time_sec = std::chrono::duration<double>(
                                   std::chrono::steady_clock::now() - t_start)
                                   .count();
  };

  int32_t moveit_code = MoveItErrorCodes::FAILURE;
  absl::StatusOr<PreparedPlanContext> ctx =
      PreparePlanContext(goal, cancel_requested, feedback_cb, moveit_code);
  if (!ctx.ok()) {
    finish_error(moveit_code, std::string(ctx.status().message()));
    return;
  }

  if (feedback_cb) {
    feedback_cb("planning");
  }
  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> traj;
  if (goal.motion_type == PlanMotionGoal::MOTION_TYPE_LINEAR) {
    if (!ctx->has_cartesian_target) {
      finish_error(MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS,
                   "MOTION_TYPE_LINEAR requires a Cartesian target.");
      return;
    }
    traj = ExecuteLinearMotionPlan(goal, *ctx, cancel_requested, moveit_code);
  } else {
    traj = ExecuteFreeMotionPlan(goal, *ctx, cancel_requested, moveit_code);
  }
  if (!traj.ok()) {
    finish_error(moveit_code, std::string(traj.status().message()));
    return;
  }

  if (feedback_cb) {
    feedback_cb("extracting_waypoints");
  }
  const absl::Status extract_status = ExtractCanonicalGeometricWaypoints(
      *(*traj), config_.canonical_joint_names, result.trajectory);
  if (!extract_status.ok()) {
    finish_error(MoveItErrorCodes::FAILURE,
                 std::string(extract_status.message()));
    return;
  }
  const absl::Status limit_status =
      ValidateTrajectoryJointLimits(result.trajectory, ctx->world_joint_limits);
  if (!limit_status.ok()) {
    result.trajectory = JointTrajectory();
    finish_error(MoveItErrorCodes::GOAL_STATE_INVALID,
                 std::string(limit_status.message()));
    return;
  }

  PublishDisplayTrajectory(goal, *ctx, *(*traj));
  result.error_code.val = MoveItErrorCodes::SUCCESS;
  result.error_message.clear();
  result.planning_time_sec =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start)
          .count();
}

}  // namespace moveit_planning_service
