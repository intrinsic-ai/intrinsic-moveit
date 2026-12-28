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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_planning_interfaces/action/plan_grasps.hpp>
#include <moveit_planning_interfaces/action/plan_motion.hpp>
#include <mutex>
#include <optional>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "absl/flags/flag.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/time/time.h"
#include "flowstate_ros_bridge/world.hpp"
#include "grpcpp/channel.h"
#include "grpcpp/security/credentials.h"
#include "intrinsic/connect/cc/grpc/channel.h"
#include "intrinsic/platform/pubsub/pubsub.h"
#include "intrinsic/platform/pubsub/zenoh_util/zenoh_config.h"
#include "intrinsic/resources/proto/runtime_context.pb.h"
#include "intrinsic/world/proto/object_world_service.grpc.pb.h"
#include "moveit_planning_service.pb.h"
#include "moveit_planning_service/grasp_planning_pipeline.hpp"
#include "moveit_planning_service/motion_planning_pipeline.hpp"
#include "moveit_planning_service/moveit_scene_synchronizer.hpp"
#include "moveit_planning_service/publish_static_transforms.hpp"

namespace {

using PlanMotionAction = moveit_planning_interfaces::action::PlanMotion;
using PlanMotionGoalHandle = rclcpp_action::ServerGoalHandle<PlanMotionAction>;

template <typename T>
void DeclareParameterIfMissing(const rclcpp::Node::SharedPtr& node,
                               const std::string& name,
                               const T& default_value) {
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name, default_value);
  }
}

void DeclareDoubleParameterIfMissing(
    const rclcpp::Node::SharedPtr& node, const std::string& name,
    double default_value,
    const rcl_interfaces::msg::ParameterDescriptor& desc) {
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, rclcpp::ParameterValue(default_value), desc);
  }
}

void SetDoubleParameterSafe(const rclcpp::Node::SharedPtr& node,
                            const std::string& name, double value) {
  if (!node->has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    node->declare_parameter(name, rclcpp::ParameterValue(value), desc);
    return;
  }
  const rclcpp::ParameterType type = node->get_parameter(name).get_type();
  if (type == rclcpp::ParameterType::PARAMETER_INTEGER) {
    // Auto-declared integer overrides cannot accept double unless dynamic.
    try {
      node->set_parameter(rclcpp::Parameter(name, value));
    } catch (const rclcpp::exceptions::InvalidParameterTypeException&) {
      node->set_parameter(
          rclcpp::Parameter(name, static_cast<int64_t>(std::llround(value))));
    }
    return;
  }
  node->set_parameter(rclcpp::Parameter(name, value));
}

// Persistent worker thread pool so FCL's thread_local FCLShapeCache hits
// cached obstacle BVHs across consecutive PlanMotion requests.
class MotionGoalWorkerPool {
 public:
  enum class EnqueueResult {
    kEnqueued,
    kShuttingDown,
    kQueueFull,
  };

  explicit MotionGoalWorkerPool(std::size_t num_workers = 4,
                                std::size_t max_pending_goals = 16)
      : max_pending_goals_(std::max<std::size_t>(1, max_pending_goals)) {
    const std::size_t count = std::max<std::size_t>(1, num_workers);
    workers_.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      workers_.emplace_back([this]() { WorkerLoop(); });
    }
  }

  MotionGoalWorkerPool(const MotionGoalWorkerPool&) = delete;
  MotionGoalWorkerPool& operator=(const MotionGoalWorkerPool&) = delete;

  ~MotionGoalWorkerPool() { CancelAllAndShutdown(); }

  std::shared_ptr<std::atomic<bool>> RegisterGoal(
      const rclcpp_action::GoalUUID& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || cancel_flags_.size() >= max_pending_goals_) {
      return nullptr;
    }
    auto flag = std::make_shared<std::atomic<bool>>(false);
    cancel_flags_[uuid] = flag;
    return flag;
  }

  std::shared_ptr<std::atomic<bool>> GetOrRegisterGoal(
      const rclcpp_action::GoalUUID& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (auto it = cancel_flags_.find(uuid); it != cancel_flags_.end()) {
      return it->second;
    }
    auto flag = std::make_shared<std::atomic<bool>>(shutting_down_);
    cancel_flags_[uuid] = flag;
    return flag;
  }

  void RequestCancel(const rclcpp_action::GoalUUID& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (auto it = cancel_flags_.find(uuid); it != cancel_flags_.end()) {
      it->second->store(true);
    }
  }

  EnqueueResult Enqueue(std::function<void()> task) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (shutting_down_) {
        return EnqueueResult::kShuttingDown;
      }
      if (queue_.size() >= max_pending_goals_) {
        return EnqueueResult::kQueueFull;
      }
      queue_.push_back(std::move(task));
    }
    cv_.notify_one();
    return EnqueueResult::kEnqueued;
  }

  void EraseFlag(const rclcpp_action::GoalUUID& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    cancel_flags_.erase(uuid);
  }

  void CancelAllAndShutdown() {
    std::vector<std::thread> to_join;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      shutting_down_ = true;
      for (auto& [unused_uuid, flag] : cancel_flags_) {
        flag->store(true);
      }
      to_join.swap(workers_);
    }
    cv_.notify_all();
    for (auto& worker : to_join) {
      if (worker.joinable()) {
        worker.join();
      }
    }
  }

 private:
  void WorkerLoop() {
    while (true) {
      std::function<void()> task;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() { return shutting_down_ || !queue_.empty(); });
        if (shutting_down_ && queue_.empty()) {
          return;
        }
        task = std::move(queue_.front());
        queue_.pop_front();
      }
      if (task) {
        try {
          task();
        } catch (const std::exception& e) {
          RCLCPP_ERROR(rclcpp::get_logger("moveit_planning_service"),
                       "Unhandled exception in PlanMotion worker: %s",
                       e.what());
        } catch (...) {
          RCLCPP_ERROR(rclcpp::get_logger("moveit_planning_service"),
                       "Unhandled unknown exception in PlanMotion worker.");
        }
      }
    }
  }

  std::size_t max_pending_goals_ = 16;
  std::mutex mutex_;
  std::condition_variable cv_;
  bool shutting_down_ = false;
  std::map<rclcpp_action::GoalUUID, std::shared_ptr<std::atomic<bool>>>
      cancel_flags_;
  std::deque<std::function<void()>> queue_;
  std::vector<std::thread> workers_;
};

void ExecutePlanMotionTask(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<PlanMotionGoalHandle>& goal_handle,
    const std::shared_ptr<moveit_planning_service::MotionPlanningPipeline>&
        motion_pipeline,
    const std::shared_ptr<MotionGoalWorkerPool>& goal_pool,
    const rclcpp_action::GoalUUID& uuid,
    const std::shared_ptr<std::atomic<bool>>& cancel_flag) {
  const auto start = std::chrono::steady_clock::now();
  auto result = std::make_shared<PlanMotionAction::Result>();
  auto feedback = std::make_shared<PlanMotionAction::Feedback>();
  try {
    motion_pipeline->PlanMotion(
        *goal_handle->get_goal(), *result, *cancel_flag,
        [&](const std::string& stage) {
          if (!rclcpp::ok()) {
            return;
          }
          feedback->stage = stage;
          feedback->elapsed_sec = std::chrono::duration<double>(
                                      std::chrono::steady_clock::now() - start)
                                      .count();
          try {
            goal_handle->publish_feedback(feedback);
          } catch (const std::exception& e) {
            RCLCPP_WARN(node->get_logger(),
                        "PlanMotion feedback publish failed: %s", e.what());
          }
        });
  } catch (const std::exception& e) {
    result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    result->error_message =
        std::string("PlanMotion threw exception: ") + e.what();
  } catch (...) {
    result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    result->error_message = "PlanMotion threw an unknown exception.";
  }
  if (rclcpp::ok()) {
    try {
      // Only call canceled() when ROS received a cancel request;
      // shutdown-induced PREEMPTED without is_canceling() must abort.
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else if (result->error_code.val ==
                 moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        goal_handle->succeed(result);
      } else {
        goal_handle->abort(result);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(node->get_logger(),
                  "PlanMotion goal completion ignored on shutdown: %s",
                  e.what());
    }
  }
  goal_pool->EraseFlag(uuid);
}

rclcpp_action::Server<PlanMotionAction>::SharedPtr
RegisterPlanMotionActionServer(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<std::atomic<bool>>& scene_ready,
    const std::shared_ptr<moveit_planning_service::MotionPlanningPipeline>&
        motion_pipeline,
    const std::shared_ptr<MotionGoalWorkerPool>& goal_pool,
    const rclcpp::CallbackGroup::SharedPtr& callback_group) {
  auto handle_goal =
      [scene_ready, goal_pool](
          const rclcpp_action::GoalUUID& uuid,
          const std::shared_ptr<const PlanMotionAction::Goal>& goal) {
        if (!scene_ready->load()) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (goal->target_type >
            PlanMotionAction::Goal::TARGET_TYPE_RELATIVE_CARTESIAN_POSE) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (goal->motion_type > PlanMotionAction::Goal::MOTION_TYPE_JOINT) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        // Register cancel flag before handle_accepted runs so a fast cancel on
        // the Reentrant callback group cannot race ahead of registration.
        if (!goal_pool->RegisterGoal(uuid)) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      };

  auto handle_cancel =
      [goal_pool](const std::shared_ptr<PlanMotionGoalHandle>& goal_handle) {
        goal_pool->RequestCancel(goal_handle->get_goal_id());
        return rclcpp_action::CancelResponse::ACCEPT;
      };

  auto handle_accepted =
      [node, motion_pipeline,
       goal_pool](const std::shared_ptr<PlanMotionGoalHandle>& goal_handle) {
        const rclcpp_action::GoalUUID uuid = goal_handle->get_goal_id();
        const std::shared_ptr<std::atomic<bool>> cancel_flag =
            goal_pool->GetOrRegisterGoal(uuid);
        if (goal_handle->is_canceling()) {
          cancel_flag->store(true);
        }
        const MotionGoalWorkerPool::EnqueueResult enqueue_status =
            goal_pool->Enqueue([node, goal_handle, motion_pipeline, goal_pool,
                                uuid, cancel_flag]() {
              ExecutePlanMotionTask(node, goal_handle, motion_pipeline,
                                    goal_pool, uuid, cancel_flag);
            });
        if (enqueue_status != MotionGoalWorkerPool::EnqueueResult::kEnqueued) {
          if (rclcpp::ok()) {
            auto result = std::make_shared<PlanMotionAction::Result>();
            if (enqueue_status ==
                MotionGoalWorkerPool::EnqueueResult::kShuttingDown) {
              result->error_code.val =
                  moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
              result->error_message = "Planning node is shutting down.";
            } else {
              result->error_code.val =
                  moveit_msgs::msg::MoveItErrorCodes::FAILURE;
              result->error_message = "Motion planning queue is full.";
            }
            try {
              goal_handle->abort(result);
            } catch (const std::exception& e) {
              RCLCPP_WARN(node->get_logger(),
                          "PlanMotion abort after enqueue failure ignored: %s",
                          e.what());
            }
          }
          goal_pool->EraseFlag(uuid);
        }
      };

  return rclcpp_action::create_server<PlanMotionAction>(
      node, "motion_planning/plan_motion", handle_goal, handle_cancel,
      handle_accepted, rcl_action_server_get_default_options(), callback_group);
}

}  // namespace

using PlanGraspsAction = moveit_planning_interfaces::action::PlanGrasps;
using PlanGraspsGoalHandle = rclcpp_action::ServerGoalHandle<PlanGraspsAction>;
using RankedGrasp = moveit_planning_interfaces::msg::RankedGrasp;
using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
using PlanningSceneClient = rclcpp::Client<GetPlanningScene>;

std::optional<std::vector<RankedGrasp>> PlanGraspsForCandidate(
    const PlanGraspsAction::Goal& goal,
    const moveit_planning_interfaces::msg::GraspCandidate& candidate,
    uint32_t candidate_index,
    const std::shared_ptr<moveit_planning_service::GraspPlanningPipeline>&
        grasp_pipeline,
    std::chrono::milliseconds service_call_timeout) {
  PlanGraspsAction::Result candidate_result;
  grasp_pipeline->PlanGrasps(goal, candidate, candidate_index, candidate_result,
                             service_call_timeout);

  if (candidate_result.error_code.val !=
      moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    RCLCPP_WARN(rclcpp::get_logger("moveit_planning_service"),
                "Grasp planning failed for candidate '%s' with error code %d.",
                candidate.target.id.c_str(), candidate_result.error_code.val);

    return std::nullopt;
  }

  return std::move(candidate_result.ranked_grasps);
}

rclcpp_action::GoalResponse handle_plan_grasps_goal(
    const std::shared_ptr<std::atomic<bool>>& scene_ready,
    const rclcpp_action::GoalUUID&,
    const std::shared_ptr<const PlanGraspsAction::Goal>& goal) {
  if (!scene_ready->load()) {
    RCLCPP_WARN(rclcpp::get_logger("moveit_planning_service"),
                "Rejecting grasp planning goal: collision scene is not ready.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->candidates.empty()) {
    RCLCPP_WARN(rclcpp::get_logger("moveit_planning_service"),
                "Rejecting grasp planning goal: candidates cannot be empty.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  for (const auto& candidate : goal->candidates) {
    if (candidate.target.id.empty()) {
      RCLCPP_WARN(rclcpp::get_logger("moveit_planning_service"),
                  "Rejecting grasp planning goal: every candidate must have a "
                  "target ID.");
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("moveit_planning_service"),
              "Accepted grasp planning goal with %zu candidate objects",
              goal->candidates.size());

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handle_plan_grasps_cancel(
    const std::shared_ptr<PlanGraspsGoalHandle>&) {
  RCLCPP_INFO(rclcpp::get_logger("moveit_planning_service"),
              "Received request to cancel grasp planning goal.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void execute_plan_grasps_action(
    const std::shared_ptr<PlanGraspsGoalHandle>& goal_handle,
    const std::shared_ptr<moveit_planning_service::GraspPlanningPipeline>&
        grasp_pipeline,
    std::chrono::milliseconds service_call_timeout) {
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<PlanGraspsAction::Result>();
  auto feedback = std::make_shared<PlanGraspsAction::Feedback>();

  feedback->total_candidates = static_cast<uint32_t>(goal->candidates.size());
  feedback->completed_candidates = 0;

  for (std::size_t candidate_index = 0;
       candidate_index < goal->candidates.size(); ++candidate_index) {
    if (goal_handle->is_canceling()) {
      result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
      goal_handle->canceled(result);
      return;
    }

    auto candidate_grasps =
        PlanGraspsForCandidate(*goal, goal->candidates[candidate_index],
                               static_cast<uint32_t>(candidate_index),
                               grasp_pipeline, service_call_timeout);

    if (!candidate_grasps.has_value()) {
      result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
      goal_handle->abort(result);
      return;
    }

    result->ranked_grasps.insert(result->ranked_grasps.end(),
                                 candidate_grasps->begin(),
                                 candidate_grasps->end());

    feedback->completed_candidates = static_cast<uint32_t>(candidate_index + 1);
    goal_handle->publish_feedback(feedback);
  }

  std::sort(result->ranked_grasps.begin(), result->ranked_grasps.end(),
            [](const RankedGrasp& lhs, const RankedGrasp& rhs) {
              return lhs.grasp.grasp_quality > rhs.grasp.grasp_quality;
            });

  const std::size_t max_num_grasps =
      goal->max_num_grasps > 0 ? static_cast<std::size_t>(goal->max_num_grasps)
                               : 1;

  if (result->ranked_grasps.size() > max_num_grasps) {
    result->ranked_grasps.resize(max_num_grasps);
  }

  if (result->ranked_grasps.empty()) {
    result->error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED;
    goal_handle->abort(result);
    return;
  }

  result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  goal_handle->succeed(result);
}

void handle_plan_grasps_accepted(
    const std::shared_ptr<PlanGraspsGoalHandle>& goal_handle,
    const std::shared_ptr<moveit_planning_service::GraspPlanningPipeline>&
        grasp_pipeline,
    const std::shared_ptr<moveit_planning_service::MoveitSceneSynchronizer>&
        scene_synchronizer,
    std::chrono::milliseconds service_call_timeout) {
  std::thread([goal_handle, grasp_pipeline, scene_synchronizer,
               service_call_timeout]() {
    if (scene_synchronizer) {
      const auto sync_status =
          scene_synchronizer->fetchAndSynchronizeCollisionObjects(std::nullopt);

      if (!sync_status.ok()) {
        RCLCPP_WARN(
            rclcpp::get_logger("moveit_planning_service"),
            "Failed to synchronize collision objects before planning: %s",
            sync_status.message().data());
      }
    }

    execute_plan_grasps_action(goal_handle, grasp_pipeline,
                               service_call_timeout);
  }).detach();
}

double get_double_parameter(const rclcpp::Node::SharedPtr& node,
                            const std::string& name, double default_value) {
  if (!node->has_parameter(name)) {
    return default_value;
  }
  const auto& param = node->get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return param.as_double();
  } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return static_cast<double>(param.as_int());
  }
  return default_value;
}

/**
 * @brief Coordinates in-process collision scene synchronization and verifies
 * MoveIt's planning scene until populated.
 */
std::thread orchestrate_scene_synchronization(
    const rclcpp::Node::SharedPtr& node,
    const PlanningSceneClient::SharedPtr& planning_scene_client,
    const std::shared_ptr<moveit_planning_service::MoveitSceneSynchronizer>&
        scene_synchronizer,
    const std::shared_ptr<std::atomic<bool>>& scene_ready) {
  const double ros_service_call_timeout_sec =
      get_double_parameter(node, "ros_service_call_timeout_sec", 5.0);
  const double retry_interval_sec =
      get_double_parameter(node, "add_collision_retry_interval_sec", 2.0);
  const bool expect_collision_objects =
      node->get_parameter("expect_collision_objects").as_bool();
  const bool use_mock_hardware =
      node->get_parameter("use_mock_hardware").as_bool();

  const auto service_call_timeout = std::chrono::milliseconds(
      static_cast<long long>(ros_service_call_timeout_sec * 1000.0));
  const auto retry_interval = std::chrono::milliseconds(
      static_cast<long long>(retry_interval_sec * 1000.0));

  return std::thread([node, planning_scene_client, scene_synchronizer,
                      scene_ready, service_call_timeout, retry_interval,
                      expect_collision_objects, use_mock_hardware]() {
    if (use_mock_hardware) {
      RCLCPP_INFO(
          node->get_logger(),
          "Running in mock hardware mode. Skipping collision scene wait.");
      scene_ready->store(true);
      return;
    }

    while (rclcpp::ok() && !scene_ready->load()) {
      // Step 1: Ensure MoveIt's move_group node and planning scene service are
      // up
      if (!planning_scene_client->wait_for_service(retry_interval)) {
        RCLCPP_INFO(
            node->get_logger(),
            "Waiting for MoveIt '/get_planning_scene' service (move_group)...");
        continue;
      }

      // Step 2: Trigger in-process scene synchronization if synchronizer is
      // active
      if (scene_synchronizer) {
        RCLCPP_INFO(node->get_logger(),
                    "Synchronizing collision objects to "
                    "MoveIt planning scene in-process...");
        const auto status =
            scene_synchronizer->fetchAndSynchronizeCollisionObjects();
        if (!status.ok()) {
          RCLCPP_WARN(
              node->get_logger(),
              "Failed to fetch collision objects from World service: %s",
              status.ToString().c_str());
        }
      }

      if (!expect_collision_objects) {
        RCLCPP_INFO(node->get_logger(),
                    "'expect_collision_objects' is false. Proceeding without "
                    "collision scene population verification.");
        scene_ready->store(true);
        break;
      }

      // Step 3: Give ROS 2 transport a moment to process collision objects
      std::this_thread::sleep_for(std::chrono::milliseconds(500));

      // Step 4: Query MoveIt's planning scene to verify collision objects and
      // robot state
      auto scene_req =
          std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      scene_req->components.components =
          moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
          moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE;

      auto scene_future = planning_scene_client->async_send_request(scene_req);
      if (scene_future.wait_for(service_call_timeout) ==
          std::future_status::ready) {
        try {
          auto scene_resp = scene_future.get();
          const auto& objects = scene_resp->scene.world.collision_objects;
          const auto& robot_joints =
              scene_resp->scene.robot_state.joint_state.name;

          const bool collision_ok =
              !expect_collision_objects || !objects.empty();
          const bool robot_state_ok =
              use_mock_hardware || !robot_joints.empty();

          if (collision_ok && robot_state_ok) {
            RCLCPP_INFO(node->get_logger(),
                        "Successfully verified MoveIt planning scene ready "
                        "(%zu collision objects, %zu robot state joints)!",
                        objects.size(), robot_joints.size());
            scene_ready->store(true);
            break;
          } else {
            if (!robot_state_ok) {
              RCLCPP_WARN(node->get_logger(),
                          "MoveIt planning scene robot state is not yet "
                          "initialized with joint states. Waiting for "
                          "/joint_states from flowstate_ros_bridge...");
            }
            if (!collision_ok) {
              if (!scene_synchronizer) {
                RCLCPP_WARN(
                    node->get_logger(),
                    "MoveIt planning scene is empty and Scene "
                    "Synchronizer is offline. Retrying in %.1fs... "
                    "(Tip: pass 'use_mock_hardware:=true "
                    "expect_collision_objects:=false' for standalone testing "
                    "without platform services)",
                    retry_interval.count() / 1000.0);
              } else {
                RCLCPP_WARN(node->get_logger(),
                            "MoveIt planning scene is still waiting for "
                            "collision objects. Retrying in %.1fs...",
                            retry_interval.count() / 1000.0);
              }
            }
          }
        } catch (const std::exception& e) {
          RCLCPP_ERROR(node->get_logger(),
                       "Exception querying MoveIt planning scene: %s. Retrying "
                       "in %.1fs...",
                       e.what(), retry_interval.count() / 1000.0);
        }
      } else {
        planning_scene_client->remove_pending_request(scene_future);
        RCLCPP_WARN(
            node->get_logger(),
            "Timeout querying MoveIt planning scene. Retrying in %.1fs...",
            retry_interval.count() / 1000.0);
      }

      std::this_thread::sleep_for(retry_interval);
    }
  });
}

intrinsic_proto::config::RuntimeContext GetRuntimeContext() {
  intrinsic_proto::config::RuntimeContext runtime_context;
  std::ifstream runtime_context_file;
  runtime_context_file.open("/etc/intrinsic/runtime_config.pb",
                            std::ios::binary);
  if (!runtime_context.ParseFromIstream(&runtime_context_file)) {
    // Return default context for running locally
    std::cerr << "Warning: using default RuntimeContext\n";
  }
  return runtime_context;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto runtime_context = GetRuntimeContext();
  intrinsic::MoveItPlanningServiceConfig config;
  const bool has_runtime_config = runtime_context.config().UnpackTo(&config);
  if (!has_runtime_config) {
    RCLCPP_WARN(
        rclcpp::get_logger("moveit_planning_service"),
        "Failed to unpack MoveItPlanningServiceConfig from runtime_config.pb; "
        "using default parameters or CLI arguments.");
  } else if (config.has_robot_config() && !config.robot_config().empty()) {
    RCLCPP_INFO(rclcpp::get_logger("moveit_planning_service"),
                "RuntimeContext configured robot_config: %s",
                config.robot_config().c_str());
  }

  // Determine Zenoh router address
  std::string router_address = config.zenoh_router_address();
  if (router_address.empty()) {
    router_address = "tcp/localhost:7447";
  }
  absl::SetFlag(&FLAGS_zenoh_router, router_address);
  std::string zenoh_config_override =
      "connect/endpoints=[\"" + router_address + "\"]";
  setenv("ZENOH_CONFIG_OVERRIDE", zenoh_config_override.c_str(), 1);
  RCLCPP_INFO(rclcpp::get_logger("moveit_planning_service"),
              "Zenoh router endpoint configured to: %s",
              router_address.c_str());

  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("moveit_planning_node", node_options);

  rcl_interfaces::msg::ParameterDescriptor double_desc;
  double_desc.dynamic_typing = true;

  DeclareParameterIfMissing<std::string>(node, "intrinsic_core_ingress_address",
                                         "localhost:17080");
  DeclareParameterIfMissing<std::string>(node, "zenoh_router_address",
                                         "tcp/localhost:7447");
  DeclareDoubleParameterIfMissing(node, "ros_service_call_timeout_sec", 5.0,
                                  double_desc);
  DeclareDoubleParameterIfMissing(node, "add_collision_retry_interval_sec", 2.0,
                                  double_desc);
  DeclareParameterIfMissing<bool>(node, "expect_collision_objects", true);
  DeclareParameterIfMissing<bool>(node, "use_mock_hardware", false);
  DeclareParameterIfMissing<bool>(node, "publish_world_root_tf", true);
  DeclareParameterIfMissing<bool>(node, "publish_robot_base_tf", true);
  DeclareParameterIfMissing<std::string>(node, "world_tf_prefix", "world");
  DeclareParameterIfMissing<std::string>(node, "robot_base_frame_id",
                                         "ur_module/base_link");
  DeclareParameterIfMissing<std::string>(node, "tf_prefix", "");
  DeclareParameterIfMissing<std::vector<std::string>>(
      node, "strip_tf_prefixes", std::vector<std::string>{""});
  DeclareParameterIfMissing<std::vector<std::string>>(
      node, "excluded_collision_namespaces",
      std::vector<std::string>{"ur_module", "gripper", "camera_mount",
                               "orbbec_camera",
                               "ecat_ft_hal_module_with_adapters_with_sim"});
  DeclareParameterIfMissing<std::vector<std::string>>(
      node, "override_joint_names",
      std::vector<std::string>{"shoulder_pan_joint", "shoulder_lift_joint",
                               "elbow_joint", "wrist_1_joint", "wrist_2_joint",
                               "wrist_3_joint"});
  DeclareDoubleParameterIfMissing(node, "collision_objects_update_rate_hz",
                                  10.0, double_desc);
  DeclareDoubleParameterIfMissing(node, "collision_objects_min_position_delta",
                                  0.001, double_desc);
  DeclareDoubleParameterIfMissing(node, "collision_objects_min_rotation_delta",
                                  0.01, double_desc);
  DeclareDoubleParameterIfMissing(node, "world_sync_interval_sec", 2.0,
                                  double_desc);

  if (has_runtime_config) {
    if (!config.intrinsic_core_ingress_address().empty()) {
      node->set_parameter(
          rclcpp::Parameter("intrinsic_core_ingress_address",
                            config.intrinsic_core_ingress_address()));
    }
    if (!config.zenoh_router_address().empty()) {
      node->set_parameter(rclcpp::Parameter("zenoh_router_address",
                                            config.zenoh_router_address()));
    }
    if (config.has_ros_service_call_timeout_sec()) {
      SetDoubleParameterSafe(node, "ros_service_call_timeout_sec",
                             config.ros_service_call_timeout_sec());
    }
    if (config.has_add_collision_retry_interval_sec()) {
      SetDoubleParameterSafe(node, "add_collision_retry_interval_sec",
                             config.add_collision_retry_interval_sec());
    }
    if (config.has_expect_collision_objects()) {
      node->set_parameter(rclcpp::Parameter("expect_collision_objects",
                                            config.expect_collision_objects()));
    }
    if (config.has_use_mock_hardware()) {
      node->set_parameter(
          rclcpp::Parameter("use_mock_hardware", config.use_mock_hardware()));
    }
    if (config.has_publish_world_root_tf()) {
      node->set_parameter(rclcpp::Parameter("publish_world_root_tf",
                                            config.publish_world_root_tf()));
    }
    if (config.has_publish_robot_base_tf()) {
      node->set_parameter(rclcpp::Parameter("publish_robot_base_tf",
                                            config.publish_robot_base_tf()));
    }
    if (config.has_world_tf_prefix()) {
      node->set_parameter(
          rclcpp::Parameter("world_tf_prefix", config.world_tf_prefix()));
    }
    if (!config.robot_base_frame_id().empty()) {
      node->set_parameter(rclcpp::Parameter("robot_base_frame_id",
                                            config.robot_base_frame_id()));
    }
    if (config.strip_tf_prefix_size() > 0) {
      std::vector<std::string> prefixes(config.strip_tf_prefix().begin(),
                                        config.strip_tf_prefix().end());
      node->set_parameter(rclcpp::Parameter("strip_tf_prefixes", prefixes));
    }
    if (config.excluded_collision_namespaces_size() > 0) {
      std::vector<std::string> excluded(
          config.excluded_collision_namespaces().begin(),
          config.excluded_collision_namespaces().end());
      node->set_parameter(
          rclcpp::Parameter("excluded_collision_namespaces", excluded));
    }
    if (config.has_collision_objects_update_rate_hz()) {
      SetDoubleParameterSafe(node, "collision_objects_update_rate_hz",
                             config.collision_objects_update_rate_hz());
    }
    if (config.has_collision_objects_min_position_delta()) {
      SetDoubleParameterSafe(node, "collision_objects_min_position_delta",
                             config.collision_objects_min_position_delta());
    }
    if (config.has_collision_objects_min_rotation_delta()) {
      SetDoubleParameterSafe(node, "collision_objects_min_rotation_delta",
                             config.collision_objects_min_rotation_delta());
    }
    if (config.has_world_sync_interval_sec()) {
      SetDoubleParameterSafe(node, "world_sync_interval_sec",
                             config.world_sync_interval_sec());
    }
  }

  // Populate strongly-typed config structs from resolved node parameters
  moveit_planning_service::StaticTransformsConfig tf_config;
  tf_config.publish_world_root_tf =
      node->get_parameter("publish_world_root_tf").as_bool();
  tf_config.publish_robot_base_tf =
      node->get_parameter("publish_robot_base_tf").as_bool();
  const std::string world_prefix =
      node->get_parameter("world_tf_prefix").as_string();
  tf_config.world_frame = world_prefix.empty() ? "world" : world_prefix;
  tf_config.robot_base_frame =
      node->get_parameter("robot_base_frame_id").as_string();

  moveit_planning_service::MoveitSceneSynchronizerConfig sync_config;
  sync_config.tf_prefix = node->get_parameter("tf_prefix").as_string();
  sync_config.strip_tf_prefixes =
      node->get_parameter("strip_tf_prefixes").as_string_array();
  sync_config.excluded_collision_namespaces =
      node->get_parameter("excluded_collision_namespaces").as_string_array();
  sync_config.collision_objects_update_rate_hz =
      get_double_parameter(node, "collision_objects_update_rate_hz", 10.0);
  sync_config.collision_objects_min_position_delta =
      get_double_parameter(node, "collision_objects_min_position_delta", 0.001);
  sync_config.collision_objects_min_rotation_delta =
      get_double_parameter(node, "collision_objects_min_rotation_delta", 0.01);
  sync_config.world_sync_interval_sec =
      get_double_parameter(node, "world_sync_interval_sec", 2.0);

  const bool use_mock_hardware =
      node->get_parameter("use_mock_hardware").as_bool();

  // Broadcast static transforms when not running in mock hardware
  // mode. (In mock hardware mode, static_virtual_joint_tfs publishes world ->
  // base_link).
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster =
      nullptr;
  if (!use_mock_hardware) {
    static_broadcaster =
        moveit_planning_service::PublishStaticTransforms(node, tf_config);
  }

  // Initialize Scene Synchronizer and ObjectWorld stub if not using mock
  // hardware
  std::shared_ptr<moveit_planning_service::MoveitSceneSynchronizer>
      scene_synchronizer = nullptr;
  std::shared_ptr<intrinsic_proto::world::ObjectWorldService::StubInterface>
      object_world_stub;
  if (!use_mock_hardware) {
    std::string ingress_addr =
        node->get_parameter("intrinsic_core_ingress_address").as_string();
    if (ingress_addr.empty()) {
      ingress_addr = "localhost:17080";
    }

    std::string zenoh_router =
        node->get_parameter("zenoh_router_address").as_string();
    if (zenoh_router.empty()) {
      zenoh_router = "tcp/localhost:7447";
    }
    absl::SetFlag(&FLAGS_zenoh_router, zenoh_router);
    std::string zenoh_override = "connect/endpoints=[\"" + zenoh_router + "\"]";
    setenv("ZENOH_CONFIG_OVERRIDE", zenoh_override.c_str(), 1);

    RCLCPP_INFO(node->get_logger(),
                "Connecting to Ingress at '%s' (zenoh: '%s')...",
                ingress_addr.c_str(), zenoh_router.c_str());

    auto pubsub = std::make_shared<intrinsic::PubSub>(node->get_name());
    auto world = std::make_shared<flowstate_ros_bridge::World>(
        pubsub, ingress_addr, ingress_addr);

    auto world_status = world->connect();
    if (!world_status.ok()) {
      RCLCPP_WARN(node->get_logger(),
                  "Failed to connect to Ingress at '%s': %s. "
                  "Operating in offline/standalone mode.",
                  ingress_addr.c_str(), world_status.ToString().c_str());
      RCLCPP_WARN(node->get_logger(),
                  "Platform connection unavailable. For standalone testing "
                  "without platform services, launch with "
                  "'use_mock_hardware:=true expect_collision_objects:=false'.");
    } else {
      scene_synchronizer =
          std::make_shared<moveit_planning_service::MoveitSceneSynchronizer>();
      if (!scene_synchronizer->initialize(node, world, sync_config)) {
        RCLCPP_ERROR(node->get_logger(),
                     "Failed to initialize MoveIt Scene Synchronizer!");
        scene_synchronizer.reset();
      } else {
        const absl::StatusOr<std::shared_ptr<grpc::Channel>> channel =
            intrinsic::connect::GrpcChannel(ingress_addr)
                .WithTimeout(absl::Seconds(10))
                .WithUnlimitedMessageSizeChannelArgs()
                .WithChannelCredentials(grpc::InsecureChannelCredentials())
                .Connect();
        if (channel.ok()) {
          object_world_stub =
              intrinsic_proto::world::ObjectWorldService::NewStub(*channel);
        } else {
          RCLCPP_WARN(
              node->get_logger(),
              "Failed to connect ObjectWorld stub for MotionPlanningPipeline: "
              "%s",
              channel.status().ToString().c_str());
        }
      }
    }
  }

  auto scene_ready = std::make_shared<std::atomic<bool>>(false);

  // Dedicated callback group & executor for /get_planning_scene queries
  auto planning_scene_callback_group = node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);

  auto planning_scene_client =
      node->create_client<moveit_msgs::srv::GetPlanningScene>(
          "/get_planning_scene", rclcpp::ServicesQoS(),
          planning_scene_callback_group);

  auto planning_scene_executor =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  planning_scene_executor->add_callback_group(planning_scene_callback_group,
                                              node->get_node_base_interface());

  std::thread planning_scene_executor_thread(
      [planning_scene_executor]() { planning_scene_executor->spin(); });

  // Construct one shared RobotModelLoader kept alive for the node lifetime
  // so kinematics_loader_ plugins stay loaded across both pipelines.
  std::shared_ptr<robot_model_loader::RobotModelLoader> shared_model_loader;
  moveit::core::RobotModelConstPtr shared_robot_model;
  if (node->has_parameter("robot_description")) {
    try {
      shared_model_loader =
          std::make_shared<robot_model_loader::RobotModelLoader>(
              node, "robot_description");
      shared_robot_model = shared_model_loader->getModel();
    } catch (const std::exception& e) {
      RCLCPP_WARN(node->get_logger(),
                  "Failed to load shared RobotModel at startup: %s", e.what());
    }
  }

  // Separate callback groups for motion planning and grasp planning.
  auto motion_action_callback_group =
      node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto grasp_action_callback_group =
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto grasp_pipeline =
      std::make_shared<moveit_planning_service::GraspPlanningPipeline>(
          node, planning_scene_client, shared_robot_model, shared_model_loader);

  moveit_planning_service::MotionPlanningPipelineConfig motion_config;
  motion_config.use_mock_hardware = use_mock_hardware;
  motion_config.publish_robot_base_tf = tf_config.publish_robot_base_tf;
  motion_config.strip_tf_prefixes = sync_config.strip_tf_prefixes;
  motion_config.excluded_collision_namespaces =
      sync_config.excluded_collision_namespaces;
  motion_config.canonical_joint_names =
      node->get_parameter("override_joint_names").as_string_array();
  motion_config.ros_service_call_timeout_sec =
      get_double_parameter(node, "ros_service_call_timeout_sec", 5.0);

  auto motion_pipeline =
      std::make_shared<moveit_planning_service::MotionPlanningPipeline>(
          node, planning_scene_client, scene_synchronizer, object_world_stub,
          motion_config, shared_robot_model, shared_model_loader);
  if (const absl::Status init_status = motion_pipeline->InitializePipelines();
      !init_status.ok()) {
    RCLCPP_WARN(node->get_logger(),
                "Eager MotionPlanningPipeline initialization failed: %s",
                std::string(init_status.message()).c_str());
  }
  auto goal_pool = std::make_shared<MotionGoalWorkerPool>(
      /*num_workers=*/4, /*max_pending_goals=*/16);

  const rclcpp_action::Server<PlanMotionAction>::SharedPtr
      motion_action_server = RegisterPlanMotionActionServer(
          node, scene_ready, motion_pipeline, goal_pool,
          motion_action_callback_group);

  auto grasp_action_server = rclcpp_action::create_server<PlanGraspsAction>(
      node, "grasp_planning/plan_grasps",
      [scene_ready](const rclcpp_action::GoalUUID& uuid,
                    const std::shared_ptr<const PlanGraspsAction::Goal>& goal) {
        return handle_plan_grasps_goal(scene_ready, uuid, goal);
      },
      [](const std::shared_ptr<PlanGraspsGoalHandle>& goal_handle) {
        return handle_plan_grasps_cancel(goal_handle);
      },
      [node, grasp_pipeline, scene_synchronizer](
          const std::shared_ptr<PlanGraspsGoalHandle>& goal_handle) {
        double timeout_sec = 5.0;
        node->get_parameter("ros_service_call_timeout_sec", timeout_sec);
        const auto service_call_timeout = std::chrono::milliseconds(
            static_cast<int64_t>(timeout_sec * 1000.0));

        handle_plan_grasps_accepted(goal_handle, grasp_pipeline,
                                    scene_synchronizer, service_call_timeout);
      },
      rcl_action_server_get_default_options(), grasp_action_callback_group);

  RCLCPP_INFO(node->get_logger(), "MoveIt Planning Service started.");
  RCLCPP_INFO(node->get_logger(), "Ready to receive requests at:");
  RCLCPP_INFO(node->get_logger(), " - motion_planning/plan_motion (action)");
  RCLCPP_INFO(node->get_logger(), " - grasp_planning/plan_grasps (action)");
  RCLCPP_INFO(node->get_logger(), " - ~/sync_collision_objects");

  auto sync_thread = orchestrate_scene_synchronization(
      node, planning_scene_client, scene_synchronizer, scene_ready);

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    /*number_of_threads=*/4);
  executor.add_node(node);
  executor.spin();

  goal_pool->CancelAllAndShutdown();

  // Signal shutdown to synchronizer loop and cancel secondary executor
  scene_ready->store(true);
  planning_scene_executor->cancel();

  if (sync_thread.joinable()) {
    sync_thread.join();
  }
  if (planning_scene_executor_thread.joinable()) {
    planning_scene_executor_thread.join();
  }

  rclcpp::shutdown();
  return 0;
}
