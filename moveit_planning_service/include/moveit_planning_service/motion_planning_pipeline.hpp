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

#ifndef MOVEIT_PLANNING_SERVICE_MOTION_PLANNING_PIPELINE_HPP_
#define MOVEIT_PLANNING_SERVICE_MOTION_PLANNING_PIPELINE_HPP_

#include <Eigen/Geometry>
#include <atomic>
#include <cstdint>
#include <functional>
#include <geometry_msgs/msg/pose.hpp>
#include <memory>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_interface/planning_request_adapter.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_planning_interfaces/action/plan_motion.hpp>
#include <mutex>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <unordered_map>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "intrinsic/world/proto/object_world_service.grpc.pb.h"
#include "moveit_planning_service/moveit_scene_synchronizer.hpp"

namespace moveit_planning_service {

struct MotionPlanningPipelineConfig {
  bool use_mock_hardware = false;
  bool publish_robot_base_tf = true;
  std::string default_group_name = "ur_manipulator";
  std::string default_eef_group_name = "hand";
  std::string default_tool_frame = "hande_tcp";
  std::string default_robot_object_name = "ur_module";
  std::vector<std::string> strip_tf_prefixes = {""};
  std::vector<std::string> excluded_collision_namespaces = {
      "ur_module", "gripper", "camera_mount", "orbbec_camera",
      "ecat_ft_hal_module_with_adapters_with_sim"};
  std::vector<std::string> canonical_joint_names = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  double ros_service_call_timeout_sec = 5.0;
  // Uniform robot-vs-world collision padding (meters) applied to all non-root
  // robot links so OMPL/Pilz keep margin from obstacles and enclosure walls
  // without causing the mounted base_link to collide with the table.
  double robot_collision_padding_m = 0.005;
  // Topic for RViz DisplayTrajectory previews of validated live ("world")
  // plans. Leave empty to disable publishing.
  std::string display_planned_path_topic = "/display_planned_path";
};

struct CollisionAliasNames {
  std::string robot_object_name;
  std::string arm_group_name;
};

using StageFeedbackCallback = std::function<void(const std::string& stage)>;

struct WorldJointPositionLimits {
  std::vector<double> min_positions;
  std::vector<double> max_positions;
};

class MotionPlanningPipeline {
 public:
  using PlanMotionAction = moveit_planning_interfaces::action::PlanMotion;
  using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
  using PlanningSceneClient = rclcpp::Client<GetPlanningScene>;
  using ObjectWorldStub =
      intrinsic_proto::world::ObjectWorldService::StubInterface;

  MotionPlanningPipeline(
      rclcpp::Node::SharedPtr node,
      PlanningSceneClient::SharedPtr planning_scene_client,
      std::shared_ptr<MoveitSceneSynchronizer> scene_synchronizer,
      std::shared_ptr<ObjectWorldStub> object_world_stub,
      MotionPlanningPipelineConfig config,
      moveit::core::RobotModelConstPtr robot_model = nullptr,
      std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader =
          nullptr);

  moveit::core::RobotModelConstPtr GetRobotModel();

  /**
   * @brief Eagerly initializes the motion_ompl and pilz planning plugins on the
   * startup thread before spinning so plugin parameter reads never race with
   * concurrent MTC grasp threads.
   */
  absl::Status InitializePipelines();

  /**
   * @brief Returns the cached immutable robot-only base PlanningScene used to
   * spawn per-request child scenes via diff().
   */
  planning_scene::PlanningSceneConstPtr GetBaseScene();

  /**
   * @brief Computes a collision-free geometric joint path for a single goal.
   *
   * Creates a child scene via base_scene_->diff(), snapshots goal.world_id
   * (connected) or /get_planning_scene via usePlanningSceneMsg (mock), solves
   * using per-request PlanningContextPtr instances with geometric-only adapters
   * or Cartesian interpolation, and remaps waypoints into canonical ICON order.
   */
  void PlanMotion(const PlanMotionAction::Goal& goal,
                  PlanMotionAction::Result& result,
                  const std::atomic<bool>& cancel_requested,
                  const StageFeedbackCallback& feedback_cb = nullptr);

  /**
   * @brief Applies global collision disable
   * (CollisionDetectorAllocatorAllValid) or pairwise Intrinsic alias exclusions
   * to a per-request PlanningScene.
   */
  void ApplyCollisionExclusions(
      const PlanMotionAction::Goal& goal,
      const moveit::core::RobotModelConstPtr& robot_model,
      const std::string& arm_group_name, planning_scene::PlanningScene& scene,
      const std::unordered_map<std::string, std::string>& id_to_scene_names =
          {}) const;

  /**
   * @brief Runs a single PlanningContextPtr solve with isolated per-request
   * cancellation (calls only context->terminate(), never PlannerManager).
   */
  static absl::Status SolvePlanningContext(
      const planning_interface::PlanningContextPtr& context,
      const std::atomic<bool>& cancel_requested,
      planning_interface::MotionPlanResponse& res, int32_t& out_moveit_code);

  /**
   * @brief Validates interpolated joint states along a trajectory at most
   * max_joint_step_rad apart to close discrete Pilz collision gaps.
   */
  static absl::Status ValidateTrajectoryDenseCollisions(
      const planning_scene::PlanningScene& scene,
      const robot_trajectory::RobotTrajectory& trajectory,
      const moveit::core::JointModelGroup* arm_jmg, double max_joint_step_rad,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  /**
   * @brief Expands an Intrinsic object name, object/entity ID, SRDF group name,
   * or MoveIt link name into MoveIt ACM entry identifiers present in the model
   * or scene.
   */
  static std::vector<std::string> ExpandCollisionEntryNames(
      const std::string& raw_name,
      const moveit::core::RobotModelConstPtr& robot_model,
      const planning_scene::PlanningScene& scene,
      const CollisionAliasNames& aliases,
      const std::unordered_map<std::string, std::string>& id_to_scene_names =
          {});

  /**
   * @brief Extracts geometric waypoints in canonical joint order into a
   * JointTrajectory (timing and dynamics fields are left empty and unused) and
   * drops consecutive duplicates within epsilon_rad (L-infinity norm).
   */
  static absl::Status ExtractCanonicalGeometricWaypoints(
      const robot_trajectory::RobotTrajectory& trajectory,
      const std::vector<std::string>& canonical_joint_names,
      trajectory_msgs::msg::JointTrajectory& out_trajectory,
      double epsilon_rad = 1e-6);

  /**
   * @brief Validates every waypoint in trajectory against ObjectWorld
   * application joint position limits. Returns OK when limits are empty or all
   * waypoints lie within bounds.
   */
  static absl::Status ValidateTrajectoryJointLimits(
      const trajectory_msgs::msg::JointTrajectory& trajectory,
      const WorldJointPositionLimits& limits);

  /**
   * @brief Validates scene's current start state against ObjectWorld
   * application joint position limits. Clamps boundary sensor noise within
   * clamp_tolerance_rad onto [min, max] and returns InvalidArgumentError on
   * larger violations.
   */
  static absl::Status ValidateAndClampStartJointLimits(
      planning_scene::PlanningScene& scene,
      const std::vector<std::string>& canonical_joint_names,
      const WorldJointPositionLimits& limits,
      double clamp_tolerance_rad = 1e-4);

  /**
   * @brief Appends joint path constraints for any canonical joint whose
   * ObjectWorld application bounds are strictly tighter than the RobotModel's
   * static limits.
   */
  static void PopulateWorldJointPathConstraints(
      const moveit::core::RobotModelConstPtr& robot_model,
      const std::vector<std::string>& canonical_joint_names,
      const WorldJointPositionLimits& limits,
      planning_interface::MotionPlanRequest& req);

  /**
   * @brief Computes base_link_T_root from ObjectWorld root_T_robot_base and the
   * configured 180-degree Z static transform.
   *
   * ObjectWorld expresses obstacles and Cartesian targets in `root`, whereas
   * MoveIt plans in `base_link` (which is rotated 180 degrees around Z from
   * `robot_base_frame` when `publish_robot_base_tf` is true, matching
   * `PublishStaticTransforms`). Computing this transform directly from
   * ObjectWorld keeps per-request planning accurate for both live and preview
   * worlds without relying on `/tf`.
   */
  static Eigen::Isometry3d ComputeBaseLinkTRoot(
      const Eigen::Isometry3d& root_t_robot_base, bool publish_robot_base_tf);

  /**
   * @brief Converts a geometry_msgs::msg::Pose to Eigen::Isometry3d, treating
   * a zero-norm quaternion as identity.
   */
  static Eigen::Isometry3d PoseMsgToIsometry(
      const geometry_msgs::msg::Pose& pose);

  static geometry_msgs::msg::Pose IsometryToPoseMsg(
      const Eigen::Isometry3d& iso);

  static double MaxStateJointDelta(const moveit::core::RobotState& state_a,
                                   const moveit::core::RobotState& state_b,
                                   const std::vector<int>& var_indices);

 private:
  struct SceneBuildResult {
    planning_scene::PlanningScenePtr scene;
    Eigen::Isometry3d base_link_t_root = Eigen::Isometry3d::Identity();
    WorldJointPositionLimits world_joint_limits;
    // Maps ObjectWorld object IDs -> short_name and entity IDs -> scene IDs.
    std::unordered_map<std::string, std::string> id_to_scene_names;
  };

  struct LoadedPipeline {
    std::string name;
    std::vector<planning_interface::PlannerManagerPtr> planners;
    std::vector<planning_interface::PlanningRequestAdapterConstPtr>
        request_adapters;
    std::vector<planning_interface::PlanningResponseAdapterConstPtr>
        response_adapters;
  };

  struct PreparedPlanContext {
    moveit::core::RobotModelConstPtr robot_model;
    planning_scene::PlanningScenePtr scene;
    const moveit::core::JointModelGroup* arm_jmg = nullptr;
    const moveit::core::LinkModel* tool_link = nullptr;
    Eigen::Isometry3d link_offset = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d base_link_t_moving_target = Eigen::Isometry3d::Identity();
    bool has_cartesian_target = false;
    WorldJointPositionLimits world_joint_limits;
    planning_interface::MotionPlanRequest req;
  };

  absl::StatusOr<SceneBuildResult> BuildSceneForRequest(
      const PlanMotionAction::Goal& goal,
      const planning_scene::PlanningSceneConstPtr& base_scene);

  absl::Status PopulateSceneFromObjectWorld(
      const PlanMotionAction::Goal& goal,
      const moveit::core::RobotModelConstPtr& robot_model,
      SceneBuildResult& out);

  absl::Status PopulateSceneFromMoveGroup(
      const PlanMotionAction::Goal& goal,
      const moveit::core::RobotModelConstPtr& robot_model,
      SceneBuildResult& out);

  absl::StatusOr<std::shared_ptr<LoadedPipeline>> GetOrCreatePipeline(
      const std::string& pipeline_name,
      const moveit::core::RobotModelConstPtr& robot_model);

  void EnsurePluginLoadersInitializedLocked();

  absl::StatusOr<std::shared_ptr<LoadedPipeline>> LoadPipelineLocked(
      const std::string& pipeline_name,
      const moveit::core::RobotModelConstPtr& robot_model,
      const std::vector<std::string>& planner_plugins,
      const std::vector<std::string>& request_adapter_names);

  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> PlanWithPipeline(
      const std::shared_ptr<LoadedPipeline>& pipeline,
      const planning_scene::PlanningSceneConstPtr& scene,
      const planning_interface::MotionPlanRequest& req,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> PlanLinearCartesian(
      const planning_scene::PlanningSceneConstPtr& scene,
      const moveit::core::JointModelGroup* arm_jmg,
      const moveit::core::LinkModel* link,
      const Eigen::Isometry3d& base_link_t_target,
      const Eigen::Isometry3d& link_offset, double step_m,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  static std::string FormatCollidingPairs(
      const planning_scene::PlanningScene& scene,
      const moveit::core::RobotState& state, const std::string& group_name);

  absl::StatusOr<PreparedPlanContext> PreparePlanContext(
      const PlanMotionAction::Goal& goal,
      const std::atomic<bool>& cancel_requested,
      const StageFeedbackCallback& feedback_cb, int32_t& out_moveit_code);

  absl::Status PopulateContextToolAndGoal(const PlanMotionAction::Goal& goal,
                                          const std::string& arm_group,
                                          const Eigen::Isometry3d& base_t_root,
                                          PreparedPlanContext& ctx,
                                          int32_t& out_moveit_code);

  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> TryPlanWithPilzLin(
      const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> ExecuteLinearMotionPlan(
      const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  absl::Status ValidatePilzTrajectory(
      const PreparedPlanContext& ctx,
      const robot_trajectory::RobotTrajectory& trajectory,
      const std::atomic<bool>& cancel_requested,
      int32_t& out_moveit_code) const;

  absl::StatusOr<robot_trajectory::RobotTrajectoryPtr> ExecuteFreeMotionPlan(
      const PlanMotionAction::Goal& goal, PreparedPlanContext& ctx,
      const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code);

  void PublishDisplayTrajectory(
      const PlanMotionAction::Goal& goal, const PreparedPlanContext& ctx,
      const robot_trajectory::RobotTrajectory& trajectory) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr
      display_path_pub_;
  PlanningSceneClient::SharedPtr planning_scene_client_;
  std::shared_ptr<MoveitSceneSynchronizer> scene_synchronizer_;
  std::shared_ptr<ObjectWorldStub> object_world_stub_;
  MotionPlanningPipelineConfig config_;

  // Declare robot_model_loader_ before robot_model_ and base_scene_ so
  // kinematics solver plugins stay loaded while robot_model_ is alive.
  mutable std::mutex robot_model_mutex_;
  std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
  moveit::core::RobotModelConstPtr robot_model_;
  planning_scene::PlanningSceneConstPtr base_scene_;

  // Declare pluginlib ClassLoaders before pipelines_ so all plugin instances
  // are destroyed before their shared libraries unload.
  mutable std::mutex pipelines_mutex_;
  std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>>
      planner_loader_;
  std::unique_ptr<
      pluginlib::ClassLoader<planning_interface::PlanningRequestAdapter>>
      request_adapter_loader_;
  std::unique_ptr<
      pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter>>
      response_adapter_loader_;
  std::unordered_map<std::string, std::shared_ptr<LoadedPipeline>> pipelines_;
};

}  // namespace moveit_planning_service

#endif  // MOVEIT_PLANNING_SERVICE_MOTION_PLANNING_PIPELINE_HPP_
