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

#include <geometric_shapes/shapes.h>
#include <grpcpp/grpcpp.h>
#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <memory>
#include <moveit/collision_detection/allvalid/collision_detector_allocator_allvalid.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/utils/eigen_test_utils.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <sstream>
#include <string>
#include <thread>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <vector>

#include "intrinsic/math/proto_conversion.h"
#include "intrinsic/world/objects/object_world_ids.h"
#include "intrinsic/world/proto/object_world_service.grpc.pb.h"

namespace moveit_planning_service {
namespace {

using MoveItErrorCodes = moveit_msgs::msg::MoveItErrorCodes;
using DisplayTrajectory = moveit_msgs::msg::DisplayTrajectory;
using JointTrajectory = trajectory_msgs::msg::JointTrajectory;
using JointTrajectoryPoint = trajectory_msgs::msg::JointTrajectoryPoint;
using RobotModelPtr = ::moveit::core::RobotModelPtr;
using RobotState = moveit::core::RobotState;
using JointModelGroup = moveit::core::JointModelGroup;
using ObjectWorldService = intrinsic_proto::world::ObjectWorldService;
using WorldObjectProto = intrinsic_proto::world::Object;
using WorldObjectType = intrinsic_proto::world::ObjectType;
using EigenQuaterniond = intrinsic::eigenmath::Quaterniond;
using SingleThreadedExecutor = rclcpp::executors::SingleThreadedExecutor;

// Real cell model loader using xacro (loadTestingRobotModel cannot parse
// xacro).
RobotModelPtr LoadCellRobotModel(const std::string& cell_name) {
  const std::filesystem::path share_dir(
      ament_index_cpp::get_package_share_directory(cell_name +
                                                   "_moveit_config"));
  const auto xacro_path = share_dir / "config" / (cell_name + ".urdf.xacro");
  const auto srdf_path = share_dir / "config" / (cell_name + ".srdf");

  std::array<char, 4096> buf{};
  std::string urdf_xml;
  FILE* pipe = popen(("xacro '" + xacro_path.string() + "'").c_str(), "r");
  if (!pipe) {
    return nullptr;
  }
  while (fgets(buf.data(), static_cast<int>(buf.size()), pipe) != nullptr) {
    urdf_xml.append(buf.data());
  }
  if (pclose(pipe) != 0 || urdf_xml.empty()) {
    return nullptr;
  }
  const auto urdf_model = urdf::parseURDF(urdf_xml);
  if (!urdf_model) {
    return nullptr;
  }
  std::ifstream ifs(srdf_path);
  std::ostringstream oss;
  oss << ifs.rdbuf();
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!srdf_model->initString(*urdf_model, oss.str())) {
    return nullptr;
  }
  return std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
}

RobotModelPtr LoadOmtsRobotModel() { return LoadCellRobotModel("omts"); }

// Fast in-memory 2-DOF arm for synthetic unit tests (no xacro invocation).
// Collision box lives only on link2 at radius 0.5 m to avoid adjacent-link
// self-collisions in synthetic tests.
RobotModelPtr BuildSyntheticArmModel() {
  moveit::core::RobotModelBuilder builder("synthetic_arm", "base_link");
  geometry_msgs::msg::Pose identity;
  identity.orientation.w = 1.0;
  geometry_msgs::msg::Pose link2_origin = identity;
  link2_origin.position.x = 0.5;
  builder.addChain("base_link->link1->link2", "revolute",
                   {identity, link2_origin}, urdf::Vector3(0.0, 0.0, 1.0));
  builder.addCollisionBox("link2", {0.08, 0.08, 0.08}, identity);
  builder.addGroupChain("base_link", "link2", "arm");
  EXPECT_TRUE(builder.isValid());
  return builder.build();
}

class BlockingFakePlanningContext : public planning_interface::PlanningContext {
 public:
  explicit BlockingFakePlanningContext(const std::string& name)
      : planning_interface::PlanningContext(name, "arm") {}

  void solve(planning_interface::MotionPlanResponse& res) override {
    std::unique_lock<std::mutex> lock(mu_);
    started_ = true;
    cv_.notify_all();
    cv_.wait(lock, [this]() { return terminated_ || released_; });
    res.error_code.val =
        terminated_ ? MoveItErrorCodes::PREEMPTED : MoveItErrorCodes::SUCCESS;
  }

  void solve(planning_interface::MotionPlanDetailedResponse& /*res*/) override {
  }

  bool terminate() override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      terminated_ = true;
      terminated_count_.fetch_add(1);
    }
    cv_.notify_all();
    return true;
  }

  void clear() override {}

  void WaitUntilStarted() {
    std::unique_lock<std::mutex> lock(mu_);
    cv_.wait(lock, [this]() { return started_; });
  }

  void Release() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      released_ = true;
    }
    cv_.notify_all();
  }

  int terminated_count() const { return terminated_count_.load(); }

 private:
  std::mutex mu_;
  std::condition_variable cv_;
  bool started_ = false;
  bool terminated_ = false;
  bool released_ = false;
  std::atomic<int> terminated_count_{0};
};

TEST(MotionPlanningPipelineTest, ComputeBaseLinkTRootAppliesYawAndInverts) {
  Eigen::Isometry3d root_t_ur = Eigen::Isometry3d::Identity();
  root_t_ur.translation() = Eigen::Vector3d(0.0, -0.09, 1.02);

  const Eigen::Isometry3d base_t_root =
      MotionPlanningPipeline::ComputeBaseLinkTRoot(
          root_t_ur, /*publish_robot_base_tf=*/true);

  Eigen::Isometry3d expected = Eigen::Isometry3d::Identity();
  expected.linear() =
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  expected.translation() = Eigen::Vector3d(0.0, -0.09, -1.02);
  EXPECT_EIGEN_NEAR(base_t_root, expected, 1e-9);

  // Point at ur_module origin maps to base_link origin.
  const Eigen::Vector3d p_base =
      base_t_root * Eigen::Vector3d(0.0, -0.09, 1.02);
  EXPECT_NEAR(p_base.norm(), 0.0, 1e-9);

  // +X in root maps to -X in base_link after 180 deg yaw.
  const Eigen::Vector3d x_base =
      base_t_root * Eigen::Vector3d(1.0, -0.09, 1.02);
  EXPECT_EIGEN_NEAR(x_base, Eigen::Vector3d(-1.0, 0.0, 0.0), 1e-9);
}

TEST(MotionPlanningPipelineTest,
     ComputeBaseLinkTRootWithoutRobotBaseTfOnlyInverts) {
  Eigen::Isometry3d root_t_ur = Eigen::Isometry3d::Identity();
  root_t_ur.translation() = Eigen::Vector3d(0.25, -0.5, 1.0);

  const Eigen::Isometry3d base_t_root =
      MotionPlanningPipeline::ComputeBaseLinkTRoot(
          root_t_ur, /*publish_robot_base_tf=*/false);

  EXPECT_EIGEN_NEAR(base_t_root, root_t_ur.inverse(), 1e-9);
  const Eigen::Vector3d x_base = base_t_root * Eigen::Vector3d(1.25, -0.5, 1.0);
  EXPECT_EIGEN_NEAR(x_base, Eigen::Vector3d(1.0, 0.0, 0.0), 1e-9);
}

TEST(MotionPlanningPipelineTest, PoseMsgToIsometryDefaultsZeroQuatToIdentity) {
  geometry_msgs::msg::Pose msg;
  msg.position.x = 0.25;
  msg.position.y = -0.10;
  msg.position.z = 0.50;
  // Orientation left all zeros.
  const Eigen::Isometry3d iso = MotionPlanningPipeline::PoseMsgToIsometry(msg);
  Eigen::Isometry3d expected = Eigen::Isometry3d::Identity();
  expected.translation() = Eigen::Vector3d(0.25, -0.10, 0.50);
  EXPECT_EIGEN_NEAR(iso, expected, 1e-9);
}

TEST(MotionPlanningPipelineTest,
     ExpandCollisionEntryNamesHandlesGroupsAliasesAndPrefixes) {
  for (const std::string& cell_name :
       {std::string("omts"), std::string("lab_bb_01")}) {
    SCOPED_TRACE("cell=" + cell_name);
    const auto robot_model = LoadCellRobotModel(cell_name);
    ASSERT_NE(robot_model, nullptr);

    planning_scene::PlanningScene scene(robot_model);
    scene.getWorldNonConst()->addToObject(
        "raw_stock_2x3x5/whole", Eigen::Isometry3d::Identity(),
        {std::make_shared<const shapes::Box>(0.05, 0.12, 0.07)},
        {Eigen::Isometry3d::Identity()});
    scene.getWorldNonConst()->addToObject(
        "base/part", Eigen::Isometry3d::Identity(),
        {std::make_shared<const shapes::Box>(0.05, 0.05, 0.05)},
        {Eigen::Isometry3d::Identity()});

    const CollisionAliasNames aliases{"ur_module", "ur_manipulator"};
    const auto gripper_links =
        MotionPlanningPipeline::ExpandCollisionEntryNames(
            "gripper", robot_model, scene, aliases);
    for (const std::string& expected :
         {"hande_hande_base_link", "gripper_base_link",
          "hande_hande_finger_link_l", "hande_hande_finger_link_r"}) {
      EXPECT_NE(std::find(gripper_links.begin(), gripper_links.end(), expected),
                gripper_links.end())
          << "Missing gripper link " << expected;
    }

    const auto camera_links = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "orbbec_camera", robot_model, scene, aliases);
    EXPECT_NE(std::find(camera_links.begin(), camera_links.end(),
                        "orbbec_camera_link"),
              camera_links.end());
    EXPECT_NE(std::find(camera_links.begin(), camera_links.end(),
                        "orbbec_camera_mesh_centroid_frame"),
              camera_links.end());

    const auto mount_links = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "camera_mount", robot_model, scene, aliases);
    EXPECT_NE(
        std::find(mount_links.begin(), mount_links.end(), "camera_mount_link"),
        mount_links.end());

    const auto arm_links = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "ur_module", robot_model, scene, aliases);
    EXPECT_NE(std::find(arm_links.begin(), arm_links.end(), "forearm_link"),
              arm_links.end());

    const auto stock_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "raw_stock_2x3x5", robot_model, scene, aliases);
    ASSERT_EQ(stock_ids.size(), 1u);
    EXPECT_EQ(stock_ids[0], "raw_stock_2x3x5/whole");

    const auto mapped_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "obj-id-123", robot_model, scene, aliases,
        {{"obj-id-123", "raw_stock_2x3x5"}});
    ASSERT_EQ(mapped_ids.size(), 1u);
    EXPECT_EQ(mapped_ids[0], "raw_stock_2x3x5/whole");

    // Leading '/' is stripped and empty / "/" inputs return empty.
    const auto slashed_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "/raw_stock_2x3x5", robot_model, scene, aliases);
    ASSERT_EQ(slashed_ids.size(), 1u);
    EXPECT_EQ(slashed_ids[0], "raw_stock_2x3x5/whole");
    EXPECT_TRUE(MotionPlanningPipeline::ExpandCollisionEntryNames(
                    "", robot_model, scene, aliases)
                    .empty());
    EXPECT_TRUE(MotionPlanningPipeline::ExpandCollisionEntryNames(
                    "/", robot_model, scene, aliases)
                    .empty());

    // Attached bodies expand by exact name or '<name>/' prefix.
    scene.getCurrentStateNonConst().attachBody(
        "held_part/body", Eigen::Isometry3d::Identity(),
        {std::make_shared<const shapes::Box>(0.04, 0.04, 0.04)},
        EigenSTL::vector_Isometry3d{Eigen::Isometry3d::Identity()},
        std::set<std::string>{"hande_hande_base_link"}, "flange");
    const auto attached_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "held_part", robot_model, scene, aliases);
    ASSERT_EQ(attached_ids.size(), 1u);
    EXPECT_EQ(attached_ids[0], "held_part/body");

    // Scene stems that share URDF link prefixes must not whitelist robot links.
    const auto base_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
        "base", robot_model, scene, aliases);
    ASSERT_EQ(base_ids.size(), 1u);
    EXPECT_EQ(base_ids[0], "base/part");
    for (const std::string& stem : {"wrist", "shoulder", "hande"}) {
      const auto stem_ids = MotionPlanningPipeline::ExpandCollisionEntryNames(
          stem, robot_model, scene, aliases);
      ASSERT_EQ(stem_ids.size(), 1u);
      EXPECT_EQ(stem_ids[0], stem);
    }
  }
}

TEST(MotionPlanningPipelineTest,
     ExtractCanonicalGeometricWaypointsRemapsAndDeduplicates) {
  const auto robot_model = LoadOmtsRobotModel();
  ASSERT_NE(robot_model, nullptr);
  const auto* arm_jmg = robot_model->getJointModelGroup("ur_manipulator");
  ASSERT_NE(arm_jmg, nullptr);

  const std::vector<std::string> canonical = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
  };
  robot_trajectory::RobotTrajectory traj(robot_model, arm_jmg);

  moveit::core::RobotState s0(robot_model);
  s0.setToDefaultValues();
  s0.setJointGroupPositions(
      arm_jmg, std::vector<double>{0.1, -1.5, 1.2, -1.3, 1.5, 0.2});
  traj.addSuffixWayPoint(s0, 0.0);

  // Near-duplicate intermediate waypoint within 1e-6 rad must be dropped.
  moveit::core::RobotState s1(s0);
  s1.setJointGroupPositions(
      arm_jmg, std::vector<double>{0.1 + 1e-7, -1.5, 1.2, -1.3, 1.5, 0.2});
  traj.addSuffixWayPoint(s1, 0.1);

  moveit::core::RobotState s2(s0);
  s2.setJointGroupPositions(
      arm_jmg, std::vector<double>{0.4, -1.2, 1.0, -1.1, 1.5, 0.5});
  traj.addSuffixWayPoint(s2, 0.2);

  JointTrajectory out_traj;
  out_traj.joint_names = {"stale_joint"};
  JointTrajectoryPoint stale_pt;
  stale_pt.positions = {9.9};
  out_traj.points.push_back(stale_pt);
  ASSERT_TRUE(MotionPlanningPipeline::ExtractCanonicalGeometricWaypoints(
                  traj, canonical, out_traj)
                  .ok());
  EXPECT_EQ(out_traj.joint_names, canonical);
  ASSERT_EQ(out_traj.points.size(), 2u);
  EXPECT_TRUE(out_traj.points[0].velocities.empty());
  EXPECT_TRUE(out_traj.points[0].accelerations.empty());
  EXPECT_TRUE(out_traj.points[0].effort.empty());
  EXPECT_EQ(out_traj.points[0].time_from_start.sec, 0);
  EXPECT_EQ(out_traj.points[0].time_from_start.nanosec, 0u);
  EXPECT_NEAR(out_traj.points[0].positions[0], 0.1, 1e-9);
  EXPECT_NEAR(out_traj.points[1].positions[0], 0.4, 1e-9);
  EXPECT_NEAR(out_traj.points[1].positions[5], 0.5, 1e-9);
}

TEST(MotionPlanningPipelineTest, RejectsPreCanceledGoalImmediately) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_cancel_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = true;
  cfg.default_group_name = "arm";
  cfg.canonical_joint_names = {"base_link-link1-joint", "link1-link2-joint"};
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr,
                                  /*object_world_stub=*/nullptr, cfg,
                                  robot_model);

  MotionPlanningPipeline::PlanMotionAction::Goal goal;
  goal.group_name = "arm";
  goal.target_type =
      MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
  goal.goal_joint_positions = {0.2, 0.0};

  MotionPlanningPipeline::PlanMotionAction::Result result;
  std::atomic<bool> cancel_requested{true};
  pipeline.PlanMotion(goal, result, cancel_requested);
  EXPECT_EQ(result.error_code.val, MoveItErrorCodes::PREEMPTED);
  EXPECT_TRUE(result.trajectory.points.empty());
}

TEST(MotionPlanningPipelineTest, DisableCollisionCheckingUsesAllValidDetector) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_allvalid_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = true;
  cfg.default_group_name = "arm";
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr,
                                  /*object_world_stub=*/nullptr, cfg,
                                  robot_model);

  auto scene = pipeline.GetBaseScene()->diff();
  Eigen::Isometry3d blocker_pose = Eigen::Isometry3d::Identity();
  blocker_pose.translation() = Eigen::Vector3d(0.5, 0.0, 0.0);
  scene->getWorldNonConst()->addToObject(
      "blocker", blocker_pose,
      {std::make_shared<const shapes::Box>(0.2, 0.2, 0.2)},
      {Eigen::Isometry3d::Identity()});

  moveit::core::RobotState state(robot_model);
  state.setToDefaultValues();
  state.update();
  ASSERT_TRUE(scene->isStateColliding(state, "arm"));

  MotionPlanningPipeline::PlanMotionAction::Goal goal;
  goal.disable_collision_checking = true;
  pipeline.ApplyCollisionExclusions(goal, robot_model, "arm", *scene);

  EXPECT_EQ(scene->getCollisionDetectorName(),
            collision_detection::CollisionDetectorAllocatorAllValid::NAME);
  EXPECT_FALSE(scene->isStateColliding(state, "arm"));
}

TEST(MotionPlanningPipelineTest,
     DenseValidationRejectsThinObstacleBetweenCoarseWaypoints) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);
  const auto* arm_jmg = robot_model->getJointModelGroup("arm");
  ASSERT_NE(arm_jmg, nullptr);

  auto base_scene =
      std::make_shared<planning_scene::PlanningScene>(robot_model);
  auto scene = base_scene->diff();
  Eigen::Isometry3d post_pose = Eigen::Isometry3d::Identity();
  post_pose.translation() = Eigen::Vector3d(0.5, 0.0, 0.0);
  scene->getWorldNonConst()->addToObject(
      "thin_post", post_pose,
      {std::make_shared<const shapes::Box>(0.04, 0.04, 0.20)},
      {Eigen::Isometry3d::Identity()});

  // Endpoints at -0.5 and +0.5 rad clear thin_post; midpoint 0.0 hits it.
  robot_trajectory::RobotTrajectory coarse_traj(robot_model, arm_jmg);
  moveit::core::RobotState s0(robot_model);
  s0.setToDefaultValues();
  s0.setJointGroupPositions(arm_jmg, std::vector<double>{-0.5, 0.0});
  s0.update();
  coarse_traj.addSuffixWayPoint(s0, 0.0);

  moveit::core::RobotState s1(robot_model);
  s1.setToDefaultValues();
  s1.setJointGroupPositions(arm_jmg, std::vector<double>{0.5, 0.0});
  s1.update();
  coarse_traj.addSuffixWayPoint(s1, 0.1);

  // Discrete validation misses the obstacle between the coarse waypoints.
  ASSERT_TRUE(scene->isPathValid(coarse_traj, "arm"));

  std::atomic<bool> cancel_requested{false};
  int32_t out_code = MoveItErrorCodes::SUCCESS;
  const absl::Status status =
      MotionPlanningPipeline::ValidateTrajectoryDenseCollisions(
          *scene, coarse_traj, arm_jmg, /*max_joint_step_rad=*/0.02,
          cancel_requested, out_code);
  EXPECT_FALSE(status.ok());
  EXPECT_EQ(out_code, MoveItErrorCodes::INVALID_MOTION_PLAN);
  EXPECT_NE(std::string(status.message()).find("thin_post"), std::string::npos);
}

TEST(MotionPlanningPipelineTest,
     PerRequestContextCancelDoesNotTerminateConcurrentContext) {
  auto ctx_a = std::make_shared<BlockingFakePlanningContext>("ctx_a");
  auto ctx_b = std::make_shared<BlockingFakePlanningContext>("ctx_b");

  std::atomic<bool> cancel_a{false};
  std::atomic<bool> cancel_b{false};
  planning_interface::MotionPlanResponse res_a;
  planning_interface::MotionPlanResponse res_b;
  int32_t code_a = MoveItErrorCodes::UNDEFINED;
  int32_t code_b = MoveItErrorCodes::UNDEFINED;
  absl::Status status_a;
  absl::Status status_b;

  std::thread t_a([&]() {
    status_a = MotionPlanningPipeline::SolvePlanningContext(ctx_a, cancel_a,
                                                            res_a, code_a);
  });
  std::thread t_b([&]() {
    status_b = MotionPlanningPipeline::SolvePlanningContext(ctx_b, cancel_b,
                                                            res_b, code_b);
  });

  ctx_a->WaitUntilStarted();
  ctx_b->WaitUntilStarted();

  cancel_a.store(true);
  t_a.join();

  EXPECT_EQ(status_a.code(), absl::StatusCode::kCancelled);
  EXPECT_EQ(code_a, MoveItErrorCodes::PREEMPTED);
  EXPECT_GE(ctx_a->terminated_count(), 1);
  // Concurrent context B must remain completely unaffected.
  EXPECT_EQ(ctx_b->terminated_count(), 0);

  ctx_b->Release();
  t_b.join();
  EXPECT_TRUE(status_b.ok());
  EXPECT_EQ(code_b, MoveItErrorCodes::SUCCESS);
  EXPECT_EQ(ctx_b->terminated_count(), 0);
}

TEST(MotionPlanningPipelineTest,
     MockModeUsePlanningSceneMsgReportsCollidingPairs) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);

  auto server_node =
      std::make_shared<rclcpp::Node>("motion_pipeline_scene_srv_test");
  auto client_node =
      std::make_shared<rclcpp::Node>("motion_pipeline_scene_cli_test");
  auto srv = server_node->create_service<moveit_msgs::srv::GetPlanningScene>(
      "/test_get_planning_scene_diff",
      [](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
         std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> resp) {
        resp->scene.is_diff = true;
        resp->scene.robot_state.is_diff = true;
        moveit_msgs::msg::CollisionObject co;
        co.header.frame_id = "base_link";
        co.id = "blocker";
        co.operation = moveit_msgs::msg::CollisionObject::ADD;
        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = {0.2, 0.2, 0.2};
        co.primitives.push_back(box);
        geometry_msgs::msg::Pose pose;
        pose.position.x = 0.5;
        pose.orientation.w = 1.0;
        co.primitive_poses.push_back(pose);
        resp->scene.world.collision_objects.push_back(std::move(co));
      });
  auto client = client_node->create_client<moveit_msgs::srv::GetPlanningScene>(
      "/test_get_planning_scene_diff");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(server_node);
  exec.add_node(client_node);
  std::thread spin_thread([&exec]() { exec.spin(); });

  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = true;
  cfg.default_group_name = "arm";
  cfg.canonical_joint_names = {"base_link-link1-joint", "link1-link2-joint"};
  cfg.ros_service_call_timeout_sec = 2.0;
  MotionPlanningPipeline pipeline(client_node, client,
                                  /*scene_synchronizer=*/nullptr,
                                  /*object_world_stub=*/nullptr, cfg,
                                  robot_model);

  MotionPlanningPipeline::PlanMotionAction::Goal goal;
  goal.group_name = "arm";
  goal.start_joint_positions = {0.0, 0.0};
  goal.target_type =
      MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
  goal.goal_joint_positions = {0.3, 0.0};

  MotionPlanningPipeline::PlanMotionAction::Result result;
  std::atomic<bool> cancel_requested{false};
  pipeline.PlanMotion(goal, result, cancel_requested);

  exec.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  EXPECT_EQ(result.error_code.val, MoveItErrorCodes::START_STATE_IN_COLLISION);
  EXPECT_NE(result.error_message.find("blocker"), std::string::npos);
  EXPECT_NE(result.error_message.find("link2"), std::string::npos);
}

TEST(MotionPlanningPipelineTest,
     ExtractCanonicalGeometricWaypointsKeepsExactFinalWaypointWhenClose) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);
  const auto* arm_jmg = robot_model->getJointModelGroup("arm");
  ASSERT_NE(arm_jmg, nullptr);

  const std::vector<std::string> canonical = {"base_link-link1-joint",
                                              "link1-link2-joint"};
  robot_trajectory::RobotTrajectory traj(robot_model, arm_jmg);

  moveit::core::RobotState s0(robot_model);
  s0.setToDefaultValues();
  s0.setJointGroupPositions(arm_jmg, std::vector<double>{0.0, 0.0});
  traj.addSuffixWayPoint(s0, 0.0);

  moveit::core::RobotState s1(s0);
  s1.setJointGroupPositions(arm_jmg, std::vector<double>{0.5, -0.2});
  traj.addSuffixWayPoint(s1, 0.1);

  // Final waypoint is within epsilon_rad of s1; it must replace s1 so the
  // exact final position is preserved without duplicating the waypoint.
  moveit::core::RobotState s2(s0);
  s2.setJointGroupPositions(arm_jmg, std::vector<double>{0.5 + 5e-7, -0.2});
  traj.addSuffixWayPoint(s2, 0.2);

  JointTrajectory out_traj;
  ASSERT_TRUE(MotionPlanningPipeline::ExtractCanonicalGeometricWaypoints(
                  traj, canonical, out_traj, /*epsilon_rad=*/1e-6)
                  .ok());
  ASSERT_EQ(out_traj.points.size(), 2u);
  EXPECT_NEAR(out_traj.points[0].positions[0], 0.0, 1e-12);
  EXPECT_NEAR(out_traj.points[1].positions[0], 0.5 + 5e-7, 1e-12);
  EXPECT_NEAR(out_traj.points[1].positions[1], -0.2, 1e-12);

  JointTrajectory empty_canonical_out;
  empty_canonical_out.joint_names = {"stale_joint"};
  JointTrajectoryPoint stale_pt;
  stale_pt.positions = {1.0};
  empty_canonical_out.points.push_back(stale_pt);
  EXPECT_FALSE(MotionPlanningPipeline::ExtractCanonicalGeometricWaypoints(
                   traj, {}, empty_canonical_out)
                   .ok());
  EXPECT_TRUE(empty_canonical_out.joint_names.empty());
  EXPECT_TRUE(empty_canonical_out.points.empty());
}

TEST(MotionPlanningPipelineTest,
     ApplyCollisionExclusionsAllowsPairwiseAcmCollisions) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_acm_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = true;
  cfg.default_group_name = "arm";
  cfg.default_robot_object_name = "synthetic_robot";
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr,
                                  /*object_world_stub=*/nullptr, cfg,
                                  robot_model);

  auto scene = pipeline.GetBaseScene()->diff();
  Eigen::Isometry3d blocker_pose = Eigen::Isometry3d::Identity();
  blocker_pose.translation() = Eigen::Vector3d(0.5, 0.0, 0.0);
  scene->getWorldNonConst()->addToObject(
      "blocker/body", blocker_pose,
      {std::make_shared<const shapes::Box>(0.2, 0.2, 0.2)},
      {Eigen::Isometry3d::Identity()});

  moveit::core::RobotState state(robot_model);
  state.setToDefaultValues();
  state.update();
  ASSERT_TRUE(scene->isStateColliding(state, "arm"));

  MotionPlanningPipeline::PlanMotionAction::Goal goal;
  goal.disable_collision_checking = false;
  moveit_planning_interfaces::msg::CollisionExclusionPair pair;
  pair.object_a = "synthetic_robot";
  pair.object_b = "blocker";
  goal.excluded_collision_pairs.push_back(pair);

  pipeline.ApplyCollisionExclusions(goal, robot_model, "arm", *scene);
  EXPECT_NE(scene->getCollisionDetectorName(),
            collision_detection::CollisionDetectorAllocatorAllValid::NAME);
  EXPECT_FALSE(scene->isStateColliding(state, "arm"));
}

class FakeObjectWorldService final
    : public intrinsic_proto::world::ObjectWorldService::Service {
 public:
  grpc::Status GetObject(
      grpc::ServerContext* context,
      const intrinsic_proto::world::GetObjectRequest* request,
      intrinsic_proto::world::Object* response) override {
    saw_deadline_ =
        saw_deadline_ &&
        (context->deadline() != std::chrono::system_clock::time_point::max());
    if (request->object().id() == intrinsic::RootObjectId().value()) {
      *response = root_obj;
      return grpc::Status::OK;
    }
    if (request->object().by_name().object_name() == robot_obj.name()) {
      *response = robot_obj;
      return grpc::Status::OK;
    }
    return grpc::Status(grpc::StatusCode::NOT_FOUND, "Object not found.");
  }

  grpc::Status ListObjects(
      grpc::ServerContext* context,
      const intrinsic_proto::world::ListObjectsRequest* /*request*/,
      intrinsic_proto::world::ListObjectsResponse* response) override {
    saw_deadline_ =
        saw_deadline_ &&
        (context->deadline() != std::chrono::system_clock::time_point::max());
    for (const auto& obj : objects) {
      *response->add_objects() = obj;
    }
    return grpc::Status::OK;
  }

  grpc::Status GetTransform(
      grpc::ServerContext* context,
      const intrinsic_proto::world::GetTransformRequest* request,
      intrinsic_proto::world::GetTransformResponse* response) override {
    saw_deadline_ =
        saw_deadline_ &&
        (context->deadline() != std::chrono::system_clock::time_point::max());
    if (fail_obstacle_transform && request->node_b().id() != robot_obj.id()) {
      return grpc::Status(grpc::StatusCode::UNAVAILABLE,
                          "Simulated transform query failure.");
    }
    auto it = transforms.find(request->node_b().id());
    const intrinsic::Pose3d pose =
        (it != transforms.end()) ? it->second : intrinsic::Pose3d::Identity();
    auto* out = response->mutable_a_t_b();
    out->mutable_position()->set_x(pose.translation().x());
    out->mutable_position()->set_y(pose.translation().y());
    out->mutable_position()->set_z(pose.translation().z());
    out->mutable_orientation()->set_x(pose.quaternion().x());
    out->mutable_orientation()->set_y(pose.quaternion().y());
    out->mutable_orientation()->set_z(pose.quaternion().z());
    out->mutable_orientation()->set_w(pose.quaternion().w());
    return grpc::Status::OK;
  }

  intrinsic_proto::world::Object root_obj;
  intrinsic_proto::world::Object robot_obj;
  std::vector<intrinsic_proto::world::Object> objects;
  std::unordered_map<std::string, intrinsic::Pose3d> transforms;
  bool fail_obstacle_transform = false;
  bool saw_deadline_ = true;
};

intrinsic_proto::world::Object MakeRootObjectProto() {
  intrinsic_proto::world::Object root;
  root.set_id(intrinsic::RootObjectId().value());
  root.set_name("root");
  root.set_type(intrinsic_proto::world::ObjectType::ROOT);
  return root;
}

intrinsic_proto::world::Object MakeRobotObjectProto(
    const std::string& name, const std::vector<double>& joints,
    const std::vector<double>& app_min = {},
    const std::vector<double>& app_max = {}) {
  intrinsic_proto::world::Object robot;
  robot.set_id("robot-id");
  robot.set_name(name);
  robot.mutable_parent()->set_id(intrinsic::RootObjectId().value());
  robot.set_type(intrinsic_proto::world::ObjectType::KINEMATIC_OBJECT);
  robot.mutable_object_component()
      ->mutable_parent_t_this()
      ->mutable_orientation()
      ->set_w(1.0);
  auto* ko = robot.mutable_kinematic_object_component();
  for (std::size_t i = 0; i < joints.size(); ++i) {
    ko->add_joint_positions(joints[i]);
    auto* sys_lim = ko->mutable_joint_system_limits();
    sys_lim->mutable_min_position()->add_values(-3.14);
    sys_lim->mutable_max_position()->add_values(3.14);
    auto* app_lim = ko->mutable_joint_application_limits();
    app_lim->mutable_min_position()->add_values(i < app_min.size() ? app_min[i]
                                                                   : -3.14);
    app_lim->mutable_max_position()->add_values(i < app_max.size() ? app_max[i]
                                                                   : 3.14);
  }
  return robot;
}

intrinsic_proto::world::Object MakeBoxObstacleProto(const std::string& id,
                                                    const std::string& name,
                                                    double sx, double sy,
                                                    double sz) {
  intrinsic_proto::world::Object obj;
  obj.set_id(id);
  obj.set_name(name);
  obj.mutable_parent()->set_id(intrinsic::RootObjectId().value());
  obj.set_type(intrinsic_proto::world::ObjectType::PHYSICAL_OBJECT);
  obj.mutable_object_component()
      ->mutable_parent_t_this()
      ->mutable_orientation()
      ->set_w(1.0);
  auto& entity = (*obj.mutable_entities())["body-id"];
  entity.set_id("body-id");
  entity.set_name("body");
  auto& coll = (*entity.mutable_geometry_component()
                     ->mutable_named_geometries())["Intrinsic_Collision"];
  auto& tgeom = (*coll.mutable_named_geometries())["box0"];
  auto* prim = tgeom.mutable_geometry()
                   ->mutable_inline_geometry_data()
                   ->mutable_exact_geometry()
                   ->mutable_primitive_set()
                   ->add_primitives();
  auto* box = prim->mutable_shape()->mutable_box()->mutable_size();
  box->set_x(sx);
  box->set_y(sy);
  box->set_z(sz);
  return obj;
}

intrinsic_proto::world::Object MakeMeshObstacleProto(const std::string& id,
                                                     const std::string& name) {
  intrinsic_proto::world::Object obj;
  obj.set_id(id);
  obj.set_name(name);
  obj.mutable_parent()->set_id(intrinsic::RootObjectId().value());
  obj.set_type(intrinsic_proto::world::ObjectType::PHYSICAL_OBJECT);
  obj.mutable_object_component()
      ->mutable_parent_t_this()
      ->mutable_orientation()
      ->set_w(1.0);
  auto& entity = (*obj.mutable_entities())["mesh-entity-id"];
  entity.set_id("mesh-entity-id");
  entity.set_name("mesh");
  auto& coll = (*entity.mutable_geometry_component()
                     ->mutable_named_geometries())["Intrinsic_Collision"];
  auto& tgeom = (*coll.mutable_named_geometries())["mesh0"];
  tgeom.mutable_geometry()->mutable_geo_ref()->set_exact_geometry_ref(
      "exact-ref-1");
  tgeom.mutable_geometry()->mutable_geo_ref()->set_renderable_ref(
      "render-ref-1");
  return obj;
}

TEST(MotionPlanningPipelineTest,
     PopulateSceneFromObjectWorldValidPrimitiveAndFailClosedCases) {
  const auto robot_model = BuildSyntheticArmModel();
  ASSERT_NE(robot_model, nullptr);

  FakeObjectWorldService fake_service;
  fake_service.root_obj = MakeRootObjectProto();
  fake_service.robot_obj = MakeRobotObjectProto("synthetic_robot", {0.0, 0.0});
  fake_service.objects = {
      fake_service.root_obj, fake_service.robot_obj,
      MakeBoxObstacleProto("box-id", "table_box", 0.2, 0.2, 0.2)};
  fake_service.transforms["robot-id"] = intrinsic::Pose3d::Identity();
  fake_service.transforms["box-id"] =
      intrinsic::Pose3d(intrinsic::eigenmath::Vector3d(0.5, 0.0, 0.0));

  grpc::ServerBuilder builder;
  builder.RegisterService(&fake_service);
  auto server = builder.BuildAndStart();
  ASSERT_NE(server, nullptr);
  auto channel = server->InProcessChannel(grpc::ChannelArguments());
  std::shared_ptr<MotionPlanningPipeline::ObjectWorldStub> stub =
      intrinsic_proto::world::ObjectWorldService::NewStub(channel);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_ow_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = false;
  cfg.publish_robot_base_tf = false;
  cfg.default_group_name = "arm";
  cfg.default_tool_frame = "link2";
  cfg.default_robot_object_name = "synthetic_robot";
  cfg.canonical_joint_names = {"base_link-link1-joint", "link1-link2-joint"};
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr, stub, cfg,
                                  robot_model);

  MotionPlanningPipeline::PlanMotionAction::Goal goal;
  goal.group_name = "arm";
  goal.target_type =
      MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
  goal.goal_joint_positions = {0.3, 0.0};

  // 1. Valid primitive obstacle populates scene and collides with link2 at
  // 0.5m.
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val,
              MoveItErrorCodes::START_STATE_IN_COLLISION);
    EXPECT_NE(result.error_message.find("table_box/body"), std::string::npos);
    EXPECT_TRUE(fake_service.saw_deadline_);
  }

  // 2. Missing transform fails closed with FAILURE.
  fake_service.fail_obstacle_transform = true;
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::FAILURE);
    EXPECT_NE(result.error_message.find("Failed to query root transform"),
              std::string::npos);
  }
  fake_service.fail_obstacle_transform = false;

  // 3. Mesh obstacle with null MoveitSceneSynchronizer fails closed (B3).
  fake_service.objects = {fake_service.root_obj, fake_service.robot_obj,
                          MakeMeshObstacleProto("mesh-id", "mesh_part")};
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::FAILURE);
    EXPECT_NE(result.error_message.find("MoveitSceneSynchronizer unavailable"),
              std::string::npos);
  }

  // 4. Non-finite start joint fails closed with InvalidArgument / FAILURE.
  fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
  {
    MotionPlanningPipeline::PlanMotionAction::Goal nan_goal = goal;
    nan_goal.start_joint_positions = {std::numeric_limits<double>::quiet_NaN(),
                                      0.0};
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(nan_goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::FAILURE);
    EXPECT_NE(result.error_message.find("non-finite"), std::string::npos);
  }

  server->Shutdown();
}

moveit::core::RobotModelPtr BuildCartesian4DofTestModel(
    bool with_link2_collision = false) {
  const std::string link2_xml = with_link2_collision
                                    ? R"(<link name="link2">
        <collision>
          <geometry><box size="0.04 0.04 0.04"/></geometry>
        </collision>
      </link>)"
                                    : R"(<link name="link2"/>)";
  const std::string urdf_xml = std::string(R"(
    <robot name="cartesian_4dof">
      <link name="base_link"/>
      <link name="x_link"/>
      <link name="y_link"/>
      <link name="z_link"/>
      )") + link2_xml + R"(
      <joint name="jx" type="prismatic">
        <parent link="base_link"/><child link="x_link"/>
        <axis xyz="1 0 0"/>
        <limit lower="-2.0" upper="2.0" effort="10" velocity="2.0"/>
      </joint>
      <joint name="jy" type="prismatic">
        <parent link="x_link"/><child link="y_link"/>
        <axis xyz="0 1 0"/>
        <limit lower="-2.0" upper="2.0" effort="10" velocity="2.0"/>
      </joint>
      <joint name="jz" type="prismatic">
        <parent link="y_link"/><child link="z_link"/>
        <axis xyz="0 0 1"/>
        <limit lower="-2.0" upper="2.0" effort="10" velocity="2.0"/>
      </joint>
      <joint name="jrz" type="revolute">
        <parent link="z_link"/><child link="link2"/>
        <axis xyz="0 0 1"/>
        <limit lower="-6.2832" upper="6.2832" effort="10" velocity="2.0"/>
      </joint>
    </robot>)";
  static constexpr const char* kSrdf = R"(
    <robot name="cartesian_4dof">
      <group name="arm">
        <chain base_link="base_link" tip_link="link2"/>
      </group>
    </robot>)";
  const auto urdf_model = urdf::parseURDF(urdf_xml);
  if (!urdf_model) {
    return nullptr;
  }
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!srdf_model->initString(*urdf_model, kSrdf)) {
    return nullptr;
  }
  return std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
}

class AnalyticalCartesian4DofSolver : public kinematics::KinematicsBase {
 public:
  explicit AnalyticalCartesian4DofSolver(
      double max_x = std::numeric_limits<double>::infinity())
      : max_x_(max_x) {}

  void Configure(const moveit::core::RobotModel& robot_model) {
    storeValues(robot_model, "arm", "base_link", {"link2"}, 0.01);
  }

  bool getPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                     const std::vector<double>& ik_seed_state,
                     std::vector<double>& solution,
                     moveit_msgs::msg::MoveItErrorCodes& error_code,
                     const kinematics::KinematicsQueryOptions&) const override {
    if (ik_pose.position.x > max_x_) {
      error_code.val = MoveItErrorCodes::NO_IK_SOLUTION;
      return false;
    }
    const Eigen::Quaterniond q(ik_pose.orientation.w, ik_pose.orientation.x,
                               ik_pose.orientation.y, ik_pose.orientation.z);
    const Eigen::Vector3d x_axis = q.normalized() * Eigen::Vector3d::UnitX();
    double yaw = std::atan2(x_axis.y(), x_axis.x());
    if (ik_seed_state.size() == 4) {
      while (yaw - ik_seed_state[3] > M_PI) {
        yaw -= 2.0 * M_PI;
      }
      while (yaw - ik_seed_state[3] < -M_PI) {
        yaw += 2.0 * M_PI;
      }
    }
    solution = {ik_pose.position.x, ik_pose.position.y, ik_pose.position.z,
                yaw};
    error_code.val = MoveItErrorCodes::SUCCESS;
    return true;
  }

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state, double,
      std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options) const override {
    return getPositionIK(ik_pose, ik_seed_state, solution, error_code, options);
  }

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state, double,
      const std::vector<double>&, std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options) const override {
    return getPositionIK(ik_pose, ik_seed_state, solution, error_code, options);
  }

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state, double,
      std::vector<double>& solution, const IKCallbackFn& solution_callback,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options) const override {
    if (!getPositionIK(ik_pose, ik_seed_state, solution, error_code, options)) {
      return false;
    }
    if (solution_callback) {
      solution_callback(ik_pose, solution, error_code);
      return error_code.val == MoveItErrorCodes::SUCCESS;
    }
    return true;
  }

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state, double,
      const std::vector<double>&, std::vector<double>& solution,
      const IKCallbackFn& solution_callback,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options) const override {
    return searchPositionIK(ik_pose, ik_seed_state, 0.0, solution,
                            solution_callback, error_code, options);
  }

  bool getPositionFK(const std::vector<std::string>&,
                     const std::vector<double>&,
                     std::vector<geometry_msgs::msg::Pose>&) const override {
    return false;
  }

  const std::vector<std::string>& getJointNames() const override {
    return joint_names_;
  }

  const std::vector<std::string>& getLinkNames() const override {
    return link_names_;
  }

 private:
  double max_x_ = std::numeric_limits<double>::infinity();
  std::vector<std::string> joint_names_{"jx", "jy", "jz", "jrz"};
  std::vector<std::string> link_names_{"link2"};
};

TEST(MotionPlanningPipelineTest,
     PlanMotionCartesianTargetsRelativeFramesOffsetAndUnsupportedLinearPipe) {
  const auto robot_model = BuildCartesian4DofTestModel();
  ASSERT_NE(robot_model, nullptr);
  auto* arm_jmg = robot_model->getJointModelGroup("arm");
  ASSERT_NE(arm_jmg, nullptr);
  arm_jmg->setSolverAllocators(
      [](const JointModelGroup* jmg) -> kinematics::KinematicsBasePtr {
        auto solver = std::make_shared<AnalyticalCartesian4DofSolver>();
        solver->Configure(jmg->getParentModel());
        return solver;
      });

  // Non-identity root_t_robot: translation (1, 2, 0) + 180 deg Z yaw.
  // With publish_robot_base_tf=false, base_link_t_root = root_t_robot^-1,
  // mapping root (x, y, z) -> base_link (-(x - 1), -(y - 2), z) with 180 deg Z.
  FakeObjectWorldService fake_service;
  fake_service.root_obj = MakeRootObjectProto();
  fake_service.robot_obj =
      MakeRobotObjectProto("synthetic_robot", {0.5, 0.0, 0.0, 0.0});
  fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
  const intrinsic::eigenmath::Quaterniond yaw_180(
      intrinsic::eigenmath::AngleAxisd(
          M_PI, intrinsic::eigenmath::Vector3d::UnitZ()));
  fake_service.transforms["robot-id"] =
      intrinsic::Pose3d(yaw_180, intrinsic::eigenmath::Vector3d(1.0, 2.0, 0.0));

  grpc::ServerBuilder builder;
  builder.RegisterService(&fake_service);
  auto server = builder.BuildAndStart();
  ASSERT_NE(server, nullptr);
  auto channel = server->InProcessChannel(grpc::ChannelArguments());
  std::shared_ptr<MotionPlanningPipeline::ObjectWorldStub> stub =
      intrinsic_proto::world::ObjectWorldService::NewStub(channel);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_cart_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = false;
  cfg.publish_robot_base_tf = false;
  cfg.default_group_name = "arm";
  cfg.default_tool_frame = "link2";
  cfg.default_robot_object_name = "synthetic_robot";
  cfg.canonical_joint_names = {"jx", "jy", "jz", "jrz"};
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr, stub, cfg,
                                  robot_model);

  // 1. Unsupported planning_pipeline for MOTION_TYPE_LINEAR ->
  // INVALID_GOAL_CONSTRAINTS.
  {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.tool_frame_offset.position.z = 0.05;
    goal.tool_frame_offset.orientation.w = 1.0;
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "unsupported_linear_pipe";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = "world";
    goal.target_pose.pose.position.x = 0.5;
    goal.target_pose.pose.orientation.w = 1.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val,
              MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS);
    EXPECT_NE(result.error_message.find("unsupported_linear_pipe"),
              std::string::npos);
  }

  // 2. TARGET_TYPE_CARTESIAN_POSE in world/root applies base_link_t_root and
  // link_offset.inverse(); base_link uses target directly.
  for (const std::string& frame_id : {"world", "root"}) {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.tool_frame_offset.position.x = 0.02;
    goal.tool_frame_offset.orientation.w = 1.0;
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = frame_id;
    // Target has 180 deg Z yaw in root so in base_link it aligns with identity
    // orientation, and position (0.44, 2.0, 0.0) maps to base_link
    // (0.56, 0.0, 0.0). Subtracting link_offset (+0.02 in x) yields tool
    // target x = 0.54 in base_link.
    goal.target_pose.pose.position.x = 0.44;
    goal.target_pose.pose.position.y = 2.0;
    goal.target_pose.pose.orientation.z = 1.0;
    goal.target_pose.pose.orientation.w = 0.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << "frame_id=" << frame_id << " msg=" << result.error_message;
    ASSERT_FALSE(result.trajectory.points.empty());
    ASSERT_EQ(result.trajectory.points.back().positions.size(), 4u);
    EXPECT_NEAR(result.trajectory.points.back().positions[0], 0.54, 1e-4)
        << "frame_id=" << frame_id;
    EXPECT_NEAR(result.trajectory.points.back().positions[1], 0.0, 1e-4);
    EXPECT_NEAR(result.trajectory.points.back().positions[2], 0.0, 1e-4);
  }

  {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.tool_frame_offset.position.x = 0.02;
    goal.tool_frame_offset.orientation.w = 1.0;
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position.x = 0.58;
    goal.target_pose.pose.orientation.w = 1.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << "msg=" << result.error_message;
    ASSERT_FALSE(result.trajectory.points.empty());
    ASSERT_EQ(result.trajectory.points.back().positions.size(), 4u);
    EXPECT_NEAR(result.trajectory.points.back().positions[0], 0.56, 1e-4);
    EXPECT_NEAR(result.trajectory.points.back().positions[1], 0.0, 1e-4);
  }

  // 3. TARGET_TYPE_RELATIVE_CARTESIAN_POSE shifts -0.05 in base_link.x for
  // world/root (180 deg Z yaw) and +0.05 in base_link.x for base_link.
  for (const auto& [ref_frame, expected_x] :
       std::vector<std::pair<std::string, double>>{
           {"world", 0.45}, {"root", 0.45}, {"base_link", 0.55}}) {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.tool_frame_offset.position.z = 0.03;
    goal.tool_frame_offset.orientation.w = 1.0;
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_RELATIVE_CARTESIAN_POSE;
    goal.relative_reference_frame = ref_frame;
    goal.relative_pose.position.x = 0.05;
    goal.relative_pose.orientation.w = 1.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << "ref_frame=" << ref_frame << " msg=" << result.error_message;
    ASSERT_FALSE(result.trajectory.points.empty());
    ASSERT_EQ(result.trajectory.points.back().positions.size(), 4u);
    EXPECT_NEAR(result.trajectory.points.back().positions[0], expected_x, 1e-4)
        << "ref_frame=" << ref_frame;
    EXPECT_NEAR(result.trajectory.points.back().positions[1], 0.0, 1e-4);
    EXPECT_NEAR(result.trajectory.points.back().positions[2], 0.0, 1e-4);
  }

  server->Shutdown();
}

TEST(MotionPlanningPipelineTest,
     OmtsModelDetectsForearmCameraMountCollisionAndAllowsOperatingPoses) {
  const auto robot_model = LoadOmtsRobotModel();
  ASSERT_NE(robot_model, nullptr);
  ASSERT_TRUE(robot_model->hasLinkModel("camera_mount_link"));
  const auto* arm_jmg = robot_model->getJointModelGroup("ur_manipulator");
  ASSERT_NE(arm_jmg, nullptr);

  planning_scene::PlanningScene scene(robot_model);
  const std::vector<std::string> canonical = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
  };
  const auto set_canonical = [&](RobotState& state,
                                 const std::vector<double>& q) {
    state.setToDefaultValues();
    for (std::size_t i = 0; i < canonical.size(); ++i) {
      state.setJointPositions(canonical[i], &q[i]);
    }
    state.update();
  };

  RobotState state(robot_model);
  // Home, ready, and OMTS initial operating poses must stay collision-free.
  for (const std::vector<double>& safe_q : std::vector<std::vector<double>>{
           {0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0},
           {-0.1597, -1.3542, -1.6648, -1.6933, 1.571, 1.411},
           {1.543918, -2.356140, 1.667639, -0.587754, -1.437866, -2.425851},
       }) {
    set_canonical(state, safe_q);
    EXPECT_TRUE(scene.isStateValid(state, "ur_manipulator"));
  }

  // Exact live failure configuration where forearm_link hit camera_mount.
  set_canonical(state,
                {2.12839, -1.61604, 0.837161, 0.531981, -1.10172, -1.41698});
  EXPECT_FALSE(scene.isStateValid(state, "ur_manipulator"));
  collision_detection::CollisionResult::ContactMap contacts;
  scene.getCollidingPairs(contacts, state, "ur_manipulator");
  bool found_forearm_mount = false;
  for (const auto& [pair, _] : contacts) {
    if ((pair.first == "forearm_link" && pair.second == "camera_mount_link") ||
        (pair.first == "camera_mount_link" && pair.second == "forearm_link")) {
      found_forearm_mount = true;
    }
  }
  EXPECT_TRUE(found_forearm_mount);

  const CollisionAliasNames aliases{"ur_module", "ur_manipulator"};
  const auto expanded = MotionPlanningPipeline::ExpandCollisionEntryNames(
      "camera_mount", robot_model, scene, aliases);
  EXPECT_NE(std::find(expanded.begin(), expanded.end(), "camera_mount_link"),
            expanded.end());
}

TEST(MotionPlanningPipelineTest,
     BaseScenePadsNonRootLinksAndDetectsEnclosureCeilingCollision) {
  const auto robot_model = LoadOmtsRobotModel();
  ASSERT_NE(robot_model, nullptr);

  MotionPlanningPipelineConfig cfg;
  MotionPlanningPipeline pipeline(/*node=*/nullptr,
                                  /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr,
                                  /*object_world_stub=*/nullptr, cfg,
                                  robot_model);
  const auto base_scene = pipeline.GetBaseScene();
  ASSERT_NE(base_scene, nullptr);

  const auto child_scene = base_scene->diff();
  ASSERT_NE(child_scene, nullptr);
  EXPECT_DOUBLE_EQ(child_scene->getCollisionEnv()->getLinkPadding("base_link"),
                   0.0);
  EXPECT_DOUBLE_EQ(child_scene->getCollisionEnv()->getLinkPadding(
                       "hande_hande_finger_link_l"),
                   cfg.robot_collision_padding_m);
  EXPECT_DOUBLE_EQ(child_scene->getCollisionEnv()->getLinkPadding(
                       "hande_hande_finger_link_r"),
                   cfg.robot_collision_padding_m);
  EXPECT_DOUBLE_EQ(child_scene->getCollisionEnvUnpadded()->getLinkPadding(
                       "hande_hande_finger_link_r"),
                   0.0);

  // Add omts_enclosure top_collision (z=2.10, size 1.6x1.3x0.05) and
  // table_collision (z=1.00, size 1.6x1.3x0.05) in base_link frame.
  Eigen::Isometry3d root_t_ur = Eigen::Isometry3d::Identity();
  root_t_ur.translation() = Eigen::Vector3d(0.0, -0.09, 1.02);
  const Eigen::Isometry3d base_t_root =
      MotionPlanningPipeline::ComputeBaseLinkTRoot(
          root_t_ur, /*publish_robot_base_tf=*/true);
  Eigen::Isometry3d top_pose = Eigen::Isometry3d::Identity();
  top_pose.translation() = Eigen::Vector3d(0.0, 0.0, 2.10);
  Eigen::Isometry3d table_pose = Eigen::Isometry3d::Identity();
  table_pose.translation() = Eigen::Vector3d(0.0, 0.0, 1.00);
  child_scene->getWorldNonConst()->addToObject(
      "enclosure/base_link", base_t_root,
      {std::make_shared<const shapes::Box>(1.6, 1.3, 0.05),
       std::make_shared<const shapes::Box>(1.6, 1.3, 0.05)},
      {top_pose, table_pose});

  const std::vector<std::string> canonical = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
  };
  auto set_canonical = [&](RobotState& s, const std::vector<double>& q) {
    s.setToDefaultValues();
    for (std::size_t i = 0; i < canonical.size(); ++i) {
      s.setJointPositions(canonical[i], &q[i]);
    }
    s.update();
  };

  // Home pose must stay collision-free with base_link unpadded above the table.
  RobotState state(robot_model);
  set_canonical(state, {0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0});
  EXPECT_TRUE(child_scene->isStateValid(state, "ur_manipulator"));

  // Exact live failing configurations where gripper_finger2 hit enclosure top.
  for (const std::vector<double>& ceiling_q : std::vector<std::vector<double>>{
           {2.01267, -1.15755, -1.08505, 0.462094, 0.526601, -0.970018},
           {2.98322, -1.13798, -0.0292872, 0.360339, 0.960684, -1.71619},
       }) {
    set_canonical(state, ceiling_q);
    EXPECT_FALSE(child_scene->isStateValid(state, "ur_manipulator"));
  }

  // Non-positive or non-finite padding leaves all links unpadded.
  for (double disabled_padding :
       {0.0, -0.01, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    MotionPlanningPipelineConfig zero_cfg;
    zero_cfg.robot_collision_padding_m = disabled_padding;
    MotionPlanningPipeline unpadded_pipeline(/*node=*/nullptr,
                                             /*planning_scene_client=*/nullptr,
                                             /*scene_synchronizer=*/nullptr,
                                             /*object_world_stub=*/nullptr,
                                             zero_cfg, robot_model);
    ASSERT_NE(unpadded_pipeline.GetBaseScene(), nullptr);
    EXPECT_DOUBLE_EQ(
        unpadded_pipeline.GetBaseScene()->getCollisionEnv()->getLinkPadding(
            "hande_hande_finger_link_l"),
        0.0);
  }
}

TEST(MotionPlanningPipelineTest,
     ValidateTrajectoryJointLimitsEnforcesObjectWorldBounds) {
  JointTrajectory traj;
  traj.joint_names = {"shoulder_pan_joint", "wrist_3_joint"};
  JointTrajectoryPoint p0;
  p0.positions = {0.0, 0.0};
  JointTrajectoryPoint p1;
  p1.positions = {1.0, -3.660};
  traj.points = {p0, p1};

  // Empty limits are a no-op.
  EXPECT_TRUE(
      MotionPlanningPipeline::ValidateTrajectoryJointLimits(traj, {}).ok());

  // Unbounded joint 0 (-inf, +inf) with bounded wrist_3_joint passes when in
  // range.
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(MotionPlanningPipeline::ValidateTrajectoryJointLimits(
                  traj, {{-inf, -3.6651914}, {inf, 3.8397244}})
                  .ok());

  const WorldJointPositionLimits omts_pair{{-6.22, -3.6651914},
                                           {6.22, 3.8397244}};

  // Exact boundary equality passes.
  JointTrajectory boundary_traj = traj;
  boundary_traj.points[0].positions = {-6.22, -3.6651914};
  boundary_traj.points[1].positions = {6.22, 3.8397244};
  EXPECT_TRUE(MotionPlanningPipeline::ValidateTrajectoryJointLimits(
                  boundary_traj, omts_pair)
                  .ok());

  // Lower-bound violation (matches live -3.676752 < -3.6651914 failure).
  JointTrajectory low_traj = traj;
  low_traj.points[1].positions[1] = -3.676752;
  const absl::Status low_status =
      MotionPlanningPipeline::ValidateTrajectoryJointLimits(low_traj,
                                                            omts_pair);
  EXPECT_EQ(low_status.code(), absl::StatusCode::kInvalidArgument);
  EXPECT_NE(low_status.message().find("wrist_3_joint"),
            absl::string_view::npos);

  // Upper-bound violation.
  JointTrajectory high_traj = traj;
  high_traj.points[1].positions[1] = 3.85;
  EXPECT_EQ(MotionPlanningPipeline::ValidateTrajectoryJointLimits(high_traj,
                                                                  omts_pair)
                .code(),
            absl::StatusCode::kInvalidArgument);

  // Non-finite position and malformed waypoint length fail.
  JointTrajectory nan_traj = traj;
  nan_traj.points[1].positions[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
      MotionPlanningPipeline::ValidateTrajectoryJointLimits(nan_traj, omts_pair)
          .code(),
      absl::StatusCode::kInvalidArgument);

  JointTrajectory short_wp_traj = traj;
  short_wp_traj.points[1].positions = {0.0};
  EXPECT_EQ(MotionPlanningPipeline::ValidateTrajectoryJointLimits(short_wp_traj,
                                                                  omts_pair)
                .code(),
            absl::StatusCode::kInvalidArgument);

  // Size mismatch (including one-sided min-only vector).
  EXPECT_EQ(MotionPlanningPipeline::ValidateTrajectoryJointLimits(
                traj, {{-1.0}, {1.0}})
                .code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(MotionPlanningPipeline::ValidateTrajectoryJointLimits(
                traj, {{-6.22, -3.6651914}, {}})
                .code(),
            absl::StatusCode::kInvalidArgument);
}

TEST(MotionPlanningPipelineTest,
     PopulateWorldJointPathConstraintsOnlyTightensStricterBounds) {
  const auto robot_model = LoadOmtsRobotModel();
  ASSERT_NE(robot_model, nullptr);
  const std::vector<std::string> canonical = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
  };

  // Bounds wider than or equal to URDF limits produce no extra constraints.
  planning_interface::MotionPlanRequest wide_req;
  MotionPlanningPipeline::PopulateWorldJointPathConstraints(
      robot_model, canonical,
      {{-7.0, -5.0, -3.0, -7.0, -7.0, -7.0}, {7.0, 2.0, 3.0, 7.0, 7.0, 7.0}},
      wide_req);
  EXPECT_TRUE(wide_req.path_constraints.joint_constraints.empty());

  // Tighter wrist_3_joint bounds produce a centered JointConstraint box.
  planning_interface::MotionPlanRequest tight_req;
  MotionPlanningPipeline::PopulateWorldJointPathConstraints(
      robot_model, canonical,
      {{-7.0, -5.0, -3.0, -7.0, -7.0, -2.2689280},
       {7.0, 2.0, 3.0, 7.0, 7.0, 1.0471976}},
      tight_req);
  ASSERT_EQ(tight_req.path_constraints.joint_constraints.size(), 1u);
  const auto& jc = tight_req.path_constraints.joint_constraints[0];
  EXPECT_EQ(jc.joint_name, "wrist_3_joint");
  EXPECT_NEAR(jc.position - jc.tolerance_below, -2.2689280, 1e-6);
  EXPECT_NEAR(jc.position + jc.tolerance_above, 1.0471976, 1e-6);

  // One-sided lower tightening clamps upper side to the URDF model upper bound.
  planning_interface::MotionPlanRequest one_sided_req;
  MotionPlanningPipeline::PopulateWorldJointPathConstraints(
      robot_model, canonical,
      {{-7.0, -5.0, -3.0, -7.0, -7.0, -2.2689280},
       {7.0, 2.0, 3.0, 7.0, 7.0, 7.0}},
      one_sided_req);
  ASSERT_EQ(one_sided_req.path_constraints.joint_constraints.size(), 1u);
  const auto& jc_lo = one_sided_req.path_constraints.joint_constraints[0];
  EXPECT_EQ(jc_lo.joint_name, "wrist_3_joint");
  EXPECT_NEAR(jc_lo.position - jc_lo.tolerance_below, -2.2689280, 1e-6);
  EXPECT_NEAR(jc_lo.position + jc_lo.tolerance_above, 6.2831853, 1e-6);
}

TEST(MotionPlanningPipelineTest,
     PlanMotionEnforcesObjectWorldJointApplicationLimitsEndToEnd) {
  const auto robot_model = BuildCartesian4DofTestModel();
  ASSERT_NE(robot_model, nullptr);
  auto* arm_jmg = robot_model->getJointModelGroup("arm");
  ASSERT_NE(arm_jmg, nullptr);
  arm_jmg->setSolverAllocators(
      [](const JointModelGroup* jmg) -> kinematics::KinematicsBasePtr {
        auto solver = std::make_shared<AnalyticalCartesian4DofSolver>();
        solver->Configure(jmg->getParentModel());
        return solver;
      });

  FakeObjectWorldService fake_service;
  fake_service.root_obj = MakeRootObjectProto();
  // Restrict jx application max_position to 0.50 m (URDF allows [-2, 2] m).
  fake_service.robot_obj =
      MakeRobotObjectProto("synthetic_robot", {0.45, 0.0, 0.0, 0.0},
                           {-1.0, -1.0, -1.0, -3.14}, {0.50, 1.0, 1.0, 3.14});
  fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
  fake_service.transforms["robot-id"] = intrinsic::Pose3d::Identity();

  grpc::ServerBuilder builder;
  builder.RegisterService(&fake_service);
  auto server = builder.BuildAndStart();
  ASSERT_NE(server, nullptr);
  auto channel = server->InProcessChannel(grpc::ChannelArguments());
  std::shared_ptr<MotionPlanningPipeline::ObjectWorldStub> stub =
      ObjectWorldService::NewStub(channel);

  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_world_lim_test");
  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = false;
  cfg.publish_robot_base_tf = false;
  cfg.default_group_name = "arm";
  cfg.default_tool_frame = "link2";
  cfg.default_robot_object_name = "synthetic_robot";
  cfg.canonical_joint_names = {"jx", "jy", "jz", "jrz"};

  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr,
                                  std::move(stub), cfg, robot_model);

  // 1. Cartesian linear path crossing jx=0.54 > 0.50 fails with
  // GOAL_STATE_INVALID and clears result.trajectory.
  {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position.x = 0.54;
    goal.target_pose.pose.orientation.w = 1.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::GOAL_STATE_INVALID)
        << "msg=" << result.error_message;
    EXPECT_NE(result.error_message.find("ObjectWorld application limits"),
              std::string::npos)
        << "msg=" << result.error_message;
    EXPECT_TRUE(result.trajectory.points.empty());
  }

  // 2. Joint target outside ObjectWorld limits fails immediately before
  // planning with GOAL_STATE_INVALID.
  {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_ANY;
    goal.target_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
    goal.goal_joint_positions = {0.60, 0.0, 0.0, 0.0};

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::GOAL_STATE_INVALID)
        << "msg=" << result.error_message;
    EXPECT_NE(result.error_message.find("ObjectWorld application limits"),
              std::string::npos);
  }

  // 3. Start state slightly beyond ObjectWorld limit (within 1e-4 rad) is
  // clamped cleanly; larger violation fails with START_STATE_INVALID.
  {
    fake_service.robot_obj =
        MakeRobotObjectProto("synthetic_robot", {0.50005, 0.0, 0.0, 0.0},
                             {-1.0, -1.0, -1.0, -3.14}, {0.50, 1.0, 1.0, 3.14});
    fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position.x = 0.45;
    goal.target_pose.pose.orientation.w = 1.0;

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << "msg=" << result.error_message;
    ASSERT_FALSE(result.trajectory.points.empty());
    EXPECT_LE(result.trajectory.points.front().positions[0], 0.50);
  }
  {
    fake_service.robot_obj =
        MakeRobotObjectProto("synthetic_robot", {0.52, 0.0, 0.0, 0.0},
                             {-1.0, -1.0, -1.0, -3.14}, {0.50, 1.0, 1.0, 3.14});
    fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_ANY;
    goal.target_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
    goal.goal_joint_positions = {0.45, 0.0, 0.0, 0.0};

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::START_STATE_INVALID)
        << "msg=" << result.error_message;
    EXPECT_NE(result.error_message.find("ObjectWorld application limits"),
              std::string::npos);
  }

  // 4. Unknown planning group returns INVALID_GROUP_NAME cleanly.
  {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "nonexistent_group";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_ANY;
    goal.target_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
    goal.goal_joint_positions = {0.45, 0.0, 0.0, 0.0};

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::INVALID_GROUP_NAME);
  }

  // 5. Inverted ObjectWorld limits (lo > hi) fail closed instead of disabling
  // limit enforcement.
  {
    fake_service.robot_obj =
        MakeRobotObjectProto("synthetic_robot", {0.45, 0.0, 0.0, 0.0},
                             {1.0, -1.0, -1.0, -3.14}, {0.50, 1.0, 1.0, 3.14});
    fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.group_name = "arm";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_ANY;
    goal.target_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::TARGET_TYPE_JOINT;
    goal.goal_joint_positions = {0.45, 0.0, 0.0, 0.0};

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(goal, result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::FAILURE)
        << "msg=" << result.error_message;
    EXPECT_FALSE(result.error_message.empty());
  }

  server->Shutdown();
}

TEST(MotionPlanningPipelineTest,
     ValidateAndClampStartJointLimitsHandlesBoundsNoiseAndInvalidInputs) {
  const auto robot_model = BuildCartesian4DofTestModel();
  ASSERT_NE(robot_model, nullptr);
  const std::vector<std::string> joints = {"jx", "jy", "jz", "jrz"};
  const WorldJointPositionLimits limits{{-1.0, -1.0, -1.0, -3.14},
                                        {0.50, 1.0, 1.0, 3.14}};

  planning_scene::PlanningScene scene(robot_model);
  const auto set_joints = [&](const std::vector<double>& q) {
    auto& state = scene.getCurrentStateNonConst();
    state.setToDefaultValues();
    for (std::size_t i = 0; i < joints.size(); ++i) {
      state.setJointPositions(joints[i], &q[i]);
    }
    state.update();
  };

  // Lower-bound noise within 1e-4 rad clamps onto lo.
  set_joints({-1.00005, 0.0, 0.0, 0.0});
  EXPECT_TRUE(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                  scene, joints, limits)
                  .ok());
  EXPECT_DOUBLE_EQ(scene.getCurrentState().getVariablePosition("jx"), -1.0);

  // Lower-bound violation beyond tolerance is rejected.
  set_joints({-1.02, 0.0, 0.0, 0.0});
  EXPECT_EQ(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                scene, joints, limits)
                .code(),
            absl::StatusCode::kInvalidArgument);

  // Negative tolerance clamps to 0.0 so even 5e-5 rad beyond lo is rejected.
  set_joints({-1.00005, 0.0, 0.0, 0.0});
  EXPECT_EQ(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                scene, joints, limits, -1.0)
                .code(),
            absl::StatusCode::kInvalidArgument);

  // Non-finite joint value is rejected.
  set_joints({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0});
  EXPECT_EQ(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                scene, joints, limits)
                .code(),
            absl::StatusCode::kInvalidArgument);

  // Inverted bounds (lo > hi) and NaN bounds fail closed instead of calling
  // std::clamp with invalid bounds.
  set_joints({0.0, 0.0, 0.0, 0.0});
  const WorldJointPositionLimits inverted{{0.50005, -1.0, -1.0, -3.14},
                                          {0.50, 1.0, 1.0, 3.14}};
  EXPECT_EQ(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                scene, joints, inverted)
                .code(),
            absl::StatusCode::kInvalidArgument);

  const WorldJointPositionLimits nan_bounds{
      {std::numeric_limits<double>::quiet_NaN(), -1.0, -1.0, -3.14},
      {0.50, 1.0, 1.0, 3.14}};
  EXPECT_EQ(MotionPlanningPipeline::ValidateAndClampStartJointLimits(
                scene, joints, nan_bounds)
                .code(),
            absl::StatusCode::kInvalidArgument);
}

TEST(MotionPlanningPipelineTest,
     PlanMotionPublishesDisplayTrajectoryForLiveWorldOnlyAndReportsStopReason) {
  const auto robot_model =
      BuildCartesian4DofTestModel(/*with_link2_collision=*/true);
  ASSERT_NE(robot_model, nullptr);
  auto* arm_jmg = robot_model->getJointModelGroup("arm");
  ASSERT_NE(arm_jmg, nullptr);
  arm_jmg->setSolverAllocators(
      [](const JointModelGroup* jmg) -> kinematics::KinematicsBasePtr {
        auto solver = std::make_shared<AnalyticalCartesian4DofSolver>(
            /*max_x=*/1.0);
        solver->Configure(jmg->getParentModel());
        return solver;
      });

  FakeObjectWorldService fake_service;
  fake_service.root_obj = MakeRootObjectProto();
  fake_service.robot_obj =
      MakeRobotObjectProto("synthetic_robot", {0.2, 0.0, 0.0, 0.0});
  fake_service.objects = {fake_service.root_obj, fake_service.robot_obj};
  fake_service.transforms["robot-id"] = intrinsic::Pose3d::Identity();

  grpc::ServerBuilder builder;
  builder.RegisterService(&fake_service);
  auto server = builder.BuildAndStart();
  ASSERT_NE(server, nullptr);
  auto channel = server->InProcessChannel(grpc::ChannelArguments());
  std::shared_ptr<MotionPlanningPipeline::ObjectWorldStub> stub =
      ObjectWorldService::NewStub(channel);

  const std::string topic = "/test_display_planned_path";
  auto node = std::make_shared<rclcpp::Node>("motion_pipeline_display_test");
  std::mutex rx_mutex;
  std::vector<DisplayTrajectory> received;
  std::promise<void> first_msg_promise;
  std::promise<void> second_msg_promise;
  std::size_t promise_count = 0;
  auto sub = node->create_subscription<DisplayTrajectory>(
      topic, rclcpp::QoS(10),
      [&rx_mutex, &received, &first_msg_promise, &second_msg_promise,
       &promise_count](DisplayTrajectory::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(rx_mutex);
        received.push_back(*msg);
        ++promise_count;
        if (promise_count == 1) {
          first_msg_promise.set_value();
        } else if (promise_count == 2) {
          second_msg_promise.set_value();
        }
      });

  MotionPlanningPipelineConfig cfg;
  cfg.use_mock_hardware = false;
  cfg.publish_robot_base_tf = false;
  cfg.default_group_name = "arm";
  cfg.default_tool_frame = "link2";
  cfg.default_robot_object_name = "synthetic_robot";
  cfg.canonical_joint_names = {"jx", "jy", "jz", "jrz"};
  cfg.display_planned_path_topic = topic;
  MotionPlanningPipeline pipeline(node, /*planning_scene_client=*/nullptr,
                                  /*scene_synchronizer=*/nullptr, stub, cfg,
                                  robot_model);

  // Empty display_planned_path_topic disables publisher creation cleanly.
  {
    MotionPlanningPipelineConfig quiet_cfg = cfg;
    quiet_cfg.display_planned_path_topic.clear();
    MotionPlanningPipeline quiet_pipeline(
        node, /*planning_scene_client=*/nullptr,
        /*scene_synchronizer=*/nullptr, stub, quiet_cfg, robot_model);
    EXPECT_EQ(node->count_publishers(topic), 1u);
  }

  SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto match_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 &&
         std::chrono::steady_clock::now() < match_deadline) {
    exec.spin_some(std::chrono::milliseconds(10));
  }
  ASSERT_GT(sub->get_publisher_count(), 0u);

  auto make_linear_goal = [](const std::string& world_id, double target_x) {
    MotionPlanningPipeline::PlanMotionAction::Goal goal;
    goal.world_id = world_id;
    goal.group_name = "arm";
    goal.tool_frame = "link2";
    goal.motion_type =
        MotionPlanningPipeline::PlanMotionAction::Goal::MOTION_TYPE_LINEAR;
    goal.planning_pipeline = "cartesian";
    goal.target_type = MotionPlanningPipeline::PlanMotionAction::Goal::
        TARGET_TYPE_CARTESIAN_POSE;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position.x = target_x;
    goal.target_pose.pose.orientation.w = 1.0;
    return goal;
  };

  // 1. Live "world" and default "" world_id plans publish DisplayTrajectory
  // with populated trajectory_start.
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(make_linear_goal("world", 0.4), result, cancel);
    ASSERT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << result.error_message;
    exec.spin_until_future_complete(first_msg_promise.get_future(),
                                    std::chrono::seconds(2));
    {
      std::lock_guard<std::mutex> lock(rx_mutex);
      ASSERT_EQ(received.size(), 1u);
      EXPECT_EQ(received.front().model_id, robot_model->getName());
      EXPECT_FALSE(
          received.front().trajectory_start.joint_state.position.empty());
      ASSERT_EQ(received.front().trajectory.size(), 1u);
      EXPECT_FALSE(
          received.front().trajectory.front().joint_trajectory.points.empty());
    }

    MotionPlanningPipeline::PlanMotionAction::Result default_world_result;
    pipeline.PlanMotion(make_linear_goal("", 0.4), default_world_result,
                        cancel);
    ASSERT_EQ(default_world_result.error_code.val, MoveItErrorCodes::SUCCESS)
        << default_world_result.error_message;
    exec.spin_until_future_complete(second_msg_promise.get_future(),
                                    std::chrono::seconds(2));
    std::lock_guard<std::mutex> lock(rx_mutex);
    ASSERT_EQ(received.size(), 2u);
  }

  // 2. Preview world_id does NOT leak a DisplayTrajectory into RViz.
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(make_linear_goal("preview-42", 0.4), result, cancel);
    ASSERT_EQ(result.error_code.val, MoveItErrorCodes::SUCCESS)
        << result.error_message;
    std::promise<void> idle_promise;
    exec.spin_until_future_complete(idle_promise.get_future(),
                                    std::chrono::milliseconds(100));
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_EQ(received.size(), 2u);
  }

  // 3. Partial Cartesian interpolation blocked by IK stops cleanly and reports
  // "IK or joint-limit stop".
  {
    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(make_linear_goal("world", 1.5), result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::PLANNING_FAILED);
    EXPECT_NE(result.error_message.find("IK or joint-limit stop"),
              std::string::npos)
        << result.error_message;
  }

  // 4. Partial Cartesian interpolation blocked by an obstacle reports the
  // exact colliding link pair.
  {
    WorldObjectProto wall;
    wall.set_id("wall-id");
    wall.set_name("blocker_wall");
    wall.set_type(WorldObjectType::PHYSICAL_OBJECT);
    wall.mutable_parent()->set_id("root-id");
    auto& entity = (*wall.mutable_entities())["wall-body-id"];
    entity.set_id("wall-body-id");
    entity.set_name("body");
    auto& geom_set = (*entity.mutable_geometry_component()
                           ->mutable_named_geometries())["Intrinsic_Collision"];
    auto& named = (*geom_set.mutable_named_geometries())["box"];
    auto* prim = named.mutable_geometry()
                     ->mutable_inline_geometry_data()
                     ->mutable_exact_geometry()
                     ->mutable_primitive_set()
                     ->add_primitives();
    prim->mutable_shape()->mutable_box()->mutable_size()->set_x(0.06);
    prim->mutable_shape()->mutable_box()->mutable_size()->set_y(0.20);
    prim->mutable_shape()->mutable_box()->mutable_size()->set_z(0.20);

    fake_service.objects = {fake_service.root_obj, fake_service.robot_obj,
                            wall};
    fake_service.transforms["wall-id"] =
        intrinsic::Pose3d(EigenQuaterniond::Identity(),
                          intrinsic::eigenmath::Vector3d(0.50, 0.0, 0.0));

    MotionPlanningPipeline::PlanMotionAction::Result result;
    std::atomic<bool> cancel{false};
    pipeline.PlanMotion(make_linear_goal("world", 0.8), result, cancel);
    EXPECT_EQ(result.error_code.val, MoveItErrorCodes::PLANNING_FAILED);
    EXPECT_NE(result.error_message.find("Blocked by collision:"),
              std::string::npos)
        << result.error_message;
    EXPECT_NE(result.error_message.find("blocker_wall/body"), std::string::npos)
        << result.error_message;
  }

  exec.remove_node(node);
  server->Shutdown();
}

}  // namespace
}  // namespace moveit_planning_service

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
  }
  const int rc = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return rc;
}
