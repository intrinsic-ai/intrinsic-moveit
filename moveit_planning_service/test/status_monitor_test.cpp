// Copyright 2026 Intrinsic Innovation LLC

#include "moveit_planning_service/status_monitor.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "moveit_planning_interfaces/action/plan_motion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace moveit_planning_service {
namespace {

class StatusMonitorTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(StatusMonitorTest, UninitializedServiceReportsOfflineMoveGroup) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"use_mock_hardware", false},
      {"ros_service_call_timeout_sec", 0.05},
  });

  auto client = std::make_shared<MoveItStatusClient>(options);
  EXPECT_FALSE(client->is_disabled());

  const SubsystemHealthReport report = client->check_health();
  EXPECT_FALSE(report.healthy);
  EXPECT_EQ(report.title, "MoveIt move_group is Offline");
}

TEST_F(StatusMonitorTest, DisableAndEnableStateToggles) {
  rclcpp::NodeOptions options;
  auto client = std::make_shared<MoveItStatusClient>(options);

  EXPECT_FALSE(client->is_disabled());
  client->set_disabled(true);
  EXPECT_TRUE(client->is_disabled());
  client->set_disabled(false);
  EXPECT_FALSE(client->is_disabled());
}

TEST_F(StatusMonitorTest, RecordJointStateUpdatesInternalCache) {
  rclcpp::NodeOptions options;
  auto client = std::make_shared<MoveItStatusClient>(options);

  sensor_msgs::msg::JointState js;
  js.header.stamp = client->now();
  js.name = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
             "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  js.position = {0.0, -1.57, 1.57, 0.0, 0.0, 0.0};

  EXPECT_NO_THROW(client->record_joint_state(js));
}

TEST_F(StatusMonitorTest, MockHardwareModeFlag) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"use_mock_hardware", true},
  });

  auto client = std::make_shared<MoveItStatusClient>(options);
  EXPECT_TRUE(client->is_mock_hardware());
}

TEST_F(StatusMonitorTest, MissingActionServersReportsPlanningNodeOffline) {
  auto server_node = std::make_shared<rclcpp::Node>("mock_move_group_scene");
  auto scene_srv =
      server_node->create_service<moveit_msgs::srv::GetPlanningScene>(
          "/get_planning_scene",
          [](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
             std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response>
                 resp) { resp->scene.name = "test"; });

  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"use_mock_hardware", true},
      {"expect_collision_objects", false},
      {"ros_service_call_timeout_sec", 0.5},
  });
  auto client = std::make_shared<MoveItStatusClient>(options);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(server_node);
  exec.add_node(client);
  std::thread spin_thread([&exec]() { exec.spin(); });

  const SubsystemHealthReport report = client->check_health();
  exec.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  EXPECT_FALSE(report.healthy);
  EXPECT_EQ(report.title, "Planning Service Node Offline");
  EXPECT_NE(report.message.find("motion_planning/plan_motion"),
            std::string::npos);
}

TEST_F(StatusMonitorTest,
       MotionActionServerOnlyWithoutGraspActionServerReportsUnhealthy) {
  using PlanMotion = moveit_planning_interfaces::action::PlanMotion;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PlanMotion>;

  auto server_node =
      std::make_shared<rclcpp::Node>("mock_move_group_and_motion_only");
  auto scene_srv =
      server_node->create_service<moveit_msgs::srv::GetPlanningScene>(
          "/get_planning_scene",
          [](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
             std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response>
                 resp) { resp->scene.name = "test"; });
  auto motion_srv = rclcpp_action::create_server<PlanMotion>(
      server_node, "motion_planning/plan_motion",
      [](const rclcpp_action::GoalUUID&,
         const std::shared_ptr<const PlanMotion::Goal>&) {
        return rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<GoalHandle>&) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [](const std::shared_ptr<GoalHandle>&) {});

  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"use_mock_hardware", true},
      {"expect_collision_objects", false},
      {"ros_service_call_timeout_sec", 0.5},
  });
  auto client = std::make_shared<MoveItStatusClient>(options);

  auto probe_node = std::make_shared<rclcpp::Node>("status_monitor_probe_node");
  auto probe_scene_client =
      probe_node->create_client<moveit_msgs::srv::GetPlanningScene>(
          "/get_planning_scene");
  auto probe_motion_client = rclcpp_action::create_client<PlanMotion>(
      probe_node, "motion_planning/plan_motion");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(server_node);
  exec.add_node(client);
  exec.add_node(probe_node);
  std::thread spin_thread([&exec]() { exec.spin(); });

  ASSERT_TRUE(probe_scene_client->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(
      probe_motion_client->wait_for_action_server(std::chrono::seconds(2)));

  const SubsystemHealthReport report = client->check_health();
  exec.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  EXPECT_FALSE(report.healthy);
  EXPECT_EQ(report.title, "Planning Service Node Offline");
  EXPECT_NE(report.message.find("grasp_planning/plan_grasps"),
            std::string::npos);
}

}  // namespace
}  // namespace moveit_planning_service
