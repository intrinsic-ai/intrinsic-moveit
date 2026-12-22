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

#include <gtest/gtest.h>

#include "intrinsic/util/status/get_extended_status.h"
#include "intrinsic/world/proto/collision_action.pb.h"
#include "intrinsic/world/proto/collision_settings.pb.h"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

namespace ai::intrinsic::skills::moveit {
namespace {

using MoveItErrorCodes = moveit_msgs::msg::MoveItErrorCodes;

TEST(MoveItPlanMotionSkillTest, PopulateCollisionSettingsMapsExclusions) {
  intrinsic_proto::world::CollisionSettings settings;
  settings.set_disable_collision_checking(false);
  auto* rule = settings.add_collision_rules();
  rule->mutable_collision_action()->set_is_excluded(true);
  rule->add_left()->mutable_object()->mutable_by_name()->set_object_name(
      "gripper");
  rule->add_right()->mutable_object()->mutable_by_name()->set_object_name(
      "raw_stock_2x3x5");

  moveit_planning_interfaces::action::PlanMotion::Goal goal;
  ASSERT_TRUE(PopulateCollisionSettings(settings, goal).ok());
  EXPECT_FALSE(goal.disable_collision_checking);
  ASSERT_EQ(goal.excluded_collision_pairs.size(), 1u);
  EXPECT_EQ(goal.excluded_collision_pairs[0].object_a, "gripper");
  EXPECT_EQ(goal.excluded_collision_pairs[0].object_b, "raw_stock_2x3x5");
}

TEST(MoveItPlanMotionSkillTest,
     PopulateCollisionSettingsMapsDisableCollisionCheckingAndRejectsMinMargin) {
  intrinsic_proto::world::CollisionSettings disabled_settings;
  disabled_settings.set_disable_collision_checking(true);
  moveit_planning_interfaces::action::PlanMotion::Goal goal;
  ASSERT_TRUE(PopulateCollisionSettings(disabled_settings, goal).ok());
  EXPECT_TRUE(goal.disable_collision_checking);

  intrinsic_proto::world::CollisionSettings margin_settings;
  margin_settings.set_minimum_margin(0.02f);
  const absl::Status status = PopulateCollisionSettings(margin_settings, goal);
  EXPECT_EQ(status.code(), absl::StatusCode::kUnimplemented);
}

TEST(MoveItPlanMotionSkillTest, RejectsCustomCollisionMargins) {
  intrinsic_proto::world::CollisionSettings settings;
  auto* rule = settings.add_collision_rules();
  rule->mutable_collision_action()->mutable_margin()->set_hard_margin(0.01f);

  moveit_planning_interfaces::action::PlanMotion::Goal goal;
  const absl::Status status = PopulateCollisionSettings(settings, goal);
  EXPECT_EQ(status.code(), absl::StatusCode::kUnimplemented);
}

TEST(MoveItPlanMotionSkillTest, RejectsNonExclusionCollisionRules) {
  intrinsic_proto::world::CollisionSettings settings;
  auto* rule = settings.add_collision_rules();
  rule->mutable_collision_action()->set_is_excluded(false);
  rule->add_left()->mutable_object()->mutable_by_name()->set_object_name(
      "gripper");
  rule->add_right()->mutable_object()->mutable_by_name()->set_object_name(
      "raw_stock_2x3x5");

  moveit_planning_interfaces::action::PlanMotion::Goal goal;
  const absl::Status status = PopulateCollisionSettings(settings, goal);
  EXPECT_EQ(status.code(), absl::StatusCode::kUnimplemented);
}

TEST(MoveItPlanMotionSkillTest, MapsMoveItErrorCodesToStructuredStatusCodes) {
  const auto check_code = [](int32_t moveit_code, bool is_linear,
                             uint32_t expected_ext_code,
                             absl::StatusCode expected_generic) {
    const absl::Status st =
        MoveItErrorCodeToStatus(moveit_code, "detail", is_linear);
    EXPECT_EQ(st.code(), expected_generic);
    const auto ext = ::intrinsic::GetExtendedStatus(st);
    ASSERT_TRUE(ext.has_value());
    EXPECT_EQ(ext->status_code().component(), kSkillComponentId);
    EXPECT_EQ(ext->status_code().code(), expected_ext_code);
  };

  EXPECT_TRUE(
      MoveItErrorCodeToStatus(MoveItErrorCodes::SUCCESS, "", false).ok());
  EXPECT_EQ(
      MoveItErrorCodeToStatus(MoveItErrorCodes::PREEMPTED, "cancel", false)
          .code(),
      absl::StatusCode::kCancelled);
  check_code(MoveItErrorCodes::START_STATE_IN_COLLISION, false,
             kCollisionErrorCode, absl::StatusCode::kFailedPrecondition);
  check_code(MoveItErrorCodes::INVALID_MOTION_PLAN, false, kCollisionErrorCode,
             absl::StatusCode::kFailedPrecondition);
  check_code(MoveItErrorCodes::NO_IK_SOLUTION, false, kIkErrorCode,
             absl::StatusCode::kNotFound);
  check_code(MoveItErrorCodes::PLANNING_FAILED, true, kLinearCartesianErrorCode,
             absl::StatusCode::kFailedPrecondition);
  check_code(MoveItErrorCodes::PLANNING_FAILED, false, kPlanningErrorCode,
             absl::StatusCode::kInternal);
  check_code(MoveItErrorCodes::GOAL_STATE_INVALID, false, kJointLimitErrorCode,
             absl::StatusCode::kInvalidArgument);
  check_code(MoveItErrorCodes::INVALID_GROUP_NAME, false, kPlanningErrorCode,
             absl::StatusCode::kInvalidArgument);
  check_code(MoveItErrorCodes::INVALID_LINK_NAME, false, kPlanningErrorCode,
             absl::StatusCode::kInvalidArgument);
  check_code(MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS, false,
             kPlanningErrorCode, absl::StatusCode::kInvalidArgument);
  check_code(MoveItErrorCodes::UNRECOGNIZED_GOAL_TYPE, false,
             kPlanningErrorCode, absl::StatusCode::kInvalidArgument);
  check_code(MoveItErrorCodes::TIMED_OUT, false, kPlanningErrorCode,
             absl::StatusCode::kDeadlineExceeded);
}

TEST(MoveItPlanMotionSkillTest, BuildSkillResultConvertsPathAndRejectsEmpty) {
  moveit_planning_interfaces::action::PlanMotion::Result empty_res;
  EXPECT_FALSE(BuildSkillResult(empty_res).ok());

  moveit_planning_interfaces::action::PlanMotion::Result ok_res;
  ok_res.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint",
                        "elbow_joint",        "wrist_1_joint",
                        "wrist_2_joint",      "wrist_3_joint"};
  ok_res.planning_time_sec = 0.12;
  moveit_planning_interfaces::msg::JointWaypoint wp;
  wp.positions = {0.0, -1.57, 1.57, -1.57, 1.57, 0.0};
  ok_res.waypoints.push_back(wp);

  auto skill_res_or = BuildSkillResult(ok_res);
  ASSERT_TRUE(skill_res_or.ok());
  ASSERT_EQ((*skill_res_or)->path().waypoints_size(), 1);
  ASSERT_EQ((*skill_res_or)->joint_names_size(), 6);
  EXPECT_EQ((*skill_res_or)->joint_names(0), "shoulder_pan_joint");
  EXPECT_EQ((*skill_res_or)->joint_names(5), "wrist_3_joint");
  ASSERT_EQ((*skill_res_or)->path().waypoints(0).joints_size(), 6);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(0), 0.0);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(1), -1.57);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(2), 1.57);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(3), -1.57);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(4), 1.57);
  EXPECT_DOUBLE_EQ((*skill_res_or)->path().waypoints(0).joints(5), 0.0);
  EXPECT_DOUBLE_EQ((*skill_res_or)->planning_time_sec(), 0.12);
}

}  // namespace
}  // namespace ai::intrinsic::skills::moveit
