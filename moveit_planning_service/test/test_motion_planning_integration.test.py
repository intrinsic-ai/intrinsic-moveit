# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Offline mock-hardware integration test for /motion_planning/plan_motion."""

import os
from pathlib import Path
import sys
from typing import Any
import unittest

os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_zenoh_cpp')

_TEST_DIR = str(Path(__file__).resolve().parent)
if _TEST_DIR not in sys.path:
    sys.path.insert(0, _TEST_DIR)

from action_msgs.msg import GoalStatus  # noqa: E402
from grasp_planning_integration_common import (  # noqa: E402
    build_grasp_planning_test_description,
)
import launch_testing.markers  # noqa: E402
from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402
from moveit_planning_interfaces.action import PlanMotion  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return build_grasp_planning_test_description(robot_config='omts')


generate_test_description.__ready_to_test_action_timeout__ = 60.0


class TestMotionPlanningIntegration(unittest.TestCase):
    EXPECTED_JOINTS = (
        'shoulder_pan_joint',
        'shoulder_lift_joint',
        'elbow_joint',
        'wrist_1_joint',
        'wrist_2_joint',
        'wrist_3_joint',
    )

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_motion_planning_integration')
        self.client = ActionClient(
            self.node, PlanMotion, '/motion_planning/plan_motion'
        )
        self.assertTrue(
            self.client.wait_for_server(timeout_sec=45.0),
            'Timed out waiting for /motion_planning/plan_motion',
        )

    def tearDown(self):
        self.node.destroy_node()

    def _send_and_wait(
        self, goal: PlanMotion.Goal, timeout_sec: float = 20.0
    ) -> Any:
        goal_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self.node, goal_future, timeout_sec=timeout_sec
        )
        handle = goal_future.result()
        self.assertIsNotNone(handle)
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self.node, result_future, timeout_sec=timeout_sec
        )
        return result_future.result()

    def test_joint_target_ompl_and_ptp(self):
        for motion_type in (
            PlanMotion.Goal.MOTION_TYPE_ANY,
            PlanMotion.Goal.MOTION_TYPE_JOINT,
        ):
            goal = PlanMotion.Goal()
            goal.group_name = 'ur_manipulator'
            goal.target_type = PlanMotion.Goal.TARGET_TYPE_JOINT
            goal.motion_type = motion_type
            goal.start_joint_positions = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]
            goal.goal_joint_positions = [0.3, -1.4, -1.5, -1.5708, 1.5708, 0.0]
            goal.timeout_sec = 5.0

            resp = self._send_and_wait(goal)
            self.assertEqual(resp.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertEqual(resp.result.error_code.val, MoveItErrorCodes.SUCCESS)
            self.assertEqual(
                tuple(resp.result.trajectory.joint_names), self.EXPECTED_JOINTS
            )
            self.assertGreaterEqual(len(resp.result.trajectory.points), 2)
            for pt in resp.result.trajectory.points:
                self.assertEqual(len(pt.positions), len(self.EXPECTED_JOINTS))
                self.assertEqual(len(pt.velocities), 0)
                self.assertEqual(len(pt.accelerations), 0)
                self.assertEqual(len(pt.effort), 0)

    def test_relative_linear_cartesian(self):
        goal = PlanMotion.Goal()
        goal.group_name = 'ur_manipulator'
        goal.tool_frame = 'hande_tcp'
        goal.target_type = PlanMotion.Goal.TARGET_TYPE_RELATIVE_CARTESIAN_POSE
        goal.motion_type = PlanMotion.Goal.MOTION_TYPE_LINEAR
        goal.start_joint_positions = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]
        goal.relative_pose.position.z = 0.05
        goal.relative_pose.orientation.w = 1.0
        goal.timeout_sec = 5.0

        resp = self._send_and_wait(goal)
        self.assertEqual(resp.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(resp.result.error_code.val, MoveItErrorCodes.SUCCESS)
        self.assertEqual(
            tuple(resp.result.trajectory.joint_names), self.EXPECTED_JOINTS
        )
        self.assertGreaterEqual(len(resp.result.trajectory.points), 2)
        for pt in resp.result.trajectory.points:
            self.assertEqual(len(pt.positions), len(self.EXPECTED_JOINTS))
            self.assertEqual(len(pt.velocities), 0)
            self.assertEqual(len(pt.accelerations), 0)
            self.assertEqual(len(pt.effort), 0)

    def test_rejects_wrist_3_beyond_omts_application_limits(self):
        goal = PlanMotion.Goal()
        goal.group_name = 'ur_manipulator'
        goal.target_type = PlanMotion.Goal.TARGET_TYPE_JOINT
        goal.motion_type = PlanMotion.Goal.MOTION_TYPE_ANY
        goal.start_joint_positions = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]
        # -3.70 rad is below OMTS wrist_3_joint min_position (-3.6651914 rad).
        goal.goal_joint_positions = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, -3.70]
        goal.timeout_sec = 5.0

        resp = self._send_and_wait(goal)
        self.assertEqual(resp.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(
            resp.result.error_code.val, MoveItErrorCodes.GOAL_STATE_INVALID
        )
