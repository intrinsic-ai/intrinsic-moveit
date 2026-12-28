# moveit_planning_service

Consolidated ROS 2 planning and scene synchronization service integrating MoveIt 2, MoveIt Task Constructor (MTC), and in-process World collision scene synchronization (`MoveitSceneSynchronizer`) for geometric motion planning and grasp candidate generation, designed to operate alongside upstream `flowstate_ros_bridge` (which handles `/tf` and `/joint_states`).

Intrinsic Core is the primary supported environment. Licensed users can also deploy the service through Flowstate.

## Launch Arguments Reference (`service.launch.py`)

`service.launch.py` dispatches to the per-workcell launch files [`omts.launch.py`](./launch/omts.launch.py) and [`lab_bb_01.launch.py`](./launch/lab_bb_01.launch.py) (which can also be launched directly).

| Argument | Default | Description |
| :--- | :--- | :--- |
| `robot_config` | `MoveItPlanningServiceConfig.robot_config` (or `omts`) | Workcell hardware configuration launch file to load (`omts` for UR5e OMTS, `lab_bb_01` for UR3e `lab_bb_01`). Defaults to `robot_config` from `/etc/intrinsic/runtime_config.pb` when deployed in a cluster, or `omts` locally; explicit `robot_config:=...` overrides both. |
| `headless` | `true` | When `true`, omits RViz visualization. When `false`, launches RViz. |
| `start_service_status_monitor` | `true` | Controls whether the `status_monitor` node runs to report `ServiceState` to the platform. |
| `use_mock_hardware` | `false` | When `true`, spawns mock `ros2_control` hardware, virtual joint static TF (`world -> base_link`), and controllers for standalone execution. |
| `intrinsic_core_ingress_address` | `localhost:17080` | Ingress Gateway endpoint for the World service. |
| `zenoh_router_address` | `tcp/localhost:7447` | Address of Zenoh router used for local execution. |
| `publish_world_root_tf` | `true` | In connected mode, controls whether to publish static transform `world -> root`. |
| `publish_robot_base_tf` | `true` | In connected mode, controls whether to publish static transform `robot_base_frame_id -> base_link`. |
| `expect_collision_objects` | `true` | When `true`, blocks planning readiness until collision objects appear in the planning scene. |
| `use_sim_time` | `false` | When `true`, uses simulation clock. |
| `ros_service_call_timeout_sec` | `5.0` | Timeout in seconds for internal ROS 2 service calls. |
| `add_collision_retry_interval_sec` | `2.0` | Interval in seconds between collision scene population checks. |
| `world_sync_interval_sec` | `2.0` | Interval in seconds for periodic background synchronization of World scene objects. |
| `rviz_config` | `...` | Path to custom RViz configuration file. |

---

## Integration Testing

Automated launch integration tests (`test_grasp_planning_integration.test.py` for `omts`, `test_grasp_planning_integration_lab_bb_01.test.py` for `lab_bb_01`, and `test_motion_planning_integration.test.py` for `/motion_planning/plan_motion`) and C++ unit tests (`motion_planning_pipeline_test`, `grasp_planning_pipeline_test`, `status_monitor_test`, and scene/transform tests) verify both motion and grasp planning pipelines with mock hardware.

Run the unit and integration tests with colcon:

```bash
colcon test --packages-select moveit_planning_service --event-handlers console_direct+
colcon test-result --verbose
```

---

## Testing ROS 2 Planning Endpoints

After launching the service (see [Development Source Build](../README.md#3-running-moveit_planning_service-from-source)), open a new terminal, source the workspace, and call the service endpoints:

```bash
source install/setup.bash
```

### 1. Add a Collision Object to Planning Scene

```bash
ros2 service call /apply_planning_scene moveit_msgs/srv/ApplyPlanningScene "{
  scene: {
    is_diff: true,
    world: {
      collision_objects: [{
        header: {frame_id: 'world'},
        id: 'test_object',
        operation: 0,
        primitives: [{
          type: 1,
          dimensions: [0.05, 0.05, 0.05]
        }],
        primitive_poses: [{
          position: {x: 0.3, y: 0.0, z: 0.2},
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
        }]
      }]
    }
  }
}"
```

### 2. Request Grasp Planning (`/grasp_planning/plan_grasps`)

The action accepts multiple candidate objects in one goal, divides `planning_timeout_sec` evenly across all candidates, and returns the valid grasps ranked by `grasp_quality`.

```bash
ros2 action send_goal /grasp_planning/plan_grasps \
  moveit_planning_interfaces/action/PlanGrasps \
  "{group_name: 'ur_manipulator',
    end_effector_group: 'hand',
    tool_frame: 'hande_tcp',
    planning_timeout_sec: 5.0,
    gripper_motion_duration_sec: 0.5,
    retract_dist_m: 0.1,
    surfaces: [0, 1, 2, 3, 4, 5],
    num_rotations: 4,
    max_num_grasps: 10,
    candidates: [{
      target: {id: 'test_object'},
      obj_dims_in_meters: {x: 0.05, y: 0.05, z: 0.05},
      obj_t_obj_center: {orientation: {w: 1.0}}
    }]}" \
  --feedback
```

### 3. Request Motion Planning (`/motion_planning/plan_motion`)

The action accepts joint, Cartesian pose, or relative Cartesian pose targets (`target_type: 0|1|2`), selects OMPL, Pilz, or Cartesian interpolation (`motion_type: 0|1|2`), and returns a `trajectory_msgs/JointTrajectory` in canonical ICON joint order with timing and dynamics fields left empty (time parameterization runs downstream in another skill).

```bash
ros2 action send_goal /motion_planning/plan_motion \
  moveit_planning_interfaces/action/PlanMotion \
  "{group_name: 'ur_manipulator',
    target_type: 0,
    goal_joint_positions: [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0],
    motion_type: 0,
    timeout_sec: 5.0}" \
  --feedback
```

Expected Response:

* `trajectory`: `trajectory_msgs/JointTrajectory` containing `joint_names` and `points[].positions` in canonical ICON joint order (empty velocities, accelerations, effort, and `time_from_start`).
* `error_code.val`: `1` (`SUCCESS`).

---

## Grasp Planning Benchmark

The benchmark measures the total time required to process an increasing number of candidate objects. Each measured run sends one action goal containing all candidates. The action currently plans those candidates sequentially.

Start the planning service in standalone mode:

```bash
source install/setup.bash
ros2 launch moveit_planning_service service.launch.py \
  robot_config:=omts \
  headless:=true \
  use_mock_hardware:=true \
  expect_collision_objects:=false \
  start_service_status_monitor:=false
```

In another terminal, run:

```bash
source install/setup.bash
ros2 run moveit_planning_service benchmark_grasp_planning.py \
  --candidate-counts 1 2 4 8 10 \
  --repetitions 5 \
  --planning-timeout-sec 10
```

---

## Troubleshooting Guide

### 1. Inspect Service Logs After Startup

Verify that MoveIt and the service endpoints are ready:

```text
[INFO] [moveit_planning_node]: MoveIt Planning Service started.
[INFO] [moveit_planning_node]: Ready to receive requests at:
[INFO] [moveit_planning_node]:  - motion_planning/plan_motion (action)
[INFO] [moveit_planning_node]:  - grasp_planning/plan_grasps (action)
[INFO] [moveit_planning_node]:  - ~/sync_collision_objects
```

### 2. Planning Node Blocking Waiting for Collision Objects

If running without scene objects or bridge, set `expect_collision_objects:=false` and `use_mock_hardware:=true`.

---

## Advertised ROS 2 Interfaces

| Endpoint | Type | Description |
| :--- | :--- | :--- |
| `motion_planning/plan_motion` | `moveit_planning_interfaces/action/PlanMotion` | Isolated per-request geometric motion planning action with progress feedback and cancellation |
| `grasp_planning/plan_grasps` | `moveit_planning_interfaces/action/PlanGrasps` | Multi-candidate MTC grasp-planning action with ranked results and progress feedback |
| `~/sync_collision_objects` | `std_srvs/srv/Trigger` | In-process World collision scene synchronization endpoint |
| `status_monitor` | `ServiceState` (gRPC) | Platform health and lifecycle service monitor |
