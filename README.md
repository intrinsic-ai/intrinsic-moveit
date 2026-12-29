# Intrinsic MoveIt Planning Service and Skills

![](../media/moveit-plan-grasp-and-move.gif)

This repository provides MoveIt and MoveIt Task Constructor planning services and skills for robotic applications running on [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core). It includes a unified ROS 2 planning service (consolidating planning, in-process World collision scene synchronization, and static root/base TF broadcasting alongside upstream `flowstate_ros_bridge`) and C++ client skills for motion and grasp planning.

Intrinsic Core is the primary supported deployment environment, supporting the `omts` (UR5e) and `lab_bb_01` (UR3e) workcell hardware configurations of [Intrinsic Open Machine Tending Solution](https://github.com/intrinsic-ai/intrinsic-omts). Users with a Flowstate license can also deploy and use these components through the Flowstate platform, see [here](docs/flowstate_integration.md).

> [!NOTE]
> This repository is still undergoing active development. Check out [our next steps](#next-steps) for what's to come.

## Repository Structure

* [`docs/`](./docs/): Deployment guides (e.g. [`flowstate_integration.md`](./docs/flowstate_integration.md)).
* [`moveit_planning_service/`](./moveit_planning_service/): Consolidated ROS 2 planning service exposing geometric motion planning through the `motion_planning/plan_motion` action and grasp planning through the `grasp_planning/plan_grasps` action, with in-process World scene synchronization and static root/base TF broadcasting.
* [`moveit_planning_interfaces/`](./moveit_planning_interfaces/): ROS 2 action and message definitions for motion and grasp planning (`PlanMotion.action`, `CollisionExclusionPair.msg`, `PlanGrasps.action`, `GraspCandidate.msg`, and `RankedGrasp.msg`).
* [`moveit_plan_motion_skill/`](./moveit_plan_motion_skill/): C++ client skill executing motion planning requests against the planning service.
* [`moveit_plan_grasp_skill/`](./moveit_plan_grasp_skill/): C++ client skill executing grasp planning requests against the planning service.
* [`robot_hardware_descriptions/`](./robot_hardware_descriptions/): First-party hardware descriptions (URDF/Xacro macros and Robotiq Hand-E / Orbbec Gemini 335Le meshes) for the `omts` (UR5e) and `lab_bb_01` (UR3e) workcells.
* [`third_party/robot_meshes_vendor/`](./third_party/robot_meshes_vendor/): Vendored Universal Robots UR3e and UR5e visual and collision meshes under their upstream BSD-3-Clause licenses.
* [`third_party/omts_moveit_config/`](./third_party/omts_moveit_config/) and [`third_party/lab_bb_01_moveit_config/`](./third_party/lab_bb_01_moveit_config/): Per-workcell MoveIt configuration packages containing SRDF, kinematics solver parameters, joint limits, controllers, and planning pipelines (OMPL, STOMP, Pilz).
* [`Makefile`](./Makefile): Automation script for building OCI container images, bundling assets and running tests.
* [`Dockerfile.service`](./Dockerfile.service): Multi-stage Dockerfile building and packaging `moveit_planning_service` into runtime container images.
* [`Dockerfile.skill`](./Dockerfile.skill): Dockerfile building and packaging skills (`moveit_plan_motion_skill` and `moveit_plan_grasp_skill`) into container images.

## Deployment & RViz Visualization on Intrinsic Core

When deployed with [Intrinsic Open Machine Tending Solution (`intrinsic-omts`)](https://github.com/intrinsic-ai/intrinsic-omts) (`//:omts_solution`), prebuilt `v0.1.0` release bundles (`moveit_planning_service.bundle.tar` and `moveit_plan_grasp_skill.bundle.tar`) are downloaded and started automatically in the cluster (`rs-moveit-planning-service-0` in `app-resources`):

* `--//:setup=omts` (default): runs `moveit_planning_service` with `robot_config: "omts"` (UR5e).
* `--//:setup=lab_bb_01` (`--config=lab_bb_01`): runs `moveit_planning_service` with `robot_config: "lab_bb_01"` (UR3e).

> [!IMPORTANT]
> To use MoveIt motion planning (`--motion_planner=moveit`) before the next
> release, build and sideload `moveit_planning_service.bundle.tar` and
> `moveit_plan_motion_skill.bundle.tar` from the repository root (the `make`
> targets download `./bin/inbuild` and `./bin/inctl` and write the bundles into
> `./images/`):

```bash
cp .env.template .env  # set SDK_VERSION and ROS_DISTRO (keep placeholder org/cluster for local builds)
make moveit_planning_service.bundle.tar moveit_plan_motion_skill.bundle.tar
./bin/inctl asset install --address=localhost:17080 ./images/moveit_planning_service.bundle.tar
./bin/inctl asset install --address=localhost:17080 ./images/moveit_plan_motion_skill.bundle.tar
```

Verify that the service pod is running with:

```bash
kubectl get pods -n app-resources
```

### Visualizing the Planning Scene in RViz

You can attach a standalone local RViz window directly to the running in-cluster `moveit_planning_service` pod over Zenoh (`127.0.0.1:7447`) without stopping the pod or compiling the C++ SDK/service packages:

```bash
# One-time lightweight setup for robot meshes and MoveIt RViz plugins
mkdir -p ~/ws_intrinsic_moveit/src && cd ~/ws_intrinsic_moveit/src
git clone https://github.com/intrinsic-ai/intrinsic-moveit.git
source /opt/ros/lyrical/setup.bash
cd ~/ws_intrinsic_moveit
sudo apt update && sudo apt install -y \
  ros-lyrical-rmw-zenoh-cpp \
  ros-lyrical-moveit-ros-visualization \
  ros-lyrical-moveit-task-constructor-visualization
rosdep install --from-paths \
  src/intrinsic-moveit/robot_hardware_descriptions \
  src/intrinsic-moveit/third_party \
  --ignore-src -r -y
colcon build --symlink-install \
  --packages-up-to omts_moveit_config lab_bb_01_moveit_config

# Launch RViz connected to the cluster Zenoh router
source ~/ws_intrinsic_moveit/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=0
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'

# Default OMTS cell (UR5e) — use lab_bb_01_moveit_config for Lab BB-01 (UR3e):
ros2 launch omts_moveit_config moveit_rviz.launch.py \
  rviz_config:=$HOME/ws_intrinsic_moveit/src/intrinsic-moveit/moveit_planning_service/rviz/motion_planning_service.rviz
```

![](../media/moveit-scene-sync.gif)

---

## Development Source Build

When modifying `moveit_planning_service` or the skills, build and run the workspace from source in a ROS 2 environment (e.g. Ubuntu 26 / Distrobox) or package new `.bundle.tar` release artifacts via `Makefile`.

### 1. Set Up Workspace & Import Dependencies

Clone dependencies using the `.repos` file for your ROS 2 distribution:

```bash
# Create workspace and clone into the source directory
mkdir -p ~/ws_intrinsic_moveit/src
cd ~/ws_intrinsic_moveit/src

git clone https://github.com/intrinsic-ai/intrinsic-moveit.git

# For ROS 2 Lyrical:
vcs import . < intrinsic-moveit/lyrical.repos --recursive

# For ROS 2 Jazzy:
# vcs import . < intrinsic-moveit/jazzy.repos --recursive

# Install system and ROS dependencies
cd ~/ws_intrinsic_moveit
# Set up rosdep with `sudo rosdep init` and `rosdep update` if not already done
rosdep install --from-paths . --ignore-src -r -y
```

### 2. Build Packages Locally

```bash
cd ~/ws_intrinsic_moveit

# On Lyrical, you might encounter build failures due to mismatch in system library versions, refer to the
# Troubleshooting section for more details.
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install \
  --packages-up-to moveit_planning_service moveit_plan_motion_skill moveit_plan_grasp_skill
```

To package `.bundle.tar` artifacts into `./images/`, run the `make` targets shown in [Deployment & RViz Visualization on Intrinsic Core](#deployment--rviz-visualization-on-intrinsic-core) from `~/ws_intrinsic_moveit/src/intrinsic-moveit` (add `moveit_plan_grasp_skill.bundle.tar` to also rebuild the grasp skill bundle).

### 3. Running `moveit_planning_service` from Source

#### Option A: Connected to Intrinsic Core via Zenoh

If `//:omts_solution` is already running an in-cluster `moveit_planning_service` instance, delete that service instance first so two planning nodes do not compete on `/grasp_planning/plan_grasps` or `/motion_planning/plan_motion` (`flowstate_ros_bridge` in `//:omts_solution` stays running and already streams `/tf` and `/joint_states` with its default configuration):

```bash
inctl service delete --address=localhost:17080 moveit_planning_service
```

Then launch your local build against the cluster Zenoh router (`127.0.0.1:7447`):

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=0
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'

# Launch unified planning service with RViz (defaults to robot_config:=omts;
# pass robot_config:=lab_bb_01 for the UR3e lab_bb_01 workcell)
source install/setup.bash
ros2 launch moveit_planning_service service.launch.py \
    robot_config:=omts \
    headless:=false \
    start_service_status_monitor:=false

# Or run in headless mode
# ros2 launch moveit_planning_service service.launch.py \
#     headless:=true \
#     start_service_status_monitor:=false
```

#### Option B: Standalone / Offline Mode (Mock Hardware)

For local testing without an Intrinsic Core connection or physical hardware, set `use_mock_hardware:=true` and `expect_collision_objects:=false` (and optionally `robot_config:=omts` or `robot_config:=lab_bb_01`):

```bash
source install/setup.bash
ros2 launch moveit_planning_service service.launch.py \
    robot_config:=omts \
    headless:=false \
    use_mock_hardware:=true \
    expect_collision_objects:=false \
    start_service_status_monitor:=false
```

For all planning service launch arguments, refer to [`moveit_planning_service/README.md`](./moveit_planning_service/README.md).

### 4. Testing Integration with ROS 2 Actions and Services

Once the service is running, open a new terminal (after sourcing `install/setup.bash`) to test the `/apply_planning_scene` service, `/grasp_planning/plan_grasps` action, and `/motion_planning/plan_motion` action. See [`moveit_planning_service/README.md`](./moveit_planning_service/README.md#testing-ros-2-planning-endpoints) for complete scene setup and grasp planning examples.

![](../media/moveit-mock-hardware.gif)

Send a motion planning goal to verify `/motion_planning/plan_motion` (returns a `trajectory_msgs/JointTrajectory` in canonical ICON joint order with timing and dynamics fields left empty):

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

### 5. Code Style & Linting

Verify and reformat code style across all C++ packages using `clang-format`:

```bash
# Check style
cd <workspace_dir>/src/intrinsic-moveit
make format-check

# Format code
cd <workspace_dir>/src/intrinsic-moveit
make format
```

---

## Troubleshooting Guide

### 1. Inspect Service Logs After Startup

Always verify startup logs in the terminal (for local runs) or via the **Text Logs Viewer** in the Intrinsic Solution Dashboard (for sideloaded cluster services):

```text
[INFO] [moveit_planning_node]: Publishing static transform: [world -> root]
[INFO] [moveit_planning_node]: Publishing static transform: [ur_module/base_link -> base_link]
[INFO] [moveit_planning_node]: MoveIt Planning Service started.
[INFO] [moveit_planning_node]: Ready to receive requests at:
[INFO] [moveit_planning_node]:  - motion_planning/plan_motion (action)
[INFO] [moveit_planning_node]:  - grasp_planning/plan_grasps (action)
[INFO] [moveit_planning_node]:  - ~/sync_collision_objects
```

### 2. Manual Collision Object Synchronization

To manually trigger collision scene re-synchronization with the World:

```bash
ros2 service call /moveit_planning_node/sync_collision_objects std_srvs/srv/Trigger "{}"
```

### 3. Planning Node Blocking on Startup in Standalone Mode

If running `moveit_planning_service` locally without a connected `flowstate_ros_bridge` or workcell scene, the planning node will block waiting for collision objects by default. Ensure `expect_collision_objects:=false` and `use_mock_hardware:=true` are set:

```bash
ros2 launch moveit_planning_service service.launch.py \
    headless:=false \
    use_mock_hardware:=true \
    expect_collision_objects:=false \
    start_service_status_monitor:=false
```

### 4. Build Failure in `sdk-ros/abseil_cpp_vendor`

When building the workspace locally, if `abseil_cpp_vendor` (from `sdk-ros`) fails with CMake or header conflict errors, check if system Abseil libraries (`libabsl*`) are installed on your host/container. Uninstall them before building again:

```bash
sudo apt remove "libabsl*"
```

### 5. Build failure `error while loading shared libraries: libxml2.so.2: cannot open shared object file: No such file or directory`.

Given that the source build of LLVM within `intrinsic_sdk_cmake` expects the `libxml2` version that was shipped with previous versions of Ubuntu, we add a compatibility symlink for Ubuntu 26's `libxml2.so.2` to the older `libxml2.so.16` with the following command:

```bash
sudo ln -s /usr/lib/x86_64-linux-gnu/libxml2.so.16 /usr/lib/x86_64-linux-gnu/libxml2.so.2
```

---

## Technical Architecture

1. **Unified Service Process**: `moveit_planning_service` hosts planning engines (`move_group`, `moveit_planning_node`), in-process World synchronization (`MoveitSceneSynchronizer`), and health reporting (`status_monitor`), eliminating multi-process IPC and startup race conditions. When deployed in a cluster, `service.launch.py` reads `MoveItPlanningServiceConfig.robot_config` (`"omts"` or `"lab_bb_01"`, defaulting to `"omts"`) from `/etc/intrinsic/runtime_config.pb` to select the workcell URDF and MoveIt configuration.
2. **In-Process Scene Synchronization & Upstream Bridge**: `PublishStaticTransforms` broadcasts static root/base transforms (`world -> root`, `ur_module/base_link -> base_link`) and `MoveitSceneSynchronizer` converts World glTF meshes and primitives into MoveIt collision objects, while upstream `flowstate_ros_bridge` streams `/joint_states` and `/tf` transforms.
3. **Planning Endpoints**: `moveit_planning_node` exposes the `motion_planning/plan_motion` and `grasp_planning/plan_grasps` ROS 2 actions, leveraging MoveIt and MoveIt Task Constructor (`MTC`).
4. **Skill Execution**: Sideloaded C++ skills (`moveit_plan_motion_skill` and `moveit_plan_grasp_skill`) communicate with the planning service over Zenoh/ROS 2 and return structured protobuf results. `moveit_plan_motion_skill` is stateless, resolves `tool_frame_offset` from `ObjectWorld`, and outputs a pure geometric trajectory `intrinsic_proto.motion_planning.v1.Path` for downstream time parameterization and execution by the ICON controller.

### Motion Planning and Trajectory Execution Flow

```mermaid
flowchart LR
    subgraph OMTS["intrinsic-omts: OMTS App and Motion Backend"]
        direction TB
        ROB["MoveItTwoStageMotionBackend"]
        S1["Stage 1: ai.intrinsic.moveit_plan_motion_skill"]
        S2["Stage 2: ai.intrinsic.execute_geometric_trajectory"]
        ROB -->|"Per move: bt.Retry > bt.Sequence"| S1
        S1 -->|"planned geometric trajectory"| S2
    end

    subgraph MOVEIT["intrinsic-moveit: Planning Skill and Service"]
        SKILL["MoveItPlanMotionSkill::PlanImpl()"]
        NODE["moveit_planning_node"]
        PIPE["MotionPlanningPipeline"]
        SKILL -->|"PlanMotion.action goal"| NODE
        NODE --- PIPE
        PIPE -->|"JointTrajectory\n(planned geometric trajectory)"| SKILL
    end

    subgraph EXEC["intrinsic-omts: Trajectory Parameterizer and Intrinsic Core"]
        PARAM["ParameterizeGeometricPath()\n(B-spline + TOPP-RA + CheckCollisions)"]
        ICON["ICON Control\n(ExecuteJointTrajectory)"]
        WORLD["ObjectWorld\n(gRPC / world_id)"]
        S2 --> PARAM
        PARAM -->|"JointTrajectoryPVA"| ICON
        ICON -->|"Sync sensed joints on exit"| WORLD
        PIPE -->|"Snapshot scene objects\nand joint limits"| WORLD
        SKILL -->|"Read target frames\nand start joints"| WORLD
    end

    S1 --- SKILL
```

---

## Next Steps

* **Single source of truth for hardware descriptions**: use upstream URDFs and meshes instead of maintaining them locally in `robot_hardware_descriptions` and `third_party/robot_meshes_vendor`.
* **Pixi workspace migration**: better dependency control and faster build times.
* **Abstract hardware definitions**: to better support different hardware configurations.

---

## Documentation and related repositories

* [**Intrinsic Developer Community**](https://developer.intrinsic.ai): Complete guides, interactive tutorials, and API references.

---

## Contributing and community

Contributions are welcome! Please review:

* [CONTRIBUTING.md](CONTRIBUTING.md): Details on signing the Google Contributor License Agreement (CLA), community guidelines, C++20 coding standards, and pull request workflows.
* [SECURITY.md](SECURITY.md): Instructions for reporting security vulnerabilities.

---

## License

This project is licensed under the [Apache 2.0 License](LICENSE). Third-party MoveIt configuration packages and vendored Universal Robots meshes under [`third_party/`](./third_party/) are distributed under their respective BSD-3-Clause licenses.

---

> **Disclaimer**: This is not an officially supported Google product.

---

### Trademark notice

"Intrinsic" and "Intrinsic Core" are trademarks of Intrinsic Innovation LLC. See [TRADEMARK.md](TRADEMARK.md) for usage guidelines.
