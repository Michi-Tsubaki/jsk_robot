# detachable_tools

Detachable surgical tools for the hands, driven by Dynamixel motors (ROS 1 / ROS 2).

| Tool | Hardware | Model |
| --- | --- | --- |
| `gripper` | <img src="figs/real_hand.jpg" width="200"> | <img src="figs/sim_gripper_oblique.png" width="260"> |
| `needle_holder` | <img src="figs/real_holder.jpg" width="200"> | <img src="figs/sim_needle_holder_oblique.png" width="260"> |
| `pean` (alias `hemostat`) | Simulation only | <img src="figs/sim_pean_oblique.png" width="260"> |

**Contents**

1. [Setup](#1-setup)
2. [Launch the hands](#2-launch-the-hands)
3. [Command the hands](#3-command-the-hands) (CLI / service / Python / EusLisp)
4. [Topics](#4-topics)
5. [NEXTAGE tool exchange](#5-nextage-tool-exchange)
6. [Force telemetry](#6-force-telemetry)
7. [Add a new tool](#7-add-a-new-tool)
8. [Model assets](#8-model-assets)

---

## 1. Setup

### Build

| | ROS 1 | ROS 2 |
| --- | --- | --- |
| Import | `vcs import src < src/jsk-ros-pkg/jsk_robot/jsk_hand/detachable_tools/ros1.yaml` | `vcs import src < src/jsk-ros-pkg/jsk_robot/jsk_hand/detachable_tools/ros2.yaml` |
| Dependencies | `rosdep install -iry --from-paths src` | `rosdep install -iry --from-paths src` |
| Build | `catkin build detachable_tools` | `colcon build --packages-up-to detachable_tools` |

Run these commands in the workspace root.

### Device names (`/dev/lhand`, `/dev/rhand`)

```bash
sudo scripts/create_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Motor IDs

| Motor | Tool name | Left ID | Right ID |
| --- | --- | ---: | ---: |
| Detacher | `detacher` | 0 | 1 |
| Gripper | `gripper`, `generic` | 2 | 3 |
| Needle holder | `needle_holder` | 4 | 5 |
| Forceps | `forceps` | 6 | 7 |
| YUBI | `yubi` ([details](meshes/yubi/README.md)) | 8 | 9 |
| Pean | `pean` | – (mock hardware) | – (mock hardware) |

### Calibrated targets

Both motors are XC330-T288 motors in current-based position control (mode 5).
Targets are motor joint angles.

| Hand / tool | ID | Open (rad) | Close (rad) | Close effort (N·m) | Close goal current (mA) | Current limit (mA) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Left `forceps` | 6 | -2.12 | -3.00 | 0.50 | ≈435 | 600 |
| Right `needle_holder` | 5 | -1.87 | 0.000 | 0.50 | ≈435 | 600 |

The current limit is stored in each motor's EEPROM.

---

## 2. Launch the hands

The launch files and arguments are the same in both ROS versions.

- ROS 2: `ros2 launch detachable_tools <name>.launch.xml ...`
- ROS 1: `roslaunch detachable_tools <name>.launch ...`

### Launch files

| Launch | Use | Example |
| --- | --- | --- |
| `dual_hand_auto` | Both hands; **detects the attached tools** at startup | `ros2 launch detachable_tools dual_hand_auto.launch.xml` |
| `dual_hand` | Both hands with the tools given | `ros2 launch detachable_tools dual_hand.launch.xml left_tool:=gripper right_tool:=needle_holder` |
| `hand_control` | One hand with the tool given | `ros2 launch detachable_tools hand_control.launch.xml side:=lhand tool:=gripper` |
| `hand_detacher` | One hand, detacher only (no tool) | `ros2 launch detachable_tools hand_detacher.launch.xml side:=lhand` |
| `dual_detacher` | Both hands, detacher only | `ros2 launch detachable_tools dual_detacher.launch.xml` |
| `hand_model` | Model display only (no hardware) | `ros2 launch detachable_tools hand_model.launch.xml side:=rhand tool:=pean` |

Stop other hand launches before you start `dual_hand_auto`.
Detection runs once at startup. To detect again, restart the launch, or use [`set_tool`](#switch-the-tool-service).

### Main arguments

| Argument | Launch files | Default | Description |
| --- | --- | --- | --- |
| `side` | `hand_control`, `hand_detacher`, `hand_model` | `lhand` | `lhand` or `rhand` |
| `tool` | `hand_control`, `hand_model` | `generic` | `generic`, `gripper`, `needle_holder`, `forceps`, `yubi`, `pean` |
| `left_tool`, `right_tool` | `dual_hand` | `generic` | Tool on each hand |
| `include_detacher` | `dual_hand_auto`, `hand_control` | `true` | Set `false` for tool-only hardware |
| | `dual_hand` | `false` | |
| `port_name` | single-hand launch files | `/dev/<side>` | Serial port |
| `left_port_name`, `right_port_name` | dual-hand launch files | `/dev/lhand`, `/dev/rhand` | Serial ports |
| `baud_rate` | all hardware launch files | `57600` | Dynamixel baud rate |
| `publish_tool_force` | `hand_control` | `true` | Start the [tool force](#tool-opening-force) node |
| `tool_force_input_unit` | `hand_control` | `torque_nm` | `torque_nm`, `current_a` or `current_ma` |
| `publish_wrist_wrench` | `hand_control` | `true` | Start the [wrist sensor](#six-axis-wrist-sensor) node |
| `wrist_wrench_input` | `hand_control` | `wrench_raw` | Input topic from the sensor driver |
| `wrist_sensor_config` | `hand_control` | `config/wrist_sensors.json` | Wrist sensor frames and calibration |
| `publish_static_tf` | `hand_control`, `hand_model` | `false` | Publish a static TF from `parent_frame` to the hand |
| `parent_frame`, `static_xyz`, `static_rpy` | `hand_control`, `hand_model` | `""`, `0 0 0`, `0 0 0` | Static TF parameters |

With `dual_hand_auto`, a side where only a tool responds starts with the detacher disabled.

---

## 3. Command the hands

### Operations

| Operation | CLI command | Python | EusLisp |
| --- | --- | --- | --- |
| Release tool | `detach` | `detach()` | `(send *lhand* :detach)` |
| Lock tool | `attach` | `attach()` | `(send *lhand* :attach)` |
| Gripper open / close | `open` / `close` | `open()` / `close()` | `:open` / `:close` |
| Needle holder open / close | `open-holder` / `close-holder` | `open_holder()` / `close_holder()` | `:open-holder` / `:close-holder` |
| Forceps open / close | `open-forceps` / `close-forceps` | `open_forceps()` / `close_forceps()` | `:open-forceps` / `:close-forceps` |
| Scissors open / close | `open-scissors` / `close-scissors` | `open_scissors()` / `close_scissors()` | `:open-scissors` / `:close-scissors` |
| Any named pose | – | `move_named("open", "needle_holder")` | `(send *lhand* :move-named "open" :tool "needle_holder")` |

The named poses are the `<group_state>`s in `srdf/lhand.srdf` and `srdf/rhand.srdf`.

### CLI

```bash
ros2 run detachable_tools hand_command.py --side lhand close
ros2 run detachable_tools hand_command.py --side lhand detach --current-ma 300 --duration 1.0
```

| Option | Default | Description |
| --- | --- | --- |
| `--side` | (required) | `lhand` or `rhand` |
| `<command>` | (required) | A CLI command from the table above |
| `--duration` | `1.0` | Motion time (s) |
| `--effort` | – | Grasp effort (N·m) |
| `--current-ma` | – | Detacher current (mA) |
| `--dry-run` | off | Print the command without sending it |

### Python

```python
from hand_controller import LHandController, RHandController

lhand = LHandController()
lhand.detach()
lhand.close(effort=0.5)   # effort: grasp torque [N·m]
lhand.move_named("open", "needle_holder")
```

Every motion method takes `wait=True`, `tm=1.0` (s), `velocity`, `acceleration` and `effort`.

### EusLisp

```lisp
(load "package://detachable_tools/euslisp/all.l")
(lhand-init)
(send *lhand* :close)
(send *lhand* :detach :tm 1.0)
```

`euslisp/tool-change.l` switches the robot model, the IK target and the running hand together:

| Function | Example |
| --- | --- |
| `tool-setup-robot` | `(tool-setup-robot *nextage* :robot-kind :nextage)` |
| `attach-tool` | `(attach-tool *nextage* :rarm :needle-holder :physical t :restart-control t)` |
| `tool-ik` | `(tool-ik *nextage* :rarm target-coords :rotation-axis t)` |
| `detach-tool` | `(detach-tool *nextage* :rarm :physical t :restart-control t)` |

### Switch the tool (service)

Change the tool without restarting the launch. All services are `std_srvs/Trigger`.

| Service | Description |
| --- | --- |
| `/<side>/set_tool/<tool>` | `<tool>`: `detacher`, `generic`, `gripper`, `needle_holder`, `forceps`, `yubi`, `pean` |
| `/<side>/get_tool_state` | Return the selected tool |

```bash
ros2 service call /lhand/set_tool/needle_holder std_srvs/srv/Trigger
ros2 service call /lhand/get_tool_state std_srvs/srv/Trigger
```

---

## 4. Topics

All topics are in the `/lhand` or `/rhand` namespace.

| Topic | Type | Contents |
| --- | --- | --- |
| `detected_tool` | `diagnostic_msgs/DiagnosticArray` | Startup scan: port, responding IDs, tool, attached (`dual_hand_auto` only) |
| `tool_state` | `diagnostic_msgs/DiagnosticArray` | Selected tool, attached, motor IDs |
| `hand_description` | `diagnostic_msgs/DiagnosticArray` | Selected model and motor specifications |
| `joint_states` | `sensor_msgs/JointState` | Motor position, velocity and effort |
| `tool_force`, `tool_force/status` | see [6](#6-force-telemetry) | Tool opening force |
| `wrist_wrench`, `wrist_wrench/status` | see [6](#6-force-telemetry) | Six-axis wrist sensor |

- `detected_tool` is a startup snapshot. `tool_state` is the selected model.
  Neither shows that motor communication works; check `controller_manager` for that.
- The first three topics are latched (ROS 1) or transient-local (ROS 2):

```bash
ros2 topic echo /lhand/detected_tool --qos-durability transient_local --qos-reliability reliable --once
rostopic echo -n 1 /rhand/tool_state   # ROS 1
```

---

## 5. NEXTAGE tool exchange

The NEXTAGE picks up and returns tools on a fork rack.
This requires ROS 2 Jazzy, with `nextage_tutorials` and `nextage_description` built.

```bash
sudo apt install ros-jazzy-apriltag-ros python3-scipy python3-opencv
```

For the Viser scripts, use a Python environment with Scikit-Robot, Viser, trimesh and Rtree
(and `python-fcl` for hardware). Run them from this package directory with this prefix:

```bash
export PYTHONPATH="src:${PYTHONPATH}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
```

### Entry points

| Goal | Command |
| --- | --- |
| Simulation (RViz) | `ros2 run detachable_tools apriltag_fork_sim.py` |
| Simulation of the left rack (RViz + Viser) | `python3 scripts/apriltag_fork_sim.py --config config/left_rack_fork_simulation.yaml --viser --loop` |
| Simulation (Viser only) | `python3 scripts/nextage_detachable_tool_demo.py --open-browser` |
| Real robot viewer | `ROS_DOMAIN_ID=77 python3 scripts/nextage_detachable_tool_demo.py --hardware` |
| Real robot, one motion from the CLI | `python3 scripts/nextage_detachable_tool_demo.py --hardware-station 3 --go-detach --execute` |
| Live AprilTag detector | `ros2 launch detachable_tools left_rack_live_apriltag.launch.py image:=/left_wrist/image_rect camera_info:=/left_wrist/camera_info` |
| Service API | `ros2 run detachable_tools nextage_fork_server.py --config <yaml> [--hardware]` |

The Viser viewer opens at <http://127.0.0.1:8771>.

### Rack

| Station | Tool | AprilTag ID (sim) | AprilTag ID (real) |
| ---: | --- | ---: | ---: |
| 1 | YUBI | 1 | – |
| 2 | Gripper holding tissue forceps | 2 | – |
| 3 | Needle holder (sim) / Generic (real) | 3 | 0 |

### Options

`apriltag_fork_sim.py` (simulation) and `nextage_detachable_tool_demo.py` (Viser, simulation and hardware):

| Option | Script | Description |
| --- | --- | --- |
| `--config FILE` | both | Rack configuration (default: sim `config/fork_simulation.yaml`, demo `config/left_rack_fork_simulation.yaml`) |
| `--station N` | both | Station to exchange (default: `default_station` in the config, 3 for the left rack) |
| `--once` | both | Exit after one detach/attach cycle |
| `--output DIR` | both | Log directory (default: `/tmp/apriltag_fork_sim` or `/tmp/nextage_detachable_tool_demo`) |
| `--open-browser` | both | Open the Viser viewer in a browser |
| `--viser-port` | both | Viser port (default: `8771`) |
| `--eus-replay DIR` | both | Export the first checked cycle for EusLisp |
| `--domain-id` | both | ROS domain (simulation: 87, hardware: `ROS_DOMAIN_ID`) |
| `--no-rviz` | sim | Run without RViz |
| `--loop` | sim | Repeat the cycle |
| `--viser` | sim | Also show the simulation in Viser |
| `--hardware` | demo | Live viewer of the real robot |
| `--hardware-station N` | demo | Plan one motion of station N from the live joint state |
| `--go-detach` / `--go-attach` | demo | Taught or calibrated detach / attach (with `--hardware-station`) |
| `--fixed-position` | demo | Use the recorded station position without the camera (with `--hardware-station`) |
| `--observe-only` | demo | Stop before the live tag phase (with `--hardware-station`) |
| `--admittance[=true\|false]` | demo | Send commands through the admittance reference controller |
| `--execute` | demo | **Move the real robot.** Without it, the motion is only planned and checked |

### Real robot viewer (`--hardware`)

| Tab / button | Function |
| --- | --- |
| **サーボオン** | Enable commands from the viewer |
| **緊急停止** | Cancel the trajectory and disable commands |
| **固定位置** (default) | Go to the recorded station position without the camera |
| **観測・接近** | Observe, confirm 5 AprilTag detections, then approach |
| **手首操作** | Drag a wrist gizmo to move the wrist (no collision check) |
| **工具ラック** → **go-detach** / **go-attach** | Taught exchange at station 3 |
| **アドミッタンス起動** | Start force compensation and the admittance controllers |

Admittance steps:

1. **アドミッタンス起動** tab: start force compensation, then **着脱用の参照経路を起動**.
   Stop the standalone bringup first; both publish to the robot.
2. Enable **アドミッタンス**, and wait until **参照アクション** shows **接続済み**.
3. Press **サーボオン**.
4. If the reference controllers stop, use **着脱用の参照経路だけを停止** and start them again.

### EusLisp

| File | Function | Description |
| --- | --- | --- |
| `euslisp/nextage-rack-native.l` | `(go-detach 3 :execute t)` | Taught detach at station 3 (start from a taught waypoint) |
| | `(go-attach 3 :execute t)` | Taught attach at station 3 |
| | `:admittance t`, `:file "<waypoints.yaml>"` | Use admittance / other waypoints |
| `euslisp/nextage-rack-demo.l` | `(nextage-rack-hardware 3 "scripts/nextage_detachable_tool_demo.py" :fixed-position t :execute t)` | Run the Python planner |
| | `(nextage-rack-demo "/tmp/nextage-rack-eus")` | Replay a cycle exported with `--eus-replay` |
| `euslisp/fork-exchange.l` | `(nextage-fork-plan-detach)`, `(nextage-fork-detach)`, ... | Call the service API |

Without `:execute t`, the motion is only checked.
Load `nextage-rack-demo.l` in `irteusgl`; add `:python "/path/to/python"` if needed.

### Service API (`nextage_fork_server.py`)

```bash
ros2 run detachable_tools nextage_fork_server.py \
  --config "$(ros2 pkg prefix detachable_tools)/share/detachable_tools/config/nextage_fork_api.yaml"
```

| Service (`std_srvs/Trigger`) | Description |
| --- | --- |
| `/fork_exchange/plan_detach`, `/fork_exchange/plan_attach` | Plan and check the path |
| `/fork_exchange/detach`, `/fork_exchange/attach` | Run the exchange |

The response `message` is JSON. Python client: `detachable_tools_common.fork_api.NextageForkAPI`.
Joint states, camera TF and AprilTag TF must be published, and the tag must be visible.

### Configuration files

| File | Contents |
| --- | --- |
| `config/fork_simulation.yaml` | Default simulation |
| `config/left_rack_fork_simulation.yaml` | Left rack (copy it and fill `hardware_exchange` for the real rack) |
| `config/left_rack_hardware_waypoints.yaml` | Taught waypoints of station 3 |
| `config/nextage_fork_api.yaml` | Service API |

For hardware, set the measured values and `calibrated: true`.
The main `hardware_exchange` fields:

| Field | Description |
| --- | --- |
| `calibrated` | `true` after measuring the fields below |
| `camera_optical_frame` | Calibrated camera frame, with TF to `WAIST` |
| `fork_to_tag_xyz`, `fork_to_tag_rpy` | Tag pose in the fork frame (m, rad) |
| `seated_wrist_xyz`, `seated_wrist_rpy` | `LARM_JOINT5_Link` pose when seated, in the fork frame |
| `entry_offset_xyz` | Offset from the seated pose to the entry pose (m) |
| `observation_wrist_xyz`, `observation_wrist_rpy` | Wrist pose in `WAIST` where the tag is visible |
| `tool_body_mesh`, `tool_coupler_mesh` | Collision meshes of the tool and its male coupler (m) |
| `pin_contact_m` | Axial range where the coupler parts can touch |
| `blind_final_m` | Final stroke without the camera (≤ 5 mm) |
| `latch.open_angle_rad`, `latch.locked_angle_rad` | Detacher encoder windows (rad) |
| `latch.attach_effort_nm`, `latch.detach_effort_nm`, `latch.timeout_s` | Detacher effort and timeout |
| `latch.max_force_change_n` | Abort threshold on force change (N) |
| `latch.effort_controller`, `latch.joint_states_topic`, `latch.force_topic` | Controller and topic names, if not the defaults |

To use AprilTag correction in the taught detach, set
`hardware_taught_detach.tag_feedback.reference_fork_xyz` and enable `tag_feedback`.

---

## 6. Force telemetry

`hand_control` starts both nodes. They only read data; they never command the motors.
The default profiles are **uncalibrated**, so the values are not measured tissue forces.

### Tool opening force

`tool_force_publisher.py`. A profile is available only for `pean`; other tools publish an invalid status.

| Topic | Type | Contents |
| --- | --- | --- |
| `tool_force` (output) | `sensor_msgs/JointState` | Jaw gap (m), gap speed (m/s), opening force per jaw (**N**) |
| `tool_force/status` (output) | `diagnostic_msgs/DiagnosticArray` | `force_n`, `valid`, `reason`, `source`, `calibrated`, ... |
| `joint_states` (input) | `sensor_msgs/JointState` | Motor effort |
| `tool_gravity` (input, optional) | `geometry_msgs/Vector3Stamped` | Gravity in the tool root frame, for full compensation |

| Option | Default | Description |
| --- | --- | --- |
| `--side` | (required) | `lhand` or `rhand` |
| `--input-unit` | `torque_nm` | Unit of the effort field: `torque_nm`, `current_a`, `current_ma` |
| `--profile-dir` | `config/tool_force` | Tool profiles (e.g. `pean.json`) |
| `--input-topic` / `--output-topic` | `joint_states` / `tool_force` | Topic names |
| `--timeout-s` | `0.25` | Input older than this is invalid |

Force is NaN when the input is missing, old, or the tool is detached.

### Six-axis wrist sensor

`wrist_wrench_publisher.py`: `wrench_raw` → `wrist_wrench` (`geometry_msgs/WrenchStamped`, N and N·m).

| Option | Default | Description |
| --- | --- | --- |
| `--side` | (required) | `lhand` or `rhand` |
| `--config` | `config/wrist_sensors.json` | Frames, bias, sign and transform (copy and calibrate) |
| `--input-topic` / `--output-topic` | `input_topic` in the config / `wrist_wrench` | Topic names |
| `--timeout-s` | `0.25` | Input older than this is invalid |
| `--log-jsonl FILE` | – | Write each sample as one JSON line |

### Tests

```bash
ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 test/test_tool_force_ros2.py
ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 test/test_wrist_wrench_ros2.py
```

These tests check the ROS 2 transport only, not the physical accuracy.

---

## 7. Add a new tool

For a tool `<tool>` on both `lhand` and `rhand`:

| Step | File | What to add |
| ---: | --- | --- |
| 1 | `meshes/<tool>/` | Meshes, referenced as `package://detachable_tools/meshes/<tool>/<file>` |
| 2 | `urdf/<side>_<tool>.urdf` | Copy `urdf/<side>_generic.urdf`; see below |
| 3 | `srdf/<side>.srdf` | `<group name="<side>_<tool>">` with `<side>_joint` and `<group_state>`s (at least `open`, `close`, in rad) |
| 4 | `config/<side>/<tool>_loop_couplings.yaml` | Display-only joints as polynomials of `<side>_joint` (optional) |
| 5 | `config/<side>/controllers.yaml` | Add `<side>_<tool>` to `hardware_components_initial_state.unconfigured`, and a `<tool>_gripper_controller` for joint `<side>_<tool>_joint` |

URDF rules:

- The root link is `<side>_base_link`, and every name starts with `<side>_`.
- `<side>_joint` is the tool motor: `revolute`, with limits wider than the SRDF poses, and a `<transmission>` with actuator `<side>_motor`.
- In `<ros2_control name="<side>_<tool>">`, set the motor `ID` (unique on the bus) and `Operating Mode` (5) in `<gpio name="<side>_motor">`. Rename the `generic/...` services to `<tool>/...`.

Then `set_tool/<tool>` and `move_named("open", "<tool>")` work.

---

## 8. Model assets

The needle holder and `pean` use metal jaws from NVIDIA SimReady (CC-BY-4.0, in `meshes/simready_holder`).
The ring adapter is visual only. The `pean` uses `mock_components/GenericSystem` and has no motor IDs.

To copy them again from a `surgenoid_sim` checkout:

```bash
.venv/bin/python -m surgeon_sim.tools.export_detachable_holder --package /path/to/detachable_tools
.venv/bin/python -m surgeon_sim.tools.export_detachable_pean --package /path/to/detachable_tools
```

In Surgenoid Sim, select the Pean with `--right-tool pean` or `--left-tool pean`.
