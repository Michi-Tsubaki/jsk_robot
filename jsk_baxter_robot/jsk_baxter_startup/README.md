# jsk\_baxter\_startup

The `jsk_baxter_startup` package.

## Installation

### Copy `env.sh` to home dir for `baxter-c1`

Copy `env.sh` to home directory for machine tag in baxter-c1

```bash
ssh baxter-c1
roscd jsk_baxter_startup/jsk_baxter_machine
cp env.sh ~/
```

### Copy udev to `/etc/udev/rules.d`

```bash
roscd jsk_baxter_startup/jsk_baxter_udev
sudo cp * /etc/udev/rules.d
```

## ROS launch and euslisp

### Default gripper

Launch and euslisp program for Baxter + default gripper

```bash
roslaunch jsk_baxter_startup baxter_default.launch
```

```bash
roscd baxtereus
roseus baxter-interface.l
;; euslisp interpreter
(baxter-init)
```

### Softhand gripper

Launch and euslisp program for Baxter + [Softhand](https://ieeexplore.ieee.org/document/8968011)

```bash
roslaunch jsk_baxter_startup baxter_softhand.launch
```

```bash
roscd baxtereus
roseus baxter-softhand-interface.l
;; euslisp interpreter
(baxter-init)
```

### Rosbag record

```bash
roslaunch jsk_baxter_startup baxter_rosbag_record.launch
```

### Rosbag play

```bash
roslaunch jsk_baxter_startup baxter_rosbag_play.launch
```

## ROS nodes

### xdisplay\_image\_topic.py

**Usage**

```bash
rosrun jsk_baxter_startup xdisplay_image_topic.py /cameras/head_camera/image
```

<img src="images/xdisplay_image_topic.jpg" width="30%" />

## ROS 1 SDK and ROS 2 bridge

This package provides shared Baxter startup, standard ROS state conversion and
the ROS 1/ROS 2 bridge. Existing ROS 1 startup remains available. Application
nodes, policy clients and their configuration belong in downstream packages.

### Build for ROS 2 Jazzy

```bash
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
export PKG_CONFIG_PATH=/opt/ros/one/lib/pkgconfig:$PKG_CONFIG_PATH
colcon build --symlink-install --base-paths \
  src/jsk-ros-pkg/jsk_robot/jsk_baxter_robot/jsk_baxter_startup
source install/setup.bash
```

### ROS 1 SDK host

Use the Baxter SDK workspace and set `ROS_MASTER_URI`/`ROS_IP` for the real robot.
Expose this source package to rospack, or install it in the SDK workspace:

```bash
source ~/catkin_ws/devel/setup.bash
export ROS_PACKAGE_PATH=~/colcon_ws/src/jsk-ros-pkg/jsk_robot/jsk_baxter_robot:$ROS_PACKAGE_PATH
roslaunch jsk_baxter_startup baxter_ros1.launch enable_robot:=false
```

This starts the SDK arm/gripper action servers and the standard-state adapter.
If the servers already run, pass `start_action_servers:=false`. The SDK gripper
server may calibrate uncalibrated electric grippers on startup. Enable the robot
through the SDK when ready to execute; no motion sanity-check is launched.
Open the required cameras separately; the SDK permits only two active cameras.

`ros1_state_adapter.py` translates Baxter `AssemblyState`, `EndpointState` and
`EndEffectorState` into standard messages:

| Topic | Type | Values |
| --- | --- | --- |
| `/baxter/robot_enabled` | `std_msgs/Bool` | SDK enabled state |
| `/baxter/{left,right}/endpoint_pose` | `geometry_msgs/PoseStamped` | Endpoint pose |
| `/baxter/{left,right}/gripper_state` | `sensor_msgs/JointState` | Electric gripper opening, 0 closed / 1 open |

Invalid or uncalibrated electric gripper state is not forwarded. The standard
messages avoid requiring a ROS 2 Baxter message package or custom bridge mappings.
The ROS 1 install includes the launch and executable; the ROS 2 install also
ships the adapter under `share/jsk_baxter_startup/ros1` for use on the SDK host.

### Bridge host

With `ROS_MASTER_URI` and `ROS_IP` configured for Baxter, run from this source
package:

```bash
cd scripts
./bridge.sh
```

This starts the ROS 1 SDK arm/gripper action servers and state adapter, then the
ROS 1/ROS 2 bridge. Ctrl-C stops both launches and their nodes. Stop existing
SDK servers, adapters and bridges before starting this combined wrapper.
The robot is not automatically enabled. Uncalibrated electric grippers may move
during SDK calibration on startup.

`BAXTER_ROS1_SETUP` defaults to `~/catkin_ws/devel_baxter_sdk/setup.bash` on
this machine; set it to your SDK workspace's setup file on another host.
`BAXTER_ROS2_SETUP` defaults to `~/colcon_ws/install/setup.bash`.
The ROS 1 workspace must include `baxter_interface` and the adapter's dependencies.
Use an action-enabled `ros1_bridge` supporting `FollowJointTrajectory` and
`GripperCommand`. The `baxter_bridge` executable uses its conversion factories
with an explicit topic/action list and four ROS 1 callback threads. It does not
perform continuous service discovery. Start ROS 2 clients in a separate shell sourced with the same
ROS 2 setup (including ROS_DOMAIN_ID).

The robot's two hand cameras must already be streaming. The bridge forwards
`/cameras/{left,right}_hand_camera/image` and standard camera info,
`/robot/joint_states`, `/baxter/{left,right}/endpoint_{pose,twist,wrench}`,
and `/baxter/{left,right}/gripper_{state,status}` using their corresponding standard message types. Arm and gripper actions are exposed
under `/robot/limb/{left,right}/follow_joint_trajectory` and
`/robot/end_effector/{left,right}_gripper/gripper_action`.

### Send both arms to baxtereus reset-pose from ROS 2

With the ROS 1 SDK arm trajectory servers and action-enabled bridge running,
use a pure ROS 2 shell:

```bash
source /opt/ros/jazzy/setup.bash
source ~/colcon_ws/install/setup.bash
ros2 run jsk_baxter_startup reset_pose.py
```

This command moves the real arms, then opens both grippers to 100%. It sends `FollowJointTrajectory` goals
on `/robot/limb/{left,right}/follow_joint_trajectory`. Targets come from
`baxtereus/baxter.yaml` (`reset-pose`), in degrees, ordered s0/s1/e0/e1/w0/w1/w2:
left `[20, -25, -40, 60, -20, 80, 0]`, right `[-20, -25, 40, 60, 20, 80, 0]`.
Fresh `/robot/joint_states` are required. Motion duration is fixed at 2.5 seconds. Both servers must be available before sending
either goal. Failures or interruption trigger cancellation requests for accepted
goals. This joint interpolation does not perform collision planning; check the
path before executing.

### Inward-facing init-pose

```bash
ros2 run jsk_baxter_startup init_pose.py
```

This pose tilts each gripper 25 degrees inward from vertical. Relative to
reset-pose, the midpoint between the fingertips moves 10 cm toward the torso
(base -X), 18 cm toward the centerline, and 20 cm downward (base -Z).
Duration is fixed at 2.5 seconds. After the arms arrive, both grippers open to 50%.
The joint values were calculated using the connected robot's URDF and checked
for collisions at the target and 51 interpolated configurations from the
measured starting posture. The script does not perform collision checking at
runtime; a changed starting posture or environment requires a new path check.
`init_pose` is also a MoveIt named state for left_arm, right_arm and both_arms
after restarting the launch.

### Complete endpoint and gripper observations

The ROS 1 state adapter additionally publishes, for each `{left,right}` arm:

| Topic | Standard type | Contents |
| --- | --- | --- |
| `/baxter/{left,right}/endpoint_twist` | `geometry_msgs/TwistStamped` | Linear and angular velocity |
| `/baxter/{left,right}/endpoint_wrench` | `geometry_msgs/WrenchStamped` | Force and torque |
| `/baxter/{left,right}/gripper_status` | `diagnostic_msgs/DiagnosticArray` | All original `EndEffectorState` fields as named key/value strings |

Endpoint messages retain the original timestamp. New twist/wrench topics retain
its frame ID, including an empty frame when unspecified; no coordinate transform
is applied. The existing `endpoint_pose` retains its legacy `base` fallback.
Do not interpret the new vectors in a particular frame without verifying the
source convention.

`gripper_status` preserves raw position and force (SDK percentages, not metres
or newtons), enabled/calibrated/ready/moving/gripping/missed/error/reverse flags
(0=false, 1=true, 2=unknown), ID, source timestamp, raw state JSON and command
metadata. Its header uses the source timestamp exactly. Unlike the existing
normalized `gripper_state` JointState, status is published even for uncalibrated,
error or invalid-position samples. Diagnostic severity summarizes error and
calibration; the key/value fields contain the complete original state.
These standard types are forwarded by the explicit Baxter bridge. Source the same workspace setup in both processes
so that their ROS_DOMAIN_ID agrees.

### RViz and robot_description

`./scripts/bridge.sh` also starts ROS 2 `/baxter/robot_state_publisher` and RViz
with the robot model and both hand images configured. The wrapper reads ROS 1
`/robot_description` at startup and passes it as the ROS 2 publisher's
`robot_description` parameter. Mesh package URIs are resolved to local file URIs
on this host. Restart to refresh a changed URDF.

The publisher exposes `/baxter/robot_description` with transient-local durability
and consumes `/robot/joint_states`. Its generated TF is kept on `/baxter/tf`
and `/baxter/tf_static`. RViz instead uses the robot's own `/tf` and `/tf_static`
through the bridge, including the robot's gripper finger transforms.
The fixed frame is `base`. Image and joint-state subscribers should use
sensor-data (best-effort) QoS.

Use `./bridge.sh rviz:=false` to run without the RViz window.

The wrapper resolves the master hostname to IPv4 once at startup to avoid
repeated DNS delays in ROS 1 callbacks.

### MoveIt Motion Planning

`./scripts/bridge.sh` also starts MoveIt 2 `move_group` and the RViz Motion
Planning display. Choose `left_arm`, `right_arm`, or `both_arms`, select
`Interact` to move a hand target, and use **Plan** to preview a trajectory.
**Execute** and **Plan & Execute** command the real Baxter arms through the
bridged SDK actions. Startup itself does not send motion goals. The default
velocity and acceleration scaling are 0.1. The `reset_pose` named goal is
available for each arm.

The scene includes robot self-collision geometry; the hand images do not create
obstacles automatically. Register the table and other workspace obstacles via
Scene Objects before planning around them. Gripper actuation remains on the
existing gripper actions; the Motion Planning configuration controls the arms.

`/baxter/moveit_joint_states` contains URDF-compatible names and finger positions
converted from calibrated gripper opening percentages and URDF limits. The raw
joint-state topic is unchanged. See `config/moveit/README.md` for configuration
provenance. Left, right and both-arm planning were checked against live state
without executing the returned trajectories.
