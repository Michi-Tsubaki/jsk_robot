The SRDF collision exclusions are adapted from RethoughtRobotics/BaxterSDK,
`src/baxter_moveit_config/config/baxter.srdf` (see REFERENCE_LICENSE).
https://github.com/RethoughtRobotics/BaxterSDK

Only pairs present in the live Baxter URDF are included. Adjacent URDF links
are excluded. Arm chains end at left_gripper/right_gripper. The reset_pose
states come from baxtereus/baxter.yaml. Arm execution uses the existing ROS 1
SDK FollowJointTrajectory actions via the bridge; no ros2_control manager is
required. Velocity and acceleration scaling default to 0.1.

The adapter's /baxter/moveit_joint_states filters names absent from the URDF
and estimates prismatic finger position from calibrated SDK opening percentage
and URDF limits. This is model conversion, not an additional encoder reading.
Stale gripper observations are omitted. The raw /robot/joint_states is unchanged.

The planning scene contains the robot's self-collision geometry. Hand camera
images do not automatically become collision obstacles. Add workspace objects
in the Scene Objects tab before planning around tables or other obstacles.

Reference commit: 4b6992730d3ac7bae8a1925aa6d8766790e92230.
The two fingers within each electric gripper are allowed to contact when closed;
this exclusion does not disable collisions between the hand and other links.
