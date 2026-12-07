"""Recover only the selected powered ROS 2 tool after a terminal bus read error."""

import math
import time

from controller_manager_msgs.srv import ListControllers
from dynamixel_interfaces.msg import DynamixelState
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from detachable_tools_common.description import gripper_controller_name


class HandRecovery:
    def __init__(self, manager):
        self.manager = manager
        self.node = manager.node
        self.publisher = self.node.create_publisher(Bool, "tool_ready", 1)
        self.dxl_sub = None
        self.joint_sub = self.node.create_subscription(
            JointState, "joint_states", self.joint_state, qos_profile_sensor_data
        )
        self.select_tool()
        self.timer = self.node.create_timer(0.2, self.tick)

    def select_tool(self):
        if self.dxl_sub is not None:
            self.node.destroy_subscription(self.dxl_sub)
            self.dxl_sub = None
        model = self.manager.model
        self.ids = {m.id for m in model.motors if m.component == model.component}
        self.pending = False
        self.controllers_stopped = False
        self.controllers_active = False
        self.next_check = 0.0
        self.reset_samples()
        if model.attached and self.ids:
            self.dxl_sub = self.node.create_subscription(
                DynamixelState, f"{model.tool}/dxl_state", self.motor_state, 10
            )

    def reset_samples(self):
        self.since = self.node.get_clock().now().nanoseconds
        self.motor_stamp = self.position_stamp = 0
        self.publisher.publish(Bool(data=False))

    def motor_state(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp < self.since or set(msg.id) != self.ids:
            return
        if msg.comm_state in (msg.COMM_STATE_SYNC_READ_FAIL, msg.COMM_STATE_BULK_READ_FAIL):
            self.pending = True
            self.controllers_stopped = self.controllers_active = False
            self.reset_samples()
            self.node.get_logger().warn(f"{self.manager.model.component}: waiting for communication recovery")
            return
        healthy = (msg.comm_state == msg.COMM_STATE_OK and len(msg.torque_state) == len(self.ids)
                   and all(msg.torque_state) and len(msg.dxl_hw_state) == len(self.ids)
                   and not any(msg.dxl_hw_state))
        self.motor_stamp = stamp if healthy else 0

    def joint_state(self, msg):
        joint = self.manager.model.command_joint
        if joint in msg.name:
            i = msg.name.index(joint)
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if stamp >= self.since and i < len(msg.position) and math.isfinite(msg.position[i]):
                self.position_stamp = stamp
            else:
                self.position_stamp = 0

    def check_controllers(self):
        response = self.manager._call(self.manager._list, ListControllers.Request(), timeout=1.0)
        if response is None:
            self.controllers_active = False
            return
        required = ["joint_state_broadcaster", gripper_controller_name(self.manager.model.tool)]
        active = {c.name for c in response.controller if c.state == "active"}
        self.controllers_active = all(c in active for c in required)
        if not self.pending:
            return
        if not self.controllers_stopped:
            running = [c for c in required if c in active]
            if running:
                self.manager._switch_controllers(deactivate=running)
                return
            self.controllers_stopped = True
        if self.controllers_active:
            self.pending = False
            self.reset_samples()
            return
        if self.manager._set_component(self.manager.model.component, "active"):
            self.manager._switch_controllers(activate=[c for c in required if c not in active])

    def tick(self):
        now = time.monotonic()
        if self.ids and self.manager._started and now >= self.next_check:
            self.check_controllers()
            self.next_check = time.monotonic() + (2.0 if self.pending else 1.0)
        now_ns = self.node.get_clock().now().nanoseconds
        fresh = all(s > 0 and 0 <= now_ns - s < 1_000_000_000
                    for s in (self.motor_stamp, self.position_stamp))
        self.publisher.publish(Bool(data=fresh and self.controllers_active and not self.pending))
