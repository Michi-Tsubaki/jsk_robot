#!/usr/bin/env python
"""Run beside the Baxter SDK. Export custom state using bridgeable ROS messages."""
import copy
import argparse
import math
import re
from pathlib import Path
import xml.etree.ElementTree as ET
import rospkg
import rospy
import yaml
from baxter_core_msgs.msg import AssemblyState, EndEffectorState, EndpointState
from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


def export_robot_description(output_path):
    packages = rospkg.RosPack()
    description = re.sub(
        r'package://([^/]+)/',
        lambda match: Path(packages.get_path(match.group(1))).as_uri() + '/',
        rospy.get_param('/robot_description'),
    )
    with open(output_path, 'w') as output:
        yaml.safe_dump({'/**': {'ros__parameters': {'robot_description': description}}}, output)


def endpoint_messages(msg):
    # Retain the source frame, including an empty/unknown frame, for new topics.
    pose = PoseStamped(header=copy.deepcopy(msg.header), pose=msg.pose)
    if not pose.header.frame_id:
        pose.header.frame_id = 'base'  # Existing endpoint_pose contract.
    return (pose,
            TwistStamped(header=copy.deepcopy(msg.header), twist=msg.twist),
            WrenchStamped(header=copy.deepcopy(msg.header), wrench=msg.wrench))


def gripper_status(msg, side):
    """Lossless field values, including UNKNOWN flags and invalid readings."""
    out = DiagnosticArray()
    out.header.stamp = msg.timestamp
    status = DiagnosticStatus(name='baxter/' + side + '/gripper',
                              hardware_id=str(msg.id))
    if msg.error == EndEffectorState.STATE_TRUE:
        status.level, status.message = DiagnosticStatus.ERROR, 'Gripper error'
    elif msg.error != EndEffectorState.STATE_FALSE:
        status.level, status.message = DiagnosticStatus.WARN, 'Error state unknown'
    elif msg.calibrated != EndEffectorState.STATE_TRUE:
        status.level, status.message = DiagnosticStatus.WARN, 'Not calibrated or unknown'
    else:
        status.level, status.message = DiagnosticStatus.OK, 'No reported error'
    # Preserve all original fields; timestamp is also the output header stamp.
    for field in msg.__slots__:
        value = getattr(msg, field)
        if field == 'timestamp':
            value = '{}.{:09d}'.format(value.secs, value.nsecs)
        status.values.append(KeyValue(key=field, value=str(value)))
    out.status = [status]
    return out


def main():
    rospy.init_node('baxter_standard_state')
    publishers, subscribers = [], []
    model = ET.fromstring(rospy.get_param('/robot_description'))
    model_joints = {j.get('name') for j in model.findall('joint') if j.get('type') != 'fixed'}
    finger_limits, fingers = {}, {}
    for side, prefix in [('left', 'l'), ('right', 'r')]:
        name = prefix + '_gripper_l_finger_joint'
        joint = model.find("joint[@name='" + name + "']")
        if joint is not None:
            limit = joint.find('limit')
            finger_limits[side] = (name, float(limit.get('lower')), float(limit.get('upper')))
    model_pub = rospy.Publisher('/baxter/moveit_joint_states', JointState, queue_size=1)

    def model_cb(msg):
        positions = {n: p for n, p in zip(msg.name, msg.position) if n in model_joints}
        for name, (position, received) in list(fingers.items()):
            if (rospy.Time.now() - received).to_sec() < 1.0:
                positions.setdefault(name, position)
        out = JointState(header=msg.header, name=list(positions), position=list(positions.values()))
        model_pub.publish(out)

    subscribers.append(rospy.Subscriber('/robot/joint_states', JointState, model_cb, queue_size=1))
    enabled = rospy.Publisher('/baxter/robot_enabled', Bool, queue_size=1)
    subscribers.append(rospy.Subscriber('/robot/state', AssemblyState,
                                        lambda m: enabled.publish(Bool(data=m.enabled)), queue_size=1))
    for side in ('left', 'right'):
        pose_pub = rospy.Publisher('/baxter/' + side + '/endpoint_pose', PoseStamped, queue_size=1)
        grip_pub = rospy.Publisher('/baxter/' + side + '/gripper_state', JointState, queue_size=1)
        twist_pub = rospy.Publisher('/baxter/' + side + '/endpoint_twist', TwistStamped, queue_size=1)
        wrench_pub = rospy.Publisher('/baxter/' + side + '/endpoint_wrench', WrenchStamped, queue_size=1)
        status_pub = rospy.Publisher('/baxter/' + side + '/gripper_status', DiagnosticArray, queue_size=1)
        publishers.extend([pose_pub, grip_pub, twist_pub, wrench_pub, status_pub])

        def pose_cb(msg, pubs=(pose_pub, twist_pub, wrench_pub)):
            for pub, out in zip(pubs, endpoint_messages(msg)):
                pub.publish(out)

        def grip_cb(msg, pub=grip_pub, status=status_pub, arm=side):
            status.publish(gripper_status(msg, arm))
            # Electric gripper only: SDK reports 0 (closed) ... 100 (open).
            if msg.error or msg.calibrated != EndEffectorState.STATE_TRUE or (math.isnan(msg.position) or math.isinf(msg.position)):
                return
            if not 0 <= msg.position <= 100:
                return
            out = JointState()
            out.header.stamp = msg.timestamp
            if out.header.stamp == rospy.Time():
                out.header.stamp = rospy.Time.now()
            out.name = [arm + '_gripper_opening']
            out.position = [msg.position / 100.0]
            if arm in finger_limits:
                name, lower, upper = finger_limits[arm]
                fingers[name] = (lower + (upper - lower) * out.position[0], rospy.Time.now())
            pub.publish(out)

        subscribers.extend([
            rospy.Subscriber('/robot/limb/' + side + '/endpoint_state', EndpointState, pose_cb, queue_size=1),
            rospy.Subscriber('/robot/end_effector/' + side + '_gripper/state', EndEffectorState, grip_cb, queue_size=1),
        ])
    rospy.spin()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--export-robot-description', metavar='YAML',
                        help='Write ROS 2 robot_description parameters and exit')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.export_robot_description:
        export_robot_description(args.export_robot_description)
    else:
        main()
