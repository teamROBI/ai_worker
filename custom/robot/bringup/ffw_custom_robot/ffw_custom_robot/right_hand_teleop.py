"""
Open and close the right SH5 hand with the LG2 leader's right trigger.

The trigger value is used the same way ROBOTIS uses it for the RH-P12 gripper: the
leader sends it as a gripper position, 0 is open and 1.1 is closed. The closed hand
pose is the one AI Worker Console uses for its gripper control.

The hand moves only while the control source is the leader and the right arm is
active. Otherwise nothing is published and the hand controller holds its last target.
"""

import math
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robotis_interfaces.msg import ControlModeStatus
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HAND_JOINTS = [f'finger_r_joint{index}' for index in range(1, 21)]
PERIOD = 0.02
TRIGGER_TIMEOUT = 0.25
SOURCE_TIMEOUT = 0.5


def closed_pose(limits):
    """Return the closed right hand pose from {joint: (lower, upper)}."""
    pose = []
    for index, name in enumerate(HAND_JOINTS, start=1):
        lower, upper = limits[name]
        if index in (5, 9, 13, 17):
            pose.append(0.0)
        elif index in (1, 2):
            pose.append(lower)
        elif index in (3, 4):
            pose.append(upper)
        elif lower >= 0:
            pose.append(upper)
        elif upper <= 0:
            pose.append(lower)
        else:
            pose.append(0.0)
    return pose


def joint_limits(urdf):
    """Return the right hand limits from a URDF string."""
    limits = {}
    for joint in ET.fromstring(urdf).findall('joint'):
        limit = joint.find('limit')
        if joint.get('name') in HAND_JOINTS and limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    return limits


def step_towards(current, target, max_step):
    """Move each joint from current towards target by at most max_step."""
    return [now + max(-max_step, min(max_step, goal - now))
            for now, goal in zip(current, target)]


class RightHandTeleop(Node):
    def __init__(self):
        super().__init__('right_hand_teleop')
        self.trigger_open = self.declare_parameter('trigger_open', 0.0).value
        self.trigger_closed = self.declare_parameter('trigger_closed', 1.1).value
        self.max_speed = self.declare_parameter('max_joint_speed', 1.5).value  # rad/s
        if self.trigger_closed == self.trigger_open or not self.max_speed > 0:
            raise ValueError('trigger_open and trigger_closed must differ and '
                             'max_joint_speed must be positive')

        self.closed = None
        self.measured = None
        self.command = None  # None while teleoperation does not own the hand
        self.source = ('', 0.0)
        self.right_arm_active = False
        self.trigger = (0.0, -math.inf)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(String, '/source', self.on_source, latched)
        self.create_subscription(ControlModeStatus, '/control/status', self.on_status, latched)
        self.create_subscription(
            JointTrajectory,
            '/leader/joint_trajectory_command_broadcaster_right/raw_joint_trajectory',
            self.on_leader, 1)
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory', 1)
        self.create_timer(PERIOD, self.update)

    def on_description(self, message):
        try:
            self.closed = closed_pose(joint_limits(message.data))
        except (KeyError, TypeError, ValueError, ET.ParseError) as error:
            self.get_logger().error(f'Right hand limits unavailable: {error!r}')

    def on_joint_states(self, message):
        positions = dict(zip(message.name, message.position))
        if all(math.isfinite(positions.get(name, math.nan)) for name in HAND_JOINTS):
            self.measured = [positions[name] for name in HAND_JOINTS]

    def on_source(self, message):
        self.source = (message.data, time.monotonic())

    def on_status(self, message):
        self.right_arm_active = (
            message.state == ControlModeStatus.STATE_ACTIVE
            and message.active_arms in ('right', 'both'))

    def on_leader(self, message):
        if not message.points or 'gripper_r_joint1' not in message.joint_names:
            return
        index = message.joint_names.index('gripper_r_joint1')
        value = message.points[0].positions[index]
        if math.isfinite(value):
            self.trigger = (value, time.monotonic())

    def update(self):
        now = time.monotonic()
        value, received = self.trigger
        source, source_received = self.source
        engaged = (
            self.closed is not None and self.measured is not None
            and source == 'teleop' and now - source_received < SOURCE_TIMEOUT
            and self.right_arm_active and now - received < TRIGGER_TIMEOUT)
        if not engaged:
            self.command = None
            return
        if self.command is None:
            self.command = list(self.measured)
        ratio = (value - self.trigger_open) / (self.trigger_closed - self.trigger_open)
        ratio = max(0.0, min(1.0, ratio))
        self.command = step_towards(
            self.command, [ratio * angle for angle in self.closed], self.max_speed * PERIOD)
        point = JointTrajectoryPoint(positions=self.command)
        point.time_from_start.nanosec = int(2 * PERIOD * 1e9)
        self.publisher.publish(JointTrajectory(joint_names=HAND_JOINTS, points=[point]))


def main():
    rclpy.init()
    try:
        rclpy.spin(RightHandTeleop())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
