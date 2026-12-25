"""Lab 2 - play a list of robot configurations on /joint_states (provided).

Use it instead of the slider window to see several configurations in turn:
    ros2 launch gp180_bringup view.launch.py gui:=false
    ros2 run gp180_model_tools pose_player --ros-args --params-file \
        $(ros2 pkg prefix gp180_model_tools)/share/gp180_model_tools/config/poses.yaml

Parameters  pose_names, pose_values (DEGREES, 6 per pose), move_time, hold_time
            extra_joints / extra_values: other joints to publish (e.g. gripper fingers)
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']


class PosePlayer(Node):

    def __init__(self):
        super().__init__('pose_player')
        self.declare_parameter('pose_names', ['home'])
        self.declare_parameter('pose_values', [0.0, 0.0, 0.0, 0.0, -90.0, 0.0])
        self.declare_parameter('move_time', 3.0)
        self.declare_parameter('hold_time', 2.0)
        self.declare_parameter('extra_joints', [''])
        self.declare_parameter('extra_values', [0.0])
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.t = 0.0
        self.dt = 0.02
        self.last = None
        self.create_timer(self.dt, self.tick)

    def poses(self):
        names = list(self.get_parameter('pose_names').value)
        flat = list(self.get_parameter('pose_values').value)
        return names, [[math.radians(v) for v in flat[6 * i:6 * i + 6]] for i in range(len(names))]

    def tick(self):
        names, poses = self.poses()
        seg = self.get_parameter('move_time').value + self.get_parameter('hold_time').value
        k = int(self.t // seg) % len(poses)
        tau = min(1.0, (self.t % seg) / self.get_parameter('move_time').value)
        s = 3 * tau ** 2 - 2 * tau ** 3
        a, b = poses[k], poses[(k + 1) % len(poses)]
        target = names[(k + 1) % len(poses)]
        if target != self.last:
            self.get_logger().info(f'Moving to {target}')
            self.last = target

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        extra = [n for n in self.get_parameter('extra_joints').value if n]
        extra_values = list(self.get_parameter('extra_values').value)[:len(extra)]
        msg.name = JOINT_NAMES + extra
        msg.position = [x + s * (y - x) for x, y in zip(a, b)] + extra_values
        self.pub.publish(msg)
        self.t += self.dt


def main(args=None):
    rclpy.init(args=args)
    node = PosePlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
