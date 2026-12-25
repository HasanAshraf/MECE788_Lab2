"""Lab 2 - inspect the frames between the robot base, the flange and the TCP.

Looks up, every `period` seconds, the transforms
    world -> base_link,  base_link -> flange,  flange -> tool0,  tool0 -> tcp,
    and the whole chain base_link -> tcp
and prints each as a translation [m] and roll-pitch-yaw [deg].

    ros2 run gp180_model_tools tf_inspector
    ros2 run gp180_model_tools tf_inspector --ros-args -p pairs:="['base_link', 'tcp']"
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from gp180_model_tools.urdf_kinematics import quaternion_to_rpy


class TfInspector(Node):

    def __init__(self):
        super().__init__('tf_inspector')
        # Flat list of (parent, child) pairs
        self.declare_parameter('pairs', ['world', 'base_link',
                                         'base_link', 'flange',
                                         'flange', 'tool0',
                                         'tool0', 'tcp',
                                         'base_link', 'tcp'])
        self.declare_parameter('period', 2.0)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(self.get_parameter('period').value, self.report)

    def report(self):
        flat = list(self.get_parameter('pairs').value)
        lines = []
        for parent, child in zip(flat[0::2], flat[1::2]):
            try:
                t = self.buffer.lookup_transform(parent, child, Time())
            except TransformException as ex:
                lines.append(f'{parent:>10} -> {child:<10}  not available ({ex})')
                continue
            p, q = t.transform.translation, t.transform.rotation
            r, pi, y = (math.degrees(a) for a in quaternion_to_rpy(q.x, q.y, q.z, q.w))
            lines.append(f'{parent:>10} -> {child:<10}  xyz ({p.x:+.3f}, {p.y:+.3f}, {p.z:+.3f}) m'
                         f'   rpy ({r:+7.1f}, {pi:+7.1f}, {y:+7.1f}) deg')
        self.get_logger().info('\n' + '\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = TfInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
