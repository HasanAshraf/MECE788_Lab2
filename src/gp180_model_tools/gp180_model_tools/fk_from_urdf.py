"""Lab 2 - forward kinematics from the URDF, checked against TF.

Subscribes  /robot_description   std_msgs/msg/String  (latched: transient local QoS)
            /joint_states        sensor_msgs/msg/JointState
Publishes   /fk/tcp_pose         geometry_msgs/msg/PoseStamped   your FK result
Compares    your FK with TF's  base_link -> tcp  and logs the difference

    ros2 run gp180_model_tools fk_from_urdf
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from gp180_model_tools.urdf_kinematics import UrdfChain, matrix_to_rpy


class FkFromUrdf(Node):

    def __init__(self):
        super().__init__('fk_from_urdf')
        self.declare_parameter('base', 'base_link')
        self.declare_parameter('tip', 'tcp')
        self.chain = None

        # robot_state_publisher publishes the URDF once, with TRANSIENT_LOCAL
        # durability: late subscribers still get it, if they ask for the same.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_description, latched)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.pub = self.create_publisher(PoseStamped, 'fk/tcp_pose', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_description(self, msg):
        base, tip = self.get_parameter('base').value, self.get_parameter('tip').value
        self.chain = UrdfChain(msg.data, base, tip)
        self.get_logger().info(f'Chain {base} -> {tip}: {len(self.chain.joints)} joints, '
                               f'movable: {self.chain.movable}')

    def on_joint_states(self, msg):
        if self.chain is None:
            return
        t = self.chain.forward(dict(zip(msg.name, msg.position)))

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.get_parameter('base').value
        out.pose.position.x, out.pose.position.y, out.pose.position.z = t[:3, 3]
        x, y, z, w = Rotation.from_matrix(t[:3, :3]).as_quat()
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = float(x), float(y), float(z), float(w)
        self.pub.publish(out)

        try:
            tf = self.buffer.lookup_transform(out.header.frame_id,
                                              self.get_parameter('tip').value, Time())
        except TransformException:
            return
        p = tf.transform.translation
        err_mm = 1000 * np.linalg.norm(t[:3, 3] - [p.x, p.y, p.z])
        rpy = np.degrees(matrix_to_rpy(t[:3, :3]))
        self.get_logger().info(
            f'FK tcp = ({t[0, 3]:+.3f}, {t[1, 3]:+.3f}, {t[2, 3]:+.3f}) m, '
            f'rpy = ({rpy[0]:+.1f}, {rpy[1]:+.1f}, {rpy[2]:+.1f}) deg | TF differs by {err_mm:.2f} mm',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = FkFromUrdf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
