# ROS 2 forward kinematics node (publishes TCP pose from /joint_states).
import json

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from kuka_forward_kinematics.kinematics import (
    DH, JOINT_NAMES, NUM_JOINTS, check_joint_limits, forward_kinematics,
    geometric_jacobian, rotation_to_euler_zyx, rotation_to_quaternion,
)

DEFAULT_PUBLISH_RATE_HZ = 50.0
DEFAULT_PATH_MAX_LENGTH = 500
WORLD_FRAME = 'world'
TCP_FRAME = 'fk_tcp'
QUEUE_DEPTH = 10
MARKER_DIAMETER = 0.04
TABLE_WIDTH = 65
TOPIC_POSE = '/fk/tcp_pose'
TOPIC_PATH = '/fk/tcp_path'
TOPIC_ANGLES = '/fk/joint_angles_deg'
TOPIC_INFO = '/fk/tcp_info'
TOPIC_MARKERS = '/fk/frame_markers'
TOPIC_JOINT_STATES = '/joint_states'
# One RGB color per frame: base, J1..J6, TCP.
FRAME_MARKER_COLORS = [
    (1.0, 0.0, 0.0),
    (1.0, 0.5, 0.0),
    (1.0, 1.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.5, 1.0),
    (0.0, 0.0, 1.0),
    (0.3, 0.3, 0.3),
    (0.5, 0.0, 1.0),
]


class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')
        self.declare_parameter('publish_rate', DEFAULT_PUBLISH_RATE_HZ)
        self.declare_parameter('path_max_length', DEFAULT_PATH_MAX_LENGTH)
        self.declare_parameter('print_table', True)
        self.declare_parameter(
            'custom_q', None,
            ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE_ARRAY)
        )
        self.publish_rate = self.get_parameter('publish_rate').value
        self.path_max_length = self.get_parameter('path_max_length').value
        self.print_table = self.get_parameter('print_table').value
        try:
            custom_joint_angles = self.get_parameter('custom_q').value
            if custom_joint_angles is None:
                custom_joint_angles = []
        except Exception:
            custom_joint_angles = []
        self.joint_angles = np.zeros(NUM_JOINTS)
        self.joint_index_by_name = {}
        self.path_poses = []
        self.use_custom_angles = len(custom_joint_angles) == NUM_JOINTS
        if self.use_custom_angles:
            self.joint_angles = np.array(custom_joint_angles)
        self.pose_pub = self.create_publisher(PoseStamped, TOPIC_POSE, QUEUE_DEPTH)
        self.path_pub = self.create_publisher(Path, TOPIC_PATH, QUEUE_DEPTH)
        self.angles_pub = self.create_publisher(Float64MultiArray, TOPIC_ANGLES, QUEUE_DEPTH)
        self.info_pub = self.create_publisher(String, TOPIC_INFO, QUEUE_DEPTH)
        self.markers_pub = self.create_publisher(MarkerArray, TOPIC_MARKERS, QUEUE_DEPTH)
        self.tf_broadcaster = TransformBroadcaster(self)
        if not self.use_custom_angles:
            self.joint_states_sub = self.create_subscription(
                JointState, TOPIC_JOINT_STATES, self._on_joint_states, QUEUE_DEPTH)
        self.timer = self.create_timer(1.0 / self.publish_rate, self._publish_pose)

    def _on_joint_states(self, msg: JointState):
        if not self.joint_index_by_name:
            self.joint_index_by_name = {name: idx for idx, name in enumerate(msg.name)}
        for joint_idx, name in enumerate(JOINT_NAMES):
            if name in self.joint_index_by_name:
                self.joint_angles[joint_idx] = msg.position[self.joint_index_by_name[name]]

    def _publish_pose(self):
        tcp_transform, frames = forward_kinematics(self.joint_angles)
        position = tcp_transform[:3, 3]
        rotation = tcp_transform[:3, :3]
        euler_deg = rotation_to_euler_zyx(rotation)
        quat_x, quat_y, quat_z, quat_w = rotation_to_quaternion(rotation)
        within_limits, violations = check_joint_limits(self.joint_angles)
        for violation in violations:
            self.get_logger().warn(f'[FK] Joint limit violated: {violation}')
        stamp = self.get_clock().now().to_msg()

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = WORLD_FRAME
        pose_msg.pose.position.x = float(position[0])
        pose_msg.pose.position.y = float(position[1])
        pose_msg.pose.position.z = float(position[2])
        pose_msg.pose.orientation.x = quat_x
        pose_msg.pose.orientation.y = quat_y
        pose_msg.pose.orientation.z = quat_z
        pose_msg.pose.orientation.w = quat_w
        self.pose_pub.publish(pose_msg)

        self.path_poses.append(pose_msg)
        if len(self.path_poses) > self.path_max_length:
            self.path_poses.pop(0)
        path_msg = Path()
        path_msg.header.stamp = stamp
        path_msg.header.frame_id = WORLD_FRAME
        path_msg.poses = self.path_poses
        self.path_pub.publish(path_msg)

        angles_msg = Float64MultiArray()
        angles_msg.data = np.degrees(self.joint_angles).tolist()
        self.angles_pub.publish(angles_msg)

        info_msg = String()
        info_msg.data = json.dumps({
            'tcp_xyz_m': position.round(4).tolist(),
            'euler_zyx_deg': euler_deg.round(2).tolist(),
            'joints_deg': np.degrees(self.joint_angles).round(2).tolist(),
            'within_limits': within_limits,
        })
        self.info_pub.publish(info_msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = WORLD_FRAME
        tf_msg.child_frame_id = TCP_FRAME
        tf_msg.transform.translation.x = float(position[0])
        tf_msg.transform.translation.y = float(position[1])
        tf_msg.transform.translation.z = float(position[2])
        tf_msg.transform.rotation.x = quat_x
        tf_msg.transform.rotation.y = quat_y
        tf_msg.transform.rotation.z = quat_z
        tf_msg.transform.rotation.w = quat_w
        self.tf_broadcaster.sendTransform(tf_msg)
        self._publish_frame_markers(frames)

    def _publish_frame_markers(self, frames: list):
        marker_array = MarkerArray()
        for frame_idx, (frame, color) in enumerate(zip(frames, FRAME_MARKER_COLORS)):
            marker = Marker()
            marker.header.frame_id = WORLD_FRAME
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'fk_frames'
            marker.id = frame_idx
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(frame[0, 3])
            marker.pose.position.y = float(frame[1, 3])
            marker.pose.position.z = float(frame[2, 3])
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = MARKER_DIAMETER
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            marker_array.markers.append(marker)
        self.markers_pub.publish(marker_array)

    def _print_fk_table(self, joint_angles: np.ndarray):
        tcp_transform, frames = forward_kinematics(joint_angles)
        position = tcp_transform[:3, 3]
        euler_deg = rotation_to_euler_zyx(tcp_transform[:3, :3])
        jacobian = geometric_jacobian(joint_angles, frames)
        print('\n' + '=' * TABLE_WIDTH)
        print('  FORWARD KINEMATICS — KUKA KR70 R2100')
        print('=' * TABLE_WIDTH)
        print('\n  Input configuration (degrees):')
        for joint_idx, name in enumerate(JOINT_NAMES):
            print(f'    {name}: {np.degrees(joint_angles[joint_idx]):8.3f}°')
        print('\n  DH table:')
        print(f'  {"Joint":>7} {"a(m)":>8} {"alpha(rad)":>12} {"d(m)":>8} {"theta(rad)":>12}')
        print('  ' + '-' * 52)
        for joint_idx in range(NUM_JOINTS):
            link_a, link_alpha, link_d, theta_offset = DH[joint_idx]
            theta = joint_angles[joint_idx] + theta_offset
            print(f'  joint_{joint_idx + 1}: {link_a:8.4f} {link_alpha:12.4f} {link_d:8.4f} {theta:12.4f}')
        print('\n  Homogeneous matrix T_0_TCP:')
        for matrix_row in tcp_transform:
            print('    [' + '  '.join(f'{value:8.4f}' for value in matrix_row) + ']')
        print('\n  TCP pose:')
        print(f'    Position    : x={position[0]:.4f}m  y={position[1]:.4f}m  z={position[2]:.4f}m')
        print(f'    Orientation : yaw={euler_deg[0]:.2f}°  pitch={euler_deg[1]:.2f}°  roll={euler_deg[2]:.2f}°')
        print('\n  Jacobian (6×6):')
        for jacobian_row in jacobian:
            print('    [' + '  '.join(f'{value:8.4f}' for value in jacobian_row) + ']')
        print('=' * TABLE_WIDTH + '\n')


def main(args=None):
    rclpy.init(args=args)
    node = FKNode()
    if node.use_custom_angles:
        node._print_fk_table(node.joint_angles)
        node._publish_pose()
    else:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
