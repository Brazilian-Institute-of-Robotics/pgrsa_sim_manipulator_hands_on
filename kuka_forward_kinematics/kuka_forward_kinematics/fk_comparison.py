import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState

from kuka_forward_kinematics.kinematics import JOINT_NAMES, NUM_JOINTS, forward_kinematics

DEFAULT_OUTPUT_DIR = '~/kuka_fk_plots'
DEFAULT_LABEL = 'trajectory'
MIN_SAMPLES_FOR_PLOTS = 5
QUEUE_DEPTH = 10
PLOT_DPI = 150
METERS_TO_MM = 1000.0
NANOSECONDS_PER_SECOND = 1e9
SENSOR_COLORS = ['#2980b9', '#27ae60', '#c0392b']
FK_NODE_COLORS = ['#85c1e9', '#82e0aa', '#f1948a']
JOINT_COLORS = ['#e74c3c', '#e67e22', '#f1c40f', '#2ecc71', '#3498db', '#9b59b6']
FK_NODE_LEGEND = 'FK Node (/fk/tcp_pose)'
SENSOR_LEGEND = 'Sensor (computed FK)'


class FKComparison(Node):
    def __init__(self):
        super().__init__('fk_comparison')
        self.declare_parameter('output_dir', os.path.expanduser(DEFAULT_OUTPUT_DIR))
        self.declare_parameter('label', DEFAULT_LABEL)
        self.output_dir = self.get_parameter('output_dir').value
        self.label = self.get_parameter('label').value
        os.makedirs(self.output_dir, exist_ok=True)
        self.start_time = None
        self.sensor_times = []
        self.sensor_positions = []
        self.sensor_joint_angles = []
        self.fk_times = []
        self.fk_positions = []
        self.joint_index_by_name = {}
        self.current_joint_angles = np.zeros(NUM_JOINTS)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, QUEUE_DEPTH)
        self.create_subscription(PoseStamped, '/fk/tcp_pose', self._on_fk_pose, QUEUE_DEPTH)
        print(f'[FK Comparison] Collecting data — label: {self.label}. Move the robot, then press Ctrl+C.')

    def _elapsed_time(self) -> float:
        now = self.get_clock().now().nanoseconds / NANOSECONDS_PER_SECOND
        if self.start_time is None:
            self.start_time = now
        return now - self.start_time

    def _on_joint_states(self, msg: JointState):
        if not self.joint_index_by_name:
            self.joint_index_by_name = {name: idx for idx, name in enumerate(msg.name)}
        for joint_idx, name in enumerate(JOINT_NAMES):
            if name in self.joint_index_by_name:
                self.current_joint_angles[joint_idx] = msg.position[self.joint_index_by_name[name]]
        tcp_transform, _ = forward_kinematics(self.current_joint_angles)
        self.sensor_times.append(self._elapsed_time())
        self.sensor_positions.append(tcp_transform[:3, 3].copy())
        self.sensor_joint_angles.append(self.current_joint_angles.copy())

    def _on_fk_pose(self, msg: PoseStamped):
        self.fk_times.append(self._elapsed_time())
        self.fk_positions.append(np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ]))

    def _save_figure(self, filename: str) -> str:
        path = os.path.join(self.output_dir, filename)
        plt.tight_layout()
        plt.savefig(path, dpi=PLOT_DPI, bbox_inches='tight')
        plt.close()
        return path

    def generate_plots(self):
        if len(self.sensor_positions) < MIN_SAMPLES_FOR_PLOTS:
            print('[FK Comparison] Not enough data to generate plots.')
            return
        sensor_times = np.array(self.sensor_times)
        sensor_xyz = np.array(self.sensor_positions)
        fk_times = np.array(self.fk_times)
        fk_xyz = np.array(self.fk_positions) if self.fk_positions else None

        fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
        fig.suptitle(
            f'TCP position — Sensors vs Forward Kinematics\n'
            f'KUKA KR70 R2100 | Trajectory: {self.label}',
            fontsize=13, fontweight='bold'
        )
        for axis_idx, (ax, axis_label, sensor_color, fk_color) in enumerate(
                zip(axes, ['X (m)', 'Y (m)', 'Z (m)'], SENSOR_COLORS, FK_NODE_COLORS)):
            ax.plot(sensor_times, sensor_xyz[:, axis_idx], color=sensor_color, linewidth=2,
                    label=SENSOR_LEGEND, zorder=3)
            if fk_xyz is not None:
                ax.plot(fk_times, fk_xyz[:, axis_idx], color=fk_color, linewidth=2,
                        linestyle='--', label=FK_NODE_LEGEND, zorder=2)
            ax.set_ylabel(axis_label, fontsize=10)
            ax.legend(fontsize=9)
            ax.grid(True, alpha=0.3)
        axes[-1].set_xlabel('Time (s)', fontsize=10)
        self._save_figure(f'fk_comparison_xyz_{self.label}.png')

        if fk_xyz is not None and len(fk_xyz) > MIN_SAMPLES_FOR_PLOTS:
            fk_resampled = np.column_stack([
                np.interp(sensor_times, fk_times, fk_xyz[:, axis_idx]) for axis_idx in range(3)
            ])
            error_mm = np.linalg.norm(sensor_xyz - fk_resampled, axis=1) * METERS_TO_MM
            fig, ax = plt.subplots(figsize=(12, 4))
            ax.plot(sensor_times, error_mm, color='darkorange', linewidth=2)
            ax.fill_between(sensor_times, error_mm, alpha=0.2, color='darkorange')
            ax.set_xlabel('Time (s)', fontsize=10)
            ax.set_ylabel('Error |sensor - fk_node| (mm)', fontsize=10)
            ax.set_title(
                f'Error between sensor estimate and FK node\n'
                f'RMS = {np.sqrt(np.mean(error_mm**2)):.4f} mm | '
                f'Max = {np.max(error_mm):.4f} mm',
                fontsize=12, fontweight='bold'
            )
            ax.grid(True, alpha=0.3)
            self._save_figure(f'fk_comparison_error_{self.label}.png')

        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')
        ax.plot(sensor_xyz[:, 0], sensor_xyz[:, 1], sensor_xyz[:, 2],
                color='royalblue', linewidth=2, label=SENSOR_LEGEND)
        if fk_xyz is not None:
            ax.plot(fk_xyz[:, 0], fk_xyz[:, 1], fk_xyz[:, 2],
                    color='tomato', linewidth=2, linestyle='--', label=FK_NODE_LEGEND)
        ax.scatter(*sensor_xyz[0], color='green', s=100, zorder=5, label='Start')
        ax.scatter(*sensor_xyz[-1], color='red', s=100, zorder=5, label='End')
        ax.set_xlabel('X (m)', fontsize=10)
        ax.set_ylabel('Y (m)', fontsize=10)
        ax.set_zlabel('Z (m)', fontsize=10)
        ax.set_title(
            f'3D TCP trajectory\nSensors vs Forward Kinematics | {self.label}',
            fontsize=12, fontweight='bold'
        )
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3)
        self._save_figure(f'fk_comparison_3d_{self.label}.png')

        joint_angles_deg = np.degrees(np.array(self.sensor_joint_angles))
        fig, axes = plt.subplots(2, 3, figsize=(15, 8))
        fig.suptitle(
            f'Joint angles (sensors) over time\nTrajectory: {self.label}',
            fontsize=13, fontweight='bold'
        )
        for joint_idx, (ax, color) in enumerate(zip(axes.flat, JOINT_COLORS)):
            ax.plot(sensor_times, joint_angles_deg[:, joint_idx], color=color, linewidth=2)
            ax.set_title(JOINT_NAMES[joint_idx], fontsize=10, fontweight='bold')
            ax.set_xlabel('Time (s)', fontsize=9)
            ax.set_ylabel('Angle (°)', fontsize=9)
            ax.grid(True, alpha=0.3)
        self._save_figure(f'fk_joint_angles_{self.label}.png')
        print(f'[FK Comparison] Plots saved in {self.output_dir}')


def main(args=None):
    rclpy.init(args=args)
    node = FKComparison()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.generate_plots()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
