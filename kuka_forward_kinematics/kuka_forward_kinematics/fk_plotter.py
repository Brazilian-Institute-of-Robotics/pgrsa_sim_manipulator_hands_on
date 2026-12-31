import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node

from kuka_forward_kinematics.kinematics import (
    JOINT_LIMITS, forward_kinematics, rotation_to_euler_zyx,
)

DEFAULT_OUTPUT_DIR = '~/kuka_fk_plots'
DEFAULT_WORKSPACE_SAMPLES = 3000
DEFAULT_Z_SLICE = 0.5
Z_SLICE_TOLERANCE = 0.1
WORKSPACE_RNG_SEED = 42
PLOT_DPI = 150
AXES_ARROW_LENGTH = 0.15
LINK_COLORS = ['#e74c3c', '#e67e22', '#f1c40f', '#2ecc71', '#3498db', '#9b59b6', '#95a5a6']
MAX_ROBOT_VIEW_COLUMNS = 3
NAMED_CONFIGURATIONS = {
    'home': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'pick': [0.0, -1.0, 1.2, 0.0, 0.8, 0.0],
    'place': [1.57, -1.0, 1.0, 0.0, 0.5, 0.0],
    'stretch': [0.0, -1.57, 1.57, 0.0, 1.57, 0.0],
    'left': [-1.57, -0.8, 1.0, 0.5, 0.6, 0.0],
    'custom': [0.785, -1.2, 1.4, 0.0, 0.4, 1.57],
}


def _save_figure(path: str):
    plt.tight_layout()
    plt.savefig(path, dpi=PLOT_DPI, bbox_inches='tight')
    plt.close()


def plot_trajectory_3d(configs: list, labels: list, title: str, path: str):
    fig = plt.figure(figsize=(14, 10))
    ax = fig.add_subplot(111, projection='3d')
    colors = plt.cm.viridis(np.linspace(0, 1, len(configs)))
    tcp_positions = []
    for joint_angles, color, label in zip(configs, colors, labels):
        tcp_transform, frames = forward_kinematics(np.array(joint_angles))
        tcp_position = tcp_transform[:3, 3]
        tcp_positions.append(tcp_position)
        link_points = np.array([frame[:3, 3] for frame in frames])
        ax.plot(link_points[:, 0], link_points[:, 1], link_points[:, 2],
                '-o', color=color, linewidth=2, markersize=5, alpha=0.7)
        ax.scatter(*tcp_position, color=color, s=100, zorder=5,
                   label=f'{label}: ({tcp_position[0]:.3f},{tcp_position[1]:.3f},{tcp_position[2]:.3f})m')
    tcp_positions = np.array(tcp_positions)
    ax.plot(tcp_positions[:, 0], tcp_positions[:, 1], tcp_positions[:, 2],
            'k--', linewidth=1.5, alpha=0.5, label='TCP trajectory')
    for direction, color, name in zip(np.eye(3) * AXES_ARROW_LENGTH, ['r', 'g', 'b'], ['X', 'Y', 'Z']):
        ax.quiver(0, 0, 0, *direction, color=color, linewidth=2)
        ax.text(*(direction * 1.1), name, color=color, fontsize=10)
    ax.set_xlabel('X (m)', fontsize=11)
    ax.set_ylabel('Y (m)', fontsize=11)
    ax.set_zlabel('Z (m)', fontsize=11)
    ax.set_title(title, fontsize=13, fontweight='bold')
    ax.legend(loc='upper left', fontsize=8)
    ax.grid(True, alpha=0.3)
    _save_figure(path)


def plot_xyz_euler(configs: list, labels: list, path: str):
    positions = []
    euler_angles = []
    for joint_angles in configs:
        tcp_transform, _ = forward_kinematics(np.array(joint_angles))
        positions.append(tcp_transform[:3, 3])
        euler_angles.append(rotation_to_euler_zyx(tcp_transform[:3, :3]))
    positions = np.array(positions)
    euler_angles = np.array(euler_angles)
    config_indices = range(len(configs))
    fig, axes = plt.subplots(2, 3, figsize=(16, 8))
    fig.suptitle('TCP Position and Orientation — Forward Kinematics\nKUKA KR70 R2100',
                 fontsize=13, fontweight='bold')
    position_styles = [('X (m)', 'royalblue'), ('Y (m)', 'tomato'), ('Z (m)', 'seagreen')]
    euler_styles = [('Yaw (°)', 'darkorange'), ('Pitch (°)', 'purple'), ('Roll (°)', 'brown')]
    for row, (styles, values, marker) in enumerate(
            [(position_styles, positions, 'o-'), (euler_styles, euler_angles, 's-')]):
        for col, (axis_label, color) in enumerate(styles):
            ax = axes[row, col]
            ax.plot(config_indices, values[:, col], marker, color=color, linewidth=2, markersize=7)
            ax.set_xlabel('Configuration', fontsize=10)
            ax.set_ylabel(axis_label, fontsize=10)
            ax.set_title(f'TCP {axis_label}', fontsize=11)
            ax.set_xticks(config_indices)
            ax.set_xticklabels(labels, rotation=30, ha='right', fontsize=8)
            ax.grid(True, alpha=0.3)
            if row == 0:
                for config_idx, value in enumerate(values[:, col]):
                    ax.annotate(f'{value:.3f}', (config_idx, value), textcoords='offset points',
                                xytext=(0, 8), ha='center', fontsize=7)
    _save_figure(path)


def plot_workspace_slice(path: str, z_slice: float = DEFAULT_Z_SLICE,
                         num_samples: int = DEFAULT_WORKSPACE_SAMPLES):
    rng = np.random.default_rng(WORKSPACE_RNG_SEED)
    points_xy = []
    for _ in range(num_samples):
        joint_angles = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        tcp_position = forward_kinematics(joint_angles)[0][:3, 3]
        if abs(tcp_position[2] - z_slice) < Z_SLICE_TOLERANCE:
            points_xy.append(tcp_position[:2])
    if not points_xy:
        print(f'[FK Plotter] No workspace point found for Z≈{z_slice}m')
        return
    points = np.array(points_xy)
    fig, ax = plt.subplots(figsize=(8, 8))
    scatter = ax.scatter(points[:, 0], points[:, 1], c=np.hypot(points[:, 0], points[:, 1]),
                         cmap='plasma', s=8, alpha=0.6)
    plt.colorbar(scatter, ax=ax, label='Distance to base (m)')
    ax.set_xlabel('X (m)', fontsize=11)
    ax.set_ylabel('Y (m)', fontsize=11)
    ax.set_title(f'KR70 R2100 workspace — Z slice ≈ {z_slice}m\n({len(points)} sampled points)',
                 fontsize=12, fontweight='bold')
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.plot(0, 0, 'k+', markersize=15, markeredgewidth=2, label='Base')
    ax.legend(fontsize=10)
    _save_figure(path)


def plot_robot_2d(configs: list, labels: list, path: str):
    num_configs = len(configs)
    num_cols = min(num_configs, MAX_ROBOT_VIEW_COLUMNS)
    num_rows = (num_configs + num_cols - 1) // num_cols
    fig, axes = plt.subplots(num_rows, num_cols, figsize=(5 * num_cols, 5 * num_rows))
    if num_configs == 1:
        axes = [[axes]]
    elif num_rows == 1:
        axes = [axes]
    fig.suptitle('XZ side view — Forward Kinematics KUKA KR70 R2100',
                 fontsize=13, fontweight='bold')
    for config_idx, (joint_angles, label) in enumerate(zip(configs, labels)):
        row, col = divmod(config_idx, num_cols)
        ax = axes[row][col]
        _, frames = forward_kinematics(np.array(joint_angles))
        link_points = np.array([frame[:3, 3] for frame in frames])
        for link_idx in range(len(link_points) - 1):
            ax.plot([link_points[link_idx, 0], link_points[link_idx + 1, 0]],
                    [link_points[link_idx, 2], link_points[link_idx + 1, 2]],
                    '-', color=LINK_COLORS[link_idx], linewidth=4, solid_capstyle='round')
            ax.plot(link_points[link_idx, 0], link_points[link_idx, 2], 'o',
                    color=LINK_COLORS[link_idx], markersize=10,
                    markeredgecolor='k', markeredgewidth=1.5)
        tcp_position = link_points[-1]
        ax.plot(tcp_position[0], tcp_position[2], '*', color='gold', markersize=18,
                markeredgecolor='k', markeredgewidth=1.5,
                label=f'TCP ({tcp_position[0]:.3f},{tcp_position[2]:.3f})')
        ax.set_xlabel('X (m)', fontsize=9)
        ax.set_ylabel('Z (m)', fontsize=9)
        ax.set_title(f'{label}', fontsize=10, fontweight='bold')
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
    for config_idx in range(num_configs, num_rows * num_cols):
        row, col = divmod(config_idx, num_cols)
        axes[row][col].set_visible(False)
    _save_figure(path)


class FKPlotter(Node):
    def __init__(self):
        super().__init__('fk_plotter')
        self.declare_parameter('output_dir', os.path.expanduser(DEFAULT_OUTPUT_DIR))
        self.declare_parameter('workspace_samples', DEFAULT_WORKSPACE_SAMPLES)
        self.declare_parameter('z_slice', DEFAULT_Z_SLICE)
        self.output_dir = self.get_parameter('output_dir').value
        os.makedirs(self.output_dir, exist_ok=True)
        self._generate_all()
        self.get_logger().info(f'[FK Plotter] Plots saved in {self.output_dir}')

    def _generate_all(self):
        configs = list(NAMED_CONFIGURATIONS.values())
        labels = list(NAMED_CONFIGURATIONS.keys())
        plot_trajectory_3d(
            configs, labels,
            'Forward Kinematics — 3D TCP trajectory\nKUKA KR70 R2100',
            os.path.join(self.output_dir, 'fk_trajectory_3d.png')
        )
        plot_xyz_euler(configs, labels, os.path.join(self.output_dir, 'fk_xyz_euler.png'))
        plot_workspace_slice(
            os.path.join(self.output_dir, 'fk_workspace_slice.png'),
            z_slice=self.get_parameter('z_slice').value,
            num_samples=self.get_parameter('workspace_samples').value
        )
        plot_robot_2d(configs, labels, os.path.join(self.output_dir, 'fk_robot_2d.png'))


def main(args=None):
    rclpy.init(args=args)
    node = FKPlotter()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
