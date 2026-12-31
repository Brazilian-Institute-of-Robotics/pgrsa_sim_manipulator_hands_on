import numpy as np

NUM_JOINTS = 6
GRAVITY = 9.81
ROTATION_SINGULARITY_EPS = 1e-6
JACOBIAN_FD_STEP = 1e-6
GRAVITY_FD_STEP = 1e-7
FLANGE_OFFSET_Z = -0.036


def _rot_x(angle: float) -> np.ndarray:
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0, 0], [0, cos_a, -sin_a, 0], [0, sin_a, cos_a, 0], [0, 0, 0, 1]], dtype=float)


def _rot_y(angle: float) -> np.ndarray:
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    return np.array([[cos_a, 0, sin_a, 0], [0, 1, 0, 0], [-sin_a, 0, cos_a, 0], [0, 0, 0, 1]], dtype=float)


def _rot_z(angle: float) -> np.ndarray:
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    return np.array([[cos_a, -sin_a, 0, 0], [sin_a, cos_a, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def _trans(x: float, y: float, z: float) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, 3] = [x, y, z]
    return transform


def _rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)

_JOINT_ORIGINS = [
    {'xyz': [0.000,   0.000,    0.236],  'rpy': [np.pi,    0.0,      0.0     ]},
    {'xyz': [0.175,   0.054,   -0.339],  'rpy': [np.pi/2,  0.0,      0.0     ]},
    {'xyz': [0.890,   0.000,   -0.0975], 'rpy': [0.0,      0.0,      0.0     ]},
    {'xyz': [0.30805,-0.050,    0.1515], 'rpy': [np.pi/2,  0.0,     -np.pi/2 ]},
    {'xyz': [0.000,   0.04795, -0.72695],'rpy': [0.0,      np.pi/2,  np.pi/2 ]},
    {'xyz': [0.149,   0.000,   -0.04795],'rpy': [np.pi/2,  0.0,     -np.pi/2 ]},
]
_T_FLANGE = _trans(0, 0, FLANGE_OFFSET_Z) @ _rpy(0, np.pi, 0)
_T_STATIC = [
    _trans(*origin['xyz']) @ _rpy(*origin['rpy'])
    for origin in _JOINT_ORIGINS
]
JOINT_NAMES = [f'joint_{index + 1}' for index in range(NUM_JOINTS)]
JOINT_LIMITS = np.array([
    [-3.2289,  3.2289],
    [-3.0543,  1.0472],
    [-2.0944,  2.8798],
    [-3.1416,  3.1416],
    [-2.1817,  2.1817],
    [-6.1087,  6.1087],
])
LINK_MASSES = np.array([175.205, 108.86, 76.987, 36.937, 16.209, 3.62])
DH = np.array([
    [0.175,   np.pi,      0.236,    0.0],
    [0.890,   0.000,     -0.285,    0.0],
    [0.308,   np.pi/2,  -0.0975,   0.0],
    [0.000,  -np.pi/2,   0.72695,  0.0],
    [0.149,   np.pi/2,   0.04795,  0.0],
    [0.000,   0.000,      0.036,   0.0],
])


def forward_kinematics(joint_angles: np.ndarray) -> tuple:
    transform = np.eye(4)
    frames = [np.eye(4)]
    for joint_idx in range(NUM_JOINTS):
        transform = transform @ _T_STATIC[joint_idx] @ _rot_z(joint_angles[joint_idx])
        frames.append(transform.copy())
    tcp_transform = transform @ _T_FLANGE
    frames.append(tcp_transform.copy())
    return tcp_transform, frames


def tcp_position(joint_angles: np.ndarray) -> np.ndarray:
    tcp_transform, _ = forward_kinematics(joint_angles)
    return tcp_transform[:3, 3]


def tcp_rotation(joint_angles: np.ndarray) -> np.ndarray:
    tcp_transform, _ = forward_kinematics(joint_angles)
    return tcp_transform[:3, :3]


def rotation_to_euler_zyx(rotation: np.ndarray) -> np.ndarray:
    """Return [yaw, pitch, roll] in degrees."""
    xy_norm = np.sqrt(rotation[0, 0]**2 + rotation[1, 0]**2)
    if xy_norm > ROTATION_SINGULARITY_EPS:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        pitch = np.arctan2(-rotation[2, 0], xy_norm)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        pitch = np.arctan2(-rotation[2, 0], xy_norm)
        yaw = 0.0
    return np.degrees(np.array([yaw, pitch, roll]))


def rotation_to_quaternion(rot: np.ndarray) -> tuple:
    """Return the quaternion (x, y, z, w) of a 3x3 rotation matrix."""
    trace = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if trace > 0:
        scale = 0.5 / np.sqrt(trace + 1.0)
        qw = 0.25 / scale
        qx = (rot[2, 1] - rot[1, 2]) * scale
        qy = (rot[0, 2] - rot[2, 0]) * scale
        qz = (rot[1, 0] - rot[0, 1]) * scale
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        scale = 2.0 * np.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2])
        qw = (rot[2, 1] - rot[1, 2]) / scale
        qx = 0.25 * scale
        qy = (rot[0, 1] + rot[1, 0]) / scale
        qz = (rot[0, 2] + rot[2, 0]) / scale
    elif rot[1, 1] > rot[2, 2]:
        scale = 2.0 * np.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2])
        qw = (rot[0, 2] - rot[2, 0]) / scale
        qx = (rot[0, 1] + rot[1, 0]) / scale
        qy = 0.25 * scale
        qz = (rot[1, 2] + rot[2, 1]) / scale
    else:
        scale = 2.0 * np.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1])
        qw = (rot[1, 0] - rot[0, 1]) / scale
        qx = (rot[0, 2] + rot[2, 0]) / scale
        qy = (rot[1, 2] + rot[2, 1]) / scale
        qz = 0.25 * scale
    return float(qx), float(qy), float(qz), float(qw)


def geometric_jacobian(joint_angles: np.ndarray, frames: list = None,
                       step: float = JACOBIAN_FD_STEP) -> np.ndarray:
    """6x6 Jacobian by finite differences (linear rows, then angular rows)."""
    base_transform, _ = forward_kinematics(joint_angles)
    base_position = base_transform[:3, 3]
    base_rotation = base_transform[:3, :3]
    jacobian = np.zeros((6, NUM_JOINTS))
    for joint_idx in range(NUM_JOINTS):
        perturbed_angles = joint_angles.copy()
        perturbed_angles[joint_idx] += step
        perturbed_transform, _ = forward_kinematics(perturbed_angles)
        jacobian[:3, joint_idx] = (perturbed_transform[:3, 3] - base_position) / step
        rotation_rate = (perturbed_transform[:3, :3] - base_rotation) / step
        skew = rotation_rate @ base_rotation.T
        jacobian[3, joint_idx] = skew[2, 1]
        jacobian[4, joint_idx] = skew[0, 2]
        jacobian[5, joint_idx] = skew[1, 0]
    return jacobian


def gravity_vector(joint_angles: np.ndarray) -> np.ndarray:
    gravity_torques = np.zeros(NUM_JOINTS)
    _, frames = forward_kinematics(joint_angles)
    for joint_idx in range(NUM_JOINTS):
        perturbed_angles = joint_angles.copy()
        perturbed_angles[joint_idx] += GRAVITY_FD_STEP
        _, perturbed_frames = forward_kinematics(perturbed_angles)
        for link_idx in range(joint_idx, NUM_JOINTS):
            height_rate = (perturbed_frames[link_idx + 1][2, 3] - frames[link_idx + 1][2, 3]) / GRAVITY_FD_STEP
            gravity_torques[joint_idx] += LINK_MASSES[link_idx] * GRAVITY * height_rate
    return gravity_torques


def check_joint_limits(joint_angles: np.ndarray) -> tuple:
    violations = []
    for joint_idx in range(NUM_JOINTS):
        lower, upper = JOINT_LIMITS[joint_idx]
        if joint_angles[joint_idx] < lower or joint_angles[joint_idx] > upper:
            violations.append(
                f'joint_{joint_idx + 1}: {np.degrees(joint_angles[joint_idx]):.1f}° outside '
                f'[{np.degrees(lower):.1f}°, {np.degrees(upper):.1f}°]'
            )
    return len(violations) == 0, violations
