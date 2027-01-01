"""
카메라 기하 순수 함수 (ROS 의존 없음, pytest 대상).

규약:
- 카메라 광학 프레임(ROS optical): +z 시선, +x 이미지 오른쪽, +y 이미지 아래.
- 핀홀 모델: u = fx·X/Z + cx, v = fy·Y/Z + cy (왜곡 없음. Gazebo 카메라는 왜곡 0).
- 4x4 동차 변환 T_a_b: b 프레임의 점을 a 프레임으로 옮긴다 (p_a = T_a_b · p_b).
"""

import numpy as np


def quat_to_rot(qx, qy, qz, qw):
    """단위 쿼터니언 → 3x3 회전행렬."""
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array([
        [1 - yy - zz, xy - wz, xz + wy],
        [xy + wz, 1 - xx - zz, yz - wx],
        [xz - wy, yz + wx, 1 - xx - yy],
    ])


def rpy_to_rot(roll, pitch, yaw):
    """고정축 RPY(SDF·tf2 setRPY와 같은 규약): R = Rz(yaw)·Ry(pitch)·Rx(roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert_T(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


# camera_link(Gazebo: +x 시선, +z 위) → optical(+z 시선, +x 오른쪽, +y 아래).
# launch의 static TF(rpy = -pi/2, 0, -pi/2)와 같은 회전이다.
R_LINK_OPTICAL = rpy_to_rot(-np.pi / 2, 0.0, -np.pi / 2)


def camera_T_world_optical(x, y, z, roll, pitch, yaw):
    """SDF 카메라 자세(world 기준 camera_link) → T_world_optical."""
    T_world_link = make_T(rpy_to_rot(roll, pitch, yaw), [x, y, z])
    return T_world_link @ make_T(R_LINK_OPTICAL, [0, 0, 0])


def intrinsics_from_K(K):
    """CameraInfo.k(길이 9, 행 우선) → (fx, fy, cx, cy)."""
    K = np.asarray(K, dtype=float).reshape(3, 3)
    return K[0, 0], K[1, 1], K[0, 2], K[1, 2]


def project_points(P_world, T_world_optical, fx, fy, cx, cy):
    """World 점들 (N,3) → 픽셀 (N,2)와 깊이 Z (N,)."""
    P = np.asarray(P_world, dtype=float).reshape(-1, 3)
    T_opt_world = invert_T(T_world_optical)
    Pc = (T_opt_world[:3, :3] @ P.T).T + T_opt_world[:3, 3]
    Z = Pc[:, 2]
    u = fx * Pc[:, 0] / Z + cx
    v = fy * Pc[:, 1] / Z + cy
    return np.stack([u, v], axis=1), Z


def cube_corners(center, quat, size):
    """큐브 중심·자세(qx,qy,qz,qw)·한 변 → 꼭짓점 8개 (8,3) world."""
    h = size / 2.0
    offs = np.array([[sx, sy, sz] for sx in (-h, h) for sy in (-h, h) for sz in (-h, h)])
    R = quat_to_rot(*quat)
    return (R @ offs.T).T + np.asarray(center, dtype=float)


def bbox_of_points(uv, width=None, height=None):
    """픽셀 점들의 축정렬 박스 (xmin, ymin, xmax, ymax). 이미지 크기를 주면 잘라낸다."""
    xmin, ymin = uv.min(axis=0)
    xmax, ymax = uv.max(axis=0)
    if width is not None:
        xmin, xmax = np.clip([xmin, xmax], 0, width)
    if height is not None:
        ymin, ymax = np.clip([ymin, ymax], 0, height)
    return float(xmin), float(ymin), float(xmax), float(ymax)


def iou(a, b):
    """두 박스 (xmin, ymin, xmax, ymax)의 IoU."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def pixel_to_ray(u, v, fx, fy, cx, cy):
    """픽셀 → 광학 프레임 단위 방향벡터."""
    d = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return d / np.linalg.norm(d)


def ray_plane_z(origin, direction, plane_z):
    """광선 origin + s·direction 과 평면 z = plane_z 의 교점. 평행하거나 뒤쪽이면 None."""
    o = np.asarray(origin, dtype=float)
    d = np.asarray(direction, dtype=float)
    if abs(d[2]) < 1e-9:
        return None
    s = (plane_z - o[2]) / d[2]
    if s <= 0:
        return None
    return o + s * d


def pixel_to_plane(u, v, fx, fy, cx, cy, T_world_optical, plane_z):
    """픽셀 → world 광선 → 평면 z=plane_z 교점 (world 좌표, (3,)) 또는 None."""
    d_opt = pixel_to_ray(u, v, fx, fy, cx, cy)
    R, t = T_world_optical[:3, :3], T_world_optical[:3, 3]
    return ray_plane_z(t, R @ d_opt, plane_z)
