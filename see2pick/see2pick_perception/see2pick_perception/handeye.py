"""
Eye-in-hand hand-eye 캘리브레이션 보조: cv2.calibrateHandEye 래퍼, 오차 지표, 합성 자세 생성.

규약 (OpenCV와 같음):
  T_base←gripper (R_g2b, t_g2b): 로봇 순기구학/tf.
  T_cam←target  (R_t2c, t_t2c): 보드 → 카메라 (solvePnP).
  풀이 X = T_gripper←cam (R_c2g, t_c2g).
  AX = XB, A = T_g1←g2 (그리퍼 상대 운동), B = T_c1←c2 (카메라 상대 운동).
"""

import cv2
import numpy as np

METHODS = {
    'Tsai': cv2.CALIB_HAND_EYE_TSAI,
    'Park': cv2.CALIB_HAND_EYE_PARK,
    'Horaud': cv2.CALIB_HAND_EYE_HORAUD,
    'Andreff': cv2.CALIB_HAND_EYE_ANDREFF,
    'Daniilidis': cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.ravel(t)
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def rotvec_to_R(v):
    return cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def rot_angle_deg(R):
    """회전 행렬의 회전각 [deg] (acos((tr−1)/2), 수치 범위 보정)."""
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def errors(X_est, X_true):
    """(평행이동 오차 [mm], 회전 오차 [deg])."""
    dt = np.linalg.norm(X_est[:3, 3] - X_true[:3, 3]) * 1000.0
    dr = rot_angle_deg(X_est[:3, :3].T @ X_true[:3, :3])
    return float(dt), dr


def solve(T_b_g_list, T_c_t_list, method):
    """T_base←gripper 목록, T_cam←target 목록 → X = T_gripper←cam (4×4)."""
    R_g2b = [T[:3, :3] for T in T_b_g_list]
    t_g2b = [T[:3, 3].reshape(3, 1) for T in T_b_g_list]
    R_t2c = [T[:3, :3] for T in T_c_t_list]
    t_t2c = [T[:3, 3].reshape(3, 1) for T in T_c_t_list]
    R, t = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=METHODS[method])
    return make_T(R, t)


def synth_pairs(X, T_b_t, n, rng, rot_deg=30.0, axis=None, trans=0.1):
    """
    참값 X(T_g←c)와 보드 자세 T_b←t로 합성 쌍을 만든다.

    그리퍼 자세 = 기준 자세 × 무작위 회전(크기 rot_deg 이내) × 무작위 평행이동(trans 이내).
    axis가 주어지면 회전을 그 축 하나로만 한다(회전축이 한 축뿐인 퇴화 자세 집합).
    반환 (T_b_g 목록, T_c_t 목록). T_c_t = (T_b_g X)^-1 T_b_t.
    """
    base = make_T(rotvec_to_R([np.pi, 0, 0]), [0.2, 0.0, 0.3])
    Tg, Tc = [], []
    for _ in range(n):
        if axis is None:
            a = rng.normal(size=3)
            a /= np.linalg.norm(a)
        else:
            a = np.asarray(axis, float) / np.linalg.norm(axis)
        ang = np.radians(rng.uniform(-rot_deg, rot_deg))
        dT = make_T(rotvec_to_R(a * ang), rng.uniform(-trans, trans, 3))
        T_b_g = base @ dT
        Tg.append(T_b_g)
        Tc.append(inv_T(T_b_g @ X) @ T_b_t)
    return Tg, Tc


def perturb_rot(T, sigma_deg, rng):
    """T의 회전에 크기 N(0, σ)·무작위 축 회전 노이즈를 곱한다."""
    a = rng.normal(size=3)
    a /= np.linalg.norm(a)
    return make_T(rotvec_to_R(a * np.radians(rng.normal(0.0, sigma_deg))) @ T[:3, :3], T[:3, 3])


def _rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    if axis == 'z':
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])  # y


def omx_fk(q):
    """
    OpenManipulator-X 순기구학 world → link5 (open_manipulator_x.urdf.xacro의 관절 원점을 옮겨 적음).

    joint1: z축, (0.012, 0, 0). joint2·3·4: y축, (0, 0, 0.0595), (0.024, 0, 0.128), (0.124, 0, 0).
    자세 고르기(보드가 보이는지 미리 판단)에만 쓴다. 저장하는 T_base←gripper는 tf에서 읽는다.
    """
    T = make_T(_rot('z', q[0]), [0.012, 0, 0])
    T = T @ make_T(_rot('y', q[1]), [0, 0, 0.0595])
    T = T @ make_T(_rot('y', q[2]), [0.024, 0, 0.128])
    T = T @ make_T(_rot('y', q[3]), [0.124, 0, 0])
    return T


def wrist_X(x=0.07, z=0.05, pitch=0.56, y=0.0, roll=0.0, yaw=0.0):
    """
    URDF 손목 카메라 T_link5←optical (omx_wrist_camera.urdf.xacro 인자, 기본 = 명목값).

    조인트 rpy는 URDF 규약 R = Rz(yaw) Ry(pitch) Rx(roll).
    """
    c, s_ = np.cos(roll), np.sin(roll)
    Rx = np.array([[1.0, 0, 0], [0, c, -s_], [0, s_, c]])
    T_cl = make_T(_rot('z', yaw) @ _rot('y', pitch) @ Rx, [x, y, z])
    # optical 조인트 rpy(−π/2, 0, −π/2)
    R_opt = _rot('z', -np.pi / 2) @ np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
    return T_cl @ make_T(R_opt, [0, 0, 0])


def detect_charuco(gray, board, min_corners=6):
    """
    검출(ChArUco): 마커 → 보간된 체스보드 코너. 반환 (코너 (n,2), id (n,)) 또는 None.

    코너 id가 보드 위치를 정하므로 순서 모호성이 없다(참값 불필요).
    """
    import cv2.aruco as aruco
    mc, mid, _ = aruco.detectMarkers(gray, board.dictionary)
    if mid is None or len(mid) == 0:
        return None
    n, cc, ci = aruco.interpolateCornersCharuco(mc, mid, gray, board)
    if cc is None or n < min_corners:
        return None
    return cc.reshape(-1, 2), ci.ravel()


def pnp_T(obj, img_pts, K):
    """solvePnP(ITERATIVE, 왜곡 0) → T_cam←target (4×4) 와 재투영 RMS [px]."""
    ok, rv, tv = cv2.solvePnP(np.asarray(obj, np.float64), np.asarray(img_pts, np.float64), K,
                              None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None, float('nan')
    proj = cv2.projectPoints(np.asarray(obj, np.float64), rv, tv, K, None)[0].reshape(-1, 2)
    e = float(np.sqrt(np.mean(np.sum((proj - img_pts) ** 2, axis=1))))
    return make_T(rotvec_to_R(rv.ravel()), tv.ravel()), e
