"""
OM-X 위에서 수직으로 내려가는 자세(손가락 방향 = world −z)의 해석적 IK와 정기구학.

ROS에 의존하지 않는 순수 함수다(pytest로 검사, docs/stage6_prep.md 2절과 같은 식).

4자유도라 방향을 마음대로 정할 수 없다:
  - joint1(yaw)은 목표 위치로 정해진다: j1 = atan2(y, x − 0.012)  (joint1 축이 x = 0.012에 있다)
  - 손가락이 아래를 보려면 손목 피치 합 j2 + j3 + j4 = π/2
  - 남은 j2, j3은 joint2를 원점으로 한 평면 2링크 IK
그래서 그리퍼가 큐브를 잡는 방향(손가락이 벌어지는 방향)도 위치로 정해진다. 큐브 yaw와 맞출 수 없다.

URDF 값(open_manipulator_x_arm.urdf.xacro): joint2 높이 0.0595, 링크 (0.024, 0.128), 0.124,
end_effector_link까지 0.126 m. MoveIt /compute_fk와 위치 오차 0.0000 mm로 일치(stage6_prep 2절).
"""

import math

J1_XY = (0.012, 0.0)
Z_J2 = 0.0595
L1X, L1Z = 0.024, 0.128
L1 = math.hypot(L1X, L1Z)
ALPHA = math.atan2(L1X, L1Z)
L2 = 0.124
L_EE = 0.126
LIMITS = {'joint1': (-math.pi, math.pi), 'joint2': (-1.5, 1.5), 'joint3': (-1.5, 1.4),
          'joint4': (-1.7, 1.97)}
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


def within_limits(q, limits=LIMITS):
    """관절 4개가 모두 한계 안이면 True."""
    return all(lo <= v <= hi for v, (lo, hi) in zip(q, (limits[j] for j in ARM_JOINTS)))


def pitched_ik(x, y, z, tilt=0.0):
    """
    손가락 방향을 수직 아래에서 tilt [rad]만큼 바깥(팔을 펴는 쪽)으로 기울인 자세의 IK.

    tilt = 0이면 topdown_ik와 같다. 손목 피치 합 j2 + j3 + j4 = π/2 − tilt.
    tilt > 0이면 손목이 베이스 쪽으로 오므로 먼 곳·높은 곳에 닿는다.
    반환: 관절 한계 안의 해 목록(첫 번째가 팔꿈치 위).
    """
    j1 = math.atan2(y - J1_XY[1], x - J1_XY[0])
    r = math.hypot(x - J1_XY[0], y - J1_XY[1])
    pitch = math.pi / 2 - tilt
    a3 = pitch + math.pi / 2               # 엔드이펙터 방향(수직축 기준 각, π = 아래)
    wx = r - L_EE * math.sin(a3)
    wz = z - Z_J2 - L_EE * math.cos(a3)
    d2 = wx * wx + wz * wz
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c) > 1:
        return []
    sols = []
    for sgn in (1, -1):
        dlt = sgn * math.acos(c)
        a1 = math.atan2(wx, wz) - math.atan2(L2 * math.sin(dlt), L1 + L2 * math.cos(dlt))
        a2 = a1 + dlt
        j2 = a1 - ALPHA
        j3 = a2 - math.pi / 2 - j2
        j4 = pitch - j2 - j3
        q = (j1, j2, j3, j4)
        if within_limits(q):
            sols.append(q)
    return sols


def ik_min_tilt(x, y, z, max_tilt=0.0, step=math.radians(1.0)):
    """
    기울기 0부터 max_tilt까지 step씩 늘리며 처음 해가 나오는 (관절값, tilt)를 준다. 없으면 (None, None).

    수직(tilt 0)이 가능하면 항상 수직을 쓴다.
    """
    n = int(round(max_tilt / step)) if max_tilt > 0 else 0
    for i in range(n + 1):
        t = i * step
        sols = pitched_ik(x, y, z, t)
        if sols:
            return sols[0], t
    return None, None


def topdown_ik(x, y, z):
    """
    목표 world (x, y, z)에 end_effector_link를 두고 손가락을 아래로 향하는 관절값.

    반환: [(j1, j2, j3, j4), ...] 관절 한계 안의 해(팔꿈치 두 가지 중 가능한 것), 없으면 [].
    첫 번째 해가 팔꿈치가 위로 가는 해다.
    """
    j1 = math.atan2(y - J1_XY[1], x - J1_XY[0])
    r = math.hypot(x - J1_XY[0], y - J1_XY[1])
    wx, wz = r, z + L_EE - Z_J2          # 손목(joint4) 위치, joint2 기준 평면 좌표
    d2 = wx * wx + wz * wz
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c) > 1:
        return []
    sols = []
    for sgn in (1, -1):
        dlt = sgn * math.acos(c)          # a2 − a1 (수직축 기준 각)
        a1 = math.atan2(wx, wz) - math.atan2(L2 * math.sin(dlt), L1 + L2 * math.cos(dlt))
        a2 = a1 + dlt
        j2 = a1 - ALPHA
        j3 = a2 - math.pi / 2 - j2
        j4 = math.pi / 2 - j2 - j3
        q = (j1, j2, j3, j4)
        if within_limits(q):
            sols.append(q)
    return sols


def fk(q):
    """정기구학: 관절값 → (x, y, z, pitch). pitch = j2+j3+j4 (π/2면 손가락이 아래)."""
    j1, j2, j3, j4 = q
    a1 = j2 + ALPHA
    a2 = j2 + j3 + math.pi / 2
    a3 = j2 + j3 + j4 + math.pi / 2
    r = L1 * math.sin(a1) + L2 * math.sin(a2) + L_EE * math.sin(a3)
    z = Z_J2 + L1 * math.cos(a1) + L2 * math.cos(a2) + L_EE * math.cos(a3)
    return (J1_XY[0] + r * math.cos(j1), J1_XY[1] + r * math.sin(j1), z, j2 + j3 + j4)


def vertical_line(x, y, z0, z1, step=0.005, max_tilt=0.0):
    """
    엔드이펙터를 (x, y)에서 z0 → z1로 수직 직선 이동하는 관절값 목록(끝점 포함, 간격 ≤ step [m]).

    점마다 손가락 방향은 수직이 기본이고, 수직 해가 없으면 max_tilt까지 기울인다(ik_min_tilt).
    하나라도 해가 없으면 None. 모든 점에서 같은 팔꿈치(첫 번째 해)를 쓴다.
    """
    n = max(1, int(math.ceil(abs(z1 - z0) / step)))
    out = []
    for i in range(n + 1):
        z = z0 + (z1 - z0) * i / n
        q, _ = ik_min_tilt(x, y, z, max_tilt)
        if q is None:
            return None
        out.append(q)
    return out


def line_max_tilt(qs):
    """관절값 목록에서 수직으로부터 가장 많이 기울어진 각 [rad]."""
    return max(abs(math.pi / 2 - (q[1] + q[2] + q[3])) for q in qs)
