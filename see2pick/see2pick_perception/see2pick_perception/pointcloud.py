"""
pointcloud: 깊이 영상 → 점군 → 큐브 위치 (numpy만, Open3D 없음). ROS에 의존하지 않는다.

파이프라인 (localize_cubes):
  1. back-projection: 깊이 z와 화소 (u, v), K → 광학 프레임 점 (x, y, z) = ((u-cx) z/fx, (v-cy) z/fy, z)
  2. world 변환(T_world_optical) → ROI 상자 crop
  3. voxel downsample(칸마다 평균, 색 라벨은 다수결)
  4. RANSAC 평면 → 탁자(inlier) 제거
  5. 목표 색(color 이미지 HSV로 라벨링한 점)만 남겨 유클리드 군집 → 가장 큰 군집
  6. 큐브 중심: 군집 윗면(최고 z 근처 점) xy 평균, z = 윗면 z - 한 변/2 (큐브 크기를 안다는 가정)

광학 프레임 규약(REP 103/105 카메라): +z 시선, +x 오른쪽, +y 아래.
"""

import cv2
import numpy as np

CLASS_NAMES = ['red_cube', 'green_cube', 'blue_cube']
# color_detector.HSV_RANGES와 같은 값(색 라벨링용)
HSV_RANGES = {
    'red_cube': [((0, 120, 50), (8, 255, 255)), ((172, 120, 50), (179, 255, 255))],
    'green_cube': [((40, 120, 50), (85, 255, 255))],
    'blue_cube': [((100, 120, 50), (130, 255, 255))],
}

DEFAULTS = {
    'z_min': 0.1, 'z_max': 2.0,
    'roi_lo': (0.0, -0.30, -0.02), 'roi_hi': (0.40, 0.30, 0.20),
    'leaf': 0.003,
    'plane_thresh': 0.004, 'plane_iters': 100, 'seed': 0,
    'cluster_tol': 0.008, 'min_cluster': 5,
    'top_band': 0.004, 'cube_size': 0.03,
    # 윗면 높이 추정: 'median'(기본, D1에서 p95 → median) | 'p95'(블록 2 방법) | 'plane'.
    # median·plane은 top_search 띠 안의 점만 쓴다.
    'top_method': 'median', 'top_search': 0.010,
}


def backproject(depth, K, z_min=0.1, z_max=2.0):
    """
    깊이 depth (H,W) float [m], K (9,) 또는 (3,3) → (pts (N,3) 광학 프레임, idx (N,) 평탄화 화소 번호).

    NaN·inf·범위 밖 깊이는 뺀다. 화소 (u, v)는 화소 중심 정수 좌표(K의 cx, cy 규약 그대로).
    """
    K = np.asarray(K, dtype=float).reshape(3, 3)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    H, W = depth.shape
    z = depth.reshape(-1).astype(np.float64)
    ok = np.isfinite(z) & (z >= z_min) & (z <= z_max)
    idx = np.nonzero(ok)[0]
    z = z[idx]
    u = (idx % W).astype(np.float64)
    v = (idx // W).astype(np.float64)
    pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
    return pts, idx


def transform(pts, T):
    """(N,3) 점을 4x4 T로 변환."""
    T = np.asarray(T, dtype=float)
    return pts @ T[:3, :3].T + T[:3, 3]


def crop_box(pts, lo, hi):
    """축 정렬 상자 [lo, hi] 안의 점 마스크."""
    lo, hi = np.asarray(lo), np.asarray(hi)
    return np.all((pts >= lo) & (pts <= hi), axis=1)


def color_labels(bgr):
    """색 영상 bgr (H,W,3) → (H*W,) 라벨: 0 없음, 1..3 = CLASS_NAMES 순서."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lab = np.zeros(hsv.shape[:2], dtype=np.int8)
    for k, cls in enumerate(CLASS_NAMES, start=1):
        m = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in HSV_RANGES[cls]:
            m |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        lab[m > 0] = k
    return lab.reshape(-1)


def voxel_downsample(pts, leaf, labels=None):
    """칸 크기 leaf의 voxel마다 평균 점. labels가 있으면 칸마다 다수결 라벨도 반환."""
    keys = np.floor(pts / leaf).astype(np.int64)
    _, inv, cnt = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    n = cnt.shape[0]
    out = np.zeros((n, 3))
    np.add.at(out, inv, pts)
    out /= cnt[:, None]
    if labels is None:
        return out
    nlab = int(labels.max()) + 1 if labels.size else 1
    votes = np.zeros((n, nlab), dtype=np.int64)
    np.add.at(votes, (inv, labels.astype(np.int64)), 1)
    return out, votes.argmax(axis=1).astype(np.int8)


def fit_plane_ransac(pts, thresh, iters=100, seed=0):
    """
    RANSAC 평면. 반환 ((a, b, c, d) 단위 법선, inlier 마스크). 점이 3개 미만이면 (None, 전부 False).

    점 3개 → 법선 = 외적. 가장 많은 inlier 평면을 고른 뒤 inlier로 최소제곱(SVD) 다시 맞춘다.
    """
    n = pts.shape[0]
    if n < 3:
        return None, np.zeros(n, dtype=bool)
    rng = np.random.default_rng(seed)
    best, best_cnt = None, -1
    for _ in range(iters):
        ii = rng.integers(0, n, 3)
        if ii[0] == ii[1] or ii[1] == ii[2] or ii[0] == ii[2]:
            continue
        p = pts[ii]
        nrm = np.cross(p[1] - p[0], p[2] - p[0])
        L = np.linalg.norm(nrm)
        if L < 1e-12:
            continue
        nrm /= L
        d = -nrm @ p[0]
        cnt = int(np.count_nonzero(np.abs(pts @ nrm + d) < thresh))
        if cnt > best_cnt:
            best, best_cnt = (nrm, d), cnt
    if best is None:
        return None, np.zeros(n, dtype=bool)
    inl = np.abs(pts @ best[0] + best[1]) < thresh
    c = pts[inl].mean(axis=0)
    nrm = np.linalg.eigh(np.cov((pts[inl] - c).T))[1][:, 0]  # 최소 고유값의 고유벡터 = 법선
    d = -nrm @ c
    inl = np.abs(pts @ nrm + d) < thresh
    return (*nrm, d), inl


def euclidean_cluster(pts, tol, min_size=1):
    """
    격자(칸 = tol) 이웃 탐색 BFS 군집. 반환: 군집별 인덱스 배열 리스트(큰 것부터), min_size 미만 제외.

    두 점 거리가 tol 이하면 같은 군집. 이웃 후보는 자기 칸과 주변 26칸.
    """
    n = pts.shape[0]
    cells = np.floor(pts / tol).astype(np.int64)
    grid = {}
    for i, c in enumerate(map(tuple, cells)):
        grid.setdefault(c, []).append(i)
    offs = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)]
    seen = np.zeros(n, dtype=bool)
    tol2 = tol * tol
    clusters = []
    for s in range(n):
        if seen[s]:
            continue
        seen[s] = True
        q, members = [s], []
        while q:
            i = q.pop()
            members.append(i)
            ci = cells[i]
            for o in offs:
                for j in grid.get((ci[0] + o[0], ci[1] + o[1], ci[2] + o[2]), ()):
                    if not seen[j] and np.sum((pts[j] - pts[i]) ** 2) <= tol2:
                        seen[j] = True
                        q.append(j)
        if len(members) >= min_size:
            clusters.append(np.array(members))
    clusters.sort(key=len, reverse=True)
    return clusters


def top_face(c, p):
    """
    큐브 군집 c (N,3) → (윗면 높이 z, xy 평균에 쓸 윗면 점).

    p95: z 95 백분위수, 그 아래 top_band 안의 점.
    median: z 99 백분위수 아래 top_search 띠 안 점들의 z 중앙값, 그 ± top_band 안의 점.
    plane: 같은 띠에서 RANSAC 평면(plane_thresh) → inlier 중심에서의 평면 높이, inlier 점.
    """
    m = p.get('top_method', 'median')
    if m == 'p95':
        top = float(np.percentile(c[:, 2], 95))
        return top, c[c[:, 2] >= top - p['top_band']]
    cand = c[c[:, 2] >= np.percentile(c[:, 2], 99) - p['top_search']]
    if m == 'median':
        top = float(np.median(cand[:, 2]))
        return top, cand[np.abs(cand[:, 2] - top) <= p['top_band']]
    if m == 'plane':
        pl, inl = fit_plane_ransac(cand, p['plane_thresh'], p['plane_iters'], p['seed'])
        if pl is None or abs(pl[2]) < 0.9 or inl.sum() < 3:
            top = float(np.median(cand[:, 2]))
            return top, cand
        a, b, cz, d = pl
        ctr = cand[inl].mean(axis=0)
        top = float(-(a * ctr[0] + b * ctr[1] + d) / cz)
        return top, cand[inl]
    raise ValueError(f'top_method {m!r}')


def localize_cubes(depth, bgr, K, T_world_opt, **kw):
    """
    깊이 + 색 + K + T(world ← optical) → ({클래스: xyz(3,)}, 진단 dict).

    bgr는 depth와 같은 해상도·같은 광학 프레임이어야 한다(rgbd_camera는 같은 센서 자세).
    """
    p = dict(DEFAULTS)
    p.update(kw)
    pts, idx = backproject(depth, K, p['z_min'], p['z_max'])
    lab = color_labels(bgr)[idx]
    pw = transform(pts, T_world_opt)
    m = crop_box(pw, p['roi_lo'], p['roi_hi'])
    pw, lab = pw[m], lab[m]
    diag = {'n_backproj': int(pts.shape[0]), 'n_roi': int(pw.shape[0])}
    pv, lv = voxel_downsample(pw, p['leaf'], lab)
    diag['n_voxel'] = int(pv.shape[0])
    plane, inl = fit_plane_ransac(pv, p['plane_thresh'], p['plane_iters'], p['seed'])
    diag['plane'] = None if plane is None else [float(x) for x in plane]
    diag['n_plane'] = int(inl.sum())
    pv, lv = pv[~inl], lv[~inl]
    out = {}
    for k, cls in enumerate(CLASS_NAMES, start=1):
        sel = pv[lv == k]
        if sel.shape[0] < p['min_cluster']:
            continue
        cl = euclidean_cluster(sel, p['cluster_tol'], p['min_cluster'])
        if not cl:
            continue
        c = sel[cl[0]]
        top, band = top_face(c, p)
        xy = band[:, :2].mean(axis=0)
        out[cls] = np.array([xy[0], xy[1], top - p['cube_size'] / 2.0])
        if p.get('keep_points'):
            diag[f'{cls}_top_pts'] = band
        diag[f'{cls}_n'] = int(c.shape[0])
    return out, diag


def fold90(deg):
    """각도 [deg] → 90° 대칭으로 접은 최소 각 차이 크기 [0, 45]."""
    return np.abs((np.asarray(deg, float) + 45.0) % 90.0 - 45.0)


def yaw_pca(xy):
    """
    윗면 점 xy (N,2) → yaw [rad] in [0, π/2): 공분산 주축 방향.

    정사각형은 2차 모멘트가 등방이라(λ1 = λ2) 주축이 정해지지 않는다: 이론상 PCA yaw는 노이즈·
    가장자리 샘플링에 따라 아무 값이나 나온다. ICP 초기값으로만 쓴다.
    """
    c = xy - xy.mean(axis=0)
    w, v = np.linalg.eigh(np.cov(c.T))
    a = v[:, 1]
    return float(np.arctan2(a[1], a[0]) % (np.pi / 2))


def square_model(size, step=0.001):
    """한 변 size 정사각형(원점 중심, yaw 0)을 채운 격자 점 (M,2)."""
    g = np.arange(-size / 2 + step / 2, size / 2, step)
    X, Y = np.meshgrid(g, g)
    return np.column_stack([X.ravel(), Y.ravel()])


def yaw_icp(xy, size, yaw0, iters=300, step=0.001, symmetric=True):
    """
    2D point-to-point ICP: 모델 정사각형(yaw0, 중심 = 점 평균)을 관측 점 xy에 맞춘다.

    매 반복: 최근접 대응 → Kabsch(2D)로 R, t 갱신. 반환 (yaw [rad] in [0, π/2), 관측→모델 RMS [m]).
    symmetric=False: 관측 → 모델 대응만(교과서 point-to-point). 채운 정사각형끼리는 안쪽 점이 회전
    정보를 거의 주지 않아 초기값 근처에 멈추기 쉽다.
    symmetric=True(기본): 모델 → 관측 대응도 더한다.
    """
    M = square_model(size, step)
    ctr = xy.mean(axis=0)
    th, t = yaw0, ctr.copy()
    rms = np.nan
    for _ in range(iters):
        c, s_ = np.cos(th), np.sin(th)
        R = np.array([[c, -s_], [s_, c]])
        Mw = M @ R.T + t
        # 최근접 (관측 수 × 모델 수가 작아 전수 계산: 약 100 × 900)
        d2 = ((xy[:, None, :] - Mw[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(axis=1)          # 관측 → 최근접 모델
        k = d2.argmin(axis=0)          # 모델 → 최근접 관측 (모서리가 삐져나오면 회전을 당긴다)
        rms = float(np.sqrt(d2[np.arange(len(xy)), j].mean()))
        if symmetric:
            P = np.vstack([M[j], M])
            Q = np.vstack([xy, xy[k]])
        else:
            P, Q = M[j], xy            # 모델 좌표 점 P → 관측 Q
        Pc, Qc = P - P.mean(0), Q - Q.mean(0)
        U, _, Vt = np.linalg.svd(Pc.T @ Qc)
        Rn = (U @ Vt).T
        if np.linalg.det(Rn) < 0:
            Vt[-1] *= -1
            Rn = (U @ Vt).T
        th_new = float(np.arctan2(Rn[1, 0], Rn[0, 0]))
        t = Q.mean(0) - Rn @ P.mean(0)
        if abs(th_new - th) < 1e-6:
            th = th_new
            break
        th = th_new
    return float(th % (np.pi / 2)), rms


def yaw_min_rect(xy):
    """비교용: cv2.minAreaRect(볼록 껍질 최소 면적 사각형)의 각도 [rad] in [0, π/2)."""
    (_, _), (_, _), ang = cv2.minAreaRect(xy.astype(np.float32))
    return float(np.radians(ang) % (np.pi / 2))


def estimate_yaw(top_pts, method='minrect', size=0.03):
    """
    윗면 점 (N,3) → yaw [rad] in [0, π/2) 또는 None(method 'none' 또는 점 < 5).

    method: 'minrect'(기본, D3에서 가장 정확) | 'icp'(minAreaRect 초기값 대칭 ICP) | 'pca'.
    """
    if method == 'none' or top_pts is None or len(top_pts) < 5:
        return None
    xy = np.asarray(top_pts)[:, :2]
    if method == 'minrect':
        return yaw_min_rect(xy)
    if method == 'icp':
        return yaw_icp(xy, size, yaw_min_rect(xy))[0]
    if method == 'pca':
        return yaw_pca(xy)
    raise ValueError(f'yaw method {method!r}')
