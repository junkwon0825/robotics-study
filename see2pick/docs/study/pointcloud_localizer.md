# 공부 노트 · 블록 2: point cloud 위치 추정, Python 기준 구현 (2026-12-24, 시뮬레이션)

## 개념
- **평면 가정 localizer(기존)**
  - 2D 박스 중심 화소의 광선을 탁자 위 높이 z = 0.015 m(큐브 중심 높이) 평면과 만나게 한다.
  - 깊이가 필요 없지만, 물체가 그 평면 위에 있다는 가정이 틀리면 오차가 생긴다.
- **point cloud 방법(신규)**: 깊이로 3D 점을 직접 만든다. 순서는 다음과 같다.
  1. back-projection
  2. world 변환
  3. ROI crop
  4. voxel downsample
  5. RANSAC으로 탁자 평면 제거
  6. 색 라벨 점만 남겨 유클리드 군집
  7. 윗면으로 중심 계산
- **voxel downsample**: 공간을 한 변 leaf인 칸으로 나누고 칸마다 평균 점 하나만 남긴다. 점 밀도가 고르게 되고 뒤 단계가 빨라진다.
- **RANSAC**: 무작위 3점으로 평면을 만들고 거리 threshold 안의 점(inlier) 수를 센다. 가장 많은 평면을 inlier 최소제곱으로 다시 맞춘다. 이상점(큐브, 팔)이 많아도 탁자를 찾는다.
- **유클리드 군집**: 거리 tol 이하로 이어진 점들을 같은 물체로 본다(연결 성분). 이웃 탐색은 격자(칸 = tol)로 해서 주변 27칸만 본다.

## 핵심 수식
- **평면 가정 오차** (사후 분석, 가설)
  - 카메라 높이 H, 물체 실제 높이 h, 가정 높이 h0일 때, 광선이 가정 평면과 만나는 점은 xy가 카메라 바로 아래 지점(nadir)에서 멀어진다.
  - 멀어지는 정도는 대략 r·(h − h0)/(H − h)다(r: nadir에서 물체까지 수평 거리).
  - 받침 40 mm 배치(h − h0 = 40 mm, H − h ≈ 0.545 m)의 큐브는 r = 0.018~0.179 m였다. 식에 넣으면 1.3~13.1 mm이고, 관측은 1.9~14.2 mm로 크기가 비슷하다.
- **평면**: n·p + d = 0, |n| = 1. 점-평면 거리는 |n·p + d|다.
- **최소제곱 평면**: inlier 공분산의 가장 작은 고유값에 해당하는 고유벡터가 법선 n이다. d = −n·평균.
- **큐브 중심 추정**
  - 윗면 높이 z_top = 군집 z의 95 백분위수.
  - xy = (z ≥ z_top − 4 mm인 점들)의 평균. z = z_top − s/2 (s = 0.03 m, 큐브 크기를 안다고 가정).

## 코드 위치
- `see2pick_perception/see2pick_perception/pointcloud.py`: 순수 numpy 함수.
  - `backproject`, `voxel_downsample`, `fit_plane_ransac`, `euclidean_cluster`, `localize_cubes`
- `see2pick_perception/see2pick_perception/pointcloud_localizer.py`: ROS 노드. 출력은 `/cube_estimates_pc`.
  - launch `use_rgbd:=true pointcloud_localizer:=true`
- 시험: `see2pick_perception/test/test_pointcloud.py` (합성 데이터 6개)
- 비교 분석: `tools/analyze_3d.py`. 그림: `tools/plot_3d.py`.
  - 결과 CSV: `docs/data/3d_vision/loc_errors.csv`
- C++ 과제용 프레임: `docs/data/3d_vision/frames/` (`tools/export_frames.py`)

## 이번 수치 예 (시뮬레이션)
조건:
- 카메라 z 0.6 m, 깊이 노이즈 0.
- seed 6000~6011, 큐브 3개 → 높이마다 N=36.
- 두 방법은 같은 프레임의 같은 큐브로 쌍 비교했다.
- bootstrap은 10,000회다.
- **이 비교는 인식만 했고, 집기는 하지 않았다.**

| 받침 | 평면 가정 xy 평균 [95% CI] | p95 | point cloud xy 평균 [95% CI] | p95 | 차이(평면 − pc) [95% CI] |
|---|---|---|---|---|---|
| 0 mm | 0.78 mm [0.69, 0.86] | 1.22 | 0.95 mm [0.84, 1.06] | 1.44 | −0.17 mm [−0.30, −0.05] |
| 20 mm | 4.50 mm [3.95, 5.06] | 6.98 | 1.31 mm [1.17, 1.46] | 1.96 | 3.19 mm [2.68, 3.70] |
| 40 mm | 8.57 mm [7.44, 9.70] | 13.74 | 1.47 mm [1.29, 1.65] | 2.31 | 7.10 mm [6.04, 8.17] |

- **탁자 위(받침 0)**: 평면 가정이 0.17 mm 작았다. CI가 0을 포함하지 않는다. 두 방법 모두 1 mm 안팎이다.
- **받침 위**: 평면 가정의 xy 오차가 높이에 따라 커졌다. 3D 오차는 z가 −20/−40 mm로 고정돼 20.6/41.1 mm였다.
  point cloud의 3D 오차는 1.31/1.47 mm였다(z 오차 평균 0.00 mm, 노이즈 0).
- **깊이 노이즈 σ 2 mm** (같은 seed, 받침 0/40, N=36씩)
  - point cloud xy는 1.13 / 0.99 mm였다.
  - z 오차 평균은 +3.77 / +3.47 mm였다. 윗면 높이를 95 백분위수로 잡아 노이즈의 위쪽 꼬리를 고르기 때문이라고 **가설**로 본다. 중앙값으로 바꾸는 것이 다음 시험이다.
- **사후 분석(가설, `halfpx_summary.txt`)**: K의 cx, cy를 반 화소 옮겨 ((W−1)/2, (H−1)/2) 다시 계산했다.
  - point cloud 평균 성분 (ex, ey)는 (0.65, 0.44) → (0.10, −0.05) mm로 줄었다(받침 0).
  - 평면 가정의 xy 평균은 0.78 → 1.22 mm로 커졌다.
  - 화소 중심 규약 차이가 point cloud 치우침의 일부라는 가설과 맞지만, 확인한 것은 아니다. 기본값은 바꾸지 않았다.
- **처리 시간**: `localize_cubes` 한 프레임 중앙값 131 ms(오프라인, N=36). 노드 로그에서는 149~177 ms(Gazebo와 같은 CPU).
- **고친 성능 문제**: RANSAC 마지막 최소제곱을 full SVD(`np.linalg.svd`, U가 N×N)로 해서 점 2.6만 개에서 47 s, 메모리 9 GB였다. 3×3 공분산 고유분해로 바꿔 0.015 s가 됐다.
