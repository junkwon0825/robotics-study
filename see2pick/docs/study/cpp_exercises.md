# C++ 직접 구현 과제: see2pick_cloud_cpp (C1~C5)

Python 기준 구현(`see2pick_perception/pointcloud.py`)과 같은 일을 C++ + Eigen으로 직접 쓴다.
이 문서에는 요구사항, 입력·출력, 시간 복잡도 목표, 참고 문서만 적는다. 풀이와 의사코드는 없다.

- **약속(시그니처·규약)**: `see2pick_cloud_cpp/include/see2pick_cloud_cpp/cloud.hpp`
- **본문을 쓸 곳**: `see2pick_cloud_cpp/src/cloud_core.cpp` (C1~C4), `src/cloud_localizer_node.cpp` (C5). `// TODO(jun)` 표시가 있다.
- **시험**: `see2pick_cloud_cpp/test/test_cloud_core.cpp` (gtest 13개).
  - 합성 데이터 시험과 실제 프레임 시험이 있다. 프레임은 `docs/data/3d_vision/frames/`에 있다.
  - 지금(빈 구현)은 12개가 실패한다. `C3Ransac.TooFewPoints`는 "빈 결과"를 요구하는 경계 시험이라 빈 구현에서도 통과한다.

```bash
cd ~/see2pick_ws && colcon build --packages-select see2pick_cloud_cpp
colcon test --packages-select see2pick_cloud_cpp --event-handlers console_direct+
# 하나만: ./build/see2pick_cloud_cpp/test_cloud_core --gtest_filter='C1*'
#   (직접 실행할 때는 FRAMES_DIR=~/see2pick_ws/src/see2pick/docs/data/3d_vision/frames 를 앞에 붙인다)
```

`scripts/ci.sh`는 이 패키지를 아직 빌드·시험하지 않는다. 다 채운 뒤 ci.sh의 `--packages-select` 두 곳에 `see2pick_cloud_cpp`를 더한다.

## C1 `backproject(depth, K, z_min, z_max)` → `Points`
- **입력**
  - `DepthImage`: width, height, `data[v*width + u]` = 광학 z [m], float. NaN·inf는 측정 없음.
  - `K`: 3×3 (fx, fy, cx, cy).
  - z 범위 [z_min, z_max].
- **출력**: 광학 프레임 점 목록(+z 시선, +x 오른쪽, +y 아래). 순서는 data 인덱스 증가 순이다.
- **요구**
  - 유한하고 범위 안인 화소만 점으로 만든다.
  - 화소 좌표는 정수 그대로 쓴다(반 화소 보정 없음, Python과 같게).
- **시간 복잡도**: O(W·H). 화소마다 상수 시간, 추가 메모리는 출력 크기뿐이다(`reserve` 고려).
- **확인할 시험**: `C1Backproject.*`. 실제 프레임은 점 307,200개이고, 평균이 Python과 1e-6 m 안이어야 한다.

## C2 `voxelDownsample(points, leaf)` → `Points`
- **입력**: 점 목록, 칸 크기 leaf [m].
- **출력**: 비어 있지 않은 칸마다 그 칸 점들의 평균 하나. 순서는 자유다.
- **요구**: 칸 번호는 축마다 floor(좌표/leaf)다. 음수 좌표에 주의한다(정수 변환 truncation과 floor는 다르다).
- **시간 복잡도**: 평균 O(N). 해시 맵 기준이다. 정렬 기반이면 O(N log N)도 허용한다. 모든 쌍 비교는 금지다.
- **생각할 점**: 3개 정수 칸 번호를 해시 키로 만드는 방법. 직접 해시 함수를 쓰거나, 범위를 알면 하나의 64비트 정수로 묶는다.
- **확인할 시험**: `C2Voxel.*`. 실제 프레임 ROI의 칸 수가 Python(27,835)과 0.5% 안이어야 한다.

## C3 `fitPlaneRansac(points, threshold, iters, seed)` → `PlaneResult`
- **출력**
  - `coeffs` (a, b, c, d): (a, b, c)는 단위 법선. 평면은 a x + b y + c z + d = 0이다.
  - `inliers`: 거리 < threshold인 점 인덱스, 오름차순.
- **요구**
  - 같은 seed는 같은 결과를 준다. `std::mt19937` 등 seed를 받는 난수기를 쓴다.
  - 점이 3개 미만이면 0 계수와 빈 inlier를 돌려준다.
  - 세 점이 한 직선 위(외적 ≈ 0)인 표본은 건너뛴다.
- **선택**: 마지막에 inlier 전체로 최소제곱 다시 맞추기. 3×3 공분산의 최소 고유벡터를 쓴다(`Eigen::SelfAdjointEigenSolver`). Python 쪽에서 N×N SVD를 써서 9 GB가 됐던 실수를 피한다.
- **시간 복잡도**: O(iters · N).
- **확인할 시험**: `C3Ransac.*`.
  - 실제 프레임에서 법선이 world z와 1° 안, |d| < 1 mm여야 한다.
  - inlier 수는 Python(25,703)과 2% 안이어야 한다.
- **참고**: 외적은 `#include <Eigen/Geometry>`가 있어야 링크된다(헤더는 `Eigen/Core`만 포함한다).

## C4 `euclideanCluster(points, tolerance, min_size)` → 군집 인덱스 목록
- **출력**: 연결 성분(거리 ≤ tolerance로 이어진 점들)마다 인덱스 목록. min_size 미만은 버린다. 큰 군집부터 정렬한다.
- **요구**: 이웃 탐색은 격자 기반이다. 칸 크기는 tolerance로 하고, 자기 칸과 26개 이웃 칸만 본다. 탐색 방식은 BFS든 union-find든 자유다.
- **시간 복잡도**: 점 밀도가 일정하면 평균 O(N · 이웃 칸 점 수). O(N²) 모든 쌍 비교는 금지다.
- **확인할 시험**: `C4Cluster.*`.
  - 칸 경계를 넘는 사슬이 하나로 이어져야 한다.
  - 실제 프레임에서는 탁자 제거 후 큐브 3개의 윗면 중심이 참값과 3 mm 안이어야 한다.

## C5 `cloud_localizer_cpp` 노드 처리부
- **이미 있는 것**: 파라미터(기본값은 Python과 같다), `/camera_rgbd/depth_image`·`/camera_rgbd/camera_info` 구독, `/cube_estimates_cpp`(Detection3DArray) 발행.
- **채울 것**: `onDepth()` 안에서 32FC1 → `DepthImage`, C1~C4 호출, world 변환(TF), 큐브 중심, 메시지 채우기.
  - 색 구분이 없으므로 처음에는 깊이만으로 "큐브 크기 군집"을 고른다.
  - 그다음 color 구독을 더해(message_filters) 클래스를 붙인다.
- **비교 대상**
  - `/cube_estimates_pc`(Python 노드)와 같은 프레임 결과를 비교한다.
  - `tools/analyze_3d.py`와 같은 오차 표를 만든다.
  - 처리 시간을 Python 중앙값 131 ms(오프라인, 이 노트북 CPU)와 비교한다.
- **시간 복잡도 목표**: 프레임당 O(W·H). 목표 처리 시간은 Python보다 짧게(측정해서 적는다).

## 참고 문서
- Eigen: Quick reference — https://eigen.tuxfamily.org/dox/group__QuickRefPage.html
- Eigen: `SelfAdjointEigenSolver` — https://eigen.tuxfamily.org/dox/classEigen_1_1SelfAdjointEigenSolver.html
- PCL 튜토리얼(개념 참고, PCL은 쓰지 않는다)
  - VoxelGrid — https://pcl.readthedocs.io/projects/tutorials/en/latest/voxel_grid.html
  - RANSAC 평면 — https://pcl.readthedocs.io/projects/tutorials/en/latest/planar_segmentation.html
  - Euclidean cluster — https://pcl.readthedocs.io/projects/tutorials/en/latest/cluster_extraction.html
- RANSAC 원 논문: Fischler & Bolles, "Random Sample Consensus", CACM 1981.
- `sensor_msgs/Image` 32FC1, `sensor_msgs/CameraInfo` K — https://docs.ros.org/en/jazzy/p/sensor_msgs/
- depth_image_proc(같은 역투영의 ROS 구현, 결과 비교용) — https://docs.ros.org/en/jazzy/p/depth_image_proc/
- GoogleTest primer — https://google.github.io/googletest/primer.html
