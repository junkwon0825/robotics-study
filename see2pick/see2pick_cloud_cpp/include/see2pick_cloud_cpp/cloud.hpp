// see2pick_cloud_cpp: 점군 처리 과제 C1~C4 (Eigen만 사용, ROS 없음).
//
// 이 헤더는 함수의 약속(입력·출력·규약)만 정한다. 본문은 src/cloud_core.cpp에 직접 쓴다.
// 같은 일을 하는 Python 기준 구현: see2pick_perception/see2pick_perception/pointcloud.py
// 과제 설명: docs/study/cpp_exercises.md
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace see2pick_cloud
{

using Point = Eigen::Vector3d;
using Points = std::vector<Point>;

// 깊이 영상: 행 우선(row-major), data[v * width + u] = 광학 z [m] (32FC1과 같은 배치).
// NaN·inf는 "측정 없음".
struct DepthImage
{
  int width = 0;
  int height = 0;
  std::vector<float> data;
};

// C1. 깊이 영상 → 광학 프레임 점 목록.
//   K: 3x3 카메라 행렬 [fx 0 cx; 0 fy cy; 0 0 1]. 화소 (u, v)는 정수 좌표 그대로 쓴다.
//   z_min <= z <= z_max 이고 유한한 화소만 점이 된다.
//   점 순서: 화소 순서(v 바깥, u 안쪽 = data 인덱스 증가 순).
//   광학 프레임 규약: +z 시선, +x 오른쪽(u 증가), +y 아래(v 증가).
Points backproject(const DepthImage & depth, const Eigen::Matrix3d & K, double z_min, double z_max);

// C2. voxel 격자 다운샘플: 한 변 leaf인 정육면체 칸마다 그 칸에 든 점들의 평균 하나.
//   칸 번호 = floor(좌표 / leaf) (음수 좌표도 floor). 빈 칸은 출력하지 않는다.
//   출력 순서는 자유(시험은 순서에 의존하지 않는다).
Points voxelDownsample(const Points & points, double leaf);

// C3 결과: 평면 a x + b y + c z + d = 0, (a, b, c)는 단위 벡터. inliers는 오름차순 인덱스.
struct PlaneResult
{
  Eigen::Vector4d coeffs = Eigen::Vector4d::Zero();
  std::vector<std::size_t> inliers;
};

// C3. RANSAC 평면 맞춤.
//   threshold: 점-평면 거리 상한 [m]. iters: 시도 횟수. seed: 같은 seed면 같은 결과(결정적).
//   점이 3개 미만이면 coeffs 0, inliers 비움.
PlaneResult fitPlaneRansac(
  const Points & points, double threshold, int iters, std::uint32_t seed);

// C4. 유클리드 군집: 두 점 거리 <= tolerance면 같은 군집(연결 성분).
//   이웃 탐색은 격자(칸 크기 tolerance) 기반으로 한다(모든 쌍 O(N^2) 비교 금지).
//   크기가 min_size 미만인 군집은 버린다. 반환: 군집마다 점 인덱스 목록, 큰 군집부터.
std::vector<std::vector<std::size_t>> euclideanCluster(
  const Points & points, double tolerance, std::size_t min_size);

}  // namespace see2pick_cloud
