// see2pick_cloud_cpp 과제 C1~C4 본문. 약속은 include/see2pick_cloud_cpp/cloud.hpp.
// 지금은 빈 구현이다: 컴파일은 되고 test_cloud_core는 실패한다.
#include "see2pick_cloud_cpp/cloud.hpp"

namespace see2pick_cloud
{

Points backproject(const DepthImage & depth, const Eigen::Matrix3d & K, double z_min, double z_max)
{
  // TODO(jun): C1
  (void)depth;
  (void)K;
  (void)z_min;
  (void)z_max;
  return {};
}

Points voxelDownsample(const Points & points, double leaf)
{
  // TODO(jun): C2
  (void)points;
  (void)leaf;
  return {};
}

PlaneResult fitPlaneRansac(
  const Points & points, double threshold, int iters, std::uint32_t seed)
{
  // TODO(jun): C3
  (void)points;
  (void)threshold;
  (void)iters;
  (void)seed;
  return {};
}

std::vector<std::vector<std::size_t>> euclideanCluster(
  const Points & points, double tolerance, std::size_t min_size)
{
  // TODO(jun): C4
  (void)points;
  (void)tolerance;
  (void)min_size;
  return {};
}

}  // namespace see2pick_cloud
