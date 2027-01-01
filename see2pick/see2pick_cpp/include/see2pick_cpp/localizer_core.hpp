// see2pick_cpp: localizer 계산 부분(ROS 의존 없음, gtest 대상).
// Python see2pick_perception/geometry.py + localizer.localize()와 같은 계산을 한다.
//   박스 중심 (u, v) → K로 광학 프레임 광선 → T_world_optical로 world 광선 → 평면 z = plane_z 교점.
// 규약: ROS optical(+z 시선, +x 오른쪽, +y 아래), T_a_b는 b의 점을 a로 옮긴다.
#ifndef SEE2PICK_CPP__LOCALIZER_CORE_HPP_
#define SEE2PICK_CPP__LOCALIZER_CORE_HPP_

#include <Eigen/Geometry>

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace see2pick_cpp
{

struct Intrinsics
{
  double fx{0}, fy{0}, cx{0}, cy{0};
};

struct Det2D
{
  std::string cls;
  double score{0};
  double x0{0}, y0{0}, x1{0}, y1{0};
};

struct Estimate
{
  double score{0};
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  double u{0}, v{0};
};

// CameraInfo.k(행 우선 9개) → fx, fy, cx, cy
Intrinsics intrinsics_from_k(const double * k);

// 픽셀 → 광학 프레임 단위 방향벡터
Eigen::Vector3d pixel_to_ray(double u, double v, const Intrinsics & in);

// 광선 o + s·d 와 평면 z = plane_z 교점. 평행(|d.z| < 1e-9)이거나 s <= 0이면 없음.
std::optional<Eigen::Vector3d> ray_plane_z(
  const Eigen::Vector3d & o, const Eigen::Vector3d & d, double plane_z);

// 픽셀 → world 평면 교점
std::optional<Eigen::Vector3d> pixel_to_plane(
  double u, double v, const Intrinsics & in, const Eigen::Isometry3d & T_world_optical,
  double plane_z);

// 클래스마다 점수 최고 박스 하나(같은 점수면 먼저 온 것). 평면과 만나지 않으면 뺀다.
// 결과는 class 이름 순서(std::map) — Python의 sorted(est.items())와 같은 순서다.
std::map<std::string, Estimate> localize(
  const std::vector<Det2D> & dets, const Intrinsics & in,
  const Eigen::Isometry3d & T_world_optical, double plane_z);

}  // namespace see2pick_cpp

#endif  // SEE2PICK_CPP__LOCALIZER_CORE_HPP_
