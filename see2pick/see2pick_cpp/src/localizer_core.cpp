#include "see2pick_cpp/localizer_core.hpp"

#include <cmath>

namespace see2pick_cpp
{

Intrinsics intrinsics_from_k(const double * k)
{
  return Intrinsics{k[0], k[4], k[2], k[5]};
}

Eigen::Vector3d pixel_to_ray(double u, double v, const Intrinsics & in)
{
  Eigen::Vector3d d((u - in.cx) / in.fx, (v - in.cy) / in.fy, 1.0);
  return d.normalized();
}

std::optional<Eigen::Vector3d> ray_plane_z(
  const Eigen::Vector3d & o, const Eigen::Vector3d & d, double plane_z)
{
  if (std::abs(d.z()) < 1e-9) {
    return std::nullopt;
  }
  const double s = (plane_z - o.z()) / d.z();
  if (s <= 0.0) {
    return std::nullopt;
  }
  return Eigen::Vector3d(o + s * d);
}

std::optional<Eigen::Vector3d> pixel_to_plane(
  double u, double v, const Intrinsics & in, const Eigen::Isometry3d & T_world_optical,
  double plane_z)
{
  const Eigen::Vector3d d_opt = pixel_to_ray(u, v, in);
  return ray_plane_z(T_world_optical.translation(), T_world_optical.linear() * d_opt, plane_z);
}

std::map<std::string, Estimate> localize(
  const std::vector<Det2D> & dets, const Intrinsics & in,
  const Eigen::Isometry3d & T_world_optical, double plane_z)
{
  std::map<std::string, const Det2D *> best;
  for (const auto & d : dets) {
    auto it = best.find(d.cls);
    if (it == best.end() || d.score > it->second->score) {
      best[d.cls] = &d;
    }
  }
  std::map<std::string, Estimate> out;
  for (const auto & [cls, d] : best) {
    const double u = (d->x0 + d->x1) / 2.0;
    const double v = (d->y0 + d->y1) / 2.0;
    auto p = pixel_to_plane(u, v, in, T_world_optical, plane_z);
    if (p) {
      out[cls] = Estimate{d->score, *p, u, v};
    }
  }
  return out;
}

}  // namespace see2pick_cpp
