// 과제 C1~C4 시험. 구현 전(빈 함수)에는 실패하는 것이 정상이다.
//
// 1) 합성 데이터: 참값을 손으로 아는 작은 입력.
// 2) 실제 프레임: docs/data/3d_vision/frames (Gazebo rgbd_camera, 시뮬레이션) +
//    Python 기준 구현(see2pick_perception/pointcloud.py)의 중간 결과(ref_*).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include "see2pick_cloud_cpp/cloud.hpp"

using see2pick_cloud::DepthImage;
using see2pick_cloud::Point;
using see2pick_cloud::Points;

namespace
{

Eigen::Matrix3d makeK(double fx, double fy, double cx, double cy)
{
  Eigen::Matrix3d K;
  K << fx, 0, cx, 0, fy, cy, 0, 0, 1;
  return K;
}

// ---------------- 실제 프레임 읽기 (시험 보조, 과제 아님) ----------------
struct Frame
{
  DepthImage depth;
  Eigen::Matrix3d K;
  Eigen::Matrix4d T_wo;
  std::map<std::string, std::vector<double>> meta;
};

bool loadFrame(const std::string & name, Frame & f)
{
  const char * dir = std::getenv("FRAMES_DIR");
  if (!dir) {
    return false;
  }
  std::ifstream mt(std::string(dir) + "/" + name + "_meta.txt");
  if (!mt) {
    return false;
  }
  std::string line;
  while (std::getline(mt, line)) {
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    std::vector<double> v;
    double x;
    while (ss >> x) {
      v.push_back(x);
    }
    f.meta[key] = v;
  }
  f.depth.width = static_cast<int>(f.meta["width"][0]);
  f.depth.height = static_cast<int>(f.meta["height"][0]);
  f.depth.data.resize(static_cast<std::size_t>(f.depth.width) * f.depth.height);
  std::ifstream df(std::string(dir) + "/" + name + "_depth.f32", std::ios::binary);
  df.read(reinterpret_cast<char *>(f.depth.data.data()),
    static_cast<std::streamsize>(f.depth.data.size() * sizeof(float)));
  if (!df) {
    return false;
  }
  const auto & k = f.meta["K"];
  for (int i = 0; i < 9; ++i) {
    f.K(i / 3, i % 3) = k[i];
  }
  const auto & t = f.meta["T_wo"];
  for (int i = 0; i < 16; ++i) {
    f.T_wo(i / 4, i % 4) = t[i];
  }
  return true;
}

Points toWorldRoi(const Points & opt, const Frame & f)
{
  const auto & lo = f.meta.at("ref_roi_lo");
  const auto & hi = f.meta.at("ref_roi_hi");
  Points out;
  for (const auto & p : opt) {
    Point w = f.T_wo.topLeftCorner<3, 3>() * p + f.T_wo.topRightCorner<3, 1>();
    bool in = true;
    for (int a = 0; a < 3; ++a) {
      in = in && w[a] >= lo[a] && w[a] <= hi[a];
    }
    if (in) {
      out.push_back(w);
    }
  }
  return out;
}

}  // namespace

// =====================================================================
// C1 backproject
// =====================================================================
TEST(C1Backproject, FlatDepthKnownPoints)
{
  // 4×3 영상, 모두 z = 2 m. fx = fy = 100, cx = 1, cy = 1.
  DepthImage d;
  d.width = 4;
  d.height = 3;
  d.data.assign(12, 2.0f);
  auto pts = see2pick_cloud::backproject(d, makeK(100, 100, 1, 1), 0.1, 5.0);
  ASSERT_EQ(pts.size(), 12u);
  // 화소 (u=3, v=0) = 인덱스 3: x = (3-1)*2/100 = 0.04, y = (0-1)*2/100 = -0.02
  EXPECT_NEAR(pts[3].x(), 0.04, 1e-12);
  EXPECT_NEAR(pts[3].y(), -0.02, 1e-12);
  EXPECT_NEAR(pts[3].z(), 2.0, 1e-12);
  // 화소 (u=1, v=1) = 인덱스 5: 주점이므로 x = y = 0
  EXPECT_NEAR(pts[5].x(), 0.0, 1e-12);
  EXPECT_NEAR(pts[5].y(), 0.0, 1e-12);
}

TEST(C1Backproject, SkipsInvalidAndOutOfRange)
{
  DepthImage d;
  d.width = 3;
  d.height = 1;
  d.data = {std::numeric_limits<float>::quiet_NaN(), 0.05f, 1.0f};
  auto pts = see2pick_cloud::backproject(d, makeK(10, 10, 1, 0), 0.1, 2.0);
  ASSERT_EQ(pts.size(), 1u);  // NaN과 z_min 미만은 빠진다
  EXPECT_NEAR(pts[0].x(), 0.1, 1e-12);  // u = 2: (2-1)*1/10
}

TEST(C1Backproject, RealFrameMatchesPython)
{
  Frame f;
  ASSERT_TRUE(loadFrame("seed6000_ped0", f)) << "FRAMES_DIR 프레임 없음";
  auto pts = see2pick_cloud::backproject(f.depth, f.K, f.meta["ref_z_min"][0],
      f.meta["ref_z_max"][0]);
  ASSERT_EQ(pts.size(), static_cast<std::size_t>(f.meta["ref_n_backproj"][0]));
  Point mean = Point::Zero();
  for (const auto & p : pts) {
    mean += p;
  }
  mean /= static_cast<double>(pts.size());
  for (int a = 0; a < 3; ++a) {
    EXPECT_NEAR(mean[a], f.meta["ref_backproj_mean"][a], 1e-6);
  }
}

// =====================================================================
// C2 voxelDownsample
// =====================================================================
TEST(C2Voxel, AveragesPerCell)
{
  // leaf 1: 칸 (0,0,0)에 두 점, 칸 (-1,0,0)에 한 점(음수 floor 확인)
  Points in = {Point(0.2, 0.2, 0.2), Point(0.4, 0.6, 0.8), Point(-0.5, 0.5, 0.5)};
  auto out = see2pick_cloud::voxelDownsample(in, 1.0);
  ASSERT_EQ(out.size(), 2u);
  std::sort(out.begin(), out.end(), [](const Point & a, const Point & b) {return a.x() < b.x();});
  EXPECT_NEAR(out[0].x(), -0.5, 1e-12);
  EXPECT_NEAR(out[1].x(), 0.3, 1e-12);
  EXPECT_NEAR(out[1].y(), 0.4, 1e-12);
  EXPECT_NEAR(out[1].z(), 0.5, 1e-12);
}

TEST(C2Voxel, GridOfPointsOnePerCell)
{
  // 10×10×10 점(간격 1 cm), leaf 2 cm → 5×5×5 = 125칸
  Points in;
  for (int i = 0; i < 10; ++i) {
    for (int j = 0; j < 10; ++j) {
      for (int k = 0; k < 10; ++k) {
        in.emplace_back(0.005 + 0.01 * i, 0.005 + 0.01 * j, 0.005 + 0.01 * k);
      }
    }
  }
  EXPECT_EQ(see2pick_cloud::voxelDownsample(in, 0.02).size(), 125u);
}

TEST(C2Voxel, RealFrameCountMatchesPython)
{
  Frame f;
  ASSERT_TRUE(loadFrame("seed6000_ped0", f));
  auto roi = toWorldRoi(see2pick_cloud::backproject(f.depth, f.K, 0.1, 2.0), f);
  ASSERT_EQ(roi.size(), static_cast<std::size_t>(f.meta["ref_n_roi"][0]));
  auto vox = see2pick_cloud::voxelDownsample(roi, f.meta["ref_leaf"][0]);
  // 칸 경계 부동소수 차이로 몇 칸 달라질 수 있어 0.5% 허용
  EXPECT_NEAR(static_cast<double>(vox.size()), f.meta["ref_n_voxel"][0],
    0.005 * f.meta["ref_n_voxel"][0]);
}

// =====================================================================
// C3 fitPlaneRansac
// =====================================================================
TEST(C3Ransac, PlaneWithOutliers)
{
  // z = 0.02 평면 위 400점 + 평면 위로 떨어진 100점
  Points in;
  for (int i = 0; i < 20; ++i) {
    for (int j = 0; j < 20; ++j) {
      in.emplace_back(0.01 * i, 0.01 * j, 0.02);
    }
  }
  for (int i = 0; i < 100; ++i) {
    in.emplace_back(0.003 * i, 0.1, 0.05 + 0.001 * (i % 7));
  }
  auto r = see2pick_cloud::fitPlaneRansac(in, 0.002, 200, 1);
  ASSERT_EQ(r.inliers.size(), 400u);
  EXPECT_NEAR(r.coeffs.head<3>().norm(), 1.0, 1e-9);
  EXPECT_NEAR(std::abs(r.coeffs[2]), 1.0, 1e-6);
  // 평면 위 점 (0, 0, 0.02)을 넣으면 0
  EXPECT_NEAR(r.coeffs[2] * 0.02 + r.coeffs[3], 0.0, 1e-6);
  EXPECT_TRUE(std::is_sorted(r.inliers.begin(), r.inliers.end()));
  EXPECT_EQ(r.inliers.back(), 399u);
}

TEST(C3Ransac, DeterministicForSeed)
{
  Points in;
  for (int i = 0; i < 300; ++i) {
    in.emplace_back(std::sin(i) * 0.1, std::cos(i * 1.3) * 0.1, 0.001 * (i % 3));
  }
  auto a = see2pick_cloud::fitPlaneRansac(in, 0.0015, 50, 7);
  auto b = see2pick_cloud::fitPlaneRansac(in, 0.0015, 50, 7);
  ASSERT_FALSE(a.inliers.empty());
  EXPECT_EQ(a.inliers, b.inliers);
  EXPECT_TRUE(a.coeffs.isApprox(b.coeffs));
}

TEST(C3Ransac, TooFewPoints)
{
  auto r = see2pick_cloud::fitPlaneRansac({Point(0, 0, 0), Point(1, 0, 0)}, 0.01, 10, 0);
  EXPECT_TRUE(r.inliers.empty());
  EXPECT_TRUE(r.coeffs.isZero());
}

TEST(C3Ransac, RealFrameTablePlane)
{
  Frame f;
  ASSERT_TRUE(loadFrame("seed6000_ped0", f));
  auto vox = see2pick_cloud::voxelDownsample(
    toWorldRoi(see2pick_cloud::backproject(f.depth, f.K, 0.1, 2.0), f), f.meta["ref_leaf"][0]);
  auto r = see2pick_cloud::fitPlaneRansac(vox, f.meta["ref_plane_thresh"][0], 100, 0);
  ASSERT_FALSE(r.inliers.empty());
  // 탁자 = world z = 0 평면: 법선 ±z, 원점 거리 1 mm 이내
  EXPECT_GT(std::abs(r.coeffs[2]), std::cos(1.0 * M_PI / 180.0));
  EXPECT_NEAR(std::abs(r.coeffs[3]), 0.0, 0.001);
  EXPECT_NEAR(static_cast<double>(r.inliers.size()), f.meta["ref_n_plane"][0],
    0.02 * f.meta["ref_n_plane"][0]);
}

// =====================================================================
// C4 euclideanCluster
// =====================================================================
TEST(C4Cluster, TwoBlobsAndNoise)
{
  // 덩어리 A: 5×5×5 (간격 5 mm) 125점, 덩어리 B: 3×3×3 27점(10 cm 떨어짐), 외톨이 1점
  Points in;
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) {
      for (int k = 0; k < 5; ++k) {
        in.emplace_back(0.005 * i, 0.005 * j, 0.005 * k);
      }
    }
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        in.emplace_back(0.1 + 0.005 * i, 0.005 * j, 0.005 * k);
      }
    }
  }
  in.emplace_back(0.5, 0.5, 0.5);
  auto cl = see2pick_cloud::euclideanCluster(in, 0.006, 2);
  ASSERT_EQ(cl.size(), 2u);
  EXPECT_EQ(cl[0].size(), 125u);  // 큰 군집이 먼저
  EXPECT_EQ(cl[1].size(), 27u);
  std::vector<std::size_t> b = cl[1];
  std::sort(b.begin(), b.end());
  EXPECT_EQ(b.front(), 125u);
  EXPECT_EQ(b.back(), 151u);
}

TEST(C4Cluster, ChainConnectsAcrossCells)
{
  // 간격 0.9 tol인 사슬 50점은 하나의 군집(칸 경계를 넘어 이어져야 한다)
  Points in;
  for (int i = 0; i < 50; ++i) {
    in.emplace_back(0.009 * i, 0.0, 0.0);
  }
  auto cl = see2pick_cloud::euclideanCluster(in, 0.01, 1);
  ASSERT_EQ(cl.size(), 1u);
  EXPECT_EQ(cl[0].size(), 50u);
}

TEST(C4Cluster, RealFrameFindsCubes)
{
  // 탁자 제거 후 군집 중 큐브 참값 xy 3 mm 안에 윗면 중심이 있는 군집이 큐브마다 있어야 한다
  Frame f;
  ASSERT_TRUE(loadFrame("seed6000_ped0", f));
  auto vox = see2pick_cloud::voxelDownsample(
    toWorldRoi(see2pick_cloud::backproject(f.depth, f.K, 0.1, 2.0), f), f.meta["ref_leaf"][0]);
  auto plane = see2pick_cloud::fitPlaneRansac(vox, f.meta["ref_plane_thresh"][0], 100, 0);
  std::vector<bool> is_plane(vox.size(), false);
  for (auto i : plane.inliers) {
    is_plane[i] = true;
  }
  Points rest;
  for (std::size_t i = 0; i < vox.size(); ++i) {
    if (!is_plane[i]) {
      rest.push_back(vox[i]);
    }
  }
  auto cl = see2pick_cloud::euclideanCluster(rest, 0.008, 5);
  ASSERT_GE(cl.size(), 3u);
  for (const char * cube : {"truth_red_cube", "truth_green_cube", "truth_blue_cube"}) {
    const auto & t = f.meta[cube];
    bool found = false;
    for (const auto & c : cl) {
      double zmax = -1e9;
      for (auto i : c) {
        zmax = std::max(zmax, rest[i].z());
      }
      Eigen::Vector2d xy = Eigen::Vector2d::Zero();
      int n = 0;
      for (auto i : c) {
        if (rest[i].z() >= zmax - 0.004) {
          xy += rest[i].head<2>();
          ++n;
        }
      }
      xy /= n;
      found = found || (xy - Eigen::Vector2d(t[0], t[1])).norm() < 0.003;
    }
    EXPECT_TRUE(found) << cube;
  }
}
