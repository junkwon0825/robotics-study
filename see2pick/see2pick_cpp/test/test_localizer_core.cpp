// localizer 계산 동등성: Python localizer.localize()가 녹화 bag 입력에서 낸 결과(golden)와 C++ 결과 비교.
// golden_py.csv 한 행 = 검출 하나:
//   msg,cls,score,x0,y0,x1,y1,fx,fy,cx,cy,tx,ty,tz,qx,qy,qz,qw,plane_z,py_ok,py_x,py_y,py_z
//   (msg가 같은 행들이 한 Detection2DArray. py_ok=1이면 Python이 그 클래스의 추정을 냈다.)
// 허용 오차 1e-6 m(1 µm): 두 구현 모두 double이라 반올림 차이만 남는다(측정값은 docs/learn/ros2_depth.md).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "see2pick_cpp/localizer_core.hpp"

using see2pick_cpp::Det2D;

namespace
{
constexpr double kTol = 1e-6;

struct Row
{
  int msg;
  Det2D det;
  double k[4], t[3], q[4], plane_z;
  int py_ok;
  double py[3];
};

std::vector<Row> load(const std::string & path)
{
  std::ifstream f(path);
  std::vector<Row> rows;
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string c;
    std::vector<std::string> v;
    while (std::getline(ss, c, ',')) {
      v.push_back(c);
    }
    if (v.size() != 23) {
      continue;
    }
    Row r;
    r.msg = std::stoi(v[0]);
    r.det = Det2D{v[1], std::stod(v[2]), std::stod(v[3]), std::stod(v[4]), std::stod(v[5]),
      std::stod(v[6])};
    for (int i = 0; i < 4; ++i) {r.k[i] = std::stod(v[7 + i]);}
    for (int i = 0; i < 3; ++i) {r.t[i] = std::stod(v[11 + i]);}
    for (int i = 0; i < 4; ++i) {r.q[i] = std::stod(v[14 + i]);}
    r.plane_z = std::stod(v[18]);
    r.py_ok = std::stoi(v[19]);
    for (int i = 0; i < 3; ++i) {r.py[i] = std::stod(v[20 + i]);}
    rows.push_back(r);
  }
  return rows;
}
}  // namespace

TEST(LocalizerCore, RayPlaneBasics)
{
  // 원점에서 아래로 보는 광선은 z=0.015 평면과 (0,0,0.015)에서 만난다
  auto p = see2pick_cpp::ray_plane_z({0, 0, 0.6}, {0, 0, -1}, 0.015);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->z(), 0.015, 1e-12);
  EXPECT_FALSE(see2pick_cpp::ray_plane_z({0, 0, 0.6}, {1, 0, 0}, 0.015).has_value());  // 평행
  EXPECT_FALSE(see2pick_cpp::ray_plane_z({0, 0, 0.6}, {0, 0, 1}, 0.015).has_value());   // 뒤쪽
}

TEST(LocalizerCore, BestScorePerClass)
{
  see2pick_cpp::Intrinsics in{500, 500, 320, 240};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0, 0, 0.6);
  T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
  std::vector<Det2D> d = {{"red_cube", 0.5, 300, 220, 320, 240}, {"red_cube", 0.9, 330, 250, 350, 270}};
  auto est = see2pick_cpp::localize(d, in, T, 0.015);
  ASSERT_EQ(est.size(), 1u);
  EXPECT_DOUBLE_EQ(est.at("red_cube").score, 0.9);
  EXPECT_DOUBLE_EQ(est.at("red_cube").u, 340.0);
}

TEST(LocalizerCore, MatchesPythonGolden)
{
  const char * path = std::getenv("GOLDEN_CSV");
  ASSERT_NE(path, nullptr);
  const auto rows = load(path);
  ASSERT_GT(rows.size(), 100u) << path;
  std::map<int, std::vector<const Row *>> by_msg;
  for (const auto & r : rows) {by_msg[r.msg].push_back(&r);}
  double max_err = 0.0, sum_err = 0.0;
  int n = 0, mismatch_presence = 0;
  for (const auto & [m, rs] : by_msg) {
    std::vector<Det2D> dets;
    for (auto * r : rs) {dets.push_back(r->det);}
    const Row & r0 = *rs.front();
    see2pick_cpp::Intrinsics in{r0.k[0], r0.k[1], r0.k[2], r0.k[3]};
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(r0.q[3], r0.q[0], r0.q[1], r0.q[2]).normalized()
      .toRotationMatrix();
    T.translation() = Eigen::Vector3d(r0.t[0], r0.t[1], r0.t[2]);
    const auto est = see2pick_cpp::localize(dets, in, T, r0.plane_z);
    std::map<std::string, const Row *> py;
    for (auto * r : rs) {
      if (r->py_ok) {py[r->det.cls] = r;}
    }
    if (py.size() != est.size()) {++mismatch_presence;}
    for (const auto & [cls, e] : est) {
      auto it = py.find(cls);
      if (it == py.end()) {continue;}
      const double err = (e.p - Eigen::Vector3d(it->second->py[0], it->second->py[1],
        it->second->py[2])).norm();
      max_err = std::max(max_err, err);
      sum_err += err;
      ++n;
    }
  }
  ASSERT_GT(n, 0);
  RecordProperty("max_err_m", std::to_string(max_err));
  RecordProperty("n", n);
  std::printf("golden: messages %zu, estimates %d, max %.3e m, mean %.3e m\n", by_msg.size(), n,
    max_err, sum_err / n);
  EXPECT_EQ(mismatch_presence, 0);
  EXPECT_LT(max_err, kTol);
}
