// MockOmxSystem 시험: ResourceManager로 URDF에서 플러그인을 실제로 로드하고 read/write 주기를 손으로 돌린다.
//  - 플러그인 로드·활성화, 인터페이스 목록
//  - 위치 한계 클리핑
//  - 명령 지연(n 주기)
//  - 1차 지연(시정수)과 엔코더 양자화
//  - 잘못된 관절 정보(속도 명령 인터페이스)는 on_init에서 거부
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include "hardware_interface/resource_manager.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

using hardware_interface::ResourceManager;
using lifecycle_msgs::msg::State;

namespace
{
std::string make_urdf(
  double tau, int delay, double res, const std::string & cmd_if = "position")
{
  return R"(<?xml version="1.0"?>
<robot name="mock_test">
  <link name="world"/><link name="l1"/><link name="l2"/>
  <joint name="joint1" type="revolute"><parent link="world"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="1" velocity="4.8"/></joint>
  <joint name="gripper" type="prismatic"><parent link="l1"/><child link="l2"/>
    <axis xyz="0 1 0"/><limit lower="-0.010" upper="0.019" effort="1" velocity="1"/></joint>
  <ros2_control name="MockOmx" type="system">
    <hardware>
      <plugin>see2pick_hw/MockOmxSystem</plugin>
      <param name="time_constant">)" + std::to_string(tau) + R"(</param>
      <param name="delay_cycles">)" + std::to_string(delay) + R"(</param>
      <param name="encoder_resolution">)" + std::to_string(res) + R"(</param>
    </hardware>
    <joint name="joint1">
      <command_interface name=")" + cmd_if + R"(">
        <param name="min">-1.5</param><param name="max">1.5</param>
      </command_interface>
      <state_interface name="position"><param name="initial_value">0.2</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="gripper">
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
  </ros2_control>
</robot>)";
}

class MockOmxTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  std::unique_ptr<ResourceManager> make_rm(const std::string & urdf)
  {
    node_ = std::make_shared<rclcpp::Node>("mock_omx_test");
    return std::make_unique<ResourceManager>(
      urdf, node_->get_node_clock_interface(), node_->get_node_logging_interface(), true, 100);
  }

  // 제어 주기 한 번: controller_manager와 같은 순서(read → (컨트롤러) → write). dt = 0.01 s.
  void cycle(ResourceManager & rm, int n = 1)
  {
    for (int i = 0; i < n; ++i) {
      t_ += rclcpp::Duration::from_seconds(0.01);
      rm.read(t_, rclcpp::Duration::from_seconds(0.01));
      rm.write(t_, rclcpp::Duration::from_seconds(0.01));
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Time t_{0, 0, RCL_ROS_TIME};
};
}  // namespace

TEST_F(MockOmxTest, PluginLoadsAndActivates)
{
  auto rm = make_rm(make_urdf(0.0, 0, 0.0));
  const auto & st = rm->get_components_status();
  ASSERT_EQ(st.count("MockOmx"), 1u);
  EXPECT_EQ(st.at("MockOmx").state.id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(rm->state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm->state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm->command_interface_exists("gripper/position"));
  auto s = rm->claim_state_interface("joint1/position");
  EXPECT_NEAR(s.get_optional().value(), 0.2, 1e-12);  // initial_value
}

TEST_F(MockOmxTest, ClipsToLimits)
{
  auto rm = make_rm(make_urdf(0.0, 0, 0.0));
  auto c = rm->claim_command_interface("joint1/position");
  auto g = rm->claim_command_interface("gripper/position");
  auto s = rm->claim_state_interface("joint1/position");
  auto sg = rm->claim_state_interface("gripper/position");
  ASSERT_TRUE(c.set_value(5.0));      // command_interface max 1.5
  ASSERT_TRUE(g.set_value(-0.5));     // URDF limit lower -0.010
  cycle(*rm, 2);
  EXPECT_NEAR(s.get_optional().value(), 1.5, 1e-12);
  EXPECT_NEAR(sg.get_optional().value(), -0.010, 1e-12);
}

TEST_F(MockOmxTest, CommandDelayInCycles)
{
  const int n = 3;
  auto rm = make_rm(make_urdf(0.0, n, 0.0));
  auto c = rm->claim_command_interface("joint1/position");
  auto s = rm->claim_state_interface("joint1/position");
  ASSERT_TRUE(c.set_value(1.0));
  // 주기 1의 write에서 받은 명령은 지연 n이면 주기 1+n의 write에서 모터에 들어가고,
  // 그다음 주기(2+n)의 read에서 상태로 보인다. 지연 0이어도 read → write 순서 때문에 1주기는 걸린다.
  for (int k = 1; k <= n + 1; ++k) {
    cycle(*rm);
    EXPECT_NEAR(s.get_optional().value(), 0.2, 1e-12) << "주기 " << k;
  }
  cycle(*rm);
  EXPECT_NEAR(s.get_optional().value(), 1.0, 1e-12) << "주기 " << n + 2;
}

TEST_F(MockOmxTest, FirstOrderLagAndQuantization)
{
  auto rm = make_rm(make_urdf(0.1, 0, 0.0));
  auto c = rm->claim_command_interface("joint1/position");
  auto s = rm->claim_state_interface("joint1/position");
  ASSERT_TRUE(c.set_value(1.2));
  cycle(*rm);      // 이 write에서 명령이 들어간다
  cycle(*rm, 10);  // 0.1 s = 시정수 1개 → 63.2 %
  const double expect = 0.2 + (1.2 - 0.2) * (1.0 - std::exp(-1.0));
  EXPECT_NEAR(s.get_optional().value(), expect, 1e-9);

  auto rm2 = make_rm(make_urdf(0.0, 0, 0.01));
  auto c2 = rm2->claim_command_interface("joint1/position");
  auto s2 = rm2->claim_state_interface("joint1/position");
  ASSERT_TRUE(c2.set_value(0.1234));
  cycle(*rm2, 2);
  EXPECT_NEAR(s2.get_optional().value(), 0.12, 1e-12);
}

TEST_F(MockOmxTest, RejectsVelocityCommandInterface)
{
  auto rm = make_rm(make_urdf(0.0, 0, 0.0, "velocity"));
  // on_init이 ERROR를 내면 ResourceManager는 그 컴포넌트를 등록하지 않는다(상태 목록에도 없음).
  const auto & st = rm->get_components_status();
  if (st.count("MockOmx")) {
    EXPECT_NE(st.at("MockOmx").state.id(), State::PRIMARY_STATE_ACTIVE);
  }
  EXPECT_FALSE(rm->state_interface_exists("joint1/position"));
  EXPECT_FALSE(rm->command_interface_exists("joint1/velocity"));
}
