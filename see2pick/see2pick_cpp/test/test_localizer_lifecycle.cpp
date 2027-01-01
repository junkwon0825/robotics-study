// LocalizerNode lifecycle 시험: 전이 결과 state, 그리고 active일 때만 /cube_estimates가 나오는지.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "see2pick_cpp/localizer_node.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"

using lifecycle_msgs::msg::State;
using namespace std::chrono_literals;

class LifecycleTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<see2pick_cpp::LocalizerNode>();
    helper_ = std::make_shared<rclcpp::Node>("lifecycle_test_helper");
    exec_.add_node(node_->get_node_base_interface());
    exec_.add_node(helper_);
    tf_bc_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "world";
    t.child_frame_id = "camera_optical_frame";
    tf2::Quaternion q;
    q.setRPY(M_PI, 0.0, -M_PI / 2);  // 아래를 보는 카메라(정확한 값은 이 시험에 중요하지 않음)
    t.transform.translation.z = 0.6;
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    tf_bc_->sendTransform(t);
    pub_info_ = helper_->create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", 10);
    pub_det_ = helper_->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", 10);
    sub_ = helper_->create_subscription<vision_msgs::msg::Detection3DArray>(
      "/cube_estimates", 10,
      [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr) {++received_;});
  }

  // camera_info와 검출 하나를 보내고 timeout 동안 실행기를 돌린다.
  void feed(std::chrono::milliseconds timeout = 1500ms)
  {
    sensor_msgs::msg::CameraInfo info;
    info.k = {500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0};
    vision_msgs::msg::Detection2DArray det;
    det.header.frame_id = "camera_optical_frame";
    vision_msgs::msg::Detection2D d;
    d.bbox.center.position.x = 320.0;
    d.bbox.center.position.y = 240.0;
    d.bbox.size_x = d.bbox.size_y = 20.0;
    vision_msgs::msg::ObjectHypothesisWithPose h;
    h.hypothesis.class_id = "red_cube";
    h.hypothesis.score = 1.0;
    d.results.push_back(h);
    det.detections.push_back(d);
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      pub_info_->publish(info);
      pub_det_->publish(det);
      exec_.spin_some(50ms);
      std::this_thread::sleep_for(20ms);
    }
  }

  std::shared_ptr<see2pick_cpp::LocalizerNode> node_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_bc_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_info_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_det_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
  int received_{0};
};

TEST_F(LifecycleTest, TransitionsAndOutputOnlyWhenActive)
{
  EXPECT_EQ(node_->get_current_state().id(), State::PRIMARY_STATE_UNCONFIGURED);
  feed(500ms);
  EXPECT_EQ(received_, 0) << "unconfigured에서는 출력이 없어야 한다";

  EXPECT_EQ(node_->configure().id(), State::PRIMARY_STATE_INACTIVE);
  feed(800ms);
  EXPECT_EQ(received_, 0) << "inactive에서는 /detections를 구독하지 않는다";

  EXPECT_EQ(node_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  feed();
  EXPECT_GT(received_, 0) << "active에서는 /cube_estimates가 나와야 한다";
  EXPECT_GT(node_->processed(), 0u);

  EXPECT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  exec_.spin_some(100ms);
  const int before = received_;
  feed(800ms);
  EXPECT_EQ(received_, before) << "deactivate 뒤에는 출력이 멈춰야 한다";

  EXPECT_EQ(node_->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  // 다시 configure → activate 하면 다시 동작한다(cleanup이 자원을 제대로 풀고 다시 만드는지)
  EXPECT_EQ(node_->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  feed();
  EXPECT_GT(received_, before);
  EXPECT_EQ(node_->shutdown().id(), State::PRIMARY_STATE_FINALIZED);
}
