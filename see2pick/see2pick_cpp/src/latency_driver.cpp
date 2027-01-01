// see2pick_cpp::LatencyDriver — localizer 처리 지연 측정기(측정 전용, 데모에는 쓰지 않음).
// 같은 입력을 Python·C++ localizer에 주고, /detections 발행 → /cube_estimates 수신까지의
// 왕복 시간을 steady_clock(monotonic)으로 잰다. 직렬화·DDS·실행기·localizer 계산이 모두 들어간다.
//   - /tf_static: world → camera_optical_frame (see2pick 기본 카메라 자세와 같은 값)
//   - /camera/camera_info: 1 Hz (기본 카메라 640×480, hfov 60°)
//   - /detections: rate_hz로 큐브 3개 박스. header.stamp = (seq, 0)으로 두어 응답을 seq로 짝짓는다.
//   - 한 번에 하나씩: 응답을 받거나 timeout_ms가 지나야 다음을 보낸다(대기열 지연이 섞이지 않게).
// warmup개를 버리고 n개를 모으면 out_csv에 쓰고 중앙값·p95를 로그로 남긴 뒤 rclcpp::shutdown().
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace see2pick_cpp
{

class LatencyDriver : public rclcpp::Node
{
public:
  explicit LatencyDriver(const rclcpp::NodeOptions & options)
  : rclcpp::Node("latency_driver", options)
  {
    n_ = declare_parameter("n", 1000);
    warmup_ = declare_parameter("warmup", 50);
    rate_hz_ = declare_parameter("rate_hz", 50.0);
    timeout_ms_ = declare_parameter("timeout_ms", 500.0);
    out_csv_ = declare_parameter("out_csv", std::string(""));
    label_ = declare_parameter("label", std::string(""));
    intra_ = options.use_intra_process_comms();

    tf_bc_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "world";
    t.child_frame_id = "camera_optical_frame";
    t.header.stamp = now();
    tf2::Quaternion q_link, q_opt;
    q_link.setRPY(0.0, M_PI / 2, 0.0);       // camera_link: +x 시선을 아래로
    q_opt.setRPY(-M_PI / 2, 0.0, -M_PI / 2);  // camera_link → optical
    const tf2::Quaternion q = q_link * q_opt;
    t.transform.translation.x = 0.20;
    t.transform.translation.z = 0.60;
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    tf_bc_->sendTransform(t);

    pub_info_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", 10);
    pub_det_ = create_publisher<vision_msgs::msg::Detection2DArray>("/detections", 10);
    sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/cube_estimates", 10,
      [this](vision_msgs::msg::Detection3DArray::UniquePtr m) {on_est(std::move(m));});
    info_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish_info();});
    tick_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz_), [this]() {on_tick();});
    publish_info();
    RCLCPP_INFO(
      get_logger(), "label=%s n=%ld warmup=%ld rate=%.0f Hz intra-process %s", label_.c_str(),
      n_, warmup_, rate_hz_, intra_ ? "on" : "off");
  }

private:
  void publish_info()
  {
    auto m = std::make_unique<sensor_msgs::msg::CameraInfo>();
    m->header.frame_id = "camera_optical_frame";
    m->width = 640;
    m->height = 480;
    const double fx = 640.0 / (2.0 * std::tan(1.0472 / 2.0));
    m->k = {fx, 0.0, 320.0, 0.0, fx, 240.0, 0.0, 0.0, 1.0};
    pub_info_->publish(std::move(m));
  }

  void on_tick()
  {
    const auto now_t = std::chrono::steady_clock::now();
    if (waiting_) {
      if (std::chrono::duration<double, std::milli>(now_t - t_send_).count() < timeout_ms_) {
        return;
      }
      ++timeouts_;
      waiting_ = false;
    }
    auto m = std::make_unique<vision_msgs::msg::Detection2DArray>();
    ++seq_;
    m->header.stamp.sec = static_cast<int32_t>(seq_);
    m->header.stamp.nanosec = 0;
    m->header.frame_id = "camera_optical_frame";
    const char * cls[3] = {"red_cube", "green_cube", "blue_cube"};
    for (int i = 0; i < 3; ++i) {
      vision_msgs::msg::Detection2D d;
      d.header = m->header;
      d.bbox.center.position.x = 250.0 + 70.0 * i + 0.01 * static_cast<double>(seq_ % 100);
      d.bbox.center.position.y = 200.0 + 30.0 * i;
      d.bbox.size_x = 30.0;
      d.bbox.size_y = 30.0;
      vision_msgs::msg::ObjectHypothesisWithPose h;
      h.hypothesis.class_id = cls[i];
      h.hypothesis.score = 0.9;
      d.results.push_back(h);
      m->detections.push_back(d);
    }
    waiting_ = true;
    t_send_ = std::chrono::steady_clock::now();
    pub_det_->publish(std::move(m));
  }

  void on_est(vision_msgs::msg::Detection3DArray::UniquePtr m)
  {
    const auto t_recv = std::chrono::steady_clock::now();
    if (!waiting_ || static_cast<int64_t>(m->header.stamp.sec) != seq_) {
      return;  // 지난 응답(timeout 뒤 도착)
    }
    waiting_ = false;
    if (m->detections.size() != 3) {
      ++bad_;
    }
    ++got_;
    if (got_ <= warmup_) {
      return;
    }
    rtt_us_.push_back(std::chrono::duration<double, std::micro>(t_recv - t_send_).count());
    if (static_cast<int64_t>(rtt_us_.size()) >= n_) {
      finish();
    }
  }

  void finish()
  {
    tick_->cancel();
    std::vector<double> v = rtt_us_;
    std::sort(v.begin(), v.end());
    auto q = [&](double p) {return v[static_cast<size_t>(p * (v.size() - 1) + 0.5)];};
    RCLCPP_INFO(
      get_logger(),
      "RESULT label=%s intra=%d N=%zu median_us=%.1f p95_us=%.1f min_us=%.1f max_us=%.1f "
      "timeouts=%ld bad=%ld", label_.c_str(), intra_ ? 1 : 0, v.size(), q(0.5), q(0.95), v.front(),
      v.back(), timeouts_, bad_);
    if (!out_csv_.empty()) {
      std::ofstream f(out_csv_);
      f << "label,intra,i,rtt_us\n";
      for (size_t i = 0; i < rtt_us_.size(); ++i) {
        f << label_ << ',' << (intra_ ? 1 : 0) << ',' << i << ',' << rtt_us_[i] << '\n';
      }
    }
    rclcpp::shutdown();
  }

  int64_t n_, warmup_;
  double rate_hz_, timeout_ms_;
  std::string out_csv_, label_;
  bool intra_{false};
  bool waiting_{false};
  int64_t seq_{0}, got_{0}, timeouts_{0}, bad_{0};
  std::chrono::steady_clock::time_point t_send_;
  std::vector<double> rtt_us_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_bc_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_info_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_det_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr info_timer_, tick_;
};

}  // namespace see2pick_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(see2pick_cpp::LatencyDriver)
