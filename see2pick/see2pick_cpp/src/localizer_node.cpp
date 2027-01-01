#include "see2pick_cpp/localizer_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.h"

namespace see2pick_cpp
{

namespace
{
constexpr double kCubeSize = 0.03;

void cls_rgb(const std::string & cls, float & r, float & g, float & b)
{
  static const std::map<std::string, std::array<float, 3>> rgb = {
    {"red_cube", {0.9f, 0.1f, 0.1f}}, {"green_cube", {0.1f, 0.8f, 0.1f}},
    {"blue_cube", {0.1f, 0.2f, 0.9f}}};
  auto it = rgb.find(cls);
  if (it == rgb.end()) {
    r = g = b = 1.0f;
  } else {
    r = it->second[0];
    g = it->second[1];
    b = it->second[2];
  }
}
}  // namespace

LocalizerNode::LocalizerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("localizer_cpp", options)
{
  declare_parameter("plane_z", kCubeSize / 2.0);
  declare_parameter("world_frame", std::string("world"));
  declare_parameter("autostart", false);
  declare_parameter("timing_log", false);
  // rectify된 이미지의 검출이면 camera_info의 P(새 카메라 행렬)를 쓴다(Python localizer와 같음)
  declare_parameter("use_projection_matrix", false);
  // autostart: 생성 직후 스스로 configure → activate (launch에서 lifecycle 관리자 없이 쓸 때).
  // 생성자 안에서는 전이를 부를 수 없으므로(아직 shared_ptr가 아님) 한 번만 도는 타이머로 미룬다.
  if (get_parameter("autostart").as_bool()) {
    autostart_timer_ = create_wall_timer(
      std::chrono::milliseconds(0), [this]() {
        autostart_timer_->cancel();
        if (configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
          activate();
        }
      });
  }
  RCLCPP_INFO(
    get_logger(), "생성됨 (state %s, intra-process %s)", get_current_state().label().c_str(),
    options.use_intra_process_comms() ? "on" : "off");
}

LocalizerNode::CallbackReturn LocalizerNode::on_configure(const rclcpp_lifecycle::State &)
{
  plane_z_ = get_parameter("plane_z").as_double();
  world_ = get_parameter("world_frame").as_string();
  timing_log_ = get_parameter("timing_log").as_bool();
  use_p_ = get_parameter("use_projection_matrix").as_bool();
  tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
  sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/camera_info", 10,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(m);});
  pub_ = create_publisher<vision_msgs::msg::Detection3DArray>("/cube_estimates", 10);
  pub_mk_ = create_publisher<visualization_msgs::msg::MarkerArray>("/cube_markers", 10);
  RCLCPP_INFO(
    get_logger(), "on_configure: plane_z %.4f, world_frame %s, 퍼블리셔 생성(비활성)",
    plane_z_, world_.c_str());
  return CallbackReturn::SUCCESS;
}

LocalizerNode::CallbackReturn LocalizerNode::on_activate(const rclcpp_lifecycle::State &)
{
  pub_->on_activate();
  pub_mk_->on_activate();
  sub_det_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    "/detections", 10,
    [this](vision_msgs::msg::Detection2DArray::UniquePtr m) {on_det(std::move(m));});
  RCLCPP_INFO(
    get_logger(), "on_activate: 퍼블리셔 활성, /detections 구독 시작 (camera_info %s)",
    K_ ? "있음" : "아직 없음");
  return CallbackReturn::SUCCESS;
}

LocalizerNode::CallbackReturn LocalizerNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  sub_det_.reset();
  pub_->on_deactivate();
  pub_mk_->on_deactivate();
  if (timing_log_ && !cb_us_.empty()) {
    std::vector<double> v = cb_us_;
    std::sort(v.begin(), v.end());
    RCLCPP_INFO(
      get_logger(), "콜백 처리 시간 N=%zu 중앙값 %.1f us, p95 %.1f us", v.size(),
      v[v.size() / 2], v[static_cast<size_t>(0.95 * (v.size() - 1))]);
  }
  RCLCPP_INFO(get_logger(), "on_deactivate: /detections 구독 해제, 퍼블리셔 비활성 (처리 %zu건)",
    processed_);
  return CallbackReturn::SUCCESS;
}

void LocalizerNode::release()
{
  sub_det_.reset();
  sub_info_.reset();
  pub_.reset();
  pub_mk_.reset();
  tf_listener_.reset();
  tf_buf_.reset();
  K_.reset();
  T_.reset();
  T_frame_.clear();
}

LocalizerNode::CallbackReturn LocalizerNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  release();
  RCLCPP_INFO(get_logger(), "on_cleanup: 구독·퍼블리셔·TF·K 해제");
  return CallbackReturn::SUCCESS;
}

LocalizerNode::CallbackReturn LocalizerNode::on_shutdown(const rclcpp_lifecycle::State & s)
{
  release();
  RCLCPP_INFO(get_logger(), "on_shutdown (이전 state %s)", s.label().c_str());
  return CallbackReturn::SUCCESS;
}

void LocalizerNode::on_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  std::array<double, 9> k;
  if (use_p_) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        k[3 * r + c] = msg->p[4 * r + c];
      }
    }
  } else {
    std::copy(msg->k.begin(), msg->k.end(), k.begin());
  }
  K_ = k;
}

std::optional<Eigen::Isometry3d> LocalizerNode::camera_T(const std::string & frame)
{
  if (!T_ || T_frame_ != frame) {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buf_->lookupTransform(world_, frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "TF %s<-%s 없음: %s", world_.c_str(), frame.c_str(),
        e.what());
      return std::nullopt;
    }
    const auto & t = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    T.translation() = Eigen::Vector3d(t.x, t.y, t.z);
    T_ = T;
    T_frame_ = frame;
  }
  return T_;
}

void LocalizerNode::on_det(vision_msgs::msg::Detection2DArray::UniquePtr msg)
{
  const auto t0 = std::chrono::steady_clock::now();
  if (!K_) {
    return;
  }
  auto T = camera_T(msg->header.frame_id.empty() ? "camera_optical_frame" : msg->header.frame_id);
  if (!T) {
    return;
  }
  std::vector<Det2D> dets;
  dets.reserve(msg->detections.size());
  for (const auto & d : msg->detections) {
    if (d.results.empty()) {
      continue;
    }
    const double cx = d.bbox.center.position.x, cy = d.bbox.center.position.y;
    const double w = d.bbox.size_x, h = d.bbox.size_y;
    dets.push_back(Det2D{d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
        cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2});
  }
  const auto est = localize(dets, intrinsics_from_k(K_->data()), *T, plane_z_);

  auto out = std::make_unique<vision_msgs::msg::Detection3DArray>();
  out->header.stamp = msg->header.stamp;
  out->header.frame_id = world_;
  auto markers = std::make_unique<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers->markers.push_back(clear);
  int i = 0;
  for (const auto & [cls, e] : est) {
    vision_msgs::msg::Detection3D d;
    d.header = out->header;
    vision_msgs::msg::ObjectHypothesisWithPose h;
    h.hypothesis.class_id = cls;
    h.hypothesis.score = e.score;
    h.pose.pose.position.x = e.p.x();
    h.pose.pose.position.y = e.p.y();
    h.pose.pose.position.z = e.p.z();
    h.pose.pose.orientation.w = 1.0;
    d.results.push_back(h);
    d.bbox.center = h.pose.pose;
    d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = kCubeSize;
    out->detections.push_back(d);
    float r, g, b;
    cls_rgb(cls, r, g, b);
    for (int k = 0; k < 2; ++k) {
      visualization_msgs::msg::Marker m;
      m.header = out->header;
      m.ns = "cube_estimates";
      m.id = 2 * i + k;
      m.pose = h.pose.pose;
      if (k == 0) {
        m.type = visualization_msgs::msg::Marker::CUBE;
        m.scale.x = m.scale.y = m.scale.z = kCubeSize;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = 0.6f;
      } else {
        m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.pose.position.z += 0.035;
        m.scale.z = 0.012;
        char buf[96];
        std::snprintf(
          buf, sizeof(buf), "%s:x%.3f,y%.3f", cls.substr(0, cls.find('_')).c_str(), e.p.x(),
          e.p.y());
        m.text = buf;
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0f;
      }
      markers->markers.push_back(m);
    }
    ++i;
  }
  pub_->publish(std::move(out));
  pub_mk_->publish(std::move(markers));
  ++processed_;
  if (timing_log_) {
    cb_us_.push_back(
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    if (cb_us_.size() % 500 == 0) {
      std::vector<double> v = cb_us_;
      std::sort(v.begin(), v.end());
      RCLCPP_INFO(
        get_logger(), "콜백 처리 시간 N=%zu 중앙값 %.1f us, p95 %.1f us", v.size(),
        v[v.size() / 2], v[static_cast<size_t>(0.95 * (v.size() - 1))]);
    }
  }
}

}  // namespace see2pick_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(see2pick_cpp::LocalizerNode)
