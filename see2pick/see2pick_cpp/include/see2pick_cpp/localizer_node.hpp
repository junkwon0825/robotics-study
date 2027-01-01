// see2pick_cpp::LocalizerNode — Python localizer(see2pick_perception/localizer.py)의 rclcpp 버전.
// 토픽·파라미터·출력 메시지는 Python과 같다.
//   입력  /detections (vision_msgs/Detection2DArray), /camera/camera_info, TF(world ← camera_optical_frame)
//   출력  /cube_estimates (vision_msgs/Detection3DArray), /cube_markers (visualization_msgs/MarkerArray)
//   파라미터 plane_z(0.015), world_frame(world), timing_log(false), use_projection_matrix(false)
//            + C++ 쪽에만 autostart(false)
// LifecycleNode:
//   on_configure  파라미터 읽기, TF 버퍼·리스너, camera_info 구독(K 저장), 퍼블리셔 생성(비활성)
//   on_activate   퍼블리셔 활성화, /detections 구독 시작
//   on_deactivate /detections 구독 해제, 퍼블리셔 비활성화
//   on_cleanup    구독·퍼블리셔·TF·K 모두 해제(unconfigured로 돌아감)
//   on_shutdown   cleanup과 같은 해제
// composable component로 등록(see2pick_cpp::LocalizerNode)되어 component_container에 올릴 수 있다.
#ifndef SEE2PICK_CPP__LOCALIZER_NODE_HPP_
#define SEE2PICK_CPP__LOCALIZER_NODE_HPP_

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "see2pick_cpp/localizer_core.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace see2pick_cpp
{

class LocalizerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit LocalizerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

  // 시험용: 지금까지 처리한 /detections 수
  size_t processed() const {return processed_;}

private:
  void on_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void on_det(vision_msgs::msg::Detection2DArray::UniquePtr msg);
  std::optional<Eigen::Isometry3d> camera_T(const std::string & frame);
  void release();

  double plane_z_{0.015};
  std::string world_{"world"};
  bool timing_log_{false};
  bool use_p_{false};
  std::optional<std::array<double, 9>> K_;
  std::string T_frame_;
  std::optional<Eigen::Isometry3d> T_;
  size_t processed_{0};
  std::vector<double> cb_us_;

  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub_det_;
  rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection3DArray>::SharedPtr pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_mk_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
};

}  // namespace see2pick_cpp

#endif  // SEE2PICK_CPP__LOCALIZER_NODE_HPP_
