// see2pick_hw::MockOmxSystem — 실제 로봇 드라이버(예: dynamixel_hardware_interface) 자리를 흉내 내는
// ros2_control SystemInterface 플러그인. 실제 모터 대신 관절마다 "가상 모터"를 계산한다.
//
// 가상 모터(관절마다):
//   명령 u_k → [n 주기 지연] → [위치 한계로 클리핑] → 1차 지연 x' = (u - x)/τ → [엔코더 양자화] → 측정값
//   - delay_cycles n: write()에서 받은 명령이 n 주기 뒤에 모터에 들어간다(통신·버스 지연 흉내).
//   - time_constant τ [s]: 0이면 즉시 도달. 이산화는 x += (1 - exp(-dt/τ))(u - x) (dt = 실제 주기).
//   - 위치 한계: <command_interface name="position"><param name="min/max"> 또는 URDF joint limit.
//   - encoder_resolution [rad 또는 m]: 0이면 양자화 없음. 예: Dynamixel XM430 4096 count/rev → 0.001534 rad.
// 하드웨어 파라미터(<hardware><param>): time_constant, delay_cycles, encoder_resolution, timing_csv.
// lifecycle: on_init(관절·인터페이스 검사) → on_configure(가상 모터 초기화) → on_activate(명령 = 현재 위치)
//            → read()/write() 반복 → on_deactivate(타이밍 기록 저장).
#ifndef SEE2PICK_HW__MOCK_OMX_SYSTEM_HPP_
#define SEE2PICK_HW__MOCK_OMX_SYSTEM_HPP_

#include <chrono>
#include <deque>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace see2pick_hw
{

// 관절 하나의 가상 모터(ROS 없음, 시험에서 직접 쓴다)
struct VirtualMotor
{
  double tau{0.0};          // 시정수 [s]
  int delay{0};             // 명령 지연 [주기]
  double resolution{0.0};   // 엔코더 분해능(0 = 양자화 없음)
  double min{-1e9}, max{1e9};
  double x{0.0};            // 실제(연속) 위치
  double applied{0.0};      // 지금 모터에 들어가 있는 명령(지연·클리핑 뒤)
  std::deque<double> queue; // 지연 대기열
  long clipped{0};          // 클리핑된 명령 수

  void reset(double x0);
  // 명령 하나를 넣는다(write 주기마다). 지연 n이면 n 주기 전 명령이 applied가 된다.
  void push_command(double u);
  // dt[s] 동안 1차 지연으로 움직인다(read 주기마다).
  void step(double dt);
  // 엔코더로 읽은 값
  double measured() const;
};

class MockOmxSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void save_timing();

  std::vector<std::string> joints_;
  std::vector<VirtualMotor> motors_;
  std::vector<double> prev_meas_;
  std::vector<bool> has_vel_;
  std::string timing_csv_;
  std::vector<int64_t> read_ns_, write_ns_;   // steady_clock 시각(주기 지터 측정)
};

}  // namespace see2pick_hw

#endif  // SEE2PICK_HW__MOCK_OMX_SYSTEM_HPP_
