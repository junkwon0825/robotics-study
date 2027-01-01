#include "see2pick_hw/mock_omx_system.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace see2pick_hw
{

using hardware_interface::CallbackReturn;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;

// ---------------- VirtualMotor ----------------
void VirtualMotor::reset(double x0)
{
  x = std::clamp(x0, min, max);
  applied = x;
  queue.assign(static_cast<size_t>(std::max(delay, 0)), x);
  clipped = 0;
}

void VirtualMotor::push_command(double u)
{
  double c = u;
  if (c < min || c > max) {
    c = std::clamp(c, min, max);
    ++clipped;
  }
  if (delay <= 0) {
    applied = c;
    return;
  }
  queue.push_back(c);
  applied = queue.front();
  queue.pop_front();
}

void VirtualMotor::step(double dt)
{
  if (tau <= 0.0 || dt <= 0.0) {
    x = applied;
  } else {
    x += (1.0 - std::exp(-dt / tau)) * (applied - x);
  }
}

double VirtualMotor::measured() const
{
  if (resolution <= 0.0) {
    return x;
  }
  return std::round(x / resolution) * resolution;
}

// ---------------- MockOmxSystem ----------------
namespace
{
double param_or(
  const std::unordered_map<std::string, std::string> & p, const std::string & k, double d)
{
  auto it = p.find(k);
  return it == p.end() || it->second.empty() ? d : std::stod(it->second);
}
}  // namespace

CallbackReturn MockOmxSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hp = info_.hardware_parameters;
  const double tau = param_or(hp, "time_constant", 0.0);
  const int delay = static_cast<int>(param_or(hp, "delay_cycles", 0.0));
  const double res = param_or(hp, "encoder_resolution", 0.0);
  auto it = hp.find("timing_csv");
  timing_csv_ = it == hp.end() ? "" : it->second;
  if (tau < 0.0 || delay < 0 || res < 0.0) {
    RCLCPP_ERROR(get_logger(), "time_constant, delay_cycles, encoder_resolution은 0 이상이어야 한다");
    return CallbackReturn::ERROR;
  }
  if (info_.joints.empty()) {
    RCLCPP_ERROR(get_logger(), "관절이 없다");
    return CallbackReturn::ERROR;
  }
  // 관절 정보 검사: 위치 명령 인터페이스 정확히 1개, 위치 상태 필수, 속도 상태 선택
  for (const auto & j : info_.joints) {
    if (j.command_interfaces.size() != 1 || j.command_interfaces[0].name != HW_IF_POSITION) {
      RCLCPP_ERROR(
        get_logger(), "관절 %s: 명령 인터페이스는 position 하나여야 한다(%zu개)", j.name.c_str(),
        j.command_interfaces.size());
      return CallbackReturn::ERROR;
    }
    bool pos = false, vel = false;
    double init = 0.0;
    for (const auto & s : j.state_interfaces) {
      if (s.name == HW_IF_POSITION) {
        pos = true;
        init = s.initial_value.empty() ? 0.0 : std::stod(s.initial_value);
      } else if (s.name == HW_IF_VELOCITY) {
        vel = true;
      } else {
        RCLCPP_ERROR(
          get_logger(), "관절 %s: 지원하지 않는 상태 인터페이스 %s", j.name.c_str(), s.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!pos) {
      RCLCPP_ERROR(get_logger(), "관절 %s: position 상태 인터페이스가 없다", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    VirtualMotor m;
    m.tau = tau;
    m.delay = delay;
    m.resolution = res;
    const auto & ci = j.command_interfaces[0];
    if (!ci.min.empty() && !ci.max.empty()) {
      m.min = std::stod(ci.min);
      m.max = std::stod(ci.max);
    } else if (info_.limits.count(j.name) && info_.limits.at(j.name).has_position_limits) {
      m.min = info_.limits.at(j.name).min_position;
      m.max = info_.limits.at(j.name).max_position;
    }
    if (m.min > m.max) {
      RCLCPP_ERROR(get_logger(), "관절 %s: 한계 min > max", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    m.reset(init);
    joints_.push_back(j.name);
    motors_.push_back(m);
    has_vel_.push_back(vel);
    RCLCPP_INFO(
      get_logger(), "관절 %s: 한계 [%.4f, %.4f], 초기 %.4f%s", j.name.c_str(), m.min, m.max, init,
      vel ? ", 속도 상태 있음" : "");
  }
  prev_meas_.assign(joints_.size(), 0.0);
  RCLCPP_INFO(
    get_logger(), "MockOmxSystem on_init: 관절 %zu개, 시정수 %.3f s, 지연 %d 주기, 엔코더 %.6f",
    joints_.size(), tau, delay, res);
  return CallbackReturn::SUCCESS;
}

CallbackReturn MockOmxSystem::on_configure(const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    motors_[i].reset(motors_[i].x);
    prev_meas_[i] = motors_[i].measured();
    set_state(joints_[i] + "/" + HW_IF_POSITION, prev_meas_[i]);
    if (has_vel_[i]) {
      set_state(joints_[i] + "/" + HW_IF_VELOCITY, 0.0);
    }
    set_command(joints_[i] + "/" + HW_IF_POSITION, prev_meas_[i]);
  }
  read_ns_.clear();
  write_ns_.clear();
  read_ns_.reserve(200000);
  write_ns_.reserve(200000);
  RCLCPP_INFO(get_logger(), "on_configure: 가상 모터 초기화");
  return CallbackReturn::SUCCESS;
}

CallbackReturn MockOmxSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // 활성화 순간 명령 = 지금 위치(이전 명령으로 튀지 않게)
  for (size_t i = 0; i < joints_.size(); ++i) {
    set_command(joints_[i] + "/" + HW_IF_POSITION, motors_[i].measured());
  }
  RCLCPP_INFO(get_logger(), "on_activate: 명령을 현재 위치로 맞춤");
  return CallbackReturn::SUCCESS;
}

CallbackReturn MockOmxSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  long clipped = 0;
  for (const auto & m : motors_) {
    clipped += m.clipped;
  }
  RCLCPP_INFO(
    get_logger(), "on_deactivate: read %zu회, write %zu회, 클리핑된 명령 %ld개", read_ns_.size(),
    write_ns_.size(), clipped);
  save_timing();
  return CallbackReturn::SUCCESS;
}

return_type MockOmxSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (read_ns_.size() < read_ns_.capacity()) {
    read_ns_.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }
  const double dt = period.seconds();
  for (size_t i = 0; i < joints_.size(); ++i) {
    motors_[i].step(dt);
    const double meas = motors_[i].measured();
    set_state(joints_[i] + "/" + HW_IF_POSITION, meas);
    if (has_vel_[i]) {
      set_state(joints_[i] + "/" + HW_IF_VELOCITY, dt > 0.0 ? (meas - prev_meas_[i]) / dt : 0.0);
    }
    prev_meas_[i] = meas;
  }
  return return_type::OK;
}

return_type MockOmxSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (write_ns_.size() < write_ns_.capacity()) {
    write_ns_.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    double u = get_command(joints_[i] + "/" + HW_IF_POSITION);
    if (!std::isfinite(u)) {
      u = motors_[i].applied;
    }
    motors_[i].push_command(u);
  }
  return return_type::OK;
}

void MockOmxSystem::save_timing()
{
  if (timing_csv_.empty() || read_ns_.empty()) {
    return;
  }
  std::ofstream f(timing_csv_);
  f << "kind,i,steady_ns\n";
  for (size_t i = 0; i < read_ns_.size(); ++i) {
    f << "read," << i << ',' << read_ns_[i] << '\n';
  }
  for (size_t i = 0; i < write_ns_.size(); ++i) {
    f << "write," << i << ',' << write_ns_[i] << '\n';
  }
  RCLCPP_INFO(get_logger(), "타이밍 저장: %s", timing_csv_.c_str());
}

}  // namespace see2pick_hw

PLUGINLIB_EXPORT_CLASS(see2pick_hw::MockOmxSystem, hardware_interface::SystemInterface)
