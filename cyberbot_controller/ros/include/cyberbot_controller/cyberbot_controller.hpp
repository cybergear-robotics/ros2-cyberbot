#pragma once

#include <array>
#include <atomic>
#include <bitset>
#include <balance.h>
#include <controller_interface/controller_interface.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace cyberbot_controller
{
class CyberbotController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

private:
  enum class Status {Unconfigured, Disabled, WaitingImu, Running, StaleImu, CoreFailure,
    LinkageFailure, WriteFailure};
  std::atomic<Status> status_{Status::Unconfigured};
  std::atomic<balance_result_t> core_result_{BALANCE_OK};
  struct Settings
  {
    balance_config_t config{};
    bool ready{false};
    bool enabled{false};
    unsigned int disable_epoch{0};
  };
  struct Imu
  {
    std::array<float, 4> quaternion{};
    std::array<float, 3> gyro{};
    double stamp{0.0};
    double received{0.0};
    bool valid{false};
  };
  struct Velocity
  {
    float forward{0.0f}, yaw{0.0f};
    double stamp{0.0}, received{0.0};
  };
  void stop();
  void parameters_changed(const std::vector<rclcpp::Parameter> & parameters);
  Settings settings_{};  // Non-RT parameter callbacks only.
  balance_config_t pending_{};
  std::bitset<BALANCE_GAIN_COUNT> pending_gains_{};
  realtime_tools::RealtimeBuffer<Settings> settings_buffer_;
  realtime_tools::RealtimeBuffer<Imu> imu_buffer_;
  realtime_tools::RealtimeBuffer<Velocity> velocity_buffer_;
  balance_state_t state_{};
  bool faulted_{false}, running_{false};
  unsigned int disable_epoch_{0};
  double activated_at_{0.0}, last_time_{0.0};
  double sensor_timeout_{0.05}, command_timeout_{0.5};
  std::array<size_t, 6> commands_{};
  std::array<size_t, 12> states_{};
  std::array<double, 4> hold_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_parameters_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr apply_parameters_;
};
}  // namespace cyberbot_controller
