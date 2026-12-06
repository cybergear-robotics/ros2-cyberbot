#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <mujoco/mujoco.h>

namespace cyberbot_mujoco
{
inline constexpr double control_period = 1.0 / 225.0;
inline constexpr int physics_substeps = 8;
inline constexpr std::array<const char *, 10> joint_names = {
  "joint_left_front", "joint_left_rear", "joint_right_front", "joint_right_rear",
  "passive_left_front", "passive_left_rear", "passive_right_front", "passive_right_rear",
  "wheel_left", "wheel_right"};
inline constexpr std::array<const char *, 10> imu_interfaces = {
  "orientation.x", "orientation.y", "orientation.z", "orientation.w",
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
  "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};

class Simulation
{
public:
  explicit Simulation(const std::string & path,
    std::vector<double> initial_qpos = {}, std::vector<double> initial_ctrl = {});
  void reset();  // Restores physical state, preserving monotonically increasing simulation time.
  void step();
  void forward();
  mjModel * model() const {return model_.get();}
  mjData * data() const {return data_.get();}
  int base_body() const {return base_body_;}
  std::array<double, 10> imu() const;

private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int neutral_ = -1;
  std::vector<double> initial_qpos_, initial_ctrl_;
  int base_body_ = -1;
  std::array<int, 3> sensor_addresses_{};
};

// Imported directly into ResourceManager. Simulation outlives this non-owning adapter.
// All calls, including reset/step, belong to the runtime's simulation thread.
class MujocoSystem final : public hardware_interface::SystemInterface
{
public:
  explicit MujocoSystem(Simulation & simulation) : simulation_(simulation) {}
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr>
  on_export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> & stop) override;
  void clear_commands();

private:
  Simulation & simulation_;
  std::array<int, 10> qpos_{}, dof_{};
  std::array<int, 6> actuators_{};
  std::array<double, 10> positions_{}, velocities_{}, efforts_{}, imu_{};
  std::array<double, 6> commands_{}, targets_{};
  std::string sensor_name_;
};
}  // namespace cyberbot_mujoco
