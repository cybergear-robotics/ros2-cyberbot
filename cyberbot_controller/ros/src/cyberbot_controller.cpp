#include "cyberbot_controller/cyberbot_controller.hpp"
#include "cyberbot_controller/model_coordinates.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <pluginlib/class_list_macros.hpp>

namespace cyberbot_controller
{
namespace
{
const std::array<std::string, 6> joints = {
  "joint_left_front", "joint_left_rear", "joint_right_front", "joint_right_rear",
  "wheel_left", "wheel_right"};
const std::array<std::string, 12> state_names = {
  "body_position", "pitch", "body_velocity", "pitch_rate", "mean_offset", "mean_offset_rate",
  "yaw", "yaw_rate", "roll", "roll_rate", "differential_height", "differential_height_rate"};
const std::array<std::string, 4> input_names = {
  "torque_mean", "torque_differential", "offset_mean", "height_differential"};
const std::array<std::string, BALANCE_GAIN_COUNT> gain_names = [] {
  std::array<std::string, BALANCE_GAIN_COUNT> names;
  for (size_t i = 0; i < names.size(); ++i) {
    names[i] = "lqr.k." + input_names[i / 12] + "." + state_names[i % 12];
  }
  return names;
}();

bool usable(const balance_config_t & config)
{
  for (size_t row = 0; row < 4; ++row) {
    bool nonzero = false;
    for (size_t col = 0; col < 12; ++col) {
      const float gain = config.gains[row * 12 + col];
      if (!std::isfinite(gain)) {return false;}
      nonzero |= gain != 0.0f;
    }
    if (!nonzero) {return false;}
  }
  return std::isfinite(config.pitch_trim_rad) &&
         std::abs(config.pitch_trim_rad) <= BALANCE_PITCH_TRIM_LIMIT_RAD;
}

bool fresh(double now, double stamp, double timeout)
{
  return std::isfinite(stamp) && stamp >= 0.0 && now >= stamp && now - stamp <= timeout;
}
}  // namespace

controller_interface::CallbackReturn CyberbotController::on_init()
{
  auto node = get_node();
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  node->declare_parameter("lqr.sample_period_s", 1.0 / 225.0, fixed, true);
  node->declare_parameter("sensor_timeout_s", 0.05, fixed);
  node->declare_parameter("command_timeout_s", 0.5, fixed);
  node->declare_parameter("model_housing_compensation", false, fixed);
  node->declare_parameter("balance_offset_m", 0.0, fixed);
  node->declare_parameter("height_limit_m", static_cast<double>(BALANCE_HEIGHT_LIMIT_M), fixed);
  node->declare_parameter(
    "height_rate_limit_mps", static_cast<double>(BALANCE_HEIGHT_RATE_LIMIT_MPS), fixed);
  node->declare_parameter("terrain_roll_level_gain_mps_per_rad", 0.0, fixed);
  node->declare_parameter("enabled", false);
  node->declare_parameter("balance_pitch_rad", 0.0);
  for (const auto & name : gain_names) {
    node->declare_parameter(name, std::numeric_limits<double>::quiet_NaN());
  }
  validate_parameters_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : parameters) {
        const auto & name = p.get_name();
        if (name == "enabled" && p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
          result.successful = false;
        }
        if (name == "balance_pitch_rad" ||
          std::find(gain_names.begin(), gain_names.end(), name) != gain_names.end())
        {
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
            !std::isfinite(p.as_double()) ||
            std::abs(p.as_double()) > std::numeric_limits<float>::max() ||
            (name == "balance_pitch_rad" &&
            std::abs(p.as_double()) > BALANCE_PITCH_TRIM_LIMIT_RAD))
          {
            result.successful = false;
          }
        }
      }
      if (!result.successful) {
        result.reason = "Invalid balance parameter type or range";
        return result;
      }
      auto candidate = pending_;
      auto gains = pending_gains_;
      bool trim = false;
      for (const auto & p : parameters) {
        if (p.get_name() == "balance_pitch_rad") {
          candidate.pitch_trim_rad = static_cast<float>(p.as_double());
          trim = true;
        } else {
          auto it = std::find(gain_names.begin(), gain_names.end(), p.get_name());
          if (it != gain_names.end()) {
            const size_t index = std::distance(gain_names.begin(), it);
            candidate.gains[index] = static_cast<float>(p.as_double());
            gains.set(index);
          }
        }
      }
      if (gains.all() && trim && !usable(candidate)) {
        result.successful = false;
        result.reason = "Complete LQR bundle requires finite gains and a nonzero gain in every row";
      }
      return result;
    });
  apply_parameters_ = node->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {parameters_changed(p);});
  // Diagnostics must remain visible even when the controller is inactive.
  status_publisher_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    node, "~/status", rclcpp::QoS(1));
  status_timer_ = node->create_wall_timer(std::chrono::milliseconds(100), [this]() {
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = get_node()->now();
      diagnostic_msgs::msg::DiagnosticStatus diagnostic;
      diagnostic.name = std::string(get_node()->get_fully_qualified_name()) + "/balance";
      const char * state = "faulted";
      const char * reason = "none";
      diagnostic.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      const auto status = status_.load();
      switch (status) {
        case Status::Unconfigured: state = "unconfigured"; break;
        case Status::Disabled: state = "disabled"; break;
        case Status::WaitingImu: state = "waiting_imu"; break;
        case Status::Running: state = "running"; break;
        case Status::StaleImu: reason = "stale_imu"; break;
        case Status::CoreFailure: reason = "core_failure"; break;
        case Status::LinkageFailure: reason = "linkage_conversion_failure"; break;
        case Status::WriteFailure: reason = "write_failure"; break;
      }
      if (status <= Status::Running) {
        diagnostic.level = status == Status::Running || status == Status::Disabled ?
          diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      diagnostic.message = state;
      diagnostic_msgs::msg::KeyValue value;
      value.key = "state";
      value.value = state;
      diagnostic.values.push_back(value);
      value.key = "reason";
      value.value = reason;
      diagnostic.values.push_back(value);
      value.key = "core_result";
      value.value = std::to_string(core_result_.load());
      diagnostic.values.push_back(value);
      message.status.push_back(std::move(diagnostic));
      status_publisher_->publish(message);
    });
  return CallbackReturn::SUCCESS;
}

void CyberbotController::parameters_changed(const std::vector<rclcpp::Parameter> & parameters)
{
  bool trim_changed = false;
  for (const auto & p : parameters) {
    const auto & name = p.get_name();
    if (name == "enabled") {
      settings_.enabled = p.as_bool();
      if (!settings_.enabled) {++settings_.disable_epoch;}
    } else if (name == "balance_pitch_rad") {
      pending_.pitch_trim_rad = static_cast<float>(p.as_double());
      trim_changed = true;
    } else {
      auto it = std::find(gain_names.begin(), gain_names.end(), name);
      if (it != gain_names.end()) {
        const size_t index = std::distance(gain_names.begin(), it);
        pending_.gains[index] = static_cast<float>(p.as_double());
        pending_gains_.set(index);
      }
    }
  }
  // SetParameters invokes callbacks one parameter at a time. Only a new trim
  // commits a full matrix, so resending gains cannot commit an old partial set.
  if (trim_changed && pending_gains_.all()) {
    settings_.ready = usable(pending_);
    if (settings_.ready) {settings_.config = pending_;}
    pending_gains_.reset();
  } else if (trim_changed && pending_gains_.none() && settings_.ready) {
    settings_.config.pitch_trim_rad = pending_.pitch_trim_rad;
  }
  settings_buffer_.writeFromNonRT(settings_);
}

controller_interface::InterfaceConfiguration CyberbotController::command_interface_configuration() const
{
  std::vector<std::string> names;
  for (size_t i = 0; i < joints.size(); ++i) {
    names.push_back(joints[i] + (i < 4 ? "/position" : "/effort"));
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
}

controller_interface::InterfaceConfiguration CyberbotController::state_interface_configuration() const
{
  std::vector<std::string> names;
  for (const auto & joint : joints) {
    names.push_back(joint + "/position");
    names.push_back(joint + "/velocity");
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
}

controller_interface::CallbackReturn CyberbotController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  sensor_timeout_ = node->get_parameter("sensor_timeout_s").as_double();
  command_timeout_ = node->get_parameter("command_timeout_s").as_double();
  if (!std::isfinite(sensor_timeout_) || sensor_timeout_ <= 0.0 ||
    !std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {return CallbackReturn::ERROR;}
  std::vector<rclcpp::Parameter> initial;
  pending_.model_housing_compensation =
    node->get_parameter("model_housing_compensation").as_bool();
  const double offset = node->get_parameter("balance_offset_m").as_double();
  if (!std::isfinite(offset) || std::abs(offset) > 0.03)
  {
    return CallbackReturn::ERROR;
  }
  pending_.offset_reference_m = static_cast<float>(offset);
  float linkage_targets[4];
  if (offset != 0.0 && !balance_linkage_targets(pending_.offset_reference_m, 0.0f, linkage_targets)) {
    return CallbackReturn::ERROR;
  }
  pending_.height_limit_m = static_cast<float>(node->get_parameter("height_limit_m").as_double());
  pending_.height_rate_limit_mps = static_cast<float>(
    node->get_parameter("height_rate_limit_mps").as_double());
  pending_.terrain_roll_level_gain_mps_per_rad = static_cast<float>(
    node->get_parameter("terrain_roll_level_gain_mps_per_rad").as_double());
  if (!std::isfinite(pending_.height_limit_m) || pending_.height_limit_m <= 0.0f ||
    pending_.height_limit_m > BALANCE_HEIGHT_LIMIT_MAX_M ||
    !std::isfinite(pending_.height_rate_limit_mps) || pending_.height_rate_limit_mps <= 0.0f ||
    pending_.height_rate_limit_mps > BALANCE_HEIGHT_RATE_LIMIT_MAX_MPS ||
    !std::isfinite(pending_.terrain_roll_level_gain_mps_per_rad) ||
    pending_.terrain_roll_level_gain_mps_per_rad < 0.0f ||
    pending_.terrain_roll_level_gain_mps_per_rad >
    BALANCE_TERRAIN_ROLL_LEVEL_GAIN_MAX_MPS_PER_RAD)
  {
    return CallbackReturn::ERROR;
  }
  for (const auto & name : gain_names) {initial.push_back(node->get_parameter(name));}
  initial.push_back(node->get_parameter("balance_pitch_rad"));
  initial.push_back(node->get_parameter("enabled"));
  parameters_changed(initial);
  status_ = Status::Disabled;
  imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
    "~/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
      Imu sample;
      sample.quaternion = {static_cast<float>(msg->orientation.w),
        static_cast<float>(msg->orientation.x), static_cast<float>(msg->orientation.y),
        static_cast<float>(msg->orientation.z)};
      sample.gyro = {static_cast<float>(msg->angular_velocity.x),
        static_cast<float>(msg->angular_velocity.y), static_cast<float>(msg->angular_velocity.z)};
      sample.stamp = rclcpp::Time(msg->header.stamp).seconds();
      sample.received = get_node()->now().seconds();
      sample.valid = msg->orientation_covariance[0] != -1.0 &&
        msg->angular_velocity_covariance[0] != -1.0;
      imu_buffer_.writeFromNonRT(sample);
    });
  velocity_subscription_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "~/cmd_vel", rclcpp::QoS(1), [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
      Velocity sample;
      sample.forward = static_cast<float>(msg->twist.linear.x);
      sample.yaw = static_cast<float>(msg->twist.angular.z);
      sample.stamp = rclcpp::Time(msg->header.stamp).seconds();
      sample.received = get_node()->now().seconds();
      velocity_buffer_.writeFromNonRT(sample);
    });
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CyberbotController::on_activate(const rclcpp_lifecycle::State &)
{
  const auto command_names = command_interface_configuration().names;
  const auto state_names_config = state_interface_configuration().names;
  if (command_interfaces_.size() != 6 || state_interfaces_.size() != 12) {
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < commands_.size(); ++i) {
    auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
      [&](const auto & interface) {return interface.get_name() == command_names[i];});
    if (it == command_interfaces_.end()) {return CallbackReturn::ERROR;}
    commands_[i] = std::distance(command_interfaces_.begin(), it);
  }
  for (size_t i = 0; i < states_.size(); ++i) {
    auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
      [&](const auto & interface) {return interface.get_name() == state_names_config[i];});
    if (it == state_interfaces_.end()) {return CallbackReturn::ERROR;}
    states_[i] = std::distance(state_interfaces_.begin(), it);
  }
  for (size_t i = 0; i < 4; ++i) {
    hold_[i] = state_interfaces_[states_[2 * i]].get_optional<double>(1).value_or(
      std::numeric_limits<double>::quiet_NaN());
    if (!std::isfinite(hold_[i])) {return CallbackReturn::ERROR;}
  }
  activated_at_ = get_node()->now().seconds();
  last_time_ = activated_at_;
  faulted_ = running_ = false;
  core_result_ = BALANCE_OK;
  status_ = !settings_.enabled ? Status::Disabled :
    (!settings_.ready ? Status::Unconfigured : Status::WaitingImu);
  balance_reset(&state_);
  stop();
  return CallbackReturn::SUCCESS;
}

void CyberbotController::stop()
{
  for (size_t i = 0; i < 4; ++i) {
    const double measured = state_interfaces_[states_[2 * i]].get_optional<double>(1).value_or(
      std::numeric_limits<double>::quiet_NaN());
    if (std::isfinite(measured)) {hold_[i] = measured;}
    (void)command_interfaces_[commands_[i]].set_value(hold_[i], 1);
  }
  (void)command_interfaces_[commands_[4]].set_value(0.0, 1);
  (void)command_interfaces_[commands_[5]].set_value(0.0, 1);
  running_ = false;
  balance_reset(&state_);
}

controller_interface::CallbackReturn CyberbotController::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop();
  status_ = Status::Disabled;
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type CyberbotController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto settings = *settings_buffer_.readFromRT();
  if (settings.disable_epoch != disable_epoch_) {
    disable_epoch_ = settings.disable_epoch;
    faulted_ = false;
    core_result_ = BALANCE_OK;
    stop();
  }
  const double now = time.seconds();
  const bool clock_valid = now >= last_time_;
  const bool time_valid = clock_valid && std::isfinite(period.seconds()) &&
    period.seconds() > 0.0 && period.seconds() <= sensor_timeout_;
  last_time_ = now;
  if (!settings.enabled || !settings.ready || faulted_) {
    if (!settings.enabled) {status_ = Status::Disabled;}
    else if (!settings.ready && !faulted_) {status_ = Status::Unconfigured;}
    stop();
    return controller_interface::return_type::OK;
  }
  // A paused simulator still ticks controller-manager lifecycle requests.
  if (period.nanoseconds() == 0 && clock_valid) {
    return controller_interface::return_type::OK;
  }
  const auto imu = *imu_buffer_.readFromRT();
  if (!time_valid || !imu.valid || imu.received < activated_at_ ||
    !fresh(now, imu.stamp, sensor_timeout_) || !fresh(now, imu.received, sensor_timeout_))
  {
    faulted_ |= running_;
    status_ = faulted_ ? Status::StaleImu : Status::WaitingImu;
    stop();
    return controller_interface::return_type::OK;
  }
  balance_input_t input{};
  std::copy(imu.quaternion.begin(), imu.quaternion.end(), input.quaternion);
  std::copy(imu.gyro.begin(), imu.gyro.end(), input.gyro_rad_s);
  for (size_t i = 0; i < 6; ++i) {
    input.joint_position_rad[i] = model_to_logical_position(
      i, state_interfaces_[states_[2 * i]].get_optional<double>(1).value_or(
        std::numeric_limits<double>::quiet_NaN()));
    input.joint_speed_rad_s[i] = model_direction[i] *
      state_interfaces_[states_[2 * i + 1]].get_optional<double>(1).value_or(
      std::numeric_limits<double>::quiet_NaN());
  }
  input.dt_s = static_cast<float>(period.seconds());
  const auto velocity = *velocity_buffer_.readFromRT();
  if (velocity.received >= activated_at_ && fresh(now, velocity.stamp, command_timeout_) &&
    fresh(now, velocity.received, command_timeout_) &&
    std::isfinite(velocity.forward) && std::isfinite(velocity.yaw))
  {
    input.target_velocity_mps = velocity.forward;
    input.target_yaw_rate_rad_s = velocity.yaw;
  }
  balance_output_t output{};
  std::array<double, 4> positions;
  const auto result = balance_step(&state_, &settings.config, &input, &output);
  core_result_ = result;
  if (result != BALANCE_OK ||
    !logical_to_model_linkage(output.linkage_position_rad, positions))
  {
    faulted_ = true;
    status_ = result != BALANCE_OK ? Status::CoreFailure : Status::LinkageFailure;
    stop();
    return controller_interface::return_type::OK;
  }
  bool written = true;
  for (size_t i = 0; i < 4; ++i) {
    written &= command_interfaces_[commands_[i]].set_value(positions[i], 1);
  }
  written &= command_interfaces_[commands_[4]].set_value(
    model_direction[BALANCE_WHEEL_L] * static_cast<double>(output.wheel_torque_nm[0]), 1);
  written &= command_interfaces_[commands_[5]].set_value(
    model_direction[BALANCE_WHEEL_R] * static_cast<double>(output.wheel_torque_nm[1]), 1);
  if (!written) {
    faulted_ = true;
    status_ = Status::WriteFailure;
    stop();
    return controller_interface::return_type::ERROR;
  }
  running_ = true;
  status_ = Status::Running;
  return controller_interface::return_type::OK;
}
}  // namespace cyberbot_controller

PLUGINLIB_EXPORT_CLASS(cyberbot_controller::CyberbotController, controller_interface::ControllerInterface)
