#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <thread>
#include <pluginlib/class_loader.hpp>
#include <cyberbot_controller/cyberbot_controller.hpp>
#include <cyberbot_controller/model_coordinates.hpp>

using cyberbot_controller::CyberbotController;

TEST(Plugin, LoadsFromBalancePackage)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  EXPECT_NO_THROW(loader.createSharedInstance("cyberbot_controller/CyberbotController"));
}

TEST(Coordinates, RoundTripAndPowerSigns)
{
  const float logical[4] = {-0.2f, -0.4f, -0.3f, -0.5f};
  std::array<double, 4> model;
  ASSERT_TRUE(cyberbot_controller::logical_to_model_linkage(logical, model));
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(cyberbot_controller::model_to_logical_position(i, model[i]), logical[i], 1e-6);
  }
  // Independently checked from the SDF chains in test_description.py: wheel
  // axes L +Y / R -Y, and no slip toward -X requires angular velocity -Y.
  EXPECT_FLOAT_EQ(cyberbot_controller::model_to_logical_position(4, 2.0), -2.0f);
  EXPECT_FLOAT_EQ(cyberbot_controller::model_to_logical_position(5, 2.0), 2.0f);
  const std::array<float, 6> expected_signs{1, -1, -1, 1, -1, 1};
  for (size_t i = 0; i < expected_signs.size(); ++i) {
    EXPECT_FLOAT_EQ(cyberbot_controller::model_direction[i], expected_signs[i]);
    const float model_velocity = expected_signs[i] * 2.0f;
    const float model_effort = cyberbot_controller::model_direction[i] * 3.0f;
    EXPECT_FLOAT_EQ(model_effort * model_velocity, 6.0f);
  }
}

TEST(Controller, ClaimsOnlySixActiveCommands)
{
  CyberbotController controller;
  const auto commands = controller.command_interface_configuration().names;
  ASSERT_EQ(commands.size(), 6u);
  EXPECT_EQ(commands[0], "joint_left_front/position");
  EXPECT_EQ(commands[3], "joint_right_rear/position");
  EXPECT_EQ(commands[4], "wheel_left/effort");
  EXPECT_EQ(commands[5], "wheel_right/effort");
  const auto states = controller.state_interface_configuration().names;
  ASSERT_EQ(states.size(), 12u);
  EXPECT_EQ(states[1], "joint_left_front/velocity");
  EXPECT_EQ(states[11], "wheel_right/velocity");
}

TEST(Controller, ParametersValidateAndSamplePeriodIsReadOnly)
{
  rclcpp::init(0, nullptr);
  {
    CyberbotController controller;
    auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("lqr.sample_period_s", 0.05)});
    ASSERT_EQ(controller.init("balance_adapter_test", "", 225, "", options),
      controller_interface::return_type::OK);
    auto node = controller.get_node();
    EXPECT_DOUBLE_EQ(node->get_parameter("lqr.sample_period_s").as_double(), 1.0 / 225.0);
    EXPECT_FALSE(node->get_parameter("enabled").as_bool());
    EXPECT_FALSE(node->get_parameter("model_housing_compensation").as_bool());
    EXPECT_TRUE(node->describe_parameter("model_housing_compensation").read_only);
    EXPECT_DOUBLE_EQ(node->get_parameter("height_limit_m").as_double(), BALANCE_HEIGHT_LIMIT_M);
    EXPECT_DOUBLE_EQ(
      node->get_parameter("height_rate_limit_mps").as_double(), BALANCE_HEIGHT_RATE_LIMIT_MPS);
    EXPECT_DOUBLE_EQ(node->get_parameter("terrain_roll_level_gain_mps_per_rad").as_double(), 0.0);
    EXPECT_TRUE(node->describe_parameter("height_limit_m").read_only);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("height_limit_m", 0.05)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("model_housing_compensation", true)).successful);
    EXPECT_TRUE(std::isnan(node->get_parameter("lqr.k.torque_mean.pitch").as_double()));
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("lqr.sample_period_s", 0.05)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0.1)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0)).successful);
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0.02)).successful);
  }
  rclcpp::shutdown();
}

TEST(Controller, ModelHousingConventionAcceptsStartupOverrideOnly)
{
  rclcpp::init(0, nullptr);
  {
    CyberbotController controller;
    auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("model_housing_compensation", true),
      rclcpp::Parameter("height_limit_m", 0.05),
      rclcpp::Parameter("height_rate_limit_mps", 0.05),
      rclcpp::Parameter("terrain_roll_level_gain_mps_per_rad", 0.5)});
    ASSERT_EQ(controller.init("model_housing_test", "", 225, "", options),
      controller_interface::return_type::OK);
    auto node = controller.get_node();
    EXPECT_TRUE(node->get_parameter("model_housing_compensation").as_bool());
    EXPECT_DOUBLE_EQ(node->get_parameter("height_limit_m").as_double(), 0.05);
    EXPECT_DOUBLE_EQ(node->get_parameter("height_rate_limit_mps").as_double(), 0.05);
    EXPECT_DOUBLE_EQ(node->get_parameter("terrain_roll_level_gain_mps_per_rad").as_double(), 0.5);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("model_housing_compensation", false)).successful);
    EXPECT_EQ(controller.on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
  }
  rclcpp::shutdown();
}

TEST(Controller, OffsetReferenceIsIndependentOfModelHousingConvention)
{
  rclcpp::init(0, nullptr);
  {
    CyberbotController controller;
    auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("balance_offset_m", -0.0088)});
    ASSERT_EQ(controller.init("offset_reference_test", "", 225, "", options),
      controller_interface::return_type::OK);
    auto node = controller.get_node();
    EXPECT_FALSE(node->get_parameter("model_housing_compensation").as_bool());
    EXPECT_DOUBLE_EQ(node->get_parameter("balance_offset_m").as_double(), -0.0088);
    EXPECT_TRUE(node->describe_parameter("balance_offset_m").read_only);
    EXPECT_EQ(controller.on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
  }
  rclcpp::shutdown();
}

TEST(Controller, StagingFreshnessFaultRearmAndDeactivation)
{
  rclcpp::init(0, nullptr);
  for (const bool model_housing : {false, true}) {
    CyberbotController controller;
    auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("model_housing_compensation", model_housing)});
    ASSERT_EQ(controller.init("adapter_safety_test", "", 225, "", options),
      controller_interface::return_type::OK);
    auto node = controller.get_node();
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    std::array<double, 6> commands{};
    std::array<double, 12> states{};
    float front, back;
    ASSERT_TRUE(body_kinematics_get_safe_neutral_angles(&front, &back));
    const float logical[4] = {front, back, front, back};
    std::array<double, 4> model;
    ASSERT_TRUE(cyberbot_controller::logical_to_model_linkage(logical, model));
    for (size_t i = 0; i < 4; ++i) {states[2 * i] = model[i];}
    std::vector<hardware_interface::CommandInterface> command_handles;
    std::vector<hardware_interface::StateInterface> state_handles;
    command_handles.reserve(6);
    state_handles.reserve(12);
    const auto command_names = controller.command_interface_configuration().names;
    const auto state_names = controller.state_interface_configuration().names;
    for (size_t i = 0; i < 6; ++i) {
      const auto split = command_names[i].find('/');
      command_handles.emplace_back(command_names[i].substr(0, split),
        command_names[i].substr(split + 1), &commands[i]);
    }
    for (size_t i = 0; i < 12; ++i) {
      const auto split = state_names[i].find('/');
      state_handles.emplace_back(state_names[i].substr(0, split),
        state_names[i].substr(split + 1), &states[i]);
    }
    std::vector<hardware_interface::LoanedCommandInterface> command_loans;
    std::vector<hardware_interface::LoanedStateInterface> state_loans;
    // Hardware is deliberately loaned in reverse order.
    for (auto it = command_handles.rbegin(); it != command_handles.rend(); ++it) {
      command_loans.emplace_back(*it);
    }
    for (auto it = state_handles.rbegin(); it != state_handles.rend(); ++it) {
      state_loans.emplace_back(*it);
    }
    controller.assign_interfaces(std::move(command_loans), std::move(state_loans));
    struct ReleaseLoans
    {
      CyberbotController & controller;
      ~ReleaseLoans() {controller.release_interfaces();}
    } release{controller};
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    auto source = std::make_shared<rclcpp::Node>("adapter_test_source");
    auto publisher = source->create_publisher<sensor_msgs::msg::Imu>(
      "/adapter_safety_test/imu", rclcpp::SensorDataQoS());
    auto velocity_publisher = source->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/adapter_safety_test/cmd_vel", rclcpp::QoS(1));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.add_node(source);
    diagnostic_msgs::msg::DiagnosticArray::SharedPtr diagnostic;
    auto status_subscription = source->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/adapter_safety_test/status", rclcpp::QoS(1),
      [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {diagnostic = msg;});
    auto expect_status = [&](const char * state, const char * reason, balance_result_t result) {
        diagnostic.reset();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!diagnostic && std::chrono::steady_clock::now() < deadline) {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        ASSERT_TRUE(diagnostic);
        ASSERT_EQ(diagnostic->status.size(), 1u);
        const auto & status = diagnostic->status.front();
        EXPECT_EQ(status.name, "/adapter_safety_test/balance");
        EXPECT_EQ(status.message, state);
        ASSERT_EQ(status.values.size(), 3u);
        EXPECT_EQ(status.values[0].key, "state");
        EXPECT_EQ(status.values[0].value, state);
        EXPECT_EQ(status.values[1].key, "reason");
        EXPECT_EQ(status.values[1].value, reason);
        EXPECT_EQ(status.values[2].key, "core_result");
        EXPECT_EQ(status.values[2].value, std::to_string(result));
        EXPECT_EQ(status.level, std::string(state) == "faulted" ?
          diagnostic_msgs::msg::DiagnosticStatus::ERROR :
          (std::string(state) == "unconfigured" || std::string(state) == "waiting_imu" ?
          diagnostic_msgs::msg::DiagnosticStatus::WARN : diagnostic_msgs::msg::DiagnosticStatus::OK));
      };
    expect_status("disabled", "none", BALANCE_OK);
    auto send_imu = [&]() {
        sensor_msgs::msg::Imu msg;
        msg.header.stamp = node->now();
        msg.orientation.w = std::cos(0.01);
        msg.orientation.y = std::sin(0.01);
        publisher->publish(msg);
        for (int i = 0; i < 10; ++i) {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      };
    auto step = [&](double future = 0.0) {
        return controller.update(node->now() + rclcpp::Duration::from_seconds(future),
          rclcpp::Duration::from_seconds(1.0 / 225.0));
      };
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("enabled", true)).successful);
    send_imu();
    step();
    EXPECT_DOUBLE_EQ(commands[4], 0.0);  // No accepted configuration.
    expect_status("unconfigured", "none", BALANCE_OK);
    std::vector<rclcpp::Parameter> gains;
    const std::array<std::string, 4> inputs = {
      "torque_mean", "torque_differential", "offset_mean", "height_differential"};
    const std::array<std::string, 12> names = {
      "body_position", "pitch", "body_velocity", "pitch_rate", "mean_offset", "mean_offset_rate",
      "yaw", "yaw_rate", "roll", "roll_rate", "differential_height", "differential_height_rate"};
    for (size_t row = 0; row < 4; ++row) {
      for (size_t col = 0; col < 12; ++col) {
        gains.emplace_back("lqr.k." + inputs[row] + "." + names[col],
          col == (row == 0 ? 1u : 6u) || (row == 0 && col == 2) ? 1.0 : 0.0);
      }
    }
    for (const auto & gain : gains) {ASSERT_TRUE(node->set_parameter(gain).successful);}
    step();
    EXPECT_DOUBLE_EQ(commands[4], 0.0);  // Trim is the bundle completion marker.
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0.0)).successful);
    step();
    expect_status("waiting_imu", "none", BALANCE_OK);
    send_imu();
    step();
    EXPECT_GT(std::abs(commands[4]), 1e-4);
    EXPECT_NEAR(commands[4], -commands[5], 1e-6);
    const double holding_torque = commands[4];
    // An abandoned partial transfer must not complete midway through a retry.
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter(gains.back().get_name(), 23.0)).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0.03)).successful);
    send_imu();
    for (const auto & gain : gains) {
      ASSERT_TRUE(node->set_parameter(gain).successful);
      step();
      EXPECT_NEAR(commands[4], holding_torque, 1e-5);
    }
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("balance_pitch_rad", 0.0)).successful);
    step();
    EXPECT_NEAR(commands[4], holding_torque, 1e-5);
    std::vector<rclcpp::Parameter> zero_bundle;
    for (const auto & gain : gains) {zero_bundle.emplace_back(gain.get_name(), 0.0);}
    zero_bundle.emplace_back("balance_pitch_rad", 0.0);
    EXPECT_FALSE(node->set_parameters_atomically(zero_bundle).successful);
    step();
    EXPECT_NEAR(commands[4], holding_torque, 1e-5);
    geometry_msgs::msg::TwistStamped velocity;
    velocity.header.stamp = node->now();
    velocity.twist.linear.x = 0.2;
    velocity_publisher->publish(velocity);
    send_imu();
    step();
    EXPECT_GT(std::abs(commands[4] - holding_torque), 0.05);
    velocity.header.stamp = node->now() - rclcpp::Duration::from_seconds(1.0);
    velocity_publisher->publish(velocity);
    send_imu();
    step();
    EXPECT_NEAR(commands[4], holding_torque, 1e-5);  // Expired source timestamp becomes zero.
    velocity.header.stamp = node->now() + rclcpp::Duration::from_seconds(1.0);
    velocity_publisher->publish(velocity);
    send_imu();
    step();
    EXPECT_NEAR(commands[4], holding_torque, 1e-5);  // Future commands are also ignored.
    expect_status("running", "none", BALANCE_OK);
    step(0.1);  // Freshness failure latches off.
    EXPECT_DOUBLE_EQ(commands[4], 0.0);
    expect_status("faulted", "stale_imu", BALANCE_OK);
    send_imu();
    step();
    EXPECT_DOUBLE_EQ(commands[4], 0.0);
    expect_status("faulted", "stale_imu", BALANCE_OK);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("enabled", false)).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("enabled", true)).successful);
    send_imu();
    step();
    EXPECT_GT(std::abs(commands[4]), 1e-4);
    // A full gain retry and standalone trim update must preserve the startup
    // convention in the realtime snapshot, not silently restore its default.
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("enabled", false)).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("enabled", true)).successful);
    states[1] = .1;
    states[7] = -.2;  // Model and logical RB rates have the same sign.
    balance_input_t input{};
    input.quaternion[0] = std::cos(.01f);
    input.quaternion[2] = std::sin(.01f);
    input.dt_s = BALANCE_SAMPLE_PERIOD_S;
    for (size_t i = 0; i < 6; ++i) {
      input.joint_position_rad[i] = cyberbot_controller::model_to_logical_position(i, states[2 * i]);
      input.joint_speed_rad_s[i] = cyberbot_controller::model_direction[i] * states[2 * i + 1];
    }
    balance_config_t config{};
    config.model_housing_compensation = model_housing;
    config.gains[BALANCE_PITCH] = config.gains[BALANCE_BODY_VELOCITY] = 1;
    for (size_t row = 1; row < 4; ++row) {config.gains[row * 12 + BALANCE_YAW] = 1;}
    balance_state_t core_state;
    balance_reset(&core_state);
    balance_output_t output;
    ASSERT_EQ(balance_step(&core_state, &config, &input, &output), BALANCE_OK);
    send_imu();
    step();
    EXPECT_NEAR(commands[4], -output.wheel_torque_nm[0], 1e-6);
    EXPECT_NEAR(commands[5], output.wheel_torque_nm[1], 1e-6);
    states[1] = std::numeric_limits<double>::quiet_NaN();
    step();
    EXPECT_DOUBLE_EQ(commands[4], 0.0);
    EXPECT_DOUBLE_EQ(commands[5], 0.0);
    for (size_t i = 0; i < 4; ++i) {EXPECT_DOUBLE_EQ(commands[i], states[2 * i]);}
    expect_status("faulted", "core_failure", BALANCE_ERROR_INPUT);
    ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    EXPECT_DOUBLE_EQ(commands[4], 0.0);
    expect_status("disabled", "none", BALANCE_ERROR_INPUT);
  }
  rclcpp::shutdown();
}
