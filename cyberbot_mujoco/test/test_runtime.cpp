#include "cyberbot_mujoco/runtime.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <hardware_interface/component_parser.hpp>

namespace
{
void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

std::string description()
{
  using namespace cyberbot_mujoco;
  std::string xml = "<robot name='test'><link name='base'/>";
  for (const auto * name : joint_names) {
    xml += std::string("<link name='") + name + "_link'/><joint name='" + name +
      "' type='continuous'><parent link='base'/><child link='" + name + "_link'/></joint>";
  }
  xml += "<ros2_control name='MujocoSystem' type='system'>"
    "<hardware><plugin>cyberbot_mujoco/MujocoSystem</plugin></hardware>";
  for (size_t i = 0; i < joint_names.size(); ++i) {
    xml += std::string("<joint name='") + joint_names[i] + "'>";
    for (const auto * state : {"position", "velocity", "effort"}) {
      xml += std::string("<state_interface name='") + state + "'/>";
    }
    if (i < 4 || i >= 8) {
      xml += std::string("<command_interface name='") + (i < 4 ? "position" : "effort") + "'/>";
    }
    xml += "</joint>";
  }
  xml += "<sensor name='imu'>";
  for (const auto * name : imu_interfaces) {
    xml += std::string("<state_interface name='") + name + "'/>";
  }
  return xml + "</sensor></ros2_control></robot>";
}
}  // namespace

// Deliberately independent of ROS discovery. Pass a generated MJCF as the sole argument.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    require(argc >= 2, "Usage: test_runtime generated-model.xml");
    using namespace cyberbot_mujoco;
    Simulation simulation(argv[1]);
    MujocoSystem system(simulation);
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(description())[0];
    params.clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    require(system.init(params) == hardware_interface::CallbackReturn::SUCCESS, "System init failed");
    auto states = system.on_export_state_interfaces();
    auto commands = system.on_export_command_interfaces();
    require(states.size() == 40 && commands.size() == 6, "Wrong interface counts");
    const auto period = rclcpp::Duration::from_seconds(control_period);
    const rclcpp::Time time(0, 0, RCL_ROS_TIME);
    auto * model = simulation.model();
    auto * data = simulation.data();
    const int joint = mj_name2id(model, mjOBJ_JOINT, "joint_left_front");
    const int actuator = mj_name2id(model, mjOBJ_ACTUATOR, "joint_left_front");
    const int address = model->jnt_qposadr[joint];
    require(address >= 7 && model->jnt_dofadr[joint] != address, "Free-base addressing not exercised");
    const double initial = data->qpos[address];
    require(commands[0]->set_value(initial + 0.4), "Cannot set servo command");
    require(commands[4]->set_value(100.0), "Cannot set wheel command");
    require(commands[5]->set_value(std::numeric_limits<double>::quiet_NaN()), "Cannot set NaN");
    require(system.write(time, period) == hardware_interface::return_type::OK, "Write failed");
    require(data->time == 0 && data->qpos[address] == initial, "Write stepped or teleported physics");
    require(std::abs(data->ctrl[actuator] - initial - 30.0 * period.seconds()) < 1e-10, "Servo slew not bounded");
    require(data->ctrl[mj_name2id(model, mjOBJ_ACTUATOR, "wheel_left")] == 4, "Wheel torque not limited");
    require(data->ctrl[mj_name2id(model, mjOBJ_ACTUATOR, "wheel_right")] == 0, "NaN wheel not safe");
    simulation.step();
    require(std::abs(data->time - control_period) < 1e-12, "Wrong substep contract");
    require(std::abs(data->qpos[address] - initial) > 1e-8, "Servo did not move dynamic model");
    require(system.read(time, period) == hardware_interface::return_type::OK, "Read failed");
    for (const auto & state : states) {
      require(std::isfinite(state->get_optional().value()), "Non-finite exported state");
    }
    const double before_reset = data->time;
    simulation.reset();
    system.clear_commands();
    require(data->time == before_reset, "Reset rewound clock");
    require(std::abs(data->qpos[address] - initial) < 1e-12, "Reset missed neutral keyframe");
    require(data->ctrl[actuator] == initial, "Reset did not restore neutral servo hold");
    require(commands[4]->get_optional().value() == 0, "Reset retained wheel torque");
    // Rotate the whole robot and assign body-local angular velocity. Sensor output
    // must remain body-local, not be rotated into world coordinates a second time.
    data->qpos[3] = std::cos(0.3);
    data->qpos[4] = 0;
    data->qpos[5] = 0;
    data->qpos[6] = std::sin(0.3);
    data->qvel[3] = 0.3;
    data->qvel[4] = -0.7;
    data->qvel[5] = 1.2;
    simulation.forward();
    const auto imu = simulation.imu();
    require(std::abs(imu[2] - std::sin(0.3)) < 1e-10, "IMU quaternion ordering wrong");
    require(std::abs(imu[4] - 0.3) < 1e-10 && std::abs(imu[5] + 0.7) < 1e-10 &&
      std::abs(imu[6] - 1.2) < 1e-10, "IMU gyro is not body-local radians/second");
    simulation.reset();
    system.clear_commands();
    for (int i = 0; i < 225; ++i) {
      (void)system.write(time, period);
      simulation.step();
      require(system.read(time, period) == hardware_interface::return_type::OK, "Open-loop dynamics failed");
    }
    std::cout << "Runtime interfaces, finite-gain dynamics, limits, reset and IMU passed\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
