#include "cyberbot_mujoco/runtime.hpp"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <csignal>
#include <future>
#include <fstream>
#include <iomanip>
#include <thread>
#include <utility>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <controller_manager/controller_manager.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace cyberbot_mujoco
{
namespace
{
volatile std::sig_atomic_t stop_requested = 0;

struct BalanceDisplay
{
  std::string state{"waiting"};
  std::string reason{"none"};
  std::string core_result{"0"};
};

// The only customization of ResourceManager is direct, non-plugin hardware import.
class SimulationResources final : public hardware_interface::ResourceManager
{
public:
  SimulationResources(
    const hardware_interface::ResourceManagerParams & params,
    std::unique_ptr<MujocoSystem> system,
    const hardware_interface::HardwareInfo & info)
  : ResourceManager(params, false)
  {
    hardware_interface::HardwareComponentParams component;
    component.hardware_info = info;
    component.clock = params.clock;
    component.logger = params.logger;
    component.node_namespace = params.node_namespace;
    // No executor: this hardware must never create ROS clients or callbacks.
    import_component(std::move(system), component);
    if (state_interface_keys().size() != 40 || command_interface_keys().size() != 6) {
      throw std::runtime_error("Failed to import MuJoCo hardware interfaces");
    }
    rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    if (set_component_state(info.name, active) != hardware_interface::return_type::OK) {
      throw std::runtime_error("Cannot activate MuJoCo hardware");
    }
    components_are_loaded_and_initialized_ = true;
  }
};

class Viewer
{
public:
  Viewer(Simulation & simulation, const BalanceDisplay & balance)
  : simulation_(simulation), balance_(balance)
  {
    if (!glfwInit()) {throw std::runtime_error("GLFW initialization failed; use headless:=true");}
    window_ = glfwCreateWindow(1200, 900, "Cyberbot MuJoCo", nullptr, nullptr);
    if (!window_) {
      glfwTerminate();
      throw std::runtime_error("GLFW window creation failed");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0);
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&option_);
    mjv_defaultPerturb(&perturb_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    mjv_makeScene(simulation_.model(), &scene_, 4000);
    mjr_makeContext(simulation_.model(), &context_, mjFONTSCALE_150);
    camera_.type = mjCAMERA_TRACKING;
    camera_.trackbodyid = simulation_.base_body();
    camera_.distance = 1.3;
    camera_.azimuth = 130;
    camera_.elevation = -20;
    glfwSetWindowUserPointer(window_, this);
    glfwSetScrollCallback(window_, [](GLFWwindow * window, double, double y) {
      auto & self = *static_cast<Viewer *>(glfwGetWindowUserPointer(window));
      mjv_moveCamera(self.simulation_.model(), mjMOUSE_ZOOM, 0, -0.05 * y,
        &self.camera_);
    });
    glfwSetMouseButtonCallback(window_, [](GLFWwindow * window, int button, int action, int mods) {
      auto & self = *static_cast<Viewer *>(glfwGetWindowUserPointer(window));
      if (button != GLFW_MOUSE_BUTTON_LEFT || !(mods & GLFW_MOD_CONTROL)) {return;}
      if (action == GLFW_RELEASE) {
        self.perturb_.active = 0;
        return;
      }
      double x, y;
      int width, height;
      glfwGetCursorPos(window, &x, &y);
      glfwGetWindowSize(window, &width, &height);
      self.mouse_x_ = x;
      self.mouse_y_ = y;
      mjtNum point[3];
      int geom = -1, flex = -1, skin = -1;
      const int body = mjv_select(
        self.simulation_.model(), self.simulation_.data(), &self.option_,
        static_cast<mjtNum>(width) / std::max(1, height),
        x / std::max(1, width), (height - y) / std::max(1, height),
        &self.scene_, point, &geom, &flex, &skin);
      if (body <= 0 || self.simulation_.model()->body_dofnum[body] == 0) {
        self.perturb_.active = 0;
        self.perturb_.select = 0;
        return;
      }
      self.perturb_.select = body;
      self.perturb_.skinselect = -1;
      mjtNum offset[3];
      mju_sub3(offset, point, self.simulation_.data()->xpos + 3 * body);
      mju_mulMatTVec(
        self.perturb_.localpos, self.simulation_.data()->xmat + 9 * body, offset, 3, 3);
      self.perturb_.active = mjPERT_TRANSLATE;
      mjv_initPerturb(
        self.simulation_.model(), self.simulation_.data(), &self.scene_, &self.perturb_);
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow * window, double x, double y) {
      auto & self = *static_cast<Viewer *>(glfwGetWindowUserPointer(window));
      int width, height;
      glfwGetWindowSize(window, &width, &height);
      const double dx = (x - self.mouse_x_) / std::max(1, height);
      const double dy = (y - self.mouse_y_) / std::max(1, height);
      self.mouse_x_ = x;
      self.mouse_y_ = y;
      const bool left = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
      const bool right = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
      const bool control = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
      if (left && control && self.perturb_.active) {
        mjv_movePerturb(self.simulation_.model(), self.simulation_.data(), mjMOUSE_MOVE_V,
          dx, dy, &self.scene_, &self.perturb_);
      } else if (left || right) {
        mjv_moveCamera(self.simulation_.model(), right ? mjMOUSE_MOVE_V : mjMOUSE_ROTATE_V,
          dx, dy, &self.camera_);
      }
    });
  }

  ~Viewer()
  {
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
  }

  bool render()
  {
    if (glfwWindowShouldClose(window_)) {return false;}
    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
    mjv_updateScene(simulation_.model(), simulation_.data(), &option_, &perturb_, &camera_,
      mjCAT_ALL, &scene_);
    mjr_render(viewport, &scene_, &context_);
    const auto * q = simulation_.data()->xquat + 4 * simulation_.base_body();
    const double pitch = std::asin(std::clamp(2.0 * (q[2] * q[0] - q[3] * q[1]), -1.0, 1.0));
    const double roll = std::atan2(
      2.0 * (q[0] * q[1] + q[2] * q[3]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
    char labels[256], values[256];
    std::snprintf(labels, sizeof(labels),
      "Balance\nReason\nCore result\nPitch / roll\n\nCtrl + left drag");
    std::snprintf(values, sizeof(values), "%s\n%s\n%s\n%.1f / %.1f deg\n\npush selected body (max 60 N)",
      balance_.state.c_str(), balance_.reason.c_str(), balance_.core_result.c_str(),
      pitch * 57.29577951308232, roll * 57.29577951308232);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
      labels, values, &context_);
    glfwSwapBuffers(window_);
    glfwPollEvents();
    return true;
  }

  void apply_force()
  {
    auto * data = simulation_.data();
    if (force_body_ > 0) {mju_zero(data->xfrc_applied + 6 * force_body_, 6);}
    force_body_ = -1;
    if (!perturb_.active || perturb_.select <= 0) {return;}
    mjv_applyPerturbForce(simulation_.model(), data, &perturb_);
    auto * wrench = data->xfrc_applied + 6 * perturb_.select;
    for (const auto [offset, limit] : {std::pair{0, 60.0}, std::pair{3, 10.0}}) {
      const double norm = mju_norm3(wrench + offset);
      if (norm > limit) {mju_scl3(wrench + offset, wrench + offset, limit / norm);}
    }
    force_body_ = perturb_.select;
  }

private:
  Simulation & simulation_;
  const BalanceDisplay & balance_;
  GLFWwindow * window_ = nullptr;
  mjvCamera camera_{};
  mjvOption option_{};
  mjvPerturb perturb_{};
  mjvScene scene_{};
  mjrContext context_{};
  double mouse_x_ = 0, mouse_y_ = 0;
  int force_body_ = -1;
};

// CM switch services block until update() processes the request. Its executor owns
// the manager and controller nodes; controllers exchange samples through RT buffers.
class ManagerExecutor
{
public:
  ManagerExecutor(
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor,
    const std::shared_ptr<rclcpp::Node> & manager) : executor_(std::move(executor))
  {
    executor_->add_node(manager);
    thread_ = std::thread([this] {
      try {executor_->spin();} catch (const std::exception & e) {
        RCLCPP_ERROR(rclcpp::get_logger("simulator"), "Manager executor: %s", e.what());
      }
    });
  }
  ~ManagerExecutor()
  {
    stop();
  }
  void stop()
  {
    executor_->cancel();
    if (thread_.joinable()) {thread_.join();}
  }
private:
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
};
}  // namespace

int run()
{
  auto node = std::make_shared<rclcpp::Node>("simulator", "/sim");
  const std::string ns = node->declare_parameter<std::string>("namespace", node->get_namespace());
  if (ns != node->get_namespace() || (ns != "/sim" && ns.rfind("/sim/", 0) != 0)) {
    throw std::runtime_error("Use a ROS namespace under /sim and a matching namespace parameter");
  }
  const auto path = node->declare_parameter<std::string>("model_path", "");
  const auto urdf = node->declare_parameter<std::string>("robot_description", "");
  const bool headless = node->declare_parameter("headless", false);
  const bool realtime = node->declare_parameter("realtime", true);
  bool paused = node->declare_parameter("paused", false);
  const double duration = node->declare_parameter("duration_s", 0.0);
  const double disturbance_start = node->declare_parameter("disturbance_start_s", -1.0);
  const double disturbance_duration = node->declare_parameter("disturbance_duration_s", 0.08);
  const auto disturbance_force = node->declare_parameter<std::vector<double>>(
    "disturbance_force_n", {0.0, 0.0, 0.0});
  const auto metrics_path = node->declare_parameter<std::string>("metrics_path", "");
  const int substeps = node->declare_parameter("physics_substeps", physics_substeps);
  const int rate = node->declare_parameter("control_rate_hz", 225);
  const auto balance_name = node->declare_parameter<std::string>("balance_controller", "balance_controller");
  const auto controllers = node->declare_parameter<std::vector<std::string>>(
    "controllers", {"joint_state_broadcaster", "imu_sensor_broadcaster", "balance_controller"});
  if (path.empty() || urdf.empty() || !std::isfinite(duration) || duration < 0 ||
    substeps != physics_substeps || rate != 225 || disturbance_force.size() != 3 ||
    !std::isfinite(disturbance_start) || !std::isfinite(disturbance_duration) ||
    disturbance_duration < 0 ||
    !std::all_of(disturbance_force.begin(), disturbance_force.end(), [](double value) {
      return std::isfinite(value) && std::abs(value) <= 60.0;
    }))
  {
    throw std::runtime_error(
            "Require valid paths, duration, 3D disturbance <= 60 N, substeps 8 and 225 Hz");
  }
  Simulation simulation(path);
  // Jazzy treats a zero update timestamp as an unavailable simulation clock.
  simulation.data()->time = control_period;
  const auto hardware = hardware_interface::parse_control_resources_from_urdf(urdf);
  if (hardware.size() != 1 || hardware[0].type != "system") {
    throw std::runtime_error("Simulation URDF must contain exactly one ros2_control system");
  }
  auto system = std::make_unique<MujocoSystem>(simulation);
  auto * bridge = system.get();
  auto loop_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto callback_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  loop_executor->add_node(node);
  hardware_interface::ResourceManagerParams params;
  params.robot_description = urdf;
  params.clock = node->get_clock();
  params.logger = node->get_logger();
  params.update_rate = 225;
  params.node_namespace = ns;
  params.handle_exceptions = false;
  auto resources = std::make_unique<SimulationResources>(params, std::move(system), hardware[0]);
  auto * resource_manager = resources.get();
  auto options = controller_manager::get_cm_node_options();
  options.arguments({"--ros-args", "-r", "__node:=controller_manager", "-r", "__ns:=" + ns});
  options.parameter_overrides({rclcpp::Parameter("update_rate", 225), rclcpp::Parameter("use_sim_time", true)});
  auto manager = std::make_shared<controller_manager::ControllerManager>(
    std::move(resources), callback_executor, "controller_manager", ns, options);
  if (manager->get_update_rate() != 225) {throw std::runtime_error("Controller manager must run at 225 Hz");}
  auto clock_pub = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(1));
  auto truth_pub = node->create_publisher<nav_msgs::msg::Odometry>("truth/odom", rclcpp::SensorDataQoS());
  BalanceDisplay balance_display;
  auto status_sub = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    balance_name + "/status", rclcpp::QoS(1),
    [&balance_display](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      if (message->status.empty()) {return;}
      const auto & status = message->status.front();
      balance_display.state = status.message;
      for (const auto & value : status.values) {
        if (value.key == "state") {balance_display.state = value.value;}
        else if (value.key == "reason") {balance_display.reason = value.value;}
        else if (value.key == "core_result") {balance_display.core_result = value.value;}
      }
      if (balance_display.reason == "core_failure" && balance_display.core_result == "4") {
        balance_display.reason = "attitude";
      }
    });
  const auto period = rclcpp::Duration::from_seconds(control_period);
  auto now = [&] {
      return rclcpp::Time(static_cast<int64_t>(std::llround(simulation.data()->time * 1e9)), RCL_ROS_TIME);
    };
  auto publish_clock = [&] {
      rosgraph_msgs::msg::Clock message;
      message.clock = now();
      clock_pub->publish(message);
    };
  publish_clock();
  manager->read(now(), period);
  for (const auto & name : controllers) {
    auto controller = manager->load_controller(name);
    if (!controller) {throw std::runtime_error("Cannot load controller " + name);}
    if (name == balance_name) {
      const auto result = controller->get_node()->set_parameter(
        rclcpp::Parameter("enabled", true));
      if (!result.successful) {throw std::runtime_error("Cannot set startup balance state");}
    }
    if (manager->configure_controller(name) != controller_interface::return_type::OK) {
      throw std::runtime_error("Cannot configure controller " + name);
    }
  }
  // This guard is destroyed before the manager/hardware, including on exceptions.
  ManagerExecutor manager_executor(callback_executor, manager);
  auto synchronize_clock = [&] {
      publish_clock();
      const auto timeout = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (rclcpp::ok()) {
        bool ready = true;
        for (const auto & spec : manager->get_loaded_controllers()) {
          ready &= spec.c->get_node()->now().nanoseconds() >= now().nanoseconds();
        }
        if (ready) {return;}
        if (std::chrono::steady_clock::now() >= timeout) {
          throw std::runtime_error("Controllers must receive /clock with use_sim_time=true");
        }
        publish_clock();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    };
  auto switch_controllers = [&](const std::vector<std::string> & activate,
      const std::vector<std::string> & deactivate) {
      auto future = std::async(std::launch::async, [&] {
        return manager->switch_controller(activate, deactivate, 2, true,
          rclcpp::Duration::from_seconds(5));
      });
      while (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
        manager->read(now(), period);
        if (manager->update(now(), period) != controller_interface::return_type::OK) {
          throw std::runtime_error("Controller update failed during lifecycle switch");
        }
        manager->write(now(), period);
        loop_executor->spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (future.get() != controller_interface::return_type::OK) {
        throw std::runtime_error("Controller switch failed");
      }
    };
  synchronize_clock();
  switch_controllers(controllers, {});
  bool reset_requested = false;
  using Trigger = std_srvs::srv::Trigger;
  auto reset = node->create_service<Trigger>("~/reset", [&](
      Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    reset_requested = true;
    response->success = true;
    response->message = "Reset queued; balance will be disabled and require explicit re-enable";
  });
  auto pause = node->create_service<Trigger>("~/pause", [&](
      Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    paused = true;
    response->success = true;
    response->message = "Paused";
  });
  auto resume = node->create_service<Trigger>("~/resume", [&](
      Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    paused = false;
    response->success = true;
    response->message = "Resumed";
  });
  std::unique_ptr<Viewer> viewer;
  if (!headless) {viewer = std::make_unique<Viewer>(simulation, balance_display);}
  auto deadline = std::chrono::steady_clock::now();
  auto next_frame = deadline;
  const auto wall_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(control_period));
  const int base_body = simulation.base_body();
  const auto * initial_position = simulation.data()->xpos + 3 * base_body;
  const double initial_x = initial_position[0];
  const double initial_y = initial_position[1];
  double previous_x = initial_x;
  double previous_y = initial_y;
  double path_length = 0.0;
  double maximum_displacement = 0.0;
  double maximum_pitch = 0.0;
  double maximum_roll = 0.0;
  double last_unsettled_time = disturbance_start + disturbance_duration;
  bool disturbance_applied = false;
  RCLCPP_INFO(node->get_logger(), "MuJoCo running: 225 Hz, 8 substeps, namespace %s", ns.c_str());
  while (rclcpp::ok() && !stop_requested && (duration == 0 || simulation.data()->time < duration)) {
    loop_executor->spin_some();
    if (reset_requested) {
      reset_requested = false;
      bool reactivate = false;
      for (const auto & spec : manager->get_loaded_controllers()) {
        if (spec.info.name == balance_name) {
          const auto result = spec.c->get_node()->set_parameter(rclcpp::Parameter("enabled", false));
          if (!result.successful) {throw std::runtime_error("Cannot disable balance for reset");}
          reactivate = spec.c->get_lifecycle_state().id() ==
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
        }
      }
      if (reactivate) {switch_controllers({}, {balance_name});}
      simulation.reset();
      // Never rewind /clock. A new epoch also rejects pre-reset command/IMU timestamps
      // when the balance controller is reactivated.
      simulation.data()->time += control_period;
      bridge->clear_commands();
      synchronize_clock();
      manager->read(now(), period);
      if (reactivate) {switch_controllers({balance_name}, {});}
      bridge->clear_commands();
      deadline = std::chrono::steady_clock::now();
    }
    if (!paused) {
      publish_clock();
      manager->read(now(), period);
      if (manager->update(now(), period) != controller_interface::return_type::OK) {
        throw std::runtime_error("Controller update failed");
      }
      manager->write(now(), period);
      if (viewer) {viewer->apply_force();}
      auto * base_wrench = simulation.data()->xfrc_applied + 6 * base_body;
      const bool disturbing = disturbance_start >= 0 &&
        simulation.data()->time >= disturbance_start &&
        simulation.data()->time < disturbance_start + disturbance_duration;
      if (disturbing) {
        for (size_t axis = 0; axis < 3; ++axis) {base_wrench[axis] += disturbance_force[axis];}
        disturbance_applied = true;
      }
      simulation.step();
      for (size_t axis = 0; axis < 3; ++axis) {base_wrench[axis] -= disturbing ? disturbance_force[axis] : 0.0;}
      nav_msgs::msg::Odometry truth;
      truth.header.stamp = now();
      truth.header.frame_id = "world";
      truth.child_frame_id = "base";
      const auto * data = simulation.data();
      const int body = simulation.base_body();
      truth.pose.pose.position.x = data->xpos[3 * body];
      truth.pose.pose.position.y = data->xpos[3 * body + 1];
      truth.pose.pose.position.z = data->xpos[3 * body + 2];
      truth.pose.pose.orientation.w = data->xquat[4 * body];
      truth.pose.pose.orientation.x = data->xquat[4 * body + 1];
      truth.pose.pose.orientation.y = data->xquat[4 * body + 2];
      truth.pose.pose.orientation.z = data->xquat[4 * body + 3];
      mjtNum velocity[6];
      mj_objectVelocity(simulation.model(), data, mjOBJ_BODY, body, velocity, 1);
      truth.twist.twist.angular.x = velocity[0];
      truth.twist.twist.angular.y = velocity[1];
      truth.twist.twist.angular.z = velocity[2];
      truth.twist.twist.linear.x = velocity[3];
      truth.twist.twist.linear.y = velocity[4];
      truth.twist.twist.linear.z = velocity[5];
      truth_pub->publish(truth);
      const double dx = truth.pose.pose.position.x - previous_x;
      const double dy = truth.pose.pose.position.y - previous_y;
      path_length += std::hypot(dx, dy);
      previous_x = truth.pose.pose.position.x;
      previous_y = truth.pose.pose.position.y;
      maximum_displacement = std::max(maximum_displacement,
        std::hypot(previous_x - initial_x, previous_y - initial_y));
      const auto & q = truth.pose.pose.orientation;
      const double pitch = std::asin(std::clamp(
        2.0 * (q.y * q.w - q.z * q.x), -1.0, 1.0));
      const double roll = std::atan2(
        2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
      maximum_pitch = std::max(maximum_pitch, std::abs(pitch));
      maximum_roll = std::max(maximum_roll, std::abs(roll));
      if (simulation.data()->time >= disturbance_start + disturbance_duration &&
        (std::abs(pitch) > 0.017453292519943295 || std::abs(roll) > 0.017453292519943295 ||
        std::hypot(truth.twist.twist.linear.x, truth.twist.twist.linear.y) > 0.02))
      {
        last_unsettled_time = simulation.data()->time;
      }
    } else {
      // Lifecycle switches still need an update tick while physical time is frozen.
      const auto frozen = rclcpp::Duration::from_seconds(0.0);
      manager->read(now(), frozen);
      if (manager->update(now(), frozen) != controller_interface::return_type::OK) {
        throw std::runtime_error("Paused controller management update failed");
      }
      manager->write(now(), frozen);
    }
    const auto wall_now = std::chrono::steady_clock::now();
    if (viewer && wall_now >= next_frame) {
      if (!viewer->render()) {break;}
      next_frame = wall_now + std::chrono::milliseconds(16);
    }
    if (realtime && !paused) {
      deadline += wall_period;
      std::this_thread::sleep_until(deadline);
      if (wall_now - deadline > std::chrono::milliseconds(100)) {deadline = wall_now;}
    } else if (paused) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      deadline = std::chrono::steady_clock::now();
    }
  }
  if (!metrics_path.empty()) {
    std::ofstream output(metrics_path);
    if (!output) {throw std::runtime_error("Cannot write simulation metrics: " + metrics_path);}
    const double disturbance_end = disturbance_start + disturbance_duration;
    output << std::setprecision(17)
           << "{\n  \"disturbance_applied\": " << (disturbance_applied ? "true" : "false")
           << ",\n  \"disturbance_impulse_ns\": "
           << disturbance_duration * std::sqrt(
      disturbance_force[0] * disturbance_force[0] + disturbance_force[1] * disturbance_force[1] +
      disturbance_force[2] * disturbance_force[2])
           << ",\n  \"path_length_m\": " << path_length
           << ",\n  \"final_displacement_m\": "
           << std::hypot(previous_x - initial_x, previous_y - initial_y)
           << ",\n  \"maximum_displacement_m\": " << maximum_displacement
           << ",\n  \"settling_time_s\": "
           << std::max(0.0, last_unsettled_time - disturbance_end)
           << ",\n  \"maximum_pitch_rad\": " << maximum_pitch
           << ",\n  \"maximum_roll_rad\": " << maximum_roll
           << ",\n  \"controller_state\": \"" << balance_display.state
           << "\",\n  \"controller_reason\": \"" << balance_display.reason << "\"\n}\n";
  }
  manager_executor.stop();
  manager->shutdown_controllers();
  bridge->clear_commands();
  resource_manager->shutdown_components();
  return 0;
}
}  // namespace cyberbot_mujoco

int main(int argc, char ** argv)
{
  // ROS's asynchronous shutdown callback also shuts hardware down. Defer context
  // shutdown to the owner thread so lifecycle transitions cannot race mj_step.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {cyberbot_mujoco::stop_requested = 1;});
  std::signal(SIGTERM, [](int) {cyberbot_mujoco::stop_requested = 1;});
  int result = 0;
  try {result = cyberbot_mujoco::run();} catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("simulator"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
