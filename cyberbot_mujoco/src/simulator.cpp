#include "cyberbot_mujoco/runtime.hpp"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <csignal>
#include <future>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <cerrno>
#include <spawn.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

extern char ** environ;

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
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

class VideoEncoder
{
public:
  VideoEncoder(const std::string & path, int width, int height, double fps)
  : width_(width), height_(height), pixels_(static_cast<size_t>(width) * height * 3)
  {
    int descriptors[2];
    if (pipe(descriptors) != 0) {throw std::runtime_error("Cannot create FFmpeg pipe");}
    const std::string size = std::to_string(width) + "x" + std::to_string(height);
    const std::string rate = std::to_string(fps);
    std::vector<char *> arguments = {
      const_cast<char *>("ffmpeg"), const_cast<char *>("-loglevel"), const_cast<char *>("error"),
      const_cast<char *>("-y"), const_cast<char *>("-f"), const_cast<char *>("rawvideo"),
      const_cast<char *>("-pixel_format"), const_cast<char *>("rgb24"),
      const_cast<char *>("-video_size"), const_cast<char *>(size.c_str()),
      const_cast<char *>("-framerate"), const_cast<char *>(rate.c_str()),
      const_cast<char *>("-i"), const_cast<char *>("-"), const_cast<char *>("-vf"),
      const_cast<char *>("vflip"), const_cast<char *>("-an"), const_cast<char *>("-c:v"),
      const_cast<char *>("libx264"), const_cast<char *>("-preset"), const_cast<char *>("fast"),
      const_cast<char *>("-crf"), const_cast<char *>("18"), const_cast<char *>("-pix_fmt"),
      const_cast<char *>("yuv420p"), const_cast<char *>(path.c_str()), nullptr};
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, descriptors[0], STDIN_FILENO);
    posix_spawn_file_actions_addclose(&actions, descriptors[0]);
    posix_spawn_file_actions_addclose(&actions, descriptors[1]);
    const int spawn_result = posix_spawnp(
      &pid_, "ffmpeg", &actions, nullptr, arguments.data(), environ);
    posix_spawn_file_actions_destroy(&actions);
    if (spawn_result != 0) {
      close(descriptors[0]);
      close(descriptors[1]);
      throw std::runtime_error("Cannot start FFmpeg process");
    }
    close(descriptors[0]);
    stream_ = fdopen(descriptors[1], "wb");
    if (!stream_) {
      close(descriptors[1]);
      finish(false);
      throw std::runtime_error("Cannot open FFmpeg input stream");
    }
  }

  ~VideoEncoder() {finish(false);}

  void capture(const mjrRect & viewport, const mjrContext & context)
  {
    if (viewport.width != width_ || viewport.height != height_) {
      throw std::runtime_error("Video framebuffer size changed during recording");
    }
    mjr_readPixels(pixels_.data(), nullptr, viewport, &context);
    if (std::fwrite(pixels_.data(), 1, pixels_.size(), stream_) != pixels_.size()) {
      throw std::runtime_error("FFmpeg stopped while recording video");
    }
  }

  void finish(bool require_success = true)
  {
    if (stream_) {
      std::fclose(stream_);
      stream_ = nullptr;
    }
    if (pid_ <= 0) {return;}
    int status = 0;
    while (waitpid(pid_, &status, 0) < 0 && errno == EINTR) {}
    pid_ = -1;
    if (require_success && (!WIFEXITED(status) || WEXITSTATUS(status) != 0)) {
      throw std::runtime_error("FFmpeg could not encode the requested video");
    }
  }

private:
  int width_;
  int height_;
  std::vector<unsigned char> pixels_;
  FILE * stream_ = nullptr;
  pid_t pid_ = -1;
};

void draw_balance_overlay(
  Simulation & simulation, const BalanceDisplay & balance, const mjrRect & viewport,
  mjrContext * context)
{
  const auto * q = simulation.data()->xquat + 4 * simulation.base_body();
  const double pitch = std::asin(std::clamp(2.0 * (q[2] * q[0] - q[3] * q[1]), -1.0, 1.0));
  const double roll = std::atan2(
    2.0 * (q[0] * q[1] + q[2] * q[3]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
  char labels[256], values[256];
  std::snprintf(labels, sizeof(labels), "Balance\nReason\nCore result\nPitch / roll");
  std::snprintf(values, sizeof(values), "%s\n%s\n%s\n%.1f / %.1f deg",
    balance.state.c_str(), balance.reason.c_str(), balance.core_result.c_str(),
    pitch * 57.29577951308232, roll * 57.29577951308232);
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, labels, values, context);
}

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
  Viewer(
    Simulation & simulation, const BalanceDisplay & balance, const std::string & video_path,
    double video_fps, int width, int height)
  : simulation_(simulation), balance_(balance), video_path_(video_path), video_fps_(video_fps),
    video_width_(width), video_height_(height)
  {
    if (!glfwInit()) {throw std::runtime_error("GLFW initialization failed; use headless:=true");}
    if (!video_path.empty()) {glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);}
    window_ = glfwCreateWindow(width, height, "Cyberbot MuJoCo", nullptr, nullptr);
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
    if (!video_path.empty()) {mjr_resizeOffscreen(width, height, &context_);}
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

  bool render(bool capture_video = false)
  {
    if (glfwWindowShouldClose(window_)) {return false;}
    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
    mjv_updateScene(simulation_.model(), simulation_.data(), &option_, &perturb_, &camera_,
      mjCAT_ALL, &scene_);
    mjr_setBuffer(mjFB_WINDOW, &context_);
    mjr_render(viewport, &scene_, &context_);
    draw_balance_overlay(simulation_, balance_, viewport, &context_);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
      "Ctrl + left drag", "push selected body (max 60 N)", &context_);
    if (capture_video && !video_path_.empty()) {
      mjr_setBuffer(mjFB_OFFSCREEN, &context_);
      const mjrRect video_viewport{0, 0, video_width_, video_height_};
      mjr_render(video_viewport, &scene_, &context_);
      draw_balance_overlay(simulation_, balance_, video_viewport, &context_);
      if (!encoder_) {
        encoder_ = std::make_unique<VideoEncoder>(
          video_path_, video_width_, video_height_, video_fps_);
      }
      encoder_->capture(video_viewport, context_);
      mjr_setBuffer(mjFB_WINDOW, &context_);
    }
    glfwSwapBuffers(window_);
    glfwPollEvents();
    return true;
  }

  void finish_video() {if (encoder_) {encoder_->finish();}}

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
  std::string video_path_;
  double video_fps_ = 60.0;
  int video_width_ = 1200;
  int video_height_ = 900;
  std::unique_ptr<VideoEncoder> encoder_;
  double mouse_x_ = 0, mouse_y_ = 0;
  int force_body_ = -1;
};

class OffscreenRecorder
{
public:
  OffscreenRecorder(
    Simulation & simulation, const BalanceDisplay & balance, const std::string & video_path,
    double video_fps, int width, int height)
  : simulation_(simulation), balance_(balance), viewport_{0, 0, width, height}
  {
    try {
      display_ = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
      if (display_ == EGL_NO_DISPLAY) {display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);}
      EGLint major = 0, minor = 0;
      if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, &major, &minor) ||
        !eglBindAPI(EGL_OPENGL_API))
      {
        throw std::runtime_error("Cannot initialize an EGL OpenGL display");
      }
      const EGLint config_attributes[] = {
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_NONE};
      EGLConfig config = nullptr;
      EGLint count = 0;
      if (!eglChooseConfig(display_, config_attributes, &config, 1, &count) || count != 1) {
        throw std::runtime_error("Cannot select an EGL framebuffer configuration");
      }
      const EGLint surface_attributes[] = {EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE};
      surface_ = eglCreatePbufferSurface(display_, config, surface_attributes);
      context_egl_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
      if (surface_ == EGL_NO_SURFACE || context_egl_ == EGL_NO_CONTEXT ||
        !eglMakeCurrent(display_, surface_, surface_, context_egl_))
      {
        throw std::runtime_error("Cannot create an EGL offscreen context");
      }
      mjv_defaultCamera(&camera_);
      mjv_defaultOption(&option_);
      mjv_defaultScene(&scene_);
      mjr_defaultContext(&context_);
      mjv_makeScene(simulation_.model(), &scene_, 4000);
      scene_ready_ = true;
      mjr_makeContext(simulation_.model(), &context_, mjFONTSCALE_150);
      context_ready_ = true;
      camera_.type = mjCAMERA_TRACKING;
      camera_.trackbodyid = simulation_.base_body();
      camera_.distance = 1.3;
      camera_.azimuth = 130;
      camera_.elevation = -20;
      encoder_ = std::make_unique<VideoEncoder>(video_path, width, height, video_fps);
    } catch (...) {
      cleanup();
      throw;
    }
  }

  ~OffscreenRecorder() {cleanup();}

  void render()
  {
    mjv_updateScene(simulation_.model(), simulation_.data(), &option_, nullptr, &camera_,
      mjCAT_ALL, &scene_);
    mjr_render(viewport_, &scene_, &context_);
    draw_balance_overlay(simulation_, balance_, viewport_, &context_);
    encoder_->capture(viewport_, context_);
  }

  void finish_video() {encoder_->finish();}

private:
  void cleanup()
  {
    encoder_.reset();
    if (context_ready_) {mjr_freeContext(&context_);}
    if (scene_ready_) {mjv_freeScene(&scene_);}
    if (display_ != EGL_NO_DISPLAY) {
      eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      if (context_egl_ != EGL_NO_CONTEXT) {eglDestroyContext(display_, context_egl_);}
      if (surface_ != EGL_NO_SURFACE) {eglDestroySurface(display_, surface_);}
      eglTerminate(display_);
    }
    display_ = EGL_NO_DISPLAY;
    context_egl_ = EGL_NO_CONTEXT;
    surface_ = EGL_NO_SURFACE;
    context_ready_ = false;
    scene_ready_ = false;
  }

  Simulation & simulation_;
  const BalanceDisplay & balance_;
  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLContext context_egl_ = EGL_NO_CONTEXT;
  EGLSurface surface_ = EGL_NO_SURFACE;
  mjvCamera camera_{};
  mjvOption option_{};
  mjvScene scene_{};
  mjrContext context_{};
  mjrRect viewport_{};
  bool scene_ready_ = false;
  bool context_ready_ = false;
  std::unique_ptr<VideoEncoder> encoder_;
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
  const auto initial_qpos = node->declare_parameter("initial_qpos", std::vector<double>{});
  const auto initial_ctrl = node->declare_parameter("initial_ctrl", std::vector<double>{});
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
  const double stationary_start = node->declare_parameter("stationary_start_s", -1.0);
  const auto video_output = node->declare_parameter<std::string>("video_output", "");
  const double video_fps = node->declare_parameter("video_fps", 60.0);
  const int video_width = node->declare_parameter("video_width", 1200);
  const int video_height = node->declare_parameter("video_height", 900);
  const int substeps = node->declare_parameter("physics_substeps", physics_substeps);
  const int rate = node->declare_parameter("control_rate_hz", 225);
  const auto balance_name = node->declare_parameter<std::string>("balance_controller", "balance_controller");
  const auto controllers = node->declare_parameter<std::vector<std::string>>(
    "controllers", {"joint_state_broadcaster", "imu_sensor_broadcaster", "balance_controller"});
  if (path.empty() || urdf.empty() || !std::isfinite(duration) || duration < 0 ||
    substeps != physics_substeps || rate != 225 || disturbance_force.size() != 3 ||
    !std::isfinite(disturbance_start) || !std::isfinite(disturbance_duration) ||
    disturbance_duration < 0 ||
    !std::isfinite(video_fps) || video_fps <= 0 || video_fps > 240 ||
    video_width < 64 || video_height < 64 || video_width % 2 || video_height % 2 ||
    !std::all_of(disturbance_force.begin(), disturbance_force.end(), [](double value) {
      return std::isfinite(value) && std::abs(value) <= 60.0;
    }))
  {
    throw std::runtime_error(
            "Require valid paths, duration, disturbance, even video size, substeps 8 and 225 Hz");
  }
  if (!std::isfinite(stationary_start) ||
    (stationary_start >= 0 && (metrics_path.empty() || disturbance_start >= 0 ||
    duration - stationary_start < control_period)))
  {
    throw std::runtime_error("Stationary measurement requires a bounded, undisturbed metrics run");
  }
  Simulation simulation(path, initial_qpos, initial_ctrl);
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
  std::unique_ptr<OffscreenRecorder> offscreen_recorder;
  if (!headless) {
    viewer = std::make_unique<Viewer>(
      simulation, balance_display, video_output, video_fps, video_width, video_height);
  } else if (!video_output.empty()) {
    offscreen_recorder = std::make_unique<OffscreenRecorder>(
      simulation, balance_display, video_output, video_fps, video_width, video_height);
  }
  auto deadline = std::chrono::steady_clock::now();
  auto next_frame = deadline;
  double next_video_frame = simulation.data()->time;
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
  double maximum_pitch_rate = 0.0;
  double maximum_roll_rate = 0.0;
  double pitch_squared_integral = 0.0;
  double roll_squared_integral = 0.0;
  double pitch_rate_squared_integral = 0.0;
  double roll_rate_squared_integral = 0.0;
  double recovery_duration = 0.0;
  double quiet_since = -1.0;
  int pitch_rate_sign = 0;
  int roll_rate_sign = 0;
  int pitch_oscillations = 0;
  int roll_oscillations = 0;
  bool disturbance_applied = false;
  struct {
    size_t samples = 0;
    double start = 0.0, x = 0.0, y = 0.0, drift = 0.0, speed = 0.0, peak_speed = 0.0;
    double pitch_sum = 0.0, roll_sum = 0.0, peak_pitch = 0.0, peak_roll = 0.0;
    double pitch_rate_squared_sum = 0.0, roll_rate_squared_sum = 0.0;
  } stationary;
  RCLCPP_INFO(node->get_logger(), "MuJoCo running: 225 Hz, 8 substeps, namespace %s", ns.c_str());
  while (rclcpp::ok() && !stop_requested && (duration == 0 || simulation.data()->time < duration)) {
    loop_executor->spin_some();
    if (reset_requested) {
      if (stationary_start >= 0) {
        throw std::runtime_error("Reset invalidates the stationary measurement");
      }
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
      const double roll_rate = truth.twist.twist.angular.x;
      const double pitch_rate = truth.twist.twist.angular.y;
      if (stationary_start >= 0 && data->time >= stationary_start) {
        if (stationary.samples++ == 0) {
          stationary.start = data->time;
          stationary.x = previous_x;
          stationary.y = previous_y;
        }
        stationary.drift = std::max(stationary.drift,
          std::hypot(previous_x - stationary.x, previous_y - stationary.y));
        mjtNum world_velocity[6];
        mj_objectVelocity(simulation.model(), data, mjOBJ_XBODY, body, world_velocity, 0);
        stationary.speed = std::hypot(world_velocity[3], world_velocity[4]);
        stationary.peak_speed = std::max(stationary.peak_speed, stationary.speed);
        stationary.pitch_sum += pitch;
        stationary.roll_sum += roll;
        stationary.peak_pitch = std::max(stationary.peak_pitch, std::abs(pitch));
        stationary.peak_roll = std::max(stationary.peak_roll, std::abs(roll));
        stationary.pitch_rate_squared_sum += pitch_rate * pitch_rate;
        stationary.roll_rate_squared_sum += roll_rate * roll_rate;
      }
      maximum_pitch = std::max(maximum_pitch, std::abs(pitch));
      maximum_roll = std::max(maximum_roll, std::abs(roll));
      maximum_pitch_rate = std::max(maximum_pitch_rate, std::abs(pitch_rate));
      maximum_roll_rate = std::max(maximum_roll_rate, std::abs(roll_rate));
      const double disturbance_end = disturbance_start + disturbance_duration;
      if (disturbance_start >= 0 && simulation.data()->time >= disturbance_end) {
        recovery_duration += control_period;
        pitch_squared_integral += pitch * pitch * control_period;
        roll_squared_integral += roll * roll * control_period;
        pitch_rate_squared_integral += pitch_rate * pitch_rate * control_period;
        roll_rate_squared_integral += roll_rate * roll_rate * control_period;
        auto count_reversal = [](double rate, int & previous_sign, int & count) {
            if (std::abs(rate) < 0.1) {return;}
            const int sign = rate > 0 ? 1 : -1;
            if (previous_sign != 0 && sign != previous_sign) {++count;}
            previous_sign = sign;
          };
        count_reversal(pitch_rate, pitch_rate_sign, pitch_oscillations);
        count_reversal(roll_rate, roll_rate_sign, roll_oscillations);
        const bool quiet = std::abs(pitch) <= 0.017453292519943295 &&
          std::abs(roll) <= 0.017453292519943295 && std::abs(pitch_rate) <= 0.05 &&
          std::abs(roll_rate) <= 0.05 &&
          std::hypot(truth.twist.twist.linear.x, truth.twist.twist.linear.y) <= 0.02;
        if (quiet) {
          if (quiet_since < 0) {quiet_since = simulation.data()->time;}
        } else {
          quiet_since = -1.0;
        }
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
    if (!video_output.empty() && simulation.data()->time >= next_video_frame) {
      if (viewer && !viewer->render(true)) {break;}
      if (offscreen_recorder) {offscreen_recorder->render();}
      next_video_frame += 1.0 / video_fps;
    } else if (viewer && wall_now >= next_frame) {
      if (!viewer->render(false)) {break;}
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
  if (viewer) {viewer->finish_video();}
  if (offscreen_recorder) {offscreen_recorder->finish_video();}
  if (!metrics_path.empty()) {
    if (stationary_start >= 0 && (stationary.samples < 2 || simulation.data()->time < duration)) {
      throw std::runtime_error("Stationary measurement did not complete");
    }
    std::ofstream output(metrics_path);
    if (!output) {throw std::runtime_error("Cannot write simulation metrics: " + metrics_path);}
    const double disturbance_end = disturbance_start + disturbance_duration;
    const double quiet_duration = quiet_since < 0 ? 0.0 : simulation.data()->time - quiet_since;
    const bool settled = quiet_duration >= 0.5;
    const double settling_time = settled ? quiet_since - disturbance_end : recovery_duration;
    const double metric_duration = std::max(recovery_duration, control_period);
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
           << ",\n  \"settled\": " << (settled ? "true" : "false")
           << ",\n  \"settling_time_s\": " << std::max(0.0, settling_time)
           << ",\n  \"quiet_duration_s\": " << quiet_duration
           << ",\n  \"maximum_pitch_rad\": " << maximum_pitch
           << ",\n  \"maximum_roll_rad\": " << maximum_roll
           << ",\n  \"maximum_pitch_rate_rad_s\": " << maximum_pitch_rate
           << ",\n  \"maximum_roll_rate_rad_s\": " << maximum_roll_rate
           << ",\n  \"pitch_rms_rad\": " << std::sqrt(pitch_squared_integral / metric_duration)
           << ",\n  \"roll_rms_rad\": " << std::sqrt(roll_squared_integral / metric_duration)
           << ",\n  \"pitch_rate_rms_rad_s\": "
           << std::sqrt(pitch_rate_squared_integral / metric_duration)
           << ",\n  \"roll_rate_rms_rad_s\": "
           << std::sqrt(roll_rate_squared_integral / metric_duration)
           << ",\n  \"pitch_oscillation_count\": " << pitch_oscillations
           << ",\n  \"roll_oscillation_count\": " << roll_oscillations
           << ",\n  \"controller_state\": \"" << balance_display.state
           << "\",\n  \"controller_reason\": \"" << balance_display.reason << '"';
    if (stationary_start >= 0) {
      const auto count = static_cast<double>(stationary.samples);
      output << ",\n  \"stationary\": {\n"
             << "    \"samples\": " << stationary.samples
             << ",\n    \"start_s\": " << stationary.start
             << ",\n    \"end_s\": " << simulation.data()->time
             << ",\n    \"maximum_drift_m\": " << stationary.drift
             << ",\n    \"final_speed_m_s\": " << stationary.speed
             << ",\n    \"maximum_speed_m_s\": " << stationary.peak_speed
             << ",\n    \"mean_pitch_rad\": " << stationary.pitch_sum / count
             << ",\n    \"mean_roll_rad\": " << stationary.roll_sum / count
             << ",\n    \"maximum_pitch_rad\": " << stationary.peak_pitch
             << ",\n    \"maximum_roll_rad\": " << stationary.peak_roll
             << ",\n    \"pitch_rate_rms_rad_s\": " << std::sqrt(stationary.pitch_rate_squared_sum / count)
             << ",\n    \"roll_rate_rms_rad_s\": " << std::sqrt(stationary.roll_rate_squared_sum / count)
             << "\n  }";
    }
    output << "\n}\n";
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
  std::signal(SIGPIPE, SIG_IGN);
  int result = 0;
  try {result = cyberbot_mujoco::run();} catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("simulator"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
