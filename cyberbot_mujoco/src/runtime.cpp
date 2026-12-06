#include "cyberbot_mujoco/runtime.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace cyberbot_mujoco
{
namespace
{
int named(const mjModel * model, mjtObj type, const char * name)
{
  const int id = mj_name2id(model, type, name);
  if (id < 0) {throw std::runtime_error(std::string("Missing MuJoCo object: ") + name);}
  return id;
}
}  // namespace

Simulation::Simulation(const std::string & path,
  std::vector<double> initial_qpos, std::vector<double> initial_ctrl)
: initial_qpos_(std::move(initial_qpos)), initial_ctrl_(std::move(initial_ctrl))
{
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
    mj_parseXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) {throw std::runtime_error(error);}
  auto * body = mjs_findBody(spec.get(), "base");
  if (!body) {throw std::runtime_error("Model has no base body");}
  auto * site = mjs_addSite(body, nullptr);
  mjs_setName(site->element, "runtime_imu_site");
  site->size[0] = 0.001;
  const std::array<mjtSensor, 3> types = {mjSENS_FRAMEQUAT, mjSENS_GYRO, mjSENS_ACCELEROMETER};
  const std::array<const char *, 3> names = {"runtime_orientation", "runtime_gyro", "runtime_accel"};
  for (size_t i = 0; i < types.size(); ++i) {
    auto * sensor = mjs_addSensor(spec.get());
    mjs_setName(sensor->element, names[i]);
    sensor->type = types[i];
    sensor->objtype = mjOBJ_SITE;
    mjs_setString(sensor->objname, "runtime_imu_site");
  }
  model_.reset(mj_compile(spec.get(), nullptr));
  if (!model_) {throw std::runtime_error(mjs_getError(spec.get()));}
  model_->opt.timestep = control_period / physics_substeps;
  data_.reset(mj_makeData(model_.get()));
  if (!data_) {throw std::runtime_error("mj_makeData failed");}
  if (initial_qpos_.empty() && initial_ctrl_.empty()) {
    neutral_ = named(model_.get(), mjOBJ_KEY, "neutral");
  } else {
    const auto valid = [](const auto & values, int size) {
        return values.size() == static_cast<size_t>(size) &&
               std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
      };
    if (!valid(initial_qpos_, model_->nq) || !valid(initial_ctrl_, model_->nu)) {
      throw std::runtime_error("Initial position and actuator targets must match the model");
    }
  }
  base_body_ = named(model_.get(), mjOBJ_BODY, "base");
  for (size_t i = 0; i < names.size(); ++i) {
    sensor_addresses_[i] = model_->sensor_adr[named(model_.get(), mjOBJ_SENSOR, names[i])];
  }
  reset();
}

void Simulation::reset()
{
  const double time = data_->time;
  if (neutral_ >= 0) {
    mj_resetDataKeyframe(model_.get(), data_.get(), neutral_);
  } else {
    mj_resetData(model_.get(), data_.get());
    std::copy(initial_qpos_.begin(), initial_qpos_.end(), data_->qpos);
    std::copy(initial_ctrl_.begin(), initial_ctrl_.end(), data_->ctrl);
  }
  data_->time = time;
  forward();
}

void Simulation::forward() {mj_forward(model_.get(), data_.get());}

void Simulation::step()
{
  for (int i = 0; i < physics_substeps; ++i) {
    const double previous = data_->time;
    mj_step(model_.get(), data_.get());
    if (data_->time <= previous) {
      throw std::runtime_error("MuJoCo reset unstable simulation state");
    }
  }
  // mj_step leaves derived fields at the beginning of its last substep.
  forward();
  for (int i = 0; i < model_->nq; ++i) {
    if (!std::isfinite(data_->qpos[i])) {throw std::runtime_error("Non-finite MuJoCo state");}
  }
}

std::array<double, 10> Simulation::imu() const
{
  const auto * q = data_->sensordata + sensor_addresses_[0];
  const auto * g = data_->sensordata + sensor_addresses_[1];
  const auto * a = data_->sensordata + sensor_addresses_[2];
  return {q[1], q[2], q[3], q[0], g[0], g[1], g[2], a[0], a[1], a[2]};
}

hardware_interface::CallbackReturn MujocoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto & info = params.hardware_info;
  if (info.is_async || (info.rw_rate != 0 && info.rw_rate != 225)) {
    throw std::runtime_error("MuJoCo hardware must be synchronous at 225 Hz");
  }
  if (info.joints.size() != 10 || info.sensors.size() != 1) {
    throw std::runtime_error("Expected ten joints and one IMU sensor in ros2_control URDF");
  }
  auto * model = simulation_.model();
  for (size_t i = 0; i < joint_names.size(); ++i) {
    const auto it = std::find_if(info.joints.begin(), info.joints.end(), [i](const auto & joint) {
      return joint.name == joint_names[i];
    });
    if (it == info.joints.end()) {throw std::runtime_error("Missing ros2_control joint");}
    std::set<std::string> states;
    for (const auto & state : it->state_interfaces) {states.insert(state.name);}
    if (states != std::set<std::string>{"position", "velocity", "effort"}) {
      throw std::runtime_error("Each joint requires position, velocity and effort feedback");
    }
    const bool commanded = i < 4 || i >= 8;
    if (it->command_interfaces.size() != (commanded ? 1u : 0u) ||
      (commanded && it->command_interfaces[0].name != (i < 4 ? "position" : "effort")))
    {
      throw std::runtime_error("Expected four position servos and two effort wheels only");
    }
    const int joint = named(model, mjOBJ_JOINT, joint_names[i]);
    if (model->jnt_type[joint] != mjJNT_HINGE) {throw std::runtime_error("Expected hinge joint");}
    qpos_[i] = model->jnt_qposadr[joint];
    dof_[i] = model->jnt_dofadr[joint];
    if (commanded) {
      const size_t c = i < 4 ? i : i - 4;
      const int actuator = named(model, mjOBJ_ACTUATOR, joint_names[i]);
      actuators_[c] = actuator;
      if (model->actuator_trnid[2 * actuator] != joint ||
        model->actuator_trntype[actuator] != mjTRN_JOINT)
      {
        throw std::runtime_error("Actuator does not drive the named joint");
      }
      if (i < 4 && (!std::isfinite(model->actuator_gainprm[mjNGAIN * actuator]) ||
        model->actuator_gainprm[mjNGAIN * actuator] <= 0 ||
        model->actuator_biasprm[mjNBIAS * actuator + 1] >= 0))
      {
        throw std::runtime_error("Position actuator requires a finite positive servo gain");
      }
    }
  }
  sensor_name_ = info.sensors[0].name;
  std::set<std::string> sensors;
  for (const auto & state : info.sensors[0].state_interfaces) {sensors.insert(state.name);}
  if (sensors != std::set<std::string>(imu_interfaces.begin(), imu_interfaces.end())) {
    throw std::runtime_error("IMU requires orientation XYZW, angular_velocity XYZ, linear_acceleration XYZ");
  }
  clear_commands();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
MujocoSystem::on_export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> interfaces;
  for (size_t i = 0; i < joint_names.size(); ++i) {
    interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
      joint_names[i], "position", &positions_[i]));
    interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
      joint_names[i], "velocity", &velocities_[i]));
    interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
      joint_names[i], "effort", &efforts_[i]));
  }
  for (size_t i = 0; i < imu_.size(); ++i) {
    interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
      sensor_name_, imu_interfaces[i], &imu_[i]));
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
MujocoSystem::on_export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
  for (size_t i = 0; i < commands_.size(); ++i) {
    interfaces.push_back(std::make_shared<hardware_interface::CommandInterface>(
      joint_names[i < 4 ? i : i + 4], i < 4 ? "position" : "effort", &commands_[i]));
  }
  return interfaces;
}

hardware_interface::return_type MujocoSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto * data = simulation_.data();
  for (size_t i = 0; i < joint_names.size(); ++i) {
    positions_[i] = data->qpos[qpos_[i]];
    velocities_[i] = data->qvel[dof_[i]];
    efforts_[i] = data->qfrc_actuator[dof_[i]];
    if (!std::isfinite(positions_[i]) || !std::isfinite(velocities_[i]) ||
      !std::isfinite(efforts_[i])) {return hardware_interface::return_type::ERROR;}
  }
  imu_ = simulation_.imu();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystem::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  auto * data = simulation_.data();
  const auto * model = simulation_.model();
  const double slew = 30.0 * std::clamp(period.seconds(), 0.0, control_period);
  for (size_t i = 0; i < commands_.size(); ++i) {
    const int a = actuators_[i];
    if (i < 4) {
      const double command = std::isfinite(commands_[i]) ? commands_[i] : targets_[i];
      targets_[i] += std::clamp(command - targets_[i], -slew, slew);
      if (model->actuator_ctrllimited[a]) {
        targets_[i] = std::clamp(targets_[i], model->actuator_ctrlrange[2 * a],
          model->actuator_ctrlrange[2 * a + 1]);
      }
    } else {
      targets_[i] = std::isfinite(commands_[i]) ? std::clamp(commands_[i], -4.0, 4.0) : 0.0;
    }
    data->ctrl[a] = targets_[i];
  }
  return hardware_interface::return_type::OK;
}

void MujocoSystem::clear_commands()
{
  (void)read(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(control_period));
  for (size_t i = 0; i < commands_.size(); ++i) {
    commands_[i] = targets_[i] = i < 4 ? positions_[i] : 0.0;
    simulation_.data()->ctrl[actuators_[i]] = targets_[i];
  }
}

hardware_interface::CallbackReturn MujocoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  clear_commands();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  clear_commands();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MujocoSystem::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> & stop)
{
  if (!stop.empty()) {clear_commands();}
  return hardware_interface::return_type::OK;
}
}  // namespace cyberbot_mujoco
