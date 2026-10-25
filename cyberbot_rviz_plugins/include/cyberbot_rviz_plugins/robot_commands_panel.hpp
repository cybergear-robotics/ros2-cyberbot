#ifndef CYBERBOT_RVIZ_PLUGINS__ROBOT_COMMANDS_PANEL_HPP_
#define CYBERBOT_RVIZ_PLUGINS__ROBOT_COMMANDS_PANEL_HPP_

#include <array>
#include <chrono>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>

class QLabel;
class QPushButton;

namespace cyberbot_rviz_plugins
{

class RobotCommandsPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RobotCommandsPanel(QWidget * parent = nullptr);
  ~RobotCommandsPanel() override;
  void onInitialize() override;

private:
  friend class RobotCommandsPanelTest;
  using Trigger = std_srvs::srv::Trigger;
  struct Command
  {
    const char * service;
    QPushButton * button = nullptr;
    QLabel * status = nullptr;
    rclcpp::Client<Trigger>::SharedPtr client;
    std::optional<rclcpp::Client<Trigger>::FutureAndRequestId> pending;
    std::chrono::steady_clock::time_point sent;
  };

  void createClients(const rclcpp::Node::SharedPtr & node);
  void sendCommand(Command & command);
  void updateCommands();

  std::array<Command, 3> commands_{{{"/idle"}, {"/running"}, {"/imu/calibrate"}}};
};

}  // namespace cyberbot_rviz_plugins

#endif  // CYBERBOT_RVIZ_PLUGINS__ROBOT_COMMANDS_PANEL_HPP_
