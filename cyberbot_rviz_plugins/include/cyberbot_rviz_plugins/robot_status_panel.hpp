#ifndef CYBERBOT_RVIZ_PLUGINS__ROBOT_STATUS_PANEL_HPP_
#define CYBERBOT_RVIZ_PLUGINS__ROBOT_STATUS_PANEL_HPP_

#include <chrono>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/battery_state.hpp>

class QLabel;
class QProgressBar;

namespace cyberbot_rviz_plugins
{

class RobotStatusPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RobotStatusPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private:
  friend class RobotStatusPanelTest;

  struct BatteryData
  {
    std::mutex mutex;
    sensor_msgs::msg::BatteryState::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received;
  };

  void subscribeBattery(const rclcpp::Node::SharedPtr & node);
  void updateBattery();

  std::shared_ptr<BatteryData> battery_ = std::make_shared<BatteryData>();
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr subscription_;
  QLabel * voltage_;
  QLabel * current_;
  QLabel * percentage_;
  QLabel * remaining_time_;
  QProgressBar * charge_;
  QLabel * status_;
};

}  // namespace cyberbot_rviz_plugins

#endif  // CYBERBOT_RVIZ_PLUGINS__ROBOT_STATUS_PANEL_HPP_
