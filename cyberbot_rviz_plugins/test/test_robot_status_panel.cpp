#include "cyberbot_rviz_plugins/robot_status_panel.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

#include <QApplication>
#include <QDockWidget>
#include <QLabel>
#include <QMainWindow>
#include <QProgressBar>
#include <pluginlib/class_loader.hpp>

namespace cyberbot_rviz_plugins
{

class RobotStatusPanelTest
{
public:
  static void run()
  {
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    auto instance = loader.createSharedInstance("cyberbot_rviz_plugins/RobotStatusPanel");
    auto * panel = dynamic_cast<RobotStatusPanel *>(instance.get());
    check(panel != nullptr, "Plugin discovery and construction");
    check(panel->status_->text().contains("Keine Daten"), "Initial no-data state");
    check(panel->voltage_->text() == "--", "No fabricated initial voltage");
    check(panel->current_->text() == "--", "No fabricated initial current");
    check(panel->remaining_time_->text() == "--", "No fabricated initial remaining time");

    auto message = std::make_shared<sensor_msgs::msg::BatteryState>();
    message->present = true;
    message->voltage = 24.1F;
    message->current = -1.25F;
    message->charge = 2.5F;
    for (float fraction : {0.0F, 0.5F, 0.87F, 1.0F}) {
      message->percentage = fraction;
      panel->battery_->message = message;
      panel->battery_->received = std::chrono::steady_clock::now();
      panel->updateBattery();
      const auto percent = static_cast<int>(std::lround(fraction * 100));
      check(panel->voltage_->text() == "24.10 V", "Voltage formatting");
      check(panel->current_->text() == "-1.25 A", "Current formatting");
      check(panel->percentage_->text() == QString::number(percent) + " %", "Fraction to percent");
      check(panel->charge_->isEnabled() && panel->charge_->value() == percent, "Charge bar");
      check(panel->remaining_time_->text() == "2.00 h", "Remaining time uses Ah, not percentage");
    }

    for (float current : {0.0F, -1.25F, 1.25F}) {
      message->current = current;
      panel->updateBattery();
      check(panel->current_->text() == QString::number(current, 'f', 2) + " A",
        "Zero and signed current are valid");
      check(panel->remaining_time_->text() == (current < 0 ? "2.00 h" : "--"),
        "Remaining time requires discharge current");
    }
    for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()})
    {
      message->current = invalid;
      panel->updateBattery();
      check(panel->current_->text() == "--", "Invalid current is not displayed as zero");
      check(panel->remaining_time_->text() == "--", "Invalid current hides remaining time");
      check(panel->status_->text().contains("ungueltig"), "Invalid current status");
      check(panel->voltage_->text() == "24.10 V", "Invalid current preserves valid voltage");
      check(panel->percentage_->text() == "100 %", "Invalid current preserves valid charge");
    }
    message->current = -1.25F;

    for (float invalid : {-0.1F, std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()})
    {
      message->charge = invalid;
      panel->updateBattery();
      check(panel->remaining_time_->text() == "--", "Invalid charge hides remaining time");
      check(panel->current_->text() == "-1.25 A", "Invalid charge preserves current");
    }
    message->charge = 0.0F;
    panel->updateBattery();
    check(panel->remaining_time_->text() == "0.00 h", "Empty battery has zero remaining time");
    message->charge = 0.625F;
    panel->updateBattery();
    check(panel->remaining_time_->text() == "0.50 h", "Fractional remaining hours");
    message->charge = 2.5F;

    for (float invalid : {-0.1F, 1.1F, std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity()})
    {
      message->percentage = invalid;
      panel->updateBattery();
      check(panel->percentage_->text() == "--", "Invalid charge is not zero percent");
      check(!panel->charge_->isEnabled(), "Invalid charge disables bar");
      check(panel->voltage_->text() == "24.10 V", "Fields validated independently");
      check(panel->remaining_time_->text() == "2.00 h", "Remaining time independent of percentage");
    }
    message->percentage = 0.5F;
    message->voltage = std::numeric_limits<float>::quiet_NaN();
    panel->updateBattery();
    check(panel->voltage_->text() == "--", "Unknown voltage");
    check(panel->percentage_->text() == "50 %", "Valid charge with unknown voltage");

    message->present = false;
    panel->updateBattery();
    check(panel->status_->text() == "Keine Batterie gemeldet", "Absent battery");
    check(panel->percentage_->text() == "--", "Absent battery hides cached values");
    check(panel->current_->text() == "--", "Absent battery hides current");
    check(panel->remaining_time_->text() == "--", "Absent battery hides remaining time");

    message->present = true;
    message->voltage = 24.1F;
    panel->battery_->received -= std::chrono::seconds(4);
    panel->updateBattery();
    check(panel->status_->text().contains("veraltet"), "Stale receive timeout");
    check(panel->voltage_->text() == "--", "Stale values are hidden");
    check(panel->current_->text() == "--", "Stale current is hidden");
    check(panel->remaining_time_->text() == "--", "Stale remaining time is hidden");
    check(!panel->charge_->isEnabled(), "Stale bar disabled");
    panel->battery_->received = std::chrono::steady_clock::now();
    panel->updateBattery();
    check(panel->status_->text() == "Empfang aktiv", "Recovery after timeout");
    check(panel->current_->text() == "-1.25 A", "Current recovers after timeout");
    check(panel->remaining_time_->text() == "2.00 h", "Remaining time recovers after timeout");

    int changes = 0;
    const auto connection = QObject::connect(
      panel->charge_, &QProgressBar::valueChanged, panel, [&changes](int) {++changes;});
    panel->updateBattery();
    panel->updateBattery();
    check(changes == 0, "Unchanged telemetry must not reset the charge bar");
    message->percentage = 0.51F;
    panel->updateBattery();
    check(changes == 1, "Changed telemetry updates the bar once without a zero reset");
    QObject::disconnect(connection);

    auto node = std::make_shared<rclcpp::Node>("status_panel_test");
    panel->subscribeBattery(node);
    auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(
      "/battery", rclcpp::SensorDataQoS());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (publisher->get_subscription_count() == 0 &&
      std::chrono::steady_clock::now() < deadline)
    {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(publisher->get_subscription_count() > 0, "Best-effort publisher matches panel");
    message->voltage = 23.5F;
    message->current = -0.75F;
    message->percentage = 0.42F;
    publisher->publish(*message);
    while (panel->percentage_->text() != "42 %" &&
      std::chrono::steady_clock::now() < deadline)
    {
      rclcpp::spin_some(node);
      QApplication::processEvents();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(panel->percentage_->text() == "42 %", "ROS reception and Qt timer update");
    check(panel->voltage_->text() == "23.50 V", "Received voltage");
    check(panel->current_->text() == "-0.75 A", "Received current retains MCU sign");
    check(panel->remaining_time_->text() == "3.33 h", "Received discharge current gives remaining time");

    // RViz adds docks in panel-list order, then optionally restores saved geometry.
    QMainWindow window;
    window.resize(1280, 850);
    auto * displays = new QDockWidget("Displays");
    displays->setWidget(new QWidget(displays));
    displays->setFloating(true);
    window.addDockWidget(Qt::LeftDockWidgetArea, displays);
    auto * status = new QDockWidget("Roboterstatus");
    status->setWidget(new RobotStatusPanel(status));
    status->setFloating(true);
    window.addDockWidget(Qt::LeftDockWidgetArea, status);
    window.show();
    QApplication::processEvents();
    check(!status->isFloating(), "Status panel is docked");
    check(window.dockWidgetArea(status) == Qt::LeftDockWidgetArea, "Status panel on left");
    check(status->y() > displays->y(), "Status panel below Displays");
  }

private:
  static void check(bool condition, const char * description)
  {
    if (!condition) {
      throw std::runtime_error(description);
    }
  }
};

}  // namespace cyberbot_rviz_plugins

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  try {
    cyberbot_rviz_plugins::RobotStatusPanelTest::run();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
