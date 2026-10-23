#include "cyberbot_rviz_plugins/robot_status_panel.hpp"

#include <cmath>
#include <utility>

#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace cyberbot_rviz_plugins
{

RobotStatusPanel::RobotStatusPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);
  auto * group = new QGroupBox("Batterie", this);
  auto * form = new QFormLayout(group);
  voltage_ = new QLabel("--", group);
  current_ = new QLabel("--", group);
  current_->setToolTip("Batteriestrom in Ampere, unveraendert aus /battery. "
    "Negativ beim Entladen, positiv beim Laden (ROS-Konvention).");
  percentage_ = new QLabel("--", group);
  remaining_time_ = new QLabel("--", group);
  remaining_time_->setToolTip(
    "Geschaetzte Restdauer bei konstantem Entladestrom: charge [Ah] / (-current [A]). "
    "Beim Laden oder ohne Entladestrom nicht verfuegbar.");
  charge_ = new QProgressBar(group);
  charge_->setRange(0, 100);
  charge_->setTextVisible(false);
  const QString estimate = "Spannungsbasierte Schaetzung der MCU, keine Restlaufzeit.";
  percentage_->setToolTip(estimate);
  charge_->setToolTip(estimate);
  status_ = new QLabel(group);
  status_->setWordWrap(true);
  status_->setToolTip(
    "Empfangsstatus von /battery, keine Diagnose der Batteriekommunikation. "
    "Die MCU kann zwischengespeicherte Messwerte senden; siehe /diagnostics.");
  form->addRow("Spannung", voltage_);
  form->addRow("Strom", current_);
  form->addRow("Ladezustand", percentage_);
  form->addRow(charge_);
  form->addRow("Restdauer", remaining_time_);
  form->addRow(status_);
  layout->addWidget(group);
  layout->addStretch();

  // ROS callbacks only update shared data; all widgets stay on the Qt thread.
  auto * timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &RobotStatusPanel::updateBattery);
  timer->start(250);
  updateBattery();
}

void RobotStatusPanel::onInitialize()
{
  auto node = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!node) {
    return;
  }
  subscribeBattery(node->get_raw_node());
}

void RobotStatusPanel::subscribeBattery(const rclcpp::Node::SharedPtr & node)
{
  subscription_ = node->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery", rclcpp::SensorDataQoS().keep_last(1),
    [data = battery_](sensor_msgs::msg::BatteryState::ConstSharedPtr message) {
      std::lock_guard<std::mutex> lock(data->mutex);
      data->message = std::move(message);
      data->received = std::chrono::steady_clock::now();
    });
}

void RobotStatusPanel::updateBattery()
{
  sensor_msgs::msg::BatteryState::ConstSharedPtr message;
  std::chrono::steady_clock::time_point received;
  {
    std::lock_guard<std::mutex> lock(battery_->mutex);
    message = battery_->message;
    received = battery_->received;
  }
  QString voltage = "--";
  QString current = "--";
  QString percentage = "--";
  QString remaining_time = "--";
  QString status;
  int percent = 0;
  bool valid_percentage = false;

  if (!message) {
    status = "Keine Daten auf /battery";
  } else if (std::chrono::steady_clock::now() - received > std::chrono::seconds(3)) {
    status = "Daten veraltet (kein Empfang seit > 3 s)";
  } else if (!message->present) {
    status = "Keine Batterie gemeldet";
  } else {
    const bool valid_voltage = std::isfinite(message->voltage) && message->voltage > 0;
    const bool valid_current = std::isfinite(message->current);
    valid_percentage = std::isfinite(message->percentage) &&
      message->percentage >= 0 && message->percentage <= 1;
    if (valid_voltage) {
      voltage = QString::number(message->voltage, 'f', 2) + " V";
    }
    if (valid_current) {
      current = QString::number(message->current, 'f', 2) + " A";
    }
    if (valid_current && message->current < 0 &&
      std::isfinite(message->charge) && message->charge >= 0)
    {
      const double hours = static_cast<double>(message->charge) / (-message->current);
      remaining_time = QString::number(hours, 'f', 2) + " h";
    }
    if (valid_percentage) {
      percent = static_cast<int>(std::lround(message->percentage * 100));
      percentage = QString::number(percent) + " %";
    }
    status = valid_voltage && valid_current && valid_percentage ?
      "Empfang aktiv" : "Messwert nicht verfuegbar oder ungueltig";
  }

  // Apply only the final state, without resetting live widgets between updates.
  voltage_->setText(voltage);
  current_->setText(current);
  percentage_->setText(percentage);
  remaining_time_->setText(remaining_time);
  charge_->setEnabled(valid_percentage);
  charge_->setValue(percent);
  status_->setText(status);
}

}  // namespace cyberbot_rviz_plugins

PLUGINLIB_EXPORT_CLASS(cyberbot_rviz_plugins::RobotStatusPanel, rviz_common::Panel)
