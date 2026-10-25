#include "cyberbot_rviz_plugins/robot_commands_panel.hpp"

#include <future>

#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace cyberbot_rviz_plugins
{

RobotCommandsPanel::RobotCommandsPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);
  for (auto & command : commands_) {
    command.button = new QPushButton(command.service, this);
    command.status = new QLabel("Service nicht verfuegbar", this);
    command.status->setWordWrap(true);
    command.button->setEnabled(false);
    layout->addWidget(command.button);
    layout->addWidget(command.status);
    connect(command.button, &QPushButton::clicked, this, [this, &command]() {
      if (&command != &commands_[0]) {
        const auto warning = &command == &commands_[1] ?
          "Roboter mechanisch gesichert, Diagnosen OK und Gains freigegeben? "
          "RUNNING aktiviert die Motorregelung. Nur einen beaufsichtigten, zeitlich "
          "begrenzten Test starten und danach /idle aufrufen." :
          "IMU im Zustand IDLE kalibrieren? Roboter ruhig halten. "
          "Die Kalibrierung dauert bis zu 5 s und wird im NVS gespeichert.";
        if (QMessageBox::question(this, command.service, warning,
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
        {
          return;
        }
      }
      sendCommand(command);
    });
  }
  layout->addStretch();
  auto * timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &RobotCommandsPanel::updateCommands);
  timer->start(100);
}

RobotCommandsPanel::~RobotCommandsPanel()
{
  for (auto & command : commands_) {
    if (command.pending) {
      command.client->remove_pending_request(*command.pending);
    }
  }
}

void RobotCommandsPanel::onInitialize()
{
  auto node = getDisplayContext()->getRosNodeAbstraction().lock();
  if (node) {
    createClients(node->get_raw_node());
  }
}

void RobotCommandsPanel::createClients(const rclcpp::Node::SharedPtr & node)
{
  for (auto & command : commands_) {
    command.client = node->create_client<Trigger>(command.service);
  }
  updateCommands();
}

void RobotCommandsPanel::sendCommand(Command & command)
{
  if (command.pending) {
    return;
  }
  try {
    if (!command.client || !command.client->service_is_ready()) {
      command.status->setText("Service nicht verfuegbar");
      return;
    }
    command.pending.emplace(command.client->async_send_request(std::make_shared<Trigger::Request>()));
    command.sent = std::chrono::steady_clock::now();
    command.button->setEnabled(false);
    command.status->setText("Warte auf Antwort ...");
  } catch (const std::exception & error) {
    command.status->setText(QString("Fehler: ") + error.what());
  }
}

void RobotCommandsPanel::updateCommands()
{
  // Poll futures on the Qt thread; no ROS callback captures the panel or its widgets.
  for (auto & command : commands_) {
    if (command.pending) {
      if (command.pending->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
          const auto response = command.pending->get();
          command.status->setText(
            QString(response->success ? "Erfolgreich: " : "Abgelehnt: ") +
            QString::fromStdString(response->message));
        } catch (const std::exception & error) {
          command.status->setText(QString("Fehler: ") + error.what());
        }
        command.pending.reset();
      } else if (std::chrono::steady_clock::now() - command.sent > std::chrono::seconds(10)) {
        command.client->remove_pending_request(*command.pending);
        command.pending.reset();
        command.status->setText("Zeitueberschreitung: Zustand unbekannt; "
          "der Auftrag wurde nicht abgebrochen. Diagnosen pruefen, ggf. /idle aufrufen.");
      }
    }
    command.button->setEnabled(
      command.client && !command.pending && command.client->service_is_ready());
  }
}

}  // namespace cyberbot_rviz_plugins

PLUGINLIB_EXPORT_CLASS(cyberbot_rviz_plugins::RobotCommandsPanel, rviz_common::Panel)
