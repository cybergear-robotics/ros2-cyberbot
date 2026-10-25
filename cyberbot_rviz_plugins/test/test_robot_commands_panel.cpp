#include "cyberbot_rviz_plugins/robot_commands_panel.hpp"

#include <iostream>
#include <stdexcept>
#include <thread>

#include <QAbstractButton>
#include <QApplication>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <pluginlib/class_loader.hpp>

namespace cyberbot_rviz_plugins
{

class RobotCommandsPanelTest
{
public:
  static void run()
  {
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    auto instance = loader.createSharedInstance("cyberbot_rviz_plugins/RobotCommandsPanel");
    auto * panel = dynamic_cast<RobotCommandsPanel *>(instance.get());
    check(panel != nullptr, "Plugin discovery and construction");
    auto node = std::make_shared<rclcpp::Node>("commands_panel_test");
    panel->createClients(node);
    for (auto & command : panel->commands_) {
      check(!command.button->isEnabled(), "Unavailable service disables button");
      panel->sendCommand(command);
      check(!command.pending, "Unavailable service does not create a request");
      check(command.status->text().contains("nicht verfuegbar"), "Unavailable feedback");
    }

    using Trigger = std_srvs::srv::Trigger;
    std::array<int, 3> calls{};
    bool success = true;
    std::array<rclcpp::Service<Trigger>::SharedPtr, 3> services;
    for (size_t i = 0; i < services.size(); ++i) {
      services[i] = node->create_service<Trigger>(panel->commands_[i].service,
        [&, i](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          ++calls[i];
          response->success = success;
          response->message = success ? "accepted" : "requires idle state";
        });
    }
    const auto wait = [&](auto condition) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!condition() && std::chrono::steady_clock::now() < deadline) {
          rclcpp::spin_some(node);
          QApplication::processEvents();
          panel->updateCommands();
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        check(condition(), "Timed out waiting for test condition");
      };
    wait([&]() {
      for (auto & command : panel->commands_) {
        if (!command.button->isEnabled()) {
          return false;
        }
      }
      return true;
    });

    for (size_t i = 0; i < calls.size(); ++i) {
      auto & command = panel->commands_[i];
      if (i != 0) {
        answerConfirmation(QMessageBox::No);
        command.button->click();
        check(!command.pending && calls[i] == 0, "Cancel confirmation sends nothing");
        answerConfirmation(QMessageBox::Yes);
      }
      command.button->click();
      check(command.pending.has_value(), "Click creates asynchronous request");
      check(!command.button->isEnabled(), "Pending command disabled");
      if (i != 0) {
        check(panel->commands_[0].button->isEnabled(), "Idle remains available");
      }
      panel->sendCommand(command);
      wait([&]() {return !command.pending;});
      check(calls[i] == 1, "Correct service called exactly once, no duplicate pending request");
      check(command.status->text() == "Erfolgreich: accepted", "Success response shown");
      check(command.button->isEnabled(), "Button recovers after success");
    }

    success = false;
    auto & running = panel->commands_[1];
    panel->sendCommand(running);
    wait([&]() {return !running.pending;});
    check(running.status->text() == "Abgelehnt: requires idle state", "MCU rejection shown");

    auto & calibration = panel->commands_[2];
    panel->sendCommand(calibration);
    const auto request_id = calibration.pending->request_id;
    calibration.sent -= std::chrono::seconds(6);
    panel->updateCommands();
    check(calibration.pending.has_value(), "Calibration can take longer than five seconds");
    calibration.sent -= std::chrono::seconds(5);
    panel->updateCommands();
    check(!calibration.pending, "Request times out");
    check(!calibration.client->remove_pending_request(request_id), "Timed-out request cleaned up");
    check(calibration.status->text().contains("Zustand unbekannt"), "Timeout is not success");
    check(calibration.button->isEnabled(), "Button recovers after timeout");
    wait([&]() {return calls[2] == 2;});
    check(calibration.status->text().contains("Zustand unbekannt"), "Late response ignored");

    auto pending_instance = loader.createSharedInstance("cyberbot_rviz_plugins/RobotCommandsPanel");
    auto * pending_panel = dynamic_cast<RobotCommandsPanel *>(pending_instance.get());
    pending_panel->createClients(node);
    auto & idle = pending_panel->commands_[0];
    wait([&]() {return idle.client->service_is_ready();});
    pending_panel->sendCommand(idle);
    check(idle.pending.has_value(), "Request pending before destruction");
    auto client = idle.client;
    const auto pending_id = idle.pending->request_id;
    pending_instance.reset();
    check(!client->remove_pending_request(pending_id), "Destruction cleans pending requests");
    rclcpp::spin_some(node);
  }

private:
  static void answerConfirmation(QMessageBox::StandardButton answer)
  {
    QTimer::singleShot(0, [answer]() {
      auto * dialog = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
      if (dialog) {
        dialog->button(answer)->click();
      }
    });
  }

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
    cyberbot_rviz_plugins::RobotCommandsPanelTest::run();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
