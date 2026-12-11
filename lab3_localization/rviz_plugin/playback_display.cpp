#include <memory>
#include <string>

#include <QLabel>
#include <QMainWindow>
#include <QPointer>
#include <QPushButton>
#include <QToolBar>

#include <aura_lab3_msgs/msg/playback_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <std_msgs/msg/string.hpp>

namespace aura_lab3_rviz
{
class Playback : public rviz_common::Display
{
  using State = aura_lab3_msgs::msg::PlaybackState;
  using Command = std_msgs::msg::String;

public:
  ~Playback() override { delete bar_.data(); }

protected:
  void onInitialize() override
  {
    auto *window = qobject_cast<QMainWindow *>(context_->getWindowManager()->getParentWindow());
    if (!window) {
      return;
    }
    bar_ = new QToolBar("Filter playback", window);
    bar_->setObjectName("Lab3PlaybackToolbar");
    bar_->setMovable(false);
    // Keep the badge at the top left, independent of the map camera.
    auto toolbars = window->findChildren<QToolBar *>(QString(), Qt::FindDirectChildrenOnly);
    window->addToolBar(Qt::TopToolBarArea, bar_);
    for (auto *other : toolbars) {
      if (other != bar_ && window->toolBarArea(other) == Qt::TopToolBarArea) {
        window->insertToolBar(other, bar_);
        break;
      }
    }

    badge_ = new QLabel("Waiting for simulation", bar_);
    pause_ = new QPushButton("Pause", bar_);
    next_ = new QPushButton("Next step", bar_);
    bar_->addWidget(badge_);
    bar_->addWidget(pause_);
    bar_->addWidget(next_);
    pause_->setEnabled(false);
    next_->setEnabled(false);

    node_ = std::make_shared<rclcpp::Node>("lab3_rviz_playback",
      rclcpp::NodeOptions().use_global_arguments(false));
    commands_ = node_->create_publisher<Command>("/lab3/playback_command", 10);
    states_ = node_->create_subscription<State>("/lab3/playback_state",
      rclcpp::QoS(1).transient_local().reliable(),
      [this](State::ConstSharedPtr state) {
        state_ = state;
        pending_ = false;
        QString color = "#48505b";
        if (state->phase == "Prediction") color = "#106583";
        if (state->phase == "Weight update") color = "#915007";
        if (state->phase == "Resampling") color = "#68449a";
        badge_->setStyleSheet(QString("background:%1;color:white;padding:5px 10px;"
          "border-radius:5px;font-weight:bold").arg(color));
        badge_->setText(QString("Step %1 | %2").arg(state->step)
          .arg(QString::fromStdString(state->phase)));
        pause_->setText(state->paused ? "Resume" : "Pause");
      });
    executor_.add_node(node_);
    connect(pause_, &QPushButton::clicked, this, [this]() {
      send(state_->paused ? "resume" : "pause");
    });
    connect(next_, &QPushButton::clicked, this, [this]() { send("next"); });
  }

  void onEnable() override { if (bar_) bar_->show(); }
  void onDisable() override { if (bar_) bar_->hide(); }

  void update(float, float) override
  {
    if (!bar_) return;
    // RViz calls update on the GUI thread, so callbacks can update Qt directly.
    executor_.spin_some();
    const bool available = state_ && !state_->finished && !pending_ &&
      commands_->get_subscription_count() > 0;
    pause_->setEnabled(available);
    next_->setEnabled(available && state_->paused);
  }

private:
  void send(const std::string &action)
  {
    Command msg;
    msg.data = action;
    pending_ = true;
    pause_->setEnabled(false);
    next_->setEnabled(false);
    commands_->publish(msg);
  }

  QPointer<QToolBar> bar_;
  QLabel *badge_{};
  QPushButton *pause_{};
  QPushButton *next_{};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Command>::SharedPtr commands_;
  rclcpp::Subscription<State>::SharedPtr states_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  State::ConstSharedPtr state_;
  bool pending_{false};
};
}  // namespace aura_lab3_rviz

PLUGINLIB_EXPORT_CLASS(aura_lab3_rviz::Playback, rviz_common::Display)
