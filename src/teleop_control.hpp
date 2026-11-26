#ifndef TELEOP_CONTROL_HPP_
#define TELEOP_CONTROL_HPP_

#include "control_logic.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tierlink/control.hpp>
#include <tierlink/link_manager.hpp>
#include <tierlink/zenoh_link.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace teleop_epoch
{

// Remote motion commands from the operator, through the guard, out as the velocity command.
class TeleopControl : public rclcpp::Node
{
public:
  explicit TeleopControl(const rclcpp::NodeOptions & options);
  ~TeleopControl() override;

private:
  void apply(const ControlOutput & out);
  tierlink::teleop::VehicleLink vehicle_link(Nanos rtt, Nanos fresh_within);
  // Logs and publishes on ~/output/events, which the blackbox records.
  void record(const std::string & event);

  // Control messages arrive on Zenoh threads and are handled there, so a command does not wait
  // for this node's executor; the mutex shares the logic with the watchdog timer and stop input.
  std::mutex mutex_;
  ControlLogic logic_;
  zenoh::Session session_;
  tierlink::ControlPublisher state_pub_;
  // The vehicle issues its own session epochs: its guard is what checks them.
  tierlink::EpochIssuer issuer_;
  zenoh::LivelinessToken alive_;
  tierlink::ControlPublisher hop_pub_;
  tierlink::ControlPublisher applied_pub_;
  // The last velocity command published, sent to the operator every link.applied_ms.
  std::optional<tierlink::teleop::Applied> applied_;
  std::optional<tierlink::LinkReport> report_;
  std::array<std::shared_ptr<tierlink::BudgetSlot>, 2> budgets_{
    std::make_shared<tierlink::BudgetSlot>(), std::make_shared<tierlink::BudgetSlot>()};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr estop_reset_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr applied_timer_;
  // Declared last, so they are undeclared first and no callback outlives the members above.
  std::optional<tierlink::ControlSubscriber> arm_sub_;
  std::optional<tierlink::ControlSubscriber> motion_sub_;
  std::optional<tierlink::ControlSubscriber> remote_stop_sub_;
  std::optional<tierlink::ControlSubscriber> estop_sub_;
  std::optional<tierlink::ControlSubscriber> estop_reset_sub_;
  // The teleop tier's link reports from teleop_video: how late the operator's view is.
  std::optional<zenoh::Subscriber<void>> video_report_sub_;
  std::optional<tierlink::BudgetSubscriber> teleop_budget_sub_;
  std::optional<tierlink::BudgetSubscriber> monitor_budget_sub_;
  // Times the hop to the server off the executor: a ping blocks for up to its timeout.
  std::atomic<bool> stopping_{false};
  std::thread pinger_;
};

}  // namespace teleop_epoch

#endif  // TELEOP_CONTROL_HPP_
