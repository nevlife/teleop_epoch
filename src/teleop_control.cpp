#include "teleop_control.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>
#include <string>
#include <vector>

namespace teleop_epoch
{

namespace
{

using std::chrono::milliseconds;

UnixNs unix_now()
{
  return UnixNs{
    std::chrono::duration_cast<Nanos>(std::chrono::system_clock::now().time_since_epoch()).count()};
}

SteadyNs steady_now()
{
  return SteadyNs{
    std::chrono::duration_cast<Nanos>(std::chrono::steady_clock::now().time_since_epoch()).count()};
}

}  // namespace

TeleopControl::TeleopControl(const rclcpp::NodeOptions & options)
: Node("teleop_control", options),
  logic_(
    declare_parameter<std::string>("robot_id"),
    milliseconds(declare_parameter<int>("guard.watchdog_ms")),
    milliseconds(declare_parameter<int>("guard.future_skew_ms"))),
  session_(
    zenoh::Session::open(
      tierlink::make_config(
        "client", declare_parameter<std::vector<std::string>>("link.connect"), {}, std::nullopt))),
  state_pub_(
    session_, declare_parameter<std::string>("link.prefix"), tierlink::Tier::Teleop, "state"),
  issuer_(session_, get_parameter("link.prefix").as_string()),
  alive_(session_.liveliness_declare_token(
    zenoh::KeyExpr(tierlink::alive_key(get_parameter("link.prefix").as_string(), "teleop_control"))))
{
  const std::string prefix = get_parameter("link.prefix").as_string();
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("~/output/cmd_vel", 1);
  stop_sub_ = create_subscription<std_msgs::msg::Empty>(
    "~/input/stop", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {
      std::lock_guard<std::mutex> lock(mutex_);
      apply(logic_.on_local_stop());
    });
  watchdog_timer_ =
    create_wall_timer(milliseconds(declare_parameter<int>("guard.check_ms")), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      apply(logic_.on_tick(steady_now()));
    });
  const auto subscribe = [&](const char * name, auto handler) {
    return std::make_optional<tierlink::ControlSubscriber>(
      session_, prefix, tierlink::Tier::Teleop, name,
      [this, handler](const std::vector<std::uint8_t> & m) {
        std::lock_guard<std::mutex> lock(mutex_);
        apply(handler(m));
      });
  };
  arm_sub_ = subscribe("arm", [this](const auto & m) { return logic_.on_arm(m, steady_now()); });
  motion_sub_ = subscribe(
    "motion", [this](const auto & m) { return logic_.on_motion(m, unix_now(), steady_now()); });
  remote_stop_sub_ = subscribe("stop", [this](const auto & m) { return logic_.on_stop(m); });
}

void TeleopControl::apply(const ControlOutput & out)
{
  if (out.motion) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.motion->linear_mps;
    twist.angular.z = out.motion->angular_rps;
    cmd_pub_->publish(twist);
  }
  if (out.state) {
    state_pub_.send(encode(*out.state));
    RCLCPP_INFO(
      get_logger(), "%s epoch %lu%s%s", out.state->armed ? "armed" : "disarmed", out.state->epoch,
      out.state->reason.empty() ? "" : ": ", out.state->reason.c_str());
  }
}

}  // namespace teleop_epoch

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_epoch::TeleopControl)
