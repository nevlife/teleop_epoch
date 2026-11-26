#include "teleop_control.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <algorithm>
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
    milliseconds(declare_parameter<int>("guard.future_skew_ms")),
    Limits{
      declare_parameter<double>("vehicle.max_linear_mps"),
      declare_parameter<double>("vehicle.max_angular_rps"),
      declare_parameter<double>("vehicle.min_turn_radius_m")},
    Degrade{
      milliseconds(declare_parameter<int>("degrade.video_delay_ms")),
      milliseconds(declare_parameter<int>("degrade.command_age_ms")),
      milliseconds(declare_parameter<int>("degrade.report_timeout_ms")),
      milliseconds(declare_parameter<int>("degrade.hold_ms")),
      declare_parameter<double>("degrade.linear_mps")}),
  session_(zenoh::Session::open(tierlink::make_config(
    "client", declare_parameter<std::vector<std::string>>("link.connect"), {}, std::nullopt))),
  state_pub_(
    session_, declare_parameter<std::string>("link.prefix"), tierlink::Tier::Teleop, "state"),
  issuer_(session_, get_parameter("link.prefix").as_string()),
  alive_(session_.liveliness_declare_token(zenoh::KeyExpr(
    tierlink::alive_key(get_parameter("link.prefix").as_string(), "teleop_control")))),
  hop_pub_(session_, get_parameter("link.prefix").as_string(), tierlink::Tier::Teleop, "hop"),
  applied_pub_(
    session_, get_parameter("link.prefix").as_string(), tierlink::Tier::Teleop, "applied")
{
  const std::string prefix = get_parameter("link.prefix").as_string();
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("~/output/cmd_vel", 1);
  estop_pub_ = create_publisher<std_msgs::msg::Empty>("~/output/estop", 10);
  estop_reset_pub_ = create_publisher<std_msgs::msg::Empty>("~/output/estop_reset", 10);
  event_pub_ = create_publisher<std_msgs::msg::String>("~/output/events", 10);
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
  estop_sub_ = subscribe("estop", [this](const auto & m) { return logic_.on_estop(m); });
  estop_reset_sub_ =
    subscribe("estop_reset", [this](const auto & m) { return logic_.on_estop_reset(m); });

  video_report_sub_ = session_.declare_subscriber(
    zenoh::KeyExpr(tierlink::report_key(prefix, tierlink::Tier::Teleop)),
    [this](zenoh::Sample & sample) {
      const auto r = tierlink::decode_report(sample.get_payload().as_vector());
      if (r) {
        std::lock_guard<std::mutex> lock(mutex_);
        logic_.on_video_delay(std::max(r->queue_delay, r->stall), steady_now());
        report_ = r;
      }
    },
    zenoh::closures::none);

  teleop_budget_sub_.emplace(session_, prefix, tierlink::Tier::Teleop, budgets_[0]);
  monitor_budget_sub_.emplace(session_, prefix, tierlink::Tier::Monitor, budgets_[1]);
  applied_timer_ =
    create_wall_timer(milliseconds(declare_parameter<int>("link.applied_ms")), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      if (applied_) {
        applied_pub_.send(encode(*applied_));
      }
    });

  const auto ping_period = milliseconds(declare_parameter<int>("link.ping_ms"));
  pinger_ = std::thread([this, prefix, ping_period] {
    while (!stopping_) {
      const auto next = std::chrono::steady_clock::now() + ping_period;
      const auto rtt = tierlink::ping_server(session_, prefix, ping_period.count());
      hop_pub_.send(encode_hop(vehicle_link(rtt.value_or(Nanos{0}), ping_period)));
      std::this_thread::sleep_until(next);
    }
  });
}

TeleopControl::~TeleopControl()
{
  stopping_ = true;
  pinger_.join();
}

tierlink::teleop::VehicleLink TeleopControl::vehicle_link(Nanos rtt, Nanos fresh_within)
{
  tierlink::teleop::VehicleLink m;
  m.rtt = rtt;
  const auto now = tierlink::steady_now();
  // A budget older than a ping period is no budget: the link manager stopped.
  const auto bps = [&](const tierlink::BudgetSlot & slot) {
    const auto b = slot.get();
    return b && now - b->first <= fresh_within ? b->second : 0;
  };
  m.teleop_budget_bps = bps(*budgets_[0]);
  m.monitor_budget_bps = bps(*budgets_[1]);
  std::lock_guard<std::mutex> lock(mutex_);
  if (report_) {
    m.sent_bps = report_->sent_bps;
    m.acked_bps = report_->acked_bps;
    m.lost_bps = report_->lost_bps;
    m.queue_delay = report_->queue_delay;
    m.stall = report_->stall;
  }
  return m;
}

void TeleopControl::apply(const ControlOutput & out)
{
  if (out.motion) {
    applied_ = tierlink::teleop::Applied{out.motion->linear_mps, out.motion->angular_rps};
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.motion->linear_mps;
    twist.angular.z = out.motion->angular_rps;
    cmd_pub_->publish(twist);
  }
  if (out.estop) {
    estop_pub_->publish(std_msgs::msg::Empty());
  }
  if (out.estop_reset) {
    estop_reset_pub_->publish(std_msgs::msg::Empty());
  }
  if (out.state) {
    state_pub_.send(encode(*out.state));
    record(
      std::string(out.state->armed ? "armed" : "disarmed") + " epoch " +
      std::to_string(out.state->epoch) + (out.state->reason.empty() ? "" : ": ") +
      out.state->reason);
  }
  if (out.event) {
    record(*out.event);
  }
}

void TeleopControl::record(const std::string & event)
{
  RCLCPP_INFO(get_logger(), "%s", event.c_str());
  std_msgs::msg::String msg;
  msg.data = event;
  event_pub_->publish(msg);
}

}  // namespace teleop_epoch

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_epoch::TeleopControl)
