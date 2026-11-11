#include "teleop_video.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace teleop_epoch
{

namespace
{

using std::chrono::milliseconds;
using std::chrono::nanoseconds;

constexpr const char * kStream = "front_cam";

tierlink::AimdConfig aimd_config(rclcpp::Node & node)
{
  const auto kbps = [&node](const char * name) {
    return static_cast<std::uint64_t>(node.declare_parameter<int>(name)) * 1000;
  };
  const auto ms = [&node](const char * name) {
    return nanoseconds(milliseconds(node.declare_parameter<int>(name)));
  };
  return tierlink::AimdConfig{
    kbps("rate.start_kbps"),
    kbps("rate.min_kbps"),
    kbps("rate.max_kbps"),
    kbps("rate.step_kbps"),
    node.declare_parameter<double>("rate.factor"),
    ms("rate.hold_ms"),
    ms("rate.probe_ms"),
    ms("rate.congested_above_ms"),
    ms("rate.clear_below_ms")};
}

EncoderKind encoder_kind(const std::string & element)
{
  const auto kind = parse_encoder(element);
  if (!kind) {
    throw std::invalid_argument("encoder.element must be nvcudah265enc, nvv4l2h265enc or x265enc");
  }
  return *kind;
}

}  // namespace

TeleopVideo::TeleopVideo(const rclcpp::NodeOptions & options)
: Node("teleop_video", options),
  budget_share_(declare_parameter<double>("encoder.budget_share")),
  fps_(declare_parameter<int>("encoder.fps")),
  gate_(nanoseconds(std::chrono::seconds(1)) / fps_),
  session_(
    zenoh::Session::open(
      tierlink::make_config(
        "client", declare_parameter<std::vector<std::string>>("link.connect"), {},
        tierlink::kShortQueue)))
{
  const auto aimd = aimd_config(*this);
  tierlink::StreamSpec video{kStream, tierlink::Tier::Teleop, tierlink::Delivery::Frame, true, 1};
  video.max_delay = milliseconds(declare_parameter<int>("encoder.max_delay_ms"));
  uplink_ = std::make_unique<tierlink::Uplink>(
    session_,
    tierlink::UplinkConfig{
      declare_parameter<std::string>("link.prefix"),
      tierlink::Tier::Teleop,
      {video},
      milliseconds(declare_parameter<int>("link.tick_ms")),
      milliseconds(declare_parameter<int>("link.burst_ms")),
      milliseconds(declare_parameter<int>("link.delay_window_ms"))},
    std::make_unique<tierlink::Aimd>(aimd));
  stream_ = *uplink_->stream_id(kStream);
  alive_.emplace(session_.liveliness_declare_token(
    zenoh::KeyExpr(tierlink::alive_key(get_parameter("link.prefix").as_string(), "teleop_video"))));
  policy_ = tierlink::TierPolicy{
    declare_parameter<double>("tier.monitor_share"),
    milliseconds(declare_parameter<int>("tier.monitor_stop_above_ms"))};
  allowance_pub_ = std::make_unique<tierlink::ControlPublisher>(
    session_, get_parameter("link.prefix").as_string(), tierlink::Tier::Monitor,
    tierlink::kAllowanceName);
  encoder_ = std::make_unique<H265Encoder>(
    EncoderConfig{
      encoder_kind(declare_parameter<std::string>("encoder.element")),
      static_cast<std::uint32_t>(declare_parameter<int>("encoder.width")),
      static_cast<std::uint32_t>(fps_),
      static_cast<std::uint32_t>(aimd.start_bps * budget_share_ / 1000)},
    [this](std::vector<std::uint8_t> bytes, bool keyframe) {
      uplink_->push(stream_, std::move(bytes), keyframe);
    });
  image_sub_ = std::make_unique<flux_wrapper::Subscription<sensor_msgs::msg::Image>>(
    *this, "~/input/image", rclcpp::SensorDataQoS(),
    [this](const flux_wrapper::View<sensor_msgs::msg::Image> & image) { on_image(image); });
  rate_timer_ = create_wall_timer(
    milliseconds(declare_parameter<int>("encoder.rate_update_ms")), [this] { on_rate_timer(); });
}

void TeleopVideo::on_image(const flux_wrapper::View<sensor_msgs::msg::Image> & image)
{
  const nanoseconds now = tierlink::steady_now();
  if (!gate_.pass(now)) {
    return;
  }
  if (uplink_->take_keyframe_request(stream_)) {
    encoder_->force_keyframe();
  }
  const auto data = image.data();
  encoder_->push(
    RawFrame{data.data(), image.width(), image.height(), image.step(), image.encoding(), now});
}

void TeleopVideo::on_rate_timer()
{
  const auto [decision, feedback] = uplink_->status();
  if (!decision) {
    return;
  }
  const auto kbps =
    static_cast<std::uint32_t>(static_cast<double>(decision->target_bps) * budget_share_ / 1000);
  encoder_->set_bitrate(kbps);
  allowance_pub_->send(
    tierlink::encode_bps(
      policy_.monitor_allowance(*decision, std::uint64_t{kbps} * 1000, feedback)));
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "encoder %u kbit/s, queue %ld ms, stall %ld ms, %lu B in flight", kbps,
    std::chrono::duration_cast<milliseconds>(feedback.queue_delay).count(),
    std::chrono::duration_cast<milliseconds>(feedback.stall).count(), feedback.in_flight_bytes);
}

}  // namespace teleop_epoch

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_epoch::TeleopVideo)
