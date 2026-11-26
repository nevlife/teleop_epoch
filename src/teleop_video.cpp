#include "teleop_video.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>
#include <memory>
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
  if (element == "auto") {
    return detect_encoder();
  }
  const auto kind = parse_encoder(element);
  if (!kind) {
    throw std::invalid_argument(
      "encoder.element must be auto, nvcudah265enc, nvv4l2h265enc or x265enc");
  }
  return *kind;
}

const char * kind_name(EncoderKind kind)
{
  switch (kind) {
    case EncoderKind::NvCudaH265:
      return "nvcudah265enc";
    case EncoderKind::Jetson:
      return "nvv4l2h265enc";
    case EncoderKind::X265:
      return "x265enc";
  }
  return "unknown";
}

}  // namespace

TeleopVideo::TeleopVideo(const rclcpp::NodeOptions & options)
: Node("teleop_video", options),
  budget_share_(declare_parameter<double>("encoder.budget_share")),
  fps_(declare_parameter<int>("encoder.fps")),
  session_(zenoh::Session::open(tierlink::make_config(
    "client", declare_parameter<std::vector<std::string>>("link.connect"), {},
    tierlink::kShortQueue)))
{
  const auto names = declare_parameter<std::vector<std::string>>("streams");
  const auto aimd = aimd_config(*this);
  budget_ = std::make_shared<tierlink::BudgetSlot>();
  const milliseconds max_delay(declare_parameter<int>("encoder.max_delay_ms"));
  const auto fec_group = static_cast<std::uint8_t>(declare_parameter<int>("link.fec_group"));
  std::vector<tierlink::StreamSpec> specs;
  for (const auto & name : names) {
    tierlink::StreamSpec video{name, tierlink::Tier::Teleop, tierlink::Delivery::Frame, true, 1};
    video.max_delay = max_delay;
    video.fec_group = fec_group;
    specs.push_back(video);
  }
  uplink_ = std::make_unique<tierlink::Uplink>(
    session_,
    tierlink::UplinkConfig{
      declare_parameter<std::string>("link.prefix"), tierlink::Tier::Teleop, std::move(specs),
      milliseconds(declare_parameter<int>("link.tick_ms")),
      milliseconds(declare_parameter<int>("link.burst_ms")),
      milliseconds(declare_parameter<int>("link.delay_window_ms")),
      milliseconds(declare_parameter<int>("link.report_ms")),
      static_cast<std::size_t>(declare_parameter<int>("link.chunk_bytes"))},
    std::make_unique<tierlink::Budgeted>(
      budget_, std::make_unique<tierlink::Aimd>(aimd),
      milliseconds(declare_parameter<int>("link.budget_expires_ms"))));
  alive_.emplace(session_.liveliness_declare_token(
    zenoh::KeyExpr(tierlink::alive_key(get_parameter("link.prefix").as_string(), "teleop_video"))));
  budget_sub_.emplace(
    session_, get_parameter("link.prefix").as_string(), tierlink::Tier::Teleop, budget_);

  const EncoderKind kind = encoder_kind(declare_parameter<std::string>("encoder.element"));
  RCLCPP_INFO(get_logger(), "encoder %s for %zu cameras", kind_name(kind), names.size());
  const auto width = static_cast<std::uint32_t>(declare_parameter<int>("encoder.width"));
  const auto start_kbps =
    static_cast<std::uint32_t>(aimd.start_bps * budget_share_ / 1000 / names.size());
  for (const auto & name : names) {
    auto camera = std::make_unique<Camera>(Camera{
      *uplink_->stream_id(name), FrameGate(nanoseconds(std::chrono::seconds(1)) / fps_),
      create_publisher<sensor_msgs::msg::CompressedImage>("~/output/" + name + "/encoded", 10),
      false, nullptr, nullptr});
    Camera * c = camera.get();
    c->encoder = std::make_unique<H265Encoder>(
      EncoderConfig{kind, width, static_cast<std::uint32_t>(fps_), start_kbps},
      [this, c](std::vector<std::uint8_t> bytes, bool keyframe) {
        if (c->encoded_pub->get_subscription_count() > 0) {
          sensor_msgs::msg::CompressedImage msg;
          msg.header.stamp = now();
          msg.format = "h265";
          msg.data = bytes;
          c->encoded_pub->publish(std::move(msg));
        }
        uplink_->push(c->stream, std::move(bytes), keyframe);
      });
    c->image_sub = std::make_unique<flux_wrapper::Subscription<sensor_msgs::msg::Image>>(
      *this, "~/input/" + name + "/image", rclcpp::SensorDataQoS(),
      [this, c](const flux_wrapper::View<sensor_msgs::msg::Image> & image) {
        on_image(*c, image);
      });
    cameras_.push_back(std::move(camera));
  }
  rate_timer_ = create_wall_timer(
    milliseconds(declare_parameter<int>("encoder.rate_update_ms")), [this] { on_rate_timer(); });
}

void TeleopVideo::on_image(
  Camera & camera, const flux_wrapper::View<sensor_msgs::msg::Image> & image)
{
  const nanoseconds now = tierlink::steady_now();
  if (!camera.gate.pass(now)) {
    return;
  }
  if (uplink_->take_keyframe_request(camera.stream)) {
    camera.encoder->force_keyframe();
  }
  const auto data = image.data();
  camera.encoder->push(
    RawFrame{data.data(), image.width(), image.height(), image.step(), image.encoding(), now});
}

void TeleopVideo::on_rate_timer()
{
  const auto [decision, feedback] = uplink_->status();
  // The cameras share the teleop budget equally; each one's parity pieces (link.fec_group) are
  // paced by the same budget.
  const double share = decision ? static_cast<double>(decision->target_bps) * budget_share_ /
                                    static_cast<double>(cameras_.size())
                                : 0.0;
  for (auto & c : cameras_) {
    const bool subscribed = c->encoded_pub->get_subscription_count() > 0;
    if (subscribed && !c->encoded_subscribed) {
      c->encoder->force_keyframe();
    }
    c->encoded_subscribed = subscribed;
    if (decision) {
      c->encoder->set_bitrate(
        static_cast<std::uint32_t>(share / (1.0 + uplink_->parity_ratio(c->stream)) / 1000));
    }
  }
  if (!decision) {
    return;
  }
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "teleop budget %lu kbit/s for %zu cameras, queue %ld ms, stall %ld ms, %lu B in flight",
    decision->target_bps / 1000, cameras_.size(),
    std::chrono::duration_cast<milliseconds>(feedback.queue_delay).count(),
    std::chrono::duration_cast<milliseconds>(feedback.stall).count(), feedback.in_flight_bytes);
}

}  // namespace teleop_epoch

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_epoch::TeleopVideo)
