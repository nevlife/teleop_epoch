#ifndef TELEOP_VIDEO_HPP_
#define TELEOP_VIDEO_HPP_

#include "frame_gate.hpp"
#include "h265_encoder.hpp"

#include <flux_wrapper/flux_wrapper.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tierlink/control.hpp>
#include <tierlink/zenoh_link.hpp>

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstddef>
#include <memory>
#include <optional>

namespace teleop_epoch
{

// The operator's front camera: thinned to the target rate, encoded to H.265 at the bitrate of the
// link manager's teleop budget (its own controller without one), and sent on the teleop tier.
class TeleopVideo : public rclcpp::Node
{
public:
  explicit TeleopVideo(const rclcpp::NodeOptions & options);

private:
  void on_image(const flux_wrapper::View<sensor_msgs::msg::Image> & image);
  void on_rate_timer();

  double budget_share_;
  int fps_;
  FrameGate gate_;
  zenoh::Session session_;
  std::unique_ptr<tierlink::Uplink> uplink_;
  std::optional<zenoh::LivelinessToken> alive_;
  std::size_t stream_;
  std::shared_ptr<tierlink::BudgetSlot> budget_;
  std::optional<tierlink::BudgetSubscriber> budget_sub_;
  // The encoded stream for the blackbox, published only while something subscribes. The encoder
  // makes no periodic keyframe, so a new subscriber gets one forced.
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr encoded_pub_;
  bool encoded_subscribed_ = false;
  // Declared after the uplink: it calls the uplink from GStreamer's thread, so it goes first.
  std::unique_ptr<H265Encoder> encoder_;

  std::unique_ptr<flux_wrapper::Subscription<sensor_msgs::msg::Image>> image_sub_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
};

}  // namespace teleop_epoch

#endif  // TELEOP_VIDEO_HPP_
