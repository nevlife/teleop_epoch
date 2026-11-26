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
#include <vector>

namespace teleop_epoch
{

// The operator's cameras: each thinned to the target rate and encoded to H.265, at an equal share
// of the link manager's teleop budget (its own controller without one), and sent as one stream of a
// single teleop Uplink, so the link manager sees one teleop sender however many cameras there are.
class TeleopVideo : public rclcpp::Node
{
public:
  explicit TeleopVideo(const rclcpp::NodeOptions & options);

private:
  struct Camera
  {
    std::size_t stream;
    FrameGate gate;
    // The encoded stream for the blackbox, published only while something subscribes. The
    // encoder makes no periodic keyframe, so a new subscriber gets one forced.
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr encoded_pub;
    bool encoded_subscribed = false;
    std::unique_ptr<H265Encoder> encoder;
    std::unique_ptr<flux_wrapper::Subscription<sensor_msgs::msg::Image>> image_sub;
  };
  void on_image(Camera & camera, const flux_wrapper::View<sensor_msgs::msg::Image> & image);
  void on_rate_timer();

  double budget_share_;
  int fps_;
  zenoh::Session session_;
  std::unique_ptr<tierlink::Uplink> uplink_;
  std::optional<zenoh::LivelinessToken> alive_;
  std::shared_ptr<tierlink::BudgetSlot> budget_;
  std::optional<tierlink::BudgetSubscriber> budget_sub_;
  // Declared after the uplink: the encoders call it from GStreamer's threads, so they go first.
  std::vector<std::unique_ptr<Camera>> cameras_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
};

}  // namespace teleop_epoch

#endif  // TELEOP_VIDEO_HPP_
