#ifndef H265_ENCODER_HPP_
#define H265_ENCODER_HPP_

#include <gst/gst.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace teleop_epoch
{

// nvh265enc: NVIDIA GPU; it changes bitrate without a keyframe. Older GStreamer releases call
// it nvcudah265enc, with other option names.
// nvv4l2h265enc: Jetson AGX Orin and Orin NX. x265enc: CPU, for hosts without an encoder (Jetson
// Orin Nano) and for tests.
enum class EncoderKind { NvH265, Jetson, X265 };

std::optional<EncoderKind> parse_encoder(std::string_view element);
// The first of Jetson, NvH265 that encodes a test frame on this host, else X265.
EncoderKind detect_encoder();

struct EncoderConfig
{
  EncoderKind kind;
  std::uint32_t width;
  // Nominal rate for the encoder's rate control; frames carry their own timestamps.
  std::uint32_t fps;
  std::uint32_t bitrate_kbps;
};

struct RawFrame
{
  const std::uint8_t * data;
  std::uint32_t width;
  std::uint32_t height;
  std::uint32_t step;
  // A sensor_msgs/Image encoding: rgb8, bgr8, rgba8, bgra8 or mono8.
  std::string_view encoding;
  std::chrono::nanoseconds pts;
};

// Scales to the configured width keeping the aspect ratio (VIC, CUDA or CPU by kind), and encodes
// H.265 with no periodic keyframe: keyframes come at start and on force_keyframe(). Encoded access
// units are handed to the output callback on GStreamer's streaming thread.
class H265Encoder
{
public:
  using Output = std::function<void(std::vector<std::uint8_t>, bool keyframe)>;

  H265Encoder(const EncoderConfig & config, Output output);
  ~H265Encoder();
  H265Encoder(const H265Encoder &) = delete;
  H265Encoder & operator=(const H265Encoder &) = delete;

  // The pipeline is built on the first frame, when the input size and format are known.
  void push(const RawFrame & frame);
  void set_bitrate(std::uint32_t kbps);
  void force_keyframe();

private:
  void start(const RawFrame & frame);
  static GstFlowReturn on_sample(GstElement * sink, gpointer self);

  EncoderConfig config_;
  Output output_;
  GstElement * pipeline_ = nullptr;
  GstElement * src_ = nullptr;
  GstElement * encoder_ = nullptr;
  std::optional<std::chrono::nanoseconds> first_pts_;
};

}  // namespace teleop_epoch

#endif  // H265_ENCODER_HPP_
