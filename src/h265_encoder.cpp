#include "h265_encoder.hpp"

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/video/video.h>

#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace teleop_epoch
{

namespace
{

struct Format
{
  const char * gst;
  std::uint32_t bytes_per_pixel;
};

Format format_of(std::string_view encoding)
{
  if (encoding == "rgb8") return {"RGB", 3};
  if (encoding == "bgr8") return {"BGR", 3};
  if (encoding == "rgba8") return {"RGBA", 4};
  if (encoding == "bgra8") return {"BGRA", 4};
  if (encoding == "mono8") return {"GRAY8", 1};
  throw std::invalid_argument("unsupported image encoding: " + std::string(encoding));
}

// No periodic keyframe: x265 and the Jetson encoder take a count, not "infinite".
constexpr const char * kNoPeriodicKeyframe = "1000000";

// nvcudah265enc takes NV12; the others take I420.
const char * scaled_format(EncoderKind kind)
{
  return kind == EncoderKind::NvCudaH265 ? "NV12" : "I420";
}

std::string encoder_stage(const EncoderConfig & c)
{
  const std::string kbps = std::to_string(c.bitrate_kbps);
  switch (c.kind) {
    case EncoderKind::NvCudaH265:
      return "nvcudah265enc name=enc preset=p1 tune=ultra-low-latency rate-control=cbr "
             "zero-reorder-delay=true b-frames=0 gop-size=-1 bitrate=" +
             kbps;
    case EncoderKind::Jetson:
      return "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h265enc name=enc "
             "control-rate=1 maxperf-enable=true insert-sps-pps=true iframeinterval=" +
             std::string(kNoPeriodicKeyframe) + " idrinterval=" + kNoPeriodicKeyframe +
             " bitrate=" + std::to_string(c.bitrate_kbps * 1000);
    case EncoderKind::X265:
      return "x265enc name=enc tune=zerolatency speed-preset=ultrafast key-int-max=" +
             std::string(kNoPeriodicKeyframe) + " bitrate=" + kbps;
  }
  throw std::logic_error("unknown encoder kind");
}

}  // namespace

std::optional<EncoderKind> parse_encoder(std::string_view element)
{
  if (element == "nvcudah265enc") return EncoderKind::NvCudaH265;
  if (element == "nvv4l2h265enc") return EncoderKind::Jetson;
  if (element == "x265enc") return EncoderKind::X265;
  return std::nullopt;
}

H265Encoder::H265Encoder(const EncoderConfig & config, Output output)
: config_(config), output_(std::move(output))
{
  static std::once_flag init;
  std::call_once(init, [] { gst_init(nullptr, nullptr); });
}

H265Encoder::~H265Encoder()
{
  if (pipeline_ != nullptr) {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    gst_object_unref(encoder_);
    gst_object_unref(src_);
    gst_object_unref(pipeline_);
  }
}

void H265Encoder::start(const RawFrame & frame)
{
  const Format f = format_of(frame.encoding);
  // Even sizes: 4:2:0 chroma needs them.
  const std::uint32_t height = (config_.width * frame.height / frame.width + 1) / 2 * 2;
  const std::string description =
    "appsrc name=src is-live=true format=time max-buffers=1 leaky-type=downstream "
    "caps=video/x-raw,format=" +
    std::string(f.gst) + ",width=" + std::to_string(frame.width) +
    ",height=" + std::to_string(frame.height) + ",framerate=" + std::to_string(config_.fps) +
    "/1 ! videoconvert ! videoscale ! "
    "video/x-raw,format=" +
    std::string(scaled_format(config_.kind)) + ",width=" + std::to_string(config_.width) +
    ",height=" + std::to_string(height) + " ! " + encoder_stage(config_) +
    " ! h265parse config-interval=-1 ! video/x-h265,stream-format=byte-stream,alignment=au ! "
    "appsink name=sink sync=false emit-signals=true";
  GError * error = nullptr;
  pipeline_ = gst_parse_launch(description.c_str(), &error);
  if (error != nullptr) {
    const std::string message = error->message;
    g_error_free(error);
    if (pipeline_ != nullptr) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
    throw std::runtime_error("cannot build the encoder pipeline: " + message);
  }
  src_ = gst_bin_get_by_name(GST_BIN(pipeline_), "src");
  encoder_ = gst_bin_get_by_name(GST_BIN(pipeline_), "enc");
  GstElement * sink = gst_bin_get_by_name(GST_BIN(pipeline_), "sink");
  g_signal_connect(sink, "new-sample", G_CALLBACK(&H265Encoder::on_sample), this);
  gst_object_unref(sink);
  if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    throw std::runtime_error("the encoder pipeline does not start");
  }
}

void H265Encoder::push(const RawFrame & frame)
{
  if (pipeline_ == nullptr) {
    start(frame);
    first_pts_ = frame.pts;
  }
  const std::uint32_t row = frame.width * format_of(frame.encoding).bytes_per_pixel;
  GstBuffer * buffer = gst_buffer_new_allocate(nullptr, row * frame.height, nullptr);
  GstMapInfo map;
  gst_buffer_map(buffer, &map, GST_MAP_WRITE);
  for (std::uint32_t y = 0; y < frame.height; ++y) {
    std::memcpy(map.data + y * row, frame.data + y * frame.step, row);
  }
  gst_buffer_unmap(buffer, &map);
  GST_BUFFER_PTS(buffer) = static_cast<GstClockTime>((frame.pts - *first_pts_).count());
  gst_app_src_push_buffer(GST_APP_SRC(src_), buffer);
}

void H265Encoder::set_bitrate(std::uint32_t kbps)
{
  // x265 restarts its GOP with a keyframe on every bitrate change, so small changes are left out.
  const std::uint32_t old = config_.bitrate_kbps;
  if ((kbps > old ? kbps - old : old - kbps) * 10 < old) {
    return;
  }
  config_.bitrate_kbps = kbps;
  if (encoder_ == nullptr) {
    return;
  }
  const guint value = config_.kind == EncoderKind::Jetson ? kbps * 1000 : kbps;
  g_object_set(encoder_, "bitrate", value, nullptr);
}

void H265Encoder::force_keyframe()
{
  if (src_ == nullptr) {
    return;
  }
  gst_element_send_event(
    src_, gst_video_event_new_downstream_force_key_unit(
            GST_CLOCK_TIME_NONE, GST_CLOCK_TIME_NONE, GST_CLOCK_TIME_NONE, TRUE, 0));
}

GstFlowReturn H265Encoder::on_sample(GstElement * sink, gpointer self)
{
  GstSample * sample = gst_app_sink_pull_sample(GST_APP_SINK(sink));
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  GstMapInfo map;
  gst_buffer_map(buffer, &map, GST_MAP_READ);
  std::vector<std::uint8_t> bytes(map.data, map.data + map.size);
  gst_buffer_unmap(buffer, &map);
  const bool keyframe = !GST_BUFFER_FLAG_IS_SET(buffer, GST_BUFFER_FLAG_DELTA_UNIT);
  gst_sample_unref(sample);
  static_cast<H265Encoder *>(self)->output_(std::move(bytes), keyframe);
  return GST_FLOW_OK;
}

}  // namespace teleop_epoch
