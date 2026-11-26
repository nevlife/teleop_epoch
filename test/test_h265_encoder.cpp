#include "h265_encoder.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

using teleop_epoch::EncoderKind;
using teleop_epoch::H265Encoder;

namespace
{

struct Collected
{
  std::mutex mutex;
  std::condition_variable cv;
  std::vector<bool> keyframes;

  bool wait_for(std::size_t n)
  {
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, std::chrono::seconds(10), [&] { return keyframes.size() >= n; });
  }
};

// Pushes frames 1/15 s apart, waiting for each to come out, so none is dropped by the leaky input.
// Before every frame the bitrate moves by `step_kbps`, as the link controller does.
void encode(
  H265Encoder & enc, Collected & out, std::vector<std::uint8_t> & image, int from, int to,
  std::uint32_t step_kbps)
{
  for (int i = from; i < to; ++i) {
    image[static_cast<std::size_t>(i) % image.size()] ^= 0xFF;
    enc.set_bitrate(1000 + static_cast<std::uint32_t>(i) * step_kbps);
    enc.push({image.data(), 320, 240, 320 * 3, "bgr8", std::chrono::milliseconds(i * 66)});
    ASSERT_TRUE(out.wait_for(static_cast<std::size_t>(i + 1)));
  }
}

void expect_keyframes_only_on_request(EncoderKind kind, std::uint32_t step_kbps)
{
  Collected out;
  H265Encoder enc({kind, 320, 15, 1000}, [&out](std::vector<std::uint8_t> bytes, bool key) {
    ASSERT_FALSE(bytes.empty());
    std::lock_guard<std::mutex> lock(out.mutex);
    out.keyframes.push_back(key);
    out.cv.notify_one();
  });
  std::vector<std::uint8_t> image(320 * 240 * 3, 128);
  encode(enc, out, image, 0, 10, step_kbps);
  enc.force_keyframe();
  encode(enc, out, image, 10, 20, step_kbps);

  std::lock_guard<std::mutex> lock(out.mutex);
  EXPECT_TRUE(out.keyframes[0]);
  int later = 0;
  for (std::size_t i = 1; i < out.keyframes.size(); ++i) {
    later += out.keyframes[i] ? 1 : 0;
  }
  EXPECT_EQ(later, 1);
  for (std::size_t i = 1; i < 10; ++i) {
    EXPECT_FALSE(out.keyframes[i]);
  }
}

}  // namespace

// Steps under a tenth of the bitrate do not reach the encoder, so x265 keeps its GOP.
TEST(H265Encoder, X265KeyframesOnlyOnRequestUnderSmallBitrateSteps)
{
  expect_keyframes_only_on_request(EncoderKind::X265, 5);
}

TEST(H265Encoder, NvcudaKeyframesOnlyOnRequestWhileTheBitrateChanges)
{
  gst_init(nullptr, nullptr);
  GstElementFactory * nvenc = gst_element_factory_find("nvcudah265enc");
  if (nvenc == nullptr) {
    GTEST_SKIP() << "no nvcudah265enc on this host";
  }
  gst_object_unref(nvenc);
  expect_keyframes_only_on_request(EncoderKind::NvCudaH265, 150);
}

TEST(H265Encoder, DetectedEncoderKeepsKeyframesOnlyOnRequest)
{
  expect_keyframes_only_on_request(teleop_epoch::detect_encoder(), 150);
}

TEST(H265Encoder, UnknownElementsAreNotParsed)
{
  EXPECT_EQ(teleop_epoch::parse_encoder("nvcudah265enc"), EncoderKind::NvCudaH265);
  EXPECT_EQ(teleop_epoch::parse_encoder("nvv4l2h265enc"), EncoderKind::Jetson);
  EXPECT_FALSE(teleop_epoch::parse_encoder("nvh265enc"));
}
