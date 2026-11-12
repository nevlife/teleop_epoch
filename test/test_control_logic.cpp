#include "control_logic.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <vector>

using teleop_epoch::ArmRequest;
using teleop_epoch::ControlLogic;
using teleop_epoch::MotionCommand;
using teleop_epoch::SteadyNs;
using teleop_epoch::StopCommand;
using teleop_epoch::UnixNs;

namespace
{

constexpr std::int64_t kMs = 1'000'000;

ControlLogic logic()
{
  return ControlLogic("r01", std::chrono::milliseconds(250), std::chrono::milliseconds(50));
}

std::vector<std::uint8_t> motion(std::uint64_t seq, std::int64_t sent_ms, std::uint64_t epoch = 10)
{
  return teleop_epoch::encode(MotionCommand{
    "r01", "s1", epoch, seq, UnixNs{sent_ms * kMs}, std::chrono::milliseconds(200), 0.5, 0.1,
    true});
}

}  // namespace

TEST(Messages, RoundTripAndRefuseTruncatedOrForeignVersions)
{
  const MotionCommand m{"r01", "s1",  10,  3, UnixNs{-5}, std::chrono::milliseconds(200),
                        0.5,   -0.25, true};
  const auto back = teleop_epoch::decode_motion(teleop_epoch::encode(m));
  ASSERT_TRUE(back);
  EXPECT_EQ(back->session_id, "s1");
  EXPECT_EQ(back->sequence, 3u);
  EXPECT_EQ(back->sent.ns, -5);
  EXPECT_EQ(back->valid_for, std::chrono::milliseconds(200));
  EXPECT_EQ(back->angular_rps, -0.25);
  auto bytes = teleop_epoch::encode(m);
  bytes.pop_back();
  EXPECT_FALSE(teleop_epoch::decode_motion(bytes));
  bytes = teleop_epoch::encode(m);
  bytes[0] = 99;
  EXPECT_FALSE(teleop_epoch::decode_motion(bytes));
  EXPECT_FALSE(teleop_epoch::decode_arm(teleop_epoch::encode(m)));
}

TEST(ControlLogic, ArmsDrivesAndReportsState)
{
  auto c = logic();
  EXPECT_FALSE(c.on_motion(motion(0, 1000), UnixNs{1000 * kMs}, SteadyNs{0}).motion);
  const auto armed = c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s1", 10}), SteadyNs{0});
  ASSERT_TRUE(armed.state);
  EXPECT_TRUE(armed.state->armed);
  const auto out = c.on_motion(motion(0, 1000), UnixNs{1000 * kMs}, SteadyNs{1});
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->linear_mps, 0.5);
  const auto stale = c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s0", 9}), SteadyNs{2});
  ASSERT_TRUE(stale.state);
  EXPECT_FALSE(stale.state->armed);
  EXPECT_EQ(stale.state->reason, "stale epoch");
}

TEST(ControlLogic, OtherRobotsAreIgnored)
{
  auto c = logic();
  EXPECT_FALSE(c.on_arm(teleop_epoch::encode(ArmRequest{"r02", "s1", 10}), SteadyNs{0}).state);
  c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s1", 10}), SteadyNs{0});
  EXPECT_FALSE(c.on_stop(teleop_epoch::encode(StopCommand{"r02", "s1", 10})).state);
}

TEST(ControlLogic, StopsAndTheWatchdogHaltAtOnce)
{
  auto c = logic();
  c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s1", 10}), SteadyNs{0});
  const auto stop = c.on_stop(teleop_epoch::encode(StopCommand{"r01", "other", 1}));
  ASSERT_TRUE(stop.motion && stop.state);
  EXPECT_EQ(stop.motion->linear_mps, 0.0);
  EXPECT_FALSE(stop.state->armed);
  EXPECT_FALSE(c.on_local_stop().motion);

  c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s2", 11}), SteadyNs{0});
  EXPECT_FALSE(c.on_tick(SteadyNs{200 * kMs}).motion);
  const auto trip = c.on_tick(SteadyNs{300 * kMs});
  ASSERT_TRUE(trip.motion && trip.state);
  EXPECT_EQ(trip.state->reason, "watchdog");
  EXPECT_FALSE(c.on_tick(SteadyNs{400 * kMs}).motion);
}
