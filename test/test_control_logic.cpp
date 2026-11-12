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

using std::chrono::milliseconds;

constexpr teleop_epoch::Limits kAnyTurn{2.0, 1.0, 0.0};
constexpr teleop_epoch::Degrade kDegrade{
  milliseconds(150), milliseconds(150), milliseconds(500), milliseconds(1000), 0.5};

ControlLogic logic(teleop_epoch::Limits limits = kAnyTurn)
{
  return ControlLogic("r01", milliseconds(250), milliseconds(50), limits, kDegrade);
}

std::vector<std::uint8_t> drive(std::uint64_t seq, double linear, double angular)
{
  return teleop_epoch::encode(MotionCommand{
    "r01", "s1", 10, seq, UnixNs{1000 * kMs}, std::chrono::milliseconds(200), linear, angular,
    true});
}

ControlLogic armed(teleop_epoch::Limits limits = kAnyTurn)
{
  auto c = logic(limits);
  c.on_arm(teleop_epoch::encode(ArmRequest{"r01", "s1", 10}), SteadyNs{0});
  return c;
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

TEST(ControlLogic, ClampsToTheVehicleLimits)
{
  auto c = armed();
  const auto out = c.on_motion(drive(1, 3.0, -4.0), UnixNs{1000 * kMs}, SteadyNs{0});
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->linear_mps, 2.0);
  EXPECT_EQ(out.motion->angular_rps, -1.0);
}

TEST(ControlLogic, ACarLikeVehicleCannotTurnOnTheSpot)
{
  auto c = armed(teleop_epoch::Limits{1.5, 1.15, 1.31});
  auto out = c.on_motion(drive(1, 0.0, 0.8), UnixNs{1000 * kMs}, SteadyNs{0});
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->angular_rps, 0.0);
  out = c.on_motion(drive(2, -0.655, 0.8), UnixNs{1000 * kMs}, SteadyNs{0});
  ASSERT_TRUE(out.motion);
  EXPECT_NEAR(out.motion->angular_rps, 0.5, 1e-9);
}

TEST(ControlLogic, EstopDisarmsAndAsksToLatchAndResetOnlyAsksToRelease)
{
  auto c = armed();
  const auto stop = teleop_epoch::encode(StopCommand{"r01", "other", 0});
  const auto out = c.on_estop(stop);
  EXPECT_TRUE(out.estop);
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->linear_mps, 0.0);
  ASSERT_TRUE(out.state);
  EXPECT_FALSE(out.state->armed);
  EXPECT_EQ(out.state->reason, "e-stop");
  const auto reset = c.on_estop_reset(stop);
  EXPECT_TRUE(reset.estop_reset);
  EXPECT_FALSE(reset.state);
  EXPECT_FALSE(c.on_estop(teleop_epoch::encode(StopCommand{"r02", "other", 0})).estop);
}

TEST(ControlLogic, RecordsARejectionOncePerReason)
{
  auto c = logic();
  auto out = c.on_motion(drive(1, 0.1, 0.0), UnixNs{1000 * kMs}, SteadyNs{0});
  ASSERT_TRUE(out.event);
  EXPECT_EQ(*out.event, "motion rejected: not armed");
  EXPECT_FALSE(c.on_motion(drive(2, 0.1, 0.0), UnixNs{1000 * kMs}, SteadyNs{0}).event);
}

TEST(ControlLogic, LateVideoLimitsTheSpeedUntilItWasOnTimeForTheHold)
{
  auto c = armed();
  c.on_video_delay(milliseconds(200), SteadyNs{0});
  auto out = c.on_motion(drive(1, 1.5, 0.8), UnixNs{1000 * kMs}, SteadyNs{10 * kMs});
  ASSERT_TRUE(out.motion && out.state && out.event);
  EXPECT_EQ(out.motion->linear_mps, 0.5);
  EXPECT_EQ(out.motion->angular_rps, 0.25);
  EXPECT_TRUE(out.state->armed);
  EXPECT_EQ(out.state->reason, "speed limited: video 200 ms late");
  EXPECT_EQ(*out.event, out.state->reason);

  c.on_video_delay(milliseconds(10), SteadyNs{100 * kMs});
  out = c.on_motion(drive(2, 1.5, 0.0), UnixNs{1000 * kMs}, SteadyNs{500 * kMs});
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->linear_mps, 0.5);
  EXPECT_FALSE(out.state);
  out = c.on_motion(drive(3, 1.5, 0.0), UnixNs{1000 * kMs}, SteadyNs{1100 * kMs});
  ASSERT_TRUE(out.motion && out.state && out.event);
  EXPECT_EQ(out.motion->linear_mps, 1.5);
  EXPECT_EQ(out.state->reason, "");
  EXPECT_EQ(*out.event, "speed limit lifted");
}

TEST(ControlLogic, ALateCommandLimitsTheSpeed)
{
  auto c = armed();
  const auto out = c.on_motion(drive(1, 1.5, 0.0), UnixNs{1180 * kMs}, SteadyNs{0});
  ASSERT_TRUE(out.motion && out.state);
  EXPECT_EQ(out.motion->linear_mps, 0.5);
  EXPECT_EQ(out.state->reason, "speed limited: command 180 ms late");
}

TEST(ControlLogic, AnOldVideoReportCountsAsNone)
{
  auto c = armed();
  c.on_video_delay(milliseconds(300), SteadyNs{0});
  const auto out = c.on_motion(drive(1, 1.5, 0.0), UnixNs{1000 * kMs}, SteadyNs{600 * kMs});
  ASSERT_TRUE(out.motion);
  EXPECT_EQ(out.motion->linear_mps, 1.5);
  EXPECT_FALSE(out.state);
}

TEST(Messages, HopRoundTrips)
{
  const auto rtt =
    teleop_epoch::decode_hop(teleop_epoch::encode_hop(std::chrono::milliseconds(42)));
  ASSERT_TRUE(rtt);
  EXPECT_EQ(*rtt, std::chrono::milliseconds(42));
}
