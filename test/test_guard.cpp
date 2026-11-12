#include "guard.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <variant>

using teleop_epoch::ArmError;
using teleop_epoch::Guard;
using teleop_epoch::Motion;
using teleop_epoch::MotionCommand;
using teleop_epoch::Reject;
using teleop_epoch::SteadyNs;
using teleop_epoch::UnixNs;

namespace
{

constexpr std::int64_t kMs = 1'000'000;

Guard guard()
{
  return Guard("rover-01", std::chrono::milliseconds(250), std::chrono::milliseconds(50));
}

MotionCommand command(std::uint64_t sequence, std::int64_t sent_ms)
{
  return MotionCommand{
    "rover-01", "session-a", 10,  sequence, UnixNs{sent_ms * kMs}, std::chrono::milliseconds(200),
    0.5,        0.2,         true};
}

std::optional<Reject> rejected(const std::variant<Motion, Reject> & r)
{
  if (const auto * reject = std::get_if<Reject>(&r)) {
    return *reject;
  }
  return std::nullopt;
}

}  // namespace

TEST(Guard, RequiresIncreasingEpochAndSequence)
{
  auto g = guard();
  EXPECT_FALSE(g.arm("session-a", 10, SteadyNs{0}));
  EXPECT_EQ(g.arm("session-b", 10, SteadyNs{0}), ArmError::StaleEpoch);
  EXPECT_FALSE(rejected(g.accept(command(0, 1000), UnixNs{1100 * kMs}, SteadyNs{100})));
  EXPECT_EQ(
    rejected(g.accept(command(0, 1100), UnixNs{1100 * kMs}, SteadyNs{110})), Reject::OldSequence);
}

TEST(Guard, RejectsExpiredFutureAndInvalidCommands)
{
  auto g = guard();
  g.arm("session-a", 10, SteadyNs{0});
  EXPECT_EQ(
    rejected(g.accept(command(1, 1000), UnixNs{1300 * kMs}, SteadyNs{10})), Reject::Expired);
  EXPECT_EQ(
    rejected(g.accept(command(2, 1400), UnixNs{1300 * kMs}, SteadyNs{20})),
    Reject::FutureTimestamp);
  auto nan = command(3, 1300);
  nan.linear_mps = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(rejected(g.accept(nan, UnixNs{1300 * kMs}, SteadyNs{30})), Reject::InvalidValue);
  auto long_validity = command(4, 1300);
  long_validity.valid_for = std::chrono::milliseconds(1500);
  EXPECT_EQ(
    rejected(g.accept(long_validity, UnixNs{1300 * kMs}, SteadyNs{40})), Reject::InvalidValue);
}

TEST(Guard, OtherSessionsAreRefused)
{
  auto g = guard();
  g.arm("session-a", 10, SteadyNs{0});
  auto other = command(1, 1000);
  other.session_epoch = 9;
  EXPECT_EQ(rejected(g.accept(other, UnixNs{1000 * kMs}, SteadyNs{1})), Reject::WrongSession);
  other = command(1, 1000);
  other.robot_id = "rover-02";
  EXPECT_EQ(rejected(g.accept(other, UnixNs{1000 * kMs}, SteadyNs{1})), Reject::WrongSession);
}

TEST(Guard, WatchdogLatchesUntilANewEpoch)
{
  auto g = guard();
  g.arm("session-a", 10, SteadyNs{0});
  EXPECT_FALSE(rejected(g.accept(command(1, 1000), UnixNs{1000 * kMs}, SteadyNs{10})));
  EXPECT_FALSE(g.poll_watchdog(SteadyNs{250 * kMs + 10}));
  EXPECT_TRUE(g.poll_watchdog(SteadyNs{260 * kMs + 11}));
  EXPECT_EQ(g.stop_reason()->kind, teleop_epoch::StopKind::Watchdog);
  EXPECT_EQ(
    rejected(g.accept(command(2, 1000), UnixNs{1000 * kMs}, SteadyNs{270 * kMs})),
    Reject::NotArmed);
  EXPECT_TRUE(g.arm("session-a", 10, SteadyNs{270 * kMs}));
  EXPECT_FALSE(g.arm("session-b", 11, SteadyNs{270 * kMs}));
}

TEST(Guard, ALiveSessionKeepsOthersFromArming)
{
  auto g = guard();
  g.arm("session-a", 10, SteadyNs{0});
  EXPECT_FALSE(rejected(g.accept(command(1, 1000), UnixNs{1000 * kMs}, SteadyNs{100 * kMs})));
  EXPECT_EQ(g.arm("session-b", 11, SteadyNs{300 * kMs}), ArmError::Busy);
  EXPECT_FALSE(rejected(g.accept(command(2, 1000), UnixNs{1000 * kMs}, SteadyNs{300 * kMs})));
  EXPECT_FALSE(g.arm("session-b", 12, SteadyNs{551 * kMs}));

  g.disarm(teleop_epoch::StopReason{teleop_epoch::StopKind::External, "remote stop"});
  EXPECT_FALSE(g.arm("session-c", 13, SteadyNs{552 * kMs}));
}

TEST(Guard, ReleasedDeadmanCommandsAStop)
{
  auto g = guard();
  g.arm("session-a", 10, SteadyNs{0});
  auto cmd = command(1, 1000);
  cmd.deadman = false;
  const auto motion = std::get<Motion>(g.accept(cmd, UnixNs{1000 * kMs}, SteadyNs{1}));
  EXPECT_EQ(motion.linear_mps, 0.0);
  EXPECT_EQ(motion.angular_rps, 0.0);
  EXPECT_FALSE(motion.deadman);
}
