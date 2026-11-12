#include "guard.hpp"

#include <cmath>
#include <string>
#include <utility>

namespace teleop_epoch
{

Guard::Guard(std::string robot_id, Nanos watchdog, Nanos future_skew)
: robot_id_(std::move(robot_id)), watchdog_(watchdog), future_skew_(future_skew)
{
}

std::optional<ArmError> Guard::arm(
  const std::string & session_id, std::uint64_t epoch, SteadyNs now)
{
  if (session_id.empty()) {
    return ArmError::EmptySession;
  }
  if (epoch <= epoch_) {
    return ArmError::StaleEpoch;
  }
  if (armed() && session_id != session_id_ && now.ns - last_command_.ns <= watchdog_.count()) {
    return ArmError::Busy;
  }
  session_id_ = session_id;
  epoch_ = epoch;
  last_sequence_.reset();
  last_command_ = now;
  stop_.reset();
  return std::nullopt;
}

std::variant<Motion, Reject> Guard::accept(
  const MotionCommand & cmd, UnixNs now, SteadyNs now_steady)
{
  if (!armed()) {
    return Reject::NotArmed;
  }
  if (cmd.robot_id != robot_id_ || cmd.session_id != session_id_ || cmd.session_epoch != epoch_) {
    return Reject::WrongSession;
  }
  if (last_sequence_ && cmd.sequence <= *last_sequence_) {
    return Reject::OldSequence;
  }
  if (
    cmd.valid_for <= Nanos{0} || cmd.valid_for > kMaxValidFor || !std::isfinite(cmd.linear_mps) ||
    !std::isfinite(cmd.angular_rps)) {
    return Reject::InvalidValue;
  }
  if (cmd.sent.ns > now.ns + future_skew_.count()) {
    return Reject::FutureTimestamp;
  }
  if (now.ns - cmd.sent.ns > cmd.valid_for.count()) {
    return Reject::Expired;
  }
  last_sequence_ = cmd.sequence;
  last_command_ = now_steady;
  // Releasing the dead-man switch is a valid command to stand still.
  if (!cmd.deadman) {
    return Motion{0.0, 0.0, false};
  }
  return Motion{cmd.linear_mps, cmd.angular_rps, true};
}

bool Guard::poll_watchdog(SteadyNs now)
{
  if (!armed() || now.ns - last_command_.ns <= watchdog_.count()) {
    return false;
  }
  disarm(StopReason{StopKind::Watchdog, ""});
  return true;
}

}  // namespace teleop_epoch
