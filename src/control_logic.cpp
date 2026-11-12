#include "control_logic.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace teleop_epoch
{

namespace
{

const char * reject_name(Reject r)
{
  switch (r) {
    case Reject::NotArmed:
      return "not armed";
    case Reject::WrongSession:
      return "wrong session";
    case Reject::OldSequence:
      return "old sequence";
    case Reject::Expired:
      return "expired";
    case Reject::FutureTimestamp:
      return "future timestamp";
    case Reject::InvalidValue:
      return "invalid value";
  }
  return "unknown";
}

Motion limited(Motion m, const Limits & l)
{
  m.linear_mps = std::clamp(m.linear_mps, -l.max_linear_mps, l.max_linear_mps);
  double cap = l.max_angular_rps;
  if (l.min_turn_radius_m > 0.0) {
    cap = std::min(cap, std::abs(m.linear_mps) / l.min_turn_radius_m);
  }
  m.angular_rps = std::clamp(m.angular_rps, -cap, cap);
  return m;
}

std::string late_by(const char * what, Nanos delay)
{
  return std::string("speed limited: ") + what + " " +
         std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(delay).count()) +
         " ms late";
}

}  // namespace

ControlLogic::ControlLogic(
  std::string robot_id, Nanos watchdog, Nanos future_skew, Limits limits, Degrade degrade)
: robot_id_(robot_id),
  guard_(std::move(robot_id), watchdog, future_skew),
  limits_(limits),
  degrade_(degrade)
{
}

void ControlLogic::on_video_delay(Nanos delay, SteadyNs now)
{
  video_delay_ = std::make_pair(now, delay);
}

std::string ControlLogic::late(Nanos age, SteadyNs now)
{
  std::string reason;
  if (
    video_delay_ && now.ns - video_delay_->first.ns <= degrade_.report_timeout.count() &&
    video_delay_->second > degrade_.video_delay) {
    reason = late_by("video", video_delay_->second);
  } else if (age > degrade_.command_age) {
    reason = late_by("command", age);
  }
  if (!reason.empty()) {
    last_late_ = now;
    return reason;
  }
  if (last_late_ && now.ns - last_late_->ns < degrade_.hold.count()) {
    return limit_reason_;
  }
  return "";
}

ArmState ControlLogic::state(bool armed, const std::string & reason) const
{
  return ArmState{robot_id_, session_id_, guard_.epoch(), armed, armed ? limit_reason_ : reason};
}

ControlOutput ControlLogic::stopped(const std::string & reason)
{
  const bool was_armed = guard_.armed();
  guard_.disarm(StopReason{StopKind::External, reason});
  if (!was_armed) {
    return ControlOutput{std::nullopt, state(false, reason)};
  }
  return ControlOutput{Motion{0.0, 0.0, false}, state(false, reason)};
}

ControlOutput ControlLogic::on_arm(const std::vector<std::uint8_t> & message, SteadyNs now)
{
  const auto arm = decode_arm(message);
  if (!arm || arm->robot_id != robot_id_) {
    return {};
  }
  const auto error = guard_.arm(arm->session_id, arm->epoch, now);
  if (error) {
    const char * reason = *error == ArmError::StaleEpoch ? "stale epoch"
                          : *error == ArmError::Busy     ? "another session is armed"
                                                         : "empty session";
    return ControlOutput{
      std::nullopt, ArmState{robot_id_, arm->session_id, arm->epoch, false, reason}};
  }
  session_id_ = arm->session_id;
  return ControlOutput{std::nullopt, state(true, "")};
}

ControlOutput ControlLogic::on_motion(
  const std::vector<std::uint8_t> & message, UnixNs now, SteadyNs steady)
{
  const auto cmd = decode_motion(message);
  if (!cmd) {
    return {};
  }
  const auto result = guard_.accept(*cmd, now, steady);
  if (const auto * motion = std::get_if<Motion>(&result)) {
    last_reject_.reset();
    ControlOutput out;
    const std::string reason = late(Nanos(now.ns - cmd->sent.ns), steady);
    Limits limits = limits_;
    if (!reason.empty()) {
      // A vehicle that turns on the spot keeps the ratio of turn to speed.
      limits.max_angular_rps *= degrade_.linear_mps / limits.max_linear_mps;
      limits.max_linear_mps = degrade_.linear_mps;
    }
    out.motion = limited(*motion, limits);
    const bool changed = reason.empty() != limit_reason_.empty();
    limit_reason_ = reason;
    if (changed) {
      out.state = state(true, "");
      out.event = reason.empty() ? "speed limit lifted" : reason;
    }
    return out;
  }
  const Reject reject = std::get<Reject>(result);
  if (last_reject_ == reject) {
    return {};
  }
  last_reject_ = reject;
  ControlOutput out;
  out.event = std::string("motion rejected: ") + reject_name(reject);
  return out;
}

ControlOutput ControlLogic::on_stop(const std::vector<std::uint8_t> & message)
{
  const auto stop = decode_stop(message);
  if (!stop || stop->robot_id != robot_id_) {
    return {};
  }
  return stopped("remote stop");
}

ControlOutput ControlLogic::on_estop(const std::vector<std::uint8_t> & message)
{
  const auto stop = decode_stop(message);
  if (!stop || stop->robot_id != robot_id_) {
    return {};
  }
  ControlOutput out = stopped("e-stop");
  out.estop = true;
  out.event = "e-stop from session " + stop->session_id;
  return out;
}

ControlOutput ControlLogic::on_estop_reset(const std::vector<std::uint8_t> & message)
{
  const auto stop = decode_stop(message);
  if (!stop || stop->robot_id != robot_id_) {
    return {};
  }
  ControlOutput out;
  out.estop_reset = true;
  out.event = "e-stop reset from session " + stop->session_id;
  return out;
}

ControlOutput ControlLogic::on_local_stop()
{
  return stopped("local stop");
}

ControlOutput ControlLogic::on_tick(SteadyNs now)
{
  if (!guard_.poll_watchdog(now)) {
    return {};
  }
  return ControlOutput{Motion{0.0, 0.0, false}, state(false, "watchdog")};
}

}  // namespace teleop_epoch
