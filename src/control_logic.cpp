#include "control_logic.hpp"

#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace teleop_epoch
{

ControlLogic::ControlLogic(std::string robot_id, Nanos watchdog, Nanos future_skew)
: robot_id_(robot_id), guard_(std::move(robot_id), watchdog, future_skew)
{
}

ArmState ControlLogic::state(bool armed, const std::string & reason) const
{
  return ArmState{robot_id_, session_id_, guard_.epoch(), armed, reason};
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
    return ControlOutput{*motion, std::nullopt};
  }
  return {};
}

ControlOutput ControlLogic::on_stop(const std::vector<std::uint8_t> & message)
{
  const auto stop = decode_stop(message);
  if (!stop || stop->robot_id != robot_id_) {
    return {};
  }
  return stopped("remote stop");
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
