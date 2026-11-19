#ifndef CONTROL_LOGIC_HPP_
#define CONTROL_LOGIC_HPP_

#include "guard.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace teleop_epoch
{

using tierlink::teleop::ArmRequest;
using tierlink::teleop::ArmState;
using tierlink::teleop::decode_arm;
using tierlink::teleop::decode_motion;
using tierlink::teleop::decode_stop;
using tierlink::teleop::encode;
using tierlink::teleop::encode_hop;
using tierlink::teleop::StopCommand;

// What a control event asks the node to do: drive (a zero motion halts at once instead of waiting
// for the base's own timeout), tell the operator the arm state, latch or reset the vehicle's
// e-stop, and record an event.
struct ControlOutput
{
  std::optional<Motion> motion;
  std::optional<ArmState> state;
  bool estop = false;
  bool estop_reset = false;
  std::optional<std::string> event;
};

// What the vehicle can do. min_turn_radius_m > 0 is a car-like (Ackermann) vehicle: it cannot turn
// on the spot, so the yaw rate is capped at |linear| / radius. Zero is a vehicle that can.
struct Limits
{
  double max_linear_mps;
  double max_angular_rps;
  double min_turn_radius_m;
};

// A slower limit while the operator's view or commands are late, before the watchdog stops the
// vehicle. Video delay is the teleop tier's excess delay from its link reports; a report older than
// report_timeout counts as no report. The limit is lifted once neither was late for hold.
struct Degrade
{
  Nanos video_delay;
  Nanos command_age;
  Nanos report_timeout;
  Nanos hold;
  double linear_mps;
};

// Decodes the operator's control messages and runs them through the guard.
class ControlLogic
{
public:
  ControlLogic(
    std::string robot_id, Nanos watchdog, Nanos future_skew, Limits limits, Degrade degrade);

  ControlOutput on_arm(const std::vector<std::uint8_t> & message, SteadyNs now);
  ControlOutput on_motion(const std::vector<std::uint8_t> & message, UnixNs now, SteadyNs steady);
  ControlOutput on_stop(const std::vector<std::uint8_t> & message);
  ControlOutput on_estop(const std::vector<std::uint8_t> & message);
  ControlOutput on_estop_reset(const std::vector<std::uint8_t> & message);
  ControlOutput on_local_stop();
  ControlOutput on_tick(SteadyNs now);
  void on_video_delay(Nanos delay, SteadyNs now);

private:
  ControlOutput stopped(const std::string & reason);
  ArmState state(bool armed, const std::string & reason) const;
  // The reason the speed is limited for a command that took age to arrive; empty when it is not.
  std::string late(Nanos age, SteadyNs now);

  std::string robot_id_;
  Guard guard_;
  Limits limits_;
  Degrade degrade_;
  std::optional<std::pair<SteadyNs, Nanos>> video_delay_;
  std::optional<SteadyNs> last_late_;
  std::string limit_reason_;
  std::string session_id_;
  // A rejected command is recorded once per reason, not at the operator's command rate.
  std::optional<Reject> last_reject_;
};

}  // namespace teleop_epoch

#endif  // CONTROL_LOGIC_HPP_
