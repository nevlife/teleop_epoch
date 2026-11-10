#ifndef TELEOP_EPOCH__GUARD_HPP_
#define TELEOP_EPOCH__GUARD_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <variant>

// The vehicle's gate for remote motion commands. Commands are accepted only while armed, for the
// armed session and epoch, in increasing sequence, inside their validity window and with finite
// values. Arming needs an epoch greater than every epoch armed before, and a watchdog trip
// disarms until a new epoch arrives, so a command that a network queue releases late can never
// move the vehicle again. While the armed session is inside its watchdog, an arm from another
// session is refused, so a second operator cannot take over by mistake.
namespace teleop_epoch
{

using Nanos = std::chrono::nanoseconds;

// Wall-clock time as the operator stamps commands, and monotonic time for the watchdog. Distinct
// types, so the two are never compared.
struct UnixNs
{
  std::int64_t ns;
};
struct SteadyNs
{
  std::int64_t ns;
};

// Longest validity a command may claim.
inline constexpr Nanos kMaxValidFor = std::chrono::seconds(1);

struct MotionCommand
{
  std::string robot_id;
  std::string session_id;
  std::uint64_t session_epoch;
  std::uint64_t sequence;
  UnixNs sent;
  Nanos valid_for;
  double linear_mps;
  double angular_rps;
  bool deadman;
};

struct Motion
{
  double linear_mps;
  double angular_rps;
  bool deadman;
};

enum class Reject { NotArmed, WrongSession, OldSequence, Expired, FutureTimestamp, InvalidValue };

enum class StopKind { NotArmed, Watchdog, External };

struct StopReason
{
  StopKind kind;
  // Set by the caller for External: a remote stop, the peer leaving, a local emergency stop.
  std::string detail;
};

enum class ArmError { EmptySession, StaleEpoch, Busy };

class Guard
{
public:
  Guard(std::string robot_id, Nanos watchdog, Nanos future_skew);

  std::optional<ArmError> arm(const std::string & session_id, std::uint64_t epoch, SteadyNs now);
  void disarm(StopReason reason) { stop_ = std::move(reason); }
  bool armed() const { return !stop_.has_value(); }
  std::uint64_t epoch() const { return epoch_; }
  const std::optional<StopReason> & stop_reason() const { return stop_; }

  std::variant<Motion, Reject> accept(const MotionCommand & cmd, UnixNs now, SteadyNs now_steady);
  // Disarms when no command was accepted for longer than the watchdog; true on that trip.
  bool poll_watchdog(SteadyNs now);

private:
  std::string robot_id_;
  Nanos watchdog_;
  Nanos future_skew_;
  std::string session_id_;
  std::uint64_t epoch_ = 0;
  std::optional<std::uint64_t> last_sequence_;
  SteadyNs last_command_{0};
  std::optional<StopReason> stop_ = StopReason{StopKind::NotArmed, ""};
};

}  // namespace teleop_epoch

#endif  // TELEOP_EPOCH__GUARD_HPP_
