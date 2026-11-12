#ifndef MESSAGES_HPP_
#define MESSAGES_HPP_

#include "guard.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// Teleop control messages on tierlink's control keys (arm, motion, stop, estop, estop_reset from
// the operator; state and hop from the vehicle). Little-endian, strings as u16 length and bytes,
// led by a version byte so a mismatched peer is refused instead of misread.
namespace teleop_epoch
{

inline constexpr std::uint8_t kMessageVersion = 1;

struct ArmRequest
{
  std::string robot_id;
  std::string session_id;
  std::uint64_t epoch;
};

// A stop is honored from any session for this robot.
struct StopCommand
{
  std::string robot_id;
  std::string session_id;
  std::uint64_t epoch;
};

struct ArmState
{
  std::string robot_id;
  std::string session_id;
  std::uint64_t epoch;
  bool armed;
  std::string reason;
};

std::vector<std::uint8_t> encode(const ArmRequest & m);
std::vector<std::uint8_t> encode(const MotionCommand & m);
std::vector<std::uint8_t> encode(const StopCommand & m);
std::vector<std::uint8_t> encode(const ArmState & m);

std::optional<ArmRequest> decode_arm(const std::vector<std::uint8_t> & b);
std::optional<MotionCommand> decode_motion(const std::vector<std::uint8_t> & b);
std::optional<StopCommand> decode_stop(const std::vector<std::uint8_t> & b);
std::optional<ArmState> decode_state(const std::vector<std::uint8_t> & b);

// The vehicle's round trip to the server, so the operator can split the path delay by hop.
std::vector<std::uint8_t> encode_hop(Nanos rtt);
std::optional<Nanos> decode_hop(const std::vector<std::uint8_t> & b);

}  // namespace teleop_epoch

#endif  // MESSAGES_HPP_
