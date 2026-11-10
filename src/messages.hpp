#ifndef TELEOP_EPOCH__MESSAGES_HPP_
#define TELEOP_EPOCH__MESSAGES_HPP_

#include "guard.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// Teleop control messages on tierlink's control keys (arm, motion, stop from the operator; state
// from the vehicle). Little-endian, strings as u16 length and bytes, led by a version byte so a
// mismatched peer is refused instead of misread.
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

}  // namespace teleop_epoch

#endif  // TELEOP_EPOCH__MESSAGES_HPP_
