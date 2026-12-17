#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace playground_sdk
{

/// Magic value "PGSD" in little-endian wire order.
inline constexpr uint32_t kProtocolMagic = 0x50475344U;
inline constexpr uint16_t kProtocolVersion = 1U;
inline constexpr std::size_t kNumJoints = 6U;

inline constexpr uint16_t kDefaultCommandPort = 9000U;
inline constexpr uint16_t kDefaultStatePort = 9001U;

/// Joint limits matching src/arm_description/urdf/six_dof_arm.urdf.xacro (rad, rad/s).
inline constexpr std::array<double, kNumJoints> kJointLowerLimits{
  -2.8, -1.57, -2.2, -2.8, -2.0, -3.14};
inline constexpr std::array<double, kNumJoints> kJointUpperLimits{
  2.8, 1.57, 2.2, 2.8, 2.0, 3.14};
inline constexpr std::array<double, kNumJoints> kJointVelLimits{
  2.0, 2.0, 2.5, 3.0, 3.0, 3.5};
inline constexpr std::array<double, kNumJoints> kInitialJointPositions{
  0.0, 0.25, -0.35, 0.0, 0.55, 0.0};

enum class RobotMode : uint8_t
{
  IDLE = 0,
  EXTERNAL_CONTROL_ACTIVE = 1,
  LIMIT_VIOLATION = 2,
};

enum class CommandMode : uint8_t
{
  HOLD = 0,
  POSITION = 1,
  VELOCITY = 2,
};

#pragma pack(push, 1)

/// Fixed-size little-endian state packet streamed from robot -> external app (168 bytes).
struct RobotStatePacket
{
  uint32_t magic;
  uint16_t version;
  uint8_t robot_mode;
  uint8_t reserved;
  uint64_t timestamp_ns;
  uint32_t seq_num;
  uint32_t reserved2;
  double q[kNumJoints];
  double dq[kNumJoints];
  double tau[kNumJoints];
};

/// Fixed-size little-endian command packet sent from external app -> robot (112 bytes).
struct RobotCommandPacket
{
  uint32_t magic;
  uint16_t version;
  uint8_t cmd_mode;
  uint8_t reserved;
  uint32_t seq_num;
  uint32_t reserved2;
  double q_target[kNumJoints];
  double dq_target[kNumJoints];
};

#pragma pack(pop)

static_assert(sizeof(RobotStatePacket) == 168U, "RobotStatePacket must be 168 bytes");
static_assert(sizeof(RobotCommandPacket) == 112U, "RobotCommandPacket must be 112 bytes");
static_assert(std::is_trivially_copyable_v<RobotStatePacket>, "RobotStatePacket must be POD");
static_assert(std::is_trivially_copyable_v<RobotCommandPacket>, "RobotCommandPacket must be POD");

}  // namespace playground_sdk
