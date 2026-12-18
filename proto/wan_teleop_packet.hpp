#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace teleop::proto
{

inline constexpr uint32_t kWanMagic = 0x544C5031U;  // "TLP1"
inline constexpr uint16_t kWanVersion = 2U;
inline constexpr uint32_t kVizMagic = 0x56495A31U;  // "VIZ1"
inline constexpr uint16_t kVizVersion = 1U;
inline constexpr std::size_t kWanMaxJoints = 7U;

inline constexpr uint16_t kDefaultWanCmdPort = 9100U;
inline constexpr uint16_t kDefaultWanTelemetryPort = 9101U;
inline constexpr uint16_t kDefaultVizPort = 9102U;

inline constexpr uint16_t kFlagClutchEngaged = 1U << 0;
inline constexpr uint16_t kFlagEstop = 1U << 1;
inline constexpr uint16_t kFlagResetFault = 1U << 2;
inline constexpr uint16_t kFlagCautiousMode = 1U << 3;

#pragma pack(push, 1)

/// Operator -> Robot WAN command packet (96 bytes, little-endian).
struct WanCommandPacket
{
  uint32_t magic;
  uint16_t version;
  uint16_t flags;
  uint32_t seq_num;
  uint32_t reserved;
  uint64_t operator_send_time_ns;
  double pos[3];             // Operator pose position [m]
  double quat[4];            // Operator orientation [w, x, y, z]
  float gripper_target;      // Normalized [0.0 = open, 1.0 = closed]
  float motion_scale;        // Position scaling factor (e.g. 0.25 .. 2.0)
  uint32_t crc32;            // IEEE 802.3 CRC-32 over bytes [0 .. 87]
  uint32_t pad;              // Explicit tail padding for 8-byte struct alignment
};

/// Robot -> Operator WAN telemetry packet (224 bytes, little-endian).
struct WanTelemetryPacket
{
  uint32_t magic;
  uint16_t version;
  uint8_t watchdog_state;         // teleop::safety::WatchdogState
  uint8_t robot_mode;             // teleop::hal::RobotStatus
  uint32_t seq_num;
  uint32_t last_cmd_seq;
  uint64_t robot_time_ns;
  uint64_t echoed_operator_time_ns;
  double ee_pos[3];
  double ee_quat[4];              // [w, x, y, z]
  double joint_pos[kWanMaxJoints];
  double joint_vel[kWanMaxJoints];
  float loop_period_us;
  float loop_jitter_us;
  float gripper_pos;
  uint8_t workspace_clamped;
  uint8_t singularity_damped;
  uint8_t dof;                    // Active joint count [1 .. kWanMaxJoints]
  uint8_t reserved2;
  uint32_t crc32;                 // IEEE 802.3 CRC-32 over bytes [0 .. 215]
  uint32_t pad;                   // Explicit tail padding
};

/// Optional local-only visualization mirror packet (208 bytes, little-endian).
struct VizTelemetryPacket
{
  uint32_t magic;
  uint16_t version;
  uint8_t watchdog_state;
  uint8_t workspace_clamped;
  uint8_t clutch_engaged;
  uint8_t singularity_damped;
  uint16_t reserved;
  uint32_t seq_num;
  uint64_t robot_time_ns;
  uint64_t echoed_operator_time_ns;
  double ee_pos[3];
  double ee_quat[4];
  double desired_pos[3];
  double desired_quat[4];
  double ws_min[3];
  double ws_max[3];
  double virtual_table_z;
  float loop_jitter_us;
  float gripper_pos;
};

#pragma pack(pop)

static_assert(sizeof(WanCommandPacket) == 96U, "WanCommandPacket must be 96 bytes");
static_assert(sizeof(WanTelemetryPacket) == 224U, "WanTelemetryPacket must be 224 bytes");
static_assert(sizeof(VizTelemetryPacket) == 208U, "VizTelemetryPacket must be 208 bytes");
static_assert(std::is_trivially_copyable_v<WanCommandPacket>, "WanCommandPacket must be POD");
static_assert(std::is_trivially_copyable_v<WanTelemetryPacket>, "WanTelemetryPacket must be POD");
static_assert(std::is_trivially_copyable_v<VizTelemetryPacket>, "VizTelemetryPacket must be POD");
static_assert(offsetof(WanCommandPacket, crc32) == 88U, "Unexpected WanCommandPacket CRC offset");
static_assert(offsetof(WanTelemetryPacket, crc32) == 216U, "Unexpected WanTelemetryPacket CRC offset");

/// Deterministic, zero-allocation IEEE 802.3 CRC-32 (polynomial 0xEDB88320).
[[nodiscard]] inline uint32_t compute_crc32(const void * data, std::size_t len) noexcept
{
  const auto * bytes = static_cast<const uint8_t *>(data);
  uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(bytes[i]);
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1U));
      crc = (crc >> 1U) ^ (0xEDB88320U & mask);
    }
  }
  return ~crc;
}

inline void finalize_packet(WanCommandPacket & pkt) noexcept
{
  pkt.magic = kWanMagic;
  pkt.version = kWanVersion;
  pkt.pad = 0U;
  pkt.crc32 = compute_crc32(&pkt, offsetof(WanCommandPacket, crc32));
}

inline void finalize_packet(WanTelemetryPacket & pkt) noexcept
{
  pkt.magic = kWanMagic;
  pkt.version = kWanVersion;
  pkt.pad = 0U;
  pkt.crc32 = compute_crc32(&pkt, offsetof(WanTelemetryPacket, crc32));
}

[[nodiscard]] inline bool validate_packet(const WanCommandPacket & pkt) noexcept
{
  if (pkt.magic != kWanMagic || pkt.version != kWanVersion) {
    return false;
  }
  return pkt.crc32 == compute_crc32(&pkt, offsetof(WanCommandPacket, crc32));
}

[[nodiscard]] inline bool validate_packet(const WanTelemetryPacket & pkt) noexcept
{
  if (pkt.magic != kWanMagic || pkt.version != kWanVersion) {
    return false;
  }
  return pkt.crc32 == compute_crc32(&pkt, offsetof(WanTelemetryPacket, crc32));
}

}  // namespace teleop::proto
