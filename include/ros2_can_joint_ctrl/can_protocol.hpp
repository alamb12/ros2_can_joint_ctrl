#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <linux/can.h>

namespace joint_ctrl {

// CANopen-style 11-bit standard CAN IDs
constexpr uint32_t kCobIdEstop     = 0x080;  // Broadcast Emergency Stop
constexpr uint32_t kCobIdTpdoBase  = 0x180;  // Joint -> Master feedback (0x180 + node_id)
constexpr uint32_t kCobIdRpdoBase  = 0x200;  // Master -> Joint command  (0x200 + node_id)
constexpr uint32_t kCobIdHbBase    = 0x700;  // Joint -> Master heartbeat (0x700 + node_id)

// Scaling factors for fixed-point 16-bit payload (no float endianness UB)
constexpr double kPosScale = 1000.0;  // 0.001 rad/LSB  (range: [-32.768, +32.767] rad)
constexpr double kVelScale = 1000.0;  // 0.001 rad/s/LSB
constexpr double kTrqScale = 100.0;   // 0.01 N*m/LSB   (range: [-327.68, +327.67] N*m)

// CiA 402 ControlWord bit masks
namespace ctrl_bit {
constexpr uint16_t kSwitchOn       = 1u << 0;
constexpr uint16_t kEnableVoltage  = 1u << 1;
constexpr uint16_t kQuickStopN     = 1u << 2;  // active-low: 1 = normal, 0 = quick stop
constexpr uint16_t kEnableOp       = 1u << 3;
constexpr uint16_t kFaultReset     = 1u << 7;  // rising-edge triggered
}  // namespace ctrl_bit

// CiA 402 Fault code bitmask
namespace fault_bit {
constexpr uint8_t kNone            = 0x00;
constexpr uint8_t kOverCurrent     = 1u << 0;
constexpr uint8_t kOverTemp        = 1u << 1;
constexpr uint8_t kHeartbeatLost   = 1u << 2;
constexpr uint8_t kPositionLimit   = 1u << 3;
constexpr uint8_t kEmergencyStop   = 1u << 4;
}  // namespace fault_bit

struct JointCommandFrame {
  uint16_t control_word{0};
  double target_pos_rad{0.0};
  double target_vel_rad_s{0.0};
  double ff_torque_nm{0.0};
};

struct JointFeedbackFrame {
  uint16_t status_word{0};
  double actual_pos_rad{0.0};
  double actual_vel_rad_s{0.0};
  double actual_torque_nm{0.0};
};

struct HeartbeatFrame {
  uint8_t nmt_state{0};
  uint8_t fault_flags{0};
  uint8_t seq{0};
  uint8_t temp_c{25};
};

// Explicit big-endian (MSB-first) helpers: portable and alignment-safe on ARM64 / x86_64
inline void pack_u16_be(uint8_t* dst, uint16_t val) {
  dst[0] = static_cast<uint8_t>((val >> 8) & 0xFFu);
  dst[1] = static_cast<uint8_t>(val & 0xFFu);
}

inline uint16_t unpack_u16_be(const uint8_t* src) {
  return static_cast<uint16_t>((static_cast<uint16_t>(src[0]) << 8) | src[1]);
}

inline int16_t clamp_i16(double scaled) {
  const double clamped = std::clamp(std::round(scaled), -32768.0, 32767.0);
  return static_cast<int16_t>(clamped);
}

inline can_frame encode_rpdo(uint8_t node_id, const JointCommandFrame& cmd) {
  can_frame f{};
  f.can_id = kCobIdRpdoBase + node_id;
  f.can_dlc = 8;
  pack_u16_be(&f.data[0], cmd.control_word);
  pack_u16_be(&f.data[2], static_cast<uint16_t>(clamp_i16(cmd.target_pos_rad * kPosScale)));
  pack_u16_be(&f.data[4], static_cast<uint16_t>(clamp_i16(cmd.target_vel_rad_s * kVelScale)));
  pack_u16_be(&f.data[6], static_cast<uint16_t>(clamp_i16(cmd.ff_torque_nm * kTrqScale)));
  return f;
}

inline bool decode_rpdo(const can_frame& f, uint8_t expected_node_id, JointCommandFrame& out) {
  if ((f.can_id & CAN_SFF_MASK) != (kCobIdRpdoBase + expected_node_id) || f.can_dlc < 8) {
    return false;
  }
  out.control_word     = unpack_u16_be(&f.data[0]);
  out.target_pos_rad   = static_cast<int16_t>(unpack_u16_be(&f.data[2])) / kPosScale;
  out.target_vel_rad_s = static_cast<int16_t>(unpack_u16_be(&f.data[4])) / kVelScale;
  out.ff_torque_nm     = static_cast<int16_t>(unpack_u16_be(&f.data[6])) / kTrqScale;
  return true;
}

inline can_frame encode_tpdo(uint8_t node_id, const JointFeedbackFrame& fb) {
  can_frame f{};
  f.can_id = kCobIdTpdoBase + node_id;
  f.can_dlc = 8;
  pack_u16_be(&f.data[0], fb.status_word);
  pack_u16_be(&f.data[2], static_cast<uint16_t>(clamp_i16(fb.actual_pos_rad * kPosScale)));
  pack_u16_be(&f.data[4], static_cast<uint16_t>(clamp_i16(fb.actual_vel_rad_s * kVelScale)));
  pack_u16_be(&f.data[6], static_cast<uint16_t>(clamp_i16(fb.actual_torque_nm * kTrqScale)));
  return f;
}

inline bool decode_tpdo(const can_frame& f, uint8_t expected_node_id, JointFeedbackFrame& out) {
  if ((f.can_id & CAN_SFF_MASK) != (kCobIdTpdoBase + expected_node_id) || f.can_dlc < 8) {
    return false;
  }
  out.status_word      = unpack_u16_be(&f.data[0]);
  out.actual_pos_rad   = static_cast<int16_t>(unpack_u16_be(&f.data[2])) / kPosScale;
  out.actual_vel_rad_s = static_cast<int16_t>(unpack_u16_be(&f.data[4])) / kVelScale;
  out.actual_torque_nm = static_cast<int16_t>(unpack_u16_be(&f.data[6])) / kTrqScale;
  return true;
}

inline can_frame encode_heartbeat(uint8_t node_id, const HeartbeatFrame& hb) {
  can_frame f{};
  f.can_id = kCobIdHbBase + node_id;
  f.can_dlc = 4;
  f.data[0] = hb.nmt_state;
  f.data[1] = hb.fault_flags;
  f.data[2] = hb.seq;
  f.data[3] = hb.temp_c;
  return f;
}

inline bool decode_heartbeat(const can_frame& f, uint8_t expected_node_id, HeartbeatFrame& out) {
  if ((f.can_id & CAN_SFF_MASK) != (kCobIdHbBase + expected_node_id) || f.can_dlc < 4) {
    return false;
  }
  out.nmt_state   = f.data[0];
  out.fault_flags = f.data[1];
  out.seq         = f.data[2];
  out.temp_c      = f.data[3];
  return true;
}

inline can_frame encode_estop(uint8_t reason_code) {
  can_frame f{};
  f.can_id = kCobIdEstop;
  f.can_dlc = 2;
  f.data[0] = 0xEE;
  f.data[1] = reason_code;
  return f;
}

}  // namespace joint_ctrl
