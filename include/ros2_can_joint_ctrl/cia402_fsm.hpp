#pragma once

#include <cstdint>
#include <string>

#include "ros2_can_joint_ctrl/can_protocol.hpp"

namespace joint_ctrl {

enum class Cia402State : uint8_t {
  kSwitchOnDisabled = 0,
  kReadyToSwitchOn  = 1,
  kSwitchedOn       = 2,
  kOperationEnabled = 3,
  kFault            = 4,
};

inline const char* state_to_str(Cia402State s) {
  switch (s) {
    case Cia402State::kSwitchOnDisabled: return "SWITCH_ON_DISABLED";
    case Cia402State::kReadyToSwitchOn:  return "READY_TO_SWITCH_ON";
    case Cia402State::kSwitchedOn:       return "SWITCHED_ON";
    case Cia402State::kOperationEnabled: return "OPERATION_ENABLED";
    case Cia402State::kFault:            return "FAULT";
  }
  return "UNKNOWN";
}

// Simplified CiA 402 state machine with rising-edge fault reset protection
class Cia402Fsm {
 public:
  Cia402State state() const { return state_; }
  uint8_t fault_flags() const { return fault_flags_; }

  void trigger_fault(uint8_t fault_mask) {
    fault_flags_ |= fault_mask;
    state_ = Cia402State::kFault;
  }

  void update(uint16_t control_word) {
    const bool switch_on      = (control_word & ctrl_bit::kSwitchOn) != 0;
    const bool enable_voltage = (control_word & ctrl_bit::kEnableVoltage) != 0;
    const bool quick_stop_n   = (control_word & ctrl_bit::kQuickStopN) != 0;
    const bool enable_op      = (control_word & ctrl_bit::kEnableOp) != 0;
    const bool fault_reset    = (control_word & ctrl_bit::kFaultReset) != 0;
    const bool fault_reset_rising = fault_reset && !prev_fault_reset_;
    prev_fault_reset_ = fault_reset;

    if (state_ == Cia402State::kFault) {
      if (fault_reset_rising) {
        fault_flags_ = fault_bit::kNone;
        state_ = Cia402State::kSwitchOnDisabled;
      }
      return;
    }

    // Quick-stop or voltage disable drops drive safely to disabled
    if (!enable_voltage || !quick_stop_n) {
      state_ = Cia402State::kSwitchOnDisabled;
      return;
    }

    switch (state_) {
      case Cia402State::kSwitchOnDisabled:
        // Shutdown command: enable_voltage=1, quick_stop_n=1, switch_on=0 (or direct enable)
        state_ = Cia402State::kReadyToSwitchOn;
        break;
      case Cia402State::kReadyToSwitchOn:
        if (switch_on) {
          state_ = Cia402State::kSwitchedOn;
        }
        break;
      case Cia402State::kSwitchedOn:
        if (!switch_on) {
          state_ = Cia402State::kReadyToSwitchOn;
        } else if (enable_op) {
          state_ = Cia402State::kOperationEnabled;
        }
        break;
      case Cia402State::kOperationEnabled:
        if (!enable_op) {
          state_ = Cia402State::kSwitchedOn;
        } else if (!switch_on) {
          state_ = Cia402State::kReadyToSwitchOn;
        }
        break;
      case Cia402State::kFault:
        break;
    }
  }

  uint16_t status_word() const {
    switch (state_) {
      case Cia402State::kSwitchOnDisabled: return 0x0040;
      case Cia402State::kReadyToSwitchOn:  return 0x0021;
      case Cia402State::kSwitchedOn:       return 0x0023;
      case Cia402State::kOperationEnabled: return 0x0027;
      case Cia402State::kFault:            return static_cast<uint16_t>(0x0008u | (static_cast<uint16_t>(fault_flags_) << 8));
    }
    return 0x0000;
  }

  static Cia402State decode_state(uint16_t sw) {
    const uint16_t low = sw & 0x006Fu;
    if ((low & 0x0008u) != 0) return Cia402State::kFault;
    if (low == 0x0027u) return Cia402State::kOperationEnabled;
    if (low == 0x0023u) return Cia402State::kSwitchedOn;
    if (low == 0x0021u) return Cia402State::kReadyToSwitchOn;
    return Cia402State::kSwitchOnDisabled;
  }

 private:
  Cia402State state_{Cia402State::kSwitchOnDisabled};
  uint8_t fault_flags_{fault_bit::kNone};
  bool prev_fault_reset_{false};
};

}  // namespace joint_ctrl
