#include <cassert>
#include <cmath>
#include <iostream>

#include "ros2_can_joint_ctrl/can_protocol.hpp"
#include "ros2_can_joint_ctrl/cia402_fsm.hpp"
#include "ros2_can_joint_ctrl/joint_plant.hpp"

using namespace joint_ctrl;

int main() {
  // 1. Big-endian RPDO pack/unpack round-trip
  JointCommandFrame cmd{0x000F, -1.572, 3.250, -4.75};
  const can_frame raw_cmd = encode_rpdo(1, cmd);
  assert(raw_cmd.can_id == 0x201);
  assert(raw_cmd.can_dlc == 8);
  assert(raw_cmd.data[0] == 0x00 && raw_cmd.data[1] == 0x0F);  // big-endian control word

  JointCommandFrame dec_cmd{};
  assert(decode_rpdo(raw_cmd, 1, dec_cmd));
  assert(dec_cmd.control_word == 0x000F);
  assert(std::abs(dec_cmd.target_pos_rad - cmd.target_pos_rad) < 0.002);
  assert(std::abs(dec_cmd.target_vel_rad_s - cmd.target_vel_rad_s) < 0.002);
  assert(std::abs(dec_cmd.ff_torque_nm - cmd.ff_torque_nm) < 0.02);

  // 2. CiA 402 FSM enable sequence + fault + rising-edge reset
  Cia402Fsm fsm;
  assert(fsm.state() == Cia402State::kSwitchOnDisabled);
  fsm.update(ctrl_bit::kEnableVoltage | ctrl_bit::kQuickStopN);
  assert(fsm.state() == Cia402State::kReadyToSwitchOn);
  fsm.update(ctrl_bit::kSwitchOn | ctrl_bit::kEnableVoltage | ctrl_bit::kQuickStopN);
  assert(fsm.state() == Cia402State::kSwitchedOn);
  fsm.update(ctrl_bit::kSwitchOn | ctrl_bit::kEnableVoltage | ctrl_bit::kQuickStopN | ctrl_bit::kEnableOp);
  assert(fsm.state() == Cia402State::kOperationEnabled);

  fsm.trigger_fault(fault_bit::kOverCurrent);
  assert(fsm.state() == Cia402State::kFault);
  // Holding fault_reset=1 without 0->1 rising edge when already high shouldn't re-trigger;
  // here prev was 0 so first 1 triggers reset cleanly
  fsm.update(ctrl_bit::kFaultReset);
  assert(fsm.state() == Cia402State::kSwitchOnDisabled);
  assert(fsm.fault_flags() == fault_bit::kNone);
  // Trigger fault again while fault_reset is still held high -> must NOT reset until 0->1 edge!
  fsm.trigger_fault(fault_bit::kHeartbeatLost);
  fsm.update(ctrl_bit::kFaultReset);
  assert(fsm.state() == Cia402State::kFault);
  fsm.update(0x0000);
  fsm.update(ctrl_bit::kFaultReset);
  assert(fsm.state() == Cia402State::kSwitchOnDisabled);

  // 3. Closed-loop joint plant step response convergence
  JointPlant plant;
  const double dt = 0.002;  // 500 Hz
  for (int i = 0; i < 1000; ++i) {
    assert(plant.step(dt, true, 1.0, 0.0, 0.0));
  }
  assert(std::abs(plant.pos() - 1.0) < 0.01);
  assert(std::abs(plant.vel()) < 0.05);

  std::cout << "[PASS] All core CAN codec, CiA 402 FSM, and JointPlant tests passed! "
            << "(final pos=" << plant.pos() << " rad)\n";
  return 0;
}
