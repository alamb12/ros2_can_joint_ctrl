#pragma once

#include <algorithm>
#include <cmath>

namespace joint_ctrl {

struct JointPlantConfig {
  double inertia_kgm2{0.008};       // Joint reflected inertia J
  double damping_nms{0.04};         // Viscous damping b
  double max_torque_nm{12.0};       // Peak actuator torque saturation
  double pos_limit_rad{3.14159};    // Soft mechanical limit (+/- pi)
  double kp_pos{18.0};              // Outer position P gain (rad -> rad/s)
  double kp_vel{0.9};               // Inner velocity P gain
  double ki_vel{2.5};               // Inner velocity I gain
  double max_vel_rad_s{10.0};
};

// Simulated brushless servo joint: cascaded Pos->Vel PI + 2nd-order rigid-body plant
class JointPlant {
 public:
  explicit JointPlant(const JointPlantConfig& cfg = {}) : cfg_(cfg) {}

  void reset() {
    pos_rad_ = 0.0;
    vel_rad_s_ = 0.0;
    torque_nm_ = 0.0;
    vel_integral_ = 0.0;
  }

  // Advance physics by dt seconds; returns true if within safety limits, false if limit breached
  bool step(double dt, bool enabled, double target_pos, double target_vel_ff, double ff_torque) {
    if (!enabled) {
      // Passive braking / freewheel damping when drive is disabled or in fault
      vel_integral_ = 0.0;
      torque_nm_ = 0.0;
    } else {
      const double pos_err = target_pos - pos_rad_;
      const double vel_ref = std::clamp(cfg_.kp_pos * pos_err + target_vel_ff,
                                        -cfg_.max_vel_rad_s, cfg_.max_vel_rad_s);
      const double vel_err = vel_ref - vel_rad_s_;
      vel_integral_ = std::clamp(vel_integral_ + vel_err * dt, -2.0, 2.0);
      const double raw_trq = cfg_.kp_vel * vel_err + cfg_.ki_vel * vel_integral_ + ff_torque;
      torque_nm_ = std::clamp(raw_trq, -cfg_.max_torque_nm, cfg_.max_torque_nm);
    }

    // Semi-implicit Euler integration: J * dw/dt = tau - b * w
    const double acc = (torque_nm_ - cfg_.damping_nms * vel_rad_s_) / cfg_.inertia_kgm2;
    vel_rad_s_ += acc * dt;
    pos_rad_ += vel_rad_s_ * dt;

    return std::abs(pos_rad_) <= cfg_.pos_limit_rad;
  }

  double pos() const { return pos_rad_; }
  double vel() const { return vel_rad_s_; }
  double torque() const { return torque_nm_; }

 private:
  JointPlantConfig cfg_;
  double pos_rad_{0.0};
  double vel_rad_s_{0.0};
  double torque_nm_{0.0};
  double vel_integral_{0.0};
};

}  // namespace joint_ctrl
