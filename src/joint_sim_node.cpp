#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "ros2_can_joint_ctrl/can_protocol.hpp"
#include "ros2_can_joint_ctrl/cia402_fsm.hpp"
#include "ros2_can_joint_ctrl/joint_plant.hpp"
#include "ros2_can_joint_ctrl/socketcan_iface.hpp"

using namespace joint_ctrl;

class JointSimNode : public rclcpp::Node {
 public:
  JointSimNode() : Node("joint_sim_node") {
    can_iface_name_ = declare_parameter<std::string>("can_interface", "vcan0");
    node_id_        = static_cast<uint8_t>(declare_parameter<int>("node_id", 1));
    sim_rate_hz_    = declare_parameter<double>("sim_rate_hz", 500.0);
    hb_rate_hz_     = declare_parameter<double>("heartbeat_rate_hz", 50.0);

    std::vector<can_filter> filters = {
        {kCobIdRpdoBase + node_id_, CAN_SFF_MASK},
        {kCobIdEstop, CAN_SFF_MASK},
    };
    if (!can_.open(can_iface_name_, filters)) {
      RCLCPP_FATAL(get_logger(), "Failed to open SocketCAN '%s': %s",
                   can_iface_name_.c_str(), can_.last_error().c_str());
      throw std::runtime_error(can_.last_error());
    }

    // Service to live-inject heartbeat dropout during demo / benchmark
    drop_hb_srv_ = create_service<std_srvs::srv::SetBool>(
        "/sim/drop_heartbeat",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          drop_heartbeat_.store(req->data);
          res->success = true;
          res->message = req->data ? "Heartbeat dropout INJECTED" : "Heartbeat restored";
          RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
        });

    running_.store(true);
    rx_thread_  = std::thread(&JointSimNode::rx_loop, this);
    sim_thread_ = std::thread(&JointSimNode::sim_loop, this);

    RCLCPP_INFO(get_logger(),
                "Simulated servo joint %u online on '%s' (physics=%.0fHz, hb=%.0fHz)",
                node_id_, can_iface_name_.c_str(), sim_rate_hz_, hb_rate_hz_);
  }

  ~JointSimNode() override {
    running_.store(false);
    if (sim_thread_.joinable()) sim_thread_.join();
    if (rx_thread_.joinable()) rx_thread_.join();
    can_.close_socket();
  }

 private:
  void rx_loop() {
    can_frame f{};
    while (running_.load()) {
      if (!can_.recv(f, 20)) continue;

      if ((f.can_id & CAN_SFF_MASK) == kCobIdEstop) {
        std::lock_guard<std::mutex> lk(state_mtx_);
        fsm_.trigger_fault(fault_bit::kEmergencyStop);
        continue;
      }

      JointCommandFrame cmd{};
      if (decode_rpdo(f, node_id_, cmd)) {
        std::lock_guard<std::mutex> lk(state_mtx_);
        latest_cmd_ = cmd;
        fsm_.update(cmd.control_word);
      }
    }
  }

  void sim_loop() {
    const double dt = 1.0 / sim_rate_hz_;
    const long period_ns = static_cast<long>(dt * 1e9);
    const int hb_div = std::max(1, static_cast<int>(sim_rate_hz_ / hb_rate_hz_));

    timespec next_wake{};
    clock_gettime(CLOCK_MONOTONIC, &next_wake);

    uint64_t tick = 0;
    uint8_t hb_seq = 0;

    while (running_.load()) {
      // Advance absolute monotonic deadline to avoid cumulative sleep drift
      next_wake.tv_nsec += period_ns;
      while (next_wake.tv_nsec >= 1000000000L) {
        next_wake.tv_nsec -= 1000000000L;
        next_wake.tv_sec += 1;
      }
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wake, nullptr);

      JointFeedbackFrame fb{};
      HeartbeatFrame hb{};
      bool send_hb = false;

      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        const bool enabled = (fsm_.state() == Cia402State::kOperationEnabled);
        const bool ok = plant_.step(dt, enabled,
                                    latest_cmd_.target_pos_rad,
                                    latest_cmd_.target_vel_rad_s,
                                    latest_cmd_.ff_torque_nm);
        if (!ok) {
          fsm_.trigger_fault(fault_bit::kPositionLimit);
        }

        fb.status_word      = fsm_.status_word();
        fb.actual_pos_rad   = plant_.pos();
        fb.actual_vel_rad_s = plant_.vel();
        fb.actual_torque_nm = plant_.torque();

        if ((tick % hb_div) == 0 && !drop_heartbeat_.load()) {
          hb.nmt_state   = static_cast<uint8_t>(fsm_.state());
          hb.fault_flags = fsm_.fault_flags();
          hb.seq         = hb_seq++;
          hb.temp_c      = 36;
          send_hb        = true;
        }
      }

      can_.send(encode_tpdo(node_id_, fb));
      if (send_hb) {
        can_.send(encode_heartbeat(node_id_, hb));
      }
      tick++;
    }
  }

  std::string can_iface_name_;
  uint8_t node_id_{1};
  double sim_rate_hz_{500.0};
  double hb_rate_hz_{50.0};

  SocketCanInterface can_;
  std::mutex state_mtx_;
  Cia402Fsm fsm_;
  JointPlant plant_;
  JointCommandFrame latest_cmd_{};

  std::atomic<bool> running_{false};
  std::atomic<bool> drop_heartbeat_{false};
  std::thread rx_thread_;
  std::thread sim_thread_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr drop_hb_srv_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<JointSimNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("joint_sim_node"), "Fatal error: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
