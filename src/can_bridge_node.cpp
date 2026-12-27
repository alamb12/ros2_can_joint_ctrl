#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "ros2_can_joint_ctrl/can_protocol.hpp"
#include "ros2_can_joint_ctrl/cia402_fsm.hpp"
#include "ros2_can_joint_ctrl/socketcan_iface.hpp"

using namespace std::chrono_literals;
using namespace joint_ctrl;

class CanBridgeNode : public rclcpp::Node {
 public:
  CanBridgeNode() : Node("can_bridge_node") {
    can_iface_name_       = declare_parameter<std::string>("can_interface", "vcan0");
    node_id_              = static_cast<uint8_t>(declare_parameter<int>("node_id", 1));
    heartbeat_timeout_ms_ = declare_parameter<int>("heartbeat_timeout_ms", 100);
    joint_name_           = declare_parameter<std::string>("joint_name", "joint_1");

    // Kernel-level CAN filter: only wake userspace for this joint's TPDO, Heartbeat, and E-Stop
    std::vector<can_filter> filters = {
        {kCobIdTpdoBase + node_id_, CAN_SFF_MASK},
        {kCobIdHbBase + node_id_, CAN_SFF_MASK},
        {kCobIdEstop, CAN_SFF_MASK},
    };
    if (!can_.open(can_iface_name_, filters)) {
      RCLCPP_FATAL(get_logger(), "Failed to open SocketCAN '%s': %s",
                   can_iface_name_.c_str(), can_.last_error().c_str());
      throw std::runtime_error(can_.last_error());
    }

    // High-frequency telemetry uses SensorDataQoS (BestEffort, KeepLast(1)) to minimize latency
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
        "/joint_state", rclcpp::SensorDataQoS());

    // Fault / status transitions use Reliable QoS so safety events are never dropped
    auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    fault_pub_ = create_publisher<std_msgs::msg::String>("/joint_fault", reliable_qos);

    cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_cmd", rclcpp::SensorDataQoS(),
        std::bind(&CanBridgeNode::on_joint_cmd, this, std::placeholders::_1));

    estop_srv_ = create_service<std_srvs::srv::Trigger>(
        "/estop",
        std::bind(&CanBridgeNode::on_estop, this, std::placeholders::_1, std::placeholders::_2));

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "/fault_reset",
        std::bind(&CanBridgeNode::on_fault_reset, this, std::placeholders::_1, std::placeholders::_2));

    last_hb_tp_ = std::chrono::steady_clock::now();

    // Watchdog checks heartbeat liveness at 200 Hz (5 ms resolution)
    wdog_timer_ = create_wall_timer(5ms, std::bind(&CanBridgeNode::on_watchdog_tick, this));

    // Dedicated non-blocking RX thread keeps SocketCAN polling completely decoupled from ROS2 executor
    rx_running_.store(true);
    rx_thread_ = std::thread(&CanBridgeNode::rx_loop, this);

    RCLCPP_INFO(get_logger(),
                "CAN bridge online on '%s' (node_id=%u, hb_timeout=%dms)",
                can_iface_name_.c_str(), node_id_, heartbeat_timeout_ms_);
  }

  ~CanBridgeNode() override {
    rx_running_.store(false);
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    can_.close_socket();
  }

 private:
  void on_joint_cmd(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (estop_latched_.load()) {
      return;
    }

    JointCommandFrame cmd{};
    // Request OperationEnabled (SwitchOn + EnableVoltage + QuickStopN + EnableOp)
    cmd.control_word = ctrl_bit::kSwitchOn | ctrl_bit::kEnableVoltage |
                       ctrl_bit::kQuickStopN | ctrl_bit::kEnableOp;
    if (!msg->position.empty()) cmd.target_pos_rad = msg->position[0];
    if (!msg->velocity.empty()) cmd.target_vel_rad_s = msg->velocity[0];
    if (!msg->effort.empty())   cmd.ff_torque_nm = msg->effort[0];

    // Step through CiA 402 enable sequence cleanly if joint is not yet enabled
    const auto cur_state = latest_state_.load();
    if (cur_state == Cia402State::kSwitchOnDisabled) {
      cmd.control_word = ctrl_bit::kEnableVoltage | ctrl_bit::kQuickStopN;
    } else if (cur_state == Cia402State::kReadyToSwitchOn) {
      cmd.control_word = ctrl_bit::kSwitchOn | ctrl_bit::kEnableVoltage | ctrl_bit::kQuickStopN;
    } else if (cur_state == Cia402State::kFault) {
      // Do not auto-enable while in Fault; require explicit /fault_reset
      return;
    }

    const can_frame f = encode_rpdo(node_id_, cmd);
    std::lock_guard<std::mutex> lk(tx_mtx_);
    can_.send(f);
  }

  void on_estop(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    trigger_estop("OPERATOR_ESTOP", fault_bit::kEmergencyStop);
    res->success = true;
    res->message = "E-Stop broadcast sent on CAN (0x080)";
  }

  void on_fault_reset(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    estop_latched_.store(false);
    hb_timeout_latched_.store(false);
    {
      std::lock_guard<std::mutex> lk(hb_mtx_);
      last_hb_tp_ = std::chrono::steady_clock::now();
    }

    // Send rising-edge Fault Reset (bit 7: 0 -> 1 -> 0) per CiA 402
    JointCommandFrame clr{};
    clr.control_word = 0x0000;
    JointCommandFrame rst{};
    rst.control_word = ctrl_bit::kFaultReset;
    {
      std::lock_guard<std::mutex> lk(tx_mtx_);
      can_.send(encode_rpdo(node_id_, clr));
      can_.send(encode_rpdo(node_id_, rst));
      can_.send(encode_rpdo(node_id_, clr));
    }

    res->success = true;
    res->message = "CiA 402 rising-edge fault reset sent";
    RCLCPP_INFO(get_logger(), "Fault reset issued to joint %u", node_id_);
  }

  void trigger_estop(const std::string& reason, uint8_t fault_code) {
    estop_latched_.store(true);
    {
      std::lock_guard<std::mutex> lk(tx_mtx_);
      can_.send(encode_estop(fault_code));
    }
    std_msgs::msg::String fmsg;
    fmsg.data = "FAULT:" + reason;
    fault_pub_->publish(fmsg);
    RCLCPP_ERROR(get_logger(), "SAFETY TRIP -> %s (CAN E-Stop 0x080 sent)", reason.c_str());
  }

  void on_watchdog_tick() {
    if (!hb_seen_once_.load()) {
      return;  // Wait until actuator boots and sends first heartbeat
    }
    std::chrono::steady_clock::time_point last_tp;
    {
      std::lock_guard<std::mutex> lk(hb_mtx_);
      last_tp = last_hb_tp_;
    }
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - last_tp).count();

    if (elapsed_ms > heartbeat_timeout_ms_ && !hb_timeout_latched_.exchange(true)) {
      trigger_estop("HEARTBEAT_TIMEOUT_" + std::to_string(elapsed_ms) + "ms",
                    fault_bit::kHeartbeatLost);
    }
  }

  void rx_loop() {
    can_frame f{};
    uint8_t last_hb_seq = 0;
    bool has_seq = false;
    uint64_t hb_drops = 0;

    while (rx_running_.load()) {
      if (!can_.recv(f, 20)) {
        continue;
      }

      JointFeedbackFrame fb{};
      if (decode_tpdo(f, node_id_, fb)) {
        const auto st = Cia402Fsm::decode_state(fb.status_word);
        latest_state_.store(st);

        sensor_msgs::msg::JointState js;
        js.header.stamp = now();
        js.header.frame_id = state_to_str(st);
        js.name = {joint_name_};
        js.position = {fb.actual_pos_rad};
        js.velocity = {fb.actual_vel_rad_s};
        js.effort   = {fb.actual_torque_nm};
        state_pub_->publish(js);
        continue;
      }

      HeartbeatFrame hb{};
      if (decode_heartbeat(f, node_id_, hb)) {
        hb_seen_once_.store(true);
        {
          std::lock_guard<std::mutex> lk(hb_mtx_);
          last_hb_tp_ = std::chrono::steady_clock::now();
        }
        if (has_seq) {
          const uint8_t expected = static_cast<uint8_t>(last_hb_seq + 1u);
          if (hb.seq != expected) {
            hb_drops++;
            RCLCPP_WARN(get_logger(), "Heartbeat seq gap: expected %u got %u (drops=%llu)",
                        expected, hb.seq, static_cast<unsigned long long>(hb_drops));
          }
        }
        last_hb_seq = hb.seq;
        has_seq = true;

        if (hb.fault_flags != fault_bit::kNone && !estop_latched_.load()) {
          trigger_estop("ACTUATOR_FAULT_MASK_" + std::to_string(hb.fault_flags), hb.fault_flags);
        }
      }
    }
  }

  std::string can_iface_name_;
  std::string joint_name_;
  uint8_t node_id_{1};
  int heartbeat_timeout_ms_{100};

  SocketCanInterface can_;
  std::mutex tx_mtx_;

  std::mutex hb_mtx_;
  std::chrono::steady_clock::time_point last_hb_tp_;
  std::atomic<bool> hb_seen_once_{false};
  std::atomic<bool> hb_timeout_latched_{false};
  std::atomic<bool> estop_latched_{false};
  std::atomic<Cia402State> latest_state_{Cia402State::kSwitchOnDisabled};

  std::atomic<bool> rx_running_{false};
  std::thread rx_thread_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr wdog_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CanBridgeNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("can_bridge_node"), "Fatal error: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
