#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

using namespace std::chrono_literals;

namespace {
double percentile(std::vector<double> vals, double pct) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  const size_t idx = std::min(vals.size() - 1,
                              static_cast<size_t>(std::floor(pct * (vals.size() - 1))));
  return vals[idx];
}
}  // namespace

class TrajectoryBenchNode : public rclcpp::Node {
 public:
  TrajectoryBenchNode() : Node("trajectory_bench_node") {
    control_rate_hz_  = declare_parameter<double>("control_rate_hz", 200.0);
    bench_duration_s_ = declare_parameter<double>("bench_duration_s", 10.0);
    sine_amp_rad_     = declare_parameter<double>("sine_amp_rad", 1.0);
    sine_freq_hz_     = declare_parameter<double>("sine_freq_hz", 0.5);
    test_watchdog_    = declare_parameter<bool>("test_watchdog_at_end", true);

    cmd_pub_ = create_publisher<sensor_msgs::msg::JointState>(
        "/joint_cmd", rclcpp::SensorDataQoS());

    state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_state", rclcpp::SensorDataQoS(),
        std::bind(&TrajectoryBenchNode::on_state, this, std::placeholders::_1));

    auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    fault_sub_ = create_subscription<std_msgs::msg::String>(
        "/joint_fault", reliable_qos,
        std::bind(&TrajectoryBenchNode::on_fault, this, std::placeholders::_1));

    drop_hb_client_ = create_client<std_srvs::srv::SetBool>("/sim/drop_heartbeat");

    start_tp_ = std::chrono::steady_clock::now();
    prev_tick_tp_ = start_tp_;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / control_rate_hz_));
    timer_ = create_wall_timer(period, std::bind(&TrajectoryBenchNode::on_tick, this));

    RCLCPP_INFO(get_logger(),
                "Trajectory benchmark started: %.0f Hz for %.1f s (sine amp=%.2f rad, f=%.2f Hz)",
                control_rate_hz_, bench_duration_s_, sine_amp_rad_, sine_freq_hz_);
  }

 private:
  void on_state(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg->position.empty()) return;
    rx_frames_++;
    last_actual_pos_ = msg->position[0];
    last_state_str_  = msg->header.frame_id;

    // Measure ROS2 publish-to-receive pipeline latency using message stamp
    const double msg_lat_us = (now() - rclcpp::Time(msg->header.stamp)).nanoseconds() / 1000.0;
    if (msg_lat_us >= 0.0 && msg_lat_us < 500000.0) {
      rx_latencies_us_.push_back(msg_lat_us);
    }

    if (last_state_str_ == "OPERATION_ENABLED" && !bench_done_) {
      const double err = last_target_pos_ - last_actual_pos_;
      sq_err_sum_ += err * err;
      err_samples_++;
      max_abs_err_ = std::max(max_abs_err_, std::abs(err));
    }
  }

  void on_fault(const std_msgs::msg::String::SharedPtr msg) {
    if (watchdog_injected_ && !fault_received_) {
      fault_received_ = true;
      wdog_reaction_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - fault_inject_tp_).count();
      RCLCPP_WARN(get_logger(), "Received '%s' in %.2f ms after heartbeat dropout!",
                  msg->data.c_str(), wdog_reaction_ms_);
      print_report();
      rclcpp::shutdown();
    }
  }

  void on_tick() {
    const auto now_tp = std::chrono::steady_clock::now();
    const double elapsed_s = std::chrono::duration<double>(now_tp - start_tp_).count();

    if (tx_frames_ > 0 && !bench_done_) {
      const double dt_us = std::chrono::duration<double, std::micro>(now_tp - prev_tick_tp_).count();
      const double target_us = 1e6 / control_rate_hz_;
      loop_jitter_us_.push_back(std::abs(dt_us - target_us));
    }
    prev_tick_tp_ = now_tp;

    if (elapsed_s < bench_duration_s_) {
      // First 1.0s: hold 0 to let CiA 402 enable cleanly; then smooth sine tracking
      double target_pos = 0.0;
      double target_vel = 0.0;
      if (elapsed_s >= 1.0) {
        const double t = elapsed_s - 1.0;
        constexpr double kPi = 3.14159265358979323846;
        const double w = 2.0 * kPi * sine_freq_hz_;
        target_pos = sine_amp_rad_ * std::sin(w * t);
        target_vel = sine_amp_rad_ * w * std::cos(w * t);
      }

      last_target_pos_ = target_pos;
      sensor_msgs::msg::JointState cmd;
      cmd.header.stamp = now();
      cmd.name = {"joint_1"};
      cmd.position = {target_pos};
      cmd.velocity = {target_vel};
      cmd.effort   = {0.0};
      cmd_pub_->publish(cmd);
      tx_frames_++;

      if ((tx_frames_ % std::max<uint64_t>(1, static_cast<uint64_t>(control_rate_hz_ / 2.0))) == 0) {
        RCLCPP_INFO(get_logger(),
                    "[t=%4.1fs] state=%-17s target=%+6.3f rad  actual=%+6.3f rad  err=%+6.3f rad",
                    elapsed_s, last_state_str_.c_str(), target_pos, last_actual_pos_,
                    target_pos - last_actual_pos_);
      }
      return;
    }

    if (!bench_done_) {
      bench_done_ = true;
      if (test_watchdog_ && drop_hb_client_->service_is_ready()) {
        auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
        req->data = true;
        fault_inject_tp_ = std::chrono::steady_clock::now();
        watchdog_injected_ = true;
        drop_hb_client_->async_send_request(req);
        RCLCPP_INFO(get_logger(), "Benchmark motion complete -> injecting heartbeat dropout to test watchdog...");
      } else {
        print_report();
        rclcpp::shutdown();
      }
    } else if (watchdog_injected_ && !fault_received_) {
      const double wait_ms = std::chrono::duration<double, std::milli>(now_tp - fault_inject_tp_).count();
      if (wait_ms > 2000.0) {
        RCLCPP_ERROR(get_logger(), "Watchdog did NOT trip within 2000 ms!");
        print_report();
        rclcpp::shutdown();
      }
    }
  }

  void print_report() {
    const double mean_jitter = loop_jitter_us_.empty() ? 0.0 :
        std::accumulate(loop_jitter_us_.begin(), loop_jitter_us_.end(), 0.0) / loop_jitter_us_.size();
    const double p50_jitter = percentile(loop_jitter_us_, 0.50);
    const double p99_jitter = percentile(loop_jitter_us_, 0.99);
    const double max_jitter = loop_jitter_us_.empty() ? 0.0 :
        *std::max_element(loop_jitter_us_.begin(), loop_jitter_us_.end());

    const double mean_lat = rx_latencies_us_.empty() ? 0.0 :
        std::accumulate(rx_latencies_us_.begin(), rx_latencies_us_.end(), 0.0) / rx_latencies_us_.size();
    const double p99_lat = percentile(rx_latencies_us_, 0.99);
    const double rmse = err_samples_ > 0 ? std::sqrt(sq_err_sum_ / err_samples_) : 0.0;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "\n================ ARM64 ROS2 + SocketCAN BENCHMARK REPORT ================\n"
        << "  Control Rate       : " << control_rate_hz_ << " Hz  (duration: " << bench_duration_s_ << " s)\n"
        << "  TX Cmd / RX FB     : " << tx_frames_ << " / " << rx_frames_ << " frames\n"
        << "  Loop Jitter (us)   : mean=" << mean_jitter
        << "  P50=" << p50_jitter << "  P99=" << p99_jitter << "  max=" << max_jitter << "\n"
        << "  ROS2 Telemetry Lat : mean=" << mean_lat << " us  P99=" << p99_lat << " us\n"
        << "  Sine Tracking RMSE : " << std::setprecision(4) << rmse << " rad  (max |err|=" << max_abs_err_ << " rad)\n"
        << "  Watchdog E-Stop    : " << std::setprecision(2);
    if (fault_received_) {
      oss << wdog_reaction_ms_ << " ms (PASS)\n";
    } else {
      oss << "N/A\n";
    }
    oss << "=========================================================================";
    RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
  }

  double control_rate_hz_{200.0};
  double bench_duration_s_{10.0};
  double sine_amp_rad_{1.0};
  double sine_freq_hz_{0.5};
  bool test_watchdog_{true};

  std::chrono::steady_clock::time_point start_tp_;
  std::chrono::steady_clock::time_point prev_tick_tp_;
  std::chrono::steady_clock::time_point fault_inject_tp_;

  uint64_t tx_frames_{0};
  uint64_t rx_frames_{0};
  double last_target_pos_{0.0};
  double last_actual_pos_{0.0};
  std::string last_state_str_{"INIT"};
  double sq_err_sum_{0.0};
  uint64_t err_samples_{0};
  double max_abs_err_{0.0};

  std::vector<double> loop_jitter_us_;
  std::vector<double> rx_latencies_us_;

  bool bench_done_{false};
  bool watchdog_injected_{false};
  bool fault_received_{false};
  double wdog_reaction_ms_{0.0};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr drop_hb_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryBenchNode>());
  rclcpp::shutdown();
  return 0;
}
