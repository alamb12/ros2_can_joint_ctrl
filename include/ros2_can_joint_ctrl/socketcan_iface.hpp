#pragma once

#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace joint_ctrl {

// RAII wrapper for Linux SocketCAN (PF_CAN / SOCK_RAW / CAN_RAW)
class SocketCanInterface {
 public:
  SocketCanInterface() = default;
  ~SocketCanInterface() { close_socket(); }

  SocketCanInterface(const SocketCanInterface&) = delete;
  SocketCanInterface& operator=(const SocketCanInterface&) = delete;

  bool open(const std::string& ifname, const std::vector<can_filter>& filters = {}) {
    close_socket();
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) {
      last_error_ = std::string("socket(PF_CAN) failed: ") + std::strerror(errno);
      return false;
    }

    if (!filters.empty()) {
      if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                       static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) {
        last_error_ = std::string("setsockopt(CAN_RAW_FILTER) failed: ") + std::strerror(errno);
        close_socket();
        return false;
      }
    }

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
      last_error_ = "ioctl(SIOCGIFINDEX) failed for '" + ifname + "': " + std::strerror(errno);
      close_socket();
      return false;
    }

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      last_error_ = std::string("bind(AF_CAN) failed: ") + std::strerror(errno);
      close_socket();
      return false;
    }

    ifname_ = ifname;
    return true;
  }

  void close_socket() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const { return fd_ >= 0; }
  const std::string& last_error() const { return last_error_; }

  bool send(const can_frame& frame) {
    if (fd_ < 0) return false;
    const ssize_t n = ::write(fd_, &frame, sizeof(can_frame));
    if (n != static_cast<ssize_t>(sizeof(can_frame))) {
      last_error_ = std::string("CAN write failed: ") + std::strerror(errno);
      return false;
    }
    return true;
  }

  // Non-blocking receive via poll(); returns true if a frame was read before timeout_ms
  bool recv(can_frame& frame, int timeout_ms) {
    if (fd_ < 0) return false;
    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret <= 0) {
      return false;
    }
    if ((pfd.revents & POLLIN) == 0) {
      return false;
    }
    const ssize_t n = ::read(fd_, &frame, sizeof(can_frame));
    return n == static_cast<ssize_t>(sizeof(can_frame));
  }

 private:
  int fd_{-1};
  std::string ifname_;
  std::string last_error_;
};

}  // namespace joint_ctrl
