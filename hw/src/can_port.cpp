#include "hopstan/can_port.hpp"

#include <arpa/inet.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <ctime>
#include <stdexcept>

namespace hopstan {
namespace {

[[noreturn]] void fail(const std::string& what) { throw std::runtime_error(what + ": " + std::strerror(errno)); }

class Socket {
 public:
  explicit Socket(int fd) : fd_(fd) {
    if (fd_ < 0) fail("socket");
  }
  ~Socket() { ::close(fd_); }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
  int fd() const { return fd_; }

  bool wait(std::int64_t deadline_ns) const {
    for (;;) {
      std::int64_t left = deadline_ns - monotonic_ns();
      if (left < 0) left = 0;
      const timespec ts{static_cast<time_t>(left / 1000000000), static_cast<long>(left % 1000000000)};
      pollfd p{fd_, POLLIN, 0};
      const int n = ::ppoll(&p, 1, &ts, nullptr);
      if (n > 0) return true;
      if (n == 0) return false;
      if (errno != EINTR) fail("poll");
    }
  }

 private:
  int fd_;
};

class SocketCanPort : public CanPort {
 public:
  explicit SocketCanPort(const std::string& name) : socket_(::socket(PF_CAN, SOCK_RAW, CAN_RAW)) {
    const int on = 1;
    if (::setsockopt(socket_.fd(), SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof(on)) != 0) fail("CAN FD");
    ifreq ifr{};
    if (name.size() >= sizeof(ifr.ifr_name)) throw std::runtime_error("interface name too long: " + name);
    std::memcpy(ifr.ifr_name, name.c_str(), name.size());
    if (::ioctl(socket_.fd(), SIOCGIFINDEX, &ifr) != 0) fail(name);
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(socket_.fd(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) fail("bind " + name);
  }

  bool send(const CanFrame& frame) override {
    canfd_frame f{};
    f.can_id = frame.id;
    f.len = frame.len;
    f.flags = CANFD_BRS;
    std::memcpy(f.data, frame.data, frame.len);
    return ::send(socket_.fd(), &f, CANFD_MTU, MSG_DONTWAIT) == static_cast<ssize_t>(CANFD_MTU);
  }

  bool receive(CanFrame& frame, std::int64_t deadline_ns) override {
    while (socket_.wait(deadline_ns)) {
      canfd_frame f{};
      const ssize_t n = ::recv(socket_.fd(), &f, sizeof(f), MSG_DONTWAIT);
      if (n < 0 && errno != EAGAIN && errno != EINTR) fail("CAN receive");
      if (n != static_cast<ssize_t>(CANFD_MTU) && n != static_cast<ssize_t>(CAN_MTU)) continue;
      if ((f.can_id & (CAN_EFF_FLAG | CAN_ERR_FLAG | CAN_RTR_FLAG)) != 0 || f.len > sizeof(frame.data)) continue;
      frame.id = f.can_id;
      frame.len = f.len;
      std::memcpy(frame.data, f.data, f.len);
      return true;
    }
    return false;
  }

 private:
  Socket socket_;
};

// Datagram: id (u32 LE), flags (bit 0 FD, bit 1 BRS), len, 2 reserved, payload.
class UdpPort : public CanPort {
 public:
  explicit UdpPort(int port) : socket_(::socket(AF_INET, SOCK_DGRAM, 0)) {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<std::uint16_t>(port));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(socket_.fd(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) fail("udp");
    CanFrame hello;
    hello.id = 0xFFFFFFFFU;  // registers this socket with the hub
    if (!send(hello)) fail("udp hub");
  }

  bool send(const CanFrame& frame) override {
    std::uint8_t buf[72] = {};
    for (int i = 0; i < 4; ++i) buf[i] = static_cast<std::uint8_t>(frame.id >> (8 * i));
    buf[4] = 3;
    buf[5] = frame.len;
    std::memcpy(buf + 8, frame.data, frame.len);
    const std::size_t n = 8U + frame.len;
    return ::send(socket_.fd(), buf, n, MSG_DONTWAIT) == static_cast<ssize_t>(n);
  }

  bool receive(CanFrame& frame, std::int64_t deadline_ns) override {
    while (socket_.wait(deadline_ns)) {
      std::uint8_t buf[72];
      const ssize_t n = ::recv(socket_.fd(), buf, sizeof(buf), MSG_DONTWAIT);
      if (n < 0 && errno == ECONNREFUSED) throw std::runtime_error("actuator_sim is not running");
      if (n < 8 || buf[5] > 64 || n < 8 + buf[5]) continue;
      frame.id = buf[0] | (buf[1] << 8) | (buf[2] << 16) | (static_cast<std::uint32_t>(buf[3]) << 24);
      frame.len = buf[5];
      std::memcpy(frame.data, buf + 8, frame.len);
      return true;
    }
    return false;
  }

 private:
  Socket socket_;
};

}  // namespace

std::int64_t monotonic_ns() {
  timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

std::unique_ptr<CanPort> CanPort::open(const std::string& channel) {
  if (channel.rfind("udp:", 0) == 0) return std::make_unique<UdpPort>(std::stoi(channel.substr(4)));
  return std::make_unique<SocketCanPort>(channel);
}

}  // namespace hopstan
