// CAN-FD frame transport: Linux SocketCAN, or the UDP hub of actuator_sim for
// machines without a vcan module.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

namespace hopstan {

struct CanFrame {
  std::uint32_t id = 0;
  std::uint8_t len = 0;
  std::uint8_t data[64] = {};
};

class CanPort {
 public:
  virtual ~CanPort() = default;
  // false: the frame was not accepted by the interface (queue full, bus off).
  virtual bool send(const CanFrame& frame) = 0;
  // Waits until the CLOCK_MONOTONIC time deadline_ns; false on timeout.
  virtual bool receive(CanFrame& frame, std::int64_t deadline_ns) = 0;

  // "can0" opens a SocketCAN interface, "udp:PORT" the simulator hub on
  // localhost. Throws std::runtime_error.
  static std::unique_ptr<CanPort> open(const std::string& channel);
};

std::int64_t monotonic_ns();

}  // namespace hopstan
