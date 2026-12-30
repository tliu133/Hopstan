#include "hopstan/realtime.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace hopstan {
namespace {
volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }
}  // namespace

std::string setup_realtime(int cpu, int priority) {
  std::string warning;
  auto note = [&warning](const char* what) {
    warning += std::string(warning.empty() ? "" : "; ") + what + ": " + std::strerror(errno);
  };
  if (::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) note("mlockall");
  if (cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (::sched_setaffinity(0, sizeof(set), &set) != 0) note("CPU affinity");
  }
  sched_param sp{};
  sp.sched_priority = priority;
  if (::sched_setscheduler(0, SCHED_FIFO, &sp) != 0) note("SCHED_FIFO");
  return warning;
}

void install_stop_handler() {
  struct sigaction sa {};
  sa.sa_handler = on_signal;
  ::sigaction(SIGINT, &sa, nullptr);
  ::sigaction(SIGTERM, &sa, nullptr);
}

bool stop_requested() { return g_stop != 0; }

bool Keyboard::enter_pressed() {
  if (closed_) return false;
  pollfd p{STDIN_FILENO, POLLIN, 0};
  if (::poll(&p, 1, 0) <= 0) return false;
  char buf[64];
  const ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
  if (n <= 0) {
    closed_ = true;
    return false;
  }
  return std::memchr(buf, '\n', static_cast<std::size_t>(n)) != nullptr;
}

SyncLed::SyncLed(const std::string& path) {
  if (path.empty()) return;
  fd_ = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
  if (fd_ < 0) throw std::runtime_error("cannot open LED " + path + ": " + std::strerror(errno));
}

SyncLed::~SyncLed() {
  if (fd_ < 0) return;
  [[maybe_unused]] const ssize_t n = ::write(fd_, "0", 1);
  ::close(fd_);
}

int SyncLed::pattern(double t) {
  std::uint32_t x = static_cast<std::uint32_t>(std::floor(t / 0.05)) + 1U;
  x = (x ^ (x >> 16)) * 0x45D9F3BU;
  x = (x ^ (x >> 16)) * 0x45D9F3BU;
  return static_cast<int>((x ^ (x >> 16)) & 1U);
}

int SyncLed::update(double t) {
  if (fd_ < 0) return 0;
  const int want = pattern(t);
  if (want != state_ && ::write(fd_, want != 0 ? "1" : "0", 1) == 1) state_ = want;
  return state_;
}

}  // namespace hopstan
