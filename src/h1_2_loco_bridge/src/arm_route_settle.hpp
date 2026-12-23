#pragma once

#include <chrono>
#include <cstdint>

namespace h1_2_arm_route {
class SettleGate {
 public:
  using Clock = std::chrono::steady_clock;
  SettleGate(Clock::time_point start, int64_t nonzero)
      : quiet_since_(start), observed_nonzero_(nonzero) {}

  bool update(Clock::time_point now, int64_t nonzero, bool legs_stationary) {
    if (nonzero != observed_nonzero_ || !legs_stationary) {
      observed_nonzero_ = nonzero;
      quiet_since_ = now;
      return false;
    }
    return now - quiet_since_ >= std::chrono::milliseconds(500);
  }
  int64_t observed_nonzero() const { return observed_nonzero_; }

 private:
  Clock::time_point quiet_since_;
  int64_t observed_nonzero_;
};
}
