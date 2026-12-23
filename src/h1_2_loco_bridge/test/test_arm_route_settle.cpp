#include <gtest/gtest.h>
#include "arm_route_settle.hpp"

using h1_2_arm_route::SettleGate;
using namespace std::chrono;

TEST(ArmRouteSettle, DecayingRequestsRestartQuietWindow) {
  const SettleGate::Clock::time_point start{};
  SettleGate gate(start, 0);
  EXPECT_FALSE(gate.update(start + milliseconds(200), 1, true));
  EXPECT_FALSE(gate.update(start + milliseconds(699), 1, true));
  EXPECT_TRUE(gate.update(start + milliseconds(700), 1, true));
}

TEST(ArmRouteSettle, MovingOrStaleLegsRestartQuietWindow) {
  const SettleGate::Clock::time_point start{};
  SettleGate gate(start, 0);
  EXPECT_FALSE(gate.update(start + milliseconds(400), 0, false));
  EXPECT_FALSE(gate.update(start + milliseconds(899), 0, true));
  EXPECT_TRUE(gate.update(start + milliseconds(900), 0, true));
}

TEST(ArmRouteSettle, PersistentRequestsNeverSettle) {
  const SettleGate::Clock::time_point start{};
  SettleGate gate(start, 0);
  for (int i = 1; i <= 20; ++i)
    EXPECT_FALSE(gate.update(start + milliseconds(i * 100), i, true));
}
