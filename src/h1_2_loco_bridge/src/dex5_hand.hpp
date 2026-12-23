#pragma once
#include "arm_trajectory.hpp"

namespace h1_2_arm_trajectory {
using HandPose = std::array<double, 20>;

// Durations of continuous measured stability at reach, open and closed endpoints.
constexpr double kReachHold = 0.35;
constexpr double kOpenHold = 0.20;
constexpr double kFistHold = 0.70;
constexpr double kEndpointHold = 0.50;
constexpr double kGrabHoldTotal = kReachHold + kOpenHold + kFistHold + kEndpointHold;

// Dex5-1 coupled DIP at PIP=1.33 per lut_finger_mid2end. No force control.
constexpr HandPose kDex5Fist{
    0, 1.25, 1.33, 1.081, 0, 1.25, 1.33, 1.081,
    0, 1.25, 1.33, 1.081, 0, 1.25, 1.33, 1.081,
    0.3, 1.0, 0.9, 0.8};

// PC4 anemone URDF mode: q uses 4 slots per finger, but motor telemetry
// follows device_mapping.json (3 per finger, then 4 for the thumb).
template<class Motors>
bool finger_telemetry_present(const Motors& motors) {
  if (motors.size() != 20) return false;
  for (size_t i = 0; i < 12; i += 3) {
    bool present = false;
    for (size_t j = i; j < i + 3; ++j)
      present |= motors[j].mode() != 0 || motors[j].temperature()[0] != 0;
    if (!present) return false;
  }
  return true;
}

inline HandPose hand_target(const HandPose& start, HandShape shape, double progress,
                            bool left_stop = false, const HandPose& initial = {}) {
  if (shape == HandShape::None) return start;
  // Left thumb roll is negative. Keep the thumb outside the curling fingers.
  constexpr std::array<double, 4> left_open{-0.25, -0.60, 0, 0};
  constexpr std::array<double, 4> left_fist{0.10, -0.90, 0.75, 0.60};
  HandPose q{};
  const double s = quintic_blend(progress);
  for (size_t i = 0; i < q.size(); ++i) {
    double goal = shape == HandShape::Open ? 0 : kDex5Fist[i];
    if (left_stop && i >= 16)
      goal = (shape == HandShape::Open ? left_open : left_fist)[i - 16];
    if (shape == HandShape::Initial) goal = initial[i];
    q[i] = start[i] + s * (goal - start[i]);
  }
  return q;
}

// Only Web left-hand fists use this target. DIP follows the Dex5-1
// mid2end lookup at PIP=1.56. Keep MCP below palm housing interference.
constexpr HandPose kWebLeftFist{
    0, 1.26, 1.56, 1.311682, 0, 1.26, 1.56, 1.311682,
    0, 1.26, 1.56, 1.311682, 0, 1.26, 1.56, 1.311682,
    0.19, -1.08, 0.84, 0.70};

inline HandPose web_hand_target(const HandPose& start, HandShape shape, double progress,
                                bool left, const HandPose& initial) {
  if (shape != HandShape::Fist)
    return hand_target(start, shape, progress, left, initial);
  if (left)
    return hand_target(start, HandShape::Initial, progress, true, kWebLeftFist);
  // Preserve the original Web right-hand preset.
  auto q = hand_target(start, shape, progress, true);
  q[17] = start[17] + quintic_blend(progress) * (0.90 - start[17]);
  return q;
}

template<size_t N>
bool near_pose(const std::array<double, N>& actual, const std::array<double, N>& target) {
  for (size_t i = 0; i < N; ++i)
    if (!(std::abs(actual[i] - target[i]) <= 0.25)) return false;
  return true;
}
}
