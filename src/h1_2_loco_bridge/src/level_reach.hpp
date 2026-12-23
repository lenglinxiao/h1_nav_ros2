#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include "arm_trajectory.hpp"

namespace h1_2_arm_trajectory {

struct LevelReachAngles {
  double forearm, hand;  // Signed elevations in radians, positive upwards.
  double palm;           // Angle from vertically down, in radians.
  bool forward;
};

inline auto arm_projections(const ArmPose& q, double roll, double pitch, double shoulder_tilt) {
  // Rotate a reference vector into each successive link frame (inverse FK).
  // h1_2.urdf fixes the IMU to the torso. Omit yaw so +X follows the torso heading.
  auto project = [&](double x, double y, double z) {
    auto turn = [](double& a, double& b, double angle) {
      const double c = std::cos(angle), s = std::sin(angle);
      const double before = a;
      a = c * a + s * b;
      b = c * b - s * before;
    };
    turn(z, x, pitch);
    turn(y, z, roll + shoulder_tilt);
    // Project H1-2 joint offsets onto the reference axis, starting at
    // shoulder pitch and ending at wrist yaw. Lateral offsets are mirrored.
    const double side = shoulder_tilt > 0 ? 1.0 : -1.0;
    turn(z, x, q[0]);
    double reach = 0.0342*x + side*0.061999*y - 0.0060011*z;
    turn(y, z, q[1] - shoulder_tilt);
    reach += -0.0342*x - 0.1456*z;
    turn(x, y, q[2]);
    reach += 0.006*x + side*0.0329*y - 0.182*z;
    turn(z, x, q[3]);
    reach += 0.208*x - side*0.0329*y - 0.011*z;
    const double forearm_x = x;
    turn(y, z, q[4]);
    turn(z, x, q[5]);
    reach += 0.020*x;
    turn(x, y, q[6]);
    // Components along forearm +X, wrist +X (fingers), wrist +Y (right palm).
    return std::array<double, 4>{forearm_x, x, y, reach};
  };
  return std::array{project(0, 0, 1), project(1, 0, 0)};
}

inline LevelReachAngles level_reach_angles(const ArmPose& q, double roll, double pitch) {
  const auto [up, forward] = arm_projections(q, roll, pitch, -0.2618);
  return {std::asin(std::clamp(up[0], -1.0, 1.0)),
          std::asin(std::clamp(up[1], -1.0, 1.0)),
          std::acos(std::clamp(-up[2], -1.0, 1.0)),
          forward[0] > 0 && forward[1] > 0};
}

inline bool left_stop_pose(const ArmPose& q, double roll, double pitch) {
  if (!std::isfinite(roll) || !std::isfinite(pitch)) return false;
  for (double angle : q) if (!std::isfinite(angle)) return false;
  const auto [up, forward] = arm_projections(q, roll, pitch, 0.2618);
  const double min_alignment = std::cos(8 * 3.14159265358979323846 / 180.0);
  // Recorded door reach: wrist 0.273 m below shoulder. Allow the wrist
  // to sit slightly higher for the vertical palm, with the elbow bent.
  return up[3] >= -0.30 && up[3] <= -0.18 && forward[3] >= 0.25 &&
         forward[0] > 0 && up[0] > 0 &&
         up[1] >= min_alignment && -forward[2] >= min_alignment;
}

inline bool level_palm_down(const ArmPose& q, double roll, double pitch) {
  const auto a = level_reach_angles(q, roll, pitch);
  constexpr double degree = 3.14159265358979323846 / 180.0;
  return a.forward && std::abs(a.forearm) <= 5 * degree &&
         std::abs(a.hand) <= 5 * degree && a.palm <= 8 * degree;
}

}  // namespace h1_2_arm_trajectory
