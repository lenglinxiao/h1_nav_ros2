#pragma once
#include "dex5_hand.hpp"
#include "unitree/idl/hg/HandCmd_.hpp"

namespace h1_2_arm_trajectory {
inline unitree_hg::msg::dds_::HandCmd_ dex5_command(const HandPose& q) {
  unitree_hg::msg::dds_::HandCmd_ cmd;
  cmd.motor_cmd().resize(q.size());
  for (size_t i = 0; i < q.size(); ++i) {
    auto& motor = cmd.motor_cmd()[i];
    motor.mode() = 1;
    motor.q() = q[i];
    motor.dq() = motor.tau() = 0;
    // dex5_test_urdf_motion uses distinct gains for the thumb (16..19).
    motor.kp() = i < 16 ? 0.10f : 1.0f;
    motor.kd() = i < 16 ? 0.001f : 0.02f;
  }
  return cmd;
}
}
