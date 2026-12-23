#ifndef H1_2_LOCO_BRIDGE_ONNX_ARMHOLD_HPP_
#define H1_2_LOCO_BRIDGE_ONNX_ARMHOLD_HPP_

#include <vector>
#include "arm_trajectory.hpp"

namespace h1_2_arm_trajectory {

// ONNX ArmHold 的零动作目标，来自 h1_policy::defaults()。
// 策略顺序与 SDK 电机顺序只在左右腕 roll/pitch 上对调；这组腕角为 0，所以两套顺序相同。
// 顺序：肩 pitch, 肩 roll, 肩 yaw, 肘, 腕 roll, 腕 pitch, 腕 yaw。
inline ArmPose onnx_armhold_right() {
  return {-0.20, -0.23, 0.90, -0.55, 0.0, 0.0, 0.0};
}

inline ArmPose onnx_armhold_left() {
  return {0.28, 0.0, 0.0, 0.52, 0.0, 0.0, 0.0};
}

// 只生成抬臂段。到位后由守护进程持续发布，直到明确放下。
inline std::vector<MotionSegment> onnx_armhold_segments() {
  MotionSegment raise;
  raise.target_pose = onnx_armhold_right();
  raise.left_target = onnx_armhold_left();
  raise.command_left = true;
  raise.nominal_duration = 2.0;
  return {raise};
}

}  // namespace h1_2_arm_trajectory

#endif
