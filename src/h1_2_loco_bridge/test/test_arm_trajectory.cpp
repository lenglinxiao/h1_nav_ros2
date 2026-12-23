#include "level_reach.hpp"
#include <filesystem>
#include "dex5_hand.hpp"
#include "grab_pull_config.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include "arm_trajectory.hpp"
#include "onnx_armhold.hpp"

using namespace h1_2_arm_trajectory;

// 测试五次多项式插值
TEST(ArmTrajectoryTest, QuinticBlend) {
  EXPECT_DOUBLE_EQ(quintic_blend(0.0), 0.0);
  EXPECT_DOUBLE_EQ(quintic_blend(1.0), 1.0);
  EXPECT_GT(quintic_blend(0.5), 0.4);
  EXPECT_LT(quintic_blend(0.5), 0.6);

  // 两端导数为0
  EXPECT_NEAR(quintic_blend_derivative(0.0), 0.0, 1e-6);
  EXPECT_NEAR(quintic_blend_derivative(1.0), 0.0, 1e-6);
}

// 测试限位裁剪
TEST(ArmTrajectoryTest, JointLimits) {
  JointLimits limits = JointLimits::right_arm_defaults();

  ArmPose pose = {-4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  limits.clamp(pose);
  EXPECT_GE(pose[0], limits.lower[0]);

  pose = {0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  limits.clamp(pose);
  EXPECT_LE(pose[1], limits.upper[1]);
}

// 测试轨迹生成：速度限制
TEST(ArmTrajectoryTest, VelocityLimit) {
  TrajectoryConfig config;
  config.control_period = 0.02;
  config.max_joint_velocity = 0.5;

  TrajectoryGenerator gen(config);

  ArmPose start = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  ArmPose end = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  MotionSegment seg;
  seg.target_pose = end;
  seg.nominal_duration = 0.5;
  seg.hand_shape = HandShape::Open;

  auto frames = gen.generate_segment(start, start, 0.0, seg);

  // 检查每帧速度不超过限速
  for (size_t i = 1; i < frames.size(); ++i) {
    for (size_t j = 0; j < kArmJoints; ++j) {
      double delta = std::abs(frames[i].right_arm[j] - frames[i-1].right_arm[j]);
      double velocity = delta / config.control_period;
      EXPECT_LE(velocity, config.max_joint_velocity * 1.875 + 0.01);  // 1.875是峰值因子，+0.01容差
    }
  }
}

// 测试轨迹生成：到达目标
TEST(ArmTrajectoryTest, ReachTarget) {
  TrajectoryConfig config;
  TrajectoryGenerator gen(config);

  ArmPose start = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  ArmPose end = {0.5, -0.3, 0.2, 1.0, 0.0, 0.0, 0.0};

  // 裁剪目标
  config.limits.clamp(end);

  MotionSegment seg;
  seg.target_pose = {0.5, -0.3, 0.2, 1.0, 0.0, 0.0, 0.0};
  seg.nominal_duration = 1.0;
  seg.hand_shape = HandShape::Open;

  auto frames = gen.generate_segment(start, start, 0.0, seg);

  ASSERT_GT(frames.size(), 0);

  // 最后一帧应该精确到达目标
  for (size_t j = 0; j < kArmJoints; ++j) {
    EXPECT_NEAR(frames.back().right_arm[j], end[j], 1e-6);
  }
}

// 测试权重渐变
TEST(ArmTrajectoryTest, WeightRamp) {
  TrajectoryConfig config;
  config.control_period = 0.02;
  TrajectoryGenerator gen(config);

  ArmPose pose = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  // 上升
  auto ramp_up = gen.generate_weight_ramp(pose, pose, 0.0, HandShape::Open, 1.0, true);
  ASSERT_GT(ramp_up.size(), 0);
  EXPECT_NEAR(ramp_up.front().weight, 0.0, 0.1);
  EXPECT_NEAR(ramp_up.back().weight, 1.0, 0.1);

  // 下降
  auto ramp_down = gen.generate_weight_ramp(pose, pose, 0.0, HandShape::Open, 1.0, false);
  ASSERT_GT(ramp_down.size(), 0);
  EXPECT_NEAR(ramp_down.front().weight, 1.0, 0.1);
  EXPECT_NEAR(ramp_down.back().weight, 0.0, 0.1);
}

// 测试相同起点终点
TEST(ArmTrajectoryTest, SameStartEnd) {
  TrajectoryConfig config;
  TrajectoryGenerator gen(config);

  ArmPose pose = {0.5, -0.2, 0.0, 1.0, 0.0, 0.0, 0.0};

  MotionSegment seg;
  seg.target_pose = pose;
  seg.nominal_duration = 1.0;
  seg.hand_shape = HandShape::Open;

  auto frames = gen.generate_segment(pose, pose, 0.0, seg);

  ASSERT_GT(frames.size(), 0);

  // 所有帧应该保持不变
  for (const auto& frame : frames) {
    for (size_t j = 0; j < kArmJoints; ++j) {
      EXPECT_NEAR(frame.right_arm[j], pose[j], 1e-6);
    }
  }
}

// 测试总时长计算
TEST(ArmTrajectoryTest, TotalDuration) {
  TrajectoryConfig config;
  config.takeover_duration = 1.0;
  config.handback_duration = 2.0;
  TrajectoryGenerator gen(config);

  ArmPose start = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  std::vector<MotionSegment> segments;
  MotionSegment seg1;
  seg1.target_pose = {0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  seg1.nominal_duration = 1.0;
  segments.push_back(seg1);

  MotionSegment seg2;
  seg2.target_pose = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  seg2.nominal_duration = 1.0;
  segments.push_back(seg2);

  double total = gen.compute_total_duration(start, segments);

  // 至少应该包含接管、两段动作和交还
  EXPECT_GE(total, 1.0 + 1.0 + 1.0 + 2.0);
}

TEST(ArmTrajectoryTest, OnnxArmholdMovesBothArms) {
  TrajectoryConfig config;
  config.control_period = 0.02;
  config.max_joint_velocity = 0.5;
  TrajectoryGenerator gen(config);

  ArmPose start{};
  auto segments = onnx_armhold_segments();
  ASSERT_EQ(segments.size(), 1u);
  auto frames = gen.generate_segment(start, start, 0.1, segments.front());
  ASSERT_GT(frames.size(), 2u);
  for (size_t j = 0; j < kArmJoints; ++j) {
    EXPECT_NEAR(frames.front().right_arm[j], 0.0, 1e-9);
    EXPECT_NEAR(frames.front().left_arm[j], 0.0, 1e-9);
    EXPECT_NEAR(frames.back().right_arm[j], onnx_armhold_right()[j], 1e-9);
    EXPECT_NEAR(frames.back().left_arm[j], onnx_armhold_left()[j], 1e-9);
  }
  EXPECT_NEAR(frames.back().waist, 0.1, 1e-9);
  EXPECT_NEAR(frames.back().weight, 1.0, 1e-9);

  const double total = gen.compute_total_duration(start, segments, start);
  EXPECT_GT(total, 4.0);
  EXPECT_LT(total, 18.0);
}

TEST(ArmTrajectoryTest, RightOnlySegmentLeavesLeftArm) {
  TrajectoryConfig config;
  TrajectoryGenerator gen(config);
  ArmPose start_left = {0.4, 0.1, 0.0, 0.2, 0.0, 0.0, 0.0};
  MotionSegment seg;
  seg.target_pose = {0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  seg.nominal_duration = 1.0;
  auto frames = gen.generate_segment(ArmPose{}, start_left, 0.0, seg);
  ASSERT_FALSE(frames.empty());
  for (size_t j = 0; j < kArmJoints; ++j) {
    EXPECT_NEAR(frames.back().left_arm[j], start_left[j], 1e-9);
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(GrabPull, ReachesBeforeOpeningAndReturnsClosedToMeasuredPose) {
  h1_2_grab_pull::GrabPullConfig config;
  std::string error;
  const auto file = std::filesystem::path(__FILE__).parent_path().parent_path() / "config/grab_pull.yaml";
  ASSERT_TRUE(config.load_from_file(file.string(), config, error)) << error;
  const ArmPose initial{0.28, -0.1, 0.13, 0.52, -0.04, 0.05, 0.1};
  const auto segments = config.motion_sequence(initial);
  ASSERT_EQ(segments.size(), 4u);
  EXPECT_EQ(segments[0].hand_shape, HandShape::None);
  EXPECT_EQ(segments[1].hand_shape, HandShape::Open);
  EXPECT_EQ(segments[2].hand_shape, HandShape::Fist);
  EXPECT_EQ(segments[3].hand_shape, HandShape::Fist);
  EXPECT_NE(config.ready, initial);
  TrajectoryGenerator gen(config.trajectory_config);
  auto previous = initial;
  for (size_t i = 0; i < segments.size(); ++i) {
    const auto frames = gen.generate_segment(previous, {}, 0, segments[i]);
    for (const auto& frame : frames) {
      for (size_t j = 0; j < previous.size(); ++j) {
        EXPECT_LE(std::abs(frame.right_arm[j] - previous[j]),
                  config.trajectory_config.max_joint_velocity * config.trajectory_config.control_period);
      }
      previous = frame.right_arm;
    }
    for (size_t j = 0; j < previous.size(); ++j)
      EXPECT_NEAR(previous[j], (i == 3 ? initial : config.ready)[j], 1e-9);
  }
  EXPECT_EQ(onnx_armhold_segments()[0].hand_shape, HandShape::None);
}

TEST(GrabPull, InterpolatesFromFeedbackAndRejectsStuckFingers) {
  HandPose measured{};
  measured[1] = 0.75;
  EXPECT_EQ(hand_target(measured, HandShape::Open, 0), measured);
  EXPECT_DOUBLE_EQ(hand_target(measured, HandShape::Open, 0.5)[1], 0.375);
  EXPECT_EQ(hand_target(measured, HandShape::Open, 1), HandPose{});
  EXPECT_FALSE(near_pose(measured, HandPose{}));
  EXPECT_EQ(hand_target({}, HandShape::Fist, 1), kDex5Fist);
  EXPECT_FALSE(near_pose(HandPose{}, kDex5Fist));
}

TEST(GrabPull, WebLeftFistCurlsAllFingersAndRestoresMeasuredPose) {
  HandPose initial{};
  initial[16] = -0.57;
  initial[17] = -1.22;
  const auto open = web_hand_target(initial, HandShape::Open, 1, true, initial);
  EXPECT_EQ(open, hand_target(initial, HandShape::Open, 1, true));
  EXPECT_EQ(web_hand_target(open, HandShape::Fist, 0, true, initial), open);
  const auto fist = web_hand_target(open, HandShape::Fist, 1, true, initial);
  for (size_t i = 0; i < 16; i += 4) {
    EXPECT_DOUBLE_EQ(fist[i + 1], 1.26);
    EXPECT_DOUBLE_EQ(fist[i + 2], 1.56);
    EXPECT_DOUBLE_EQ(fist[i + 3], 1.311682);
  }
  EXPECT_DOUBLE_EQ(fist[17], -1.08);
  const auto released = web_hand_target(fist, HandShape::Initial, 1, true, initial);
  auto right = hand_target(open, HandShape::Fist, 1, true);
  right[17] = 0.90;
  const auto actual_right = web_hand_target(open, HandShape::Fist, 1, false, initial);
  for (size_t i = 0; i < 20; ++i) {
    EXPECT_NEAR(released[i], initial[i], 1e-12);
    EXPECT_NEAR(actual_right[i], right[i], 1e-12);
  }
}

TEST(GrabPull, LeftStopKeepsThumbClearAndDoesNotChangeRightFist) {
  HandPose start{};
  start[16] = -0.52848;
  start[17] = -1.29202;
  const HandPose open{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.25, -0.60, 0, 0};
  const HandPose fist{0, 1.25, 1.33, 1.081, 0, 1.25, 1.33, 1.081,
                      0, 1.25, 1.33, 1.081, 0, 1.25, 1.33, 1.081, 0.10, -0.90, 0.75, 0.60};
  const auto opened = hand_target(start, HandShape::Open, 1, true);
  const auto closed = hand_target(opened, HandShape::Fist, 1, true);
  for (size_t i = 0; i < open.size(); ++i) {
    EXPECT_NEAR(opened[i], open[i], 1e-12);
    EXPECT_NEAR(closed[i], fist[i], 1e-12);
  }
  EXPECT_LT(closed[17], 0);
  const auto restored = hand_target(closed, HandShape::Initial, 1, true, start);
  for (size_t i = 0; i < start.size(); ++i) EXPECT_NEAR(restored[i], start[i], 1e-12);
  EXPECT_EQ(hand_target({}, HandShape::Fist, 1), kDex5Fist);
  EXPECT_EQ(hand_target({}, HandShape::Open, 1), HandPose{});
}

TEST(GrabPull, LeftStopConfigUsesLeftLimitsAndKeepsRightLoader) {
  h1_2_grab_pull::GrabPullConfig left, right, rejected;
  std::string error;
  const auto root = std::filesystem::path(__FILE__).parent_path().parent_path() / "config";
  ASSERT_TRUE(left.load_from_file((root / "left_stop.yaml").string(), left, error, true, true)) << error;
  EXPECT_TRUE(left.left_stop);
  const auto segments = left.motion_sequence({});
  ASSERT_EQ(segments.size(), 5u);
  EXPECT_EQ(segments[2].hand_shape, HandShape::Fist);
  EXPECT_EQ(segments[3].target_pose, left.ready);
  EXPECT_EQ(segments[3].hand_shape, HandShape::Initial);
  EXPECT_EQ(segments[4].hand_shape, HandShape::Initial);
  EXPECT_EQ(segments[4].target_pose, ArmPose{});
  EXPECT_NEAR(left.ready[1], 0.160, 1e-9);
  EXPECT_NEAR(left.ready[3], -0.235, 1e-9);
  // Apply the loaded tracking offset from the 20:21 reach before checking orientation.
  ArmPose predicted = left.ready;
  const ArmPose offset{0.10055, -0.03399, -0.00631, 0.08566, -0.00629, 0.02291, -0.11821};
  for (size_t i = 0; i < predicted.size(); ++i) predicted[i] += offset[i];
  EXPECT_TRUE(left_stop_pose(predicted, 0.01955, 0.01078));
  predicted[3] = 0.0036;
  EXPECT_FALSE(left_stop_pose(predicted, 0.01955, 0.01078));
  EXPECT_FALSE(rejected.load_from_file((root / "left_stop.yaml").string(), rejected, error));
  ASSERT_TRUE(right.load_from_file((root / "grab_pull.yaml").string(), right, error)) << error;
  EXPECT_FALSE(right.left_stop);
  EXPECT_FALSE(right.load_from_file((root / "grab_pull.yaml").string(), right, error, true, true));
}

TEST(GrabPull, ChecksMeasuredLevelAndPalmDirectionRelativeToGravity) {
  const ArmPose previous{-0.8041, -0.1357, 0.0081, 1.0868, 0, 0.0447, 0.0053};
  const auto old = level_reach_angles(previous, 0, 0);
  EXPECT_NEAR(old.forearm, -0.299, 0.002);
  EXPECT_NEAR(old.hand, -0.344, 0.002);
  EXPECT_FALSE(level_palm_down(previous, 0, 0));
  ArmPose measured{-0.66, -0.396, 0.118, 0.647, -1.12, 0, 0};
  EXPECT_TRUE(level_palm_down(measured, 0.016, 0.003));
  EXPECT_FALSE(level_palm_down(measured, 0, 0.12));
  EXPECT_FALSE(level_palm_down(measured, 0.20, 0));
  EXPECT_FALSE(level_palm_down(measured, NAN, 0));
  measured[4] = 0;
  EXPECT_FALSE(level_palm_down(measured, 0, 0));
  measured[4] = 2.02;
  EXPECT_FALSE(level_palm_down(measured, 0, 0));
}

TEST(ArmTrajectoryTest, LowLeftStopRequiresFingersUpAndPalmForward) {
  const ArmPose door{-0.521621, -0.177081, 0.150915, 0.461762, -1.08561, 0.0819097, 0.0599031};
  const double reference = arm_projections(door, 0, 0, -0.2618)[0][3];
  EXPECT_NEAR(reference, -0.273, 0.001);
  ArmPose measured{-0.2935, 0.120, 0.436, -0.0139, 1.4299, -0.350, 1.190};
  EXPECT_NEAR(arm_projections(measured, 0, 0, 0.2618)[0][3], reference, 0.04);
  EXPECT_TRUE(left_stop_pose(measured, 0.017, 0.018));
  EXPECT_FALSE(left_stop_pose(measured, 0.20, 0.018));
  EXPECT_FALSE(left_stop_pose(measured, 0.017, 0.20));
  EXPECT_FALSE(left_stop_pose(measured, NAN, 0));
  EXPECT_FALSE(left_stop_pose(measured, 0, INFINITY));
  measured[6] = 0;
  EXPECT_FALSE(left_stop_pose(measured, 0.017, 0.018));
  measured[6] = NAN;
  EXPECT_FALSE(left_stop_pose(measured, 0, 0));

  ArmPose bent{-0.6591, 0.5029, -0.0896, -0.1802, 1.1372, 0.3357, 0.8199};
  EXPECT_FALSE(left_stop_pose(bent, 0.017, 0.018));
  const ArmPose high{-1.890, 0.290, -0.830, 1.400, 0.500, 0.200, 1.150};
  EXPECT_FALSE(left_stop_pose(high, 0.017, 0.018));
}

TEST(GrabPull, RejectsMissingFingerTelemetryEvenWithFiniteJointAngles) {
  struct Motor {
    int mode_value = 1;
    int mode() const { return mode_value; }
    std::array<int, 2> temperature() const { return {}; }
  };
  std::vector<Motor> motors(20);
  for (size_t i = 16; i < 20; ++i) motors[i].mode_value = 0;
  EXPECT_TRUE(finger_telemetry_present(motors));
  for (size_t i = 3; i <= 5; ++i) motors[i].mode_value = 0;
  EXPECT_FALSE(finger_telemetry_present(motors));
  motors.resize(16);
  EXPECT_FALSE(finger_telemetry_present(motors));
}
