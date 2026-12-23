#include <gtest/gtest.h>
#include <limits>

#include "arm_teach.hpp"

using namespace h1_2_arm_teach;

TEST(ArmTeachTest, ParsesOnlySupportedCommands) {
  EXPECT_EQ(parse_command("enable").type, CommandType::Enable);
  EXPECT_EQ(parse_command("select ready").pose_name, "ready");
  const auto jog = parse_command("jog 3 -");
  EXPECT_EQ(jog.type, CommandType::Jog);
  EXPECT_EQ(jog.joint_index, 2);
  EXPECT_DOUBLE_EQ(jog.delta, -0.05);
  EXPECT_EQ(jog.command_id, 0);
  const auto tagged = parse_command("jog 3 - 17");
  EXPECT_EQ(tagged.type, CommandType::Jog);
  EXPECT_EQ(tagged.command_id, 17);
  EXPECT_EQ(parse_command("jog 3 - 0").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("jog 3 - 17 extra").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("save").type, CommandType::SavePose);
  EXPECT_EQ(parse_command("save pull_back").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("jog 8 +").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("jog 2 0.5").type, CommandType::Invalid);
  const auto left = parse_command("jog left 3 - 9");
  EXPECT_EQ(left.type, CommandType::Jog);
  EXPECT_EQ(left.side, "left");
  EXPECT_EQ(left.joint_index, 2);
  EXPECT_EQ(left.command_id, 9);
  EXPECT_EQ(parse_command("side left").type, CommandType::SelectSide);
  EXPECT_EQ(parse_command("side left").side, "left");
  EXPECT_EQ(parse_command("side up").type, CommandType::Invalid);
}

TEST(ArmTeachTest, JogChangesOnlySelectedJointAndClampsToLimits) {
  auto limits = h1_2_arm_trajectory::JointLimits::right_arm_defaults();
  h1_2_arm_trajectory::ArmPose pose{};
  auto result = jog_target(pose, 0, -0.05, limits);
  EXPECT_DOUBLE_EQ(result[0], -0.05);
  for (size_t i = 1; i < pose.size(); ++i) EXPECT_DOUBLE_EQ(result[i], pose[i]);

  pose[0] = limits.lower[0] + 0.02;
  result = jog_target(pose, 0, -0.05, limits);
  EXPECT_DOUBLE_EQ(result[0], limits.lower[0]);

  EXPECT_TRUE(pose_within_limits(result, limits));
  result[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(pose_within_limits(result, limits));
}

TEST(ArmTeachTest, SerializesSavedPosesAsYamlFragment) {
  PoseMap poses;
  poses["ready"] = {1.0, -0.2, 0.3, 0.4, 0.0, 0.1, -0.1};
  const auto yaml = serialize_pose_fragment(poses);
  EXPECT_NE(yaml.find("poses:\n  ready:\n    joints: [1, -0.2, 0.3, 0.4, 0, 0.1, -0.1]"), std::string::npos);
  EXPECT_EQ(serialize_pose_fragment({}), "poses:\n");
}

TEST(ArmTeachTest, PlayProtocolRequiresCompleteBoundedFinitePayload) {
  const std::string start = " 0 0 0 0 0 0 0";
  const std::string point = " 0.1 0 0 0 0 0 0 0";
  const auto parsed = parse_command("play 42 1" + start + point);
  ASSERT_EQ(parsed.type, CommandType::Play);
  ASSERT_EQ(parsed.segments.size(), 1u);
  EXPECT_TRUE(parsed.hands.empty());
  EXPECT_EQ(parsed.command_id, 42);
  EXPECT_EQ(parse_command("play 0 1" + start + point).type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 65" + start + point).type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 1" + start + " 0.09 0 0 0 0 0 0 0").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 1" + start + " 31 0 0 0 0 0 0 0").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 1" + start + " nan 0 0 0 0 0 0 0").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 1" + start + point + " extra").type, CommandType::Invalid);
  EXPECT_EQ(parse_command("play 1 2" + start + point).type, CommandType::Invalid);
  auto bad = parsed.segments[0].target_pose;
  bad[0] = 100;
  EXPECT_FALSE(pose_within_limits(bad, h1_2_arm_trajectory::JointLimits::right_arm_defaults()));
  EXPECT_TRUE(poses_near(parsed.expected_start, parsed.segments[0].target_pose));
  bad[0] = 0.026;
  EXPECT_FALSE(poses_near(parsed.expected_start, bad));
}

TEST(ArmTeachTest, PlayHandsPreservesSideAndPointOrder) {
  using h1_2_arm_trajectory::HandShape;
  const auto parsed = parse_command(
      "play_hands 42 2 0 0 0 0 0 0 0"
      " 1 0 0 0 0 0 0 0 none open"
      " 2 0 0 0 0 0 0 0.5 fist release");
  ASSERT_EQ(parsed.type, CommandType::Play);
  ASSERT_EQ(parsed.command_id, 42);
  ASSERT_EQ(parsed.segments.size(), 2u);
  EXPECT_DOUBLE_EQ(parsed.segments[1].target_pose[6], 0.5);
  ASSERT_EQ(parsed.hands.size(), 2u);
  EXPECT_EQ(parsed.hands[0][0], HandShape::None);
  EXPECT_EQ(parsed.hands[0][1], HandShape::Open);
  EXPECT_EQ(parsed.hands[1][0], HandShape::Fist);
  EXPECT_EQ(parsed.hands[1][1], HandShape::Initial);
  const auto left_play = parse_command(
      "play_hands 7 1 left 0 0 0 0 0 0 0 1 0 0 0 0 0 0 0 none fist");
  ASSERT_EQ(left_play.type, CommandType::Play);
  EXPECT_EQ(left_play.side, "left");
  EXPECT_EQ(left_play.hands[0][1], HandShape::Fist);
}

TEST(ArmTeachTest, RejectsMissingInvalidAndExtraHandFields) {
  const std::string payload = " 1 1 0 0 0 0 0 0 0 1 0 0 0 0 0 0 0";
  for (const auto* tail : {"", " open", "open none", " bad open", " none bad", " release none extra"})
    EXPECT_EQ(parse_command("play_hands" + payload + tail).type, CommandType::Invalid) << tail;
  EXPECT_EQ(parse_command("play" + payload + " none open").type, CommandType::Invalid);
  const auto truncated = parse_command(
      "play_hands 1 2 0 0 0 0 0 0 0 1 0 0 0 0 0 0 0 open fist 2 0 0 0 0 0 0 0 release");
  EXPECT_EQ(truncated.type, CommandType::Invalid);
  EXPECT_TRUE(truncated.hands.empty());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
