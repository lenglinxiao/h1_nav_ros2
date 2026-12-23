#ifndef H1_2_LOCO_BRIDGE_ARM_TEACH_HPP_
#define H1_2_LOCO_BRIDGE_ARM_TEACH_HPP_

#include <array>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "arm_trajectory.hpp"

namespace h1_2_arm_teach {

using h1_2_arm_trajectory::ArmPose;
using h1_2_arm_trajectory::JointLimits;

enum class CommandType { Enable, SelectPose, SelectSide, Jog, SavePose, Show, Quit, Help, Play, Invalid };

struct Command {
  CommandType type{CommandType::Invalid};
  std::string pose_name;
  int joint_index{-1};
  double delta{0.0};
  std::string error;
  int command_id{0};
  ArmPose expected_start{};
  std::vector<h1_2_arm_trajectory::MotionSegment> segments{};
  // Empty for legacy play. Each play_hands point carries left, then right.
  std::vector<std::array<h1_2_arm_trajectory::HandShape, 2>> hands{};
  std::string side{"right"};
};

using PoseMap = std::map<std::string, ArmPose>;

inline bool is_pose_name(const std::string& name) {
  return name == "chest" || name == "ready" || name == "pull_back";
}

inline Command parse_command(const std::string& line) {
  std::istringstream input(line);
  std::string verb;
  input >> verb;
  if (verb.empty()) return {CommandType::Invalid, {}, -1, 0.0, "empty command"};

  std::string extra;
  if (verb == "enable" || verb == "show" || verb == "quit" || verb == "help") {
    if (input >> extra) return {CommandType::Invalid, {}, -1, 0.0, "unexpected argument"};
    if (verb == "enable") return {CommandType::Enable, {}, -1, 0.0, {}};
    if (verb == "show") return {CommandType::Show, {}, -1, 0.0, {}};
    if (verb == "quit") return {CommandType::Quit, {}, -1, 0.0, {}};
    return {CommandType::Help, {}, -1, 0.0, {}};
  }

  if (verb == "select" || verb == "save") {
    if (verb == "save") {
      if (input >> extra) return {CommandType::Invalid, {}, -1, 0.0, "save takes no arguments"};
      return {CommandType::SavePose, {}, -1, 0.0, {}};
    }
    std::string name;
    if (!(input >> name) || (input >> extra) || !is_pose_name(name))
      return {CommandType::Invalid, {}, -1, 0.0, "expected chest, ready, or pull_back"};
    return {CommandType::SelectPose, name, -1, 0.0, {}};
  }

  if (verb == "side") {
    std::string side;
    if (!(input >> side) || (input >> extra) || (side != "left" && side != "right"))
      return {CommandType::Invalid, {}, -1, 0.0, "expected side left or right"};
    Command command{CommandType::SelectSide, {}, -1, 0.0, {}};
    command.side = side;
    return command;
  }

  if (verb == "play" || verb == "play_hands") {
    Command command;
    std::string id, count_token;
    auto positive_integer = [](const std::string& value) {
      return !value.empty() && value[0] != '0' &&
          value.find_first_not_of("0123456789") == std::string::npos;
    };
    if (!(input >> id >> count_token) || !positive_integer(id) || !positive_integer(count_token))
      return {CommandType::Invalid, {}, -1, 0.0, "invalid play id or count"};
    int count = 0;
    try { command.command_id = std::stoi(id); count = std::stoi(count_token); }
    catch (const std::exception&) { return {CommandType::Invalid, {}, -1, 0.0, "invalid play id or count"}; }
    if (count < 1 || count > 64) return {CommandType::Invalid, {}, -1, 0.0, "invalid play count"};
    if (input >> std::ws && (input.peek() == 'l' || input.peek() == 'r')) {
      std::string side;
      if (!(input >> side) || (side != "left" && side != "right"))
        return {CommandType::Invalid, {}, -1, 0.0, "invalid play side"};
      command.side = side;
    }
    for (double& value : command.expected_start)
      if (!(input >> value) || !std::isfinite(value))
        return {CommandType::Invalid, {}, -1, 0.0, "invalid play start"};
    for (int i = 0; i < count; ++i) {
      h1_2_arm_trajectory::MotionSegment segment;
      if (!(input >> segment.nominal_duration) || !std::isfinite(segment.nominal_duration) ||
          segment.nominal_duration < 0.1 || segment.nominal_duration > 30.0)
        return {CommandType::Invalid, {}, -1, 0.0, "invalid play duration"};
      for (double& value : segment.target_pose)
        if (!(input >> value) || !std::isfinite(value))
          return {CommandType::Invalid, {}, -1, 0.0, "invalid play target"};
      if (verb == "play_hands") {
        using h1_2_arm_trajectory::HandShape;
        std::array<HandShape, 2> hands{};
        for (auto& shape : hands) {
          std::string token;
          if (!std::isspace(input.peek()) || !(input >> token))
            return {CommandType::Invalid, {}, -1, 0.0, "missing hand shape"};
          if (token == "none") shape = HandShape::None;
          else if (token == "open") shape = HandShape::Open;
          else if (token == "fist") shape = HandShape::Fist;
          else if (token == "release") shape = HandShape::Initial;
          else return {CommandType::Invalid, {}, -1, 0.0, "invalid hand shape"};
        }
        command.hands.push_back(hands);
      }
      command.segments.push_back(segment);
    }
    if (input >> extra) return {CommandType::Invalid, {}, -1, 0.0, "unexpected play argument"};
    command.type = CommandType::Play;
    return command;
  }

  if (verb == "jog") {
    std::string side = "right";
    std::string token;
    if (!(input >> token))
      return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
    if (token == "left" || token == "right") {
      side = token;
      if (!(input >> token))
        return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
    }
    int one_based_joint = 0;
    std::string direction;
    try { one_based_joint = std::stoi(token); }
    catch (const std::exception&) {
      return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
    }
    if (!(input >> direction) ||
        one_based_joint < 1 || one_based_joint > static_cast<int>(ArmPose{}.size()) ||
        (direction != "+" && direction != "-"))
      return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
    int command_id = 0;
    if (input >> extra) {
      const bool numeric = !extra.empty() && extra[0] != '0' &&
                           extra.find_first_not_of("0123456789") == std::string::npos;
      std::string trailing;
      if (!numeric || (input >> trailing))
        return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
      try {
        command_id = std::stoi(extra);
      } catch (const std::exception&) {
        return {CommandType::Invalid, {}, -1, 0.0, "usage: jog <1-7> <+|-> [id]"};
      }
    }
    Command command{CommandType::Jog, {}, one_based_joint - 1, direction == "+" ? 0.05 : -0.05, {}};
    command.command_id = command_id;
    command.side = side;
    return command;
  }

  return {CommandType::Invalid, {}, -1, 0.0, "unknown command"};
}

inline ArmPose jog_target(const ArmPose& current, int joint_index, double delta,
                          const JointLimits& limits) {
  ArmPose result = current;
  if (joint_index < 0 || joint_index >= static_cast<int>(result.size())) return result;
  if (!std::isfinite(delta)) return result;
  result[joint_index] = h1_2_arm_trajectory::clamp_joint(
      result[joint_index] + delta, limits.lower[joint_index], limits.upper[joint_index]);
  return result;
}

inline bool pose_within_limits(const ArmPose& pose, const JointLimits& limits) {
  for (size_t i = 0; i < pose.size(); ++i) {
    if (!std::isfinite(pose[i]) || pose[i] < limits.lower[i] || pose[i] > limits.upper[i]) return false;
  }
  return true;
}

inline bool poses_near(const ArmPose& a, const ArmPose& b, double tolerance = 0.025) {
  for (size_t i = 0; i < a.size(); ++i)
    if (!std::isfinite(a[i]) || !std::isfinite(b[i]) || std::abs(a[i] - b[i]) > tolerance) return false;
  return true;
}

inline std::string serialize_pose_fragment(const PoseMap& poses) {
  std::ostringstream output;
  output << std::setprecision(15) << "poses:\n";
  for (const auto& [name, joints] : poses) {
    if (!is_pose_name(name)) continue;
    output << "  " << name << ":\n    joints: [";
    for (size_t i = 0; i < joints.size(); ++i) {
      if (i != 0) output << ", ";
      output << joints[i];
    }
    output << "]\n";
  }
  return output.str();
}

}  // namespace h1_2_arm_teach

#endif  // H1_2_LOCO_BRIDGE_ARM_TEACH_HPP_
