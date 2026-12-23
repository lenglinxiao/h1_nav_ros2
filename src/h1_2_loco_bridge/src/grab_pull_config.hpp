#ifndef H1_2_LOCO_BRIDGE_GRAB_PULL_CONFIG_HPP_
#define H1_2_LOCO_BRIDGE_GRAB_PULL_CONFIG_HPP_

#include <fstream>
#include <map>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include "arm_trajectory.hpp"

namespace h1_2_grab_pull {

using namespace h1_2_arm_trajectory;

// 简单的YAML解析器（仅支持本配置文件格式）
class SimpleYamlParser {
public:
  explicit SimpleYamlParser(const std::string& content) {
    parse(content);
  }

  bool has(const std::string& key) const {
    return values_.find(key) != values_.end();
  }

  std::string get_string(const std::string& key, const std::string& default_value = "") const {
    auto it = values_.find(key);
    return (it != values_.end()) ? it->second : default_value;
  }

  double get_double(const std::string& key, double default_value = 0.0) const {
    auto it = values_.find(key);
    if (it == values_.end()) return default_value;
    try {
      size_t used;
      const double value = std::stod(it->second, &used);
      if (used == it->second.size()) return value;
    } catch (...) {
      // 非法值交给加载器统一拒绝。
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  std::vector<double> get_double_array(const std::string& key) const {
    auto it = values_.find(key);
    if (it == values_.end()) return {};
    return parse_double_array(it->second);
  }

private:
  void parse(const std::string& content) {
    std::istringstream stream(content);
    std::string line;
    std::vector<std::string> section_stack;  // 支持多层嵌套

    while (std::getline(stream, line)) {
      // 移除注释
      size_t comment_pos = line.find('#');
      if (comment_pos != std::string::npos) {
        line = line.substr(0, comment_pos);
      }

      // 保存原始行用于计算缩进
      std::string original_line = line;

      // 去除前后空格
      line = trim(line);
      if (line.empty()) continue;

      // 计算缩进级别（每2个空格为一级）
      size_t indent = 0;
      for (size_t i = 0; i < original_line.size() && original_line[i] == ' '; ++i) {
        indent++;
      }
      size_t indent_level = indent / 2;

      // 检查是否是section（以冒号结尾）
      if (line.back() == ':') {
        std::string section_name = line.substr(0, line.size() - 1);

        // 调整section栈到当前缩进级别
        while (section_stack.size() > indent_level) {
          section_stack.pop_back();
        }

        // 添加新section
        section_stack.push_back(section_name);
        continue;
      }

      // 解析键值对
      size_t colon_pos = line.find(':');
      if (colon_pos != std::string::npos) {
        std::string key = trim(line.substr(0, colon_pos));
        std::string value = trim(line.substr(colon_pos + 1));

        // 去除引号
        if (!value.empty() && value.front() == '"' && value.back() == '"') {
          value = value.substr(1, value.size() - 2);
        }

        // 构建完整路径
        std::string full_key = key;
        if (!section_stack.empty()) {
          full_key = "";
          for (size_t i = 0; i < section_stack.size(); ++i) {
            if (i > 0) full_key += ".";
            full_key += section_stack[i];
          }
          full_key += "." + key;
        }

        values_[full_key] = value;
      }
    }
  }

  std::string trim(const std::string& str) const {
    size_t first = str.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    size_t last = str.find_last_not_of(" \t\r\n");
    return str.substr(first, last - first + 1);
  }

  std::vector<double> parse_double_array(const std::string& str) const {
    std::vector<double> result;
    std::string cleaned = str;

    // 移除方括号
    if (!cleaned.empty() && cleaned.front() == '[') cleaned = cleaned.substr(1);
    if (!cleaned.empty() && cleaned.back() == ']') cleaned.pop_back();

    std::istringstream stream(cleaned);
    std::string token;
    while (std::getline(stream, token, ',')) {
      token = trim(token);
      try {
        size_t used;
        const double value = std::stod(token, &used);
        if (used != token.size() || !std::isfinite(value)) return {};
        result.push_back(value);
      } catch (...) {
        return {};
      }
    }
    return result;
  }

  std::map<std::string, std::string> values_;
};

// 配置加载器
struct GrabPullConfig {
  TrajectoryConfig trajectory_config;
  ArmPose ready{};
  bool left_stop = false;

  // 加载配置文件
  static bool load_from_file(const std::string& file_path, GrabPullConfig& config,
                             std::string& error, bool require_reach = true,
                             bool left_stop = false) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
      error = "Failed to open config file: " + file_path;
      return false;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    SimpleYamlParser parser(content);

    // 加载时间参数
    config.trajectory_config.control_period = parser.get_double("timing.control_period", 0.02);
    config.trajectory_config.takeover_duration = parser.get_double("timing.takeover_duration", 1.0);
    config.trajectory_config.handback_duration = parser.get_double("timing.handback_duration", 2.0);
    config.trajectory_config.abort_handback_duration = parser.get_double("timing.abort_handback_duration", 1.0);

    // 加载速度限制
    config.trajectory_config.max_joint_velocity = parser.get_double("limits.max_joint_velocity", 0.5);

    auto& trajectory = config.trajectory_config;
    for (double value : {trajectory.control_period, trajectory.takeover_duration,
                         trajectory.handback_duration, trajectory.abort_handback_duration,
                         trajectory.max_joint_velocity}) {
      if (!std::isfinite(value) || value <= 0.0) {
        error = "Timing and velocity must be positive and finite";
        return false;
      }
    }

    auto load_gains = [&](const std::string& prefix, auto& gains) {
      for (const std::string field : {"kp", "kd", "tau_ff"}) {
        const auto key = prefix + "." + field;
        if (!parser.has(key)) continue;
        const auto values = parser.get_double_array(key);
        if (values.size() != gains.size()) {
          error = "Expected seven finite values for " + key;
          return false;
        }
        for (size_t i = 0; i < gains.size(); ++i) {
          if (field == "kp") gains[i].kp = values[i];
          else if (field == "kd") gains[i].kd = values[i];
          else gains[i].tau_ff = values[i];
        }
      }
      return true;
    };
    if (!load_gains("right_arm_gains", trajectory.right_arm_gains) ||
        !load_gains("left_arm_gains", trajectory.left_arm_gains)) return false;

    auto& waist = trajectory.waist_gains;
    waist.kp = parser.get_double("waist_gains.kp", 200.0);
    waist.kd = parser.get_double("waist_gains.kd", 2.0);
    waist.tau_ff = parser.get_double("waist_gains.tau_ff", 0.0);
    if (!std::isfinite(waist.kp) || !std::isfinite(waist.kd) || !std::isfinite(waist.tau_ff)) {
      error = "Expected finite waist gains";
      return false;
    }

    // 点动、举臂和已保存的手臂任务只复用轨迹参数。
    if (!require_reach) return true;
    if (trajectory.control_period < 0.001 || trajectory.control_period > 0.05 ||
        trajectory.takeover_duration > 2.0 || trajectory.handback_duration > 2.0 ||
        trajectory.abort_handback_duration > 2.0) {
      error = "Control period or handover duration outside supported range";
      return false;
    }
    const std::string key = left_stop ? "poses.left_stop.joints" : "poses.ready.joints";
    const auto joints = parser.get_double_array(key);
    if (joints.size() != kArmJoints) {
      error = key + " must contain seven finite joint angles";
      return false;
    }
    if (joints == parser.get_double_array("poses.chest.joints") ||
        joints == std::vector<double>{-0.20, -0.23, 0.90, -0.55, 0.0, 0.0, 0.0}) {
      error = "poses.ready.joints still uses the chest pose";
      return false;
    }
    const auto& limits = left_stop ? trajectory.left_limits : trajectory.limits;
    for (size_t i = 0; i < joints.size(); ++i) {
      if (joints[i] < limits.lower[i] || joints[i] > limits.upper[i]) {
        error = key + " outside arm limits at index " + std::to_string(i);
        return false;
      }
    }
    config.left_stop = left_stop;
    std::copy(joints.begin(), joints.end(), config.ready.begin());
    return true;
  }

  std::vector<MotionSegment> motion_sequence(const ArmPose& initial) const {
    auto segment = [](const ArmPose& target, double seconds, HandShape hand) {
      MotionSegment result;
      result.target_pose = target;
      result.nominal_duration = seconds;
      result.hand_shape = hand;
      return result;
    };
    if (left_stop) {
      return {segment(ready, 1.5, HandShape::None),
              segment(ready, 1.7, HandShape::Open),
              segment(ready, 2.0, HandShape::Fist),
              segment(ready, 2.0, HandShape::Initial),
              segment(initial, 1.5, HandShape::Initial)};
    }
    return {segment(ready, 1.5, HandShape::None),
            segment(ready, 1.7, HandShape::Open),
            segment(ready, 2.0, HandShape::Fist),
            segment(initial, 1.5, HandShape::Fist)};
  }
};

}  // namespace h1_2_grab_pull

#endif  // H1_2_LOCO_BRIDGE_GRAB_PULL_CONFIG_HPP_
