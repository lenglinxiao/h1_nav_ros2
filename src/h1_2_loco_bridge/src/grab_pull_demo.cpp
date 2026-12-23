// 右臂前伸、Dex5 开合、握合收臂
// 用于挂吊架测试和示教，不依赖守护进程
// 编译: 在CMakeLists.txt中添加此目标

#include <chrono>
#include <csignal>
#include <array>
#include <fstream>
#include <filesystem>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <string>
#include <unistd.h>
#include <thread>

#include "unitree/robot/channel/channel_factory.hpp"
#include "arm_teach.hpp"
#include "teach_hands.hpp"
#include "arm_gesture_player.hpp"
#include "grab_pull_config.hpp"

namespace {
volatile std::sig_atomic_t running = 1;

void handle_signal(int) {
  running = 0;
}
}  // namespace

void print_usage(const char* prog_name) {
  std::cout << "Usage: " << prog_name << " [options]\n"
            << "Options:\n"
            << "  --config <path>           Path to grab_pull.yaml config file\n"
            << "  --network-interface <if>  Network interface for DDS\n"
            << "  --domain-id <id>          DDS domain ID (default: 0)\n"
            << "  --no-play                 Load config and check, but don't play\n"
            << "  --left-stop               Play the left-arm stop gesture from left_stop.yaml\n"
            << "  --teach                   Start read-only arm teaching mode\n"
            << "  --teach-enable-on-start   Initialize arm_sdk output at startup (Web-managed restart only)\n"
            << "  --teach-side <side>       Select left or right arm (default: right)\n"
            << "  --teach-pose <name>       Select chest, ready, or pull_back (default: ready)\n"
            << "  --teach-output <path>     Save taught pose YAML fragment (default: taught_arm_poses.yaml)\n"
            << "  --teach-generation <id>   Process generation echoed in TEACH_STATE\n"
            << "  --help                    Show this help\n"
            << std::endl;
}

void print_pose(const std::string& label, const h1_2_arm_trajectory::ArmPose& pose) {
  std::cout << label << " [rad]: [";
  for (size_t i = 0; i < pose.size(); ++i) {
    if (i != 0) std::cout << ", ";
    std::cout << pose[i];
  }
  std::cout << "]\n";
}

bool save_taught_poses(const std::string& path, const h1_2_arm_teach::PoseMap& poses) {
  const std::string temporary_path = path + ".tmp";
  std::ofstream output(temporary_path, std::ios::trunc);
  if (!output) return false;
  output << h1_2_arm_teach::serialize_pose_fragment(poses);
  output.close();
  if (!output) return false;
  std::error_code error;
  std::filesystem::rename(temporary_path, path, error);
  return !error;
}

bool load_taught_poses(
    const std::string& path,
    h1_2_arm_teach::PoseMap& poses,
    const h1_2_arm_trajectory::JointLimits& limits) {
  std::ifstream input(path);
  if (!input) return false;
  std::stringstream content;
  content << input.rdbuf();
  h1_2_grab_pull::SimpleYamlParser parser(content.str());
  bool found_pose = false;
  for (const std::string& name : {"chest", "ready", "pull_back"}) {
    const auto values = parser.get_double_array("poses." + name + ".joints");
    if (values.empty()) continue;
    if (values.size() != h1_2_arm_trajectory::kArmJoints) return false;
    h1_2_arm_trajectory::ArmPose pose{};
    std::copy(values.begin(), values.end(), pose.begin());
    if (!h1_2_arm_teach::pose_within_limits(pose, limits)) return false;
    poses[name] = pose;
    found_pose = true;
  }
  return found_pose;
}

int run_teach_mode(
    h1_2_arm_gesture::ArmGesturePlayer& player,
    const h1_2_grab_pull::GrabPullConfig& config,
    const std::string& output_path,
    bool enable_output_at_start,
    const std::string& initial_pose_name,
    std::string teach_side,
    int generation) {
  using namespace h1_2_arm_trajectory;
  using namespace h1_2_arm_teach;
  std::cout << std::unitbuf;

  const auto& trajectory = config.trajectory_config;
  if (!std::isfinite(trajectory.control_period) || trajectory.control_period <= 0.0 ||
      !std::isfinite(trajectory.max_joint_velocity) || trajectory.max_joint_velocity <= 0.0 ||
      !std::isfinite(trajectory.takeover_duration) || trajectory.takeover_duration <= 0.0 ||
      !std::isfinite(trajectory.handback_duration) || trajectory.handback_duration <= 0.0) {
    std::cerr << "Teaching config has invalid timing or velocity limits.\n";
    return 1;
  }
  std::error_code filesystem_error;
  const bool output_exists = std::filesystem::exists(output_path, filesystem_error);
  if (filesystem_error || (output_exists && !enable_output_at_start)) {
    std::cerr << "Pose output already exists or cannot be checked: " << output_path
              << ". Choose a new --teach-output path.\n";
    return 1;
  }

  PoseMap saved_poses;
  if (output_exists && !load_taught_poses(output_path, saved_poses, trajectory.limits)) {
    std::cerr << "Existing pose output is invalid; refusing to overwrite: " << output_path << "\n";
    return 1;
  }

  ArmPose target_right{}, target_left{};
  double held_waist = 0.0;
  if (!player.latest_arm_pose(target_right, target_left, held_waist) ||
      player.state_age_seconds() > 0.1 ||
      !pose_within_limits(target_right, trajectory.limits) ||
      !pose_within_limits(target_left, trajectory.left_limits) || !std::isfinite(held_waist)) {
    std::cerr << "No fresh valid arm state; teaching remains read-only.\n";
    return 1;
  }

  auto moving_left = [&]() { return teach_side == "left"; };
  auto active_target = [&]() -> ArmPose& { return moving_left() ? target_left : target_right; };
  auto held_target = [&]() -> ArmPose& { return moving_left() ? target_right : target_left; };
  auto active_limits = [&]() -> const auto& {
    return moving_left() ? trajectory.left_limits : trajectory.limits;
  };
  std::cout << (enable_output_at_start
                    ? "Arm teach output is starting after publisher initialization.\n"
                    : "Arm teach mode is read-only. No arm_sdk commands are sent yet.\n")
            << "Arm order: 1 shoulder_pitch, 2 shoulder_roll, 3 shoulder_yaw, 4 elbow, "
            << "5 wrist_roll, 6 wrist_pitch, 7 wrist_yaw.\n";
  print_pose("Initial selected-arm target", active_target());
  if (enable_output_at_start) {
    std::cout << "arm_sdk publisher initialized; settling for 3 seconds before output.\n";
    for (int second = 3; second > 0 && running; --second) {
      std::cout << second << "...\n";
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    if (!running) return 0;
  } else {
    std::cout << "Type 'enable' to start arm_sdk output; 'help' lists teach commands.\n";
  }

  std::string selected_pose = h1_2_arm_teach::is_pose_name(initial_pose_name) ? initial_pose_name : "ready";
  std::uint64_t state_seq = 0;
  std::string motion = "idle";
  int active_command_id = 0;
  std::string command_phase;
  std::string command_kind;
  bool playing = false;
  std::vector<MotionSegment> play_segments;
  TeachHands hands;
  hands.observe();
  std::vector<HandPair> play_hands;
  size_t point_index = 0;
  auto play_started = std::chrono::steady_clock::now();
  bool input_overflow = false;
  std::string command_reason;
  std::string input_buffer;
  std::array<char, 256> input_chunk{};
  std::vector<FrameCommand> motion_frames;
  size_t motion_index = 0;
  bool enabled = enable_output_at_start;
  bool quitting = false;
  double weight = 0.0;
  auto enable_time = std::chrono::steady_clock::now();
  auto next_tick = std::chrono::steady_clock::now();
  auto last_status_time = next_tick;
  const auto period = std::chrono::duration<double>(config.trajectory_config.control_period);
  TrajectoryGenerator generator(config.trajectory_config);
  auto left_trajectory = config.trajectory_config;
  left_trajectory.limits = left_trajectory.left_limits;
  TrajectoryGenerator left_generator(left_trajectory);
  auto make_frames = [&](const ArmPose& start, const MotionSegment& segment) {
    const auto& gen = moving_left() ? left_generator : generator;
    return gen.generate_segment(start, held_target(), held_waist, segment);
  };

  auto show_state = [&]() {
    ArmPose actual_right{}, actual_left{};
    double actual_waist = 0.0;
    if (player.latest_arm_pose(actual_right, actual_left, actual_waist)) {
      const auto& shown_target = moving_left() ? target_left : target_right;
      const auto& shown_actual = moving_left() ? actual_left : actual_right;
      print_pose("Command target", shown_target);
      print_pose("LowState actual", shown_actual);
      std::cout << "LowState age: " << player.state_age_seconds() << " s\n";
      std::cout << "TEACH_STATE {\"enabled\":" << (enabled ? "true" : "false")
                << ",\"generation\":" << generation
                << ",\"seq\":" << ++state_seq
                << ",\"motion\":\"" << motion << "\""
                << ",\"command_id\":" << active_command_id
                << ",\"command_phase\":\"" << command_phase << "\""
                << ",\"command_kind\":\"" << command_kind << "\""
                << ",\"point_index\":" << point_index
                << ",\"command_reason\":\"" << command_reason << "\""
                << ",\"weight\":" << weight << ",\"selected_pose\":\"" << selected_pose
                << "\",\"side\":\"" << teach_side
                << "\",\"target\":[";
      for (size_t i = 0; i < shown_target.size(); ++i) {
        if (i) std::cout << ",";
        std::cout << shown_target[i];
      }
      std::cout << "],\"actual\":[";
      for (size_t i = 0; i < shown_actual.size(); ++i) {
        if (i) std::cout << ",";
        std::cout << shown_actual[i];
      }
      std::cout << "],\"state_age\":" << player.state_age_seconds()
                << ",\"saved_poses\":[";
      size_t index = 0;
      for (const auto& [name, _] : saved_poses) {
        if (index++) std::cout << ",";
        std::cout << "\"" << name << "\"";
      }
      std::cout << "]}\n";
    }
  };

  auto handle_line = [&](const std::string& line) {
    const Command command = parse_command(line);
    switch (command.type) {
      case CommandType::Enable:
        if (enabled) {
          std::cout << "Output is already enabled.\n";
          break;
        }
        if (!player.latest_arm_pose(target_right, target_left, held_waist) ||
            player.state_age_seconds() > 0.1 ||
            !pose_within_limits(target_right, trajectory.limits) ||
            !pose_within_limits(target_left, trajectory.left_limits) || !std::isfinite(held_waist)) {
          std::cout << "Refusing output: LowState is stale or arm positions are invalid.\n";
          break;
        }
        if (!player.enable_arm_output()) {
          std::cerr << player.last_error() << "\n";
          break;
        }
        enabled = true;
        weight = 0.0;
        enable_time = std::chrono::steady_clock::now();
        std::cout << "arm_sdk output enabled; weight ramps up over "
                  << config.trajectory_config.takeover_duration << " s.\n";
        break;
      case CommandType::SelectSide:
        if (playing || !motion_frames.empty()) {
          std::cout << "Wait for the current motion to finish before switching arms.\n";
          break;
        }
        teach_side = command.side;
        std::cout << "Selected arm: " << teach_side << "\n";
        break;
      case CommandType::SelectPose:
        if (playing || !motion_frames.empty()) {
          std::cout << "Wait for the current jog to finish before selecting a pose.\n";
          break;
        }
        selected_pose = command.pose_name;
        std::cout << "Selected pose: " << selected_pose << "\n";
        break;
      case CommandType::Jog: {
        if (playing) { std::cout << "Play is active.\n"; break; }
        command_kind = "jog";
        active_command_id = command.command_id;
        auto reject_jog = [&](const char* reason) {
          motion = "idle";
          command_phase = "rejected";
          command_reason = reason;
        };
        if (!enabled) {
          reject_jog("disabled");
          std::cout << "Output is disabled; type 'enable' before jogging.\n";
          break;
        }
        if (weight < 1.0 || !motion_frames.empty()) {
          reject_jog("busy");
          std::cout << "Wait for takeover or the current jog to finish.\n";
          break;
        }
        if (player.state_age_seconds() > 0.1) {
          reject_jog("stale");
          std::cout << "LowState is stale; jog rejected.\n";
          break;
        }
        if (command.side != teach_side) {
          reject_jog("invalid");
          std::cout << "Jog side does not match the selected arm.\n";
          break;
        }
        const auto next = jog_target(active_target(), command.joint_index, command.delta,
                                     active_limits());
        if (next == active_target()) {
          reject_jog("limit");
          std::cout << "Joint is already at that limit.\n";
          break;
        }
        command_phase = "accepted";
        command_reason.clear();
        motion = "moving";
        MotionSegment segment;
        segment.target_pose = next;
        segment.nominal_duration = config.trajectory_config.control_period;
        segment.hand_shape = HandShape::None;
        motion_frames = make_frames(active_target(), segment);
        motion_index = 0;
        std::cout << "Jogging joint " << command.joint_index + 1 << " by "
                  << command.delta << " rad.\n";
        break;
      }
      case CommandType::Play: {
        if (playing || !motion_frames.empty()) { std::cout << "Motion is busy.\n"; break; }
        active_command_id = command.command_id;
        command_kind = "play";
        command_phase = "rejected";
        command_reason.clear();
        ArmPose actual{}, left{};
        double waist = 0.0;
        std::chrono::steady_clock::time_point received;
        const auto now = std::chrono::steady_clock::now();
        if (!enabled) command_reason = "disabled";
        else if (weight < 1.0) command_reason = "busy";
        else if (!player.latest_arm_snapshot(actual, left, waist, received) ||
                 std::chrono::duration<double>(now - received).count() > 0.1 ||
                 !pose_within_limits(actual, trajectory.limits) ||
                 !pose_within_limits(left, trajectory.left_limits) || !std::isfinite(waist)) command_reason = "stale_or_invalid";
        else {
          teach_side = command.side;
          if (!pose_within_limits(command.expected_start, active_limits()) ||
              !poses_near(active_target(), command.expected_start, 0.00001)) {
            command_reason = "start_drift";
          } else {
            double total = 3.0 * std::count_if(command.hands.begin(), command.hands.end(), has_hand_action);
            ArmPose previous = moving_left() ? left : actual;
            for (const auto& segment : command.segments) {
              if (!pose_within_limits(segment.target_pose, active_limits())) { command_reason = "limit"; break; }
              total += generator.compute_actual_duration(previous, segment.target_pose, segment.nominal_duration);
              previous = segment.target_pose;
            }
            if (command_reason.empty() && (!std::isfinite(total) || total > 60.0 ||
                trajectory.control_period > 0.05 || trajectory.control_period < 0.001)) command_reason = "duration_or_period";
            if (command_reason.empty() && hands.begin(command.hands, command_reason)) {
              active_target() = moving_left() ? left : actual;
              play_hands = command.hands;
              playing = true;
              play_segments = command.segments;
              point_index = 0;
              play_started = now;
              motion_frames = make_frames(active_target(), play_segments[0]);
              motion_index = 0;
              motion = "moving";
              command_phase = "accepted";
            }
          }
        }
        break;
      }
      case CommandType::SavePose:
        if (playing || !motion_frames.empty()) {
          std::cout << "Wait for the current jog to finish before saving.\n";
          break;
        }
        {
          const auto old_pose = saved_poses.find(selected_pose);
          const bool had_old_pose = old_pose != saved_poses.end();
          const ArmPose previous_pose = had_old_pose ? old_pose->second : ArmPose{};
          saved_poses[selected_pose] = active_target();
          if (!save_taught_poses(output_path, saved_poses)) {
            if (had_old_pose) saved_poses[selected_pose] = previous_pose;
            else saved_poses.erase(selected_pose);
            std::cerr << "Could not write taught poses to " << output_path << "\n";
            break;
          }
          std::cout << "Saved commanded target as '" << selected_pose << "' to "
                    << output_path << ". Compare it with the displayed LowState actual pose.\n";
          break;
        }
      case CommandType::Show:
        show_state();
        break;
      case CommandType::Quit:
        quitting = true;
        break;
      case CommandType::Help:
        std::cout << "Commands: enable; side left|right; select chest|ready|pull_back; jog 1-7 +|-; "
                  << "save; show; quit. Each jog is 0.05 rad, "
                  << "slewed at the configured joint velocity. Optional id is echoed in TEACH_STATE.\n";
        break;
      case CommandType::Invalid:
        std::cout << "Invalid command: " << command.error << ". Type 'help'.\n";
        break;
    }
    show_state();
  };

  show_state();

  while (running && !quitting) {
    pollfd input_fd{STDIN_FILENO, POLLIN, 0};
    const int ready = ::poll(&input_fd, 1, 0);
    if (ready > 0 && (input_fd.revents & (POLLHUP | POLLERR))) {
      quitting = true;
    } else if (ready > 0 && (input_fd.revents & POLLIN)) {
      const ssize_t count = ::read(STDIN_FILENO, input_chunk.data(), input_chunk.size());
      if (count > 0) {
        for (ssize_t i = 0; i < count; ++i) {
          const char ch = input_chunk[static_cast<size_t>(i)];
          if (ch == '\n') {
            if (!input_overflow) handle_line(input_buffer);
            else std::cout << "Invalid command: line too long.\n";
            input_buffer.clear();
            input_overflow = false;
            if (quitting) break;
          } else if (ch != '\r' && !input_overflow) {
            if (input_buffer.size() < 16384) input_buffer.push_back(ch);
            else { input_buffer.clear(); input_overflow = true; }
          }
        }
      } else if (count == 0) {
        quitting = true;
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (enabled && !quitting && player.state_age_seconds() <= 0.1) {
      const auto previous_command = active_target();
      bool final_play_frame = false;
      if (weight < 1.0) {
        const double ramp_duration = std::max(config.trajectory_config.takeover_duration, 0.02);
        weight = std::min(1.0, std::chrono::duration<double>(now - enable_time).count() / ramp_duration);
      }
      if (motion_index < motion_frames.size() && weight >= 1.0) {
        active_target() = motion_frames[motion_index++].right_arm;
        if (motion_index == motion_frames.size() && playing) {
          motion_frames.clear();
          motion_index = 0;
        } else if (motion_index == motion_frames.size()) {
          motion_frames.clear();
          motion_index = 0;
          motion = "idle";
          command_phase = "complete";
          command_reason.clear();
          std::cout << "Jog complete.\n";
          show_state();
        }
      }
      bool arm_at_point = false;
      if (playing) {
        ArmPose actual{}, left{};
        double waist = 0.0;
        std::chrono::steady_clock::time_point received;
        const bool valid = player.latest_arm_snapshot(actual, left, waist, received) &&
            std::chrono::duration<double>(now - received).count() <= 0.1 &&
            pose_within_limits(actual, trajectory.limits) && pose_within_limits(left, trajectory.left_limits) &&
            std::isfinite(waist);
        arm_at_point = valid && near_pose(moving_left() ? left : actual, active_target()) &&
            near_pose(moving_left() ? actual : left, held_target());
        if (!valid) command_reason = "stale_or_invalid";
        else if (std::chrono::duration<double>(now - play_started).count() > 60.0) command_reason = "timeout";
        else hands.fresh(command_reason);
        if (!command_reason.empty()) {
          command_phase = "fault";
          active_target() = previous_command;
          quitting = true;
        }
      }
      if (!quitting && running) {
        if (!player.publish_teaching_frame(target_right, target_left, held_waist, weight,
                                           config.trajectory_config)) {
          command_reason = "arm_write_failed";
          command_phase = "fault";
          quitting = true;
        } else if (playing && motion_frames.empty() && running) {
          // Keep the arm at this point until the requested fingers have settled.
          if (play_hands.empty() || !has_hand_action(play_hands[point_index]) ||
              hands.step(play_hands[point_index], arm_at_point, now, command_reason)) {
            ++point_index;
            if (point_index == play_segments.size()) final_play_frame = true;
            else motion_frames = make_frames(active_target(), play_segments[point_index]);
          } else if (!command_reason.empty()) {
            command_phase = "fault";
            quitting = true;
          }
        }
        if (final_play_frame && running) {
          hands.finish();
          playing = false;
          motion = "idle";
          command_phase = "complete";
          command_reason.clear();
          show_state();
        }
      }
      if (now - last_status_time >= std::chrono::seconds(1)) {
        show_state();
        last_status_time = now;
      }
    } else if (enabled && player.state_age_seconds() > 0.1) {
      std::cerr << "LowState became stale; stopping teach output.\n";
      if (playing) { command_phase = "fault"; command_reason = "stale"; }
      quitting = true;
    }

    if (playing) next_tick = std::max(next_tick, std::chrono::steady_clock::now());
    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next_tick);
  }

  hands.finish();
  if (playing && command_phase != "fault") {
    command_phase = "cancelled";
    command_reason = "quit";
  }
  if (enabled) {
    std::cout << "Handing arm_sdk weight back while holding the last commanded target...\n";
    const double start_weight = weight;
    const auto frame_count = static_cast<size_t>(std::ceil(
        config.trajectory_config.handback_duration / config.trajectory_config.control_period));
    const auto handback_start = std::chrono::steady_clock::now();
    for (size_t i = 0; i < frame_count; ++i) {
      const double progress = frame_count <= 1 ? 1.0 : static_cast<double>(i) / (frame_count - 1);
      const double handback_weight = start_weight * (1.0 - progress);
      player.publish_teaching_frame(target_right, target_left, held_waist, handback_weight,
                                    config.trajectory_config);
      std::this_thread::sleep_until(handback_start +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(period * (i + 1)));
    }
    enabled = false;
    weight = 0.0;
    motion = "idle";
    show_state();
  }

  std::cout << "Teaching stopped. Saved poses: " << saved_poses.size()
            << "; output file: " << output_path << "\n";
  return 0;
}

int main(int argc, char** argv) {
  std::string config_path;
  std::string network_interface;
  std::string teach_output_path = "taught_arm_poses.yaml";
  int domain_id = 0;
  bool no_play = false;
  bool left_stop = false;
  bool teach_mode = false;
  bool teach_enable_on_start = false;
  std::string teach_initial_pose = "ready";
  std::string teach_initial_side;
  int teach_generation = 0;

  // 解析参数
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        std::cerr << "Missing value for " << arg << std::endl;
        return nullptr;
      }
      return argv[++i];
    };

    if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      return 0;
    } else if (arg == "--config") {
      const char* val = next();
      if (!val) return 2;
      config_path = val;
    } else if (arg == "--network-interface") {
      const char* val = next();
      if (!val) return 2;
      network_interface = val;
    } else if (arg == "--domain-id") {
      const char* val = next();
      if (!val) return 2;
      domain_id = std::atoi(val);
    } else if (arg == "--no-play") {
      no_play = true;
    } else if (arg == "--left-stop") {
      left_stop = true;
    } else if (arg == "--teach") {
      teach_mode = true;
    } else if (arg == "--teach-enable-on-start") {
      teach_enable_on_start = true;
    } else if (arg == "--teach-side") {
      const char* val = next();
      if (!val) return 2;
      teach_initial_side = val;
      if (teach_initial_side != "left" && teach_initial_side != "right") {
        std::cerr << "--teach-side must be left or right\n";
        return 2;
      }
    } else if (arg == "--teach-pose") {
      const char* val = next();
      if (!val) return 2;
      teach_initial_pose = val;
    } else if (arg == "--teach-output") {
      const char* val = next();
      if (!val) return 2;
      teach_output_path = val;
    } else if (arg == "--teach-generation") {
      const char* val = next();
      if (!val) return 2;
      char* end = nullptr;
      const long parsed = std::strtol(val, &end, 10);
      if (end == val || *end != '\0' || parsed < 0 || parsed > 1000000000L) {
        std::cerr << "--teach-generation must be an integer from 0 through 1000000000\n";
        return 2;
      }
      teach_generation = static_cast<int>(parsed);
    } else {
      std::cerr << "Unknown option: " << arg << std::endl;
      print_usage(argv[0]);
      return 2;
    }
  }

  if (config_path.empty()) {
    std::cerr << "Error: --config is required\n" << std::endl;
    print_usage(argv[0]);
    return 2;
  }
  if ((teach_enable_on_start || teach_initial_pose != "ready" || teach_generation != 0 ||
       !teach_initial_side.empty()) && !teach_mode) {
    std::cerr << "--teach-enable-on-start, --teach-side, --teach-pose, and --teach-generation require --teach\n";
    return 2;
  }
  if (left_stop && teach_mode) {
    std::cerr << "--left-stop cannot be combined with --teach\n";
    return 2;
  }
  if (!h1_2_arm_teach::is_pose_name(teach_initial_pose)) {
    std::cerr << "--teach-pose must be chest, ready, or pull_back\n";
    return 2;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  // 加载配置
  std::cout << "Loading config from: " << config_path << std::endl;
  h1_2_grab_pull::GrabPullConfig config;
  std::string error;
  if (!h1_2_grab_pull::GrabPullConfig::load_from_file(config_path, config, error, !teach_mode, left_stop)) {
    std::cerr << "Failed to load config: " << error << std::endl;
    return 1;
  }
  std::cout << "Config loaded successfully" << std::endl;
  std::cout << "  Control period: " << config.trajectory_config.control_period << " s" << std::endl;
  std::cout << "  Max joint velocity: " << config.trajectory_config.max_joint_velocity << " rad/s" << std::endl;
  if (!teach_mode) {
    const h1_2_arm_trajectory::ArmPose initial{0.28, 0.0, 0.0, 0.52, 0.0, 0.0, 0.0};
    const auto sequence = config.motion_sequence(initial);
    auto trajectory = config.trajectory_config;
    if (left_stop) trajectory.limits = trajectory.left_limits;
    h1_2_arm_trajectory::TrajectoryGenerator gen(trajectory);
    print_pose("Reach target", config.ready);
    std::cout << "  Motion segments: " << sequence.size()
              << (left_stop ? " (left stop, open, fist and hold, restore fingers, return)\n"
                            : " (level palm down, open, close and hold, return closed)\n")
              << "  Estimated duration from neutral incl. holds: "
              << gen.compute_total_duration(initial, sequence) + h1_2_arm_trajectory::kGrabHoldTotal + (left_stop ? h1_2_arm_trajectory::kOpenHold : 0) << " s\n";
  }

  if (no_play) {
    std::cout << "Config check complete (--no-play specified)" << std::endl;
    return 0;
  }

  // 初始化DDS
  std::cout << "\nInitializing DDS..." << std::endl;
  unitree::robot::ChannelFactory::Instance()->Init(domain_id, network_interface);

  h1_2_arm_gesture::ArmGesturePlayer player;
  if (!player.init_dds(domain_id, network_interface,
                       !teach_mode || teach_enable_on_start,
                       !teach_mode, left_stop)) {
    std::cerr << "Failed to initialize DDS: " << player.last_error() << std::endl;
    return 1;
  }
  std::cout << "DDS initialized" << std::endl;

  // 等待接收机器人状态
  std::cout << "\nWaiting for robot state..." << std::endl;
  if (!player.wait_for_state(5.0)) {
    std::cerr << "Timeout waiting for robot state: " << player.last_error() << std::endl;
    std::cerr << "Make sure the robot is powered on and connected" << std::endl;
    return 1;
  }
  std::cout << "Robot state received" << std::endl;

  if (teach_mode) {
    const int result = run_teach_mode(
        player, config, teach_output_path, teach_enable_on_start, teach_initial_pose,
        teach_initial_side.empty() ? "right" : teach_initial_side, teach_generation);
    player.shutdown();
    return result;
  }

  std::cout << "\n========================================" << std::endl;
  std::cout << "Ready to play gesture" << std::endl;
  std::cout << "Press Ctrl+C at any time to abort" << std::endl;
  std::cout << "Starting in 3 seconds..." << std::endl;
  std::cout << "========================================\n" << std::endl;

  for (int i = 3; i > 0 && running; --i) {
    std::cout << i << "..." << std::flush;
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  std::cout << std::endl;

  if (!running) {
    std::cout << "Aborted by user" << std::endl;
    return 0;
  }

  // 播放手势
  std::cout << "Playing gesture..." << std::endl;
  auto start_time = std::chrono::steady_clock::now();

  auto result = player.play_grab_pull(config, running);

  auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();

  std::cout << "\n========================================" << std::endl;
  if (result.success()) {
    std::cout << "✓ Gesture command sequence completed" << std::endl;
    std::cout << "  Time elapsed: " << elapsed << " s" << std::endl;
  } else {
    std::cout << "✗ Gesture failed" << std::endl;
    std::cout << "  Error code: " << result.error_code << std::endl;
    std::cout << "  Message: " << result.message << std::endl;
    if (result.was_aborted) {
      std::cout << "  (Playback aborted)" << std::endl;
    }
  }
  std::cout << "========================================" << std::endl;

  return result.success() ? 0 : 1;
}
