#ifndef H1_2_LOCO_BRIDGE_ARM_GESTURE_PLAYER_HPP_
#define H1_2_LOCO_BRIDGE_ARM_GESTURE_PLAYER_HPP_

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <csignal>
#include "dex5_command.hpp"
#include "teach_hands.hpp"
#include "level_reach.hpp"
#include "grab_pull_config.hpp"
#include "unitree/idl/hg/HandState_.hpp"
#include "unitree/idl/hg/LowCmd_.hpp"
#include "unitree/idl/hg/LowState_.hpp"
#include "unitree/idl/hg/HandCmd_.hpp"
#include "unitree/robot/channel/channel_publisher.hpp"
#include "unitree/robot/channel/channel_subscriber.hpp"

namespace h1_2_arm_gesture {

using namespace h1_2_arm_trajectory;

// 播放结果
struct PlaybackResult {
  int error_code;          // 0成功，负数错误
  std::string message;
  bool was_aborted;

  PlaybackResult() : error_code(0), message(""), was_aborted(false) {}
  PlaybackResult(int code, const std::string& msg, bool aborted = false)
    : error_code(code), message(msg), was_aborted(aborted) {}

  bool success() const { return error_code == 0; }
};

// 手势播放器（单线程使用）
class ArmGesturePlayer {
public:
  ArmGesturePlayer()
    : state_received_(false),
      abort_requested_(false),
      stopping_(false) {}

  ~ArmGesturePlayer() {
    shutdown();
  }

  // Close DDS endpoints while the callback target and its synchronization
  // state are still alive. The SDK subscriber owns a queued callback thread.
  void shutdown() {
    if (stopping_.exchange(true)) return;
    stop();
    if (state_subscriber_) {
      state_subscriber_->CloseChannel();
      state_subscriber_.reset();
    }
    if (arm_sdk_publisher_) {
      arm_sdk_publisher_->CloseChannel();
      arm_sdk_publisher_.reset();
    }
    if (hand_subscriber_) {
      hand_subscriber_->CloseChannel();
      hand_subscriber_.reset();
    }
    if (hand_publisher_) {
      hand_publisher_->CloseChannel();
      hand_publisher_.reset();
    }
  }

  // 初始化DDS（只能调用一次）
  bool init_dds(int domain_id = 0, const std::string& network_interface = "",
                bool enable_arm_publisher = true, bool enable_hand_publisher = true,
                bool left_stop = false) {
    left_stop_ = left_stop;
    try {
      state_subscriber_ = std::make_shared<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>>("rt/lowstate");
      state_subscriber_->InitChannel(
        [this](const void* msg) { this->on_state_received(msg); },
        1
      );

      if (enable_arm_publisher) {
        arm_sdk_publisher_ = std::make_shared<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>>("rt/arm_sdk");
        arm_sdk_publisher_->InitChannel();
      }

      if (enable_hand_publisher) {
        hand_publisher_ = std::make_shared<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::HandCmd_>>(left_stop ? "rt/dex5/left/cmd" : "rt/dex5/right/cmd");
        hand_publisher_->InitChannel();
        using HandState = unitree_hg::msg::dds_::HandState_;
        hand_subscriber_ = std::make_shared<unitree::robot::ChannelSubscriber<HandState>>(left_stop ? "rt/dex5/left/state" : "rt/dex5/right/state");
        hand_subscriber_->InitChannel([this](const void* msg) {
          const auto& state = *static_cast<const HandState*>(msg);
          const auto& motors = state.motor_state();
          std::lock_guard<std::mutex> lock(state_mutex_);
          hand_received_ = {};
          if (!finger_telemetry_present(motors)) return;
          if (left_stop_) {
            for (auto code : state.error()) if (code != 0) return;
            for (size_t i = 0; i < 16; ++i)
              if (motors[i].mode() != 1 || motors[i].motorstate() != 0) return;
          }
          for (size_t i = 0; i < hand_q_.size(); ++i) {
            if (!std::isfinite(motors[i].q())) return;
            hand_q_[i] = motors[i].q();
          }
          hand_received_ = std::chrono::steady_clock::now();
        }, 1);
      }

      return true;
    } catch (const std::exception& e) {
      last_error_ = std::string("DDS init failed: ") + e.what();
      return false;
    }
  }

  // 等待接收到机器人状态（超时返回false）
  bool wait_for_state(double timeout_seconds = 2.0) {
    const auto start = std::chrono::steady_clock::now();
    while (!state_received_.load()) {
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > timeout_seconds) {
        last_error_ = "Timeout waiting for robot state";
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
  }

  bool latest_arm_pose(ArmPose& right, ArmPose& left, double& waist) const {
    if (!state_received_.load()) return false;
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (int i = 0; i < kArmJoints; ++i) {
      right[i] = latest_state_.motor_state()[kRightArmStart + i].q();
      left[i] = latest_state_.motor_state()[kLeftArmStart + i].q();
    }
    waist = latest_state_.motor_state()[kWaistIndex].q();
    return true;
  }

  bool latest_arm_snapshot(ArmPose& right, ArmPose& left, double& waist,
                           std::chrono::steady_clock::time_point& received_at,
                           std::array<float, 3>* rpy = nullptr) const {
    if (!state_received_.load()) return false;
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (int i = 0; i < kArmJoints; ++i) {
      right[i] = latest_state_.motor_state()[kRightArmStart + i].q();
      left[i] = latest_state_.motor_state()[kLeftArmStart + i].q();
    }
    waist = latest_state_.motor_state()[kWaistIndex].q();
    received_at = last_state_received_at_;
    if (rpy) *rpy = latest_state_.imu_state().rpy();
    return true;
  }

  enum class LegSample { Stationary, Moving, Unavailable };

  LegSample leg_sample(std::string* reason = nullptr) const {
    if (!state_received_.load()) {
      if (reason) *reason = "LowState missing";
      return LegSample::Unavailable;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - last_state_received_at_).count() > 0.1) {
      if (reason) *reason = "LowState stale";
      return LegSample::Unavailable;
    }
    for (int i = 0; i < 12; ++i) {
      const double dq = latest_state_.motor_state()[i].dq();
      if (!std::isfinite(dq) || std::abs(dq) > 0.1) {
        if (reason) *reason = "leg motor " + std::to_string(i) + " dq=" + std::to_string(dq) + (std::isfinite(dq) ? " moving" : " invalid");
        return std::isfinite(dq) ? LegSample::Moving : LegSample::Unavailable;
      }
    }
    return LegSample::Stationary;
  }

  bool fresh_stationary_legs(std::string* reason = nullptr) const {
    return leg_sample(reason) == LegSample::Stationary;
  }

  double state_age_seconds() const {
    if (!state_received_.load()) return std::numeric_limits<double>::infinity();
    std::lock_guard<std::mutex> lock(state_mutex_);
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_state_received_at_).count();
  }

  bool enable_arm_output() {
    if (arm_sdk_publisher_) return true;
    try {
      arm_sdk_publisher_ = std::make_shared<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>>("rt/arm_sdk");
      arm_sdk_publisher_->InitChannel();
      return true;
    } catch (const std::exception& e) {
      last_error_ = std::string("arm_sdk publisher init failed: ") + e.what();
      arm_sdk_publisher_.reset();
      return false;
    }
  }

  bool publish_teaching_frame(
      const ArmPose& right, const ArmPose& left, double waist, double weight,
      const TrajectoryConfig& config) {
    FrameCommand command;
    command.right_arm = right;
    command.left_arm = left;
    command.waist = waist;
    command.weight = weight;
    return publish_frame(command, config);
  }

  // 播放手势（阻塞，在工作线程中调用）
  PlaybackResult play_gesture(
      const std::vector<MotionSegment>& segments,
      const TrajectoryConfig& config,
      bool release_at_end = true,
      FrameCommand* held_pose = nullptr) {

    abort_requested_.store(false);

    // 1. 检查是否收到状态
    if (!state_received_.load()) {
      return PlaybackResult(-6, "No robot state received");
    }

    // 2. 获取当前姿势
    ArmPose initial_right, initial_left;
    double initial_waist;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      for (int i = 0; i < kArmJoints; ++i) {
        initial_right[i] = latest_state_.motor_state()[kRightArmStart + i].q();
        initial_left[i] = latest_state_.motor_state()[kLeftArmStart + i].q();
      }
      initial_waist = latest_state_.motor_state()[kWaistIndex].q();
    }

    // 3. 生成完整轨迹
    TrajectoryGenerator gen(config);

    // 检查总时长
    const double total_duration = gen.compute_total_duration(initial_right, segments, initial_left);
    if (total_duration > 18.0) {
      return PlaybackResult(-5, "Total duration " + std::to_string(total_duration) + "s exceeds 18s limit");
    }

    std::vector<FrameCommand> full_trajectory;

    // 3.1 接管段
    auto takeover_frames = gen.generate_weight_ramp(
      initial_right, initial_left, initial_waist, HandShape::None,
      config.takeover_duration, true
    );
    full_trajectory.insert(full_trajectory.end(), takeover_frames.begin(), takeover_frames.end());

    // 3.2 动作段
    ArmPose current_right = initial_right;
    ArmPose current_left = initial_left;
    double current_waist = initial_waist;

    for (const auto& seg : segments) {
      auto seg_frames = gen.generate_segment(current_right, current_left, current_waist, seg);
      full_trajectory.insert(full_trajectory.end(), seg_frames.begin(), seg_frames.end());

      if (!seg_frames.empty()) {
        current_right = seg_frames.back().right_arm;
        current_left = seg_frames.back().left_arm;
        current_waist = seg_frames.back().waist;
      }
    }

    if (release_at_end) {
      auto handback_frames = gen.generate_weight_ramp(
        current_right, current_left, current_waist, HandShape::None,
        config.handback_duration, false
      );
      full_trajectory.insert(full_trajectory.end(), handback_frames.begin(), handback_frames.end());
    } else if (held_pose != nullptr && !full_trajectory.empty()) {
      *held_pose = full_trajectory.back();
      held_pose->weight = 1.0;
    }

    // 4. 播放轨迹
    const auto start_time = std::chrono::steady_clock::now();
    for (size_t i = 0; i < full_trajectory.size(); ++i) {
      // 检查中止标志
      if (abort_requested_.load()) {
        // 立即开始中止流程
        return abort_playback(current_right, current_left, current_waist, config);
      }

      const auto& cmd = full_trajectory[i];
      publish_frame(cmd, config);

      // 等待到下一帧时间
      const auto target_time = start_time + std::chrono::duration<double>(i * config.control_period);
      std::this_thread::sleep_until(target_time);
    }

    return PlaybackResult(0, release_at_end ? "Gesture completed successfully" : "Arm hold pose reached");
  }

  // 以约 50 Hz 持续发布同一姿势和权重 1。release 置位后把权重降回 0。
  PlaybackResult hold_pose(
      const FrameCommand& pose,
      const TrajectoryConfig& config,
      const std::atomic<bool>& release) {
    FrameCommand held = pose;
    held.weight = 1.0;
    auto next = std::chrono::steady_clock::now();
    while (!release.load()) {
      publish_frame(held, config);
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(config.control_period));
      std::this_thread::sleep_until(next);
    }
    return abort_playback(held.right_arm, held.left_arm, held.waist, config);
  }

  PlaybackResult play_grab_pull(const h1_2_grab_pull::GrabPullConfig& config,
      const volatile std::sig_atomic_t& running, const std::atomic<bool>* cancel = nullptr) {
    if (config.left_stop != left_stop_)
      return PlaybackResult(-6, "Dex5 side mismatch");
    ArmPose right{}, left{};
    double waist;
    std::string reason;
    if (!fresh_stationary_legs(&reason) || !latest_arm_pose(right, left, waist))
      return PlaybackResult(-6, "preflight: " + reason);
    const auto& initial = left_stop_ ? left : right;
    return play_route_task(initial, config.motion_sequence(initial), config.trajectory_config,
                           cancel ? *cancel : abort_requested_, &running);
  }

  // Saved routes use checked geometry. Left-hand points use the same feedback
  // and hand targets as Web teaching, after the arm arrives at each point.
  PlaybackResult play_route_task(const ArmPose& checked_start,
      const std::vector<MotionSegment>& segments, const TrajectoryConfig& config,
      const std::atomic<bool>& cancelled, const volatile std::sig_atomic_t* running = nullptr,
      bool route_left = false) {
    using h1_2_arm_teach::HandPair;
    const auto hand_count = std::count_if(segments.begin(), segments.end(),
        [](const auto& segment) { return segment.hand_shape != HandShape::None; });
    const bool dex5 = !route_left && hand_count != 0;
    const bool move_left = route_left || (dex5 && left_stop_);
    h1_2_arm_teach::TeachHands route_hands;
    const bool route_hand = route_left && hand_count != 0;
    const auto& limits = move_left ? config.left_limits : config.limits;
    const char* side = move_left ? "left" : "right";
    HandPose measured{}, command{};
    bool send_hand = false;
    if (dex5 && !read_hand(measured))
      return PlaybackResult(-6, std::string(side) + " Dex5 HandState missing, stale or invalid (check finger telemetry)");
    const HandPose initial_hand = measured;
    auto valid_pose = [&](const ArmPose& pose) {
      for (size_t j = 0; j < pose.size(); ++j)
        if (!std::isfinite(pose[j]) || pose[j] < limits.lower[j] ||
            pose[j] > limits.upper[j]) return false;
      return true;
    };
    if (!std::isfinite(config.control_period) ||
        config.control_period < 0.001 || config.control_period > 0.05 ||
        !std::isfinite(config.max_joint_velocity) || config.max_joint_velocity <= 0 ||
        !std::isfinite(config.takeover_duration) || config.takeover_duration <= 0 || config.takeover_duration > 2.0 ||
        !std::isfinite(config.handback_duration) || config.handback_duration <= 0 || config.handback_duration > 2.0 ||
        !std::isfinite(config.abort_handback_duration) || config.abort_handback_duration <= 0 || config.abort_handback_duration > 2.0)
      return PlaybackResult(-5, "invalid trajectory config");
    ArmPose right{}, left{};
    double waist = 0;
    std::chrono::steady_clock::time_point received;
    std::string reason;
    std::string phase = "preflight";
    std::array<float, 3> attitude{};
    const auto& active = move_left ? left : right;
    bool require_pose = false;
    auto at_reach = [&]() {
      return move_left ? left_stop_pose(active, attitude[0], attitude[1])
                       : level_palm_down(active, attitude[0], attitude[1]);
    };
    auto snapshot = [&]() {
      if (!latest_arm_snapshot(right, left, waist, received, &attitude)) {
        reason = "LowState missing";
        return false;
      }
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - received).count() > 0.1) {
        reason = "LowState stale";
        return false;
      }
      for (size_t j = 0; j < right.size(); ++j) {
        if (!std::isfinite(right[j]) || right[j] < config.limits.lower[j] || right[j] > config.limits.upper[j]) {
          reason = "right arm axis " + std::to_string(j + 1) + " invalid/out of limit q=" + std::to_string(right[j]);
          return false;
        }
        if (!std::isfinite(left[j]) || (move_left &&
            (left[j] < limits.lower[j] || left[j] > limits.upper[j]))) {
          reason = "left arm axis " + std::to_string(j + 1) + " invalid";
          return false;
        }
      }
      if (dex5 && (!std::isfinite(attitude[0]) || !std::isfinite(attitude[1]))) {
        reason = "invalid torso attitude";
        return false;
      }
      if (!std::isfinite(waist)) {
        reason = "waist invalid";
        return false;
      }
      return true;
    };
    if (route_hand) {
      std::vector<HandPair> hand_points;
      for (const auto& segment : segments)
        hand_points.push_back({segment.hand_shape, HandShape::None});
      route_hands.observe(true);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(700);
      while (!route_hands.feedback_ready(0)) {
        if (cancelled.load() || (running && !*running) || stopping_.load())
          return PlaybackResult(-4, "cancelled while checking left hand");
        if (std::chrono::steady_clock::now() >= deadline)
          return PlaybackResult(-6, "left hand feedback unavailable");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (!route_hands.begin(hand_points, reason))
        return PlaybackResult(-6, reason);
    }
    if (!snapshot()) return PlaybackResult(-6, phase + ": " + reason);
    if (!valid_pose(checked_start)) return PlaybackResult(-6, "preflight: invalid checked start");
    for (size_t j = 0; j < right.size(); ++j)
      if (std::abs(active[j] - checked_start[j]) > 0.005)
        return PlaybackResult(-6, "start drift during preflight");
    const ArmPose held = move_left ? right : left;
    const double held_waist = waist;
    // Use precisely the checked start. Even small unchecked starts would change the path.
    ArmPose current = checked_start;
    // The segment generator interpolates one active arm. Map to physical sides
    // only at output, including the abort ramp.
    auto active_config = config;
    active_config.limits = limits;
    TrajectoryGenerator gen(active_config);
    auto write_arm = [&](const ArmPose& target, double w) {
      return publish_teaching_frame(move_left ? held : target, move_left ? target : held,
                                    held_waist, w, config);
    };
    double total = 0;
    for (const auto& segment : segments) {
      if (!valid_pose(segment.target_pose) || !std::isfinite(segment.nominal_duration) ||
          segment.nominal_duration < 0.1 || segment.nominal_duration > 30)
        return PlaybackResult(-5, "invalid task point");
      total += gen.compute_actual_duration(current, segment.target_pose, segment.nominal_duration);
      current = segment.target_pose;
    }
    if (segments.empty() || segments.size() > 64 || !std::isfinite(total) ||
        total + (route_hand ? 3.0 * hand_count : 0.0) > 60)
      return PlaybackResult(-5, "task duration or point count exceeds limit");
    const double dex5_limit = left_stop_ ? 32.0 : 18.0;
    if (dex5 && total + config.takeover_duration + config.handback_duration + kGrabHoldTotal + (move_left ? kOpenHold : 0) > dex5_limit)
      return PlaybackResult(-5, left_stop_ ? "left stop exceeds 32s limit" : "grab_pull exceeds 18s limit");
    current = checked_start;
    double weight = 0;
    const auto playback_deadline = std::chrono::steady_clock::now() +
        std::chrono::seconds(dex5 ? (left_stop_ ? 36 : 18) : 65);
    auto last_tick = std::chrono::steady_clock::now();
    auto bad_since = last_tick;
    bool tracking_bad = false;
    size_t positive_weight_writes = 0;
    enum class MotionGate { Ready, Stop };
    auto wait_period = [&]() {
      last_tick = std::max(last_tick, std::chrono::steady_clock::now()) +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(config.control_period));
      std::this_thread::sleep_until(last_tick);
    };
    auto gate_motion = [&](const ArmPose& target) {
      if (cancelled.load() || (running && !*running)) {
        reason = "cancelled";
        return MotionGate::Stop;
      }
      if (stopping_.load()) {
        reason = "stopping";
        return MotionGate::Stop;
      }
      if (std::chrono::steady_clock::now() > playback_deadline) {
        reason = "playback deadline";
        return MotionGate::Stop;
      }
      if (!snapshot()) return MotionGate::Stop;
      if (dex5 && !read_hand(measured)) {
        reason = std::string(side) + " Dex5 HandState missing, stale or invalid (check finger telemetry)";
        return MotionGate::Stop;
      }
      if (route_hand && !route_hands.fresh(reason)) return MotionGate::Stop;
      if (require_pose && (!near_pose(active, target) || !at_reach())) {
        reason = move_left ? "lost left stop pose" : "right arm lost horizontal palm-down pose";
        return MotionGate::Stop;
      }
      bool bad = false;
      for (size_t j = 0; j < right.size(); ++j)
        bad |= std::abs(active[j] - target[j]) > 0.5;
      if (!bad) tracking_bad = false;
      else if (!tracking_bad) { tracking_bad = true; bad_since = std::chrono::steady_clock::now(); }
      else if (std::chrono::duration<double>(std::chrono::steady_clock::now() - bad_since).count() > 1.0) {
        for (size_t j = 0; j < right.size(); ++j) {
          const double error = active[j] - target[j];
          if (std::abs(error) > 0.5) {
            reason = std::string(side) + " arm tracking axis " + std::to_string(j + 1) + " error=" + std::to_string(error) + " rad";
            break;
          }
        }
        return MotionGate::Stop;
      }
      // Standing is confirmed before this playback starts. Later leg speed does not stop it.
      std::string leg_reason;
      const auto legs = leg_sample(&leg_reason);
      if (legs == LegSample::Unavailable) {
        reason = leg_reason;
        return MotionGate::Stop;
      }
      return MotionGate::Ready;
    };
    auto publish_step = [&](const ArmPose& target, double new_weight) {
      bool written = false;
      try { written = write_arm(target, new_weight); }
      catch (...) { written = false; }
      if (!written) {
        reason = "arm_sdk Write failed";
        // A failed write may still have reached DDS; retain the larger possible weight.
        current = target;
        weight = std::max(weight, new_weight);
        return false;
      }
      if (new_weight > 0) ++positive_weight_writes;
      current = target;
      weight = new_weight;
      if (send_hand) {
        try { written = write_hand(command); }
        catch (...) { written = false; }
        if (!written) {
          reason = "Dex5 HandCmd Write failed";
          return false;
        }
      }
      wait_period();
      return true;
    };
    auto tick = [&](const ArmPose& target, double new_weight) {
      if (gate_motion(target) != MotionGate::Ready) return false;
      return publish_step(target, new_weight);
    };
    auto handback = [&](double duration) {
      const int steps = std::max(1, static_cast<int>(std::ceil(duration / config.control_period)));
      const double start_weight = weight;
      bool released = true;
      for (int i = 1; i <= steps; ++i) {
        // Hold the last emitted target during release; no Dex5 output.
        try {
          released &= write_arm(current, start_weight * (1.0 - double(i) / steps));
        } catch (...) { released = false; }
        std::this_thread::sleep_for(std::chrono::duration<double>(config.control_period));
      }
      return released;
    };
    auto failed = [&]() {
      const bool handback_ok = weight <= 0 || handback(config.abort_handback_duration);
      const std::string detail = phase + ": " + reason + "; positive-weight writes=" +
        std::to_string(positive_weight_writes);
      if (!handback_ok)
        return PlaybackResult(-1, detail + "; handback output unconfirmed", true);
      return PlaybackResult(-4, detail, true);
    };
    phase = "takeover";
    const int takeover_steps = std::max(1, static_cast<int>(std::ceil(config.takeover_duration / config.control_period)));
    for (int i = 0; i <= takeover_steps; ++i)
      if (!tick(current, double(i) / takeover_steps)) return failed();
    // Hold the last command while waiting for feedback. A successful hand write
    // alone must never advance the sequence. Count only continuous time in tolerance.
    auto hold_reach = [&](HandShape shape) {
      using Clock = std::chrono::steady_clock;
      const double hold = shape == HandShape::None ? kReachHold :
                          shape == HandShape::Fist ? kFistHold : kOpenHold;
      const auto deadline = Clock::now() + std::chrono::duration<double>(hold + 0.6);
      Clock::time_point since{};
      while (Clock::now() < deadline) {
        if (gate_motion(current) != MotionGate::Ready) return false;
        const bool ready = near_pose(active, current) && at_reach() &&
            (!send_hand || near_pose(measured, command));
        if (!ready) since = {};
        else if (since == Clock::time_point{}) since = Clock::now();
        else if (std::chrono::duration<double>(Clock::now() - since).count() >= hold) return true;
        if (!publish_step(current, 1.0)) return false;
      }
      reason = move_left ? "left stop pose not steady" : "right arm not steady and level, palm down";
      if (send_hand && !near_pose(measured, command)) {
        reason = "Dex5 did not reach target, indices:";
        for (size_t j = 0; j < measured.size(); ++j)
          if (std::abs(measured[j] - command[j]) > 0.25)
            reason += " " + std::to_string(j);
      }
      return false;
    };
    HandShape previous_shape = HandShape::None;
    size_t point_index = 0;
    for (const auto& segment : segments) {
      phase = "point " + std::to_string(++point_index);
      const auto frames = gen.generate_segment(current, held, held_waist, segment);
      send_hand = dex5 && segment.hand_shape != HandShape::None;
      const bool change_hand = send_hand && segment.hand_shape != previous_shape;
      previous_shape = segment.hand_shape;
      // Keep the selected pose during finger transitions, then allow the return.
      require_pose = change_hand;
      const HandPose start = measured;
      for (size_t i = 0; i < frames.size(); ++i) {
        if (change_hand) {
          command = hand_target(start, segment.hand_shape, double(i) / (frames.size() - 1), move_left, initial_hand);
        }
        if (!tick(frames[i].right_arm, 1.0)) return failed();
      }
      if (route_hand && segment.hand_shape != HandShape::None) {
        const HandPair pair{segment.hand_shape, HandShape::None};
        while (true) {
          if (!tick(current, 1.0)) return failed();
          if (route_hands.step(pair, near_pose(active, current), std::chrono::steady_clock::now(), reason))
            break;
          if (!reason.empty()) return failed();
        }
      }
      if (dex5 && point_index < segments.size() && !hold_reach(segment.hand_shape))
        return failed();
    }
    // Require a brief period near the endpoint before handback.
    phase = "settle";
    const auto settle_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    auto near_since = std::chrono::steady_clock::time_point{};
    while (std::chrono::steady_clock::now() < settle_deadline) {
      if (!tick(current, 1.0)) return failed();
      const bool near = near_pose(active, current) && (!send_hand || near_pose(measured, command));
      if (!near) near_since = {};
      else if (near_since == std::chrono::steady_clock::time_point{}) near_since = std::chrono::steady_clock::now();
      else if (std::chrono::steady_clock::now() - near_since >= std::chrono::milliseconds(500)) break;
    }
    if (near_since == std::chrono::steady_clock::time_point{} ||
        std::chrono::steady_clock::now() - near_since < std::chrono::milliseconds(500)) {
      reason = "endpoint wait timeout";
      return failed();
    }
    phase = "release";
    const int release_steps = std::max(1, static_cast<int>(std::ceil(config.handback_duration / config.control_period)));
    for (int i = 1; i <= release_steps; ++i)
      if (!tick(current, 1.0 - double(i) / release_steps)) return failed();
    if (cancelled.load() || stopping_.load() || (running && !*running))
      return PlaybackResult(-4, "release: cancelled or stopping", true);
    return PlaybackResult(0, "arm task completed and handed back");
  }

  // 请求中止（从外部线程调用）
  void request_abort() {
    abort_requested_.store(true);
  }

  // 停止并清理
  void stop() {
    abort_requested_.store(true);
  }

  std::string last_error() const { return last_error_; }

private:
  void on_state_received(const void* msg) {
    if (stopping_.load()) return;
    const auto* state = static_cast<const unitree_hg::msg::dds_::LowState_*>(msg);
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_ = *state;
    last_state_received_at_ = std::chrono::steady_clock::now();
    state_received_.store(true);
  }

  bool publish_frame(const FrameCommand& cmd, const TrajectoryConfig& config) {
    if (!arm_sdk_publisher_) throw std::runtime_error("arm_sdk publisher is not enabled");
    unitree_hg::msg::dds_::LowCmd_ low_cmd;

    // 初始化所有电机命令
    for (int i = 0; i < 35; ++i) {
      low_cmd.motor_cmd()[i].mode() = 0x01;  // 伺服模式
      low_cmd.motor_cmd()[i].q() = 0.0;
      low_cmd.motor_cmd()[i].dq() = 0.0;
      low_cmd.motor_cmd()[i].kp() = 0.0;
      low_cmd.motor_cmd()[i].kd() = 0.0;
      low_cmd.motor_cmd()[i].tau() = 0.0;
    }

    // 腰部
    low_cmd.motor_cmd()[kWaistIndex].q() = cmd.waist;
    low_cmd.motor_cmd()[kWaistIndex].dq() = 0.0;
    low_cmd.motor_cmd()[kWaistIndex].kp() = config.waist_gains.kp;
    low_cmd.motor_cmd()[kWaistIndex].kd() = config.waist_gains.kd;
    low_cmd.motor_cmd()[kWaistIndex].tau() = config.waist_gains.tau_ff;

    // 左臂
    for (int i = 0; i < kArmJoints; ++i) {
      const int idx = kLeftArmStart + i;
      low_cmd.motor_cmd()[idx].q() = cmd.left_arm[i];
      low_cmd.motor_cmd()[idx].dq() = 0.0;
      low_cmd.motor_cmd()[idx].kp() = config.left_arm_gains[i].kp;
      low_cmd.motor_cmd()[idx].kd() = config.left_arm_gains[i].kd;
      low_cmd.motor_cmd()[idx].tau() = config.left_arm_gains[i].tau_ff;
    }

    // 右臂
    for (int i = 0; i < kArmJoints; ++i) {
      const int idx = kRightArmStart + i;
      low_cmd.motor_cmd()[idx].q() = cmd.right_arm[i];
      low_cmd.motor_cmd()[idx].dq() = 0.0;
      low_cmd.motor_cmd()[idx].kp() = config.right_arm_gains[i].kp;
      low_cmd.motor_cmd()[idx].kd() = config.right_arm_gains[i].kd;
      low_cmd.motor_cmd()[idx].tau() = config.right_arm_gains[i].tau_ff;
    }

    // 权重
    low_cmd.motor_cmd()[kWeightIndex].q() = cmd.weight;

    return arm_sdk_publisher_->Write(low_cmd);
  }

  bool read_hand(HandPose& q) const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!hand_publisher_ || hand_received_ == std::chrono::steady_clock::time_point{} ||
        std::chrono::steady_clock::now() - hand_received_ > std::chrono::milliseconds(100))
      return false;
    q = hand_q_;
    return true;
  }

  bool write_hand(const HandPose& q) {
    return hand_publisher_->Write(dex5_command(q));
  }

  PlaybackResult abort_playback(
      const ArmPose& current_right,
      const ArmPose& current_left,
      double current_waist,
      const TrajectoryConfig& config) {

    // 生成快速交还轨迹
    TrajectoryGenerator gen(config);
    auto abort_frames = gen.generate_weight_ramp(
      current_right, current_left, current_waist, HandShape::None,
      config.abort_handback_duration, false
    );

    const auto start_time = std::chrono::steady_clock::now();
    for (size_t i = 0; i < abort_frames.size(); ++i) {
      publish_frame(abort_frames[i], config);

      const auto target_time = start_time + std::chrono::duration<double>(i * config.control_period);
      std::this_thread::sleep_until(target_time);
    }

    return PlaybackResult(-4, "Gesture aborted by user", true);
  }

  std::shared_ptr<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>> state_subscriber_;
  std::shared_ptr<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>> arm_sdk_publisher_;
  std::shared_ptr<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::HandCmd_>> hand_publisher_;

  std::shared_ptr<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::HandState_>> hand_subscriber_;
  bool left_stop_ = false;
  HandPose hand_q_{};
  std::chrono::steady_clock::time_point hand_received_{};
  mutable std::mutex state_mutex_;
  unitree_hg::msg::dds_::LowState_ latest_state_;
  std::chrono::steady_clock::time_point last_state_received_at_{};
  std::atomic<bool> state_received_;
  std::atomic<bool> abort_requested_;
  std::atomic<bool> stopping_;

  std::string last_error_;
};

}  // namespace h1_2_arm_gesture

#endif  // H1_2_LOCO_BRIDGE_ARM_GESTURE_PLAYER_HPP_
