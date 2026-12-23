#pragma once
#include "h1_2_policy_bridge/core.hpp"
#include "h1_2_policy_bridge/hardware.hpp"
#include "h1_2_policy_bridge/io.hpp"
#include "h1_2_policy_bridge/remote_arbitration.hpp"
#include "h1_2_policy_bridge/trained_guard.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/dds_wrapper/common/crc.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <array>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
using namespace std::chrono_literals;
using LS = unitree_hg::msg::dds_::LowState_;
using LC = unitree_hg::msg::dds_::LowCmd_;
namespace h1_policy {
inline rcl_interfaces::msg::ParameterDescriptor startup_parameter_descriptor() {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Startup configuration; use revoke_output to withdraw output authorization";
  return descriptor;
}
class ProcessLock {
public:
  ~ProcessLock() { if (fd_ >= 0) close(fd_); }
  void acquire(int domain) {
    const std::string path = "/tmp/h1_2_policy_bridge_" + std::to_string(getuid()) + "_dds" + std::to_string(domain) + ".lock";
    fd_ = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) != 0) throw std::runtime_error("policy bridge lock unavailable");
  }
private: int fd_ = -1;
};
class PolicyNode : public rclcpp::Node {
public:
PolicyNode(const rclcpp::NodeOptions& options, std::unique_ptr<LowLevelIo> io, std::function<double()> clock)
 : Node("h1_2_policy_node", options), model_path_(declare_parameter<std::string>("model_path", "/home/llx/policy.onnx", startup_parameter_descriptor())), controller_(model_path_, declare_parameter<double>("arm_hold_knee_tolerance", .07, startup_parameter_descriptor())), clock_(std::move(clock)), io_(std::move(io)) {
  if (!io_ || !clock_) throw std::runtime_error("IO and monotonic clock required");
  auto profile = declare_parameter<std::string>("profile", "sim", startup_parameter_descriptor());
  hardware_ = profile == "hardware";
  auto interface = declare_parameter<std::string>("network_interface", "lo", startup_parameter_descriptor());
  auto domain = declare_parameter<int>("dds_domain", 42, startup_parameter_descriptor());
  if(!h1_policy::valid_profile(profile, interface, domain)) throw std::runtime_error("invalid profile, interface or domain");
  joint_command_mode_ = declare_parameter<std::string>("joint_command_mode", "torque", startup_parameter_descriptor());
  if (joint_command_mode_ != "torque" && joint_command_mode_ != "position_pd")
    throw std::runtime_error("joint_command_mode must be torque or position_pd");
  protection_profile_ = declare_parameter<std::string>("protection_profile", "legacy", startup_parameter_descriptor());
  auto speeds = declare_parameter<std::vector<double>>("train_guard_speed_limits_sdk", {}, startup_parameter_descriptor());
  auto lower = declare_parameter<std::vector<double>>("train_guard_position_lower_sdk", {}, startup_parameter_descriptor());
  auto upper = declare_parameter<std::vector<double>>("train_guard_position_upper_sdk", {}, startup_parameter_descriptor());
  auto defaults = declare_parameter<std::vector<double>>("train_guard_default_positions_sdk", {}, startup_parameter_descriptor());
  auto names = declare_parameter<std::vector<std::string>>("train_guard_joint_names_sdk", {}, startup_parameter_descriptor());
  train_guard_speeds_ = speeds;
  train_guard_lower_ = lower;
  train_guard_upper_ = upper;
  train_guard_defaults_ = defaults;
  train_guard_names_ = names;
  guard_hash_ = declare_parameter<std::string>("train_guard_profile_hash", "", startup_parameter_descriptor());
  urdf_path_ = declare_parameter<std::string>("urdf_path", "", startup_parameter_descriptor());
  if (protection_profile_ != "legacy" && protection_profile_ != "train_20261106")
    throw std::runtime_error("invalid protection_profile");
  if (protection_profile_ == "train_20261106") {
    if (!hardware_ || joint_command_mode_ != "position_pd")
      throw std::runtime_error("training guard requires hardware position_pd");
    if (speeds.size() != 27 || lower.size() != 27 || upper.size() != 27 || defaults.size() != 27 || names.size() != 27 || guard_hash_.empty() || guard_hash_.find_first_of(" \t\r\n") != std::string::npos)
      throw std::runtime_error("training guard configuration incomplete");
    h1_policy::TrainedGuardConfig config;
    const auto expected_defaults = h1_policy::to_sdk(h1_policy::defaults());
    for (int i = 0; i < 27; ++i) {
      if (names[i] != h1_policy::sdk_joint_names()[i] || !std::isfinite(defaults[i]) || std::abs(defaults[i] - expected_defaults[i]) > 1e-6 ||
          !std::isfinite(speeds[i]) || !std::isfinite(lower[i]) || !std::isfinite(upper[i]) ||
          speeds[i] <= 0 || lower[i] >= upper[i])
        throw std::runtime_error("invalid training guard joint configuration at SDK index " + std::to_string(i));
      config.defaults[i] = defaults[i]; config.joint_speed_limits[i] = speeds[i];
      config.pos_lower[i] = lower[i]; config.pos_upper[i] = upper[i];
    }
    trained_guard_ = std::make_unique<h1_policy::TrainedGuard>(config);
    controller_.set_training_stand_target(h1_policy::from_sdk(config.defaults));
  }
  if (hardware_ && joint_command_mode_ == "position_pd")
    RCLCPP_WARN(get_logger(), "position_pd uses motor-side PD without software torque clipping; torque limits and historical deployment configuration are unverified");
  output_enabled_ = declare_parameter<bool>("enable_hardware_output", false, startup_parameter_descriptor());
  debug_confirmed_ = declare_parameter<bool>("operator_confirmed_debug_mode", false, startup_parameter_descriptor());
  exclusive_confirmed_ = declare_parameter<bool>("operator_confirmed_exclusive_control", false, startup_parameter_descriptor());
  max_policy_steps_ = declare_parameter<int>("max_policy_steps", 0, startup_parameter_descriptor());
  if (max_policy_steps_ < 0) throw std::runtime_error("max_policy_steps cannot be negative");
  navigation_enabled_ = declare_parameter<bool>("enable_navigation_commands", false, startup_parameter_descriptor());
  continuous_navigation_ = declare_parameter<bool>("continuous_policy_navigation", false, startup_parameter_descriptor());
  remote_velocity_enabled_ = declare_parameter<bool>("enable_remote_velocity", false, startup_parameter_descriptor());
  remote_straight_only_ = declare_parameter<bool>("remote_straight_only", false, startup_parameter_descriptor());
  if (remote_straight_only_ && !remote_velocity_enabled_)
    throw std::runtime_error("remote_straight_only requires enable_remote_velocity");
  if (continuous_navigation_ && (!hardware_ || !navigation_enabled_ || joint_command_mode_ != "position_pd" || max_policy_steps_ != 0 || protection_profile_ != "train_20261106"))
    throw std::runtime_error("continuous navigation requires hardware, navigation enabled, position_pd and zero diagnostic budget");
  max_policy_seconds_ = declare_parameter<double>("max_policy_seconds", 0.0, startup_parameter_descriptor());
  if (!std::isfinite(max_policy_seconds_) || max_policy_seconds_ < 0 || max_policy_seconds_ > 3.1)
    throw std::runtime_error("max_policy_seconds must be finite and between 0 and 3.1");
  if (max_policy_seconds_ > 0 && (!hardware_ || joint_command_mode_ != "position_pd" ||
                                   continuous_navigation_ || max_policy_steps_ == 0))
    throw std::runtime_error("max_policy_seconds requires hardware position_pd with a finite policy step budget");
  ready_publisher_ = rclcpp::Node::create_publisher<std_msgs::msg::Bool>("/h1_2/policy_ready", 10);
  lock_.acquire(domain);
  auto topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_final", startup_parameter_descriptor());
  max_linear_speed_ = declare_parameter<double>("max_linear_speed", 0.2, startup_parameter_descriptor());
  max_lateral_speed_ = declare_parameter<double>("max_lateral_speed", 0.15, startup_parameter_descriptor());
  max_angular_speed_ = declare_parameter<double>("max_angular_speed", 0.5, startup_parameter_descriptor());
  if (!std::isfinite(max_linear_speed_) || max_linear_speed_ <= 0 || max_linear_speed_ > 0.2 ||
      !std::isfinite(max_lateral_speed_) || max_lateral_speed_ <= 0 || max_lateral_speed_ > 0.3 ||
      !std::isfinite(max_angular_speed_) || max_angular_speed_ <= 0 || max_angular_speed_ > 0.5)
    throw std::runtime_error("speed limits must be within 0..0.2 m/s forward, 0..0.3 m/s lateral and 0..0.5 rad/s");
  io_->start(domain, interface, [this](const LS& msg) {
      std::lock_guard<std::mutex> l(mutex_);

      if (hardware_) {
        if (!h1_policy::valid_crc(msg, msg.crc())) {
          has_state_ = false; fault_.mark();
          return;
        }
        h1_policy::State candidate;
        for (int i = 0; i < 27; ++i) { candidate.q[i] = msg.motor_state()[i].q(); candidate.dq[i] = msg.motor_state()[i].dq(); }
        for (int i = 0; i < 3; ++i) candidate.gyro[i] = msg.imu_state().gyroscope()[i];
        auto quat = msg.imu_state().quaternion();
        if (!h1_policy::valid_low_state(candidate, {quat[0], quat[1], quat[2], quat[3]}, msg.mode_machine(), msg.mode_pr(), 6, true)) {
          fault_.mark(); has_state_ = false; return;
        }
        auto progress = progress_.update(msg.tick(), now_seconds());
        if (progress == h1_policy::TickResult::Backward) { fault_.mark(); has_state_ = false; return; }
        if (progress == h1_policy::TickResult::Duplicate) return;
      }
      state_msg_ = msg;
      received_ = now_seconds();
      has_state_ = true;
    });
  if (!hardware_) create_publisher();
  velocity_ = create_subscription<geometry_msgs::msg::Twist>(topic, 10, [this](geometry_msgs::msg::Twist::SharedPtr m){
      std::lock_guard<std::mutex> l(mutex_);
      cmd_ = {float(m->linear.x), float(m->linear.y), float(m->angular.z)};
      cmd_at_ = now_seconds();
    });
  for(auto item: {std::pair<const char*, h1_policy::Mode>{"passive", h1_policy::Mode::Passive}, {"fix_stand", h1_policy::Mode::FixStand}, {"arm_hold_stand", h1_policy::Mode::ArmHoldStand}, {"arm_hold", h1_policy::Mode::ArmHold}}) {
    services_.push_back(create_service<std_srvs::srv::Trigger>(std::string("~/") + item.first, [this, mode = item.second](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res){
        if (hardware_ && !gate_.can_control()) {
          res->message = "hardware output not authorized";
          return;
        }
        if (trained_guard_ && trained_guard_->tripped() && mode != h1_policy::Mode::Passive) {
          res->message = "training guard latched; revoke and reauthorize before active modes"; return;
        }
        h1_policy::State s;
        uint8_t mm = 0, pr = 0;
        if(!read(s, mm, pr)) {
          if (hardware_) inhibit();
          res->message = "fresh valid low state required";
          return;
        }
        if (transition_ == Transition::Hold || transition_ == Transition::Exit) {
          res->success = mode == h1_policy::Mode::Passive;
          res->message = res->success ? "hold or supported release already in progress" : "hold or supported release in progress";
          return;
        }
        if (controlled_pd() && !have_last_control_ && mode != h1_policy::Mode::Passive) {
          res->message = "waiting for first successful Passive write"; return;
        }
        if (transition_ == Transition::Entry && mode != h1_policy::Mode::Passive) {
          res->message = "entry transition in progress"; return;
        }
        if (controlled_pd() && mode == h1_policy::Mode::Passive && controller_.mode() != h1_policy::Mode::Passive && have_last_control_) {
          try {
            begin_hold(s);
            res->success = true; res->message = "holding output; external support required before release";
          } catch (const std::exception& e) { inhibit(); res->message = e.what(); }
          return;
        }
        if (hardware_ && mode == h1_policy::Mode::ArmHold && !continuous_navigation_ && !budget_.can_begin()) {
          res->message = "policy budget disabled or already used; revoke and reauthorize"; return;
        }
        if (trained_guard_ && mode == h1_policy::Mode::ArmHold) {
          auto sdk_state = s; sdk_state.q = h1_policy::to_sdk(s.q); sdk_state.dq = h1_policy::to_sdk(s.dq);
          auto prearm = trained_guard_->prearm(sdk_state);
          guard_prearm_max_ = prearm.max_pos_error; guard_prearm_index_ = prearm.sdk_index;
        }
        res->success = controller_.transition(mode, s, now_seconds(), !trained_guard_);
        if(res->success) {
          if (trained_guard_ && mode == h1_policy::Mode::ArmHold) { trained_guard_->arm(now_seconds()); guard_armed_ = true; }
          if (hardware_ && mode == h1_policy::Mode::ArmHold && !continuous_navigation_) {
            budget_.begin();
            if (max_policy_seconds_ > 0) policy_deadline_ = now_seconds() + max_policy_seconds_;
          }
          if (controlled_pd() && mode != h1_policy::Mode::Passive && have_last_control_) {
            transition_ = Transition::Entry; transition_from_ = last_control_; transition_started_ = false;
            for (int i = 0; i < 27; ++i) if (transition_from_.kp[i] == 0.f) transition_from_.q[i] = s.q[i];
          }
          active_ = true;
          res->message = "accepted";
        }else res->message = "invalid transition or readiness conditions";
      }));
  }
  services_.push_back(create_service<std_srvs::srv::Trigger>("~/status", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    h1_policy::State state; uint8_t machine = 0, pr = 0;
    h1_policy::RemoteAxes axes;
    bool valid = read(state, machine, pr, nullptr, nullptr, &axes);
    const char* mode = "Fault";
    switch (controller_.mode()) {
      case h1_policy::Mode::Passive: mode = "Passive"; break;
      case h1_policy::Mode::FixStand: mode = "FixStand"; break;
      case h1_policy::Mode::ArmHoldStand: mode = "ArmHoldStand"; break;
      case h1_policy::Mode::ArmHold: mode = "ArmHold"; break;
      case h1_policy::Mode::Fault: break;
    }
    if (transition_ == Transition::Exit) mode = "Stopping";
    if (transition_ == Transition::Hold) mode = "Hold";
    std::ostringstream out;
    out << "profile=" << (hardware_ ? "hardware" : "sim") << " mode=" << mode
        << " protection_profile=" << protection_profile_ << " train_guard_profile_hash=" << (guard_hash_.empty() ? "none" : guard_hash_)
        << " trained_guard_tripped=" << (trained_guard_ && trained_guard_->tripped() ? "true" : "false")
        << " trained_guard_native_damping=" << (trained_guard_ && trained_guard_->tripped() && active_ && gate_.authorized() && controller_.mode() == h1_policy::Mode::Passive && transition_ == Transition::None ? "true" : "false")
        << " guard_prearm_max_delta=" << guard_prearm_max_ << " guard_prearm_sdk_index=" << guard_prearm_index_
        << " " << guard_event_status_
        << " joint_command_mode=" << joint_command_mode_
        << " max_policy_seconds=" << max_policy_seconds_
        << " software_torque_clamp=" << (joint_command_mode_ == "torque" ? "true" : "false")
        << " position_pd_sample_torque_projection=" << (controlled_pd() ? "true" : "false")
        << " controlled_stop_supported=false"
        << " exit_protocol=" << (controlled_pd() ? "hold_supported_release_v3" : "legacy")
        << " supported_release_required=" << (controlled_pd() ? "true" : "false")
        << " release_blocked=" << (release_blocked_ ? "true" : "false")
        << " release_kp_zero=" << (release_blocked_ && std::all_of(last_control_.kp.begin(), last_control_.kp.end(), [](float kp) { return kp == 0.f; }) ? "true" : "false")
        << " release_phase=" << release_phase_name()
        << " " << last_release_block_
        << " limited_frames=" << limited_frames_
        << " output_transition=" << (transition_ == Transition::Entry ? "entry" : transition_ == Transition::Exit ? "exit" : transition_ == Transition::Hold ? "hold" : "none")
        << " authorized=" << (gate_.authorized() ? "true" : "false")
        << " navigation_enabled=" << (navigation_enabled_ ? "true" : "false")
        << " continuous_navigation=" << (continuous_navigation_ ? "true" : "false")
        << " entry_angle_gate=" << (trained_guard_ ? "diagnostic_only" : "enforced")
        << " arm_hold_knee_tolerance=" << get_parameter("arm_hold_knee_tolerance").as_double()
        << " navigation_ready=" << (ready_ ? "true" : "false")
        << " remote_velocity_enabled=" << (remote_velocity_enabled_ ? "true" : "false")
        << " remote_source=" << remote_source_name()
        << " remote_active=" << (remote_active_ ? "true" : "false")
        << " policy_cmd=" << last_policy_command_[0] << "," << last_policy_command_[1] << "," << last_policy_command_[2]
        << " shadow=" << (shadow_ ? "true" : "false")
        << " publisher_present=" << (io_->output_present() ? "true" : "false")
        << " write_count=" << write_count_ << " state=" << (valid ? "valid" : "invalid");
    if (valid && axes.valid)
      out << " remote_ly=" << axes.ly << " remote_rx=" << axes.rx;
    if (last_remote_pd_) {
      const auto& sample = *last_remote_pd_;
      out << " last_remote_pd_tick=" << sample.tick
          << " last_remote_pd_writes=" << sample.write_count
          << " last_remote_pd_ly_rx=" << sample.ly << "," << sample.rx
          << " last_remote_pd_cmd=" << sample.cmd[0] << "," << sample.cmd[1] << "," << sample.cmd[2]
          << " last_remote_pd_gyro_z=" << sample.gyro_z
          << " last_remote_pd_leg_error=" << sample.left_error << "," << sample.right_error;
    }
    res->success = true; res->message = out.str();
  }));
  if (hardware_) {
    services_.push_back(create_service<std_srvs::srv::Trigger>("~/shadow", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      h1_policy::State s; uint8_t mm = 0, pr = 0;
      if (gate_.authorized()) { res->message = "requires inhibited output"; return; }
      if (!read(s, mm, pr)) { inhibit(); res->message = "requires valid state"; return; }
      shadow_ = true; res->success = true; res->message = "shadow active; no LowCmd publisher";
    }));
    services_.push_back(create_service<std_srvs::srv::Trigger>("~/authorize_output", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      h1_policy::State s; uint8_t mm = 0, pr = 0;
      if (gate_.authorized()) { res->message = "already authorized"; return; }
      try {
        bool valid_state = read(s, mm, pr);
        if (!valid_state) { inhibit(); res->message = "fresh valid state required; output inhibited"; return; }
        if (valid_state && output_enabled_ && debug_confirmed_ && exclusive_confirmed_) {
          h1_policy::Observation obs; h1_policy::Joints action, torque;
          controller_.shadow(s, obs, action, torque);
          valid_state = read(s, mm, pr);
          if (!valid_state) { inhibit(); res->message = "state invalid after inference; output inhibited"; return; }
        }
        if (!output_enabled_ || !debug_confirmed_ || !exclusive_confirmed_) {
          res->message = "inhibited: output configuration or operator confirmations missing"; return;
        }
        // DDS writer initialization waits for discovery. Keep state callbacks
        // running during that wait; opening alone never authorizes a Write.
        create_publisher();
        bool authorized = false;
        {
          std::lock_guard<std::mutex> l(mutex_);
          valid_state = read_locked(s, mm, pr);
          authorized = gate_.authorize(output_enabled_, debug_confirmed_, exclusive_confirmed_, valid_state, [] {});
        }
        if (!authorized) {
          inhibit();
          res->message = "inhibited: configuration, operator confirmations or valid advancing state missing"; return;
        }
        last_release_block_ = "last_release_block_reason=none";
        if (trained_guard_) { trained_guard_->reset(); guard_armed_ = false; guard_event_status_ = "trained_guard_reason=none trained_guard_sdk_index=-1 trained_guard_value=0 trained_guard_limit=0 trained_guard_tick=0 trained_guard_elapsed=0 trained_guard_warmup=false"; guard_prearm_max_ = 0; guard_prearm_index_ = -1; }
        shadow_ = false;
        if (!controller_.transition(h1_policy::Mode::Passive, s, now_seconds())) throw std::runtime_error("passive transition failed");
        budget_.reset(max_policy_steps_);
        active_ = true;
        res->success = true; res->message = "operator-confirmed output authorized in Passive; release not machine verified";
      } catch (const std::exception& e) { inhibit(); res->message = e.what(); }
    }));
    services_.push_back(create_service<std_srvs::srv::Trigger>("~/release_supported", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      if (!controlled_pd() || !gate_.authorized() || transition_ != Transition::Hold) {
        res->message = "requires authorized position PD Hold"; return;
      }
      if (release_blocked_) {
        res->message = "release blocked; explicit physical handoff and revocation required"; return;
      }
      h1_policy::State state; uint8_t mm = 0, pr = 0;
      if (!read(state, mm, pr)) { inhibit(); res->message = "fresh valid state required; output stopped"; return; }
      try {
        begin_exit(state); res->success = true;
        res->message = "caller asserted external support; supported release started; support is not machine verified";
      } catch (const std::exception& e) { inhibit(); res->message = e.what(); }
    }));
    services_.push_back(create_service<std_srvs::srv::Trigger>("~/revoke_output", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      inhibit(); res->success = true; res->message = "publication stopped; motor behavior is not verified";
    }));
  }
  timer_ = create_wall_timer(20ms, [this] {
      tick();
      publish_readiness();
    });
}
~PolicyNode() override { timer_.reset(); services_.clear(); velocity_.reset(); io_->stop(); }
private:
enum class Transition { None, Entry, Hold, Exit };
bool controlled_pd() const { return hardware_ && joint_command_mode_ == "position_pd"; }
const char* release_phase_name() const {
  if (release_blocked_) return "blocked";
  if (transition_ != Transition::Exit) return "none";
  switch (release_phase_) {
    case h1_policy::GuardedReleasePhase::Unloading: return "unloading";
    case h1_policy::GuardedReleasePhase::Settling: return "settling";
    case h1_policy::GuardedReleasePhase::DampingDown: return "damping_down";
    case h1_policy::GuardedReleasePhase::Blocked: return "blocked";
    case h1_policy::GuardedReleasePhase::Done: return "done";
  }
  return "invalid";
}
void record_release_block(const h1_policy::ReleaseBlockInfo& block, const char* source) {
  const char* reason = block.reason == h1_policy::ReleaseBlockReason::Both ? "both" :
      block.reason == h1_policy::ReleaseBlockReason::Speed ? "speed" : "timeout";
  const char* phase = block.previous_phase == h1_policy::GuardedReleasePhase::Unloading ? "unloading" :
      block.previous_phase == h1_policy::GuardedReleasePhase::Settling ? "settling" : "damping_down";
  const int i = block.policy_index;
  const int sdk_index = i == 17 ? 18 : i == 18 ? 17 : i == 24 ? 25 : i == 25 ? 24 : i;
  std::ostringstream out;
  out.precision(9);
  out << "last_release_block_reason=" << reason << " last_release_block_source=" << source
      << " last_release_block_phase=" << phase << " last_release_block_elapsed=" << block.elapsed
      << " last_release_block_policy_index=" << i << " last_release_block_sdk_index=" << sdk_index << " last_release_block_q=" << block.q
      << " last_release_block_dq=" << block.dq << " last_release_block_max_abs_dq=" << block.max_abs_dq
      << " last_release_block_cmd_q=" << last_control_.q[i] << " last_release_block_cmd_kp=" << last_control_.kp[i]
      << " last_release_block_cmd_kd=" << last_control_.kd[i];
  last_release_block_ = out.str();
  RCLCPP_WARN(get_logger(), "%s", last_release_block_.c_str());
}
bool policy_time_expired() const {
  return controlled_pd() && !continuous_navigation_ && max_policy_seconds_ > 0 &&
      controller_.mode() == h1_policy::Mode::ArmHold && now_seconds() >= policy_deadline_;
}
void begin_hold(const h1_policy::State& s) {
  transition_from_ = last_control_;
  transition_ = Transition::Hold; transition_started_ = false;
  if (!controller_.transition(h1_policy::Mode::Passive, s, now_seconds())) throw std::runtime_error("cannot begin hold");
  RCLCPP_WARN(get_logger(), "holding last output; external support required before release; physical safety not verified");
}
void begin_exit(const h1_policy::State& s) {
  release_ = std::make_unique<h1_policy::GuardedRelease>(last_control_, s, now_seconds());
  release_phase_ = h1_policy::GuardedReleasePhase::Unloading;
  transition_ = Transition::Exit; transition_started_ = false;
  if (!controller_.transition(h1_policy::Mode::Passive, s, now_seconds())) throw std::runtime_error("cannot begin exit");
  RCLCPP_WARN(get_logger(), "controlled exit requested; physical safety and motor torque not verified");
}
void create_publisher() {
  io_->open_output();
}
void inhibit() {
  publish_not_ready();
  last_policy_command_ = {0, 0, 0};
  active_ = false; shadow_ = false; transition_ = Transition::None; have_last_control_ = false;
  release_.reset(); release_blocked_ = false;
  gate_.revoke([this] { io_->close_output(); }); controller_.fault();
  std::lock_guard<std::mutex> l(mutex_);
  fault_.clear_after_inhibit();
}
void publish_not_ready() {
  ready_ = false;
  if (ready_publisher_) { std_msgs::msg::Bool msg; msg.data = false; ready_publisher_->publish(msg); }
}
bool command_fresh(double command_at) const {
  const double now = now_seconds();
  return command_at > 0 && now >= command_at && now - command_at < .4;
}
void publish_readiness() {
  h1_policy::State s; uint8_t machine = 0, pr = 0;
  double command_at = 0;
  { std::lock_guard<std::mutex> lock(mutex_); command_at = cmd_at_; }
  const bool next = navigation_enabled_ && active_ && controller_.mode() == h1_policy::Mode::ArmHold &&
      transition_ == Transition::None && (!hardware_ || (continuous_navigation_ && gate_.authorized() && command_fresh(command_at))) &&
      io_->output_present() && write_count_ > 0 && read(s, machine, pr);
  if (next && !ready_) ready_since_ = now_seconds();
  ready_ = next;
  std_msgs::msg::Bool msg; msg.data = next; ready_publisher_->publish(msg);
}
double now_seconds() const { return clock_(); }
bool read(
  h1_policy::State& s, uint8_t& machine, uint8_t& pr, double* sample_received = nullptr, uint32_t* sample_tick = nullptr,
  h1_policy::RemoteAxes* remote = nullptr
  ){
  std::lock_guard<std::mutex> l(mutex_);
  return read_locked(s, machine, pr, sample_received, sample_tick, remote);
}
bool read_locked(h1_policy::State& s, uint8_t& machine, uint8_t& pr, double* sample_received = nullptr,
    uint32_t* sample_tick = nullptr, h1_policy::RemoteAxes* remote = nullptr) {
  if (fault_.pending()) return false;
  if (!has_state_ || now_seconds() < received_ || now_seconds() - received_ > .1 || (hardware_ && !progress_.fresh(now_seconds()))) return false;
  LS msg = state_msg_;
  machine = msg.mode_machine();
  pr = msg.mode_pr();

  h1_policy::Joints q{}, dq{};
  for(int i = 0; i < 27; i++) {
    q[i] = msg.motor_state()[i].q();
    dq[i] = msg.motor_state()[i].dq();
  } s.q = h1_policy::from_sdk(q);
  s.dq = h1_policy::from_sdk(dq);
  for(int i = 0; i < 3; i++) s.gyro[i] = msg.imu_state().gyroscope()[i];

  auto quat = msg.imu_state().quaternion();
  if (!h1_policy::valid_low_state(s, {quat[0], quat[1], quat[2], quat[3]}, machine, pr, hardware_ ? 6 : 0, true)) return false;
  Eigen::Quaternionf rot(quat[0], quat[1], quat[2], quat[3]);
  auto g = rot.conjugate() * Eigen::Vector3f(0, 0, -1);
  for(int i = 0; i < 3; i++) s.gravity[i] = g[i];
  if (sample_received) *sample_received = received_;
  if (sample_tick) *sample_tick = msg.tick();
  if (remote) h1_policy::decode_remote_axes(msg.wireless_remote(), *remote);
  return true;
}
void tick(){
  if (hardware_ && shadow_) {
    h1_policy::State s; uint8_t machine = 0, pr = 0;
    if (!read(s, machine, pr)) { inhibit(); RCLCPP_ERROR(get_logger(), "shadow stopped: invalid state"); return; }
    try {
      h1_policy::Observation obs; h1_policy::Joints action, torque;
      controller_.shadow(s, obs, action, torque);
      if (++shadow_ticks_ % 50 == 0) {
        std::ostringstream line; line << "shadow zero command obs=[";
        for (auto x : obs) line << x << ',';
        line << "] action=["; for (auto x : action) line << x << ',';
        line << "] tau=["; for (auto x : torque) line << x << ',';
        line << "] ready=" << ((std::abs(s.q[3] - .9f) < get_parameter("arm_hold_knee_tolerance").as_double() && std::abs(s.q[9] - .9f) < get_parameter("arm_hold_knee_tolerance").as_double() && s.gravity[2] < -.9f) ? "false (manual preparation and authorization required)" : "false (knee/upright checks or manual preparation and authorization)") << " no LowCmd publisher";
        RCLCPP_INFO(get_logger(), "%s", line.str().c_str());
      }
    } catch (const std::exception& e) { inhibit(); RCLCPP_ERROR(get_logger(), "shadow fault: %s", e.what()); }
    return;
  }
  if(!active_) return;
  h1_policy::State s;
  uint8_t machine = 0, pr = 0;
  double sample_received = 0;
  uint32_t sample_tick = 0;
  h1_policy::RemoteAxes remote;
  if(!read(s, machine, pr, &sample_received, &sample_tick, &remote)) {
    if (hardware_) inhibit(); else { controller_.fault(); active_ = false; }
    RCLCPP_ERROR(get_logger(), "LowState stale or invalid; publication stopped, manual recovery required");
    return;
  }
  h1_policy::Command cached_command;
  double cached_command_at = 0;
  {
    std::lock_guard<std::mutex> l(mutex_);
    cached_command = cmd_;
    cached_command_at = cmd_at_;
  }
  const bool navigation_fresh = command_fresh(cached_command_at) && cached_command_at > ready_since_;
  const auto arbitration = h1_policy::arbitrate_velocity(
      cached_command, navigation_fresh, remote, true, remote_velocity_enabled_,
      static_cast<float>(max_linear_speed_), static_cast<float>(max_angular_speed_), .05f,
      remote_straight_only_, static_cast<float>(max_lateral_speed_));
  remote_active_ = arbitration.remote_active;
  remote_source_ = arbitration.source;
  auto c = (hardware_ || remote_straight_only_) ? h1_policy::Command{0, 0, 0} : cached_command;
  const bool nav_allowed = hardware_ && navigation_enabled_ && continuous_navigation_ && ready_ && navigation_fresh;
  const bool remote_allowed = hardware_ && remote_velocity_enabled_ &&
      controller_.mode() == h1_policy::Mode::ArmHold && gate_.authorized() &&
      transition_ == Transition::None && (remote_active_ ||
      (remote_straight_only_ && arbitration.source == h1_policy::VelocitySource::Remote));
  if (nav_allowed || remote_allowed) c = arbitration.command;
  if (!std::isfinite(cached_command_at) || (cached_command_at > 0 &&
      (now_seconds() < cached_command_at || now_seconds() - cached_command_at > .4))) {
    if (!remote_allowed) c = {0, 0, 0};
  }
  for(auto x:c) if(!std::isfinite(x)) {
      if (hardware_) inhibit(); else { controller_.fault(); active_ = false; }
      return;
    }
  c[0] = std::clamp(c[0], static_cast<float>(-max_linear_speed_), static_cast<float>(max_linear_speed_));
  c[1] = std::clamp(c[1], static_cast<float>(-max_lateral_speed_), static_cast<float>(max_lateral_speed_));
  c[2] = std::clamp(c[2], static_cast<float>(-max_angular_speed_), static_cast<float>(max_angular_speed_));
  last_policy_command_ = controller_.mode() == h1_policy::Mode::ArmHold ? c : h1_policy::Command{0, 0, 0};
  try{
    if (trained_guard_ && guard_armed_ && !trained_guard_->tripped()) {
      auto sdk_state = s; sdk_state.q = h1_policy::to_sdk(s.q); sdk_state.dq = h1_policy::to_sdk(s.dq);
      auto event = trained_guard_->observe(sdk_state, sample_tick, now_seconds());
      if (event) {
        const char* reason = event->reason == h1_policy::TrainedGuardReason::JointSpeed ? "joint_speed" :
            event->reason == h1_policy::TrainedGuardReason::JointPosition ? "joint_position" :
            event->reason == h1_policy::TrainedGuardReason::BaseAngularSpeed ? "base_angular_speed" : "tilt";
        std::ostringstream out; out.precision(9);
        out << "trained_guard_reason=" << reason << " trained_guard_sdk_index=" << event->sdk_index
            << " trained_guard_value=" << event->value << " trained_guard_limit=" << event->limit
            << " trained_guard_tick=" << event->tick << " trained_guard_elapsed=" << event->elapsed
            << " trained_guard_warmup=" << (event->warmup ? "true" : "false");
        guard_event_status_ = out.str();
        publish_not_ready();
        { std::lock_guard<std::mutex> l(mutex_); cmd_ = {0, 0, 0}; }
        last_policy_command_ = {0, 0, 0};
        transition_ = Transition::None; transition_started_ = false; release_.reset(); release_blocked_ = false;
        if (!controller_.transition(h1_policy::Mode::Passive, s, now_seconds())) throw std::runtime_error("guard Passive transition failed");
        RCLCPP_WARN(get_logger(), "training guard latched; native damping requested: %s", guard_event_status_.c_str());
      }
    }
    if (policy_time_expired()) {
      begin_hold(s);
      RCLCPP_WARN(get_logger(), "policy time budget exhausted; holding last output; external support required");
    }
    const bool policy_step = controller_.mode() == h1_policy::Mode::ArmHold && transition_ != Transition::Exit && transition_ != Transition::Hold;
    h1_policy::JointControl control{};
    std::unique_ptr<h1_policy::GuardedRelease> next_release;
    bool transition_finished = false;
    if (transition_ == Transition::Exit) {
      if (!release_) throw std::runtime_error("missing guarded release state");
      // Commit release progress only after a successful write. A newer state
      // can invalidate this tentative step before it reaches the motors.
      next_release = std::make_unique<h1_policy::GuardedRelease>(*release_);
      const auto result = next_release->step(s, now_seconds());
      release_phase_ = result.phase;
      if (result.blocked) {
        record_release_block(result.block, "snapshot");
        begin_hold(s);
        release_blocked_ = true;
        release_.reset();
        next_release.reset();
        control = transition_from_;
        RCLCPP_WARN(get_logger(), "release blocked; holding last output; position support is not guaranteed; explicit physical handoff and revocation required");
      } else {
        control = result.control;
        transition_finished = result.done;
      }
    } else if (transition_ == Transition::Hold) {
      control = transition_from_;
    } else {
      control = controller_.step_control(s, c, now_seconds());
    }
    if (transition_ == Transition::Entry) {
      if (!transition_started_) { transition_start_ = now_seconds(); transition_started_ = true; }
      const float progress = std::clamp(float((now_seconds() - transition_start_) / 3.0), 0.f, 1.f);
      control = h1_policy::blend_position_pd(transition_from_, control, progress);
      transition_finished = progress >= 1.f;
    }
    bool limited = false;
    int limited_joint = -1; float raw_q = 0.f;
    if (controlled_pd() && (controller_.mode() != h1_policy::Mode::Passive || transition_ == Transition::Exit || transition_ == Transition::Hold)) {
      auto projected = h1_policy::project_position_pd(s, control);
      for (int i = 0; i < 27; ++i) if (projected.limited[i]) { limited_joint = i; raw_q = control.q[i]; break; }
      control = projected.control;
      limited = limited_joint >= 0;
    }
    auto t = h1_policy::to_sdk(control.tau);
    auto q = h1_policy::to_sdk(control.q);
    auto kp = h1_policy::to_sdk(control.kp);
    auto kd = h1_policy::to_sdk(control.kd);
    for (float torque : t) {
      if (!std::isfinite(torque)) throw std::runtime_error("non-finite torque");
    }
    if (joint_command_mode_ == "position_pd")
      for (int i = 0; i < 27; ++i)
        if (!std::isfinite(q[i]) || !std::isfinite(kp[i]) || !std::isfinite(kd[i]))
          throw std::runtime_error("non-finite position PD command");
    LC out{};
    out.mode_machine() = machine;
    out.mode_pr() = pr;
    // Hardware Passive uses motor-side damping, as specified by the supplied
    // deployment guide. It must not leave a sampled nonzero torque on exit.
    const bool motor_damping = hardware_ && controller_.mode() == h1_policy::Mode::Passive && transition_ != Transition::Exit && transition_ != Transition::Hold;
    const auto damping = h1_policy::to_sdk(h1_policy::passive_damping_gains());
    for(int i = 0; i < 27; i++) {
      auto& m = out.motor_cmd()[i];
      m.mode() = 1;
      m.tau() = (motor_damping || joint_command_mode_ == "position_pd") ? 0.f : t[i];
      m.q() = !motor_damping && joint_command_mode_ == "position_pd" ? q[i] : 0.f;
      m.kp() = !motor_damping && joint_command_mode_ == "position_pd" ? kp[i] : 0.f;
      m.kd() = motor_damping ? damping[i] : (joint_command_mode_ == "position_pd" ? kd[i] : 0.f);
    } out.crc() = crc32_core(reinterpret_cast<uint32_t*>(&out), (sizeof(out) >> 2) - 1);
    if (hardware_) {
      std::lock_guard<std::mutex> l(mutex_);
      if (!gate_.authorized() || fault_.pending() || !has_state_ ||
          now_seconds() - received_ > .1 || !progress_.fresh(now_seconds()) ||
          !h1_policy::command_snapshot_fresh(sample_received, now_seconds()))
        throw std::runtime_error("state invalid before write");
      // A newer sample can arrive while calculating the outgoing command.
      // Never send a further unloading step when that sample is already fast.
      if (transition_ == Transition::Exit) {
        h1_policy::State latest; uint8_t latest_machine = 0, latest_pr = 0;
        if (!read_locked(latest, latest_machine, latest_pr))
          throw std::runtime_error("release state invalid before write");
        // Recheck both speed and total release time against the latest sample.
        // Neither candidate is committed until a write succeeds.
        auto rechecked = std::make_unique<h1_policy::GuardedRelease>(*release_);
        const auto corrected = rechecked->step(latest, now_seconds());
        if (corrected.blocked) {
          record_release_block(corrected.block, "newer_state");
          begin_hold(latest);
          release_blocked_ = true;
          release_.reset();
          RCLCPP_WARN(get_logger(), "release blocked by newer state; holding last output; position support is not guaranteed; explicit physical handoff and revocation required");
          return;
        }
        // Settling requires continuous quiet. If a newer sample interrupts it,
        // discard the tentative output and update the committed state with the
        // newer sample instead; this also prevents a late Done transition.
        const bool quiet_phase = release_phase_ == h1_policy::GuardedReleasePhase::Settling ||
            release_phase_ == h1_policy::GuardedReleasePhase::DampingDown ||
            release_phase_ == h1_policy::GuardedReleasePhase::Done;
        const bool sampled_quiet = std::all_of(s.dq.begin(), s.dq.end(),
                [](float dq) { return std::abs(dq) < h1_policy::kReleaseQuietSpeed; });
        if (quiet_phase && sampled_quiet && std::any_of(latest.dq.begin(), latest.dq.end(),
                [](float dq) { return std::abs(dq) >= h1_policy::kReleaseQuietSpeed; })) {
          release_phase_ = corrected.phase;
          release_ = std::move(rechecked);
          return;
        }
      }
      // Inference or command preparation may cross the deadline. Preserve the
      // last successfully written control; do not send the late policy result.
      if (policy_step && policy_time_expired()) {
        begin_hold(s);
        RCLCPP_WARN(get_logger(), "policy time budget exhausted; holding last output; external support required");
        return;
      }
      if (!io_->write(out)) throw std::runtime_error("LowCmd write failed");
      if (next_release) release_ = std::move(next_release);
    } else if (!io_->write(out)) throw std::runtime_error("LowCmd write failed");
    ++write_count_;
    // Preserve the most recent applied remote sample after the stick returns to center.
    if (remote_allowed && controlled_pd() && controller_.mode() == h1_policy::Mode::ArmHold &&
        transition_ == Transition::None) {
      RemotePdSample sample{sample_tick, write_count_, remote.ly, remote.rx, c, s.gyro[2], 0.f, 0.f};
      for (int i = 0; i < 6; ++i) {
        sample.left_error = std::max(sample.left_error, std::abs(control.q[i] - s.q[i]));
        sample.right_error = std::max(sample.right_error, std::abs(control.q[6 + i] - s.q[6 + i]));
      }
      last_remote_pd_ = sample;
    }
    if (limited && (++limited_frames_ == 1 || limited_frames_ % 50 == 0))
      RCLCPP_WARN(get_logger(), "position PD sample torque projection limited_frames=%lu policy_joint=%d raw_q=%g projected_q=%g sample_tau=%g; motor torque is not guaranteed", static_cast<unsigned long>(limited_frames_), limited_joint, raw_q, control.q[limited_joint], control.tau[limited_joint]);
    if (controlled_pd()) {
      if (motor_damping) { control = {}; control.kd = h1_policy::passive_damping_gains(); }
      last_control_ = control; have_last_control_ = true;
      if (transition_finished) { transition_ = Transition::None; release_.reset(); }
    }
    if (hardware_ && policy_step && !continuous_navigation_ && budget_.step()) {
      h1_policy::State latest; uint8_t current_machine = 0, current_pr = 0;
      if (!read(latest, current_machine, current_pr)) throw std::runtime_error("invalid state at policy budget exhaustion");
      if (controlled_pd()) begin_hold(latest);
      else if (!controller_.transition(h1_policy::Mode::Passive, latest, now_seconds()))
        throw std::runtime_error("cannot enter Passive at policy budget exhaustion");
      RCLCPP_WARN(get_logger(), "%s", controlled_pd() ? "policy budget exhausted; holding last output; external support required" : "policy budget exhausted; exiting control; motor behavior not verified");
    }
  }catch(const std::exception&e) {
    if (hardware_) inhibit(); else { controller_.fault(); active_ = false; }
    RCLCPP_ERROR(get_logger(), "Policy fault: %s", e.what());
  }
}
ProcessLock lock_;
std::string model_path_;
h1_policy::Controller controller_;
h1_policy::HardwareGate gate_;
h1_policy::PolicyBudget budget_;
int max_policy_steps_ = 0;
std::string joint_command_mode_;
std::string protection_profile_, guard_hash_;
std::vector<double> train_guard_speeds_, train_guard_lower_, train_guard_upper_, train_guard_defaults_;
std::vector<std::string> train_guard_names_;
std::unique_ptr<h1_policy::TrainedGuard> trained_guard_;
std::string guard_event_status_ = "trained_guard_reason=none trained_guard_sdk_index=-1 trained_guard_value=0 trained_guard_limit=0 trained_guard_tick=0 trained_guard_elapsed=0 trained_guard_warmup=false";
double guard_prearm_max_ = 0;
int guard_prearm_index_ = -1;
bool guard_armed_ = false;
h1_policy::TickProgress progress_;
bool hardware_ = false, output_enabled_ = false, debug_confirmed_ = false, exclusive_confirmed_ = false, shadow_ = false;
double max_policy_seconds_ = 0, policy_deadline_ = 0;
  bool navigation_enabled_ = false, continuous_navigation_ = false, ready_ = false, remote_velocity_enabled_ = false, remote_straight_only_ = false;
double max_linear_speed_ = 0.2, max_lateral_speed_ = 0.15, max_angular_speed_ = 0.5;
double ready_since_ = 0;
unsigned shadow_ticks_ = 0;
Transition transition_ = Transition::None;
h1_policy::JointControl last_control_{}, transition_from_{};
bool have_last_control_ = false, transition_started_ = false;
std::unique_ptr<h1_policy::GuardedRelease> release_;
h1_policy::GuardedReleasePhase release_phase_ = h1_policy::GuardedReleasePhase::Unloading;
bool release_blocked_ = false;
std::string last_release_block_ = "last_release_block_reason=none";
double transition_start_ = 0;
uint64_t limited_frames_ = 0;
uint64_t write_count_ = 0;
bool active_ = false, has_state_ = false;
std::string urdf_path_;
h1_policy::FaultLatch fault_;
mutable std::mutex mutex_;
LS state_msg_{};
double received_ = 0, cmd_at_ = 0;
h1_policy::Command cmd_{}, last_policy_command_{};
struct RemotePdSample {
  uint32_t tick;
  uint64_t write_count;
  float ly, rx;
  h1_policy::Command cmd;
  float gyro_z, left_error, right_error;
};
std::optional<RemotePdSample> last_remote_pd_;
  h1_policy::VelocitySource remote_source_ = h1_policy::VelocitySource::Zero;
  bool remote_active_ = false;
std::function<double()> clock_;
std::unique_ptr<LowLevelIo> io_;
rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_publisher_;
std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> services_;
rclcpp::TimerBase::SharedPtr timer_;

  const char* remote_source_name() const {
    switch (remote_source_) {
      case h1_policy::VelocitySource::Navigation: return "navigation";
      case h1_policy::VelocitySource::Remote: return "remote";
      default: return "zero";
    }
  }
};

} // namespace h1_policy
