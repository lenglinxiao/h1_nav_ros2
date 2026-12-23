#pragma once

#include "dex5_command.hpp"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include "unitree/idl/hg/HandCmd_.hpp"
#include "unitree/idl/hg/HandState_.hpp"
#include "unitree/robot/channel/channel_publisher.hpp"
#include "unitree/robot/channel/channel_subscriber.hpp"

namespace h1_2_arm_teach {
using namespace h1_2_arm_trajectory;
using HandPair = std::array<HandShape, 2>;

inline bool has_hand_action(const HandPair& pair) {
  return pair[0] != HandShape::None || pair[1] != HandShape::None;
}

// The arm loop must keep publishing and polling quit while fingers move.
class TeachHands {
  using Clock = std::chrono::steady_clock;
  using State = unitree_hg::msg::dds_::HandState_;
  using Publisher = unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::HandCmd_>;
  using Subscriber = unitree::robot::ChannelSubscriber<State>;
  struct Input {
    std::mutex mutex;
    Clock::time_point received{};
    HandPose q{};

    void update(const State& state) {
      const auto& motors = state.motor_state();
      std::lock_guard<std::mutex> lock(mutex);
      received = {};
      if (motors.size() != q.size()) return;
      for (auto code : state.error()) if (code) return;
      for (size_t i = 0; i < 16; ++i)
        if (motors[i].mode() != 1 || motors[i].motorstate()) return;
      for (size_t i = 0; i < q.size(); ++i) {
        q[i] = motors[i].q();
        if (!std::isfinite(q[i]) || std::abs(q[i]) > 1.83) return;
      }
      received = Clock::now();
    }

    bool read(HandPose& out) {
      std::lock_guard<std::mutex> lock(mutex);
      if (received == Clock::time_point{} || Clock::now() - received > std::chrono::milliseconds(100))
        return false;
      out = q;
      return true;
    }
  };
  std::array<std::shared_ptr<Input>, 2> inputs;
  std::array<std::unique_ptr<Subscriber>, 2> readers;
  std::array<std::unique_ptr<Publisher>, 2> writers;
  std::array<HandPose, 2> initial{}, start{}, measured{};
  Clock::time_point waiting{}, moving{}, stable{};
  static std::string topic(size_t i) { return i == 0 ? "rt/dex5/left/" : "rt/dex5/right/"; }

public:
  void observe(bool left_only = false) {
    for (size_t i = 0; i < (left_only ? 1u : 2u); ++i) {
      try {
        auto input = std::make_shared<Input>();
        readers[i] = std::make_unique<Subscriber>(topic(i) + "state");
        readers[i]->InitChannel([input](const void* msg) {
          input->update(*static_cast<const State*>(msg));
        }, 1);
        inputs[i] = input;
      } catch (...) { inputs[i].reset(); }
    }
  }

  bool feedback_ready(size_t side) {
    HandPose sample{};
    return inputs[side] && inputs[side]->read(sample);
  }

  void finish() {
    for (auto& writer : writers) writer.reset();
    waiting = moving = stable = {};
  }

  bool begin(const std::vector<HandPair>& points, std::string& reason) {
    finish();
    for (size_t i = 0; i < 2; ++i) {
      if (std::none_of(points.begin(), points.end(),
                       [i](const HandPair& p) { return p[i] != HandShape::None; })) continue;
      if (!inputs[i] || !inputs[i]->read(initial[i])) {
        reason = i ? "right_hand_invalid" : "left_hand_invalid";
        finish();
        return false;
      }
      try {
        writers[i] = std::make_unique<Publisher>(topic(i) + "cmd");
        writers[i]->InitChannel();
      } catch (...) {
        reason = "hand_init_failed";
        finish();
        return false;
      }
    }
    return true;
  }

  bool fresh(std::string& reason) {
    for (size_t i = 0; i < 2; ++i) {
      if (writers[i] && !inputs[i]->read(measured[i])) {
        reason = i ? "right_hand_invalid" : "left_hand_invalid";
        return false;
      }
    }
    return true;
  }

  // Called only after the last arm frame for the point. A nonempty reason is fatal.
  bool step(const HandPair& pair, bool at_target, Clock::time_point now, std::string& reason) {
    if (waiting == Clock::time_point{}) waiting = now;
    if (now - waiting > std::chrono::seconds(3)) {
      reason = moving == Clock::time_point{} ? "arm_not_at_hand_point" : "hand_not_at_target";
      return false;
    }
    if (!at_target) {
      if (moving != Clock::time_point{}) reason = "arm_left_hand_point";
      return false;
    }
    if (moving == Clock::time_point{}) {
      start = measured;
      moving = now;
    }
    const double progress = std::chrono::duration<double>(now - moving).count() / 2.0;
    bool reached = progress >= 1;
    for (size_t i = 0; i < 2; ++i) {
      if (pair[i] == HandShape::None) continue;
      const auto q = web_hand_target(start[i], pair[i], progress, i == 0, initial[i]);
      reached &= near_pose(measured[i], q);
      bool ok = false;
      try { ok = writers[i] && writers[i]->Write(dex5_command(q)); } catch (...) {}
      if (!ok) { reason = "hand_write_failed"; return false; }
    }
    if (!reached) stable = {};
    else if (stable == Clock::time_point{}) stable = now;
    const double hold = pair[0] == HandShape::Fist || pair[1] == HandShape::Fist ? kFistHold : kOpenHold;
    if (!reached || std::chrono::duration<double>(now - stable).count() < hold) return false;
    waiting = moving = stable = {};
    return true;
  }
};
}  // namespace h1_2_arm_teach
