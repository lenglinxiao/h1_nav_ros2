#include "h1_2_voice_control/aiui_client.hpp"
#include "h1_2_voice_control/m2_input.hpp"
#include "h1_2_voice_control/player.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <mutex>

namespace h1_2_voice_control {
using namespace std::chrono_literals;
using String = std_msgs::msg::String;
using Empty = std_msgs::msg::Empty;
using Angle = std_msgs::msg::Int32;
using Clock = std::chrono::steady_clock;

static std::string env(const char *name) {
  const char *s = std::getenv(name);
  return s ? s : "";
}

class VoiceNode final : public rclcpp::Node {
 public:
  explicit VoiceNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("h1_2_voice_control", options) {
    status_ = create_publisher<String>("/h1_2/voice/status", rclcpp::QoS(1).transient_local());
    recognized_ = create_publisher<String>("/h1_2/voice/recognized", 5);
    wake_ = create_publisher<String>("/h1_2/voice/wakeup", 5);
    direction_ = create_publisher<Angle>("/h1_2/voice/direction", 5);
    speak_ = create_subscription<String>("/h1_2/voice/speak", 1,
        [this](const String &msg) { speak(msg.data); });
    stop_ = create_subscription<Empty>("/h1_2/voice/stop", 1,
        [this](const Empty &) { reset("stopped"); });
    listen_ = create_subscription<Empty>("/h1_2/voice/listen", 1,
        [this](const Empty &) { listen(); });

    speaker_ = declare_parameter("device.speaker", "plughw:CARD=Device,DEV=0");
    mic_ = declare_parameter("device.microphone", "plughw:CARD=XFMDPV0018,DEV=0");
    const auto port = declare_parameter("device.serial_port", "/dev/wheeltec_mic");
    tts_ = declare_parameter("tts.enabled", true);
    cache_ = declare_parameter("tts.cache_enabled", false);
    asr_ = declare_parameter("asr.enabled", false);
    const bool wakeup = declare_parameter("wakeup.enabled", false);
    listen_sec_ = bounded("asr.listen_sec", 6, 1, 30);
    timeout_ = bounded("tts.timeout_sec", 30, 1, 120);
    if ((wakeup && port.empty()) || (asr_ && mic_.empty()) || (tts_ && speaker_.empty()))
      throw std::invalid_argument("Missing device for enabled voice feature");
    AiuiClient::Options cfg;
    cfg.voice_name = declare_parameter("tts.voice_name", "x4_lingxiaoying_em_v2");
    cfg.speed = bounded("tts.speed", 50, 0, 100);
    cfg.volume = bounded("tts.volume", 80, 0, 100);
    cfg.pitch = bounded("tts.pitch", 50, 0, 100);
    cfg.enable_asr = asr_;
    cfg.appid = env("AIUI_APPID");
    cfg.app_key = env("AIUI_APP_KEY");
    cfg.api_secret = env("AIUI_API_SECRET");
    cfg.work_dir = env("HOME") + "/.local/share/h1-2/aiui";
    timer_ = create_wall_timer(10ms, [this] { tick(); });
    if (wakeup) {
      serial_.start(port, "", [this](const std::string &word, int angle) {
        std::lock_guard<std::mutex> lock(mu_);
        pending_wake_ = true;
        word_ = word;
        angle_ = angle;
      }, {}, [this](const std::string &e) { inputError(e, true); });
    }
    if (tts_ || asr_) {
      try {
        if (cfg.appid.empty() || cfg.app_key.empty()) {
          unavailable_ = "missing_credentials";
        } else {
          AiuiClient::Callbacks cb;
          cb.audio = [this](const int16_t *p, size_t n, bool end) {
            std::lock_guard<std::mutex> lock(mu_);
            if (!accept_audio_ || complete_) return;
            if (n > 16000 * 120 - incoming_.size() || (!p && n)) {
              failure_ = "invalid_audio";
              return;
            }
            if (n) incoming_.insert(incoming_.end(), p, p + n);
            complete_ = end;
          };
          cb.transcript = [this](const std::string &text) {
            std::lock_guard<std::mutex> lock(mu_);
            if (!text.empty() && texts_.size() < 32) texts_.push_back(text);
          };
          cb.error = [this](const std::string &e) { inputError(e, false); };
          client_ = std::make_unique<AiuiClient>(cfg, std::move(cb));
          client_->start();
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "AIUI startup: %s", e.what());
        client_.reset();
        unavailable_ = "aiui_start_failed";
      }
    }
    report(unavailable_.empty() ? "idle" : "error:" + unavailable_);
  }

  ~VoiceNode() override {
    serial_.stop();
    recorder_.stop();
    if (client_) client_->stop();
  }

 private:
  enum class State { Idle, Synthesizing, Playing, Listening };
  State state_ = State::Idle;

  int bounded(const char *name, int value, int min, int max) {
    int x = declare_parameter<int>(name, value);
    if (x < min || x > max) throw std::invalid_argument(name);
    return x;
  }

  void inputError(const std::string &error, bool serial) {
    std::lock_guard<std::mutex> lock(mu_);
    (serial ? serial_error_ : failure_) = error;
  }

  void publish(const rclcpp::Publisher<String>::SharedPtr &pub, const std::string &text) {
    String msg;
    msg.data = text;
    pub->publish(msg);
  }

  void report(const std::string &status) {
    if (status.rfind("error:", 0) == 0)
      RCLCPP_WARN(get_logger(), "%s", status.c_str());
    publish(status_, status);
  }

  void reset(const std::string &status) {
    auto previous = state_;
    state_ = State::Idle;
    player_.stop();
    recorder_.stop();
    try {
      if (previous == State::Listening && status == "listen_finished") {
        client_->end_asr();  // Allow the server to finish the transcript.
      } else if (previous == State::Synthesizing || previous == State::Listening ||
                 (client_ && status == "stopped")) {
        client_->cancel();
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "AIUI stop: %s", e.what());
    }
    {
      std::lock_guard<std::mutex> lock(mu_);
      accept_audio_ = complete_ = false;
      incoming_.clear();
      if (status == "stopped") {
        pending_wake_ = false;
        texts_.clear();
      }
    }
    audio_.clear();
    report(status);
  }

  void play() {
    state_ = State::Playing;
    if (audio_.empty()) throw std::runtime_error("empty_audio");
    player_.start(speaker_);
    deadline_ = Clock::now() + 5s + std::chrono::milliseconds(audio_.size() / 16);
    report("playing");
  }

  void speak(const std::string &text) {
    if (!tts_) return report("error:tts_disabled");
    if (!client_) return report("error:" + unavailable_);
    if (text.size() > 2048 || text.find_first_not_of(" \r\n\t") == std::string::npos ||
        text.find('\0') != std::string::npos) return report("error:invalid_text");
    if (state_ != State::Idle) return report("busy");
    try {
      if (cache_ && text == cached_text_) {
        audio_ = cached_audio_;
        return play();
      }
      text_ = text;
      state_ = State::Synthesizing;
      deadline_ = Clock::now() + std::chrono::seconds(timeout_);
      {
        std::lock_guard<std::mutex> lock(mu_);
        accept_audio_ = true;
      }
      report("synthesizing");
      client_->speak(text);
    } catch (const std::exception &e) {
      reset(std::string("error:") + e.what());
    }
  }

  void listen() {
    if (!asr_) return report("error:asr_disabled");
    if (!client_) return report("error:" + unavailable_);
    if (state_ != State::Idle) return report("busy");
    try {
      client_->begin_asr();
      state_ = State::Listening;
      deadline_ = Clock::now() + std::chrono::seconds(listen_sec_);
      recorder_.start("", mic_, {}, [this](const std::vector<int16_t> &frame) {
        try {
          client_->feed_asr(frame.data(), frame.size());
        } catch (const std::exception &e) { inputError(e.what(), false); }
      }, [this](const std::string &e) { inputError(e, false); });
      report("listening");
    } catch (const std::exception &e) {
      reset(std::string("error:") + e.what());
    }
  }

  void tick() {
    std::string error, serial_error, word;
    std::deque<std::string> texts;
    bool ready = false, wake = false;
    int angle = -1;
    {
      std::lock_guard<std::mutex> lock(mu_);
      failure_.swap(error);
      serial_error_.swap(serial_error);
      texts_.swap(texts);
      if (pending_wake_) {
        pending_wake_ = false;
        wake = true;
        word.swap(word_);
        angle = angle_;
      }
      if (complete_) {
        ready = true;
        complete_ = accept_audio_ = false;
        incoming_.swap(audio_);
      }
    }
    if (!serial_error.empty()) report("error:serial:" + serial_error);
    for (const auto &text : texts) publish(recognized_, text);
    if (!texts.empty() && state_ == State::Listening) reset("listen_finished");
    if (wake) {
      publish(wake_, word);
      if (angle >= 0) {
        Angle msg;
        msg.data = angle;
        direction_->publish(msg);
      }
      if (asr_ && state_ == State::Idle && error.empty()) listen();
    }
    if (!error.empty()) return reset("error:" + error);
    try {
      if (state_ == State::Idle) return;
      if (Clock::now() > deadline_)
        return reset(state_ == State::Listening ? "listen_finished" : "error:timeout");
      if (state_ == State::Synthesizing && ready) {
        if (cache_ && !audio_.empty()) {
          cached_text_ = text_;
          cached_audio_ = audio_;
        }
        play();
      }
      if (state_ == State::Playing && player_.pump(audio_)) reset("completed");
    } catch (const std::exception &e) {
      reset(std::string("error:") + e.what());
    }
  }

  rclcpp::Publisher<String>::SharedPtr status_, recognized_, wake_;
  rclcpp::Publisher<Angle>::SharedPtr direction_;
  rclcpp::Subscription<String>::SharedPtr speak_;
  rclcpp::Subscription<Empty>::SharedPtr stop_, listen_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string speaker_, mic_, unavailable_, text_, cached_text_;
  bool tts_, asr_, cache_;
  int timeout_, listen_sec_;
  Clock::time_point deadline_;
  std::vector<int16_t> audio_, cached_audio_;
  Player player_;
  // SDK callbacks and the two input threads only write this mailbox.
  std::mutex mu_;
  bool accept_audio_ = false, complete_ = false, pending_wake_ = false;
  int angle_ = -1;
  std::string word_, failure_, serial_error_;
  std::vector<int16_t> incoming_;
  std::deque<std::string> texts_;
  std::unique_ptr<AiuiClient> client_;
  M2Input serial_, recorder_;
};
}  // namespace h1_2_voice_control

#ifndef H1_VOICE_TEST
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<h1_2_voice_control::VoiceNode>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("voice"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
