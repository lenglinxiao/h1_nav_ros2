#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace h1_2_voice_control {

class AiuiClient {
 public:
  struct Options {
    std::string appid, app_key, voice_name, work_dir;
    bool enable_asr = false;
    int volume = 80, speed = 50, pitch = 50;
    std::string api_secret;
  };
  struct Callbacks {
    // SDK thread. Copy PCM before returning. Never re-enter the client here.
    // PCM is signed 16-bit mono, 16000 Hz. Last argument marks the final block.
    std::function<void(const int16_t*, size_t, bool)> audio;
    std::function<void(const std::string&)> transcript, error;
  };

  AiuiClient(Options options, Callbacks callbacks);
  ~AiuiClient();
  void start();
  void stop() noexcept;
  void speak(const std::string& text);
  void cancel();
  void begin_asr();
  void feed_asr(const int16_t* samples, size_t count);
  void end_asr();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace h1_2_voice_control
