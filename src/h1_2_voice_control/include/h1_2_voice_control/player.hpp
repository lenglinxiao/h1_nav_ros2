#pragma once
#include <alsa/asoundlib.h>
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace h1_2_voice_control {
// Accessed only from the single-threaded ROS executor. Nonblocking writes let
// the stop subscription run even if the USB device has stopped consuming PCM.
class Player {
 public:
  Player() = default;
  Player(const Player &) = delete;
  Player &operator=(const Player &) = delete;
  ~Player() { stop(); }

  void start(const std::string &device) {
    stop();
    check(snd_pcm_open(&pcm_, device.c_str(), SND_PCM_STREAM_PLAYBACK, SND_PCM_NONBLOCK));
    check(snd_pcm_set_params(pcm_, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                             1, 16000, 1, 100000));
  }

  bool pump(const std::vector<int16_t> &samples) {
    if (!pcm_) throw std::logic_error("playback not open");
    if (offset_ < samples.size()) {
      const auto n = snd_pcm_writei(pcm_, samples.data() + offset_,
                                    std::min<size_t>(1600, samples.size() - offset_));
      if (n == -EAGAIN) return false;
      if (n < 0) check(snd_pcm_recover(pcm_, static_cast<int>(n), 1));
      else offset_ += static_cast<size_t>(n);
      return false;
    }
    const int rc = snd_pcm_drain(pcm_);
    if (rc == -EAGAIN) return false;
    check(rc);
    stop();
    return true;
  }

  void stop() noexcept {
    if (pcm_) {
      snd_pcm_drop(pcm_);
      snd_pcm_close(pcm_);
      pcm_ = nullptr;
    }
    offset_ = 0;
  }

 private:
  void check(int rc) {
    if (rc >= 0) return;
    stop();
    throw std::runtime_error(std::string("ALSA: ") + snd_strerror(rc));
  }
  snd_pcm_t *pcm_ = nullptr;
  size_t offset_ = 0;
};
}  // namespace h1_2_voice_control
