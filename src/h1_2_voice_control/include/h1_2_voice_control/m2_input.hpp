#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace h1_2_voice_control
{
class M2Input
{
public:
  using Wake = std::function<void(const std::string &, int)>;
  using Pcm = std::function<void(const std::vector<int16_t> &)>;
  using Error = std::function<void(const std::string &)>;

  // Empty paths disable their respective channels. Callbacks run on the reader
  // threads, may overlap, and must not invoke start/stop or destroy the reader.
  void start(const std::string & serial_port, const std::string & pcm_device,
    Wake wake, Pcm pcm, Error error);
  void stop();
  ~M2Input() {stop();}

private:
  void join_readers();
  std::mutex lifecycle_;
  std::atomic<bool> running_{false};
  std::thread uart_, audio_;
};
}  // namespace h1_2_voice_control
