#include "h1_2_voice_control/m2_input.hpp"

#include <alsa/asoundlib.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <system_error>

#include <nlohmann/json.hpp>

namespace h1_2_voice_control
{
namespace
{
using Json = nlohmann::json;

void parse_event(const std::string & body, const M2Input::Wake & wake)
{
  auto event = Json::parse(body, nullptr, false);
  if (!event.is_object() || event["type"] != "aiui_event") {return;}
  auto & content = event["content"];
  if (!content.is_object() ||
    (content["eventType"] != 4 && content["eventType"] != "4")) {return;}

  // R818 manual shows an object, SDK receives JSON encoded as a string.
  auto info = content["info"];
  if (info.is_string()) {info = Json::parse(info.get<std::string>(), nullptr, false);}
  if (!info.is_object()) {return;}
  auto & ivw = info["ivw"].is_object() ? info["ivw"] : info;
  auto & keyword = ivw.contains("keyword") ? ivw["keyword"] : info["keyword"];
  auto & angle = ivw["angle"];
  int degrees = -1;
  if (angle.is_number_integer() && angle.get<double>() >= 0 && angle.get<double>() <= 360) {
    degrees = angle.get<int>() % 360;
  }
  if (wake) {wake(keyword.is_string() ? keyword.get<std::string>() : "", degrees);}
}

void consume(std::string & bytes, const M2Input::Wake & wake)
{
  // A5, user ID, type, little-endian length, message ID, JSON, additive checksum.
  while (bytes.size() >= 8) {
    if (bytes.compare(0, 3, "\xA5\x01\x04") != 0) {
      bytes.erase(0, 1);
      continue;
    }
    const size_t size = 8u + static_cast<uint8_t>(bytes[3]) +
      256u * static_cast<uint8_t>(bytes[4]);
    if (size > 1024) {
      bytes.erase(0, 1);
      continue;
    }
    if (bytes.size() < size) {return;}
    if (static_cast<uint8_t>(std::accumulate(bytes.begin(), bytes.begin() + size, 0)) != 0) {
      bytes.erase(0, 1);
      continue;
    }
    parse_event(bytes.substr(7, size - 8), wake);
    bytes.erase(0, size);
  }
}

void read_serial(const std::string & path, const std::atomic<bool> & running,
  const M2Input::Wake & wake)
{
  struct Port
  {
    int fd;
    ~Port() {if (fd >= 0) {close(fd);}}
  } port{open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC)};
  termios config{};
  if (port.fd < 0 || tcgetattr(port.fd, &config) < 0) {
    throw std::system_error(errno, std::generic_category());
  }
  cfmakeraw(&config);
  config.c_cflag &= ~(CSTOPB | CRTSCTS);
  config.c_cflag |= CREAD | CLOCAL;
  if (cfsetspeed(&config, B115200) < 0 || tcsetattr(port.fd, TCSAFLUSH, &config) < 0) {
    throw std::system_error(errno, std::generic_category());
  }
  std::string bytes;
  pollfd pfd{port.fd, POLLIN, 0};
  while (running) {
    int ready = poll(&pfd, 1, 100);
    if (ready == 0 || (ready < 0 && errno == EINTR)) {continue;}
    if (ready < 0) {throw std::system_error(errno, std::generic_category());}
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::runtime_error("serial disconnected");
    }
    char buffer[512];
    auto n = read(port.fd, buffer, sizeof(buffer));
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) {continue;}
    if (n < 0) {throw std::system_error(errno, std::generic_category());}
    if (n == 0) {throw std::runtime_error("serial EOF");}
    bytes.append(buffer, n);
    consume(bytes, wake);
  }
}

void read_pcm(const std::string & device, const std::atomic<bool> & running,
  const M2Input::Pcm & pcm)
{
  auto check = [](int result) {
      if (result < 0) {throw std::runtime_error(snd_strerror(result));}
    };
  snd_pcm_t * raw = nullptr;
  check(snd_pcm_open(&raw, device.c_str(), SND_PCM_STREAM_CAPTURE, SND_PCM_NONBLOCK));
  std::unique_ptr<snd_pcm_t, decltype(&snd_pcm_close)> handle(raw, snd_pcm_close);
  check(snd_pcm_set_params(raw, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
    1, 16000, 1, 100000));
  std::vector<int16_t> frame(320);
  size_t filled = 0;
  while (running) {
    const auto n = snd_pcm_readi(raw, frame.data() + filled, frame.size() - filled);
    if (n == -EAGAIN || n == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    if (n == -EINTR) {continue;}
    if (n == -EPIPE) {
      check(snd_pcm_prepare(raw));
      filled = 0;
      continue;
    }
    check(n);
    filled += n;
    if (filled == frame.size()) {
      if (pcm && running) {pcm(frame);}
      filled = 0;
    }
  }
}
}  // namespace

void M2Input::start(const std::string & serial_port, const std::string & pcm_device,
  Wake wake, Pcm pcm, Error error)
{
  std::lock_guard<std::mutex> lock(lifecycle_);
  join_readers();
  running_ = true;
  auto run = [this, error](auto reader, auto path, auto callback) {
      try {
        reader(path, running_, callback);
      } catch (const std::exception & e) {
        if (error && running_) {error(path + ": " + e.what());}
      }
    };
  if (!serial_port.empty()) {uart_ = std::thread(run, read_serial, serial_port, wake);}
  if (!pcm_device.empty()) {audio_ = std::thread(run, read_pcm, pcm_device, pcm);}
}

void M2Input::join_readers()
{
  running_ = false;
  if (uart_.joinable()) {uart_.join();}
  if (audio_.joinable()) {audio_.join();}
}

void M2Input::stop()
{
  std::lock_guard<std::mutex> lock(lifecycle_);
  join_readers();
}
}  // namespace h1_2_voice_control
