#include "h1_2_voice_control/m2_input.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <future>
#include <numeric>

namespace
{
using namespace std::chrono_literals;
using h1_2_voice_control::M2Input;

std::string packet(const std::string & json)
{
  std::string bytes("\xA5\x01\x04\0\0\x01\0", 7);
  bytes[3] = static_cast<char>(json.size());
  bytes[4] = static_cast<char>(json.size() >> 8);
  bytes += json;
  bytes += static_cast<char>(-std::accumulate(bytes.begin(), bytes.end(), 0));
  return bytes;
}

TEST(M2Input, PseudoTerminal)
{
  int fd = posix_openpt(O_RDWR | O_NOCTTY);
  ASSERT_GE(fd, 0);
  ASSERT_EQ(grantpt(fd), 0);
  ASSERT_EQ(unlockpt(fd), 0);
  std::vector<std::pair<std::string, int>> events;
  std::promise<void> done;
  M2Input input;
  input.start(ptsname(fd), "", [&](const auto & keyword, int angle) {
      events.emplace_back(keyword, angle);
      if (events.size() == 2) {done.set_value();}
    }, {}, [](const auto & error) {ADD_FAILURE() << error;});
  termios config{};
  for (int i = 0; i < 100; ++i) {
    ASSERT_EQ(tcgetattr(fd, &config), 0);
    if (cfgetispeed(&config) == B115200) {break;}
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(cfgetispeed(&config), B115200);
  auto valid = packet(R"({"type":"aiui_event","content":{"eventType":4,"info":{"keyword":"one"}}})");
  auto bad = valid;
  bad.back() ^= 1;
  auto stream = "noise" + bad + packet("{") +
    packet(R"({"type":"aiui_event","content":{"eventType":3,"info":{}}})") + valid +
    packet(R"({"type":"aiui_event","content":{"eventType":"4","info":"{\"ivw\":{\"keyword\":\"two\",\"angle\":125}}"}})");
  ASSERT_EQ(write(fd, stream.data(), 9), 9);
  ASSERT_EQ(write(fd, stream.data() + 9, stream.size() - 9), ssize_t(stream.size() - 9));
  EXPECT_EQ(done.get_future().wait_for(2s), std::future_status::ready);
  input.stop();
  close(fd);
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0], std::make_pair(std::string("one"), -1));
  EXPECT_EQ(events[1], std::make_pair(std::string("two"), 125));
}

TEST(M2Input, DisabledAndSyntheticCapture)
{
  std::promise<size_t> samples;
  bool delivered = false;
  M2Input input;
  input.start("", "", {}, {}, [](const auto &) {ADD_FAILURE();});
  input.start("", "null", {}, [&](const auto & frame) {
      if (!delivered) {
        delivered = true;
        samples.set_value(frame.size());
      }
    }, [](const auto & error) {ADD_FAILURE() << error;});
  auto result = samples.get_future();
  ASSERT_EQ(result.wait_for(2s), std::future_status::ready);
  input.stop();
  EXPECT_EQ(result.get(), 320u);
}
}  // namespace
