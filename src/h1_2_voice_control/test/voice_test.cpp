#include <gtest/gtest.h>
#define H1_VOICE_TEST
#include "../src/voice_node.cpp"

namespace h1_2_voice_control {
struct AiuiClient::Impl { Callbacks cb; };
static int requests, cancels;
AiuiClient::AiuiClient(Options, Callbacks cb) : impl_(new Impl{std::move(cb)}) {}
AiuiClient::~AiuiClient() = default;
void AiuiClient::start() {}
void AiuiClient::stop() noexcept {}
void AiuiClient::cancel() { ++cancels; }
void AiuiClient::speak(const std::string &text) {
  ++requests;
  if (text == "timeout") return;
  if (text == "failure") return impl_->cb.error("mock_failure");
  std::vector<int16_t> samples(1600, 0);
  impl_->cb.audio(samples.data(), 800, false);
  impl_->cb.audio(samples.data() + 800, 800, true);
}
void AiuiClient::begin_asr() {}
void AiuiClient::end_asr() {}
void AiuiClient::feed_asr(const int16_t *, size_t n) {
  if (n && impl_->cb.transcript) {
    impl_->cb.transcript("识别测试");
    impl_->cb.transcript = nullptr;
  }
}

class VoiceTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
    setenv("ROS_DOMAIN_ID", "177", 1);
    unsetenv("CYCLONEDDS_URI");
    unsetenv("FASTRTPS_DEFAULT_PROFILES_FILE");
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void init(bool credentials = true, bool asr = false) {
    setenv("AIUI_APPID", credentials ? "test" : "", 1);
    setenv("AIUI_APP_KEY", credentials ? "test" : "", 1);
    requests = cancels = 0;
    auto opts = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("device.speaker", "null"),
      rclcpp::Parameter("device.microphone", "null"),
      rclcpp::Parameter("asr.enabled", asr),
      rclcpp::Parameter("tts.timeout_sec", 1),
      rclcpp::Parameter("tts.cache_enabled", true)});
    voice = std::make_shared<VoiceNode>(opts);
    probe = std::make_shared<rclcpp::Node>("voice_probe");
    exec.add_node(voice);
    exec.add_node(probe);
    status = probe->create_subscription<String>("/h1_2/voice/status",
      rclcpp::QoS(10).transient_local(), [this](const String &s){ results.push_back(s.data); });
    pub = probe->create_publisher<String>("/h1_2/voice/speak", 1);
    stop = probe->create_publisher<Empty>("/h1_2/voice/stop", 1);
    listen = probe->create_publisher<Empty>("/h1_2/voice/listen", 1);
    ASSERT_TRUE(wait([this]{return pub->get_subscription_count() && stop->get_subscription_count()
        && listen->get_subscription_count() && !results.empty();}));
  }
  bool wait(const std::function<bool()> &done) {
    auto end = Clock::now() + 4s;
    while (Clock::now() < end) {
      exec.spin_some();
      if (done()) return true;
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }
  bool expect(const std::string &value) {
    bool ok = wait([&]{return std::find(results.begin(), results.end(), value) != results.end();});
    results.clear();
    return ok;
  }
  void send(std::string text) {String m; m.data = text; pub->publish(m);}
  rclcpp::executors::SingleThreadedExecutor exec;
  std::shared_ptr<VoiceNode> voice;
  rclcpp::Node::SharedPtr probe;
  rclcpp::Publisher<String>::SharedPtr pub;
  rclcpp::Publisher<Empty>::SharedPtr stop, listen;
  rclcpp::Subscription<String>::SharedPtr status;
  std::vector<std::string> results;
};

TEST_F(VoiceTest, MissingAccount) {
  init(false);
  ASSERT_TRUE(expect("error:missing_credentials"));
  send("小艺");
  EXPECT_TRUE(expect("error:missing_credentials"));
  EXPECT_EQ(0, requests);
}
TEST_F(VoiceTest, ExplicitRecognition) {
  init(true, true);
  std::string result;
  auto reader = probe->create_subscription<String>("/h1_2/voice/recognized", 1,
    [&](const String &s) { result = s.data; });
  ASSERT_TRUE(wait([&]{return reader->get_publisher_count() != 0;}));
  listen->publish(Empty{});
  ASSERT_TRUE(expect("listen_finished"));
  ASSERT_TRUE(wait([&]{return result == "识别测试";}));
  EXPECT_EQ(0, requests);
}
TEST_F(VoiceTest, PlaybackCacheCancelAndTimeout) {
  init();
  ASSERT_TRUE(expect("idle"));
  listen->publish(Empty{});
  ASSERT_TRUE(expect("error:asr_disabled"));
  send(" ");
  ASSERT_TRUE(expect("error:invalid_text"));
  send("小艺");
  ASSERT_TRUE(expect("completed"));
  send("小艺");
  ASSERT_TRUE(expect("completed"));
  EXPECT_EQ(1, requests);
  send("timeout");
  ASSERT_TRUE(expect("synthesizing"));
  send("重叠");
  ASSERT_TRUE(expect("busy"));
  stop->publish(Empty{});
  ASSERT_TRUE(expect("stopped"));
  EXPECT_EQ(1, cancels);
  send("timeout");
  ASSERT_TRUE(expect("error:timeout"));
  EXPECT_EQ(2, cancels);
  send("failure");
  ASSERT_TRUE(expect("error:mock_failure"));
  send("恢复");
  EXPECT_TRUE(expect("completed"));
}
}  // namespace h1_2_voice_control
