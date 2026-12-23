#include "h1_2_voice_control/aiui_client.hpp"

#include <aiui/AIUI.h>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace {
using C = aiui::AIUIConstant;
using Client = h1_2_voice_control::AiuiClient;
using Json = nlohmann::json;

// Keep the SDK message ABI and the production listener. Only the cloud transport
// is replaced, so the test cannot start the vendor agent or submit microphone data.
struct OfflineAgent final : aiui::IAIUIAgent {
  const aiui::IAIUIListener* listener = nullptr;
  std::string tag;
  int cancels = 0;

  void sendMessage(const aiui::IAIUIMessage* msg) override {
    const std::string params = msg->getParams();
    auto pos = params.find("tag=");
    if (pos != std::string::npos) {
      pos += 4;
      tag = params.substr(pos, params.find(',', pos) - pos);
    }
    if (msg->getMsgType() == C::CMD_TTS && msg->getArg1() == C::CANCEL) ++cancels;
    if (auto* data = msg->getData()) aiui::Buffer::dealloc(data);
  }
  void destroy() override { listener = nullptr; }
} agent;

struct Payload final : aiui::IDataBundle {
  std::string tag, sid, bytes;

  const char* getString(const char* name, const char* fallback) override {
    if (!std::strcmp(name, "tag")) return tag.c_str();
    if (!std::strcmp(name, "sid")) return sid.c_str();
    return fallback;
  }
  const char* getBinary(const char* id, int* len) override {
    EXPECT_STREQ("block", id);
    *len = static_cast<int>(bytes.size());
    return bytes.data();
  }
  void destroy() override {}
  bool remove(const char*) override { return false; }
  bool putInt(const char*, int, bool) override { return false; }
  int getInt(const char*, int val) override { return val; }
  bool putLong(const char*, long, bool) override { return false; }
  long getLong(const char*, long val) override { return val; }
  bool putString(const char*, const char*, bool) override { return false; }
  bool putBinary(const char*, const char*, int, bool) override { return false; }
};

struct Result final : aiui::IAIUIEvent {
  std::string info;
  mutable Payload payload;
  int getEventType() const override { return C::EVENT_RESULT; }
  int getArg1() const override { return 0; }
  int getArg2() const override { return 0; }
  const char* getInfo() const override { return info.c_str(); }
  aiui::IDataBundle* getData() const override { return &payload; }
};

void deliver(const std::string& sub, const std::string& tag, const std::string& bytes,
             int dts = 0, const std::string& sid = "test-session") {
  ASSERT_NE(agent.listener, nullptr);
  Result event;
  event.payload.tag = tag;
  event.payload.sid = sid;
  event.payload.bytes = bytes;
  Json data;
  data["params"]["sub"] = sub;
  data["content"] = Json::array({{{"cnt_id", "block"}, {"dts", dts}}});
  event.info = Json{{"data", Json::array({data})}}.dump();
  agent.listener->onEvent(event);
}

class AiuiEventTest : public testing::Test {
 protected:
  std::filesystem::path dir;
  std::unique_ptr<Client> client;
  std::vector<std::string> errors, texts;
  std::vector<int16_t> samples;
  std::vector<bool> ends;

  void SetUp() override {
    char temp[] = "/tmp/h1-aiui-event-XXXXXX";
    ASSERT_NE(mkdtemp(temp), nullptr);
    dir = temp;
    agent.tag.clear();
    agent.cancels = 0;
    Client::Options options;
    options.appid = options.app_key = options.voice_name = "offline-test";
    options.work_dir = dir.string();
    options.enable_asr = true;
    Client::Callbacks callbacks;
    callbacks.audio = [this](const int16_t* data, size_t count, bool last) {
      if (count) samples.insert(samples.end(), data, data + count);
      ends.push_back(last);
    };
    callbacks.transcript = [this](const std::string& text) { texts.push_back(text); };
    callbacks.error = [this](const std::string& error) { errors.push_back(error); };
    client = std::make_unique<Client>(options, callbacks);
    client->start();
    ASSERT_NE(agent.listener, nullptr);
  }
  void TearDown() override {
    client.reset();
    if (!dir.empty()) std::filesystem::remove_all(dir);
  }
};

TEST_F(AiuiEventTest, CancelRejectsOldAndUntaggedPcmAndEndsOnlyOnce) {
  client->speak("first");
  const auto old = agent.tag;
  ASSERT_FALSE(old.empty());
  client->cancel();
  EXPECT_EQ(1, agent.cancels);
  client->speak("second");
  const auto current = agent.tag;
  ASSERT_NE(old, current);
  deliver("tts", old, "aa", C::DTS_ONE_BLOCK);
  deliver("tts", "", "bb", C::DTS_ONE_BLOCK);
  EXPECT_TRUE(samples.empty());
  deliver("tts", current, std::string("\x01\0", 2), C::DTS_BLOCK_FIRST);
  deliver("tts", old, "cc", C::DTS_BLOCK_LAST);
  deliver("tts", current, "\xff\xff", C::DTS_BLOCK_LAST);
  deliver("tts", current, "dd", C::DTS_BLOCK_LAST);
  EXPECT_EQ((std::vector<int16_t>{1, -1}), samples);
  EXPECT_EQ((std::vector<bool>{false, true}), ends);
  EXPECT_TRUE(errors.empty());
}

TEST_F(AiuiEventTest, RejectsMisalignedPcmAndAcceptsNewSingleBlock) {
  client->speak("malformed");
  deliver("tts", agent.tag, "x", C::DTS_ONE_BLOCK);
  EXPECT_EQ(1u, errors.size());
  EXPECT_TRUE(ends.empty());
  client->cancel();
  client->speak("ok");
  deliver("tts", agent.tag, "\x12\x34", C::DTS_ONE_BLOCK);
  EXPECT_EQ((std::vector<int16_t>{0x3412}), samples);
  EXPECT_EQ((std::vector<bool>{true}), ends);
}

TEST_F(AiuiEventTest, AssemblesFinalTranscriptWithPgsCorrections) {
  client->begin_asr();
  const int16_t silence[320] = {};
  client->feed_asr(silence, 320);
  const auto tag = agent.tag;
  ASSERT_FALSE(tag.empty());
  client->end_asr();
  deliver("iat", tag, R"({"text":{"sn":1,"ws":[{"cw":[{"w":"小"}]}],"ls":false}})");
  deliver("iat", tag, R"({"text":{"sn":2,"ws":[{"cw":[{"w":"一"}]}],"ls":false}})");
  deliver("iat", tag, R"({"text":{"sn":3,"ls":true}})", 0, "other-session");
  EXPECT_TRUE(texts.empty());
  deliver("iat", tag, R"({"text":{"sn":3,"pgs":"rpl","rg":[2,2],"ws":[{"cw":[{"w":"艺"}]}],"ls":true}})");
  EXPECT_EQ((std::vector<std::string>{"小艺"}), texts);
  EXPECT_TRUE(errors.empty());
}
}  // namespace

// Emit the test doubles’ base vtables locally. The x64 SDK hides them.
namespace aiui {
IAIUIEvent::~IAIUIEvent() = default;
IDataBundle::~IDataBundle() = default;
IAIUIAgent::~IAIUIAgent() = default;

IAIUIAgent* IAIUIAgent::createAgent(const char*, const IAIUIListener* listener, const char*) {
  agent.listener = listener;
  return &agent;
}
}  // namespace aiui
