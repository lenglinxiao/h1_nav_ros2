#include "h1_2_voice_control/aiui_client.hpp"

#include <stdexcept>
#include <utility>

#if H1_AIUI_SDK_AVAILABLE
#include <aiui/AIUI.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <vector>
#endif

namespace h1_2_voice_control {
#if H1_AIUI_SDK_AVAILABLE
namespace {
using C = aiui::AIUIConstant;
using Json = nlohmann::json;
std::atomic<bool> agent_owned{false};  // The vendor library has one process-wide agent.

void check_options(const AiuiClient::Options& o) {
  auto invalid = [](const std::string& s) {
    return s.empty() || s.size() > 256 ||
           s.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.") !=
               std::string::npos;
  };
  if (invalid(o.appid) || invalid(o.app_key) || (!o.api_secret.empty() && invalid(o.api_secret))) {
    throw std::runtime_error("Missing or invalid AIUI credentials");
  }
  if (o.work_dir.empty() || invalid(o.voice_name) ||
      std::min({o.volume, o.pitch, o.speed}) < 0 || std::max({o.volume, o.pitch, o.speed}) > 100) {
    throw std::runtime_error("Invalid AIUI directory, voice or synthesis parameters");
  }
}

std::string config(const AiuiClient::Options& o) {
  Json cfg = {
      {"login", {{"appid", o.appid}, {"key", o.app_key}}},
      {"global", {{"scene", "main_box"}, {"aiui_ver", "1"}}},
      {"speech", {{"data_source", "sdk"}, {"wakeup_mode", "off"},
                  {"interact_mode", "oneshot"}, {"intent_engine_type", "cloud"}}},
      {"iat", {{"sample_rate", "16000"}}},
      {"vad", {{"engine_type", "meta"}}},
      {"tts", {{"engine_type", "cloud"}, {"voice_name", o.voice_name}}},
      {"log", {{"debug_log", "0"}, {"save_datalog", "0"}, {"raw_audio_path", ""}}}};
  if (!o.api_secret.empty()) cfg["login"]["api_secret"] = o.api_secret;
  return cfg.dump();
}

// Use a persistent, random installation ID instead of sending a hardware address.
std::string installation_id(const std::string& dir) {
  const auto path = dir + "installation_id";
  std::string id;
  if (std::ifstream(path) >> id) {
    if (id.size() != 32 || id.find_first_not_of("0123456789abcdef") != std::string::npos)
      throw std::runtime_error("Invalid AIUI installation ID");
    return id;
  }
  std::ifstream("/proc/sys/kernel/random/uuid") >> id;
  id.erase(std::remove(id.begin(), id.end(), '-'), id.end());
  if (id.size() != 32 || !(std::ofstream(path) << id << std::endl))
    throw std::runtime_error("Cannot create AIUI installation ID");
  return id;
}

}  // namespace

struct AiuiClient::Impl final : aiui::IAIUIListener {
  Options options;
  Callbacks callbacks;
  std::mutex calls;
  aiui::IAIUIAgent* agent = nullptr;
  bool feeding = false;
  unsigned long long sequence = 0;

  // Never hold events across SDK calls: a send can synchronously invoke onEvent.
  mutable std::mutex events;
  mutable bool live = false;
  mutable std::string tts_tag, asr_tag, asr_sid;
  mutable std::map<int, std::string> segments;

  Impl(Options o, Callbacks cb) : options(std::move(o)), callbacks(std::move(cb)) {}

  void send(int cmd, int arg = 0, const std::string& params = "",
            const void* data = nullptr, size_t size = 0) {
    if (!agent) throw std::runtime_error("AIUI is not started");
    aiui::Buffer* buffer = nullptr;
    if (size) {
      buffer = aiui::Buffer::alloc(size);
      if (!buffer) throw std::runtime_error("AIUI buffer allocation failed");
      std::memcpy(buffer->data(), data, size);
    }
    auto* msg = aiui::IAIUIMessage::create(cmd, arg, 0, params.c_str(), buffer);
    if (!msg) {
      if (buffer) aiui::Buffer::dealloc(buffer);
      throw std::runtime_error("AIUI message allocation failed");
    }
    agent->sendMessage(msg);  // SDK owns the buffer once sent.
    msg->destroy();
  }

  void error(const std::string& message) const noexcept {
    try {
      if (callbacks.error) callbacks.error(message);
    } catch (...) {}  // No C++ exceptions may cross the SDK boundary.
  }

  void recognize(const char* bytes, int len, const std::string& sid) const {
    if (!asr_sid.empty() && sid != asr_sid) return;
    asr_sid = sid;
    const auto result = Json::parse(bytes, bytes + len);
    const auto& text = result.at("text");
    if (text.value("pgs", "") == "rpl") {
      const auto& range = text.at("rg");
      const auto lo = range.at(0).get<int>(), hi = range.at(1).get<int>();
      if (lo > hi) throw std::runtime_error("Invalid PGS range");
      segments.erase(segments.lower_bound(lo), segments.upper_bound(hi));
    }
    std::string part;
    if (text.contains("ws")) {
      for (const auto& word : text.at("ws")) {
        if (!word.at("cw").empty()) part += word.at("cw").at(0).at("w").get<std::string>();
      }
    }
    if (segments.size() >= 2048) throw std::runtime_error("Oversized ASR result");
    segments[text.value("sn", static_cast<int>(segments.size()) + 1)] = part;
    if (text.value("ls", false)) {
      std::string sentence;
      for (const auto& segment : segments) sentence += segment.second;
      asr_tag.clear();
      segments.clear();
      if (callbacks.transcript) callbacks.transcript(sentence);
    }
  }

  void onEvent(const aiui::IAIUIEvent& event) const noexcept override {
    try {
      std::lock_guard<std::mutex> guard(events);
      if (!live) return;
      const auto* raw = event.getInfo();
      auto* bundle = event.getData();
      const auto* value = bundle ? bundle->getString("tag", "") : nullptr;
      const std::string tag = value ? value : "";
      if (event.getEventType() == C::EVENT_ERROR) {
        if (!tag.empty() && tag != tts_tag && tag != asr_tag) return;
        error("AIUI error " + std::to_string(event.getArg1()));
        return;
      }
      if (event.getEventType() != C::EVENT_RESULT || !raw || !bundle) return;
      const auto root = Json::parse(raw);
      for (const auto& data : root.at("data")) {
        const auto sub = data.at("params").value("sub", "");
        const bool tts = sub == "tts" && !tts_tag.empty() && tag == tts_tag;
        const bool iat = sub == "iat" && !asr_tag.empty() && (tag.empty() || tag == asr_tag);
        if (!tts && !iat) continue;
        for (const auto& item : data.at("content")) {
          int len = 0;
          const auto id = item.value("cnt_id", "");
          const char* bytes = bundle->getBinary(id.c_str(), &len);
          if (len < 0 || (len && !bytes)) throw std::runtime_error("Invalid payload");
          if (iat) {
            const char* sid = bundle->getString("sid", "");
            if (len) recognize(bytes, len, sid ? sid : "");
            if (asr_tag.empty()) return;
            continue;
          }
          if (item.contains("url") && (item["url"] == "1" || item["url"] == 1)) {
            tts_tag.clear();
            error("AIUI returned URL instead of PCM");
            return;
          }
          const int dts = item.at("dts").get<int>();
          if (len % 2 || dts < C::DTS_BLOCK_FIRST || dts > C::DTS_ONE_BLOCK)
            throw std::runtime_error("Invalid PCM block");
          const bool last = dts == C::DTS_BLOCK_LAST || dts == C::DTS_ONE_BLOCK;
          std::vector<int16_t> pcm(len / 2);
          if (len) std::memcpy(pcm.data(), bytes, len);
          if (last) tts_tag.clear();
          if (callbacks.audio) callbacks.audio(pcm.data(), pcm.size(), last);
          if (last) return;
        }
      }
    } catch (...) {
      error("AIUI result or callback failed");
    }
  }
};

AiuiClient::AiuiClient(Options options, Callbacks callbacks)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(callbacks))) {}

void AiuiClient::start() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (s.agent) return;
  check_options(s.options);
  if (agent_owned.exchange(true)) throw std::runtime_error("AIUI agent already in use");
  try {
    const auto dir = std::filesystem::absolute(s.options.work_dir).string() + "/";
    std::filesystem::create_directories(dir + "msc");
    const auto sn = installation_id(dir);
    using Settings = aiui::AIUISetting;
    Settings::setLogLevel(aiui::_none);
    Settings::setNetLogLevel(aiui::_none);
    if (!Settings::setAIUIDir(dir.c_str()) || !Settings::setMscDir((dir + "msc/").c_str()))
      throw std::runtime_error("Cannot initialize AIUI work directory");
    Settings::setMscCfg("[logger]\nlevel=-1\noutput=-1\n");
    {
      std::lock_guard<std::mutex> guard(s.events);
      s.live = true;
    }
    s.agent = aiui::IAIUIAgent::createAgent(config(s.options).c_str(), &s, sn.c_str());
    if (!s.agent) throw std::runtime_error("AIUI agent initialization failed");
  } catch (...) {
    std::lock_guard<std::mutex> guard(s.events);
    s.live = false;
    agent_owned = false;
    throw;
  }
}

void AiuiClient::stop() noexcept {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (!s.agent) return;
  {
    std::lock_guard<std::mutex> guard(s.events);
    s.live = false;
    s.tts_tag.clear();
    s.asr_tag.clear();
  }
  s.feeding = false;
  s.agent->destroy();
  s.agent = nullptr;
  agent_owned = false;
}

void AiuiClient::speak(const std::string& text) {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (text.empty() || text.size() > 65536) throw std::runtime_error("Invalid AIUI text length");
  const auto& o = s.options;
  const std::string tag = "h1tts" + std::to_string(++s.sequence);
  const auto params = "voice_name=" + o.voice_name + ",tag=" + tag +
                      ",volume=" + std::to_string(o.volume) + ",speed=" +
                      std::to_string(o.speed) + ",pitch=" + std::to_string(o.pitch);
  bool previous;
  {
    std::lock_guard<std::mutex> guard(s.events);
    previous = !s.tts_tag.empty();
    s.tts_tag = tag;
  }
  if (previous) s.send(C::CMD_TTS, C::CANCEL);
  s.send(C::CMD_TTS, C::START, params, text.data(), text.size());
}

void AiuiClient::cancel() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (!s.agent) return;
  bool speaking;
  {
    std::lock_guard<std::mutex> guard(s.events);
    speaking = !s.tts_tag.empty();
    s.tts_tag.clear();
    s.asr_tag.clear();
    s.segments.clear();
  }
  if (speaking) s.send(C::CMD_TTS, C::CANCEL);
  if (s.feeding) {
    s.feeding = false;
    s.send(C::CMD_STOP_WRITE, 0, "data_type=audio");
  }
}

void AiuiClient::begin_asr() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (!s.options.enable_asr || s.feeding) throw std::runtime_error("ASR disabled or busy");
  s.send(C::CMD_WAKEUP, 0, "clear_data=true");
  std::lock_guard<std::mutex> guard(s.events);
  s.asr_tag = "h1asr" + std::to_string(++s.sequence);
  s.asr_sid.clear();
  s.segments.clear();
  s.feeding = true;
}

void AiuiClient::feed_asr(const int16_t* samples, size_t count) {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (!s.feeding || !samples || count == 0 || count > 16000)
    throw std::runtime_error("ASR inactive or invalid audio block");
  std::string tag;
  {
    std::lock_guard<std::mutex> guard(s.events);
    tag = s.asr_tag;
  }
  if (!tag.empty())
    s.send(C::CMD_WRITE, 0, "data_type=audio,sample_rate=16000,tag=" + tag, samples,
           count * sizeof(int16_t));
}

void AiuiClient::end_asr() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.calls);
  if (!s.feeding) return;
  s.feeding = false;
  s.send(C::CMD_STOP_WRITE, 0, "data_type=audio");
}

#else
struct AiuiClient::Impl {};
AiuiClient::AiuiClient(Options, Callbacks) {}
void AiuiClient::start() { throw std::runtime_error("AIUI SDK unavailable at build time"); }
void AiuiClient::stop() noexcept {}
void AiuiClient::speak(const std::string&) { start(); }
void AiuiClient::cancel() {}
void AiuiClient::begin_asr() { start(); }
void AiuiClient::feed_asr(const int16_t*, size_t) { start(); }
void AiuiClient::end_asr() {}
#endif
AiuiClient::~AiuiClient() { stop(); }
}  // namespace h1_2_voice_control
