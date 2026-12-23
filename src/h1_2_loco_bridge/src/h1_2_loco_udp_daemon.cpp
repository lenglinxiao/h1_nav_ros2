#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <netinet/in.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

#include "unitree/robot/channel/channel_factory.hpp"
#include "unitree/robot/h1/loco/h1_loco_client.hpp"
#include "arm_gesture_player.hpp"
#include "arm_route_preflight.hpp"
#include "arm_route_settle.hpp"
#include "grab_pull_config.hpp"
#include "onnx_armhold.hpp"

namespace {
volatile std::sig_atomic_t running = 1;

// 手势播放状态
struct GesturePlaybackState {
  std::atomic<bool> is_playing{false};
  std::atomic<bool> is_route_task{false};
  std::atomic<bool> abort_requested{false};
  std::thread worker_thread;
  sockaddr_in client_addr{};
  socklen_t client_addr_len = 0;
};

GesturePlaybackState gesture_state;
std::unique_ptr<h1_2_arm_gesture::ArmGesturePlayer> arm_player;
std::atomic<bool> arm_holding{false};
std::atomic<bool> arm_hold_release{false};
// onnx_armhold 只在开始时停一次。抬臂和保持期间巡航速度仍要下发，不能被手势状态吃掉。
std::atomic<bool> armhold_accepts_velocity{false};
// A failed handback write leaves ownership uncertain until a deliberate restart.
std::atomic<bool> arm_handback_uncertain{false};
// Updated for every valid incoming nonzero request, including suppressed ones.
std::atomic<int64_t> last_nonzero_ns{0};

int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::string grab_pull_config_path;

void handle_signal(int) {
  running = 0;
  gesture_state.abort_requested.store(true);
  arm_hold_release.store(true);
}

double clamp(double value, double low, double high) {
  return std::max(low, std::min(high, value));
}

void send_response(int sock, const sockaddr_in& peer, socklen_t peer_len, const std::string& response) {
  sendto(sock, response.data(), response.size(), 0,
         reinterpret_cast<const sockaddr*>(&peer), peer_len);
}

std::string rest_of_line(std::istringstream& in) {
  std::string rest;
  std::getline(in, rest);
  if (!rest.empty() && rest.front() == ' ') {
    rest.erase(0, 1);
  }
  return rest;
}

void armhold_worker(int sock) {
  h1_2_grab_pull::GrabPullConfig config;
  std::string error;
  if (!h1_2_grab_pull::GrabPullConfig::load_from_file(grab_pull_config_path, config, error, false)) {
    send_response(sock, gesture_state.client_addr, gesture_state.client_addr_len, "error -5 " + error);
    armhold_accepts_velocity.store(false);
    gesture_state.is_playing.store(false);
    return;
  }
  h1_2_arm_trajectory::FrameCommand held;
  auto raised = arm_player->play_gesture(
      h1_2_arm_trajectory::onnx_armhold_segments(), config.trajectory_config, false, &held);
  const std::string response = std::string(raised.error_code == 0 ? "ok " : "error ") +
      std::to_string(raised.error_code) + " " +
      (raised.error_code == 0 ? "arms holding" : raised.message);
  send_response(sock, gesture_state.client_addr, gesture_state.client_addr_len, response);
  gesture_state.is_playing.store(false);
  if (raised.error_code != 0 || arm_hold_release.load()) {
    armhold_accepts_velocity.store(false);
    return;
  }
  arm_holding.store(true);
  arm_player->hold_pose(held, config.trajectory_config, arm_hold_release);
  arm_holding.store(false);
  arm_hold_release.store(false);
  armhold_accepts_velocity.store(false);
}

void route_task_worker(int sock, std::string workspace, std::string id, bool grab_pull) {
  using namespace h1_2_arm_trajectory;
  using h1_2_arm_gesture::PlaybackResult;
  h1_2_grab_pull::GrabPullConfig config;
  std::string error;
  PlaybackResult result(-5, "task preflight failed");
  ArmPose right{}, left{};
  double waist = 0;
  std::chrono::steady_clock::time_point received;
  std::vector<MotionSegment> segments;
  bool route_left = false;
  // Both the request stream and legs must remain quiet for a continuous 500 ms.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  h1_2_arm_route::SettleGate settle_gate(std::chrono::steady_clock::now(), last_nonzero_ns.load());
  bool settled = false;
  bool legs_stationary = false;
  while (std::chrono::steady_clock::now() < deadline &&
         !gesture_state.abort_requested.load() && running) {
    const auto now = std::chrono::steady_clock::now();
    const auto nonzero = last_nonzero_ns.load();
    legs_stationary = arm_player->fresh_stationary_legs();
    if (settle_gate.update(now, nonzero, legs_stationary)) {
      settled = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!settled) {
    const sockaddr_in peer = gesture_state.client_addr;
    const socklen_t peer_len = gesture_state.client_addr_len;
    const bool cancelled = gesture_state.abort_requested.load() || !running;
    gesture_state.is_playing.store(false);
    gesture_state.is_route_task.store(false);
    const bool recent_velocity = steady_now_ns() - last_nonzero_ns.load() < 500000000LL;
    send_response(sock, peer, peer_len, cancelled ? "error -4 task cancelled" :
                  !legs_stationary ? "error -7 legs moving or state stale" :
                  recent_velocity ? "error -7 nonzero velocity requests did not settle" :
                  "error -7 insufficient continuous stationary time");
    return;
  }
  if (!h1_2_grab_pull::GrabPullConfig::load_from_file(grab_pull_config_path, config, error, grab_pull))
    result = PlaybackResult(-5, error);
  else if (!arm_player->latest_arm_snapshot(right, left, waist, received) ||
           std::chrono::duration<double>(std::chrono::steady_clock::now() - received).count() > 0.1)
    result = PlaybackResult(-6, "stale state before preflight");
  else if (!grab_pull && !h1_2_arm_route::preflight(
               workspace, id, right, left, gesture_state.abort_requested, route_left, segments, error))
    result = PlaybackResult(-5, error);
  else if (gesture_state.abort_requested.load() || !running)
    result = PlaybackResult(-4, "task cancelled");
  else if (last_nonzero_ns.load() != settle_gate.observed_nonzero() || !arm_player->fresh_stationary_legs())
    result = PlaybackResult(-7, "velocity request or legs changed during preflight");
  else if (grab_pull)
    result = arm_player->play_grab_pull(config, running, &gesture_state.abort_requested);
  else
    result = arm_player->play_route_task(route_left ? left : right, segments,
        config.trajectory_config, gesture_state.abort_requested, &running, route_left);
  if (result.error_code == -1) arm_handback_uncertain.store(true);
  const std::string response = std::string(result.success() ? "ok " : "error ") +
      std::to_string(result.error_code) + " " + result.message;
  const sockaddr_in peer = gesture_state.client_addr;
  const socklen_t peer_len = gesture_state.client_addr_len;
  gesture_state.is_playing.store(false);
  gesture_state.is_route_task.store(false);
  send_response(sock, peer, peer_len, response);
}

}  // namespace

int main(int argc, char** argv) {
  std::string network_interface;
  int domain_id = 0;
  int udp_port = 39001;
  double max_x = 0.10;
  double max_y = 0.0;
  double max_yaw = 0.30;
  double shake_hand_duration = 10.0;
  double command_timeout = 1.0;
  bool auto_start = false;
  bool started = false;
  bool shake_hand_extended = false;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        std::cerr << "Missing value for " << arg << std::endl;
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--network-interface") network_interface = next();
    else if (arg == "--domain-id") domain_id = std::atoi(next());
    else if (arg == "--udp-port") udp_port = std::atoi(next());
    else if (arg == "--max-x") max_x = std::atof(next());
    else if (arg == "--max-y") max_y = std::atof(next());
    else if (arg == "--max-yaw") max_yaw = std::atof(next());
    else if (arg == "--shake-hand-duration") shake_hand_duration = std::atof(next());
    else if (arg == "--command-timeout") command_timeout = std::atof(next());
    else if (arg == "--grab-pull-config") grab_pull_config_path = next();
    else if (arg == "--auto-start") auto_start = true;
    else if (arg == "--auto-start-value") {
      std::string value = next();
      auto_start = (value == "true" || value == "1" || value == "yes");
    }
  }
  if (!std::isfinite(command_timeout) || command_timeout <= 0.0) {
    std::cerr << "--command-timeout must be a positive finite number" << std::endl;
    return 2;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  unitree::robot::ChannelFactory::Instance()->Init(domain_id, network_interface);

  // 初始化arm_sdk播放器
  arm_player = std::make_unique<h1_2_arm_gesture::ArmGesturePlayer>();
  if (!arm_player->init_dds(domain_id, network_interface)) {
    std::cerr << "Failed to initialize arm gesture player: " << arm_player->last_error() << std::endl;
    return 1;
  }

  unitree::robot::h1::LocoClient client;
  client.Init();
  client.SwitchMoveMode(true);
  if (auto_start) {
    const auto ret = client.Start();
    started = (ret == 0);
    std::cout << "H1-2 loco Start ret=" << ret << std::endl;
  }

  int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) {
    perror("socket");
    client.StopMove();
    return 1;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(static_cast<uint16_t>(udp_port));
  if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    perror("bind");
    close(sock);
    client.StopMove();
    return 1;
  }

  timeval timeout{};
  timeout.tv_sec = 0;
  timeout.tv_usec = 200000;
  setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

  std::cout << "H1-2 loco UDP daemon listening on 127.0.0.1:" << udp_port
            << ", iface=" << network_interface << std::endl;

  char buf[256];
  auto last_control = std::chrono::steady_clock::now();
  bool timed_out = false;

  while (running) {
    if (!timed_out &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - last_control).count() > command_timeout) {
      const auto ret = client.StopMove();
      started = false;
      timed_out = true;
      std::cout << "Control command timeout; StopMove ret=" << ret << std::endl;
    }

    sockaddr_in peer{};
    socklen_t peer_len = sizeof(peer);
    const ssize_t n = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                               reinterpret_cast<sockaddr*>(&peer), &peer_len);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        continue;
      }
      perror("recvfrom");
      break;
    }
    if (n == 0) {
      continue;
    }
    buf[n] = '\0';

    std::istringstream in{std::string(buf)};
    std::string cmd;
    in >> cmd;

    if (arm_handback_uncertain.load() && cmd != "stop") {
      send_response(sock, peer, peer_len, "error -1 arm handback unconfirmed; inspect and restart daemon");
      continue;
    }
    if (gesture_state.is_route_task.load() && cmd != "stop" && cmd != "vel") {
      send_response(sock, peer, peer_len, "error -3 arm task in progress");
      continue;
    }

    if (cmd == "start") {
      const auto ret = client.Start();
      started = (ret == 0);
      std::cout << "Start ret=" << ret << std::endl;
      send_response(sock, peer, peer_len,
                    std::string(ret == 0 ? "ok " : "error ") + std::to_string(ret) + " start");

    } else if (cmd == "stop") {
      // 如果正在播放手势，请求中止
      if (gesture_state.is_playing.load()) {
        gesture_state.abort_requested.store(true);
        arm_player->request_abort();
      }

      const auto ret = client.StopMove();
      started = false;
      std::cout << "StopMove ret=" << ret << std::endl;
      send_response(sock, peer, peer_len,
                    std::string(ret == 0 ? "ok " : "error ") + std::to_string(ret) + " stop");

    } else if (cmd == "vel") {
      double vx = 0.0, vy = 0.0, wz = 0.0, duration = 0.5;
      bool valid = static_cast<bool>(in >> vx >> vy >> wz);
      if (valid) {
        std::string duration_token;
        if (in >> duration_token) {
          char* end = nullptr;
          duration = std::strtod(duration_token.c_str(), &end);
          valid = end != duration_token.c_str() && *end == '\0';
        }
        std::string extra;
        if (in >> extra) valid = false;
      }
      if (!valid || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz) ||
          !std::isfinite(duration) || duration <= 0.0) {
        send_response(sock, peer, peer_len, "error -2 invalid velocity command");
        continue;
      }
      // Count valid requests before applying limits, even when task ownership vetoes them.
      if (std::abs(vx) > 1e-4 || std::abs(vy) > 1e-4 || std::abs(wz) > 1e-4)
        last_nonzero_ns.store(steady_now_ns());
      // 其他手势播放时拒绝速度。举手抬臂和保持不拒绝，否则 1 秒看门狗会 StopMove 并把巡航吃掉。
      if ((gesture_state.is_playing.load() || gesture_state.is_route_task.load()) &&
          !armhold_accepts_velocity.load()) {
        send_response(sock, peer, peer_len, "error -3 gesture in progress");
        continue;
      }
      last_control = std::chrono::steady_clock::now();
      timed_out = false;
      vx = clamp(vx, -max_x, max_x);
      vy = clamp(vy, -max_y, max_y);
      wz = clamp(wz, -max_yaw, max_yaw);
      if (!started && (std::abs(vx) > 1e-4 || std::abs(vy) > 1e-4 || std::abs(wz) > 1e-4)) {
        const auto start_ret = client.Start();
        started = (start_ret == 0);
        std::cout << "Auto Start ret=" << start_ret << std::endl;
      }
      const auto ret = client.SetVelocity(static_cast<float>(vx), static_cast<float>(vy),
                                          static_cast<float>(wz), static_cast<float>(duration));
      if (ret != 0) {
        std::cerr << "SetVelocity ret=" << ret << std::endl;
      } else if (std::abs(vx) > 1e-4 || std::abs(vy) > 1e-4 || std::abs(wz) > 1e-4) {
        std::cout << "SetVelocity OK vx=" << vx << " vy=" << vy << " wz=" << wz << std::endl;
      }

    } else if (cmd == "gesture") {
      std::string name;
      in >> name;
      if (name.empty()) {
        send_response(sock, peer, peer_len, "error -2 missing gesture name");
        continue;
      }

      int ret = 0;
      std::string message;

      const bool grab_pull = name == "grab_pull";
      if (grab_pull || name.compare(0, 9, "arm_task:") == 0) {
        const std::string id = grab_pull ? "" : name.substr(9);
        std::string extra;
        const char* enabled = std::getenv("H1_2_ROUTE_ARM_TASKS");
        const char* workspace = std::getenv("H1_2_NAV_WS");
        if ((in >> extra) || (!grab_pull && (!h1_2_arm_route::valid_id(id) || !enabled ||
            std::string(enabled) != "1" || !workspace || workspace[0] != '/'))) {
          send_response(sock, peer, peer_len, "error -2 arm task disabled or invalid request");
          continue;
        }
        if (gesture_state.is_playing.load() || arm_holding.load() || armhold_accepts_velocity.load()) {
          send_response(sock, peer, peer_len, "error -3 gesture already in progress");
          continue;
        }
        gesture_state.abort_requested.store(false);
        gesture_state.is_route_task.store(true);
        gesture_state.is_playing.store(true);
        const auto stop_result = client.StopMove();
        started = false;
        if (stop_result != 0) {
          gesture_state.is_playing.store(false);
          gesture_state.is_route_task.store(false);
          send_response(sock, peer, peer_len, "error -7 StopMove failed");
          continue;
        }
        timed_out = true;
        if (gesture_state.worker_thread.joinable()) gesture_state.worker_thread.join();
        gesture_state.client_addr = peer;
        gesture_state.client_addr_len = peer_len;
        gesture_state.worker_thread = std::thread(route_task_worker, sock, grab_pull ? "" : workspace, id, grab_pull);
        continue;
      } else if (name == "onnx_arm_release") {
        if (!arm_holding.load()) {
          send_response(sock, peer, peer_len, "ok 0 arms already down");
          continue;
        }
        arm_hold_release.store(true);
        arm_player->request_abort();
        send_response(sock, peer, peer_len, "ok 0 arm release requested");
        continue;
      } else if (name == "onnx_armhold" && arm_holding.load()) {
        send_response(sock, peer, peer_len, "ok 0 arms already holding");
        continue;
      } else if (name == "onnx_armhold") {
        // 检查是否正在播放
        if (gesture_state.is_playing.load()) {
          send_response(sock, peer, peer_len, "error -3 gesture already in progress");
          continue;
        }

        // 检查是否收到状态
        if (!arm_player->wait_for_state(2.0)) {
          send_response(sock, peer, peer_len, "error -6 " + arm_player->last_error());
          continue;
        }

        // 抬臂开始时停一次，避免权重爬升和迈步叠在同一拍。举手之后立刻允许速度重新起步。
        client.StopMove();
        if (name == "onnx_armhold") {
          started = false;
          timed_out = true;
          armhold_accepts_velocity.store(true);
        }

        // 保存客户端地址
        gesture_state.client_addr = peer;
        gesture_state.client_addr_len = peer_len;
        gesture_state.abort_requested.store(false);
        gesture_state.is_playing.store(true);
        if (name == "onnx_armhold") arm_hold_release.store(false);

        // 启动工作线程
        if (gesture_state.worker_thread.joinable()) {
          gesture_state.worker_thread.join();
        }
        gesture_state.worker_thread = std::thread(armhold_worker, sock);

        std::cout << "Gesture " << name << " started in background" << std::endl;
        // 不立即回复，由工作线程完成后回复
        continue;

      } else if (name == "wave_hand") {
        client.StopMove();
        ret = client.WaveHand();
        message = "wave_hand sent";
      } else if (name == "shake_hand") {
        client.StopMove();
        const int stage = shake_hand_extended ? 1 : 0;
        ret = client.ShakeHand(stage);
        if (ret == 0) shake_hand_extended = !shake_hand_extended;
        message = (ret == 0) ? (shake_hand_extended ? "shake_hand extended" : "shake_hand retracted")
                             : (shake_hand_extended ? "shake_hand retract failed" : "shake_hand extend failed");
      } else if (name == "reach_hand") {
        client.StopMove();
        ret = client.ShakeHand(0);
        message = (ret == 0) ? "reach_hand sent" : "reach_hand failed";
      } else if (name == "retract_hand") {
        client.StopMove();
        ret = client.ShakeHand(1);
        message = (ret == 0) ? "retract_hand sent" : "retract_hand failed";
      } else if (name == "low_stand") {
        client.StopMove();
        ret = client.LowStand();
        message = (ret == 0) ? "low_stand sent" : "low_stand failed";
      } else if (name == "high_stand") {
        client.StopMove();
        ret = client.HighStand();
        message = (ret == 0) ? "high_stand sent" : "high_stand failed";
      } else if (name == "set_task_id") {
        int task_id = -1;
        in >> task_id;
        if (task_id < 0) {
          send_response(sock, peer, peer_len, "error -2 missing task id");
          continue;
        }
        client.StopMove();
        ret = client.SetTaskId(task_id);
        message = "set_task_id " + std::to_string(task_id);
      } else {
        send_response(sock, peer, peer_len, "error -2 unsupported gesture " + name);
        continue;
      }

      const std::string status = (ret == 0) ? "ok " : "error ";
      std::cout << "Gesture " << name << " ret=" << ret << " " << message << std::endl;
      send_response(sock, peer, peer_len, status + std::to_string(ret) + " " + message);

    } else {
      send_response(sock, peer, peer_len, "error -2 unsupported command " + cmd + " " + rest_of_line(in));
    }
  }

  // 清理
  std::cout << "Shutting down..." << std::endl;

  if (gesture_state.is_playing.load()) {
    std::cout << "Aborting gesture playback..." << std::endl;
    gesture_state.abort_requested.store(true);
    arm_player->request_abort();

    if (gesture_state.worker_thread.joinable()) {
      gesture_state.worker_thread.join();
    }
  }

  if (gesture_state.worker_thread.joinable()) gesture_state.worker_thread.join();
  client.StopMove();
  close(sock);
  return 0;
}
