#ifndef H1_2_LOCO_BRIDGE_ARM_ROUTE_PREFLIGHT_HPP_
#define H1_2_LOCO_BRIDGE_ARM_ROUTE_PREFLIGHT_HPP_

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include "arm_trajectory.hpp"
extern char** environ;

namespace h1_2_arm_route {
inline bool valid_id(const std::string& id) {
  return id.size() == 32 && id.find_first_not_of("0123456789abcdef") == std::string::npos;
}
inline bool preflight(const std::string& workspace, const std::string& id,
    const h1_2_arm_trajectory::ArmPose& right, const h1_2_arm_trajectory::ArmPose& left,
    const std::atomic<bool>& cancelled, bool& route_left,
    std::vector<h1_2_arm_trajectory::MotionSegment>& segments, std::string& error) {
  using h1_2_arm_trajectory::HandShape;
  using h1_2_arm_trajectory::MotionSegment;
  if (workspace.empty() || workspace[0] != '/' || !valid_id(id)) { error = "invalid workspace or task id"; return false; }
  std::vector<std::string> args{"python3", "-m", "h1_2_nav_tools.arm_action_route_preflight", workspace, id};
  for (const auto* pose : {&right, &left}) {
    for (double value : *pose) {
      std::ostringstream out;
      out << std::setprecision(17) << value;
      args.push_back(out.str());
    }
  }
  std::vector<char*> argv;
  for (auto& arg : args) argv.push_back(&arg[0]);
  argv.push_back(nullptr);
  int pipefd[2];
  if (pipe2(pipefd, O_CLOEXEC) != 0) { error = "preflight pipe failed"; return false; }
  fcntl(pipefd[0], F_SETFL, fcntl(pipefd[0], F_GETFL) | O_NONBLOCK);
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_adddup2(&actions, pipefd[1], STDOUT_FILENO);
  posix_spawn_file_actions_addclose(&actions, pipefd[0]);
  posix_spawn_file_actions_addclose(&actions, pipefd[1]);
  posix_spawnattr_t attr;
  posix_spawnattr_init(&attr);
  posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
  posix_spawnattr_setpgroup(&attr, 0);
  pid_t pid = -1;
  int rc = posix_spawnp(&pid, "python3", &actions, &attr, argv.data(), environ);
  posix_spawnattr_destroy(&attr);
  posix_spawn_file_actions_destroy(&actions);
  close(pipefd[1]);
  if (rc != 0) { close(pipefd[0]); error = "preflight spawn failed"; return false; }
  std::string output;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  bool done = false, failed = false;
  int status = 0;
  while (std::chrono::steady_clock::now() < deadline && !cancelled.load()) {
    char buffer[1024];
    ssize_t n;
    while ((n = read(pipefd[0], buffer, sizeof(buffer))) > 0) {
      output.append(buffer, static_cast<size_t>(n));
      if (output.size() > 16384) { failed = true; break; }
    }
    if (failed) break;
    const pid_t result = waitpid(pid, &status, WNOHANG);
    if (result == pid) {
      done = true;
      while ((n = read(pipefd[0], buffer, sizeof(buffer))) > 0) {
        output.append(buffer, static_cast<size_t>(n));
        if (output.size() > 16384) { failed = true; break; }
      }
      break;
    }
    if (result < 0) { failed = true; break; }
    pollfd fd{pipefd[0], POLLIN, 0};
    poll(&fd, 1, 20);
  }
  if (!done) { kill(-pid, SIGKILL); while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {} }
  close(pipefd[0]);
  if (!done || failed || cancelled.load() || !WIFEXITED(status)) { error = "preflight failed or timed out"; return false; }
  std::istringstream input(output);
  std::string tag, extra;
  int count = 0;
  if (!(input >> tag)) { error = "empty preflight output"; return false; }
  if (tag == "error") {
    std::getline(input, error);
    if (error.empty() || error.size() > 200) {
      error = "preflight rejected task";
    } else {
      for (char& c : error) {
        const auto byte = static_cast<unsigned char>(c);
        if (byte < 32 || byte == 127) c = ' ';
      }
      error = "preflight rejected:" + error;
    }
    return false;
  }
  std::string side;
  if (WEXITSTATUS(status) != 0 || tag != "ok" || !(input >> count >> side) ||
      count < 1 || count > 64 || (side != "left" && side != "right")) {
    error = "invalid preflight output";
    return false;
  }
  std::vector<MotionSegment> checked;
  checked.reserve(count);
  for (int i = 0; i < count; ++i) {
    MotionSegment segment;
    if (!(input >> segment.nominal_duration) || !std::isfinite(segment.nominal_duration)) { error = "bad preflight duration"; return false; }
    for (auto& angle : segment.target_pose)
      if (!(input >> angle) || !std::isfinite(angle)) { error = "bad preflight angle"; return false; }
    std::string hand;
    if (!(input >> hand) || (side == "right" && hand != "none")) {
      error = "bad preflight hand action";
      return false;
    }
    if (hand == "open") segment.hand_shape = HandShape::Open;
    else if (hand == "fist") segment.hand_shape = HandShape::Fist;
    else if (hand == "release") segment.hand_shape = HandShape::Initial;
    else if (hand != "none") { error = "bad preflight hand action"; return false; }
    checked.push_back(segment);
  }
  if (input >> extra) { error = "extra preflight output"; return false; }
  route_left = side == "left";
  segments.swap(checked);
  return true;
}
}
#endif
