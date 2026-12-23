#include "h1_2_policy_bridge/remote_arbitration.hpp"
#include "check.hpp"

#include <array>
#include <cmath>
#include <cstring>
#include <limits>

using namespace h1_policy;

static std::array<uint8_t, 40> remote(float lx, float rx, float ly) {
  std::array<uint8_t, 40> bytes{};
  std::memcpy(bytes.data() + 4, &lx, sizeof(float));
  std::memcpy(bytes.data() + 8, &rx, sizeof(float));
  std::memcpy(bytes.data() + 20, &ly, sizeof(float));
  return bytes;
}

int main() {
  RemoteAxes axes;
  CHECK(decode_remote_axes(remote(0, .5f, .8f), axes));
  CHECK(axes.valid);
  CHECK(std::abs(axes.rx - .5f) < 1e-6f);
  CHECK(std::abs(axes.ly - .8f) < 1e-6f);

  const Command nav{.08f, 0.f, .02f};
  auto selected = arbitrate_velocity(nav, true, axes, true, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Remote);
  CHECK(std::abs(selected.command[0] - .16f) < 1e-6f);
  CHECK(std::abs(selected.command[2] + .05f) < 1e-6f);

  // At the 0.10 rad/s cap, pure turns reach the cap near full stick.
  for (float sign : {-1.f, 1.f}) {
    for (const auto& sample : std::array<std::array<float, 2>, 5>{{
             {{.79f, .79f}}, {{.80f, .80f}}, {{.875f, .90f}},
             {{.95f, 1.f}}, {{.99f, 1.f}}}}) {
      RemoteAxes turn;
      CHECK(decode_remote_axes(remote(0, sign * sample[0], 0), turn));
      selected = arbitrate_velocity(nav, true, turn, true, true, .2f, .1f);
      CHECK(selected.source == VelocitySource::Remote);
      CHECK(std::abs(selected.command[2] + sign * sample[1] * .1f) < 1e-6f);
      if (sample[0] >= .95f) CHECK(selected.command[2] == -sign * .1f);
    }
  }
  RemoteAxes near_full;
  CHECK(decode_remote_axes(remote(0, .99f, .5f), near_full));
  selected = arbitrate_velocity(nav, true, near_full, true, true, .2f, .1f);
  CHECK(std::abs(selected.command[2] + .099f) < 1e-6f);
  CHECK(decode_remote_axes(remote(0, .99f, 0), near_full));
  selected = arbitrate_velocity(nav, true, near_full, true, true, .2f, .2f);
  CHECK(std::abs(selected.command[2] + .198f) < 1e-6f);

  // Positive lx is stick-right and maps to negative body-y, same as the SDK example.
  for (float sign : {-1.f, 1.f}) {
    RemoteAxes side;
    CHECK(decode_remote_axes(remote(sign * .8f, 0, 0), side));
    selected = arbitrate_velocity(nav, true, side, true, true, .2f, .25f, .05f, false, .15f);
    CHECK(selected.source == VelocitySource::Remote);
    CHECK(std::abs(selected.command[0]) < 1e-6f);
    CHECK(std::abs(selected.command[1] + sign * .12f) < 1e-6f);
    CHECK(std::abs(selected.command[2]) < 1e-6f);
  }
  RemoteAxes inside_deadzone;
  CHECK(decode_remote_axes(remote(.04f, 0, 0), inside_deadzone));
  selected = arbitrate_velocity(nav, true, inside_deadzone, true, true, .2f, .25f, .05f, false, .15f);
  CHECK(selected.source == VelocitySource::Navigation);
  RemoteAxes combined;
  CHECK(decode_remote_axes(remote(.5f, -.4f, .6f), combined));
  selected = arbitrate_velocity(nav, true, combined, true, true, .2f, .25f, .05f, false, .15f);
  CHECK(std::abs(selected.command[0] - .12f) < 1e-6f);
  CHECK(std::abs(selected.command[1] + .075f) < 1e-6f);
  CHECK(std::abs(selected.command[2] - .10f) < 1e-6f);
  selected = arbitrate_velocity(nav, true, combined, true, true, .2f, .25f, .05f, false, 0.f);
  CHECK(selected.source == VelocitySource::Zero);
  RemoteAxes side_only; side_only.valid = true; side_only.lx = .8f;
  selected = arbitrate_velocity(nav, true, side_only, true, true, .2f, .25f, .05f, true, .15f);
  CHECK(selected.source == VelocitySource::Remote);
  CHECK(selected.command == Command({0, 0, 0}));

  RemoteAxes neutral;
  CHECK(decode_remote_axes(remote(0, 0, 0), neutral));
  selected = arbitrate_velocity(nav, true, neutral, true, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Navigation);
  CHECK(std::abs(selected.command[0] - nav[0]) < 1e-6f);

  selected = arbitrate_velocity(nav, false, axes, false, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Zero);
  selected = arbitrate_velocity(nav, true, axes, false, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Navigation);
  selected = arbitrate_velocity(nav, true, axes, true, false, .2f, .1f);
  CHECK(selected.source == VelocitySource::Navigation);

  auto invalid_bytes = remote(0, 0, 0);
  float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(invalid_bytes.data() + 20, &nan, sizeof(float));
  CHECK(!decode_remote_axes(invalid_bytes, axes));
  selected = arbitrate_velocity(nav, true, axes, true, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Navigation);
  selected = arbitrate_velocity(nav, false, axes, true, true, .2f, .1f);
  CHECK(selected.source == VelocitySource::Zero);

  // Straight-only always excludes navigation, including stale and invalid inputs.
  for (const auto& sample : std::array<std::array<float, 3>, 6>{{
      {{0.f, 0.f, 0.f}}, {{-.7f, 0.f, 0.f}}, {{.7f, .05f, 0.f}},
      {{.7f, 0.f, .05f}}, {{.049f, 0.f, 0.f}}, {{.7f, -.2f, 0.f}}}}) {
    RemoteAxes a; a.valid = true; a.ly = sample[0]; a.rx = sample[1]; a.ry = sample[2];
    selected = arbitrate_velocity(nav, true, a, true, true, .2f, .1f, .05f, true);
    CHECK(selected.source == VelocitySource::Remote);
    CHECK(selected.command == Command({0, 0, 0}));
  }
  RemoteAxes forward; forward.valid = true; forward.ly = .5f;
  selected = arbitrate_velocity(nav, true, forward, true, true, .2f, .1f, .05f, true);
  CHECK(std::abs(selected.command[0] - .06f) < 1e-6f);
  selected = arbitrate_velocity(nav, true, forward, true, true, .08f, .1f, .05f, true);
  CHECK(std::abs(selected.command[0] - .04f) < 1e-6f);
  for (auto flags : {std::array<bool, 2>{false, true}, {true, false}}) {
    selected = arbitrate_velocity(nav, true, forward, flags[0], flags[1], .2f, .1f, .05f, true);
    CHECK(selected.source == VelocitySource::Zero);
    CHECK(selected.command == Command({0, 0, 0}));
  }
  forward.valid = false;
  selected = arbitrate_velocity(nav, true, forward, true, true, .2f, .1f, .05f, true);
  CHECK(selected.source == VelocitySource::Zero);
  CHECK(selected.command == Command({0, 0, 0}));
  return 0;
}
