// SPDX-License-Identifier: MIT
// Minimal dependency-free tests for include/follow_smoothing.hpp
#include <cstdio>
#include <cstdlib>
#include "../include/follow_smoothing.hpp"

using namespace followsmooth;

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static const float DT = 0.05f;

static Command run(FollowPipeline& p, float d, float b, float secs, bool valid = true) {
  Command c;
  for (int i = 0; i < (int)(secs / DT); ++i) { Measurement m; m.valid = valid; m.distance_m = d; m.bearing_deg = b; c = p.update(m, DT); }
  return c;
}

int main() {
  CHECK(std::fabs(wrapDeg(190.f) - (-170.f)) < 1e-4f);

  { // outlier rejected
    FollowPipeline p; run(p, 3.f, 0.f, 2.f);
    Measurement m; m.valid = true; m.distance_m = 8.f; m.bearing_deg = 80.f; p.update(m, DT);
    CHECK(p.estimate().rejected_last);
    CHECK(std::fabs(p.estimate().distance_m - 3.f) < 0.2f);
  }
  { // relock on a persistent jump
    FollowPipeline p; run(p, 3.f, 0.f, 2.f); run(p, 6.f, 0.f, 0.5f);
    CHECK(std::fabs(p.estimate().distance_m - 6.f) < 0.3f);
  }
  { // hysteresis
    FollowPipeline p; run(p, 2.f, 0.f, 2.f);
    CHECK(run(p, 2.f, 0.f, 0.1f).state == State::FOLLOW);
    CHECK(run(p, 0.8f, 0.f, 3.f).state == State::HOLD_NEAR);
    Command c = run(p, 1.1f, 0.f, 3.f);
    CHECK(c.state == State::HOLD_NEAR); CHECK(c.forward == 0.f);
    CHECK(run(p, 2.f, 0.f, 3.f).state == State::FOLLOW);
  }
  { // turn first
    FollowPipeline a, b;
    float fa = run(a, 3.5f, 0.f, 6.f).forward, fb = run(b, 3.5f, 35.f, 6.f).forward;
    CHECK(fa > fb);
    FollowPipeline r, l;
    CHECK(run(r, 3.5f, 35.f, 6.f).turn > 0.f); CHECK(run(l, 3.5f, -35.f, 6.f).turn < 0.f);
  }
  { // lost target => zero output
    FollowPipeline p; run(p, 3.5f, 0.f, 3.f);
    Command c = run(p, 0.f, 0.f, 1.f, false);
    CHECK(c.state == State::LOST); CHECK(c.forward == 0.f && c.turn == 0.f);
  }
  { // slew limits
    Config cfg; FollowPipeline p(cfg); float prev = 0.f;
    for (int i = 0; i < 200; ++i) { Measurement m; m.valid = true; m.distance_m = 5.f; Command c = p.update(m, DT);
      CHECK(c.forward - prev <= cfg.fwd_rise_per_s * DT + 1e-5f); prev = c.forward; }
    CHECK(std::fabs(prev - cfg.max_forward) < 0.02f);
  }
  if (g_fail == 0) std::printf("all C++ tests passed\n");
  return g_fail ? 1 : 0;
}
