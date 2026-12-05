// SPDX-License-Identifier: MIT
// Feeds a tiny hard-coded measurement sequence through the C++ pipeline and prints a CSV.
// Build: g++ -std=c++11 -O2 -Wall -Wextra examples/demo.cpp -o demo && ./demo
#include <cstdio>
#include "../include/follow_smoothing.hpp"

int main() {
  using namespace followsmooth;
  FollowPipeline pipe;
  const float dt = 0.05f;
  std::printf("t,raw_d,raw_b,est_d,est_b,state,forward,turn\n");
  for (int i = 0; i < 160; ++i) {
    const float t = i * dt;
    Measurement m;
    m.valid = !(i >= 100 && i < 115);                        // 0.75 s dropout
    m.distance_m = 1.5f + 0.3f * t + ((i % 7) - 3) * 0.02f;  // walking away + jitter
    m.bearing_deg = 10.0f * std::sin(t) + ((i % 5) - 2) * 1.5f;
    if (i == 60) { m.distance_m = 9.0f; m.bearing_deg = 120.f; }  // one wild outlier
    Command c = pipe.update(m, dt);
    Estimate e = pipe.estimate();
    std::printf("%.2f,%.3f,%.2f,%.3f,%.2f,%d,%.3f,%.3f\n", t, m.valid ? m.distance_m : -1.f, m.bearing_deg,
                e.distance_m, e.bearing_deg, (int)c.state, c.forward, c.turn);
  }
  return 0;
}
