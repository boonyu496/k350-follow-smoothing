// SPDX-License-Identifier: MIT
//
// follow_smoothing.hpp -- a small, self-contained target-smoothing + follow-state
// pipeline for a "follow-me" cart (UWB-style range + bearing input).
//
//   raw (distance, bearing) -> RangeGate -> AlphaBeta tracker -> FollowPolicy -> SlewLimiter
//
// * Header-only, no heap, no STL containers: intended for ESP32 (Arduino / ESP-IDF); compiled and tested here with g++ -std=c++11
//   and on a desktop compiler (C++11).
// * Units: metres, degrees, seconds. Outputs are normalised: forward in [0,1],
//   turn in [-1,1] (+ = turn right).
// * EVERY constant in `Config` is an illustrative PLACEHOLDER. They are not tuned
//   for any real vehicle. Tune them on your own hardware.
// * This is a teaching/reference excerpt. It deliberately contains no sensor
//   drivers, no motor/actuator interface and no safety chain; a real vehicle must
//   gate the output through an independent safety layer.
#pragma once

#include <cmath>
#include <cstdint>

namespace followsmooth {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Wrap an angle in degrees to (-180, 180].
inline float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

struct Measurement {
  bool valid = false;      // false = no frame this tick
  float distance_m = 0.f;  // horizontal range to the tag
  float bearing_deg = 0.f; // + = target is to the right of the cart's heading
};

struct Config {
  // --- measurement gate ---
  float max_range_m = 10.0f;        // anything farther is treated as invalid
  float gate_distance_m = 1.0f;     // reject if |z - prediction| exceeds this ...
  float gate_bearing_deg = 45.0f;   // ... (per axis)
  int relock_after_rejects = 5;     // N consecutive rejects => accept next sample as a new lock
  float max_coast_s = 0.625f;       // keep predicting this long without good data, then LOST

  // --- alpha-beta tracker ---
  float alpha_dist = 0.35f, beta_dist = 0.06f;
  float alpha_bear = 0.30f, beta_bear = 0.04f;
  float near_range_m = 1.5f;        // bearing is noisy up close: use alpha_bear_near below this
  float alpha_bear_near = 0.12f;

  // --- follow policy ---
  float stop_below_m = 1.0f;        // hold position below this distance ...
  float resume_above_m = 1.2f;      // ... and only resume above this one (hysteresis band)
  float full_speed_at_m = 3.0f;     // forward command reaches 1.0 at this distance
  float turn_full_scale_deg = 40.0f;// bearing error that maps to turn = +/-1
  float turn_first_deg = 15.0f;     // above this |bearing|, scale forward speed down ("turn first")
  float near_turn_gain = 0.5f;      // turn gain multiplier at/below stop_below_m (tapers to 1 at near_range_m)
  float rate_feedforward = 0.15f;   // forward += k * (filtered closing-speed in m/s)
  float max_forward = 0.8f;         // normalised cap

  // --- output slew limiting (units per second) ---
  float fwd_rise_per_s = 0.8f;      // accelerate gently ...
  float fwd_fall_per_s = 2.0f;      // ... brake faster
  float turn_per_s = 4.0f;
};

enum class State : uint8_t { LOST = 0, HOLD_NEAR = 1, FOLLOW = 2 };

struct Command {
  float forward = 0.f;  // [0,1]
  float turn = 0.f;     // [-1,1], + = right
  State state = State::LOST;
};

// Debug view of the tracker, handy for plotting.
struct Estimate {
  bool locked = false;
  float distance_m = 0.f, distance_rate_mps = 0.f;
  float bearing_deg = 0.f, bearing_rate_dps = 0.f;
  bool rejected_last = false;
};

class FollowPipeline {
 public:
  explicit FollowPipeline(const Config& cfg = Config()) : cfg_(cfg) { reset(); }

  void reset() {
    locked_ = false; rejects_ = 0; since_good_s_ = 0.f;
    d_ = dv_ = b_ = bv_ = 0.f;
    state_ = State::LOST;
    out_fwd_ = out_turn_ = 0.f;
    last_rejected_ = false;
  }

  // One control tick. `dt_s` must be > 0 (typical: 0.02 s).
  Command update(const Measurement& m, float dt_s) {
    if (dt_s <= 0.f) dt_s = 1e-3f;
    ingest(m, dt_s);
    const Command raw = policy();
    return slew(raw, dt_s);
  }

  Estimate estimate() const {
    Estimate e;
    e.locked = locked_;
    e.distance_m = d_; e.distance_rate_mps = dv_;
    e.bearing_deg = b_; e.bearing_rate_dps = bv_;
    e.rejected_last = last_rejected_;
    return e;
  }

  const Config& config() const { return cfg_; }

 private:
  // ---- 1) gate + 2) alpha-beta ----
  void ingest(const Measurement& m, float dt) {
    last_rejected_ = false;
    bool usable = m.valid && m.distance_m > 0.f && m.distance_m <= cfg_.max_range_m;

    if (locked_) {  // predict step (constant-velocity model)
      d_ += dv_ * dt;
      b_ = wrapDeg(b_ + bv_ * dt);
      if (d_ < 0.f) d_ = 0.f;
    }

    if (!usable) { coast(dt); return; }

    if (!locked_) { lockOn(m); return; }

    const float rd = m.distance_m - d_;
    const float rb = wrapDeg(m.bearing_deg - b_);
    const bool outlier = std::fabs(rd) > cfg_.gate_distance_m || std::fabs(rb) > cfg_.gate_bearing_deg;
    if (outlier) {
      last_rejected_ = true;
      if (++rejects_ >= cfg_.relock_after_rejects) { lockOn(m); return; }  // target really jumped
      coast(dt);
      return;
    }

    rejects_ = 0; since_good_s_ = 0.f;
    const float a_b = (d_ < cfg_.near_range_m) ? cfg_.alpha_bear_near : cfg_.alpha_bear;
    d_ += cfg_.alpha_dist * rd;
    dv_ += cfg_.beta_dist * rd / dt;
    b_ = wrapDeg(b_ + a_b * rb);
    bv_ += cfg_.beta_bear * rb / dt;
  }

  void lockOn(const Measurement& m) {
    locked_ = true; rejects_ = 0; since_good_s_ = 0.f;
    d_ = m.distance_m; dv_ = 0.f; b_ = m.bearing_deg; bv_ = 0.f;
  }

  void coast(float dt) {
    since_good_s_ += dt;
    if (since_good_s_ > cfg_.max_coast_s) { locked_ = false; }
  }

  // ---- 3) follow policy (stateless except the hysteresis latch) ----
  Command policy() {
    Command c;
    if (!locked_) { state_ = State::LOST; c.state = state_; return c; }

    if (d_ <= cfg_.stop_below_m) state_ = State::HOLD_NEAR;
    else if (d_ >= cfg_.resume_above_m || state_ == State::LOST) state_ = State::FOLLOW;
    // (inside the band: keep whatever we had)
    c.state = state_;

    // turn: proportional to bearing, gentler when close (bearing is least trustworthy there)
    float near_k = 1.0f;
    if (d_ < cfg_.near_range_m) {
      const float span = cfg_.near_range_m - cfg_.stop_below_m;
      const float t = span > 1e-3f ? clampf((d_ - cfg_.stop_below_m) / span, 0.f, 1.f) : 1.f;
      near_k = cfg_.near_turn_gain + (1.0f - cfg_.near_turn_gain) * t;
    }
    c.turn = clampf(b_ / cfg_.turn_full_scale_deg, -1.f, 1.f) * near_k;

    if (state_ == State::FOLLOW) {
      const float span = cfg_.full_speed_at_m - cfg_.resume_above_m;
      float f = clampf((d_ - cfg_.resume_above_m) / (span > 1e-3f ? span : 1e-3f), 0.f, 1.f);
      f += cfg_.rate_feedforward * dv_;  // dv_ > 0 : target running away -> push a bit harder
      // turn first: pivot toward the target instead of charging off-axis
      const float ab = std::fabs(b_);
      if (ab > cfg_.turn_first_deg) {
        const float room = cfg_.turn_full_scale_deg - cfg_.turn_first_deg;
        f *= clampf(1.f - (ab - cfg_.turn_first_deg) / (room > 1e-3f ? room : 1e-3f), 0.f, 1.f);
      }
      c.forward = clampf(f, 0.f, 1.f) * cfg_.max_forward;
    }
    return c;
  }

  // ---- 4) asymmetric slew limiter ----
  Command slew(Command raw, float dt) {
    if (raw.state == State::LOST) {  // lost target: stop at once, never coast on stale commands
      out_fwd_ = 0.f; out_turn_ = 0.f;
    } else {
      const float df = raw.forward - out_fwd_;
      const float up = cfg_.fwd_rise_per_s * dt, down = cfg_.fwd_fall_per_s * dt;
      out_fwd_ += clampf(df, -down, up);
      const float dtn = raw.turn - out_turn_;
      const float st = cfg_.turn_per_s * dt;
      out_turn_ += clampf(dtn, -st, st);
    }
    raw.forward = out_fwd_; raw.turn = out_turn_;
    return raw;
  }

  Config cfg_;
  bool locked_ = false, last_rejected_ = false;
  int rejects_ = 0;
  float since_good_s_ = 0.f;
  float d_ = 0.f, dv_ = 0.f, b_ = 0.f, bv_ = 0.f;
  State state_ = State::LOST;
  float out_fwd_ = 0.f, out_turn_ = 0.f;
};

}  // namespace followsmooth
