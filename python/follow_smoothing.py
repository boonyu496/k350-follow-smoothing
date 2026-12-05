# SPDX-License-Identifier: MIT
"""Reference implementation of the follow-smoothing pipeline (mirror of include/follow_smoothing.hpp).

    raw (distance, bearing) -> range gate -> alpha-beta tracker -> follow policy -> slew limiter

Units: metres, degrees, seconds. Outputs: forward in [0, 1], turn in [-1, 1] (+ = right).
All constants in `Config` are illustrative placeholders, not tuned for any real vehicle.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional


def clampf(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def wrap_deg(a: float) -> float:
    """Wrap to (-180, 180]."""
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


@dataclass
class Measurement:
    valid: bool = False
    distance_m: float = 0.0
    bearing_deg: float = 0.0


@dataclass
class Config:
    # measurement gate
    max_range_m: float = 10.0
    gate_distance_m: float = 1.0
    gate_bearing_deg: float = 45.0
    relock_after_rejects: int = 5
    max_coast_s: float = 0.625
    # alpha-beta tracker
    alpha_dist: float = 0.35
    beta_dist: float = 0.06
    alpha_bear: float = 0.30
    beta_bear: float = 0.04
    near_range_m: float = 1.5
    alpha_bear_near: float = 0.12
    # follow policy
    stop_below_m: float = 1.0
    resume_above_m: float = 1.2
    full_speed_at_m: float = 3.0
    turn_full_scale_deg: float = 40.0
    turn_first_deg: float = 15.0
    near_turn_gain: float = 0.5
    rate_feedforward: float = 0.15
    max_forward: float = 0.8
    # output slew (units / second)
    fwd_rise_per_s: float = 0.8
    fwd_fall_per_s: float = 2.0
    turn_per_s: float = 4.0


class State(IntEnum):
    LOST = 0
    HOLD_NEAR = 1
    FOLLOW = 2


@dataclass
class Command:
    forward: float = 0.0
    turn: float = 0.0
    state: State = State.LOST


@dataclass
class Estimate:
    locked: bool
    distance_m: float
    distance_rate_mps: float
    bearing_deg: float
    bearing_rate_dps: float
    rejected_last: bool


class FollowPipeline:
    def __init__(self, cfg: Optional[Config] = None):
        self.cfg = cfg or Config()
        self.reset()

    def reset(self) -> None:
        self.locked = False
        self.rejects = 0
        self.since_good_s = 0.0
        self.d = self.dv = self.b = self.bv = 0.0
        self.state = State.LOST
        self.out_fwd = self.out_turn = 0.0
        self.last_rejected = False

    # -- public ---------------------------------------------------------
    def update(self, m: Measurement, dt_s: float) -> Command:
        if dt_s <= 0.0:
            dt_s = 1e-3
        self._ingest(m, dt_s)
        return self._slew(self._policy(), dt_s)

    def estimate(self) -> Estimate:
        return Estimate(self.locked, self.d, self.dv, self.b, self.bv, self.last_rejected)

    # -- 1) gate + 2) alpha-beta -------------------------------------------
    def _ingest(self, m: Measurement, dt: float) -> None:
        c = self.cfg
        self.last_rejected = False
        usable = m.valid and 0.0 < m.distance_m <= c.max_range_m

        if self.locked:  # predict (constant velocity)
            self.d += self.dv * dt
            self.b = wrap_deg(self.b + self.bv * dt)
            if self.d < 0.0:
                self.d = 0.0

        if not usable:
            self._coast(dt)
            return
        if not self.locked:
            self._lock_on(m)
            return

        rd = m.distance_m - self.d
        rb = wrap_deg(m.bearing_deg - self.b)
        if abs(rd) > c.gate_distance_m or abs(rb) > c.gate_bearing_deg:
            self.last_rejected = True
            self.rejects += 1
            if self.rejects >= c.relock_after_rejects:
                self._lock_on(m)  # the target really jumped
            else:
                self._coast(dt)
            return

        self.rejects = 0
        self.since_good_s = 0.0
        a_b = c.alpha_bear_near if self.d < c.near_range_m else c.alpha_bear
        self.d += c.alpha_dist * rd
        self.dv += c.beta_dist * rd / dt
        self.b = wrap_deg(self.b + a_b * rb)
        self.bv += c.beta_bear * rb / dt

    def _lock_on(self, m: Measurement) -> None:
        self.locked = True
        self.rejects = 0
        self.since_good_s = 0.0
        self.d, self.dv, self.b, self.bv = m.distance_m, 0.0, m.bearing_deg, 0.0

    def _coast(self, dt: float) -> None:
        self.since_good_s += dt
        if self.since_good_s > self.cfg.max_coast_s:
            self.locked = False

    # -- 3) follow policy ---------------------------------------------------
    def _policy(self) -> Command:
        c = self.cfg
        out = Command()
        if not self.locked:
            self.state = State.LOST
            out.state = self.state
            return out

        if self.d <= c.stop_below_m:
            self.state = State.HOLD_NEAR
        elif self.d >= c.resume_above_m or self.state == State.LOST:
            self.state = State.FOLLOW
        out.state = self.state

        near_k = 1.0
        if self.d < c.near_range_m:
            span = c.near_range_m - c.stop_below_m
            t = clampf((self.d - c.stop_below_m) / span, 0.0, 1.0) if span > 1e-3 else 1.0
            near_k = c.near_turn_gain + (1.0 - c.near_turn_gain) * t
        out.turn = clampf(self.b / c.turn_full_scale_deg, -1.0, 1.0) * near_k

        if self.state == State.FOLLOW:
            span = max(c.full_speed_at_m - c.resume_above_m, 1e-3)
            f = clampf((self.d - c.resume_above_m) / span, 0.0, 1.0)
            f += c.rate_feedforward * self.dv
            ab = abs(self.b)
            if ab > c.turn_first_deg:
                room = max(c.turn_full_scale_deg - c.turn_first_deg, 1e-3)
                f *= clampf(1.0 - (ab - c.turn_first_deg) / room, 0.0, 1.0)
            out.forward = clampf(f, 0.0, 1.0) * c.max_forward
        return out

    # -- 4) asymmetric slew limiter -------------------------------------------
    def _slew(self, raw: Command, dt: float) -> Command:
        c = self.cfg
        if raw.state == State.LOST:
            self.out_fwd = self.out_turn = 0.0
        else:
            self.out_fwd += clampf(raw.forward - self.out_fwd, -c.fwd_fall_per_s * dt, c.fwd_rise_per_s * dt)
            self.out_turn += clampf(raw.turn - self.out_turn, -c.turn_per_s * dt, c.turn_per_s * dt)
        return Command(self.out_fwd, self.out_turn, raw.state)
