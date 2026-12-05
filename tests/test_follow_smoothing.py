# SPDX-License-Identifier: MIT
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

from follow_smoothing import Config, FollowPipeline, Measurement, State, wrap_deg  # noqa: E402
from sim import DT, scenario  # noqa: E402


def run(pipe, d, b, seconds, valid=True):
    cmd = None
    for _ in range(int(seconds / DT)):
        cmd = pipe.update(Measurement(valid, d, b), DT)
    return cmd


class TestFollowSmoothing(unittest.TestCase):
    def test_wrap(self):
        self.assertAlmostEqual(wrap_deg(190), -170)
        self.assertAlmostEqual(wrap_deg(-190), 170)
        self.assertAlmostEqual(wrap_deg(180), 180)

    def test_outlier_is_rejected(self):
        p = FollowPipeline()
        run(p, 3.0, 0.0, 2.0)
        p.update(Measurement(True, 8.0, 80.0), DT)  # single wild sample
        e = p.estimate()
        self.assertTrue(e.rejected_last)
        self.assertLess(abs(e.distance_m - 3.0), 0.2)

    def test_relock_when_target_really_jumps(self):
        p = FollowPipeline()
        run(p, 3.0, 0.0, 2.0)
        run(p, 6.0, 0.0, 0.5)  # persistent new position
        self.assertLess(abs(p.estimate().distance_m - 6.0), 0.3)

    def test_hysteresis_band(self):
        c = Config()
        p = FollowPipeline(c)
        run(p, 2.0, 0.0, 2.0)
        self.assertEqual(run(p, 2.0, 0.0, 0.1).state, State.FOLLOW)
        # drop below stop threshold -> hold
        self.assertEqual(run(p, 0.8, 0.0, 3.0).state, State.HOLD_NEAR)
        # inside the band (between stop and resume) -> still hold, no creeping
        cmd = run(p, 1.1, 0.0, 3.0)
        self.assertEqual(cmd.state, State.HOLD_NEAR)
        self.assertEqual(cmd.forward, 0.0)
        # clearly beyond resume -> follow again
        self.assertEqual(run(p, 2.0, 0.0, 3.0).state, State.FOLLOW)

    def test_turn_first_reduces_forward(self):
        a, b = FollowPipeline(), FollowPipeline()
        fa = run(a, 3.5, 0.0, 6.0).forward
        fb = run(b, 3.5, 35.0, 6.0).forward
        self.assertGreater(fa, fb)
        self.assertGreater(run(FollowPipeline(), 3.5, 35.0, 6.0).turn, 0)   # target on the right -> +turn
        self.assertLess(run(FollowPipeline(), 3.5, -35.0, 6.0).turn, 0)

    def test_lost_target_stops_immediately_after_coast(self):
        p = FollowPipeline()
        run(p, 3.5, 0.0, 3.0)
        cmd = run(p, 0.0, 0.0, 1.0, valid=False)
        self.assertEqual(cmd.state, State.LOST)
        self.assertEqual((cmd.forward, cmd.turn), (0.0, 0.0))

    def test_slew_limits(self):
        c = Config()
        p = FollowPipeline(c)
        prev = 0.0
        for _ in range(200):
            cmd = p.update(Measurement(True, 5.0, 0.0), DT)
            self.assertLessEqual(cmd.forward - prev, c.fwd_rise_per_s * DT + 1e-6)
            prev = cmd.forward
        self.assertAlmostEqual(prev, c.max_forward, places=2)
        # braking is allowed to be faster than accelerating
        cmd = p.update(Measurement(True, 1.0, 0.0), DT)
        self.assertLessEqual(prev - cmd.forward, c.fwd_fall_per_s * DT + 1e-6)

    def test_simulated_walk_filtering_helps(self):
        p = FollowPipeline()
        raw, est = [], []
        for _, d, _, m in scenario():
            cmd = p.update(m, DT)
            if m.valid:
                raw.append((m.distance_m - d) ** 2)
            if cmd.state != State.LOST:
                est.append((p.estimate().distance_m - d) ** 2)
        rms = lambda v: (sum(v) / len(v)) ** 0.5
        self.assertLess(rms(est), 0.5 * rms(raw))

    def test_outputs_are_bounded(self):
        p = FollowPipeline()
        for _, _, _, m in scenario(seed=3):
            c = p.update(m, DT)
            self.assertTrue(0.0 <= c.forward <= 1.0)
            self.assertTrue(-1.0 <= c.turn <= 1.0)


if __name__ == "__main__":
    unittest.main()
