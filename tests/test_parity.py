# SPDX-License-Identifier: MIT
"""Checks that the C++ header and the Python reference agree on the demo sequence (skipped without g++)."""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(ROOT, "python"))
from follow_smoothing import FollowPipeline, Measurement  # noqa: E402


@unittest.skipUnless(shutil.which("g++"), "g++ not available")
class TestParity(unittest.TestCase):
    def test_cpp_matches_python(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = os.path.join(tmp, "demo")
            subprocess.check_call(["g++", "-std=c++11", "-O2", os.path.join(ROOT, "examples", "demo.cpp"), "-o", exe])
            lines = subprocess.check_output([exe], text=True).strip().splitlines()[1:]
        pipe, dt = FollowPipeline(), 0.05
        for i, line in enumerate(lines):
            t = i * dt
            valid = not (100 <= i < 115)
            d = 1.5 + 0.3 * t + ((i % 7) - 3) * 0.02
            b = 10.0 * math.sin(t) + ((i % 5) - 2) * 1.5
            if i == 60:
                d, b = 9.0, 120.0
            cmd = pipe.update(Measurement(valid, d, b), dt)
            f = line.split(",")
            self.assertEqual(int(f[5]), int(cmd.state), f"state differs at tick {i}")
            self.assertAlmostEqual(float(f[6]), cmd.forward, delta=0.01, msg=f"forward differs at tick {i}")
            self.assertAlmostEqual(float(f[7]), cmd.turn, delta=0.01, msg=f"turn differs at tick {i}")


if __name__ == "__main__":
    unittest.main()
