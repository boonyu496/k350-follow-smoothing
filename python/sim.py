# SPDX-License-Identifier: MIT
"""Deterministic simulated walk used by the demo and the tests (no external data needed)."""
from __future__ import annotations

import math
import random
from typing import Iterator, Tuple

from follow_smoothing import Measurement

DT = 0.05  # 20 Hz


def scenario(seed: int = 7, duration_s: float = 40.0) -> Iterator[Tuple[float, float, float, Measurement]]:
    """Yield (t, true_distance, true_bearing, noisy_measurement).

    The "person" walks away, curves to the side, stops, then comes back. Measurements get
    Gaussian noise (worse bearing noise up close), ~3% dropped frames, a few outlier jumps,
    and a 1.0 s dropout.
    """
    rng = random.Random(seed)
    n = int(duration_s / DT)
    for i in range(n):
        t = i * DT
        if t < 8:      d, b = 1.5 + 0.35 * t, 0.0
        elif t < 18:   d, b = 4.3 + 0.1 * (t - 8), 25.0 * math.sin((t - 8) / 10 * math.pi)
        elif t < 26:   d, b = 5.3, 0.0
        else:          d, b = max(0.7, 5.3 - 0.5 * (t - 26)), -15.0 * math.sin((t - 26) / 14 * math.pi)
        sd = 0.04
        sb = 2.0 if d > 1.5 else 6.0
        m = Measurement(True, d + rng.gauss(0, sd), b + rng.gauss(0, sb))
        if rng.random() < 0.03:
            m = Measurement(False)
        elif rng.random() < 0.015:
            m = Measurement(True, d + rng.choice([-1, 1]) * rng.uniform(1.5, 3.0), b + rng.uniform(-90, 90))
        if 31.0 <= t < 32.0:
            m = Measurement(False)
        yield t, d, b, m
