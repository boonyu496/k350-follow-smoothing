# SPDX-License-Identifier: MIT
"""Run the simulated walk through the pipeline, write docs/demo.csv and docs/demo.png."""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "python"))

from follow_smoothing import FollowPipeline  # noqa: E402
from sim import DT, scenario  # noqa: E402

rows = []
pipe = FollowPipeline()
for t, d, b, m in scenario():
    cmd = pipe.update(m, DT)
    e = pipe.estimate()
    rows.append(dict(t=round(t, 3), true_d=round(d, 4), true_b=round(b, 3),
                     raw_d=round(m.distance_m, 4) if m.valid else "", raw_b=round(m.bearing_deg, 3) if m.valid else "",
                     est_d=round(e.distance_m, 4), est_b=round(e.bearing_deg, 3), rejected=int(e.rejected_last),
                     state=int(cmd.state), forward=round(cmd.forward, 4), turn=round(cmd.turn, 4)))

out = os.path.join(HERE, "..", "docs")
with open(os.path.join(out, "demo.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)


def rms(pairs):
    pairs = list(pairs)
    return (sum(x * x for x in pairs) / len(pairs)) ** 0.5


raw_err = rms(r["raw_d"] - r["true_d"] for r in rows if r["raw_d"] != "")
est_err = rms(r["est_d"] - r["true_d"] for r in rows if r["state"] != 0)
print(f"distance RMS error  raw: {raw_err:.3f} m   filtered: {est_err:.3f} m  (simulated data)")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    print("matplotlib not installed; skipping plot")
    sys.exit(0)

t = [r["t"] for r in rows]
fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
ax[0].plot(t, [r["true_d"] for r in rows], "k-", lw=1.5, label="true distance")
ax[0].plot([r["t"] for r in rows if r["raw_d"] != ""], [r["raw_d"] for r in rows if r["raw_d"] != ""], ".", ms=3, c="tab:red", alpha=.5, label="raw (noisy, outliers, dropouts)")
ax[0].plot(t, [r["est_d"] for r in rows], "-", c="tab:blue", label="filtered")
ax[0].axhline(1.0, ls=":", c="gray"); ax[0].axhline(1.2, ls=":", c="gray")
ax[0].set_ylabel("distance (m)"); ax[0].legend(loc="upper right", fontsize=8)
ax[1].plot(t, [r["true_b"] for r in rows], "k-", lw=1.5, label="true bearing")
ax[1].plot([r["t"] for r in rows if r["raw_b"] != ""], [r["raw_b"] for r in rows if r["raw_b"] != ""], ".", ms=3, c="tab:red", alpha=.5, label="raw")
ax[1].plot(t, [r["est_b"] for r in rows], "-", c="tab:blue", label="filtered")
ax[1].set_ylim(-100, 100); ax[1].set_ylabel("bearing (deg)"); ax[1].legend(loc="upper right", fontsize=8)
ax[2].plot(t, [r["forward"] for r in rows], c="tab:green", label="forward")
ax[2].plot(t, [r["turn"] for r in rows], c="tab:purple", label="turn")
ax[2].plot(t, [r["state"] / 2 for r in rows], c="gray", ls="--", lw=.8, label="state (0 lost / .5 hold / 1 follow)")
ax[2].set_ylabel("command"); ax[2].set_xlabel("time (s)"); ax[2].legend(loc="upper right", fontsize=8)
fig.suptitle("Simulated walk: gate + alpha-beta + hysteresis + slew (placeholder constants)")
fig.tight_layout()
fig.savefig(os.path.join(out, "demo.png"), dpi=110)
print("wrote docs/demo.csv and docs/demo.png")
