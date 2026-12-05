# k350-follow-smoothing

A small, self-contained **target-smoothing and follow-state pipeline** for a "follow-me" cart that gets a noisy
range + bearing to a tag (UWB-style). Header-only C++11 aimed at ESP32 (no heap) with a line-for-line Python
reference, unit tests, and a simulated-data demo.

> **This is a deliberately partial excerpt.** It comes from my work on the K350 follow cart, a commercial project.
> It contains the *generic* signal-conditioning and follow-policy layer only. It has no sensor drivers, no motor or
> actuator interface, no safety chain, no calibration data and no tuned parameters, and it is not enough to rebuild the
> product. Every constant is an illustrative placeholder.

```mermaid
flowchart LR
    A["raw (distance, bearing)<br/>noisy / missing / outliers"] --> B["Range gate<br/>invalid + outlier rejection<br/>re-lock after N rejects"]
    B --> C["Alpha-beta tracker<br/>distance + closing rate<br/>bearing + turn rate<br/>(smoother bearing when close)"]
    C --> D["Follow policy<br/>LOST / HOLD_NEAR / FOLLOW<br/>hysteresis band, turn-first"]
    D --> E["Asymmetric slew limiter<br/>gentle accel, quicker brake"]
    E --> F["forward 0..1<br/>turn -1..+1"]
```

## What it does

| Stage | Behaviour |
|---|---|
| **Range gate** | Drops missing frames, zero or out-of-range distances, and jumps that disagree with the tracker's prediction. If the target genuinely moves (N consecutive rejects) it re-locks instead of ignoring it forever. |
| **Alpha-beta tracker** | Constant-velocity filter (a steady-state Kalman filter) on distance and bearing. It coasts through short dropouts, then reports LOST. Bearing is smoothed harder at close range, where it is least reliable. |
| **Follow policy** | Three states: `LOST`, `HOLD_NEAR`, `FOLLOW`. A hysteresis band between "stop below" and "resume above" distances stops the cart creeping when parked. Forward speed ramps with distance, and is cut when the bearing error is large ("turn first, then drive"). |
| **Slew limiter** | Separate rise and fall rates for forward command (brake faster than you accelerate). Turn command is rate-limited too. A lost target zeroes the output at once. |

## Quick start

```bash
# C++ (header only, C++11; tested here with g++)
g++ -std=c++11 -O2 -Wall -Wextra -Wpedantic tests/test_follow_smoothing.cpp -o t && ./t

# Python reference + all tests (includes a C++ vs Python parity check when g++ is present)
python3 -m unittest discover -s tests -v

# Simulated walk -> docs/demo.csv + docs/demo.png (matplotlib optional)
python3 examples/simulate_walk.py
```

```cpp
#include "follow_smoothing.hpp"
using namespace followsmooth;

FollowPipeline pipe;                        // default Config = placeholders; tune on your own hardware
Measurement m{true, distance_m, bearing_deg};
Command cmd = pipe.update(m, 0.02f);        // call every control tick; dt in seconds
// cmd.forward in [0,1], cmd.turn in [-1,1] (+ = right), cmd.state = LOST / HOLD_NEAR / FOLLOW
// Feed cmd into your own drive layer, behind your own independent safety gate.
```

## Demo (simulated data)

![simulated walk](docs/demo.png)

The simulator (`python/sim.py`, fixed seed) walks a "person" away, around a curve, to a stop and back, with Gaussian noise,
about 3% dropped frames, a few wild outliers and a 1 s dropout. The plot shows raw samples (red), filtered estimate (blue)
and the resulting commands. On this simulated data the distance RMS error is **0.276 m raw** (outliers included) versus
**0.023 m filtered**. This is a simulation of the filter only, not a field measurement; the cart is not in the loop.

## Repository layout

```
include/follow_smoothing.hpp     header-only C++11 pipeline (ESP32-friendly)
python/follow_smoothing.py       Python reference implementation (same logic)
python/sim.py                    deterministic simulated walk
examples/simulate_walk.py        runs the sim, writes docs/demo.csv + docs/demo.png
examples/demo.cpp                tiny C++ demo that prints a CSV
tests/                           C++ tests, Python tests, C++/Python parity test
docs/                            demo plot and CSV
```

## How this was built with Grok

I run my K350 follow-cart project with **Grok Bot** agents as engineering helpers, in the roles I assign them. The record below
comes from my git history and GitHub (the project repositories are private, so these numbers are my own count).

- **FollowBox hardware repo (private):** 13 commits are authored by `Grok Bot` (2026-10-10 to 2026-10-24: PCB schematic pages,
  footprint verification, board-layout drafts, and CI / pre-submit check tooling). 27 of the repo's 30 pull requests come from
  `grok/*` branches (7 merged, 20 still open as draft/evidence/"do not merge" reviews). Many are evidence-only PRs that record a
  check, with explicit "NOT PASSED" status when a gate had not been met.
- **K350 follow firmware (private):** the follow algorithm, the 20 Hz telemetry pipeline and the review of field logs were developed in
  conversations with Grok Bot agents set up for this project: a customer-follow project agent, a follow-smoothing working group, and
  role-based reviewer agents. Grok Bot helped with the design (gating, alpha-beta tracking, hysteresis, slew limits), the
  implementation, the unit tests, and review.
- **This repository:** a Grok Bot agent extracted the generic idea from the private code, **rewrote it from scratch** as a standalone
  library with documented placeholder constants, added the tests and the simulator, and ran a secrets/IP review before publishing.
  I reviewed the result and decided what is public.

What I deliberately did **not** publish: the full firmware, controller gains and tuned constants, calibration tables, the
motor-driver layer, OTA signing keys and release tooling, network credentials, customer information, PCB files, and any
other part that would let someone rebuild the product.

## License

MIT, see [LICENSE](LICENSE). The constants in this repo are placeholders and the code carries no warranty: do not use it as a safety system.

---

## 中文简介

**k350-follow-smoothing** 是我做的 K350 自动跟随小车里"通用部分"的精简版：把 UWB 之类的带噪声"距离 + 方位"数据，
经过 **异常值门限 → α-β 滤波 → 滞回跟随状态机（丢失 / 近距停车 / 跟随）→ 加减速分开的斜率限制**，输出前进量 [0,1] 和转向量 [-1,1]。
纯头文件 C++11（可直接用于 ESP32，不用堆内存），附 Python 参考实现、单元测试、C++/Python 一致性测试和一个模拟数据演示。

**这只是有意公开的一部分。** 完整固件、PID/控制参数、标定数据、电机驱动、OTA 签名密钥、客户信息、PCB 文件均不在此仓库中，
所有常数都是示例占位值，不对应任何真实整车。

**怎么用 Grok 做的：** 我用多个 Grok Bot 智能体分角色协助 K350 项目：PCB 原理图/布局草稿与评审（私有仓库里有 13 个由 `Grok Bot` 提交的 commit，
30 个 PR 中 27 个来自 `grok/*` 分支）、跟随算法与平滑的设计、实现、测试和实车日志复盘。这个仓库本身，是由 Grok Bot 智能体从私有代码中提炼通用思路，
**从零重写**成可独立运行的库，补上测试和模拟器，并做过密钥/IP/客户信息检查后才公开，由我审核决定公开范围。
（私有仓库的数字是我自己统计的，外部无法直接核对。）

运行：`python3 -m unittest discover -s tests -v`，演示：`python3 examples/simulate_walk.py`。
