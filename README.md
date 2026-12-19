# Contingency AL-iLQGames v2.0 (GameCILQR v2): Coupled Feedback Nash Differential Game Planner in Pure C++17 (Showcase & Benchmark)

[![Get Full C++17 v2.0 Source](https://img.shields.io/badge/Gumroad-C%2B%2B17%20v2.0%20Source%20%2439%20Launch-38bdf8?style=for-the-badge&logo=gumroad&logoColor=white)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Pure C++17 STL](https://img.shields.io/badge/C%2B%2B17%20STL-ZERO%20Eigen%20%2F%20CasADi%20%2F%20IPOPT-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Strict No-Shield](https://img.shields.io/badge/Strict%20No--Shield-60%2F60%20Zero%20Collisions-22c55e?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![CTest Gates](https://img.shields.io/badge/CTest-14%20Internal%20Checks%20PASS-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Free ROS 2 Skill](https://img.shields.io/badge/Free%20Bonus-ROS%202%20Debug%20Skill%20(%240%2B)-8b5cf6?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **v2.0 Major Upgrade (from single-agent IBR to true Coupled Feedback Nash + Shared-Prefix Contingency Tree):** Implemented in **100% Pure C++17 STL** (zero Eigen, CasADi, IPOPT, or ROS). With ~130 lines of hardcoded lateral-yield heuristics deleted and the external safety shield turned off (`--strict-planner`), it passes **6/6 nominal** and **60/60 Monte Carlo runs** with **0 collisions** and **0 ego infeasibilities** (`EgoMs 2.97–26.77 ms`, `Fleet P95 < 93 ms`).

<p align="center">
  <img src="docs/media/gamecilqr_demo.gif" alt="Contingency AL-iLQGames v2.0 C++17 Coupled Feedback Nash Demo" width="900" />
</p>

> 🎬 **[Watch / Download Full 1080p v2.0 6-Scene Demo (MP4)](docs/media/02_Demo_1080p_GameCILQR_EN.mp4)** · 📄 **[v1.0 Legacy 12-Bug Audit Reference](docs/Technical_Manual_GameCILQR_and_12_Bug_Fixes.md)** · 🚀 **[Get Pure C++17 v2.0 Source (`$39` Launch Price)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)**

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站实机演示](https://www.bilibili.com/video/BV1L6ywzfEW7/) · [B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Why v2.0 Replaced Single-Agent IBR + Hardcoded Yield Rules

When we stripped ~130 lines of hardcoded lateral-yield heuristics (such as legacy S4/S5 fixed `-1.15 m` shift rules) and disabled the external safety shield on the v1.0 single-agent Iterated Best Response (IBR) solver, IBR broke down immediately: **only 3/6 scenarios passed, with 53 collision steps**.

**Contingency AL-iLQGames v2.0** solves the real coupled multi-agent differential game in **Pure C++17 STL**:

1. **True `5M` Joint-State Coupled Feedback Nash Riccati + Coupled Box Active-Set KKT:** Solves the `2M × 2M` coupled linear Nash system at every backward step. A single-pass clamp misses interior-to-bound jumps and asymmetric coupled blocks can cycle when the matrix is not a P-matrix; v2.0 runs a coupled active-set loop with cycling detection that escalates Levenberg–Marquardt regularization automatically (verified by CTest check #13).
2. **`0.5 s` Shared-Prefix Dual-Branch Contingency Tree:** Solves the `(4M - 2) × (4M - 2)` coupled shared-prefix system over `k_b = 5` steps so ego's immediate controls stay jointly feasible against both aggressive (`p0`) and cooperative (`p1`) opponent hypotheses before branching smoothly.
3. **Emergent Passing & Multi-Homotopy Detour (Zero Hardcoded Nudge Rules):** S5 narrow-road courtesy passing emerges directly from coupled Nash gradients (`0.65 m` OBB clearance, **`+18%` wider** than v1.0's hardcoded `0.55 m`); S6 enumerates left/right construction-barrier homotopies without `nudge_sign` hints (`11.8 s` vs `21.9 s`, **`-46.1%` faster** and wider `0.82 m > 0.71 m`).
4. **Type-Level Observation Isolation (`ObservedAgent`) + Decoupled Matched-Nash Bayesian Belief:** Compiler-enforced boundary prevents peeking at opponent private parameters (CTest poisoning diff = `0.000000`), while decoupled matched-Nash likelihoods cleanly identify opponent types (`S2 V1: 98% L1`; `S6 V1: 98% L0 / V2: 98% L1 / V3: 93% L0`).

---

## Verified v2.0 Benchmarks (`--strict-planner`, Zero Safety Shield, GCC `-O3`)

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Contingency AL-iLQGames v2.0 Six Interactive Driving Scenes Overview" width="900" />
</p>

### 3-Generation Strict Ablation (No External Safety Shield)

| Solver Generation | Strict Pass | Collision Steps | Ego Infeasibilities | Active Constraint Violation (`ActViol`) | Runtime (`EgoMs` / `Fleet P95`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **v1.0 IBR Baseline** *(no rules, no shield)* | `3 / 6` | **53** | — | — | S2 deadlocks 28 s, S3 51 coll, S5 truck scrape |
| **Coupled Nash MAP** *(single branch)* | `6 / 6` | `0` | `1` | `1.422` | Single-intent commitment under uncertainty |
| **Contingency AL-iLQGames v2.0 (Nominal)** | **`6 / 6`** | **`0`** | **`0`** | **`<= 0.110`** | **`2.97–26.77 ms` / `12.40–92.22 ms`** |

### Stress & Verification Summary
- **60-Round Monte Carlo (`--strict-planner`):** **`60 / 60` zero collisions**, **`EgoInf = 0`**, **`ActViol <= 0.171 (< 0.18)`**, **`RdBr <= 0.250`**, `Fleet P95 <= 90.03 ms`.
- **Strong Observation Noise (`0.40 m` pos + `0.20 m/s` vel, Strict):** **`6 / 6` zero collisions** (only `3` steps in S5 smoothly handled by deterministic friction-circle MRM).
- **Automated Regression Suite:** **1 CTest suite passing (14 internal checks)** covering observation isolation, coupled KKT active-set cycling recovery, and OBB SDF gradients.

### Honest Capability Boundaries
- Computes a finite-iteration local Feedback Nash approximation (not a global equilibrium solver) and reports terminal unregularized KKT residuals (`S1–S5 NashR 0.003–0.655`, dense 4-car `S6 mean 3.252`).
- Low-probability (`p < 0.12`) branches in 60-round MC may retain `AllViol <= 0.788`; under `0.40 m` observation noise, subtle S2 yielding can be masked (`OppBr = 0.803`).
- Uses a 5-state kinematic bicycle + friction-circle AL model with soft quadratic jerk penalties rather than hard jerk bounds.

---

## What Is Included in the Full Commercial Source Package

This public repository hosts the **architecture overview, benchmarks, and showcase media**. The full buildable package (`Contingency_AL_iLQGames_v2_0_CPP17_6Scenes_EN.zip`, Commercial Single-Seat License) includes:
- 100% Pure C++17 STL source (`CMakeLists.txt`, headers, solver, 14-check CTest suite) — **zero third-party C++ libraries**
- Dual visualization workflow: Mode 1 live streaming GUI (`./run_live.sh 5`) & Mode 2 1080p dual-branch offline replay (`replay_gamecilqr.py`)
- Full ablation harness (`tests/benchmark_game_ablations.py`) to reproduce 3-generation ablations, 60-round MC, and noise stress locally

👉 **[Get Pure C++17 v2.0 Source on Gumroad — Launch Price `$39`](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **Belief-Space K-Level MCTS v2.0 (C++17)** | Zero-dep C++17 belief-space discrete game planner, `P_coll<=1%` + CVaR, 20 CTest gates, `60/60` strict 0 coll | [Source ($29)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17) |
| **Bayesian EUDM v2.0 (3-Lang, 6 Scenes)** | DCP-Tree + Multi-Corridor CFB (8 joint worlds), `0.53–1.88 ms` 4T C++17 + NumPy + 0-Toolbox MATLAB | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Bayesian MPDM v4.6 (3-Lang, 6 Scenes)** | Windowed Bayesian intent + up to 16 joint worlds + 10s brake-stop + signals/peds, 156 stress runs 0 coll | [Source ($39)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang) |
| **3D Spatiotemporal DP + AL-iLQR (3-Lang)** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy, >200 Hz C++17 + NumPy + MATLAB | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **AL-SQP NMPC (Drone + Vehicle, 3-Lang)** | Zero-solver C++17 + NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC (14-in-1)** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` First-Domino root-cause diagnosis (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 / Nav2 / SLAM debugging skill | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站实机演示](https://www.bilibili.com/video/BV1L6ywzfEW7/) · [B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
