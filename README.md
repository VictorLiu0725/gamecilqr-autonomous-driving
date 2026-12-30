# Contingency AL-iLQGames v2.0 (GameCILQR v2): Coupled Feedback Nash Differential Game Planner in Pure C++17

[![Pure C++17 STL](https://img.shields.io/badge/C%2B%2B17%20STL-ZERO%20Eigen%20%2F%20CasADi%20%2F%20IPOPT-00599C?style=for-the-badge&logo=cplusplus)](#runtime-environment)
[![Strict No-Shield](https://img.shields.io/badge/Strict%20No--Shield-60%2F60%20Zero%20Collisions-22c55e?style=for-the-badge)](#verified-benchmarks)
[![CTest Gates](https://img.shields.io/badge/CTest-14%20Internal%20Checks%20PASS-10b981?style=for-the-badge)](#verified-benchmarks)
[![Source ZIP on Gumroad](https://img.shields.io/badge/Source%20ZIP-%2439%20on%20Gumroad-38bdf8?style=for-the-badge&logo=gumroad&logoColor=white)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)

> **Architecture, Benchmark & Pre-Purchase Evaluation Repository:** Pure **C++17 STL** implementation of **Coupled Feedback Nash AL-iLQGames + `0.5 s` Shared-Prefix Contingency Tree** (zero Eigen, CasADi, IPOPT, or ROS). With ~130 lines of hardcoded lateral-yield heuristics deleted and external safety shields turned off (`--strict-planner`), it passes **6/6 nominal** and **60/60 Monte Carlo runs** with **0 collisions** and **0 ego infeasibilities** (`EgoMs 2.97–26.77 ms`, `Fleet P95 < 93 ms`).

<p align="center">
  <img src="docs/media/gamecilqr_demo.gif" alt="Contingency AL-iLQGames v2.0 C++17 Coupled Feedback Nash Demo" width="900" />
</p>

## Quick Evaluation Summary

| Item | Details |
|---|---|
| **Full 1080p 6-Scene Replay** | [Watch all 6 scenes on YouTube (1080p)](https://youtu.be/7jWs6gsHD6s) |
| **Technical Reference** | [v1.0 Legacy 12-Bug Audit Reference](docs/Technical_Manual_GameCILQR_and_12_Bug_Fixes.md) · [Engineering Blog](https://victorliu0725.github.io/) |
| **Verified Performance** | `EgoMs 2.97–26.77 ms`, `Fleet P95 12.40–92.22 ms`, **60/60 strict no-shield MC with 0 collisions & 0 ego infeasibilities**, 14/14 CTest internal checks PASS ([full table](#verified-benchmarks)) |
| **Runtime Environment** | Pure C++17 STL (zero Eigen, CasADi, IPOPT, or ROS) + optional Python replay/GUI ([exact requirements](#runtime-environment)) |
| **Delivery Package** | `Contingency_AL_iLQGames_v2_0_CPP17_6Scenes_EN.zip` — full C++17 solver, 14-check CTest suite, 3-generation ablation harness & live GUI ([file layout](#whats-included)) |
| **License Scope** | Commercial Single-Seat License for individual R&D, internal prototyping, and benchmarking ([full terms](#license-scope)) |
| **Full Source Package** | **[Get Contingency AL-iLQGames v2.0 Source ZIP on Gumroad (`$39` one-time, lifetime access)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)** |

---

## Architecture Highlights (Why v2.0 Replaced Single-Agent IBR)

When we deleted ~130 lines of hardcoded lateral-yield heuristics (such as legacy S4/S5 fixed `-1.15 m` shift rules) and disabled the external safety shield on the v1.0 single-agent Iterated Best Response (IBR) solver, IBR broke down immediately: **only 3/6 scenarios passed, with 53 collision steps**.

**Contingency AL-iLQGames v2.0** solves the coupled multi-agent differential game in **Pure C++17 STL**:

1. **True `5M` Joint-State Coupled Feedback Nash Riccati + Coupled Box Active-Set KKT:** Solves the `2M x 2M` coupled linear Nash system at every backward step. Because a single-pass clamp misses interior-to-bound jumps and asymmetric coupled blocks can cycle when the matrix is not a P-matrix, v2.0 runs a coupled active-set loop with cycling detection that escalates Levenberg-Marquardt regularization automatically (verified by CTest check #13).
2. **`0.5 s` Shared-Prefix Dual-Branch Contingency Tree:** Solves the `(4M - 2) x (4M - 2)` coupled shared-prefix system over `k_b = 5` steps so ego's immediate controls stay jointly feasible against both aggressive (`p0`) and cooperative (`p1`) opponent hypotheses before branching smoothly.
3. **Emergent Passing & Multi-Homotopy Detour (Zero Hardcoded Nudge Rules):** S5 narrow-road courtesy passing emerges directly from coupled Nash gradients (`0.65 m` OBB clearance, **`+18%` wider** than v1.0's hardcoded `0.55 m`); S6 enumerates left/right construction-barrier homotopies without `nudge_sign` hints (`11.8 s` vs `21.9 s`, **`-46.1%` faster** and wider `0.82 m > 0.71 m`).
4. **Type-Level Observation Isolation (`ObservedAgent`) + Decoupled Matched-Nash Bayesian Belief:** Compiler-enforced boundary prevents peeking at opponent private parameters (CTest poisoning diff = `0.000000`), while decoupled matched-Nash likelihoods separate opponent types (`S2 V1: 98% L1`; `S6 V1: 98% L0 / V2: 98% L1 / V3: 93% L0`).

---

## Verified Benchmarks

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Contingency AL-iLQGames v2.0 Six Interactive Driving Scenes Overview" width="900" />
</p>

### 3-Generation Strict Ablation (`--strict-planner`, Zero Safety Shield, GCC `-O3`)

| Solver Generation | Strict Pass | Collision Steps | Ego Infeasibilities | Active Constraint Violation (`ActViol`) | Runtime (`EgoMs` / `Fleet P95`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **v1.0 IBR Baseline** *(no rules, no shield)* | `3 / 6` | **53** | - | - | S2 deadlocks 28 s, S3 51 coll, S5 truck scrape |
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

## Runtime Environment

| Component | Required Tools | Third-Party Dependencies | Tested OS |
|---|---|---|---|
| **C++17 Solver & CTest** | Any C++17 compiler (`g++` / `clang++` / `MSVC`) + `CMake >= 3.14` | **None** (100% Pure C++17 STL — zero Eigen, CasADi, IPOPT, or ROS) | Linux, macOS, Windows |
| **Live GUI & 1080p Replay (Optional)** | `Python >= 3.9` | `numpy`, `matplotlib`, `Pillow` (`ffmpeg` optional for MP4 export) | Linux, macOS, Windows |

---

## What Is Included

This public repository holds the architecture overview, benchmark results, legacy audit reference, and demo media. The downloadable package **`Contingency_AL_iLQGames_v2_0_CPP17_6Scenes_EN.zip`** contains:

```text
Contingency_AL_iLQGames_v2_0_CPP17_6Scenes_EN.zip
├── README.md                          # Quick-start build, CTest, live GUI & ablation commands
├── CMakeLists.txt & build_and_run.sh  # One-command Release build + 14-check CTest + 6 strict scenarios
├── include/ & src/                    # Pure C++17 STL Coupled Feedback Nash + Shared-Prefix Tree solver,
│                                      # ObservedAgent isolation wrapper, OBB SDF & friction-circle MRM
├── run_live.sh & replay_gamecilqr.py  # Mode 1 live streaming GUI (./run_live.sh 5) & Mode 2 1080p replay
└── tests/benchmark_game_ablations.py  # Reproduces 3-gen ablations, 60-round MC, and obs-noise stress tests
```

---

## License Scope

The source package is licensed under a **Commercial Single-Seat License** (one-time purchase, lifetime access, no subscription):

- **Allowed:** Study, modify, and integrate the code into your personal, academic, thesis, or single-engineer internal commercial R&D prototypes and closed-loop benchmarks.
- **Not Allowed:** Redistributing, reselling, sharing, or publishing the paid source code publicly (in whole or as a competing template/course package).
- **Direct Support:** Reply to your Gumroad receipt email for compile or environment setup help.

### Get the Pure C++17 v2.0 Source Package

**[Download Contingency AL-iLQGames v2.0 Source ZIP on Gumroad (`$39` one-time purchase)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)**

*Technical notes & related write-ups: [victorliu0725.github.io](https://victorliu0725.github.io/)*

---

<sub>中文用户参考：[B站 1080p 演示](https://www.bilibili.com/video/BV1L6ywzfEW7/) · [B站小店](https://b23.tv/ffNI0de)</sub>
