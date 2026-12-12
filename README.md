# GameCILQR: C++17 Zero-Dependency Continuous Game-Theoretic Autonomous Driving Planner (Showcase & Audit)

[![Get Full C++17 Source Code](https://img.shields.io/badge/Gumroad-Full%20C%2B%2B17%20Source%20%2439%20(Early--Bird)-38bdf8?style=for-the-badge&logo=gumroad&logoColor=white)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![C++17 Zero Deps](https://img.shields.io/badge/C%2B%2B17%20STL-ZERO%20External%20Libs-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Speed](https://img.shields.io/badge/Step%20Time-0.079--0.107%20ms-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Stress Test](https://img.shields.io/badge/Monte--Carlo-60%2F60%20Zero%20Collisions-22c55e?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)
[![Free ROS 2 Skill](https://img.shields.io/badge/Free%20Bonus-ROS%202%20Debug%20Skill%20(%240%2B)-8b5cf6?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Real-Time Continuous Differential Game Planning in Pure C++17 STL (`0.08 ms/step`, ~30× faster than legacy baselines):** Combining **Online 2D Continuous Bayesian K-Level Opponent Belief Filtering**, **2-Round Synchronous Iterative Best Response (IBR)**, and **Convex Augmented-Lagrangian CILQR** with **coupled RK2 midpoint analytical Jacobians** across 6 closed-loop interactive driving scenarios.

<p align="center">
  <img src="docs/media/gamecilqr_demo.gif" alt="GameCILQR C++17 Continuous Game-Theoretic Driving Demo" width="900" />
</p>

> 🎬 **[Watch / Download Full 1080p 6-Scene Demo Video (`56s` MP4)](docs/media/02_Demo_1080p_GameCILQR_EN.mp4)** · 📄 **[Read Technical Manual & 12 Legacy Bug-Fix Audit](docs/Technical_Manual_GameCILQR_and_12_Bug_Fixes.md)** · 🚀 **[Get Zero-Dependency C++17 Source (`$39` Launch Price)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)**

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站实机演示](https://www.bilibili.com/video/BV1L6ywzfEW7/) · [B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Key Engineering Breakthroughs (12 Legacy GameCILQR Bugs Fixed)

After auditing legacy open-source GameCILQR implementations, we eliminated 12 high-severity numerical and architectural bugs (fully documented in the [Technical Manual](docs/Technical_Manual_GameCILQR_and_12_Bug_Fixes.md)):
1. **Zero Third-Party C++ Dependencies:** Stripped 7 heavy libraries (`Eigen3`, hardcoded `fmt`, `yaml-cpp`, `spdlog`, `OpenMP`, `Python3-dev`, `matplotlibcpp`). Hand-crafted fixed `5×5 / 2×2` analytical algebra compiles cleanly under `-Wall -Wextra -Wpedantic -O3` in `< 2 s` and solves in **`0.079–0.107 ms/step`**.
2. **Coupled 2nd-Order Midpoint (RK2) Analytical Jacobians:** Replaces decoupled 1st-order Euler linearization (where $\partial(p_x,p_y)/\partial a = 0$ and $\partial\psi/\partial\dot\delta = 0$), removing a full step of control lag.
3. **Convex Augmented Lagrangian vs. Vanishing Sigmoid Barriers:** Eliminates flat gradients under deep penetration while guaranteeing PSD Gauss–Newton Hessians, exact $\pm\pi$ heading wraparound (`NormalizeAngle`), and clamped open-curve Frenet projection.
4. **Online 2D Continuous Bayesian Belief Filtering:** Infers opponent policy (`Level-0` stubborn vs. `Level-1` reactive) from **both velocity and 2D lateral nudge residuals**—detecting cooperative lateral yields (`+0.42 m` zipper shift in S4, `-1.15 m` curb pull-over in S5).

---

## Six Interactive Continuous-Game Driving Scenes & 60-Run Audit

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="GameCILQR 6 Interactive Driving Scenes Overview" width="900" />
</p>

| Scene | Environment | Ego Mode | Time (s) | Avg Speed (m/s) | Exact SAT MinGap (m) | Coll | Max YawRate (°/s) | Max LatAcc (m/s²) | Max Lateral Nudge (m) | C++17 Step (ms) | Final 2D Bayesian Belief `[P(L0), P(L1)]` |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **S1** | Unprotected Left Turn | CILQR-L1 | 13.3 | 6.04 | 3.23 | **0** | 19.8 | 1.74 | 0.26 | **0.079** | `Fixed(CILQR-L1)` |
| **S2** | Intersection Deadlock Resolution | AdaptGC | 14.7 | 6.89 | 4.99 | **0** | 20.2 | 1.83 | 0.27 | **0.102** | `V1:[0.07, 0.93]` |
| **S3** | Crossing 3-Car Mixed Platoon | AdaptGC | 19.6 | 5.68 | 4.17 | **0** | 20.6 | 1.88 | 0.27 | **0.098** | `V2:[0.04, 0.96]` |
| **S4** | Forced Highway Zipper Merge | AdaptGC | 11.5 | 11.91 | 1.70 | **0** | 6.0 | 1.36 | 0.08 | **0.084** | `V2:[0.17, 0.83]` |
| **S5** | Narrow-Road Parked-Truck Bypass | AdaptGC | 11.9 | 6.82 | 0.55 | **0** | 8.6 | 1.17 | **2.43** | **0.092** | `V1:[0.39, 0.61]` |
| **S6** | 4-Way Intersection + Construction | AdaptGC | 21.9 | 3.68 | 0.71 | **0** | 23.7 | 1.88 | **2.57** | **0.107** | `V1:[0.88,0.12] V2:[0.07,0.93] V3:[0.91,0.09]` |

> **60-Run Randomized Monte-Carlo Stress Test:** `60 / 60 (100.0%)` zero-collision completion (`MinGap >= 0.54 m`, Ego `MaxYr <= 23.7°/s`, `MaxAy <= 1.90 m/s²`, all NPCs `MaxYr <= 10.9°/s`, audited independently via exact 4-axis 2D OBB SAT).

---

## What Is Included in the Full Commercial Source Package

This public repository hosts the **technical manual, 12-defect root-cause audit, benchmark summary, and visual demos**. The complete buildable C++17 package (`GameCILQR_CPP17_6Scenes_EN_v1.0.zip`) includes:
- Pure C++17 STL source (`CMakeLists.txt`, `include/gamecilqr/`, `src/`) — compiles in `< 2 s` with zero external libraries
- Dual-mode workflow: `./run_live.sh 5` (Mode 1 live stream dark-HUD GUI) & `build_and_run.sh` / `replay_gamecilqr.py` (Mode 2 headless CSV recording, 60-run Monte-Carlo stress test, 1080p replay & MP4 export)
- Full English LaTeX Technical Manual + bundled `reference_telemetry/` & `VIDEO_SOURCE_MANIFEST.json`

👉 **[Get the Full Zero-Dependency C++17 Source Package on Gumroad — Launch Price `$39`](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17)**

---

## Related Autonomous Driving & Robotics Tools
- 🧭 **[3D Spatiotemporal DP + Exact AL-iLQR (3-Language Flagship)](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark)** — C++17 + Pure NumPy + 0-Toolbox MATLAB hierarchical planner (`<= 0.5 mm` stop line, `>200 Hz`, [Gumroad `$39`](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang))
- 🔍 **[PNC-Diag MCP (Open-Source ROS 2 / MCAP / DB3 Bag Diagnostics)](https://github.com/VictorLiu0725/pnc-diag-mcp)** — Offline First-Domino root-cause diagnosis for ROS 2 / Nav2 / Autoware ([Pro Edition `$39`](https://gumroadalbert.gumroad.com/l/pnc-diag-pro))
- 🛠️ **[Autonomy Debug Agent Skill (`$0+` Free / PWYW)](https://gumroadalbert.gumroad.com/l/autonomy-debug)** — 73-file evidence-gated ROS 2 / Nav2 / SLAM debugging skill for Claude Code, Codex, and Gemini

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站实机演示](https://www.bilibili.com/video/BV1L6ywzfEW7/) · [B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
