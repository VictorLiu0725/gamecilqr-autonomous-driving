# Technical Manual: GameCILQR Continuous Differential Game Planning (Adaptive 2D Bayesian K-Level × IBR AL-CILQR) & 12 Legacy Defect Fixes

> **Applies to:** `GameCILQR` C++17 Zero-Dependency 6-Scene Real-Time Edition (`04C_GameCILQR_CPP17_6Scenes`)
> **Architecture:** Interactive multi-agent autonomous driving trajectory optimization combining **2D Continuous Bayesian K-Level Belief Filtering**, **2-Round Synchronous Iterative Best Response (IBR)**, and **Augmented-Lagrangian Constrained iLQR (AL-CILQR)** on a 5-state Ackermann bicycle model.

---

## 1. From Discrete Games (K-Level MCTS) to Continuous Differential Games (GameCILQR)

Discrete game-theoretic planners (such as K-Level MCTS over coarse accelerate/brake/lane-keep actions) resolve high-level yield-vs-go topology well, but cannot express sub-meter **continuous 2D lateral nudging** or smooth continuous controls $(a(t), \dot{\delta}(t))$ required in narrow-road parked-truck bypasses, highway cooperative lateral merges, or post-turn construction-zone avoidance.

**GameCILQR** unifies hierarchical game reasoning and continuous nonlinear trajectory optimization inside a single 10 Hz closed loop:
1. **Fully Continuous 5-State Dynamics**: State $\mathbf{x} = [p_x, p_y, v, \psi, \delta]^\top$, control $\mathbf{u} = [a, \dot{\delta}]^\top$. Integrating steering angle $\delta$ as a state eliminates steering jumps and yaw-rate spikes.
2. **Online 2D Continuous Bayesian Belief Filtering**: Infers opponent policy level (`Level-0` stubborn vs. `Level-1` reactive) from **both speed divergence and 2D lateral position residuals $(\Delta p_x, \Delta p_y)$**—capturing subtle cooperative lateral nudges (e.g., `+0.42 m` left yield in S4 merge, `-1.15 m` curb pull-over in S5 narrow road).
3. **2-Round Synchronous Iterative Best Response (IBR)**: Every 10 Hz planning cycle, all interactive vehicles jointly solve continuous AL-CILQR trajectories (`Round 0`: Level-0 baseline → `Round 1`: Level-1 reactive best responses → `Round 2`: Ego optimizes against the posterior-weighted multimodal obstacle distribution $[P(L_0), P(L_1)]$).

---

## 2. Root-Cause Audit: 12 Critical Defects Fixed from Legacy Open-Source `GameCILQR`

Before engineering this standalone C++17 implementation, we audited legacy open-source GameCILQR codebases and eliminated **12 high-severity algorithmic and engineering bugs (`G-1` to `G-12`)**:

| ID | Category | Legacy Failure Mode | Root-Cause Fix in This Package |
| :--- | :--- | :--- | :--- |
| **G-1** | Broken Game Layer | Hardcoded `ego_level = 0`, collapsing K-Level reasoning into blind straight-line driving | Rebuilt as an **online 2D Bayesian K-Level + 2-Round IBR continuous game engine** tracking per-agent $[P(L_0), P(L_1)]$ |
| **G-2** | Fake Multi-Agent Interaction | Background vehicles updated every 5 steps (0.5 s) with constant-velocity teleporting | **Synchronous 10 Hz closed-loop AL-CILQR** for all vehicles under full RK4 Ackermann physics |
| **G-3** | Lateral Lock-Up | Over-penalized tracking weights (`w_pos *= 20, w_yaw *= 50`) reduced 2D CILQR to 1D longitudinal cruise | Balanced tracking weights (`w_pos=1.6, w_yaw=2.2, w_steer_rate=18.0`) + smooth $C^2$ raised-cosine lateral bypass guidance |
| **G-4** | Heavy Dependency Bloat | Coupled to 7 libraries (`Eigen3`, hardcoded `fmt`, `yaml-cpp`, `spdlog`, `OpenMP`, `Python3-dev`, `matplotlibcpp`) with `-w` hiding warnings | **Zero third-party C++ dependencies!** Hand-crafted `5×5/2×2` fixed analytical algebra compiles cleanly under `-Wall -Wextra -Wpedantic -O3` in `< 2 s` |
| **G-5** | Unreproducible Collisions | Unseeded `std::random_device`, mismatched vehicle sizes, center-distance collision check | Deterministic **31-bit Park–Miller Lehmer PRNG** + unified vehicle dimensions + **exact 4-axis 2D OBB SAT** edge-to-edge clearance audit |
| **G-6** | Limited Scenarios | Only 3 basic straight/left-turn cases without narrow-road lateral nudging | Expanded to **6 flagship continuous-game scenarios** (4 intersection/merge benchmarks + 2 narrow-road/construction 2D nudging scenes) |
| **G-7** | Dead Convergence Check | `double new_J = 0;` never updated, causing premature stops or wasted iterations | Tracks `old_J = J`, updates `J = tJ` upon line-search acceptance, checks relative tolerance `|old_J - J| < tol * max(1, old_J)` |
| **G-8** | Vanishing Barrier Gradients | Bounded Sigmoid barrier $q_1/(1+e^{-q_2 c})$ had $\partial b/\partial c \to 0$ under deep penetration and wrong Hessian | Replaced with **strictly convex Augmented Lagrangian penalty** $\Phi(c; \lambda, \rho)$ + outer dual ascent + guaranteed PSD Gauss–Newton Hessian |
| **G-9** | Heading $\pm\pi$ Wrap Spike | Subtracting yaw angles directly in `K*(new_x - x)` produced $2\pi$ spikes when crossing $\pm\pi$ | All yaw differences (stage cost, terminal cost, forward feedback $\delta \mathbf{x}_k$) wrapped via `NormalizeAngle` into $(-\pi, \pi]$ |
| **G-10** | Open-Path Teleportation | Applying closed-loop `fmod` wrap to open intersections teleported cars past the exit back to start | Implemented clamped-window tangent projection `FastCurvePath::ProjectS` bounded strictly to $[0, L_{\text{total}}]$ |
| **G-11** | Decoupled Euler Jacobians | RK4 rollout paired with 1st-order Euler linearization left $\partial (p_x, p_y)/\partial a = 0$ and $\partial\psi/\partial\dot\delta = 0$ | Derived **exact 2nd-order midpoint (RK2) coupled analytical Jacobians** coupling $(a, \dot{\delta})$ to $(p_x, p_y, \psi)$ in a single step |
| **G-12** | Reference Speed Mismatch & Log Races | Hardcoded `plan_v >= 10 m/s` in 2–5 m/s turns + unlocked `std::cout` inside OpenMP loops | Curvature-limited reference speed $\sqrt{a_{\text{lat,max}}/\kappa}$ + deterministic single-threaded clean telemetry output |

---

## 3. Core Mathematical Formulation

### 3.1 5-State Ackermann Dynamics & Coupled RK2 Midpoint Jacobians (`G-11`)

With state $\mathbf{x} = [p_x, p_y, v, \psi, \delta]^\top \in \mathbb{R}^5$, control $\mathbf{u} = [a, \dot{\delta}]^\top \in \mathbb{R}^2$, and wheelbase $L_w$ (`2.80 m` passenger car, `3.80 m` truck):

$$
\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u}) = \begin{bmatrix} v \cos\psi \\ v \sin\psi \\ a \\ \frac{v}{L_w}\tan\delta \\ \dot{\delta} \end{bmatrix}
$$

Forward rollouts use 4th-order Runge–Kutta (RK4) with physical bounds $v \ge 0,\; \psi \in (-\pi, \pi],\; |\delta| \le \delta_{\max}$. For the backward Riccati pass, let $J_x(\mathbf{x}) = \partial f/\partial\mathbf{x}$, $J_{cu} = \partial f/\partial\mathbf{u}$, and midpoint $\mathbf{x}_m = \mathbf{x}_k + \frac{\Delta t}{2} f(\mathbf{x}_k, \mathbf{u}_k)$:

$$
A_k = I_5 + \Delta t\, J_x(\mathbf{x}_m)\!\left(I_5 + \frac{\Delta t}{2} J_x(\mathbf{x}_k)\right), \qquad
B_k = \Delta t\, J_{cu} + \frac{\Delta t^2}{2} J_x(\mathbf{x}_m) J_{cu}
$$

This immediately populates the second-order couplings $\frac{1}{2}\Delta t^2 \cos\psi_m$, $\frac{1}{2}\Delta t^2 \sin\psi_m$, and $\frac{1}{2}\Delta t^2 \frac{v_m}{L_w}\sec^2\delta_m$ inside $B_k$, eliminating the 1-step control lag of Euler linearization.

### 3.2 Augmented-Lagrangian Constrained iLQR (`G-7` / `G-8` / `G-9`)

For every inequality constraint $c(\mathbf{x}, \mathbf{u}) \le 0$ (input bounds, speed/steering bounds, road corridor limits, and dual-disc obstacle safety ellipses), define the convex Augmented Lagrangian penalty:

$$
\Phi(c; \lambda, \rho) =
\begin{cases}
\lambda c + \frac{1}{2}\rho c^2, & \lambda + \rho c > 0 \\
-\frac{\lambda^2}{2\rho}, & \lambda + \rho c \le 0
\end{cases}
$$

Using the dual-disc ego footprint $\mathbf{c}_\pm = [p_x \pm \frac{L_w}{2}\cos\psi,\; p_y \pm \frac{L_w}{2}\sin\psi]^\top$ transformed into each obstacle's local frame with inflated semi-axes $(e_a, e_b)$:

$$
c_{\text{obs}} = 1 - \frac{l_x^2}{e_a^2} - \frac{l_y^2}{e_b^2} \le 0
$$

Active obstacle penalties are weighted by each opponent mode's posterior probability $w_o \in \{P(L_0), P(L_1)\}$, followed by outer dual ascent $\lambda \leftarrow \max(0, \lambda + \rho c(\mathbf{x}^*))$ and $\rho \leftarrow \min(\rho_{\max}, \gamma\rho)$.

### 3.3 Online 2D Continuous Bayesian Opponent Belief Filter

For each interactive opponent $j$, given one-step-ahead IBR predictions $\hat{\mathbf{z}}_{t|t-1}^{(j,k)} = (\hat{x}, \hat{y}, \hat{v})$ under Level-0 and Level-1 policies and actual observed state $(x_t, y_t, v_t)$:

$$
b_t^{(j)}(k) \propto \bigl(0.94\, b_{t-1}^{(j)}(k) + 0.03\bigr) \cdot \exp\!\left(
-\frac{(v_t - \hat{v}^{(k)})^2}{2\sigma_v^2}
-\frac{(x_t - \hat{x}^{(k)})^2 + (y_t - \hat{y}^{(k)})^2}{2\sigma_p^2}
\right)
$$

with $\sigma_v = 0.40\text{ m/s}$ and $\sigma_p = 0.08\text{ m}$, gated by observability thresholds ($|\Delta v| \ge 0.06\text{ m/s}$ or $\|\Delta\mathbf{p}\| \ge 0.015\text{ m}$) to prevent drift during non-conflicting cruise segments.

---

## 4. Six Benchmark Scenarios & 60-Run Stress-Test Audit

1. **S1 — Unprotected Left Turn (`AL-CILQR L1 vs Stubborn L0`):** Smooth continuous yield behind stubborn oncoming vehicle (`MinGap 3.23 m`, `0.079 ms/step`).
2. **S2 — Deadlock Resolution (`Adaptive GameCILQR vs Reactive L1`):** Identifies yielding opponent (`P(L1) = 93%`) and commits cleanly without deadlocking (`MinGap 4.99 m`, `0.102 ms/step`).
3. **S3 — Crossing 3-Car Oncoming Platoon (`4-Car Mixed L0/L1`):** Yields to stubborn lead `V1`, identifies cooperative `V2 (96% L1)`, threads the gap smoothly (`MinGap 4.17 m`, `0.098 ms/step`).
4. **S4 — Forced Highway Zipper Merge (`4-Car IBR`):** Main-lane `V2 (L1)` shifts `+0.42 m` left cooperatively; ego infers `P(L1) = 83%` and merges smoothly at `11.91 m/s` (`0.084 ms/step`).
5. **S5 — Narrow-Road Parked-Truck Bypass (`2D Lateral Nudging`):** Ego continuously nudges `2.43 m` across the centerline while oncoming `V1 (L1)` yields `-1.15 m` toward the curb (`Exact OBB 0.55 m`, `0.092 ms/step`).
6. **S6 — 4-Way Intersection + Exit Construction Bypass (`4-Car + Static Obstacle`):** Identifies all 3 opponents (`V1 88% L0, V2 93% L1, V3 91% L0`) and seamlessly executes a `2.57 m` continuous lateral bypass around the west-exit construction barrier (`Exact OBB 0.71 m`, `0.107 ms/step`).

**60-Run Randomized Monte-Carlo Verification:** `60 / 60 (100.0%)` completed with **0 collisions**, `MinGap >= 0.54 m`, Ego `MaxYr <= 23.7°/s`, `MaxAy <= 1.90 m/s²`, and all NPCs `MaxYr <= 10.9°/s`.
