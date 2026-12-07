# Anti-Cogging, Dynamic Speed-Ripple & Motor Diagnostic Analysis (Continuous Multi-Speed DFT-128 Method)

This document describes the physical principles, mathematical design, and firmware implementation of the harmonic-based anti-cogging, dynamic speed-dependent torque ripple compensation, and motor diagnostic system for the OpenFFBoard (TMC4671).

---

## 1. Motor Typology & Electromechanical Physics

Direct-drive motors used with OpenFFBoard span two orders of magnitude in rotor inertia ($J$) and over an order of magnitude in pole-pair count ($P$). Understanding these physical regimes is essential to tuning the calibration speed loop and harmonic compensation across all hardware:

| Physical Characteristic | **Heavy Industrial Servos**<br>*(e.g., MiGe 130ST-M10010 / M15015)* | **Small Direct-Drive / Gimbal / Outrunners**<br>*(e.g., K52G, Hoverboard, 60ST/80ST)* | **Hybrid Stepper Motors**<br>*(e.g., NEMA 23 / NEMA 34)* | **Low-Cogging / Skewed Servos**<br>*(e.g., Kollmorgen AKM, Tamagawa)* |
| :--- | :--- | :--- | :--- | :--- |
| **Rotor Inertia ($J$)** | **Very High** ($J_{tmc} \approx 250\text{–}1500$; M15015 measured at 400 by the former single-pulse method, likely over-estimated — see §11.2) | **Very Low** ($J_{tmc} \approx 15\text{–}120$) | **Low–Medium** ($J_{tmc} \approx 40\text{–}250$), near-zero viscous damping | **Medium–High** ($J_{tmc} \approx 200\text{–}800$) |
| **Pole Pairs ($P$) & Slots ($N_s$)** | $P = 4\text{–}5$, $N_s = 12\text{–}15$ | $P = 7\text{–}15$, $N_s = 12\text{–}36$ | **$P = 50$** (100 poles) | $P = 4\text{–}6$, skewed stator/rotor |
| **Dominant Harmonic Orders ($k$)** | Low spatial orders ($k = 12, 15, 24, 30, 36$) | Mid/High orders ($k = 14, 21, 24, 36, 42, 72$) | Very high orders ($k = 50, 100$) | Low detent cogging; load/speed ripple at $k = 6P, 12P$ |
| **Cogging Acceleration Ratio ($\frac{T_{cog}}{J}$)** | **Low** — Rotor mass naturally low-pass filters cogging pulses | **Critical ($10\times\text{–}50\times$ higher)** — Each slot tooth induces violent instantaneous acceleration ($\alpha = T_{cog}/J$) | **Critical & Resonant** — Magnetic tooth stiffness ($k \cdot A_k$) creates a mass-spring resonance | **Low** — Dominated by Back-EMF & eddy-current ripple at speed |
| **Coulomb Friction / Inertia Ratio ($\frac{T_C}{J}$)** | Low to moderate | **Very High** — Bearing/seal stiction dominates the light rotor | **High** + strong magnetic hysteresis | Moderate, linear viscous drag |

### Why Small Motors Require Active Velocity Damping ($K_v$) and Dry/Viscous Friction Separation
At the nominal slow calibration speed (**3.0 RPM** = 20 s/rev), a light rotor stores negligible kinetic energy. When approaching a magnetic tooth of stiffness $K_{cog} = k \cdot A_k$, the rotor decelerates rapidly toward $0\text{ RPM}$ and locks into **magnetic stick-slip**.
* A pure position PI controller ($K_d = 0$) driving a double-integrator plant $P_\theta(s) = \frac{1}{J s^2 + B s}$ yields a 3rd-order closed-loop characteristic polynomial $J s^3 + B s^2 + K_p s + K_i = 0$. By the **Routh–Hurwitz criterion**, stability requires $B \cdot K_p > J \cdot K_i$. On low-damping small motors ($B \to 0$), this condition is violated and the rotor oscillates violently.
* Furthermore, if Coulomb dry friction $T_C$ is not separated from viscous damping $B$, the over-estimated $B$ term subtracted in $K_p = 2\zeta\omega_n J - B$ drives $K_p$ negative (clamping it to the floor) on small motors where $T_C / J$ is large.
* **Solution**: Measure $J_{phys}$ with a **differential rolling torque pulse** in which $T_C$ and cogging work cancel. Then separate $T_C$ and $B_{phys}$ from **steady-state** torque at two speeds, with the tuned controller. Control the motor with a **Cascade Position + Active Velocity Damping ($K_p, K_v, K_i$) controller with conditional Anti-Windup**. See §2 Step 2 for the current sequence; the former "same-sector friction + net-torque pulse" method is analyzed in §11.2.

---

## 2. Process Overview

The system is encapsulated in the dedicated `TMC4671CoggingCalibrator` class (`TMC4671_cogging.h` / `TMC4671_cogging.cpp`) and uses a **Continuous Multi-Speed Discrete Fourier Transform (DFT)** integration. It eliminates lookup tables and large time-domain buffers, making it memory-safe for all supported microcontrollers (F407 and F411). The design follows a **"Thorough Calibration / Ultra-Fast Real-Time Execution"** philosophy: all heavy system identification, multi-speed regression, and phase-lead extraction occur offline during calibration so that real-time harmonic feedforward (`applyTorqueWithAnticogging()`, executed at **4 kHz** inside `TMC_ExternalEncoderUpdateThread` when an external encoder is active, or directly in `TMC4671::turn()` as fallback) runs deterministically with minimal CPU cost *(fix `ac4c2f9a`)*.

1.  **Step 1 — True Physical Encoder Identification & Dynamic Decimation**:
    *   Audits the **true physical encoder resolution** (`abnconf.cpr` for internal ABN, ADC-interpolated `clip(aencconf.cpr, 1, 16) * 4096` for SinCos/UVW, or `drvEncoder->getCpr()` for external encoders) rather than the TMC4671's internal 16-bit `0x10000` (65536) scaling register.
    *   Calculates `enc_decimation_ratio` mathematically to guarantee **$\ge 4$ physical encoder ticks per PID/acceleration evaluation** at `calib_rpm` (default **3.0 RPM** = 20 s/rev):
        $$\text{enc\_decimation\_ratio} = \text{clip}\left(\left\lceil \frac{4 \cdot f_{timer}}{\text{CPR}_{phys} \cdot (\text{calib\_rpm}/60)} \right\rceil,\ 1,\ 16\right)$$
    *   For low-resolution encoders (`< 16384 CPR`), `calib_rpm` is automatically raised (6–10 RPM) so the decimated control loop stays $\ge 250\text{ Hz}$.
    *   Applies a smooth discrete phase-margin stiffness penalty: $\text{resolution\_penalty} = \text{clip}(1 / \sqrt{\text{enc\_decimation\_ratio}},\ 0.25,\ 1.0)$.

2.  **Step 2 — Physical System Identification (SysID) & Cascade Controller Tuning**:
    *   **Step 2.1 — Fine Static Friction (Breakout)** *(fix `181ede54`)*: Ramps torque from `clip(0.01 * bangInitPower, 30, 60)` (fallback `50`) in fine `+25 count` increments below 250 (`+50` below 500, `+100` above) so low-friction direct-drive motors do not immediately break loose at the first step.
    *   *Sequence (since `fa9ef25` / `98194ea`, §11.7 actions 1–2)*: provisional $J$ (2.2) → provisional cascade tuning → steady-state friction (2.3) → $J$ refinement with the measured $B$ → final cascade tuning (2.4). The step numbers below follow the code logs. Before these commits, Step 2.2 was friction and Step 2.3 was inertia; §11.2 analyzes that former method.
    *   **Step 2.2 — Provisional Differential Inertia ($J_{phys}$, rolling start)** *(`fa9ef25`, action 1; reworked by `ca1b3f0`, §11.9 R5)*: for each direction, two torque pulses $T_1 < T_2$ start from the same angle `base_angle`. Before each pulse, a P + velocity-damping loop brings the rotor to 10 RPM and waits until the measured speed stays within ±10 % for 50 ms (800 ms timeout). Each pulse is held over the same angular window $\Delta\theta = 0.12$ rev. Entry and exit speeds are both measured with a least-squares position slope over the last 2 ms (no filter lag), and $J$ follows from the generalized energy balance:
        $$J = \frac{2\,(T_2 - T_1)\,\Delta\theta - B\,(W_{v,2} - W_{v,1})}{(\omega_{2,out}^2 - \omega_{2,in}^2) - (\omega_{1,out}^2 - \omega_{1,in}^2)}$$
        $T_C$ and the cogging work cancel in the difference. Provisional friction prior: $T_C \leftarrow 0.7 \cdot T_{breakout}$, $B \leftarrow 0$ (the $B$ term is applied in the refinement after Step 2.3). A pulse is aborted above $\omega_{max} = 300$ RPM; if $T_2$ aborts, it is retried once at $0.7\,T_2$ (keeping $T_2 - T_1 \ge 300$). After each pulse, a velocity loop actively brakes the rotor (torque ≤ `0.6 * max_test_torque`) until $|\omega| <$ 10 RPM.
        *   *First hardware run (§11.10)*: no abort and no retry, $J$ = 294 (scaled) against 399.8 with the former single-pulse method. The viscous term reached 46 % of the net pulse torque (§11.10 F4).
    *   **Step 2.3 — Steady-State Friction Separation ($T_C$ vs $B_{phys}$)** *(`98194ea`, action 2; FWD + BWD since `ca1b3f0`, §11.9 R9)*: with the provisionally tuned cascade (feedforward $T_C$ prior), the mean torque is measured at **15 RPM** and **45 RPM**, each **forward then backward** (net zero drift), after **1.0 s settling**, over an integer number of pole-pair periods (≈ 0.25 rev, clipped to $[0.15, 0.50]$ rev). FWD and BWD torques are averaged per speed, and the FWD/BWD asymmetry is logged (`asym`):
        $$B_{phys} = \text{clip}\left(\frac{\bar{T}_{45} - \bar{T}_{15}}{\omega_{45} - \omega_{15}},\ 0,\ 1000\right), \qquad T_C = \bar{T}_{15} - B_{phys} \cdot \omega_{15}$$
        $J$ is then refined by subtracting the viscous work $B\,(W_{v,2} - W_{v,1})$ saved during the pulses. A warning is logged if $B\omega_{exit} > 10\,\%$ of the net pulse torque.
    *   **Step 2.4 — Cascade Pole Placement ($K_p, K_v, K_i$) & Conditional Anti-Windup** *(fix `181ede54`, `56ff32fb`; applied twice since `98194ea`: once with the provisional $J$, $B = 0$, then with the refined $J$ and $B$)*:
        Using homogeneous turn units ($J_{turns} = 2\pi J_{phys}$, $B_{turns} = 2\pi B_{phys}$) and inertia-scaled bandwidth $f_{bw} = \text{clip}(16.5 - 0.0047 \cdot J,\ 6.0,\ 15.0)\text{ Hz}$ ($\omega_n = 2\pi f_{bw}$):
        *   $K_{p,\max} = \min(1.5 \times 10^6,\; 0.25 \cdot J_{turns} / \Delta t_{dec}^2)$, $K_{i,\max} = \min(5.0 \times 10^5,\; 2.5 \cdot K_{p,\max})$ *(fix `56ff32fb`; note the $2.5 \cdot K_{p,\max}$ term is dimensionally inhomogeneous and practically never active, so the effective ceiling is the fixed $5 \times 10^5$ — see §11.3)*
        *   $K_p = \text{clip}(1.6 \cdot \omega_n^2 \cdot J_{turns} \cdot \text{pen},\ 250,\ \max(250, K_{p,\max}))$ *(discrete-stability bounded; avoids artificial 250k saturation on high-inertia servos)*
        *   $K_v = \text{clip}((2.2 \cdot \omega_n \cdot J_{turns} - B_{turns}) \cdot \text{pen},\ 0,\ 0.35 \cdot J_{turns} / \Delta t_{dec})$ *(active velocity damping, capped at the discrete Nyquist stability limit with EMA-filtered velocity at $3 f_{bw}$)*
        *   $K_i = \text{clip}(0.15 \cdot \omega_n^3 \cdot J_{turns} \cdot \text{pen}^2,\ 10,\ \max(10, K_{i,\max}))$ *(fix `56ff32fb`, previously $0.35$; continuous integral gain multiplied by $\Delta t_{dec}$, invariant to timer rate or decimation, with conditional anti-windup clamping)*
        *   The closed-loop polynomial $s^3 + 2.2\omega_n s^2 + 1.6\omega_n^2 s + 0.15\omega_n^3$ has a slow real pole at $\approx 0.11\,\omega_n$ and a complex pair at $\approx (1.05 \pm 0.53j)\,\omega_n$: the integrator is intentionally slow, so large absolute $K_i$ values are a unit artifact (counts per turn), not an aggressive integral action (see §11.3).
    *   **Manual PID Override**: If either `coggingSpeedP` or `coggingSpeedI` is non-zero, SysID is bypassed and manual gains are injected.
    *   **Step 2.5 — Stability Validation Rotation**: A 2.5s tracking check at `calib_rpm` clocked at the unified `TIM_TMC_ARR` frequency. Aborts cleanly if tracking error exceeds `5.0°`.

3.  **Step 3 — Tier 0 Static Cogging DFT (`calib_rpm`, Default 3.0 RPM = 20s/rev)**:
    *   Clocked strictly at `TIM_TMC_ARR` (4kHz / 250µs or 5kHz / 200µs). Integrates exactly 1.0 revolution Forward and 1.0 revolution Backward after `COGGING_WARMUP_MS`.
    *   **24-Bit FPU Trigonometric Seed (`sinf` / `cosf`)** *(fix `f7709946`)*: Replaces the 512-entry CMSIS LUT (`arm_sin_cos_f32`) with exact IEEE-754 single-precision `sinf(angle_rad)` / `cosf(angle_rad)` for the fundamental harmonic seed before angle-addition recurrence, preserving full 21/22-bit encoder precision (BiSS-C, MT6835, >16-bit ABN) up to H127 without accumulated LUT interpolation drift.
    *   **Consistent Forward Velocity Sign** *(fix `ecfe72e9`)*: Computes wrapped displacement as `getWrappedError(actual_pos_f, prev_actual_pos_f)` (`actual - prev`), ensuring stabilizing active velocity damping ($K_v$) and accurate physical sign for causal inertia subtraction in both Tier 0 and multi-speed passes.
    *   **Separate FWD/BWD Accumulators, Complex Averaging** *(`24e486e`, action 10)*: FWD (`iq_fwd_cos/sin`) and BWD (`iq_acc_cos/sin`) are accumulated separately, each normalized by its own sample count, then averaged as **complex vectors**: $\vec{A}_{k,0} = \frac{1}{2}(\vec{V}_{k,FWD} + \vec{V}_{k,BWD})$. This cancels direction-dependent position friction. The resulting $\cos(k\omega\tau)$ attenuation from residual lag is negligible at Tier 0. Before `24e486e`, magnitudes and unit vectors were averaged separately (§11.6).
    *   **Stale encoder-sample diagnostic** *(`24e486e`)*: the Tier 0 log reports `StaleEnc:%`, the share of decimated steps with zero displacement while moving (§11.1.3).
    *   **Window on measured angle** *(`ca1b3f0`, §11.9 R9)*: Tier 0 stops on 1.0 rev of **measured** angle, like the tiers and scale passes (action 7). Before `ca1b3f0` it stopped on commanded angle.
    *   **Causal Real-Time Inertia Subtraction (Why FWD+BWD Addition Cannot Cancel Inertia)**:
        *   By the chain rule, angular acceleration as a function of spatial angle $\theta$ is $\alpha(\theta) = \frac{d\omega}{dt} = \omega \frac{d\omega}{d\theta} = \frac{1}{2}\frac{d(\omega^2)}{d\theta}$.
        *   Because $\alpha(\theta)$ depends on $\omega^2$, it is an **even function of velocity**: it has the **exact same spatial sign in both Forward and Backward passes** (unlike friction, which is odd and cancels in FWD+BWD). Thus, adding FWD and BWD *doubles* inertial artifacts instead of canceling them.
        *   Subtracting $J_{phys} \cdot \alpha$ in real time reconstructs 100% of the pure magnetic torque $-T_{cog}(\theta) = I_{q,cmd} - J_{phys}\alpha - T_{friction}$, even for high-order harmonics beyond the speed controller's bandwidth (and up to 95% of the ripple signal during high-speed passes!). **This holds only if $J_{phys}$ and the sample alignment are exact**: with a relative inertia error $\varepsilon$, the estimate becomes $T_{cog}\,(1 + \varepsilon\,S(j2\pi k\omega))$, where $S$ is the loop sensitivity — negligible at Tier 0 but dominant above the loop bandwidth (see §11.1).
        *   **ZOH Alignment & Unfiltered DFT (`iq_mag_raw`)** *(fix `1f0d0048`, refined by `afc0c93`, action 4)*: for a zero-order-hold double integrator, the second difference $p[n] - 2p[n-1] + p[n-2]$ responds to $\frac{1}{2}(u[n-1] + u[n-2])$ (§11.1.2). The magnetic torque is therefore computed as `iq_mag_raw = 0.5f * (prev_iq_cmd + prev2_iq_cmd) - iq_inertia`, and accumulated **unfiltered** into the DFT. Before `afc0c93` it used `prev_iq_cmd - iq_inertia`, which is half a sample early. The encoder read latency is **not** compensated yet (part of action 4 remains open, see §11.9 R4). The previous 150–180 Hz DFT EMA filters (`iq_ema_alpha`, `tier_ema_alpha`, `scale_ema_alpha`) were removed: the DFT already rejects out-of-band noise, whereas an EMA introduced severe attenuation (−5.3 % on H36 and −30 % on H108 at 90 RPM) and ~0.85 ms of artificial phase lag. Only `sysid.ctrl.vel_alpha` is retained, inside the cascade velocity loop.
    *   **Adaptive Harmonic Selection**: Selects the top 20 peaks for orders $k \ge k_{min}$ where $k_{min} = \text{clip}(\text{pole\_pairs},\ 4,\ 11)$, ignoring H1/H2 (eccentricity, and wheel imbalance if calibrated with a wheel mounted) while supporting low-pole-count motors. *Review of this bound and of the `main_h` choice: §11.11.3 (C6–C9).*

4.  **Step 4.2 — Multi-Speed Ripple Profiling (Tiers 1, 2, 3: 12, 30 and 90 RPM)** *(fix `a5b07116`, redesigned by `38bd9ea`, `2700fd7`, `9b78d8d`, `ef3ae55`)*:
    *   **Physics of Speed-Dependent Torque Ripple (0..300 RPM)**:
        *   Non-sinusoidal Back-EMF harmonics ($5, 7, 11, 13$ electrical $\rightarrow$ $6P, 12P$ mechanical) and stator tooth eddy currents generate torque ripple that grows with speed $\omega$ as $k \cdot \omega$ exceeds the TMC4671 internal current PI bandwidth, then **plateaus toward an inductive asymptote** at high speed ($100\text{–}300\text{ RPM}$) where winding reactance $j k \omega L$ limits current ripple ($\Delta I_q \sim \frac{\Delta E_k}{k\omega L} \to \text{const}$).
        *   Measuring only two close speeds (e.g., 3 and 18 RPM) and linearly extrapolating to 300 RPM would amplify noise by $\sim 20\times$ and diverge past the inductive plateau.
    *   **Three Speed Tiers (Zero Net Unwinding)**:
        *   Performs a FWD + BWD pass at each tier (net zero displacement): **12 RPM**, **30 RPM** and **90 RPM**. Each direction integrates exactly **1.0 rev of measured angle** after a 600–700 ms warm-up *(`38bd9ea`, action 7)*. Before `38bd9ea`, the windows were 1 / 2 / 2 rev, and before `9b78d8d` the top tier was $\text{clip}(24000 / k_{max},\ 36,\ 60)$ RPM.
        *   **Torque headroom** *(`9b78d8d`, action 6; completed by `ca1b3f0`, §11.9 R7)*: with `static_demand` $= T_C + \sum A_k$ and budget $0.85 \cdot$ `max_test_torque`, Tier 3 is skipped if `static_demand` ≥ budget. Otherwise its speed is capped so that `static_demand` $+ B\omega$ stays within the budget, and it is skipped if that cap falls below 36 RPM.
        *   **Per-harmonic frequency gate** *(`9b78d8d`, action 6; corrected by `ca1b3f0`, §11.9 R3)*: harmonic $k$ is used at a tier only if $k\omega \le f_{gate}$, with $f_{gate} = \min(0.2 \cdot f_{base}/\text{decimation\_ratio},\ f_{rolloff,start})$, where $f_{rolloff,start}$ is 600 Hz with the 4 kHz external-encoder path and 200 Hz with the 1 kHz internal path. The number of excluded harmonics is logged per tier (`gated`).
        *   **Closed-Loop Residual DFT** *(fix `a5b07116`)*: the Tier 0 harmonic table is applied as feedforward (scale 1.0, no phase lead) during each pass, now evaluated at every base tick *(`f326907`, action 5)*. The DFT therefore measures only the residual, which reduces the inertia-estimation error from $\varepsilon S \cdot T_{cog}$ to $\varepsilon S \cdot (T_{cog} - T_{comp})$ (see §11.1).
        *   **Separate $u$ and $\alpha$ DFTs, unbiased real $\hat{J}$** *(`2700fd7`, action 3; reworked by `ca1b3f0`, §11.9 R1, R2, R4)*: per tier, direction and harmonic, the DFTs of the ZOH-aligned command $\vec{U}$ and of the acceleration $\vec{A}$ are stored separately in the heap-allocated `CoggingTierBuffers`. For each direction and harmonic, $\vec{U}$ and $\vec{A}$ are mean-centered across the valid tiers, which removes the speed-invariant residual. The least-squares fit on the centered vectors gives a real $\hat{J}$. If $\hat{J} \in [0.3, 1.5] \times J_{phys}$, it is used as $J_{eff}$ for the tier reconstruction $\vec{A}_{i,0} + \vec{U} - J_{eff}\vec{A}$, and a 1-D scan (0–500 µs in 25 µs steps) identifies a scalar latency $\Delta$. Otherwise $J_{eff} = J_{phys}$ and the rejection is logged. `J_phys` is never overwritten.
            *   *First hardware run (§11.10)*: the fit was rejected with ratio 0.05. Two defects were found: the tier marked `[IGNORED]` still enters the fit (F1), and the fit has no noise-floor check (F2).
        *   **Speed model (diagnostic only)** *(`ef3ae55`, action 9; `speed_delta` forced to 0 since `f326907`, action 5)*: the bounded RL/PI asymptotic model is $S(\omega) = \frac{|\omega|}{|\omega| + \omega_c}$ ($\omega_c = 0.6\text{ turns/s} = 36\text{ RPM}$), regressed on $(S_m - S_0)$, where $S_0$ is the Tier 0 speed factor:
            $$\Delta A_{i,\max} = \frac{\sum_{m} (S_m - S_0) \cdot (A_i(\omega_m) - A_{i,0})}{\sum_{m} (S_m - S_0)^2}$$
            The result is only logged (`diag_fit`); `speed_delta` stays at 0 in the table. Since `ca1b3f0`, each harmonic uses its own gated denominator `reg_den[i]` (§11.9 R9). If `speed_delta` is ever enabled, the static amplitude must be re-based to $A_0' = A_0 - \delta S_0$ so that the real-time formula $A_0' + \delta S(\omega)$ matches the fit (§11.9 R6). Before `ef3ae55` the regression went through the origin on $S_m$ and was written into `speed_delta`.
        *   **Outlier rejection & bounds** *(fix `a5b07116`)*: a tier whose main-harmonic amplitude exceeds $1.8 \times A_{main,0}$ is excluded from the speed regression and the phase-lead extraction (`[IGNORED]` in the log), and $\Delta A_{i,\max}$ is clipped to $[-0.3\,A_{i,0},\ +0.5\,A_{i,0}]$. These are mitigations, not a model fix (see §11.4). *Defect found on hardware (§11.10 F1)*: the outlier test runs after the $\hat{J}$ fit, so an `[IGNORED]` tier still enters the fit and the latency scan.
        *   `speed_delta` is stored as `int16_t` in the existing 2-byte tail padding of `struct Harmonic`, so `sizeof(Harmonic) == 12` and `COGGING_TABLE_SIZE == 240` are unchanged.
        *   **Phase-lead latency** $\tau_{lead}$ (`cogging_phase_lead_time`, clamped to **`[0.1 ms, 1.5 ms]`**, hardcoded `+0.5 ms` 1 kHz ZOH offset removed, *fix `53cd9159`*) is extracted from the **signed** FWD/BWD half phase difference on the main harmonic at Tiers 2 and 3 (`fabsf` removed, only positive values accepted, *`f326907`*). Only harmonics that pass the frequency gate are used. The value is kept in RAM and defaults to `0.8 ms` on reboot, while `speed_delta` is persisted in Flash. In real time each harmonic's lead is additionally capped to $\pm 1.0$ rad *(fix `29540001`)*. *Remaining bias: §11.5. On the first hardware run, Tier 3 was ignored, so $\tau_{lead}$ came from Tier 2 alone (§11.10 F3).*

5.  **Step 4.5 — Scale Calibration (2-Point Linear Fit at `TIM_TMC_ARR`) & Flash Persistence** *(`3da0a51`, action 8)*:
    *   The residual on the main harmonic is linear in `cogging_scale`, so it is measured at only two points, **scale = 0.0** and **scale = 1.0**. Each measurement is 1.0 rev FWD + 1.0 rev BWD of measured angle at $\max(\text{calib\_rpm}, 12)$ RPM, with a 600 ms warm-up and a cascade reset per pass. The result is $\text{scale} = \text{clip}\bigl(-R(0) / (R(1) - R(0)),\ 0,\ 1.5\bigr)$, with a fallback of 1.0 if the slope is below 1 count. Residuals are $2/N$-normalized (harmonic-amplitude units).
    *   Harmonic synthesis and the residual projection use **`getFilteredPosition()`** *(fix `f7709946`)*, which matches the phase origin of the Tier 0 DFT and of the real-time feedforward. The residual is projected on the ZOH-aligned, inertia-subtracted torque `iq_mag_raw` *(`afc0c93`)*, and the feedforward is evaluated at every base tick *(`f326907`)*.
    *   *History*: before `3da0a51`, an 8-iteration secant + gradient search ran on ≈ 0.3 rev, in a single direction, with $1/N$ normalization and absolute-best selection (noise-floor issue, §11.6).
    *   *Note*: since `ca1b3f0`, the inertia subtraction here uses the SysID `J_phys`; $\hat{J}$ from Step 4.2 no longer overwrites it (§11.9 R2).
    *   *First hardware run (§11.10)*: residual 15.83 at scale 0.0 and 0.05 at scale 1.0, giving a scale of 1.0029.
    *   **Post-Scale Flash Persistence** *(fix `40f7c076`)*: `tmc.saveCoggingTable()` is executed **after** `calibrateScale()` completes and writes the 20-harmonic table (`Flash_WriteCoggingTable`) **plus** `flashAddrs.coggingEnable` and `flashAddrs.coggingScale`, ensuring the optimal calibrated scale and enabled state survive reboots.

6.  **Step 5 — Post-Acquisition Homing & Direct Safe Exit**:
    *   Uses the full tuned cascade controller at `TIM_TMC_ARR` to unwind back to `0.0` with a trapezoidal profile *(`ca1b3f0`, §11.9 R8)*: $v_{ref} = \text{sign}(-pos)\cdot\min(v_{max}, \sqrt{2 a_{max} |pos|})$ with $v_{max}$ = **24 RPM** (30 RPM when `calib_rpm` ≥ 10; formula `clip(max(3 * calib_rpm, 24), 20, 30)`, *`24e486e`*, action 10) and $a_{max} = 1\text{ rev/s}^2$. The loop exits once $|pos| < 0.005$ rev and $|\omega| < 0.02$ rev/s have held for 100 ms, followed by a 200 ms position hold before torque is released. A dynamic timeout applies (*fix `e3ae51b4`*, margin raised to 6 s). *First hardware run: centered from −0.180 rev without timeout.*
    *   Transitions **directly** to `Running`, `Shutdown`, or `waitPower` (via `enterWaitPower()`) without re-running `EncoderInit` (unless `!encoderAligned`) and without injecting a spurious `setTargetVelocity(0)` step, preserving the calibrated magnetic phase origin *(fix `f7709946`)*.

---

## 3. Technical Specifications

### Memory Efficiency (Zero-Buffer Goal)
*   **DFT Accumulators**: Separate FWD/BWD 128-float pairs (`iq_acc_cos/sin`, `iq_fwd_cos/sin`, plus optional `id_acc_cos/sin`), plus heap-allocated `CoggingTierBuffers` (`3 × 2 × 20 × 4` floats = 1,920 B, moved off the stack by §11.9 R1).
*   **Peak Heap RAM**: ~5 KB on the FreeRTOS heap during calibration (DFT + tier buffers), freed unconditionally in `cleanup:`.
*   **TMC Thread Stack Usage**: **not yet re-measured after R1**. The last measurement (before `2700fd7`) was 1,016 bytes worst-case static call chain (`Run()` → `handleStateCoggingCalibration()` → `TMC4671CoggingCalibrator::run()` [352 B] → `profileMultiSpeedRipple()` [640 B], via `-fstack-usage`). R1 moved the 1,920 B tier DFT arrays to `CoggingTierBuffers` on the FreeRTOS heap, keeping only per-pass accumulators (~0.5 KB) on the stack. Must still be re-measured with `-fstack-usage` once compiled with the ARM toolchain.
*   **4 kHz Feedforward Thread Stack (`TMCENC`)** *(fix `ac4c2f9a`)*: Increased from `80` words (320 B) to **`320` words (1,280 B)** at priority `33` to safely accommodate Cortex-M4F FPU context saves, 20-harmonic trigonometric synthesis, and asynchronous SPI dispatch.
*   **Permanent Flash / RAM**: Exactly **240 bytes** (`20 * 12 bytes`, `static_assert(sizeof(Harmonic) == 12)`). Legacy flash tables are automatically sanitized in `restoreFlash()` against NaN/Inf and out-of-range padding bytes.
*   **Compatibility**: Targets **F407VG**, **F407VG_DISCO**, and **F411RE**. `ca1b3f0` has run on hardware (reference servo, §11.10), so it builds for the target used on that rig. Other targets have not been built.

### Internal Tuning Constants
*   `COGGING_CALIB_LUT_RESOLUTION` (2880): Legacy protocol compatibility.
*   `COGGING_CALIB_TIME_PER_REV_S` (20): Tier 0 revolution duration (**20s = 3.0 RPM**).
*   `COGGING_CALIB_DFT_HARMONICS` (128): Analyzed harmonic spectrum.
*   `COGGING_RIPPLE_CORNER_VEL` (0.6f): Corner speed ($0.6\text{ turns/s} = 36\text{ RPM}$) for the bounded RL/PI asymptotic ripple model.
*   `VAL_TOTAL_DURATION_MS` (2500ms): Duration of the stability validation check.
*   `COGGING_WARMUP_MS` (1500ms): Stabilization window ignored before Tier 0 DFT integration.

---

## 4. Calibration Phase Summary (Steps & Timings)

| Phase | Sub-Step | Duration | Control Strategy | Goal |
| :--- | :--- | :--- | :--- | :--- |
| **1. Encoder ID** | True CPR Audit | Instant | Mathematical Decimation ($\ge 4\text{ ticks/step}$) | Determine physical CPR (`abnconf.cpr`, SinCos interp, or ext) and `enc_decimation_ratio` |
| **2. SysID** | 2.1 Breakout | Variable | Fine torque ramp (`30..60` start, `+25` / `+50` / `+100`) | Measure static friction threshold without premature breakaway |
| | 2.2 Provisional Inertia | ~4–6 s (estimate) | 2 directions × 2 rolling pulses ($T_1 < T_2$, same angle, $\Delta\theta = 0.12$ rev), P+velocity rolling start (±10% for 50 ms), 2 ms LS slope entry/exit, $\omega_{max}=300$ RPM guard + active braking | Provisional $J_{phys}$ without $T_C$ / cogging bias (generalized energy balance) |
| | 2.3 Steady-State Friction | ~8–10 s (estimate) | Provisional cascade, 15 RPM & 45 RPM, FWD + BWD (net zero drift), 1 s settling + ≈ 0.25 rev each | Separate Coulomb $T_C$ from Viscous $B_{phys}$, log FWD/BWD asymmetry, refine $J$ |
| | 2.4 Cascade Tuning | Instant | Pole Placement ($K_p, K_v, K_i$) + Discrete Caps + Anti-Windup (run after 2.2 and after 2.3) | Guarantee stability on both heavy servos and light small motors |
| | 2.5 Validation | 2500ms | Cascade Control @ `TIM_TMC_ARR` | Verify tracking error $\le 5.0^\circ$ |
| **3. Tier 0 DFT** | Static Cogging | ~42s | FWD + BWD (1.0 rev each on measured angle) @ 3.0 RPM | Capture 128-harmonic static cogging with complex FWD/BWD averaging & ZOH-aligned unfiltered inertia subtraction (`iq_mag_raw`) |
| **4.2 Ripple Profile** | Tiers 1, 2, 3 | ~20s (estimate) | FWD + BWD (1 rev each) @ 12, 30, 90 RPM (Tier 3 skipped if no torque headroom), Tier 0 feedforward active | Unbiased mean-centered real $\hat{J}$ + 1-D latency scan $\Delta$ (diagnostic, does not overwrite `J_phys`), decimated frequency gate, diagnostic speed fit (`speed_delta` = 0), `cogging_phase_lead_time` (`0.1..1.5 ms`) |
| **4.5 Scaling & Save** | 2-Point Linear Fit | ~25s at 12 RPM (estimate) | 2 scale points × (1 rev FWD + 1 rev BWD) | Set `cogging_scale`, then persist table + `coggingEnable` + `coggingScale` to Flash |
| **5. Return** | Centering & Exit | ≈ 5 s per 2 rev + 6 s timeout margin | Trapezoidal profile ($v_{max}$ 20–30 RPM, $a_{max}=1\text{ rev/s}^2$), settled exit ($|pos|<0.005$ rev & $|\omega|<0.02$ rev/s for 100 ms + 200 ms hold) $\rightarrow$ Direct `Running`/`Shutdown` | Unwind smoothly to center without overshoot and resume without re-running `EncoderInit` |

*Durations marked "estimate" are derived from the code (speeds, windows, warm-ups and pauses), not measured. The first hardware run of `ca1b3f0` (§11.10) completed every phase, but its log has no timestamps.*

---

## 5. Diagnostics & Engineering Points

### Point 1: Electrical Diagnostic (`COGGING_CALIB_ENABLE_ID_DIAG`)
*   Analyzes the **Id axis** (Flux). Significant energy in **H3** or **H6** signals phase imbalance or partial winding short.

### Point 2: Mechanical Diagnostic (Eccentricity)
*   Analyzes **H1** magnitude on the Iq axis. High H1 indicates rotor eccentricity, bent shaft, or encoder misalignment.

### Point 3: Adaptive Harmonic Anti-Cogging
*   Scans all 128 harmonics and selects the **Top 20 peaks** with order $k \ge \text{clip}(\text{pole\_pairs}, 4, 11)$, rejecting low-order eccentricity (and wheel imbalance, if a wheel is mounted) while capturing fundamental cogging even on low-pole-pair motors.

---

## 6. Real-Time Compensation Architecture (`TMC4671::turn()` & 4 kHz `TMCENC` Thread)

### Decoupled 4 kHz Execution & Single-Thread SPI Serialization *(fix `ac4c2f9a`)*
When an external encoder is active (`isExtEncTorqueLoopActive()`), real-time anticogging synthesis is decoupled from the 1 kHz `Axis::updateDriveTorque()` loop and executed at **4 kHz** inside `TMC_ExternalEncoderUpdateThread` (`TMCENC`, FreeRTOS priority `33`, `320`-word stack, woken by `TIM_TMC`):
* **`TMC4671::turn(int16_t power)`**: Performs zero SPI traffic and zero trigonometric math when the 4 kHz loop is active; it atomically stores the latest game torque command in lock-free `std::atomic<int16_t> baseTorqueCmd` (forcing `0` immediately on E-stop or unready states). For internal encoders where `extEncUpdater` is inactive, `turn()` falls back directly to `applyTorqueWithAnticogging(power, false)` at the 1 kHz Axis rate.
* **Pipelined SPI + FPU Execution**: On each `TIM_TMC` notification, `TMCENC` verifies E-stop priority, dispatches `PHI_E_EXT` (`0x1C`) via `writeRegAsync()`, evaluates the 20-harmonic feedforward (`applyTorqueWithAnticogging(cmd, true)`) in parallel with the asynchronous SPI transfer (interrupt-driven by default; DMA only if `TMC4671_ALLOW_DMA` is defined, which no target does), and sends the combined flux/torque setpoint (`0x64`) via `setFluxTorque()` — keeping all real-time SPI writes serialized on a single high-priority thread with zero computation or SPI in the ISR.
* **E-Stop & Zero-Torque Priority**: `baseTorqueCmd` is immediately zeroed in `emergencyStop(false)` (ISR-safe), `disablePowerStage()`, `turn()`, and `TMC_ExternalEncoderUpdateThread::Run()`; `applyTorqueWithAnticogging()` and `setFluxTorque()` enforce `isEmergencyActive()` and `clampTorqueFlux()` at every step.

### Real-Time Compensation Formula (`applyTorqueWithAnticogging()`)
Implemented for ultra-fast deterministic execution (zero extra SPI reads, zero dynamic allocation, phase-lead and speed factor hoisted outside the 20-harmonic loop):

1. **Instantaneous Speed Estimation**: Filtered wrapped difference of `pos_f` over `dt_us = micros() - last_turn_us` (guarded by `50 < dt_us < 50000`), using rate-adapted velocity EMA `vel_alpha = 0.075` at 4 kHz (`0.25` at 1 kHz fallback, preserving ~48–50 Hz velocity cutoff).
2. **Bounded RL/PI Asymptotic Speed Factor** *(computed once outside loop)*:
   $$S(\omega) = \frac{|\omega|}{|\omega| + \omega_c} \in [0, 1]$$
3. **Predictive Phase-Lead** *(per-order factor computed once outside loop, with $\tau_{lead}$ clamped to `[0.0, 1.5 ms]` and each harmonic's lead capped to $\pm 1.0$ rad, fix `29540001`)*:
   $$\Delta\phi_k = \text{clip}\left(2\pi k \omega \tau_{lead},\ -1,\ +1\right)$$
4. **Fourier Synthesis with Rate-Adapted ZOH Anti-Aliasing Roll-off (`600–1000 Hz` @ 4 kHz / `200–350 Hz` @ 1 kHz fallback)**:
   $$T_{comp}(\theta, \omega) = \sum_{n=1}^{20} G_{ZOH}(Order_n, \omega) \cdot \text{clip}\left(A_n + \Delta A_{n,\max} \cdot S(\omega),\ 0,\; 3 A_n\right) \cdot \sin\left(2\pi \cdot Order_n \cdot \theta + \Delta\phi_{Order_n} + \Phi_n\right)$$
   $$T_{final} = T_{game\_dir} + \text{clip}\left( Scale \cdot T_{comp}(\theta, \omega),\ -T_{lim},\ +T_{lim} \right)$$
   * **`invertForce` Decoupling** *(fix `f7709946`)*: Axis-level `conf.invertForce` (used with `combineEncoder`) is applied *only* to the incoming game FFB torque (`T_game_dir = invertForce ? -power : power`), never to internal anticogging compensation or `applySafeTorque()`. Total motor torque is inverted only when commutating through a reversed external encoder (`encoderReversed && enctype == ext`).
   * **Scale Clamping** *(fix `ecfe72e9`)*: `coggingScale` commands are clamped to `[-1.5, 1.5]` to prevent unstable over-compensation.

---

## 7. Timer, Pacing and Parameter Reference

*   **`externalEncoderTimer`**: `&TIM_TMC` (typically `htim6`, ARR = `TIM_TMC_ARR`). Drives `extEncUpdater` and paces calibration via `calibTicksCount` / `calibTicksTarget` when an external encoder is active. `waitNextTick()` waits on `TIM_TMC` (or `TIM_CALIBRATION`) with a **bounded 50 ms timeout** (`WaitForNotification(50)`) to prevent watchdog deadlocks if a timer stops *(fix `f7709946`)*.
*   **`calibTimer`**: `&TIM_CALIBRATION` (typically `htim9`, shared with `TIM_USER`). Dynamically configured to `TIM_TMC_ARR` µs when no external encoder is active.
*   **`enc_decimation_ratio`**: Computed dynamically from true physical CPR and `calib_rpm` to guarantee $\ge 4$ physical ticks per control/acceleration evaluation.
*   **`resolution_penalty`**: `clip(1.0f / sqrtf(enc_decimation_ratio), 0.25f, 1.0f)` applied to cascade gains for discrete phase margin.
*   **`coggingSpeedP` & `coggingSpeedI`**: Optional manual overrides (default `0.0f` enables full automatic SysID).
*   **`cogging_phase_lead_time`**: Calibrated predictive phase-lead latency $\tau_{lead}$ in seconds (default `0.0008f`, bounded `[0.0001f, 0.0015f]`, *fix `53cd9159`*).

### Compact Client Protocol (`tmc.<axis>.coggingTable`) *(fix `d8014120`)*
*   **`GET` (`tmc.<axis>.coggingTable?`)**: Emits a single non-fragmented ASCII frame containing all active harmonics (up to 20, non-zero amplitude) and the predictive phase-lead time as signed/unsigned decimal integers:
    ```text
    lead_us:<lead_us>,harm:(<order>:<amp_x10>:<phase_mrad>:<speed_delta>,...)
    ```
    *   `lead_us`: `cogging_phase_lead_time` in microseconds ($\tau_{lead} = \text{lead\_us} \times 10^{-6}\text{ s}$).
    *   `order`: Harmonic spatial order $k \in [1..127]$.
    *   `amp_x10`: Static low-speed amplitude rounded to tenths of Iq ($A_0 = \text{amp\_x10} / 10.0$).
    *   `phase_mrad`: Static magnetic phase in milliradians ($\phi_0 = \text{phase\_mrad} / 1000.0\text{ rad}$).
    *   `speed_delta`: Signed asymptotic high-speed ripple delta $\Delta A_{\max}$ in Iq counts.
    *   Empty table returns `lead_us:<lead_us>,harm:()`.
*   **`SET` (`tmc.<axis>.coggingTable=0`)**: Clears all harmonics, disables anticogging, and persists the cleared state to Flash.

---

## 8. Encoder Precision, `zeroenc` Invariance and Architecture

### 16-Bit Internal Wrap-Around (`0x10000` vs `0xffff`) & Full-Resolution Absolute Anchoring
1. **Exact 65536 Counts/Rev in `TMC4671::getCpr()`** *(fix `1570bd31`)*: The TMC4671 internal 16-bit `PhiM` / position register (`0x6B`) wraps at exactly **$2^{16} = 65536$ (`0x10000`)** counts per mechanical revolution. Returning `0x10000` (instead of `0xffff`) eliminates a 1-count-per-turn multi-revolution phase drift ($0.55^\circ$/turn on H100) while preserving exact scaling in `Encoder::getPos_f()` and `Axis.cpp`.
2. **True Physical CPR Separation** *(fix `1570bd31`)*: While `getCpr()` returns the position-register scale (`0x10000` internally or `drvEncoder->getCpr()` externally), calibration queries the physical encoder CPR (`abnconf.cpr`, interpolated `aencconf.cpr`, or external CPR) so internal ABN encoders (e.g., 4,000–10,000 CPR) are properly decimated instead of being misclassified as 65,536 CPR High-Res encoders.
3. **Full-Resolution `zeroenc`-Invariant `getFilteredPosition()`** *(fix `f7709946`)*: Anchors cogging phase to the physical mechanical angle so user wheel centering (`zeroenc` / `setPos()`) never shifts cogging phase, while performing integer modulo *before* float conversion to prevent mantissa truncation across unlimited turns:
   * **External Encoders** (`BiSS-C`, `MT6825`, `MT6835`, etc.): `drvEncoder->getPosAbs() % drvEncoder->getCpr()` (preserves full 21/22-bit resolution).
   * **Internal ABN**: Raw 32-bit `ABN_DECODER_COUNT` (`0x27`) `% abnconf.cpr` shifted by `abnconf.phiMoffset / 65536.0f` (preserves >16-bit ABN resolution and `zeroenc` invariance).
   * **Internal SinCos / UVW**: Hardware mechanical angle `PHI_M_AENC` (`0x46 & 0xffff`).
   * **Internal Hall**: Hardware mechanical angle `PHI_M_HALL` (`0x3A & 0xffff`).
4. **External Encoder Boot Preservation** *(fix `cb541de9`)*: `allowExternalEncoder` defaults to `true` when `TIM_TMC` is compiled in, preventing boot-time fallback to `EncoderType_TMC::NONE` before `Axis::setEncType()` attaches the external encoder instance.

---

## 9. Safety, E-Stop, and State-Machine Hardening

1. **Calibration Pre-Conditions & Command Guards**:
   * `calibrateCogging` rejects powered calibration if `emergency`/`estopTriggered`/`brake_failure` is active, `state == HardError`, another calibration is busy (`isCalibrationInProgress() && !allowStateChange`), `motor_type == NONE`, or `!encoderAligned || !adcCalibrated || enctype == NONE` *(fix `f7709946`)*.
   * Mutating configuration and calibration commands (`cpr`, `mtype`, `encsrc`, `poles`, `tmcHwType`, `fullCalibration`, `encalign`, `findIndex`, `pidautotune`) are rejected while a calibration is actively running or `HardError` is latched *(fix `ecfe72e9`)*.
2. **Immediate Multi-Layer E-Stop & Brake Resistor Protection**:
   * **0 ms Hardware E-Stop Engagement** *(fix `cb52dc22`)*: `FFBHIDMain::exti()` engages E-stop immediately on `E_STOP_Pin` activation (the 1000 ms debounce applies *only* to release) and cuts `DRV_ENABLE` inside the ISR without blocking SPI calls (`inIsr()` guards). `FLAG_Pin` `statusCheck()` SPI reads are also deferred from the EXTI ISR to the TMC thread *(fix `bca4590d`)*.
   * **External `ENABLE_IN` Polling** *(fix `f7709946`, `a9cc36a7`)*: During cogging calibration, `isEstopActive()` polls `E_STOP_Pin`, `brake_failure`, and TMC4671 `ENABLE_IN` (`0x76` bit 15) every 50 ms via `checkHardwareEstop()` using a per-instance timestamp (`last_en_check_tick`).
   * **Brake Resistor Fault (`brake_failure`)** *(fix `b9a5e0d6`)*: Exported from `voltagesense.h` and checked in `canRunMotor()`, `motorReady()`, `startMotor()`, `Run()`, and `isEstopActive()` to abort any calibration within milliseconds and permanently latch `HardError`.
   * **Strict `HardError` Absorption** *(fix `a9cc36a7`)*: Once entered (via `enterHardError()`), `changeState()` and `Run()` refuse all transitions until MCU reset, with `DRV_ENABLE` low, `PWM_FOC` off, and torque zeroed.
3. **Torque Clamping & Deterministic State Transitions**:
   * `applySafeTorque()` and all TMC4671 torque/flux setters clamp outputs via `clampTorqueFlux()` (`curLimits.pid_torque_flux` or `30000`) and force `0` when E-stop is active *(fix `f8a70a97`)*.
   * Centralized helpers (`disablePowerStage()`, `enablePowerStageForCalibration()`, `enterShutdown()`, `enterWaitPower()`, `enterHardError()`) enforce clean power-stage cutoffs and deterministic recovery on power loss, E-stop, or blank flash (`MotorType::NONE`) *(fix `a9cc36a7`)*.
   * `Axis::updateDriveTorque()` zeros accumulated endstop/slew-rate torque during any calibration or unready state, and `Axis::prepareForUpdate()` re-arms the soft force fade-in (`0 -> 1.0`) upon returning to `Running` *(fix `cb541de9`)*.
   * Cross-thread/ISR state and E-stop flags are qualified `volatile` *(fix `cb52dc22`, `a9cc36a7`)*; `~TMC4671()` stops `TIM_TMC`/`TIM_CALIBRATION`, resets `extEncUpdater`, and disables the power stage safely *(fix `f8a70a97`)*.
   * Encoder, AENC, and ADC scaling routines guard against division-by-zero, null pointers, and `int16` overflow *(fix `c9db85dc`)*.

---

## 10. Bug-Fix Traceability (`feat/anticogging`)

| Commit | Scope | Fixed Bugs / Hardening |
| :--- | :--- | :--- |
| `ca1b3f0` | `TMC4671_cogging` | §11.9 R1–R9: heap-allocated `CoggingTierBuffers`, mean-centered real $\hat{J}$ + latency scan without overwriting `J_phys`, decimated frequency gate, reworked differential J pulse (measured entry speed, LS slope, overspeed guard, active braking), Tier 3 headroom skip, per-harmonic `reg_den`, trapezoidal return to center, FWD+BWD friction ID, Tier 0 window on measured angle *(first hardware run: §11.10)* |
| `24e486e` | `TMC4671_cogging` | §11.7 action 10: complex FWD/BWD averaging in `extractHarmonics()`, stale encoder-sample percentage in Tier 0 log, return to center at 20–30 RPM *(overshoot: see §11.9 R8)* |
| `ef3ae55` | `TMC4671_cogging` | §11.7 action 9: diagnostic `speed_delta` regression on $(S_m - S_0)$, `speed_delta` kept at 0 *(model mismatch: see §11.9 R6)* |
| `3da0a51` | `TMC4671_cogging` | §11.7 action 8: 2-point linear scale fit (0.0 / 1.0) over 1 rev FWD + BWD with $2/N$ normalization, replacing the 8-iteration search |
| `9b78d8d` | `TMC4671_cogging` | §11.7 action 6: 90 RPM top tier, torque headroom cap, per-harmonic frequency gate *(gate inactive and headroom gaps: see §11.9 R3, R7)* |
| `2700fd7` | `TMC4671_cogging` | §11.7 action 3: separate $u$ / $\alpha$ tier DFTs and complex $\hat{J}$ fit *(bias, $J_{im}$ model and stack: see §11.9 R1, R2, R4)* |
| `38bd9ea` | `TMC4671_cogging` | §11.7 action 7: tier and scale windows on 1.0 rev of measured angle *(Tier 0 still on commanded angle: see §11.9 R9)* |
| `98194ea` | `TMC4671_cogging` | §11.7 action 2: provisional $J$ → cascade tuning → steady-state friction at 15/45 RPM with ≥ 1 s settling → $J$ refinement → final tuning |
| `fa9ef25` | `TMC4671_cogging` | §11.7 action 1: differential angle-domain rolling inertia pulse *(entry speed, EMA lag, braking: see §11.9 R5)* |
| `f326907` | `TMC4671_cogging` | §11.7 action 5: feedforward at every base tick, signed phase-lead half-difference, `speed_delta` forced to 0 |
| `afc0c93` | `TMC4671_cogging` | §11.7 action 4: ZOH alignment `0.5*(u[n-1]+u[n-2]) - J*alpha` in Tier 0, tiers and scale |
| `29540001` | `TMC4671` | Per-harmonic real-time phase lead capped to $\pm 1.0$ rad to prevent over-phasing of high orders |
| `a5b07116` | `TMC4671_cogging` | Step 4.2 tiers moved to 12/30/≤60 RPM (1/2/2 rev), closed-loop residual DFT with Tier 0 feedforward active, `[IGNORED]` outlier rejection at $1.8 \times A_0$, `speed_delta` clip tightened to $[-0.3, +0.5] \times A_0$ |
| `56ff32fb` | `TMC4671_cogging` | Cascade $K_i$ coefficient $0.35 \to 0.15$ and $K_{i,\max}$ $5\times10^6 \to 5\times10^5$; per-iteration controller reset, 150 ms pause and 450 ms warm-up in `calibrateScale()` |
| `d8014120` | `TMC4671` | Replaced fragmented 128-slot `coggingTable` getter with compact single-frame integer format (`lead_us`, `order`, `amp_x10`, `phase_mrad`, `speed_delta`) with `std::isfinite` and range guards |
| `ac4c2f9a` | `TMC4671` | Decoupled `turn()` via lock-free `std::atomic<int16_t> baseTorqueCmd` and moved 20-harmonic anticogging feedforward to 4 kHz `TMC_ExternalEncoderUpdateThread` (320-word stack, `vel_alpha=0.075`, `600..1000 Hz` ZOH roll-off, E-stop zeroing, internal-encoder fallback) |
| `40f7c076` | `TMC4671`, `TMC4671_cogging` | Moved `saveCoggingTable()` after `calibrateScale()` and persisted `coggingEnable` + `coggingScale` inside `saveCoggingTable()` so optimal scale survives reboot |
| `53cd9159` | `TMC4671_cogging` | Removed hardcoded `+0.5 ms` 1 kHz ZOH bias from `cogging_phase_lead_time` and tightened clamp to `[0.1 ms, 1.5 ms]` to prevent $>90^\circ$ over-phasing on high harmonics (e.g., H108) |
| `181ede54` | `TMC4671_cogging` | Lowered SysID breakout start (`30..60 Iq`, `+25` fine step), increased inertia pulse torque margin (`T_C + 700`), and replaced hardcoded `Kp`/`Ki` ceilings with discrete-stability bounds |
| `1f0d0048` | `TMC4671_cogging` | Removed parasitic 150–180 Hz DFT EMA filters (`iq_ema_alpha`, `tier_ema_alpha`, `scale_ema_alpha`) and aligned causal inertia subtraction to `prev_iq_cmd - iq_inertia` |
| `ecfe72e9` | `TMC4671`, `TMC4671_cogging` | Inverted velocity sign in Tier 0 & multi-speed DFT passes, `isSetUp()` null deref, uninitialized `encofs` on blank flash, missing command guards during calibration/faults, unclamped `coggingScale` |
| `f7709946` | `TMC4671`, `TMC4671_cogging` | `zeroenc` phase shift & >16-bit precision loss in `getFilteredPosition()`, 512-LUT `arm_sin_cos_f32` DFT drift (replaced with 24-bit FPU `sinf`/`cosf`), `invertForce` flipping anticogging sign, missing `TIM_TMC` pacing / 50 ms timeout / `ENABLE_IN` polling, missing `calibrateCogging` preconditions, unwanted `EncoderInit` on exit |
| `cb541de9` | `Axis`, `TMC4671` | Boot-time external encoder fallback (`allowExternalEncoder`), premature `encoderAligned=true`, uninitialized Axis power limit on blank flash, endstop torque accumulation & missing fade-in re-arm during calibration, `checkEncoder` missing `bangInitEnc` on reversal |
| `f8a70a97` | `TMC4671`, `TMC4671_cogging` | E-stop bypass & missing torque clamping (`clampTorqueFlux`), missing `calibrateAenc` 15 s timeout, `AutoPID` leaving `fluxP=20000` on failure, `checkEncoder` wrapping & `enc_retry` bugs, bitwise mask typos, unsafe `~TMC4671()` destructor |
| `c9db85dc` | `TMC4671` | Division-by-zero and `int16`/32-bit overflow in encoder, AENC, and ADC offset scaling (`zeroAbnUsingPhiM`, `getPhiEfromExternalEncoder`, `encToPos`, `posToEnc`, `calibrateAenc`, `calibrateAdcOffset`) |
| `bca4590d` | `TMC4671` | Blocking SPI `statusCheck()` executed inside `FLAG_Pin` EXTI ISR (deferred to TMC thread) |
| `b9a5e0d6` | `voltagesense`, `TMC4671`, `TMC4671_cogging` | `brake_failure` flag ignored by TMC4671 during motor drive and cogging calibration |
| `a9cc36a7` | `TMC4671` | Power stage left active in fault/stop states, non-absorbing `HardError`, `Shutdown` deadlock via `Suspend()`, `MotorType::NONE` PWM enable, non-volatile state flags |
| `cb52dc22` | `FFBHIDMain`, `TMC4671` | 1000 ms E-stop engagement delay in `exti()`, `errorCallback()` clearing E-stop on critical errors, blocking SPI in ISR (`inIsr()`), non-volatile E-stop flags |
| `1570bd31` | `TMC4671` | `getCpr()` returning `0xffff` instead of `0x10000` (1-count/turn phase drift), physical CPR misclassification on internal encoders, dynamic PID decimation |
| `e3ae51b4` | `TMC4671` | Missing dynamic timeout on post-acquisition return-to-home ramp |

---

## 11. Known Limitations, Field Analysis & Action Plan

This section records the analysis of the Step 4.2 speed-dependent behaviour and of the cascade $K_i$ magnitude after commits `1f0d0048` → `29540001`. It is based on code review and on a field calibration log; the frequency figures use a simplified loop model and must be read as orders of magnitude, not as measurements.

**Reading guide**: §11.0–§11.6 describe the code **as it was at `29540001`**, which is what the field log was recorded with. Step numbers there follow the old order (2.2 = friction, 2.3 = inertia). §11.7 is the action plan derived from that analysis, §11.8 its rationale, §11.9 the review of its implementation, §11.10 the first hardware run after the §11.9 fixes, §11.11 the in-hand validation and the harmonic-selection review, §11.12 the second hardware run with the C1/C3/C5/C6 diagnostics, §11.13 the third run (stabilized passes) with the scale, outlier and phase-lead follow-ups, and §11.14 the fourth run with the five-tier / phase-lead reliability proposal. Where §11.9 corrects an §11.7 action, **§11.9 takes precedence**; where §11.10 corrects §11.9, **§11.10 takes precedence**.

### 11.0 Reference Field Log (MiGe 130ST-M15015, external encoder 4,194,304 CPR, 4 kHz, decimation 1)

| Quantity | Value |
| :--- | :--- |
| Breakout / $T_C$ / $B_{phys}$ | 310 / 207 / 35.95 (T@15 = 264, T@45 = 377) |
| $J$ (scaled) / $f_{bw}$ | 399.8 / 14.6 Hz |
| Cascade gains | $K_p$ = 339,175, $K_v$ = 4,850.6, $K_i$ = 500,000 (ceiling) |
| Tracking error (validation / Tier 0) | 0.03° / 0.04° |
| Tier 0 main harmonic | H36, $A_0$ = 14.5, $\Phi$ = 0.57 rad, max order 108 |
| Tier 1 / 2 / 3 (H36) | 14.3 (12 RPM) / 15.9 (30 RPM) / 11.4 (60 RPM) |
| Ripple fit | `speed_delta` = −2, phase lead = 0.94 ms |
| Scale iterations | residual 7.06 @ 0.0, 0.04 @ 1.0, then ±0.5 noise between 0.96 and 1.0; selected 0.9625 |

### 11.1 Root Cause of the Non-Monotonic Speed Behaviour: Inertia Error × Loop Sensitivity

#### 11.1.1 Error model
With plant $J s^2 \theta = u - T_{cog}$, controller $C$, and estimate $\hat{T} = u - \hat{J}\alpha$ where $\hat{J} = J(1+\varepsilon)$, the closed loop gives exactly:
$$\hat{T}_{cog}(j\omega_k) = T_{cog}(j\omega_k)\,\bigl[1 + \varepsilon\,S(j\omega_k)\bigr], \qquad \omega_k = 2\pi k\,\omega_{mech}, \quad S = \frac{1}{1 + C P}$$
*   $\omega_k \ll$ loop bandwidth: $S \to 0$, the estimate is exact (Tier 0: H36 at 3 RPM = 1.8 Hz, $|S| \approx 0.01$).
*   $\omega_k \gg$ bandwidth: $S \to 1$, the estimate is scaled by $(1+\varepsilon)$.
*   Near crossover: $|S|$ peaks above 1 with a phase rotation, so the tier amplitude can rise **then** fall.

For the reference log (crossover ≈ 30 Hz, phase margin ≈ 40–45° including the $3 f_{bw}$ velocity EMA, sensitivity peak $|S| \approx 1.4$ around 25–50 Hz), H36 lands at 7.2 Hz (Tier 1), 18 Hz (Tier 2) and 36 Hz (Tier 3): amplitude ratios 0.99 / 1.10 / 0.79 are consistent with this model. In reverse direction $S$ is conjugated, so the phase of $(1+\varepsilon S)$ flips sign between FWD and BWD and is misread as delay by the phase-lead extraction.

The closed-loop residual DFT (`a5b07116`) reduces the error term to $\varepsilon S \cdot (T_{cog} - T_{comp})$, which is the correct direction, but the residual stays large at Tier 3 because of §11.5.

#### 11.1.2 Sample alignment
The backward second difference on a ZOH double integrator responds to $\frac{1}{2}(u[n-1] + u[n-2])$. Using `prev_iq_cmd` (= $u[n-1]$) leaves half a sample (125 µs at 4 kHz) plus the encoder read latency (TIM_TMC → ENCMGR → `getPosAbs()` chain). This makes $\varepsilon$ complex, $\varepsilon(\omega) \approx \frac{\hat{J}}{J}e^{-j\omega\Delta} - 1$, with an error growing with $k\omega$.

#### 11.1.3 Stale encoder samples (to be verified)
If the calibration loop occasionally reads the encoder before the encoder task has refreshed it, $\Delta p = 0$ followed by $2\Delta p$ produces acceleration spikes of $\approx v/dt$ multiplied by $J$. If periodic (timer beat), they create speed-dependent spectral lines. Diagnostic: count `dpos == 0` samples while moving during the tiers.

### 11.2 Inertia and Friction Identification Bias

#### 11.2.1 Effect on the whole pipeline
An over-estimated $J_{phys}$ inflates $K_p$, $K_v$, the requested $K_i$, the inertia subtraction (§11.1) and therefore `speed_delta` and the phase lead.

#### 11.2.2 Pulse method ignores viscous torque
Reference log: pulse $= 3.5 \times 310 = 1085$, net $= 878$ counts. With $J = 4.0$ (SI-like, scaled 400) the rotor reaches the 0.20 tr exit in ≈ 107 ms at ≈ 23 rad/s (≈ 220 RPM), where $B\omega \approx 36 \times 23 \approx 845$ counts — comparable to the net torque. Solving $\theta = \frac{T}{B}\bigl(t - \tau(1 - e^{-t/\tau})\bigr)$, $\tau = J/B$:

| Assumed $B$ | True $J$ | $\varepsilon = \hat{J}/J - 1$ |
| :--- | :--- | :--- |
| 36 (measured) | ≈ 2.6 | ≈ +55 % |
| 10 | ≈ 3.7 | ≈ +8 % |

Initial stiction (breakout 310 > $T_C$ 207) adds a further upward bias. Whatever the true $B$, $\hat{J}$ is high. *(Method replaced by action 1 in `fa9ef25`; remaining defects of the new method are listed in §11.9 R5.)*

#### 11.2.3 Former Step 2.2 measures $B$ before settling
The sector loop is a pure P controller ($K_{p,sector} = 12 \times 310 = 3720$): natural frequency ≈ 1.9 Hz, $\zeta \approx 0.37$, settling ≈ 0.9 s, whereas the 45 RPM pass enters the sector after 0.2–0.4 s. $\bar{T}_{45}$ still contains $J\alpha$, which explains a $B_{phys}$ equivalent to 80 % of $T_C$ already at 45 RPM. *(Replaced by action 2 in `98194ea`.)*

### 11.3 Cascade $K_i$: Large Number, Slow Action, Not a Root Cause

*   Requested value: $0.15\,\omega_n^3 J_{turns} \approx 0.15 \times 91.9^3 \times 25.1 \approx 2.9\times10^6$, clipped to the fixed $5\times10^5$ ceiling (§2, Step 2.4).
*   Effective ratio $K_i/K_p = 1.47\ \text{s}^{-1}$ → integrator time constant ≈ 0.7 s: very slow.
*   Per-degree view: $K_p \approx 940$ counts/°, $K_i \approx 1390$ counts/(°·s); with 0.04° tracking error the P term is ≈ 38 counts — consistent with the log.
*   The torque estimate $u - \hat{J}\alpha$ does not depend on the controller, so lowering $K_i$ does not improve accuracy; it only slows convergence (the 450 ms scale warm-up becomes short compared to a ≈ 0.25–0.7 s integrator).
*   $K_{i,\max} = 2.5\,K_{p,\max}$ mixes units (s⁻¹) and is never the active bound; the ceiling should be expressed as a ratio of $K_p$ (e.g. $K_i \le c\cdot\omega_n K_p$) if a bound is kept. Leaving the current ceiling is acceptable: once $J$ is corrected, gains decrease naturally.

### 11.4 Validity of the `speed_delta` Model

*   Magnetic cogging is speed-independent; what varies with speed is the measurement/actuation chain, which depends on $f = k\omega$, not on $\omega$ alone. A single $S(\omega) = \omega/(\omega + 0.6)$ shared by all orders cannot represent H8 and H108, which are 13× apart in frequency at the same speed. The physical ripple described in §2 Step 4.2 (Back-EMF, eddy currents) is real but must be separated from the estimation artifact of §11.1 before being fitted.
*   The regression is forced through the origin although the base $A_{i,0}$ is measured at $S_0 = 0.077$ (3 RPM); it should regress on $(S_m - S_0)$.
*   Outlier rejection is one-sided (high only) and tests only the main harmonic; the $[-0.3, +0.5]\,A_0$ clip limits damage but hides the symptom.
*   Reference log: $0.25(-0.2) + 0.45(1.4) + 0.62(-3.1) = -1.34$, $/\,0.649 \Rightarrow -2$: the fit averages a Tier 2 bump and a Tier 3 dip — no physical meaning. Until §11.2 is fixed, `speed_delta` should be forced to 0. *(Done in `f326907`; the regression on $(S_m - S_0)$ is logged only, `ef3ae55`.)*

### 11.5 Phase-Lead Extraction Bias

*   **Calibration ≠ real time**: during tiers and scale, the compensation is evaluated only at the decimated control rate and without phase lead, while the real-time loop runs at 4 kHz with lead. The extracted $\tau_{lead}$ therefore includes a calibration-only hold delay (significant when decimation > 1; nil for the reference log where decimation = 1).
*   With the feedforward active, the residual is $\approx A\cdot j\varphi\cdot(1+\varepsilon S)$, so $\tau$ is scaled by ≈ $(1 + \text{Re}\,\varepsilon S)$: +20 to +35 % for $\varepsilon > 0$.
*   `fabsf(0.5 * dphi)` forces a positive lag even when the FWD/BWD asymmetry comes from $S$ conjugation.
*   *Status*: the decimated hold and `fabsf` were removed in `f326907`; the $(1 + \text{Re}\,\varepsilon S)$ scaling remains until the $\hat{J}$ fit is fixed (§11.9 R2, R4).
*   Reference log: 0.94 ms → H108 at 60 RPM gets 0.64 rad (37°) of lead. A realistic chain delay (encoder latency + 125 µs hold + TMC4671 current loop) is expected in the 0.3–0.7 ms range.

### 11.6 Secondary Points

*   **Tier 0 is trustworthy** ($|S| \approx 0.01$): the harmonic table itself is not affected by the $J$ error.
*   **Scale**: a linear fit over the 8 iterations crosses zero near 0.99; iterations 3–8 oscillate within ±0.5 count (noise floor), so selecting the minimum $|residual|$ selects noise (0.9625 ≡ 1.0). The ≈ 0.3 rev window is integer-periodic only for the main harmonic (other orders leak into the projection) and runs in one direction only.
*   **`extractHarmonics()`**: magnitudes and unit vectors are averaged separately for FWD/BWD; averaging the complex vectors would also cancel direction-dependent position friction. *(Addressed in `24e486e`.)*
*   **Return to center** runs at `calib_rpm` (3 RPM): 2.18 tr take ≈ 44 s with no measurement; it can run at 20–30 RPM. *(Addressed in `24e486e`; deceleration still missing, §11.9 R8.)*
*   *Scale*: addressed by the 2-point fit in `3da0a51`.

### 11.7 Validated Target Design (Action Plan Ordered by Impact)

The following design has been reviewed against the analysis above and applies to **all motor classes** of §1 (heavy servos, small direct-drive/gimbal motors, steppers, skewed servos). It restores the **90 RPM** top tier and standardizes all measurement windows on **1 full revolution FWD + 1 full revolution BWD**.

| # | Action | Target | Expected effect |
| :--- | :--- | :--- | :--- |
| 1 | **Differential inertia pulse in the angle domain**: two torques $T_1 < T_2$ per direction, each with a rolling start from the same angle (not from standstill, so stiction is excluded), evaluated over the same angular window $\Delta\theta$ (any length: the cogging work $\int T_{cog}\,d\theta$ is identical for both pulses, so it cancels in $T_2 - T_1$). With entry speeds $\omega_{i,in}$ measured with the same estimator as the exit speeds, the energy balance gives $J = \dfrac{2(T_2 - T_1)\,\Delta\theta - B\,(W_{v,2} - W_{v,1})}{(\omega_{2,out}^2 - \omega_{2,in}^2) - (\omega_{1,out}^2 - \omega_{1,in}^2)}$, where $W_{v,i} = \int \omega_i\,d\theta$ and $B$ comes from action 2. This reduces to $\dfrac{2(T_2 - T_1)\,\Delta\theta}{\omega_{2,out}^2 - \omega_{1,out}^2}$ when entry speeds are equal and $B \approx 0$. Window sized in angle, not in time, so it scales from light rotors (a few tens of ms) to heavy servos (≈ 100 ms). Warning if $B\omega_{end} > 10\,\%$ of net torque; overspeed limit and active braking after each pulse (§11.9 R5) | `runSysId()` Step 2.2 (new numbering, §2) | Removes $B\omega$, stiction and cogging bias on $J$ (§11.2.2) |
| 2 | **Steady-state friction ID** with the cascade tuned on the provisional $J$ (action 1), ≥ 1 s settling, averaging over an integer number of main cogging periods at both speeds. The main harmonic is unknown before Tier 0, so the pole-pair period $1/P$ is used as a proxy. Run each speed FWD **and** BWD (§11.9 R9) | `runSysId()` Step 2.3 (new numbering, §2) | Unbiased $T_C$, $B$ (§11.2.3) |
| 3 | **Self-consistent $J$ from tiers**: accumulate per-harmonic, per-direction, per-tier DFTs of $u$ and $\alpha$ separately (instead of $u - \hat{J}\alpha$). Solve by least squares for the **real** $\hat{J}$ that makes $\vec{U} - \hat{J}\vec{A}$ identical across tiers (cogging is speed-invariant). Use the mean-removed formulation of §11.9 R2, which eliminates the unknown residual instead of regressing through the origin. Any residual delay is a separate scalar $\Delta$ (§11.9 R4), not an imaginary $J$. Tier 0 is not used in the fit, because $\vec{U}$ and $\vec{A}$ are not stored for its 128 harmonics; it anchors the result through the feedforward | `profileMultiSpeedRipple()` | Main fix: decouples the estimate from loop sensitivity (§11.1). Mandatory for small motors |
| 4 | **Sample alignment**: inertia-subtracted torque uses `0.5f*(u[n-1]+u[n-2])` (implemented, `afc0c93`). Encoder read latency compensation is not implemented: it is identified as the scalar $\Delta$ of §11.9 R4 | Tier 0, tiers, scale | Removes complex part of $\varepsilon$ (§11.1.2); required for 90 RPM where the phase error grows with $k\omega$ |
| 5 | **Calibration = real time**: evaluate the calibration feedforward at every base tick (not only decimated); remove `fabsf` in phase-lead extraction; force `speed_delta = 0` until actions 1–4 are validated | tiers, scale | Removes calibration-only biases (§11.4, §11.5) |
| 6 | **Restore 90 RPM top tier with a per-harmonic frequency gate**: tiers 12 / 30 / **90** RPM; replace the global $\text{clip}(24000/k_{max}, 36, 60)$ by a gate that uses harmonic $k$ at a tier only if $k\omega \le f_{gate}$, with $f_{gate} = \min(0.2 \cdot f_{base}/\text{decimation\_ratio},\ f_{rolloff,start})$ (= 600 Hz at 4 kHz with decimation 1; *corrected in §11.9 R3: $u$ and $\alpha$ are sampled at the decimated rate, the initial formula on $f_{base}$ never excluded any harmonic*). Torque headroom check: $T_C + B\omega + \sum A_k < 0.85 \cdot$ `max_test_torque`, where the 15 % margin stands in for $J\alpha_{peak}$. Otherwise lower the top tier (floor 36 RPM) or skip it (§11.9 R7) | `profileMultiSpeedRipple()` | 90 RPM restored without the inertia artifact; high orders automatically excluded where invalid (§11.8) |
| 7 | **1 rev FWD + 1 rev BWD for every measurement window** (tiers and scale): the only window integer-periodic for all 20 orders simultaneously (and for H1/H2); FWD/BWD symmetry required by action 3 (conjugated $S$) and to cancel direction-dependent friction. Integration starts after warm-up and stops on exactly 1.0 rev of measured angle | Tier 0, tiers, scale (Tier 0 still pending, §11.9 R9) | No inter-harmonic leakage; net zero unwinding per tier |
| 8 | **Scale without iterative search**: the residual is linear in scale, so derive it from the Tier 1 closed-loop residual, $\text{scale} = 1 - \dfrac{\sum_k w_k\,\text{Re}(\vec{R}_k \vec{A}_{k,0}^*)}{\sum_k w_k |\vec{A}_{k,0}|^2}$, or by linear regression over 2–3 points if a dedicated pass is kept (1 rev FWD + BWD); $2/N$ normalization in logs. *Implemented option: dedicated 2-point pass (`3da0a51`)* | `calibrateScale()` / Tier 1 | Scale chosen above noise floor (§11.6) with bounded time |
| 9 | **Speed model**: once 1–5 are in place, fit `speed_delta` on $(S_m - S_0)$ only if a residual speed dependence remains (implemented as a diagnostic log only, `speed_delta` stays 0; re-base $A_0$ before enabling, §11.9 R6). If it differs between orders, replace `speed_delta` + $\tau_{lead}$ by one shared actuation transfer function $H(f = k\omega)$ (gain + phase), fitted on all harmonics × tiers (≈ 60 points) and inverted in real time | model + `applyTorqueWithAnticogging()` | Physically consistent across orders (§11.4) |
| 10 | Complex FWD/BWD averaging in `extractHarmonics()`; stale encoder-sample counter in all passes (implemented in Tier 0 only); return to center at 20–30 RPM with a deceleration profile (§11.9 R8) | misc. | Robustness and calibration time (§11.1.3, §11.6) |

**Implementation order**: 4 → 5 → 1 → 2 → 7 → 3 → 6 → 8 → 9 → 10. Actions 4/5/7 are low-risk code changes; 1/2 change SysID; 3 and 6 depend on 4/5/7 and must be validated together; 9 is only needed if a residual speed dependence remains.

**Implementation status**: all ten actions are committed on `feat/anticogging` (`afc0c93`, `f326907`, `fa9ef25`, `98194ea`, `38bd9ea`, `2700fd7`, `9b78d8d`, `3da0a51`, `ef3ae55`, `24e486e`). The post-implementation review (§11.9) found three blocking defects (R1 stack, R2 biased $\hat{J}$, R3 inactive frequency gate) and six others; all nine were fixed in `ca1b3f0`. The first hardware run of `ca1b3f0` completed the full calibration; its findings and the remaining corrections are in §11.10.

### 11.8 Applicability to Small Motors and the 90 RPM Tier

#### 11.8.1 Small motors ($J_{tmc} \approx 15$–120, $P = 7$–15, dominant orders 14–72)
*   The error model of §11.1 is motor-independent, so the same design applies.
*   Their loop bandwidth reaches the 15 Hz cap and their harmonics have higher orders, so $k\omega$ crosses the sensitivity peak already at Tier 1–2: **action 3 is mandatory** for them.
*   Action 1 must use the angle-domain window: light rotors reach 0.2 tr in a few tens of ms.
*   Low-resolution internal encoders (decimation > 1) make actions 4–5 more important than on the reference servo (decimation = 1).
*   Remaining limitation: stick-slip and magnetic-stiffness resonance on steppers ($P = 50$, orders 50/100) are not addressed by this design; Tier 0 stays the reference there. The frequency gate of action 6 does not exclude their orders at 90 RPM (H50 = 75 Hz, H100 = 150 Hz, both < 600 Hz) with decimation 1; with a low-resolution encoder the corrected gate $0.2 f_{base}/\text{decimation}$ excludes H100 at 90 RPM from decimation 6 upward (gate ≈ 133 Hz at 4 kHz) and H50 from decimation 11 upward (§11.9 R3); the top tier is rather limited by torque headroom and by the low stepper inertia (high $J\alpha_{peak}$ sensitivity to $\varepsilon$).

#### 11.8.2 Why 90 RPM becomes valid again
*   The 60 RPM cap protected against the $\varepsilon S$ artifact, not against a sampling limit. With action 3, tier vectors stay valid above the loop bandwidth.
*   Reference servo at 90 RPM: H36 = 54 Hz, H108 = 162 Hz — both below the 600 Hz gate (decimation 1).
*   A wider speed span (12 → 90 RPM, $S$ from 0.25 to 0.71) improves the conditioning of the $\hat{J}$ fit (action 3) and of any residual speed model (action 9).
*   Constraints: torque headroom (action 6), encoder latency compensation (action 4 / §11.9 R4), and 1 rev windows (action 7) — 1 rev + warm-up ≈ 1.3 s per direction at 90 RPM.

#### 11.8.3 Why 1 rev FWD + 1 rev BWD
*   A full mechanical revolution is the only window that is integer-periodic for all selected orders at once; partial windows (such as the former ≈ 0.3 rev scale pass, replaced in `3da0a51`) are integer-periodic only for the main harmonic and leak the 19 others into the projection.
*   FWD/BWD symmetry is required by action 3 (sensitivity conjugated in reverse) and cancels direction-dependent friction.
*   2 rev is not needed once leakage is removed: it only halves noise variance at twice the time.

**Validation criterion** (to be checked on hardware once the §11.9 blocking items are fixed):
1. The reconstructed tier vectors (amplitude **and** phase) of the main harmonics agree within the noise floor across Tiers 0–3 up to 90 RPM.
2. The diagnostic speed fit (`diag_fit`) is ≈ 0.
3. The tier-fitted $\hat{J}$ (§11.9 R2) and the new differential-pulse $J$ (action 1) agree with each other, and both are lower than the former single-pulse value on the reference servo (399.8 scaled; expected former bias $\varepsilon$ of +10 to +55 %).
4. $\tau_{lead}$ falls in the 0.3–0.7 ms range.

On a log recorded with the former code, a Tier 3 / Tier 0 amplitude ratio close to the residual $\hat{J}/J$ confirms the inertia hypothesis.

### 11.9 Post-Implementation Review of Actions 1–10 (commits `afc0c93` → `24e486e`)

Code review of the §11.7 implementation in `TMC4671_cogging.cpp`. The firmware has **not been compiled** for this review (no ARM toolchain on the review machine) and **not run on hardware**; findings come from reading the code and from the §11.1 error model. Items are ordered by severity. Each item gives the defect, why it matters, and the proposed fix.

| ID | Severity | Location | Defect | Status |
| :--- | :--- | :--- | :--- | :--- |
| R1 | **Blocking** | `profileMultiSpeedRipple()` | Stack overflow risk from ~2.5 KB of new locals | Implemented (heap `CoggingTierBuffers`, `-fstack-usage` pending) |
| R2 | **Blocking** | `profileMultiSpeedRipple()` (action 3) | Self-consistent $\hat{J}$ is biased by closed-loop correlation and overwrites `J_phys` | Implemented (mean-centered real $\hat{J}$, `J_phys` preserved, HW validation pending) |
| R3 | **Blocking** | `profileMultiSpeedRipple()` (action 6) | Frequency gate uses the base rate instead of the decimated rate: it never excludes any harmonic | Implemented (`f_pid_hz` + 600/200 Hz cap + `gated` log) |
| R4 | Medium | `profileMultiSpeedRipple()` (action 3) | Constant $J_{im}$ is not a delay model and biases $\tau_{lead}$ downward | Implemented (`J_im` removed, 1-D latency scan $\Delta \in [0, 500]\,\mu\text{s}$) |
| R5 | Medium | `runSysId()` (action 1) | Entry speed not measured, lagging EMA exit speed, no active braking after the pulse | Implemented (P+vel rolling start, 2 ms LS slope, $\omega_{max}$ guard + retry, active braking) |
| R6 | Medium | `profileMultiSpeedRipple()` (action 9) | Diagnostic fit on $(S - S_0)$ does not match the real-time model $A + \delta S$ | Implemented (per-harmonic `reg_den`, $A_0' = A_0 - \delta S_0$ rebase documented for future enablement) |
| R7 | Medium | `profileMultiSpeedRipple()` (action 6) | Torque headroom check skipped when $B \approx 0$; 36 RPM floor can exceed the budget | Implemented (`skip_tier3` when `static_demand >= budget` or `tier3_rpm_cap < 36 RPM`) |
| R8 | Medium | `returnToCenter()` (action 10) | Velocity reference steps to 0 at 30 RPM; exit condition on position only, so the rotor overshoots | Implemented (trapezoidal $a_{max}=1\text{ rev/s}^2$, $|pos|<0.005$ & $|\omega|<0.02$ for 100 ms + 200 ms hold) |
| R9 | Minor | several | Unidirectional drift during SysID, Tier 0 window on commanded angle, shared `reg_den`, silent rejection, stale comments | Implemented (FWD+BWD Step 2.3, measured-angle Tier 0 window, per-harmonic `reg_den`, rejection log, cleanup) |

#### R1 — Stack overflow risk in `profileMultiSpeedRipple()`
*   **Defect**: action 3 adds four local arrays `U_c/U_s/A_c/A_s[3][2][COGGING_HARMONICS_COUNT]`, i.e. 4 × 3 × 2 × 20 × 4 B = **1,920 B**, on top of `acc_u_c/acc_u_s/acc_a_c/acc_a_s` (320 B), `tier_amps_dir` (160 B) and `reg_num` (80 B). The frame grows from the 640 B measured in §3 to roughly **3 KB**. The call chain `run()` (352 B) → `profileMultiSpeedRipple()` → `broadcastLog()` → `vsnprintf` with `%f` (typically ≥ 1 KB with newlib) gets close to or over `TMC_THREAD_MEM` (1024 words = 4,096 B).
*   **Impact**: with `configCHECK_FOR_STACK_OVERFLOW = 2` the overflow hook halts the MCU, possibly while the calibration applies torque. The §3 stack figure is no longer valid.
*   **Proposed fix**:
    1. Allocate one heap block for the four tier DFT arrays in `run()` next to the existing DFT buffers (`pvPortMalloc`, ≈ 1.9 KB, freed in `cleanup:`), and pass it through a new `CoggingTierBuffers` struct (`float U_c[3][2][N]`, …). The FreeRTOS heap is in SRAM (see `dma_buffers_not_in_ccmram`), which is fine because these buffers are not used for DMA.
    2. Keep `tier_amps_dir` and the per-pass accumulators on the stack (≈ 0.5 KB).
    3. Re-run `-fstack-usage` on `TMC4671_cogging.cpp` and update §3 with the new worst-case figure. Target: ≤ 2.5 KB including `vsnprintf`.

#### R2 — Biased self-consistent $\hat{J}$ (action 3)
*   **Defect**: the fit solves $\hat{J} = \sum \text{Re}(U A^*) / \sum |A|^2$, i.e. it regresses $U$ on $A$ through the origin. In reality $U_{t,k} = J A_{t,k} + R_k$, where $R_k$ is the cogging residual left after the Tier 0 feedforward ($T_{cog} - T_{comp}$, plus direction-dependent position friction). In closed loop, $R_k$ is precisely what **causes** $A_{t,k}$ (through the loop sensitivity), so $R$ and $A$ are correlated and the through-origin estimator is biased. With a stiff loop ($|S| < 1$) the correlation is negative and $\hat{J}$ is under-estimated. The $[0.3, 1.5] \times J_{phys}$ acceptance band hides the bias instead of removing it.
*   **Aggravating factor**: the accepted value overwrites `sysid.J_phys`. It is then used for the inertia subtraction in `calibrateScale()`, while the cascade gains remain tuned on the previous $J$.
*   **Proposed fix**: estimate $J$ only from how $U$ varies **across tiers**, since $R_k$ is speed-invariant (for each direction $d$ and harmonic $k$) while $A_{t,k}$ grows with $\omega_t$:
    $$U'_{t,d,k} = U_{t,d,k} - \overline{U}_{d,k}, \qquad A'_{t,d,k} = A_{t,d,k} - \overline{A}_{d,k}, \qquad \hat{J} = \frac{\sum_{t,d,k} \text{Re}(U'_{t,d,k}\,A'^{*}_{t,d,k})}{\sum_{t,d,k} |A'_{t,d,k}|^2}$$
    where the bar denotes the mean over the valid tiers for that $(d,k)$. Subtracting the mean removes the unknown residuals $R_{d,k}$ exactly, which makes the estimator unbiased under the speed-invariant cogging hypothesis. Requirements: at least two valid tiers per $(d,k)$, and only harmonics accepted by the frequency gate (R3).
    *   Acceptance: report $\hat{J}/J_{phys}$ and the fit residual $\sum |U' - \hat{J}A'|^2 / \sum |U'|^2$ in the log. Do **not** overwrite `sysid.J_phys` until the validation criterion of §11.8 is met on hardware. Use $\hat{J}$ only for the tier reconstruction and phase-lead extraction inside `profileMultiSpeedRipple()`.
    *   If a physical speed-dependent ripple exists (§2 Step 4.2), it will leak into $\hat{J}$. The normalized fit residual is the diagnostic for this case.

#### R3 — Frequency gate never active (action 6)
*   **Defect**: `f_gate_hz = min(0.2 * enc.base_loop_hz, 600)` evaluates to 600 Hz at both 4 kHz and 5 kHz. The highest selectable order (127) at 90 RPM gives 127 × 1.5 = 190 Hz, so the gate never excludes anything. The real limit is the **decimated** sampling of $u$ and $\alpha$: both are updated once every `decimation_ratio` base ticks and held in between. The effective sample rate is therefore $f_{pid} = f_{base}/\text{decimation\_ratio}$, as low as 250 Hz (Nyquist 125 Hz). Example: H108 at 90 RPM (162 Hz) folds back with decimation 16.
*   **Proposed fix**:
    ```cpp
    const float f_pid_hz  = enc.base_loop_hz / (float)enc.decimation_ratio;
    const float f_gate_hz = std::min<float>(0.2f * f_pid_hz, 600.0f); // 600 Hz = 4 kHz real-time roll-off start
    ```
    The 600 Hz cap is the start of the roll-off of the 4 kHz real-time path (external encoder). With an internal encoder, the real-time feedforward runs at 1 kHz with a roll-off starting at 200 Hz (§6). In that case the cap should be 200 Hz, so that the calibration does not fit harmonics that the real-time loop attenuates: `f_rolloff_start = tmc.isExtEncTorqueLoopActive() ? 600.0f : 200.0f`.
    Also apply the gate to `reg_den` (see R9) and log the number of harmonics excluded per tier. The §11.7 action 6 formula and §11.8.1/§11.8.2 are updated accordingly. With decimation 1 (reference servo) the gate stays at 600 Hz and nothing changes. With low-resolution internal encoders the gate becomes active as intended.

#### R4 — $J_{im}$ is not a delay model (action 3)
*   **Defect**: the fit adds a constant imaginary inertia $J_{im}$, signed by direction (`dir_sign`), shared by all tiers and harmonics. A pure delay $\Delta$ produces $J e^{-j k\omega\Delta}$, whose phase grows with $k\omega$. A constant $J_{im}$ represents neither a delay nor the conjugation of $S$. Because it is signed by direction, it absorbs part of the FWD/BWD phase asymmetry that is then used to estimate $\tau_{lead}$, so $\tau_{lead}$ is biased downward.
*   **Proposed fix**: remove $J_{im}$, so that $\hat{J}$ is real (R2). Rely on action 4 (ZOH half-sample alignment) for the known part of the delay. If a residual delay must be identified, fit a single scalar $\Delta$ by a 1-D grid search (e.g. 0–500 µs in 25 µs steps) minimizing $\sum |U' - \hat{J}e^{-jk\omega_t\Delta}A'|^2$, then log it as "encoder/actuation latency". Extract $\tau_{lead}$ from $U - \hat{J}A$ with the real $\hat{J}$.

#### R5 — Differential inertia pulse (action 1)
*   **Defects**:
    1. The entry speed is not measured. `vel_filt_rad` is initialized with the **commanded** rolling speed, and the energy formula assumes the same entry speed for $T_1$ and $T_2$. The rolling phase is a P-only loop with a breakout feedforward (`kp_sector`, no damping). The same gain on the reference servo gave $\zeta \approx 0.37$ and ≈ 0.9 s settling (§11.2.3), so it has not settled after 250 ms and $\omega_0$ differs between pulses.
    2. The exit speed comes from an EMA (α = 0.35 per base tick) that lags the true speed during acceleration. The lag differs between $T_1$ and $T_2$, so it does not cancel in $\omega_2^2 - \omega_1^2$.
    3. **Safety**: after the pulse the torque is simply set to zero. On light rotors ($J_{tmc} \approx 15$–120) $T_2$ over 0.12 rev can reach several hundred RPM, and the rotor coasts freely before the return loop takes over.
    4. The comment "integer number of pole-pair periods" is unnecessary: cogging work cancels in the $T_2 - T_1$ difference as soon as both pulses cover the same angular window.
*   **Proposed fix**:
    1. Replace the rolling P loop with a P + velocity-damping loop. The tuned cascade cannot be used here, because it needs the $J$ this step measures. Require a measured speed within ±10 % of `roll_vel_turns` for 50 ms before starting the pulse.
    2. Measure entry and exit speeds with the same estimator: a least-squares slope of position over the last 2 ms (8 samples at 4 kHz), so that it has no filter lag. Use the generalized energy balance:
        $$J = \frac{2(T_2 - T_1)\,\Delta\theta - B\,(W_{v,2} - W_{v,1})}{(\omega_{2,out}^2 - \omega_{2,in}^2) - (\omega_{1,out}^2 - \omega_{1,in}^2)}$$
    3. Abort the pulse if $|\omega| > \omega_{max}$ (e.g. 300 RPM). After each pulse, actively brake with a velocity loop (torque limited to `0.6 * max_test_torque`) until $|\omega| <$ `roll_vel_turns`, then return to `base_angle`. If $T_2$ aborts on $\omega_{max}$, retry once with $T_2 \leftarrow 0.7\,T_2$ (keeping $T_2 - T_1 \ge 300$).

#### R6 — `speed_delta` model mismatch (action 9)
*   **Defect**: the diagnostic fit models $A(\omega) = A_0 + \delta\,(S - S_0)$, while `applyTorqueWithAnticogging()` applies $A_0 + \delta\,S$ (`TMC4671.cpp:2016`). It is harmless today because `speed_delta` is forced to 0. If enabled as is, every harmonic is offset by $\delta S_0$ (≈ 8 % of $\delta$ at 3 RPM).
*   **Proposed fix**: when `speed_delta` is enabled, store a re-based static amplitude $A_0' = A_0 - \delta S_0$ in the table, so that the real-time formula stays unchanged and Flash-compatible. Also apply the regression per harmonic with its own gated `reg_den` (R9).

#### R7 — Torque headroom check (action 6)
*   **Defects**: the cap is computed only when `B_phys > 1e-3`. If $T_C + \sum A_k$ alone already exceeds the budget (low-$B$ motors, steppers), the 90 RPM tier runs uncapped. Conversely, the 36 RPM floor can itself exceed the budget, and the action 6 term $J\alpha_{peak}$ is not included.
*   **Proposed fix**:
    ```cpp
    float static_demand = sysid.dynamic_friction + sum_amp;
    if (static_demand >= torque_margin_budget) {
        skip_tier3 = true;                     // log "Tier 3 skipped: no torque headroom"
    } else if (sysid.B_phys > 1e-3f) {
        float w_max = (torque_margin_budget - static_demand) / sysid.B_phys;
        tier3_rpm = std::min(90.0f, w_max * 60.0f / (2.0f * PI));
        if (tier3_rpm < 36.0f) skip_tier3 = true;
    }
    ```
    Keep a 15 % margin (`0.85 * max_test_torque`) to cover $J\alpha_{peak}$ until R2 provides a trustworthy $J$. The validity checks treat a skipped tier as `tier_dir_ok = false`.

#### R8 — Return to center overshoot (action 10)
*   **Defect**: the target position ramps at 20–30 RPM and is clamped to 0, and the velocity reference steps from ±0.4–0.5 rev/s to 0 at that instant. The loop exits on $|pos| < 0.005$ rev only, then the torque is set to 0 while the rotor can still move at up to ≈ 30 RPM, so it overshoots and coasts. At 3 RPM (before action 10) this was benign.
*   **Proposed fix**: trapezoidal profile with a deceleration limit and a stop condition on speed:
    $$v_{ref} = \text{sign}(-pos)\cdot\min\bigl(v_{max},\ \sqrt{2\,a_{max}\,|pos|}\bigr), \qquad a_{max} \approx 1\ \text{rev/s}^2$$
    Integrate `target_pos += v_ref * dt`. Exit when $|pos| < 0.005$ rev **and** $|\omega| < 0.02$ rev/s for 100 ms, then hold position for 200 ms before releasing torque.

#### R9 — Minor findings
*   **Unidirectional drift during SysID**: Step 2.3 (≥ 1 s settling + measured span at 15 then 45 RPM) and Step 2.5 validation all run forward: ≈ 1.5 rev plus 0.1–0.4 rev (2.5 s at 3–10 RPM). This needs checking on rigs with limited travel. Friction is also identified in one direction only. *Fix*: run each speed FWD then BWD, average $T_C$ and $B$ over both directions (net zero displacement), and log the FWD/BWD asymmetry.
*   **Tier 0 window on commanded angle**: `acquireTier0Dft()` still accumulates `integrated_distance += fabsf(step)` (commanded angle) instead of measured angle, so action 7 is only partial. *Fix*: accumulate `fabsf(getWrappedError(actual_pos_f, prev_meas_pos_f))` as in the tiers.
*   **Shared `reg_den`**: the frequency gate is applied per harmonic to `reg_num[i]` but not to `reg_den`, which biases the excluded harmonics toward 0. *Fix*: `float reg_den[COGGING_HARMONICS_COUNT]`, updated under the same gate.
*   **Silent rejection**: when the $\hat{J}$ fit is rejected (`den_a2 <= 1` or outside the band), nothing is logged. *Fix*: always log `J fit rejected (reason, ratio)`.
*   **Stale code/comments**: the `CoggingDftBuffers` comment ("eliminate cos(delta_phi) attenuation") is obsolete since action 10. `SYSID_J_PULSE_MS` is unused. `max_order` is now unused in `profileMultiSpeedRipple()`. The Step 2 header log still announces "2-Speed Friction + Dual-Dir Inertia".

#### Verified Correct
*   **Action 4**: `0.5f * (u[n-1] + u[n-2])` matches the backward second difference of a ZOH double integrator.
*   **Action 8**: linearity of the residual in `cogging_scale` holds for a linear closed loop. The $2/N$ normalization is correct, and the fallback value is 1.0.
*   **Action 10**: complex FWD/BWD averaging is consistent with the $A\sin(k\theta + \Phi)$ / `atan2(re, im)` convention. The $\cos(k\omega\tau)$ attenuation at Tier 0 is negligible. The stale-sample counter sits in the decimated block, where `delta_pos` is defined.
*   **E-stop**: every new loop keeps the `isEstopActive()` / `hasPower()` checks and exits through `stopCalibTimers()` + `applySafeTorque(0)`.

#### Fix Order
R1 (stack) → R3 (gate) → R2 + R4 (unbiased real $\hat{J}$, `J_phys` not overwritten) → R5 (pulse braking and speed estimation) → R8 (return to center) → R7 → R6 → R9. R1, R3, R7, R8 and R9 are local, low-risk code changes. R2/R4 and R5 change the identification and must be validated on hardware against the §11.8 criterion.

*Status*: all nine items were implemented in `ca1b3f0`. The first hardware run (§11.10) confirmed R3, R5, R7, R8 and R9 in operation. It also found that the R2 fit is rejected, for reasons that come from the fit inputs, not from the mean-centering itself (§11.10 F1, F2). The `-fstack-usage` re-measurement for R1 is still pending.

---

### 11.10 First Hardware Run after §11.9 Fixes (`ca1b3f0`)

Same rig as §11.0: MiGe 130ST-M15015, external encoder 4,194,304 CPR, 4 kHz, decimation 1. The calibration ran to the end, and the table and scale were saved to Flash. The findings below come from the calibration log and from reading the code; no extra instrumentation was used.

#### 11.10.1 Log Summary and Comparison with §11.0

| Quantity | §11.0 (`29540001`) | `ca1b3f0` | Comment |
| :--- | :--- | :--- | :--- |
| Breakout | 310 | 310 | Unchanged |
| T@15 / T@45 | 264 / 377 (FWD only, unsettled) | 244 / 319 (FWD+BWD mean, 1 s settling) | FWD/BWD asymmetry 7 / 6 counts |
| $T_C$ / $B_{phys}$ | 207 / 35.95 | 206 / 24.01 | $B$ −33 %, as expected from §11.2.3 |
| $J$ (scaled) | 399.8 (single pulse) | 294.0 (differential pulse) | Ratio 1.36, so the former bias was $\varepsilon \approx +36\,\%$, within the +10 to +55 % predicted in §11.2.2 |
| $f_{bw}$ / $K_p$ / $K_v$ / $K_i$ | 14.6 Hz / 339,175 / 4,850.6 / 500,000 | 15.0 Hz / 262,520 / 3,679.1 / 500,000 | Gains follow the lower $J$; $K_i$ still at its ceiling (§11.3) |
| Validation / Tier 0 tracking | 0.03° / 0.04° | 0.04° / 0.05° | StaleEnc 0.1 % |
| Tier 0 main harmonic | H36, 14.5, 0.57 rad, max order 108 | H36, 14.3, 0.57 rad, max order 108 | Table reproducible |
| Tier 1 / 2 / 3 (H36) | 14.3 / 15.9 / 11.4 (12 / 30 / 60 RPM) | 14.5 / 15.9 / **44.8** (12 / 30 / **90** RPM) `[IGNORED]` | Ratios to $A_0$: 1.01 / 1.11 / 3.13 |
| $\hat{J}$ tier fit | (complex, overwrote `J_phys`) | **rejected**, ratio 0.05 ($\hat{J}$ = 13.4) | F1, F2 |
| `f_gate` / gated | — | 600 Hz / 0 at every tier | Expected: highest order at 90 RPM is H108 = 162 Hz |
| `diag_fit` / $\tau_{lead}$ | −2 / 0.94 ms | 3 / 0.80 ms | $\tau_{lead}$ from Tier 2 only (F3) |
| Scale | 0.9625 (noise-floor search) | **1.0029** (residual 15.83 → 0.05) | Tier 0 table cancels almost all of H36 at 12 RPM |
| SysID warning | — | Viscous torque = 46 % of net pulse torque | F4 |
| Return to center | — | From −0.180 rev, no timeout | R8 in operation |

#### 11.10.2 Check Against the §11.8 Validation Criterion

| # | Criterion | Result |
| :--- | :--- | :--- |
| 1 | Tier vectors agree across Tiers 0–3 up to 90 RPM | **Not met**: Tiers 0–2 agree within 11 %, Tier 3 is 3.1× |
| 2 | `diag_fit` ≈ 0 | **Not met**: 3 counts, i.e. ≈ 20 % of $A_0$, driven by Tier 2 (+1.6) since Tier 3 is excluded |
| 3 | Tier $\hat{J}$ and pulse $J$ agree, both below 399.8 | **Partly met**: the pulse $J$ (294) is below 399.8 as predicted, but the tier fit is rejected, so the agreement cannot be checked |
| 4 | $\tau_{lead}$ in 0.3–0.7 ms | **Not met**: 0.80 ms, from a single tier |

#### 11.10.3 Findings

*   **F1 — `[IGNORED]` tier still enters the $\hat{J}$ fit (code defect).** In `profileMultiSpeedRipple()`, the outlier test (`tier_outlier`, main harmonic above $1.8\,A_0$) runs in the reconstruction loop, **after** the mean-centered fit and the latency scan. Those only check `tier_dir_ok`. Tier 3 was therefore included in the fit while being excluded from the speed regression and the phase lead. Its large $\vec{U}$ dominates the variance of the centered vectors $\vec{U}'$. If that part of $\vec{U}'$ is not explained by $\vec{A}'$, it pulls $\hat{J}$ toward 0, which is consistent with the ratio of 0.05.
*   **F2 — No noise-floor check on the $\hat{J}$ fit.** The only excitation test is `den_a2 > 1`. With the Tier 0 feedforward active and a residual of only 0.05 counts at 12 RPM, very little cogging-driven acceleration is left in $\vec{A}$, so $\vec{A}'$ can be dominated by the double-difference encoder noise. Noise in the regressor biases a least-squares slope toward 0 (attenuation bias). This is a second possible cause of the low ratio. F1 and F2 cannot be separated with the current log.
*   **F3 — Tier 3 amplitude 3.1× $A_0$ at 90 RPM (cause not identified).** H36 lies at 54 Hz at 90 RPM, above the ≈ 30 Hz crossover. The §11.1 model gives $\hat{T} = T_{res}(1 + \varepsilon S)$ with $|S| \to 1$, so a 3× ratio would need $\varepsilon \approx 2$, which is not plausible after the SysID correction. Also, Tiers 1 and 2 are almost unchanged from §11.0 (1.01 / 1.11 against 0.99 / 1.10) although $J$ dropped by 26 %. This suggests that the inertia term has little weight at those tiers, but that does not explain Tier 3. Candidate causes, which the current log cannot tell apart:
    1. **Feedforward phase error during calibration**: the compensation is applied without phase lead on `getFilteredPosition()`. With a chain delay $\Delta$, the residual is about $2\pi k\omega\Delta \cdot A_0$, i.e. ≈ 0.17 $A_0$ at 54 Hz for $\Delta$ = 0.5 ms. That alone is too small for 3×, unless $\Delta$ is much larger than expected.
    2. **Noise or aliasing in $\vec{A}$ at 90 RPM**, amplified by $J_{phys}$ in the reconstruction $\vec{U} - J\vec{A}$.
    3. **A mechanical resonance** of the rotor/encoder coupling/motor mount near 54 Hz (no wheel mounted during calibration), which would amplify the residual.
    4. **A real speed-dependent ripple on H36**. H36 is 9× the electrical frequency for $P = 4$, so it is not one of the usual Back-EMF orders ($6P$, $12P$ = 24, 48). This makes it less likely, but it is not excluded.
    
    Because Tier 3 was ignored, $\tau_{lead}$ came from Tier 2 alone, and `diag_fit` from Tiers 1–2 only.
*   **F4 — Viscous torque at 46 % of the net pulse torque.** With $T_2$ = 1110 counts ($\max(3.5 \times 310,\ 1.8\,T_1)$, $T_1$ = 617) and $T_C$ = 206, 46 % of the net torque corresponds to $B\omega \approx 416$ counts, i.e. an exit speed of ≈ 17 rad/s ≈ 165 RPM. $B$ is identified between 15 and 45 RPM, so the viscous correction of $J$ extrapolates it by ≈ 3.7×. If friction is not linear in speed over that range, the refined $J$ is biased. The 300 RPM overspeed guard (R5) was not triggered.
*   **F5 — Confirmed in operation.** R3 (gate value correct for decimation 1), R5 (no abort, no retry), R7 (Tier 3 run at full 90 RPM), R8 (centering without timeout) and R9 (FWD+BWD friction, symmetric to within 7 counts; Tier 0 on measured angle, 1.00 rev each way). The Tier 0 table and the scale are trustworthy: the residual drops from 15.83 to 0.05 counts.

#### 11.10.4 Proposed Corrections

| ID | Finding | Correction | Location | Risk |
| :--- | :--- | :--- | :--- | :--- |
| C1 | F1 | Run the outlier test **before** the $\hat{J}$ fit: reconstruct the main harmonic of each tier with $J_{phys}$, flag outlier tiers in a `tier_used[t]` array, and exclude them from the fit, the latency scan, the speed regression and the phase lead. Log the excluded tiers. | `profileMultiSpeedRipple()` | Low, local |
| C2 | F2 | Add a significance test to the $\hat{J}$ fit, computed from the existing sums without new accumulators: standard error $\sigma_{\hat{J}} = \sqrt{\text{res} / ((n-1)\,\text{den\_a2})}$, with $n$ the number of centered points and $\text{res} = \sum |\vec{U}' - \hat{J}\vec{A}'|^2$. Reject with reason `low SNR` if $|\hat{J}| < 3\,\sigma_{\hat{J}}$, and log $\hat{J}/\sigma_{\hat{J}}$. The fit stays diagnostic, as today. | `profileMultiSpeedRipple()` | Low |
| C3 | F3 | Diagnostic log per tier (at least Tier 3) for the main harmonic: FWD and BWD amplitude and phase of the reconstructed vector, plus $|\vec{U}|$, $|J\vec{A}|$ and $|\vec{U} - J\vec{A}|$ separately. This tells apart a large $\vec{U}$ (real residual, resonance or phase error: causes 1, 3, 4) from a large $J\vec{A}$ (noise in $\vec{A}$: cause 2). | `profileMultiSpeedRipple()` | Low, logs only |
| C4 | F4 | Limit the J-pulse exit speed to ≈ 60–90 RPM, so that the viscous correction stays close to the 15–45 RPM range where $B$ is identified. Option: after the $T_1$ pulse, estimate $J$ from $T_1$ alone and size $\Delta\theta$ (or reduce $T_2$) so that the predicted $\omega_{2,out}$ stays below the limit, keeping $T_2 - T_1 \ge 300$. | `runSysId()` Step 2.2 | Medium: changes the identification |
| C5 | F3 | Do not update $\tau_{lead}$ from a single tier: if fewer than two tiers contribute, keep the default (0.8 ms) and log "phase lead: low confidence". | `profileMultiSpeedRipple()` | Low |

**Order**: C1 + C3 + C5 (local, diagnostic) → second hardware run → decide on F3 from the C3 logs → C2 → C4. C4 changes the identification and must be checked against §11.8 criterion 3. No speed model (`speed_delta`, action 9) should be enabled until F3 is understood.

---

### 11.11 In-Hand Validation of `ca1b3f0` and Harmonic Selection Review

#### 11.11.1 In-Hand Result

On the same rig, the wheel felt clearly smoother by hand than with every previous calibration. This is a subjective test, not a measurement. Anticogging was confirmed active on the board after the run (`cogging` = 1, A/B test with `cogging` = 0 / 1).

This is consistent with the calibration log: the Tier 0 table cancels almost all of H36 (scale residual 15.83 → 0.05, scale 1.0029). The likely reason for the improvement over §11.0 is R9 (Tier 0 window on measured angle, FWD+BWD friction). F3 has no effect in operation, because `speed_delta` stays at 0 and $\tau_{lead}$ (0.80 ms) equals the default value.

Read-back checks for future runs:

| Command | Expected | Meaning |
| :--- | :--- | :--- |
| `cogging` | `1` | `cogging_enabled` set by `calibrateScale()` and saved to Flash |
| `coggingScale` | ≈ `scale × 10000` | Scale saved to Flash |
| `acttrq` (3rd field) | varies when the wheel is turned slowly | `last_anticogging_torque`, the compensation actually applied |

If `acttrq` stays at 0 with `cogging` = 1, check `motorEnabledRequested` and that the driver state is `Running`.

#### 11.11.2 Anticogging Isolation During Calibration (Verified in Code)

The run-time anticogging cannot bias the calibration:

*   **State guard**: during `calibrator.run()`, the state stays `CoggingCalibration` (`allowStateChange = false`), so `isCalibrationInProgress()` returns `true`. `applyTorqueWithAnticogging()` returns immediately in that state, the 4 kHz `TMCENC` loop does not call it, and `Axis` sends no FFB torque.
*   **Table cleared**: `clearCoggingTable()` zeroes the harmonics and sets `cogging_enabled = false` before any measurement.
*   **Direct torque path**: every calibration command goes through `applySafeTorque()` → `setFluxTorque(0, pwr)`, without anticogging.
*   **Intentional feedforward only**: `profileMultiSpeedRipple()` (Tier 0 table, scale 1.0) and `calibrateScale()` (scale 0.0 / 1.0) add the table being built, computed locally, without phase lead, velocity filter or `speed_delta`.
*   **Exit**: on success, `calibrateScale()` sets `cogging_enabled = true`. On abort, the table stays empty and `cogging_enabled = false` is already in Flash, so anticogging stays off until a new calibration succeeds.

#### 11.11.3 Harmonic Selection Lower Bound ($k_{min}$)

`extractHarmonics()` selects the top 20 orders with $k \ge k_{min} = \text{clip}(P, 4, 11)$. For the reference servo ($P = 4$), $k_{min} = 4$: H4 and H8 (electrical $1\times$ and $2\times$, ADC offset and phase gain mismatch) are already candidates, and only H1–H3 are excluded.

| Order | Likely origin | Risk if compensated |
| :--- | :--- | :--- |
| H1 | Rotor eccentricity, encoder/shaft runout; wheel imbalance only if a wheel is mounted | On the reference rig the calibration is always run **without the wheel**, so H1 is motor/encoder-intrinsic. Still excluded: a user calibrating with a wheel would store a wheel-dependent term. **Keep excluded.** |
| H2 | Rotor magnetic asymmetry, encoder eccentricity | Motor-related in principle, but usually small and may also come from the encoder mounting |
| H3 | Rare on this motor type | Usually negligible |

Measurement is not the issue: the 1 rev FWD + 1 rev BWD window is integer-periodic for H1 and H2, so there is no spectral leakage. The issues are physical meaning and coupling with the rest of the pipeline:

*   **`main_h` hijack**: `main_h` is the largest selected amplitude. If H1 or H2 (eccentricity, or wheel imbalance when a wheel is mounted) exceeds H36, then `profileMultiSpeedRipple()`, $\tau_{lead}$ and the `calibrateScale()` projection all run on a non-cogging harmonic, and the scale becomes wrong.
*   **Configuration dependence (general case only)**: the table is saved per motor. On the reference rig the calibration is run without the wheel, so this does not apply there; but a user calibrating with a wheel mounted would get an H1/H2 component valid only for that wheel.
*   **Inconsistent bound for high pole counts**: for $P = 50$ (hybrid steppers), $\text{clip}(P, 4, 11)$ gives 11, whereas the electrical ripple starts at H50. The bound only rejects the low orders H1–H3, so the $P$ dependence adds nothing. No effect on the reference servo.

#### 11.11.4 Proposed Improvements

| ID | Topic | Improvement | Location | Risk |
| :--- | :--- | :--- | :--- | :--- |
| C6 | §11.11.3 | Diagnostic log of the amplitudes H1–H7 (FWD/BWD complex average) in `extractHarmonics()`, next to the selected table. Today only H1 is reported, and only above 5000. | `extractHarmonics()` | Low, logs only |
| C7 | §11.11.3 | Pick `main_h` among orders $k \ge 4$ only, independently of $k_{min}$, so the speed tiers, $\tau_{lead}$ and the scale projection always run on a cogging order. Required before C8. | `extractHarmonics()` | Low |
| C8 | §11.11.3 | Only if C6 shows a stable H2 over two calibrations: lower the bound to $k_{min} = 2$ (H1 stays excluded). Otherwise keep $k_{min} = 4$. | `extractHarmonics()` | Medium: changes the table |
| C9 | §11.11.3 | Replace $\text{clip}(P, 4, 11)$ with a constant $k_{min}$ (4, or 2 after C8), since the bound only serves to reject H1–H3. | `extractHarmonics()` | Low, no effect for $P \le 4$ |

**Order**: C6 together with C1 + C3 + C5 (second hardware run) → C7 + C9 → C8 only if C6 justifies it. Until then, keep $k_{min} = 4$ on the reference servo: the in-hand result is already very good.

---

### 11.12 Second Hardware Run with C1/C3/C5/C6 (`2e028ef`)

Same rig and settings as §11.10. The calibration ran to the end; table and scale saved to Flash.

#### 11.12.1 Log Summary

| Quantity | §11.10 (`ca1b3f0`) | `2e028ef` | Comment |
| :--- | :--- | :--- | :--- |
| Breakout | 310 | 260 | −16 % |
| $T_C$ / $B_{phys}$ | 206 / 24.01 | 201 / 22.51 | Stable |
| $J$ (scaled) | 294.0 | **380.5** | **+29 %** between two runs on the same rig (G4) |
| Viscous share of J pulse | 46 % | 41 % | F4 still present |
| Tier 0 main harmonic | H36, 14.3, 0.57 rad | H36, 14.4, 0.57 rad | Table reproducible |
| Low orders (C6) | — | H1 = 1.5, H2 = 0.3, H3 = 0.4, **H4 = 6.2**, H5 = 0.2, H6 = 0.8, H7 = 0.3 | G1 |
| Tier 1 / 2 / 3 (H36) | 14.5 / 15.9 / 44.8 | 13.9 / 15.3 / 34.5 | Tier 3 excluded by C1 |
| $\hat{J}$ tier fit | rejected, ratio 0.05 | **rejected, ratio 0.06** | G2 |
| $\tau_{lead}$ | 0.80 ms (Tier 2 only) | 0.80 ms (default, C5: 0 tiers) | G3 |
| Scale | 1.0029 (15.83 → 0.05) | 1.0023 (15.39 → 0.04) | Reproducible |

Per-direction H36 diagnostic (C3; some values were lost to log truncation, see G5):

| Tier | Dir | $A$ | phase | $\lvert U\rvert$ | $\lvert JA\rvert$ | $\lvert U-JA\rvert$ |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 (12 RPM) | FWD | 13.8 | 0.68 | 1.8 | 1.0 | 1.7 |
| 1 | BWD | 14.1 | 0.46 | 1.8 | 0.5 | ≈ 1.6 (truncated) |
| 2 (30 RPM) | FWD | 16.3 | 0.80 | 4.4 | 1.4 | 4.0 |
| 2 | BWD | 14.2 | −0.29 | 4.0 | **10.9** | ≈ 12 (truncated) |
| 3 (90 RPM) | FWD | 11.9 | 0.65 | 6.8 | 5.8 | 2.7 |
| 3 | BWD | **57.1** | 1.11 | 17.1 | **32.4** | ≈ 45 (truncated) |

The truncated $\lvert U-JA\rvert$ values are reconstructed from $\lvert A_{tot} - A_0\rvert$ (base 14.4 at 0.57 rad).

#### 11.12.2 Findings

*   **G1 — No H2 to compensate; H4 is real.** H1 and H2 are at the noise floor (calibration run without the wheel, so these values are the motor/encoder eccentricity alone), so C8 is not justified: $k_{min}$ stays at 4. H4 (electrical $1\times$, current-sensing offset) is the second-largest low order at 6.2, already inside the table.
*   **G2 — F1 was not the (only) cause of the rejected $\hat{J}$.** With Tier 3 excluded, the ratio is still 0.06. The fit then relied on Tiers 1–2 only, i.e. one centered point per $(d, k)$ group, and Tier 2 BWD carries a large $\vec{A}$ ($\lvert JA\rvert$ = 10.9 against $\lvert U\rvert$ = 4.0) that $\vec{U}$ does not follow. That point dominates `den_a2` and pulls $\hat{J}$ toward 0: same mechanism as F1, but from a direction-specific pass instead of a whole tier.
*   **G3 — F3 is a BWD-only anomaly, driven by $\vec{A}$ (cause 2 of F3 or a mechanical cause, not a speed model).** At 90 RPM, FWD is consistent with $A_0$ (11.9, $\lvert U-JA\rvert$ = 2.7), while BWD reaches 57.1 with $\lvert JA\rvert > \lvert U\rvert$. The same pattern starts at 30 RPM BWD. An acceleration component that the commanded torque does not explain, and that appears in one direction only, points to a measurement artifact in $\vec{A}$ or a direction-dependent mechanical effect (encoder coupling, motor mount, resonance excited only in BWD; no wheel is mounted during calibration), not to a speed-dependent cogging ripple. The $\lvert JA\rvert$ growth (×3 from 30 to 90 RPM BWD) does not follow the $\omega^2$ law expected from a static encoder interpolation error. Causes 1 (delay) and 4 (real speed ripple) would affect both directions and are therefore unlikely. **`speed_delta` must stay at 0.**
*   **G4 — $J$ from the differential pulse is not reproducible** (294 → 380, +29 %), with a 41–46 % viscous share. This supports C4. It does not affect the saved table (Tier 0 and the scale do not use $J$ beyond the causal inertia term at 3 RPM).
*   **G5 — Firmware defect in `broadcastLog()`.** `vsnprintf()` returns the untruncated length. For lines longer than the 112-byte message capacity, `snprintf(buf + 2 + len, sizeof(buf) - len - 2, ...)` was called with a pointer past the buffer and a negative size converted to `size_t`: **out-of-bounds stack write**. The C3 lines (≈ 150 characters) triggered it on every tier, which is why they appear truncated without their `",0)` suffix.
*   **Phase data**: $\varphi_{FWD} - \varphi_{BWD}$ is +0.22 rad at Tier 1 and +1.09 rad at Tier 2, i.e. the opposite sign to what the $\tau_{lead}$ estimator accepts (half-difference $> 0$), and the implied delays (≈ 2.4 ms and ≈ 4.8 ms) are not constant. The phase difference is therefore not explained by a pure delay; Tier 2 is contaminated by its BWD pass anyway. Keeping the 0.80 ms default (C5) is correct.

#### 11.12.3 Changes in This Revision

| ID | Finding | Change | Effect on the saved table |
| :--- | :--- | :--- | :--- |
| G5 fix | G5 | `broadcastLog()`: buffer 160 bytes, returned length clamped to the message capacity before writing the suffix | None |
| C1b | G2, G3 | Outlier test per **(tier, direction)** on the residual vector $\lvert U - J_{phys}A\rvert > 0.5\,A_0$ of the main harmonic (healthy passes ≈ 2–4, Tier 2 BWD ≈ 12, Tier 3 BWD ≈ 45 for $A_0$ = 14.4). Excluded passes are removed from the $\hat{J}$ fit and the latency scan; the speed regression and the phase lead need both directions, so they skip the whole tier. | None (`speed_delta` = 0; $\tau_{lead}$ needs ≥ 2 tiers) |
| C2 | §11.10 F2 | $\hat{J}$ significance test from existing sums: $\text{res} = \sum\lvert U'\rvert^2 - \text{num}^2/\text{den}$, $\text{dof} = 2n_{pts} - 2n_{groups} - 1$, $\sigma_{\hat{J}} = \sqrt{\text{res}/(\text{dof}\cdot\text{den})}$; reject with `low SNR` if $\lvert\hat{J}\rvert < 3\sigma_{\hat{J}}$ | None (fit stays diagnostic) |
| C3b | G5 | One diagnostic line per direction (`T<n> FWD/BWD H<k>: A, ph, |U|, |JA|, |U-JA|`), with `[EXCL]` when the pass is excluded by C1b | None |
| C10 | G3 | Per-pass tracking stats over the measurement window: `MaxErr`, `MaxIq`, `StaleEnc` for each tier and direction, to tie a bad BWD pass to tracking or encoder staleness | None |
| C11 | Phase data | Delay diagnostic per tier: $\tau = (\varphi_{FWD} - \varphi_{BWD}) / (2\,\omega_k)$, logged for every tier, including Tier 1 | None |
| C7 | §11.11.3 | `main_h` chosen among orders $k \ge 4$ only | None for this rig (H36) |
| C9 | §11.11.3, G1 | $k_{min}$ = 4 (constant) instead of $\text{clip}(P, 4, 11)$ | None for $P \le 4$ |
| C12 | G3 | Identical stabilized start/stop sequence for every tier pass, see §11.12.4 | None on the Tier 0 table and scale; changes only the Step 4.2 diagnostic data |

#### 11.12.4 C12 — Stabilized Pass Sequence (Step 4.2)

**Motivation.** In the second run the anomaly appears in BWD only and grows with speed (Tier 2 BWD, then Tier 3 BWD). The previous pass start-up was asymmetric between directions and harsh at high speed:

| Issue in the previous sequence | Effect |
| :--- | :--- |
| Fixed 150 ms torque-off coast between passes | At 90 RPM the coast-down takes ≈ 100–150 ms ($(T_C + B\omega)/J \approx 413/3.8 \approx 108$ rad/s²). A BWD pass can start while the rotor still turns FWD, i.e. a real reversal. A FWD pass always follows the slower BWD pass of the previous tier, so **the two directions do not start from the same state**, and the BWD start gets worse with tier speed. |
| `ctrl.reset(v_target)` on a rotor at rest | The velocity EMA collapses to the real velocity within ≈ 1 ms, so the velocity term becomes $K_v v_{target}$: ≈ 7,080 counts at 90 RPM (limit 7,771), ≈ 2,360 at 30 RPM. A near-saturated velocity step that can excite the encoder coupling, the motor mount or the shaft hub. |
| Fixed 600 ms warm-up | The slow position-loop mode ($K_i/K_p \approx 1.5\ \text{s}^{-1}$, ≈ 0.65 s) has not decayed after a saturated start when the measurement begins. |

**New sequence**, applied identically before FWD and before BWD, so every pass has the same history:

| Phase | Reference | Exit condition |
| :--- | :--- | :--- |
| `HoldStart` | $v_{ref} = 0$, position held | $\lvert v\rvert_{EMA, 20\,ms} < 0.5$ RPM for 100 ms (timeout 1.5 s, flagged `HOLD TO`) |
| `Ramp` | $v_{ref}$ ramps to $v_{target}$ at $a_{ramp}$ | $\lvert v_{ref}\rvert = v_{target}$ |
| `Settle` | $v_{ref} = v_{target}$ | After ≥ 300 ms: $\lvert \bar{e}_{pos}\rvert < 0.1°$ **and** $\lvert \bar{e}_{vel}\rvert < 5\,\%\ v_{target}$ for 200 ms (EMA 100 ms, averages out cogging ripple); timeout 3 s, flagged `TIMEOUT` |
| `Measure` | $v_{ref} = v_{target}$ | 1.0 rev of measured angle (unchanged) |
| `RampDown` | $v_{ref}$ ramps to 0 at $a_{ramp}$ | $v_{ref} = 0$ |
| `HoldEnd` | $v_{ref} = 0$ | Same as `HoldStart` |

Then torque off and a 50 ms pause (instead of 150 ms of uncontrolled coast).

*   **Ramp acceleration**: $a_{ramp} = \min(v_{target}/0.3\,\text{s},\ a_{torque})$, floored at $v_{target}/2\,\text{s}$, with $a_{torque} = 0.3\,(\text{budget} - T_C - \sum A_k)/J_{phys}$, i.e. $J a$ uses at most 30 % of the remaining torque budget (same budget as the Tier 3 headroom check). On the reference rig the 0.3 s ramp is the active limit at every tier.
*   **Feedforward**: Coulomb (blended through zero below 0.5 RPM, so the hold phases do not get a ±$T_C$ step) + viscous on $v_{ref}$ + **inertia $J_{phys}\,a_{ref}$** during the ramps. During `Measure` $v_{ref} = v_{target}$ and $a_{ref} = 0$: the feedforward is identical to the previous one, so the measured $\vec{U}$ and $\vec{A}$ have the same meaning as before.
*   **Controller**: `ctrl.reset(0)` at rest, so no velocity step. The cascade starts in position hold at the current position.
*   **Cost**: per pass ≈ 0.1–0.2 s hold + 0.3 s ramp + 0.3–0.5 s settle (replacing the 0.6 s warm-up) + 0.3 s ramp-down + 0.1 s hold. About +0.5 s per pass, +3 s for the six passes.
*   **Log (C10 extended)**: `Tier n FWD/BWD pass -> Settle:<ms> [(TIMEOUT)] [(HOLD TO)] | MaxErr | MaxIq | StaleEnc`. The settle time itself is a diagnostic: a BWD pass that settles much later than its FWD pass points to a direction-dependent mechanical or encoder effect.

**How to read the third run:**

*   BWD anomaly gone (Tier 2/3 BWD close to FWD, $\lvert U-JA\rvert$ of a few counts): the start-up transient was the cause. Then check that the $\hat{J}$ fit passes C2 and that $\tau_{lead}$ gets at least two tiers.
*   BWD anomaly still present with a clean, symmetric start-up and similar settle times: the cause is in the encoder path or in the mechanics, not in the sequence. Use the C10 stats (`MaxErr`, `StaleEnc` per direction) to decide.

#### 11.12.5 C12b — Adaptive Stabilization Thresholds

The fixed C12 thresholds (0.5 RPM, 0.1°, 5 %, 20/100 ms EMA) suit the reference rig but can fail elsewhere:

| Setup | Failure with fixed thresholds |
| :--- | :--- |
| Coarse encoder (e.g. 4,096 CPR: 1 count = 0.088°) | One-count dithering at standstill and in tracking exceeds 0.1°: `Settle` never validates → systematic `TIMEOUT` |
| Slow encoder (update period > PID period, e.g. SPI/BiSS at 1 kHz with a 4 kHz loop) | Stale samples give a velocity made of zeros and bursts: the 20 ms hold EMA jumps, the position error has a sawtooth $v\,(T_e - T_{pid})$ |
| Small, very reactive motor (low $J$, low $K_p$, large relative cogging) | Residual cogging ripple in the tracking error is large and at low frequency (low order × low speed): the 100 ms EMA does not average it out |

**Rule**: every threshold is $\max(\text{reference value},\ \text{adaptive term})$. The adaptive terms only take over when the setup needs it; the reference values are the C12 values, so **the reference rig keeps exactly the C12 behaviour**. The adaptive tolerances are capped (2°, 25 % of $v_{target}$) so a bad setup is flagged by a timeout rather than accepted with a meaningless criterion.

| Threshold | Reference | Adaptive term | Cap |
| :--- | :--- | :--- | :--- |
| Hold EMA $\tau_h$ | 20 ms | $4\,T_e$ | — |
| Standstill velocity | 0.5 RPM | 3 counts / $\tau_h$ | — |
| Hold stable time | 100 ms | $5\,\tau_h$ | — |
| Hold timeout | 1.5 s | 10 × hold stable time | — |
| Settle EMA $\tau_s$ | 100 ms | $8\,T_e$ | — |
| Position tolerance | 0.1° | $\max(3\ \text{counts},\ 2(x_{cog}g_{cog} + x_{enc}g_{enc}))$ | 2° |
| Velocity tolerance | 5 % $v_{target}$ | $\max(3\ \text{counts}/\tau_s,\ 2(\omega_{cog}x_{cog}g_{cog} + 2\pi f_e x_{enc} g_{enc}))$ | 25 % $v_{target}$ |
| Settle stable time | 200 ms | $2\,\tau_s$ | — |
| Settle timeout | 3 s | $300\ \text{ms} + \text{stable time} + 3\,K_p/K_i$ | 10 s |

With:

*   $T_e$: encoder update period, estimated online from the fraction of fresh samples (non-zero position delta), counted only while $\lvert v_{ref}\rvert\,T_{pid} \ge 2$ counts so a zero delta means a stale sample and not a resolution limit. Clamped to $[T_{pid}, 16\,T_{pid}]$, carried from pass to pass, and refined during each ramp before the settle thresholds are computed. $f_e = 1/T_e$.
*   $x_{cog} = 0.5\,A_0 / \max(K_p,\ K_v\omega_{cog},\ 2\pi J\omega_{cog}^2)$: expected peak tracking ripple from the main harmonic, assuming 50 % of $A_0$ left after the Tier 0 feedforward, with the closed-loop disturbance stiffness approximated by the dominant term; $\omega_{cog} = 2\pi k_{main} v_{target}$.
*   $x_{enc} = v_{target}\,(T_e - T_{pid})$: stale-encoder sawtooth, zero when the encoder is fresh every PID step.
*   $g = 1/\sqrt{1 + (2\pi\tau_s f)^2}$: attenuation of a ripple at frequency $f$ by the settle EMA.
*   $3\,K_p/K_i$: three time constants of the slow integrator mode of the cascade.

**Check on the reference rig** (4,194,304 CPR, 4 kHz, decimation 1, StaleEnc ≈ 0.1 %, $J$ = 3.805, $K_p$ = 326,842, $K_v$ = 4,720, $K_i$ = 500,000, H36 = 14.4):

| Threshold | Adaptive term | Retained |
| :--- | :--- | :--- |
| $\tau_h$ / $\tau_s$ | 1.0 ms / 2.0 ms ($T_e \approx T_{pid}$ = 0.25 ms) | 20 ms / 100 ms (reference) |
| Standstill | $3.6\times10^{-5}$ turn/s ≈ 0.002 RPM | 0.5 RPM (reference) |
| Position, Tier 1 (H36 at 7.2 Hz) | $x_{cog}$ = 0.008°, $g_{cog}$ = 0.22 → 0.0035° | 0.1° (reference) |
| Position, Tier 3 (H36 at 54 Hz) | stiffness $2\pi J\omega^2$ = 2.75 M → $x_{cog}$ = 0.001°, $g_{cog}$ = 0.03 | 0.1° (reference) |
| Velocity, Tier 1 | $4.3\times10^{-4}$ turn/s ≈ 0.2 % | 5 % (reference) |
| Settle timeout | 300 + 200 + 3 × 654 ms = 2.46 s | 3 s (reference) |

Every `max()` returns the reference value: C12b changes nothing on this rig. The new log line `T<n> FWD/BWD thr -> Err<… | dV<…% | EMA:…ms | EncUpd:…ms` shows the effective thresholds per pass; on the reference rig it must read `Err<0.100 deg | dV<5% | EMA:100ms | EncUpd:0.25ms`.

**Example, coarse encoder**: 4,096 CPR gives a position tolerance of 3 counts = 0.26° instead of 0.1°. **Example, slow encoder** at 1 kHz with a 4 kHz loop ($T_e$ = 1 ms): hold EMA stays 20 ms (≥ 4 ms), settle EMA stays 100 ms (≥ 8 ms), and the 0.75 ms sawtooth at 90 RPM (0.4° peak at 1 kHz) is attenuated by $g$ ≈ 0.0016, so the tolerances stay at the reference unless the encoder is much slower.

#### 11.12.6 Next Steps

1.  Third run with this revision (C1b, C2, C3b, C7, C9, C10, C11, C12, C12b). Check that the `thr` lines show the reference thresholds. Check: complete log lines (G5), C10/C12 stats of Tier 2/3 BWD versus FWD (settle time, `MaxErr`, `StaleEnc`), whether the $\hat{J}$ fit passes C2 and lands near $J_{phys}$.
2.  If Tier 3 BWD shows higher `MaxErr` or `StaleEnc` than FWD, investigate the encoder path in BWD (BiSS frame timing, direction-dependent interpolation). If tracking is equal in both directions, suspect the mechanics: the calibration already runs without the wheel, so check the encoder coupling/mount (play or flexibility seen only in BWD), the motor fixing, and the shaft hub/adapter left on the shaft.
3.  C4 (J pulse exit speed ≤ 60–90 RPM), justified by G4.
4.  C8 is dropped for this rig (G1).

---

### 11.13 Third Hardware Run (`a1cdc65`) and Follow-up Changes

Same rig and settings. Table and scale saved to Flash. In-hand feeling reported as **worse (more noise)** than after the second run.

#### 11.13.1 Log Summary

| Quantity | 2nd run (`2e028ef`) | 3rd run (`a1cdc65`) | Comment |
| :--- | :--- | :--- | :--- |
| $J$ / $B_{phys}$ / $T_C$ | 380.5 / 22.51 / 201 | 374.6 / 22.90 / 202 | Stable |
| Tier 0 main harmonic | H36, 14.4, 0.57 rad | H36, 14.3, 0.58 rad | Table reproducible |
| Low orders | H1 1.5, H2 0.3, H4 6.2 | H1 1.1, H2 0.4, H4 5.7 | Unchanged |
| `k_min` | 4 | 4 | C9 has no effect for $P = 4$: `clip(4, 4, 11)` was already 4 |
| Tier 1 / 2 / 3 H36 (FWD, BWD) | 13.8, 14.1 / 16.3, 14.2 / 11.9, **57.1** | 14.6, 14.8 / 17.5, 18.0 / 25.4, 25.0 | **BWD anomaly gone (C12)** |
| Settle / thresholds | — | 300 ms everywhere, reference thresholds | C12/C12b behave as designed |
| C11 $\varphi_F - \varphi_B$ | 0.22 / 1.09 rad | 0.25 / 0.40 / 0.63 rad | Now monotonic with speed |
| $\hat{J}$ fit | rejected | 153 (ratio 0.41, latency at the 500 µs scan limit) | Tiers 1–2 only; not trusted |
| $\tau_{lead}$ | default 0.80 ms | default 0.80 ms | 0 tiers accepted (sign issue, H1) |
| **Scale** | 1.0023 (residual at 1.0: 0.04) | **1.0424** (residual at 1.0: **0.63**) | Only material change in the saved data |

#### 11.13.2 Findings

*   **H1 — The noise is not caused by `k_min`.** The table, `speed_delta` (0) and $\tau_{lead}$ (0.80 ms) are the same as in the second run, and the run-time code is unchanged. Only the scale differs (+4 %, i.e. ≈ 0.6 count over-compensation on H36). The scale step still used the old start-up (velocity step, fixed 600 ms warm-up, 150 ms coast) that C12 removed from the tiers, which can explain a residual at scale 1.0 fifteen times larger than in the two previous runs. Quick A/B without recalibrating: `coggingScale` 10000 vs 10424, and `cogging` 0 vs 1 to confirm that the noise comes from the compensation at all.
*   **H2 — The start-up transient was the cause of the BWD anomaly (G3).** With identical, stabilized start-up, FWD and BWD agree at every tier. The remaining speed dependence is symmetric: 1.03 / 1.24 / 1.76 × $A_0$ at 12 / 30 / 90 RPM.
*   **H3 — The former $\tau_{lead}$ estimator had the wrong sign.** It accepted only $\tfrac12(\varphi_B - \varphi_F) > 0$, whereas a chain delay gives $\varphi_F - \varphi_B = +2\omega_k D$ (C11). It also ignored the speed-independent FWD/BWD offset. On the 3rd run a line $\varphi_F - \varphi_B = c + 2\omega_k\tau$ through the three tiers gives $c \approx 0.22$ rad and $\tau \approx 0.61$ ms.
*   **H4 — The speed dependence is measured but neither stored nor used.** `profileMultiSpeedRipple()` computes the regression (`diag_fit`, 7 counts on the 3rd run) but forces `speed_delta = 0` for every harmonic (Action 9, kept until F3 was understood). The run-time code supports it (`dyn_amp = A0 + speed_delta·S(ω)`) and `speed_delta` is stored in the Flash table, but it is always 0. In addition, **`cogging_phase_lead_time` is not saved to Flash**: `saveCoggingTable()` / `restoreFlash()` only store the table, `cogging_enabled` and `cogging_scale`, so the calibrated $\tau_{lead}$ is lost at reboot and reverts to the 0.8 ms default.

#### 11.13.3 Changes in This Revision

| ID | Finding | Change | Effect on saved data |
| :--- | :--- | :--- | :--- |
| C13 | H1 | `calibrateScale()` uses the stabilized pass of the tiers. The C12/C12b sequence is factored into `runStabilizedPass()` (+ `initPassContext()`), shared by Step 4.2 and Step 4.5; the encoder update-period estimate is carried from pass to pass. The scale residual is unchanged ($u_{aligned} - J\alpha$ on the main harmonic, 2/N, projected on the table phase), now logged per direction with per-pass settle/tracking stats. **Free placement kept**: no pull-back toward 1.0, only the former [0, 1.5] bound. | Scale |
| C1c | H2 | Speed-relative outlier limits, using the run-time speed factor $S(\omega) = \omega/(\omega + \omega_c)$ ($\omega_c$ = 36 RPM): pre-fit residual limit $\lvert U - J_{phys}A\rvert < A_0(0.5 + S)$ (0.75 / 0.95 / 1.21 × $A_0$ at 12 / 30 / 90 RPM, formerly 0.5); post-fit amplitude bound $A_0(1.3 + S)$ (formerly 1.8). | Indirect: tiers used for $\tau_{lead}$ |
| C14 | H3 | $\tau_{lead}$ = slope of a least-squares line $\varphi_F - \varphi_B = c + 2\omega_k\tau$ over the tiers accepted in both directions (≥ 2 tiers, below `f_gate`); accepted if 0.1–1.5 ms, otherwise default kept. Log: `Phase lead fit: tau, offset, tiers`. | $\tau_{lead}$ (RAM only, see H4) |

**Expected effect with the 3rd-run numbers**: C1c accepts Tier 3 BWD ($\lvert U - J_{phys}A\rvert$ = 14.9 < 17.4) but **still rejects Tier 3 FWD** (36.5): that pass carries a large measured acceleration ($\lvert J_{eff}A\rvert$ = 18.7 FWD vs 5.9 BWD), so its residual with $J_{phys}$ is large even though the reconstructed amplitudes agree (25.4 / 25.0). Tier 3 therefore stays out of the regression and of $\tau_{lead}$ on that data, and C14 would fit Tiers 1–2 only: $\tau \approx 1.1$ ms, $c \approx 0.15$ rad. With only two points this value is sensitive to noise; check it against the three-tier value (≈ 0.6 ms) on the next run.

#### 11.13.4 Not Changed (Proposed)

1.  **Persist $\tau_{lead}$** (H4, detailed in §11.13.5). Without it, C14 only affects the current power cycle.
2.  **Enable `speed_delta`** (H4): the cause of F3 is now identified (start-up transient) and the speed dependence is symmetric. Before enabling, apply the R6 re-basing ($A_0' = A_0 - \delta S_0$) and check that `diag_fit` is reproducible over two runs.
3.  **Tier 3 FWD acceleration**: the FWD/BWD asymmetry in $\lvert A\rvert$ at 90 RPM (×3) is not explained. Compare `MaxErr`/`MaxIq` of the two passes on the next run before relaxing C1c further.

#### 11.13.5 $\tau_{lead}$ Not Persisted Across Reboots (C15, Implemented after the 5th run)

> **Status:** implemented as specified below, with two deviations: the stored range is 0–1500 µs (0 = lead off, so an A/B test without lead survives a reboot; erased cell `0xFFFF` still falls back to 0.8 ms), and a `coggingLead` command (µs, get/set, RAM, persisted by `save`) is added. `clearCoggingTable()` resets $\tau_{lead}$ to 0.8 ms. The user chose to persist before C16.

**Observed behaviour.** `cogging_phase_lead_time` is a RAM member of `TMC4671` (`TMC4671.h`, default `0.0008f`). The calibration writes it, and the run-time code uses it (`applyTorqueWithAnticogging()`), but it is never written to or read from Flash. After a reboot it is back to 0.8 ms, whatever the calibration found. §2 already states "*kept in RAM and defaults to 0.8 ms on reboot*", but only as a description, without a reason.

**Bug or design?** Most likely an omission, not a design choice:

*   Commit `3639b7c` added `cogging_phase_lead_time` as a RAM member, together with `speed_delta`. `speed_delta` is persisted only because it reuses the former 2-byte padding of the `Harmonic` struct, which is written with the Flash cogging table.
*   No commit added a Flash address for $\tau_{lead}$, unlike the scale (`ADR_TMC1_COGGING_SCALE`). `saveCoggingTable()`, `saveFlash()` and `restoreFlash()` only handle the table, `cogging_enabled` and `cogging_scale`.
*   No commit message or document gives a reason for keeping it in RAM only.

**Why it had no effect so far.** On every hardware run the former estimator retained no tier or a single tier (wrong sign, §11.13.2 H3), so the calibrated value was always the 0.8 ms default: losing it at reboot changed nothing. With C14 a calibrated value different from 0.8 ms can be retained; it then applies until the next power cycle only. **Consequence for in-hand tests**: the feel right after a calibration can differ from the feel after a reboot. Compare after a reboot, or note the `PhaseLead` value printed in the calibration log.

**Proposed fix (C15, not implemented).** The EEPROM map is generated: edit `Firmware/scripts/memory_map.csv` and regenerate `eeprom_addresses.h` / `eeprom_addresses.c` with `Firmware/scripts/generate_memory.py`; the generated files must not be edited by hand (header: "*DO NOT EDIT THIS DIRECTLY*").

| Step | Change |
| :--- | :--- |
| 1. Address map | Add `ADR_TMC1_COGGING_LEAD` = `0x32F`, `ADR_TMC2_COGGING_LEAD` = `0x36F`, `ADR_TMC3_COGGING_LEAD` = `0x3AF` to `memory_map.csv`, right after each `*_COGGING_SCALE` (`0x32E` / `0x36E` / `0x3AE`). These addresses are currently free: the next used ones are `0x341` (AXIS2), `0x381` (AXIS3) and `0x3C0` (RMD1). Flag both `VirtAddVarTab` and `exportableFlashAddresses` like the scale, then regenerate (`NB_OF_VAR` and `NB_EXPORTABLE_ADR` +3). |
| 2. `TMC4671FlashAddrs` | Add `uint16_t coggingLead = ADR_TMC1_COGGING_LEAD;` under `#ifdef COGGING_TABLE_FLASH_START_ADDRESS`, next to `coggingScale`. |
| 3. `TMC4671::setAddress()` | The per-instance initializers only list the fields up to `*_COGGING_CAL` and rely on the defaults for the rest, so `coggingScale` already falls back to the **TMC1** address for instances 2 and 3 (existing latent issue). Set `coggingScale` **and** `coggingLead` explicitly per instance. |
| 4. Save | In `saveCoggingTable()` and `saveFlash()`: `Flash_Write(flashAddrs.coggingLead, (uint16_t)roundf(clip(tau, 0, 0.0015f) * 1e6f))`, i.e. microseconds on 16 bits (0–1500). |
| 5. Restore | In `restoreFlash()`: if `Flash_Read()` succeeds and the value is in 100–1500 µs, set `cogging_phase_lead_time = value * 1e-6f`; otherwise keep the 0.8 ms default (boards flashed before C15, erased cell `0xFFFF`). |
| 6. Command | Optional: make `coggingTable` / a `coggingLead` command able to set it, and save it with the scale. |

**Risk.** Low for TMC1. The address map is shared by all modules and exported by the configurator (`exportableFlashAddresses`), so the change must go through the CSV and the generator, and the configurator export/import must tolerate the three new addresses. Step 3 also fixes the scale address of instances 2 and 3, which changes where their scale is stored: boards that used a second TMC4671 with anticogging would lose their stored scale once (recalibrate).

**Prerequisite.** Persist $\tau_{lead}$ only once its estimate is reliable (§11.14.3, C16). Otherwise C15 would store fit noise permanently instead of losing it at reboot.

---

### 11.14 Fourth Hardware Run (`2d070b6`) and Tier/Phase-Lead Proposal

Same rig and settings. Table and scale saved to Flash. Screenshots of the table viewer (PREV = previous table, NEW = this run) are attached to the run notes.

#### 11.14.1 Log and Table Summary

| Quantity | 3rd run (`a1cdc65`) | 4th run (`2d070b6`) | Comment |
| :--- | :--- | :--- | :--- |
| Breakout | 235 | 360 | Varies between runs (position, temperature); no effect on the table |
| $J$ / $B_{phys}$ / $T_C$ | 374.6 / 22.90 / 202 | **318.9** / 24.12 / 207 | $J$ spread over four runs: 294–381 (±13 %), F4/G4 still open (viscous share 43 %) |
| Tier 0 main harmonic | H36, 14.3, 0.58 rad | H36, 14.3, 0.57 rad | Table reproducible |
| Low orders | H4 5.7 | H4 7.7 | H1–H3 at noise level |
| Tier 1 / 2 H36 (FWD, BWD) | 14.6, 14.8 / 17.5, 18.0 | 14.7, 14.8 / 15.7, 15.4 | Healthy, directions agree |
| Ratio to $A_0$ (T1 / T2) | 1.03 / 1.24 | 1.03 / 1.08 | **Speed dependence not reproducible** (`diag_fit` 7 → 3) |
| Tier 3 H36 (FWD, BWD) | 25.4, 25.0 | **64.9**, 28.4 | Erratic, see I3 |
| $\hat{J}$ fit | 153 (ratio 0.41) | rejected (ratio 0.03) | Not usable |
| $\tau_{lead}$ | default 0.80 ms | **0.31 ms** (C14, 2 tiers) | Fit noise, see I4 |
| Scale residual at 1.0 (FWD / BWD) | 0.63 (single value) | −0.21 (−0.07 / −0.35) | **C13 works** |
| Scale | 1.0424 | **0.9867** | Plausible again |
| Viewer: Low P2P (10 RPM) / High P2P (120 RPM) | 0.083 / 0.085 A | 0.083 / 0.083 A | Same table; High = Low because `speed_delta` = 0 |
| Viewer: phase lead | 800 µs | 311 µs | Only visible difference; RAM only (§11.13.5) |

#### 11.14.2 Findings

*   **I1 — Table and scale are now reproducible.** H36 = 14.3 / 0.57 rad again. With the stabilized scale passes (C13), FWD and BWD residuals agree (−0.07 / −0.35) and the scale is 0.9867, against 1.0424 with the old start-up in the 3rd run.
*   **I2 — No reproducible speed dependence below 30 RPM.** Tier 2 / $A_0$ is 1.08 here against 1.24 in the 3rd run. Keeping `speed_delta` = 0 is justified.
*   **I3 — Tier 3 (90 RPM) is erratic, and the affected direction changes from run to run:**

    | Run | $\lvert JA\rvert$ FWD | $\lvert JA\rvert$ BWD | $\lvert U\rvert$ FWD / BWD |
    | :--- | :--- | :--- | :--- |
    | 2nd | 5.8 | **32.4** | 6.8 / 17.1 |
    | 3rd | **18.7** | 5.9 | 16.4 / 12.0 |
    | 4th | **52.7** | 21.0 | 6.0 / 8.9 |

    The start-up transient is excluded (C12). The measured H36 acceleration at 54 Hz would need ≈ 50 counts of torque, while the command stays at 6–9 counts and a full phase error of the feedforward is bounded by $2A_0$ ≈ 28.6. **Working hypothesis**: a resonance of the encoder coupling near 54 Hz. The encoder would oscillate relative to the rotor and measure an acceleration that the rotor does not have, so it costs no torque. This would explain $\lvert JA\rvert \gg \lvert U\rvert$ and the systematically rejected $\hat{J}$ fit. It is not confirmed. On this rig, Tier 3 data at 90 RPM has no physical meaning until the mechanics are checked (encoder coupling play, stiffness, tightening). The same resonance can also degrade the FFB around 90 RPM.
*   **I4 — $\tau_{lead}$ = 0.31 ms is fit noise.** C14 used two tiers (12 and 30 RPM) with phase differences of 0.18 and 0.22 rad. With two points the line passes exactly through both, so there is no residual to judge the fit. For a phase noise of ≈ 0.05 rad per tier (spread observed between runs), the standard error of $\tau$ is ≈ ±0.5 ms. The 0.31 ms of this run and the ≈ 1.1 ms that the 3rd run would have given are both within the noise. C14 lets a calibration apply such a value until reboot.

#### 11.14.3 Proposal: Five Tiers and a Reliability Criterion for $\tau_{lead}$ (C16, Not Implemented)

**Idea.** Use five tiers, **10, 15, 30, 60, 90 RPM**, and keep the fitted $\tau_{lead}$ only when the accepted tiers make it reliable.

**Why the speed spread matters more than the tier count.** $\tau_{lead}$ is the slope of $\varphi_F - \varphi_B = c + 2\omega_k\tau$. Its sensitivity grows with speed (H36, $\omega_k = 2\pi \cdot 36 \cdot v$):

| Tier | H36 frequency | Effect of 1 ms of delay on $\varphi_F - \varphi_B$ |
| :--- | :--- | :--- |
| 10 RPM | 6 Hz | 0.075 rad |
| 15 RPM | 9 Hz | 0.11 rad |
| 30 RPM | 18 Hz | 0.23 rad |
| 60 RPM | 36 Hz | 0.45 rad |
| 90 RPM | 54 Hz | 0.68 rad |

Standard error of the slope: $\sigma_\tau = \sigma_\varphi / \sqrt{\sum_t (x_t - \bar{x})^2}$ with $x_t = 2\omega_{k,t}$. For $\sigma_\varphi$ = 0.05 rad:

| Accepted tiers | $\sigma_\tau$ | Usable? |
| :--- | :--- | :--- |
| 12, 30 (4th run) | ±0.52 ms | No |
| 10, 15, 30 | ±0.45 ms | No, despite three tiers |
| 10, 30, 60 | ±0.19 ms | Yes |
| 10, 15, 30, 60 | ±0.17 ms | Yes |
| 30, 60, 90 | ±0.16 ms | Yes |
| All five | ±0.10 ms | Good |

The tier that makes $\tau_{lead}$ usable is **60 RPM**. The 10 and 15 RPM tiers mainly pin the offset $c$, and they help the speed regression, because $S(\omega)$ changes fast at low speed (0.22 / 0.29 / 0.45 at 10 / 15 / 30 RPM) and saturates above (0.63 / 0.71 at 60 / 90 RPM). A criterion of "at least three good tiers" alone is therefore not enough: 10 / 15 / 30 RPM passes it and still gives ±0.45 ms.

**Acceptance criterion for $\tau_{lead}$:**

1.  At least three tiers accepted in both directions (C1c) and below `f_gate`.
2.  Estimated $\sigma_\tau$ < 0.2 ms, with $\sigma_\varphi$ taken from the fit residuals (possible with ≥ 3 points: $\sigma_\varphi^2 = \sum r_t^2/(n-2)$), floored at 0.05 rad so that a lucky alignment of three points is not over-trusted.
3.  $\tau$ within 0.1–1.5 ms (unchanged).
4.  With ≥ 4 tiers: drop the tier with the largest residual if it exceeds $3\sigma_\varphi$, refit once, and re-check 1–3. This is useful if 90 RPM stays disturbed (I3).
5.  Otherwise keep the default 0.8 ms and log the reason.

Log line: `Phase lead fit: tau=… ms ±… ms, offset=… rad, tiers=10/15/30/60 [dropped 90]`.

**Other effects.** The $\hat{J}$ fit and the speed regression also get more points. C1c already scales its limits with $S(\omega)$, so no threshold change is needed for the new tiers.

**Cost and constraints:**

| Item | Impact |
| :--- | :--- |
| Duration | ≈ +17 s. The 10 RPM tier is the longest: 6 s per direction for the measured revolution alone. |
| Heap | `CoggingTierBuffers` from 3 to 5 tiers: 1.9 → 3.2 kB (+1.3 kB) on the FreeRTOS heap. Check the remaining heap margin. `tier_dir_ok`, `tier_used` and `pass_st` grow accordingly (stack, small). |
| Torque headroom | The headroom check currently caps or skips Tier 3 only; apply it to 60 RPM too. |
| Code | Replace the hard-coded `3` (tier loops, `tier_rpms[3]`, `NUM_TIERS`) with a tier count constant. |

**Caveat on 60 RPM.** The 54 Hz resonance hypothesis is not confirmed. At 60 RPM H36 is at 36 Hz, away from 54 Hz, but order 54 would fall on it. If the resonance is broad, 60 RPM can be disturbed as well. Then the criterion rejects $\tau$ and the default stays, so no noisy value is applied. The FWD/BWD diagnostics at 60 and 90 RPM would also help locate the resonance.

#### 11.14.4 Recommended Order

1.  Check the encoder coupling mechanically (I3), independently of the firmware.
2.  In-hand test after a reboot (scale 0.9867, $\tau_{lead}$ back to 0.8 ms): this is the configuration that persists today.
3.  C16 (five tiers + $\tau_{lead}$ reliability criterion). Until then, C14 can apply a noisy $\tau_{lead}$ until reboot; if this matters for tests, limit C14 to "≥ 3 tiers" as an interim guard.
4.  C15 (persist $\tau_{lead}$) only after C16.
5.  C4 (J pulse exit speed) remains open: $J$ varies by ±13 % across runs (§11.12.2 G4, §11.14.1).

---

### 11.15 Fifth Hardware Run (`2d070b6`, Kp/Ki 850/1100) and Changes C15–C18, C4

Same rig, same code as the 4th run, current loop retuned to `Kp/Ki = 850/1100` (Torque and Flux). The encoder coupling was checked mechanically: **no play**, shaft and support tightly fixed.

#### 11.15.1 Log Summary

| Quantity | 4th run | 5th run | Comment |
| :--- | :--- | :--- | :--- |
| Breakout / $T_C$ / $B_{phys}$ | 360 / 207 / 24.12 | 160 / 213 / 25.40 | Stable |
| $J$ | 318.9 | **247.3** | Spread over five runs: 247–381; viscous share during the J pulse 57 % |
| Tier 0 H36 | 14.3, 0.57 rad | 14.2, 0.57 rad | Table reproducible |
| Tier 1 / 2 H36 (FWD, BWD) | 14.7, 14.8 / 15.7, 15.4 | 14.1, 14.1 / 14.4, 15.1 | Healthy |
| Tier 3 H36 (FWD, BWD) | 64.9, 28.4 | 16.6, 19.5 (BWD excluded, 17.5 > 17.3) | $\lvert JA\rvert$ BWD 23.3 vs $\lvert U\rvert$ 7.9 |
| Tier 3 `MaxErr` / `MaxIq` | — | 0.28–0.30° / 693–716 | 3× the Tier 2 tracking error |
| $\varphi_F - \varphi_B$ (T1 / T2 / T3) | 0.18 / 0.22 / — | 0.15 / 0.25 / −1.37 rad | T3 not usable |
| $\tau_{lead}$ | 0.31 ms (2 tiers) | **0.71 ms** (2 tiers) | Still ±0.5 ms statistically |
| Scale | 0.9867 | 0.9923 | Residual FWD/BWD −0.43 / +0.19 |

**In-hand feeling:** better than before with $\tau_{lead}$ = 0.71 ms, but **catches at the cogging peaks**, where the compensation changes from rising to falling. **90 RPM tier:** the motor starts fast and there is a visible jolt before it settles.

#### 11.15.2 Analysis

*   **J1 — 0.71 ms is physically plausible.** From the slew-rate study of the 130ST-M15015 (R ≈ 0.55 Ω, L ≈ 1.35 mH, 22 V, Kt ≈ 1.12 Nm/A): with Kp/Ki ≈ 850/1100 the current loop is at −1 dB near 145 Hz and −3 dB near 280 Hz, i.e. an equivalent group delay of ≈ 0.3–0.5 ms at the H36 frequencies of interest (7–54 Hz). Encoder read, 4 kHz thread and asynchronous SPI add ≈ 0.25–0.5 ms. Slew rate is not limiting (≥ 9 Nm/ms available against a compensation of ≈ 14 counts below 100 Hz), and the game FFB rate (≈ 440 Hz) is irrelevant because the compensation is computed at 4 kHz in `TMC_ExternalEncoderUpdateThread::Run()`. The 2-tier fit still carries ±0.5 ms of uncertainty (§11.14.2 I4).
*   **J2 — Catches at the peaks point to the waveform, not to a global delay.** At a peak the torque derivative is zero, so a pure delay error is felt at the zero crossings, not at the peaks. Candidates: (a) the run-time lead is `lead × order` (capped ±1 rad), exact for a pure delay; the current loop is not a pure delay, so H72/H108, which shape the peaks, may be over-led; (b) the speed estimate used for the lead is low-passed (`vel_alpha` 0.075 ≈ 3 ms at 4 kHz), so the lead lags speed changes of the hand; (c) the scale is fitted on H36 only, at 12 RPM. A/B test without recalibration: `coggingLead` 0 / 400 / 710 µs (C15 command).
*   **J3 — The 90 RPM jolt is a feedforward step, not a short settle.** The ramp reached 1.5 tr/s in 0.3 s (5 tr/s², 31.4 rad/s²); the inertia feedforward $J\,2\pi\,a$ ≈ 78 counts was applied in one sample at ramp start and removed in one sample at ramp end. `Settle: 300ms` only shows that the EMA criterion was met at the minimum time.
*   **J4 — Tier 3 acceleration anomaly with no mechanical play.** With the coupling ruled out, the main hypothesis becomes **sampling-time jitter**: acceleration is a second difference with a fixed 250 µs `dt`; a timing error δt gives an acceleration error ≈ $v\,\delta t / T^2$, i.e. proportional to speed — invisible at 12–30 RPM, dominant at 90 RPM, and with a direction that changes between runs. At 90 RPM, 10 µs of jitter gives ≈ 240 tr/s² of noise per sample. Not confirmed: C18 adds the diagnostic.

#### 11.15.3 Changes in This Revision

| ID | Finding | Change |
| :--- | :--- | :--- |
| C15 | §11.13.5 | $\tau_{lead}$ persisted: `ADR_TMC1/2/3_COGGING_LEAD` (`0x32F` / `0x36F` / `0x3AF`) via `memory_map.csv` + `generate_memory.py`; `saveCoggingParams()` used by `saveFlash()` and `saveCoggingTable()`; restore accepts 0–1500 µs, otherwise 0.8 ms; `clearCoggingTable()` resets to 0.8 ms; `setAddress()` now sets `coggingScale`/`coggingLead` per instance (TMC2/3 formerly used the TMC1 scale address). New command `coggingLead` (µs, 0 = lead off, RAM until `save`). |
| C16 | §11.14.3, J1 | Five tiers **10 / 15 / 30 / 60 / 90 RPM** (`NUM_TIERS` = 5, loops on `NT`). The torque headroom cap applies to every tier: a tier is clamped to the cap and skipped if it collapses onto the previous tier or falls below its minimum (60 → ≥ 45, 90 → ≥ 72 RPM). $\tau_{lead}$ is kept only if ≥ 3 tiers, $\sigma_\tau$ < 0.2 ms ($\sigma_\varphi$ from the residuals, floored at 0.05 rad), 0.1–1.5 ms; with ≥ 4 tiers the worst tier is dropped once if > 3 $\sigma_\varphi$. Otherwise **default 0.8 ms** (not the previous value). Log: `Phase lead fit: tau=… ms +-… ms, offset=…, sphi=…, tiers=10/15/30/60`. `pass_st` moved to the heap. |
| C17 | J3 | `runStabilizedPass()`: ramp acceleration capped at **2 tr/s²** (only 60/90 RPM affected), **jerk-limited S-curve** (acceleration rise/fall 0.1 s, applied to Ramp and RampDown), minimum settle **300 ms + 200 ms per tr/s** (90 RPM: 600 ms, 30 RPM: 400 ms). |
| C18 | J4 | Per-pass timing diagnostic during Measure: RMS deviation and max of the real loop period (`micros()`), share of encoder steps > 1.5× nominal. Log: `T<n> FWD/BWD timing -> dtJit:…us dtMax:…us \| DblStep:…%`. |
| C4 | G4, J | J pulses: T2 retried up to 3 times (×0.75) when it exits above **90 RPM** (formerly only on the 300 RPM overspeed, once), keeping T2 − T1 ≥ 300. |

**Cost:** five tiers + longer settles ≈ +25 s of calibration. Heap: `CoggingTierBuffers` 1.9 → 3.2 kB, plus `pass_st` (≈ 0.6 kB, freed at the end of Step 4.2).

#### 11.15.4 What to Check on the Next Run

1.  After the calibration and **after a reboot**: `coggingLead?` returns the logged value (C15).
2.  `Phase lead fit` line: tiers used, $\sigma_\tau$; whether 60/90 RPM are kept or dropped (C16).
3.  No jolt at 60/90 RPM start; `Settle` ≥ 400/600 ms; Tier 3/4 `MaxErr` close to Tier 2 (C17).
4.  `timing` lines: if `dtJit` or `DblStep` grows at 60/90 RPM and the $\lvert JA\rvert$ anomaly follows, J4 is confirmed → next step is real-`dt` (timestamped) velocity/acceleration in the DFT.
5.  J pulses: `too fast` retries and the $J$ spread over two runs (C4).
6.  In hand: `coggingLead` 0 / 400 / calibrated value for the peak catches (J2). If 400 helps without losing compensation at medium speed, implement a per-harmonic lead cap (next change).

---

### 11.16 Sixth Hardware Run (C15–C18, C4) and Fixes

**Findings.**

*   **K1 — `micros()` was not monotonic.** `dtMax` showed 4294966528 / 4294966784 us, i.e. `now - last` = −768 / −512 us wrapped in `uint32`. With `TIM_MICROS_HALTICK` (F407 targets), `micros()` returned `HAL_GetTick()*1000 + CNT` without an atomic read: when CNT wraps, the hardware resets it at once, but the tick only increments in the (possibly delayed) update ISR, so the time went back by ≈ 1 ms, 2–3 times per pass. This also affects the run-time code: `applyTorqueWithAnticogging()` resets `turn_vel_filtered` (lead lost for a few ms, possible catches in hand), and the J pulse LS slope (`t_ring`), a candidate cause of the J spread (222–381).
*   **K2 — C17 works.** Settle 333–600 ms, Tier 3 (30 RPM) `MaxErr` back to 0.098°.
*   **K3 — The C16 outlier test could not drop a single bad tier.** 10/15/30/60 RPM are aligned (`phF-phB` 0.10 / 0.17 / 0.24 / 0.41 rad) but 90 RPM (−0.28 rad) inflates `sigma_phi` of the full fit to 0.26, so its residual never exceeds 3 sigma of that fit; `tau` was rejected (−0.48 ± 0.51 ms) and the default 0.8 ms kept.
*   **K4 — First clear, symmetric speed dependence at 60 RPM:** H36 = 22.0 / 20.1 (1.5 × A0), `|U-JA|` ≈ 8 in both directions. To follow for `speed_delta`. 90 RPM is still inconsistent (`|JA|` 22 vs `|U|` 10).

**Fixes (C19–C21).**

| ID | Finding | Change |
| :--- | :--- | :--- |
| C19 | K1 | `micros()` (`cppmain.cpp`, `TIM_MICROS_HALTICK` branch): re-read until `HAL_GetTick()` is stable around the CNT read; if the update flag is pending with `CNT < 500`, add the missing millisecond. Monotonic, no critical section. |
| C20 | K1 | C18 diagnostic uses a signed `int32` period; backward steps are excluded from the statistics and counted (`Back:` in the `timing` log line). Must read 0 after C19. |
| C21 | K3 | `tau_lead` outlier test, ≥ 4 tiers: leave-one-out refits, keep the refit with the smallest `sigma_phi`, drop the excluded tier if its residual to that refit exceeds 3 × max(0.05 rad, `sigma_phi`). On the 6th-run data: 90 RPM dropped, `tau` ≈ 0.78 ± 0.17 ms, offset ≈ 0.06 rad → accepted. |

**Next run:** `Back:0` everywhere; real `dtJit` / `dtMax` values (T4 BWD, the only pass without a backward step, already showed 96 us RMS and 831 us max for a 250 us period); whether 90 RPM is dropped and `tau` accepted; J spread once `micros()` is fixed.

---

### 11.17 Seventh Hardware Run (C19–C21) and Fixes (C22, C24, C25; C23 reverted)

**Findings.**

*   **L1 — C19/C20 validated, real loop jitter confirmed.** `Back:0` on every pass and no `uint32` wrap. Real timing jitter is ≈ 99 us RMS (≈ 40% of the 250 us nominal period) with `dtMax` = 811–962 us (3–4 missed ticks in a row), while `DblStep` stays at 0.2% (position steps remain regular, see C23 below). The jitter affects the 60/90 RPM tiers through the command ↔ position alignment, not through the `dt` used for velocity.
*   **L2 — Static table and scale remain clean.** H36 is stable at 14.1–14.2 (3–15 RPM) and 13.2 (30 RPM). Scale = 1.0156, residual drops from 16.49 to 0.25 Iq.
*   **L3 — C21 leave-one-out false positive with 4 tiers.** With 90 RPM already excluded upstream, C21 ran on 4 tiers and dropped 30 RPM, leaving 3 points for 2 parameters (1 DOF) where `sphi = 0.013` collapsed artificially. Per-tier `tau` was inconsistent (1.89 / 1.50 / 1.61 / 0.54 / 0.77 ms), yet `tau = 0.25 ± 0.17 ms` (68% relative uncertainty) passed `sigma_tau < 0.2 ms` and was saved to flash.
*   **L4 — J fit and high-speed tracking.** `J_fit` = 14.4 vs `SysID` = 211.1 (rejected); viscous torque during the J pulse reached 64% of net torque; `MaxErr` reached 0.21° at 60 RPM and 0.31° at 90 RPM.

**Fixes (C22; C23 reverted).**

| ID | Finding | Change |
| :--- | :--- | :--- |
| C22 | L3 | `profileMultiSpeedRipple()` (`TMC4671_cogging.cpp`): restrict leave-one-out outlier rejection to `fit.n >= 5` (at least 4 tiers / 2 DOF remaining after a drop) and add a relative uncertainty check `sigma_tau < 0.3 * tau` (otherwise fall back to `COGGING_LEAD_DEFAULT_S` = 0.8 ms). |
| C23 | L1 | **Reverted after review — not applied.** Using the loop wake-up time (`micros()`) as `dt` for velocity/acceleration would make things worse. In external-encoder mode, the calibration loop is paced by `TIM_TMC`, but the encoder position comes from the BiSS-C thread and is read through `getPosAbs()`, which never waits on a periodic frame. `DblStep` at 0.2% shows the position steps stay regular (≈ 1 per 250 us), while the loop wake-up varies by ~99 us RMS. Dividing a regular step by a jittery wake-up period injects ±40% noise into `cur_vel`, and even more into `cur_accel_rad_hold` (the second difference amplifies it). That would directly inflate `|JA|`, the H36 projection of acceleration. Nominal `enc.dt_decimated` is kept. |

**Review of the measurement chain (cogging and ripple).**

*   The DFT is indexed by **encoder angle**, not by time. A late loop iteration only drops or shifts an angular sample; it does not bias `A` or `phi` at low speed. This explains why the static table and scale stay clean despite the jitter (L2).
*   Jitter does matter at 60/90 RPM, through the **command ↔ position alignment**. `u_aligned = 0.5·(u[n-1]+u[n-2])` assumes the torque was applied exactly 1–2 periods before the position read. With 3–4 missed ticks (`dtMax` ≈ 950 us), the effective delay changes from sample to sample: a phase noise that grows as `k·ω`. H36 at 90 RPM is 54 Hz, so 1 ms of delay variation gives about 0.34 rad. That is consistent with the incoherent `|U-JA|` at 90 RPM and with the inconsistent per-tier `tau` values.
*   The right fix is therefore **at the source** (remove the 3–4 tick wake-up delays), not a correction by `dt`. Candidates: calibration task priority versus USB/CDC and logs (`broadcastLog` is called between passes, not during Measure); the `TMC_ExternalEncoderUpdateThread` thread; and SPI contention between the BiSS-C read and `applySafeTorque()`.
*   C22 is consistent with this: as long as the high tiers are noisy, a reliable `tau` cannot be extracted, and the 0.8 ms default must stay in place. Replaying run #7 with C22 (4 tiers, no leave-one-out): `tau` = 0.26 ± 0.36 ms (139%) → rejected, 0.8 ms default kept. Replaying run #6 (5 tiers, 90 RPM dropped, `tau` = 0.78 ± 0.17 ms, i.e. 22%) still gives an accepted fit.

**C24 — S3 phase-lead pass (Step 4.6).** After the scale fit, `calibrateScale()` runs one extra stabilized pass at **30 RPM** FWD + BWD, with the final table and scale (no lead applied during calibration). A delay τ between the angle used for the feedforward and its application leaves the residual $A\,k\,\omega\,\tau\cos(k\theta+\varphi)$, i.e. a **quadrature** component $q = r_c\cos\varphi - r_s\sin\varphi$ whose sign follows the direction of rotation; an amplitude/phase error of the table does not flip. Hence:

$$\tau = \frac{q_F - q_B}{2\,A_{eff}\,k\,|\omega|},\qquad \sigma_\tau = \frac{2\max(0.2,\ |q_F+q_B|/2)}{2\,A_{eff}\,k\,|\omega|}$$

Accepted if $-0.1 \le \tau \le 1.5$ ms and $\sigma_\tau < 0.3$ ms (then clipped to 0–1.5 ms); it **overrides** the multi-tier fit, otherwise that value (or the 0.8 ms default) is kept. At 30 RPM with A = 14.1, 1 ms gives $q_F - q_B$ ≈ 3.2 Iq (≈ 16× the 0.2 Iq noise floor). Cost ≈ 10 s. Logs: `S3 FWD/BWD pass … InPhase / Quad`, `Phase lead S3: tau=… +-…`. Caveat: the calibration loop and the run-time path (`TMC_ExternalEncoderUpdateThread`) do not have exactly the same latency; S3 measures the calibration-loop delay, to be confirmed by the in-hand / bench comparison.

**C25 — Gated automatic `speed_delta`.** In `profileMultiSpeedRipple()`, for each harmonic, a least-squares line through the origin $A_t - A_0 = \delta\,(S(\omega_t) - S_0)$ is fitted over the valid tiers. $\delta$ is **applied** only if there are ≥ 3 tiers, $|\delta| > 3\sigma_\delta$, and $|\delta| \ge \max(2\ \text{Iq},\ 0.15\,A_0)$. It is clipped to $[-0.3A_0, 0.5A_0]$ and the base amplitude is re-based as $A_0' = A_0 - \delta S_0$ (R6). Otherwise `speed_delta` stays 0. Log: `Ripple fit H36: delta=… +-… Iq (n tiers) -> APPLIED / not significant`. Replay on run #7 (10/15/30/60 RPM): $\delta$ = 4.5 ± 2.9 Iq → rejected (the 60 RPM rise is not yet consistent with the flat 10–30 RPM tiers). This avoids a dedicated test campaign: as soon as the tiers show a clean trend, it is applied automatically.

**In-hand A/B test of `coggingLead` (0 / 400 / 800 us):** no clear difference felt. Expected from the model: the residual of a lead error Δτ is $r \approx A\,k\,\omega\,\Delta\tau$. With A = 14.1 Iq and Tc = 257 Iq, Δτ = 0.8 ms gives 0.4 / 1.3 / 2.5 Iq at 10 / 30 / 60 RPM, i.e. < 1% of the dry friction below 60 RPM, below the tactile threshold. The uncompensated cogging itself is only ≈ 5.5% of Tc on this motor. The catches felt on peaks are therefore unlikely to come from the lead (a lead error gives a regular ripple growing with speed, not a localized catch). This motivated C24 (bench measurement instead of feel). *(Correction, run #8: the bound τ ≤ 0.45 ms derived here from the S2 residual was wrong. The S2 FWD/BWD values are the in-phase projection, which carries no delay information. Run #8 measures τ ≈ 1.2 ms, see §11.18.)*

**Next run:** confirm C22 (`Phase lead rejected` on noisy data, 0.8 ms kept); read the `Ripple fit` line (C25); read the S3 τ (C24) and check that the saved `coggingLead?` matches it after a reboot; next development step: instrument the source of the 3–4 tick delays (log per-phase `dtMax` and identify which task preempts the loop) before any more work on 60/90 RPM.

---

### 11.18 Eighth Hardware Run (C22, C24, C25) and Pipeline Rework (C26, C27)

**Findings.**

*   **M1 — Static table and scale are reproducible.** H36: 14.1 / 0.57 rad (run #7: 14.1 / 0.58). Scale 1.0149 (run #7: 1.0156), residual 0.23 Iq. Loop jitter unchanged (≈ 99 us RMS, `dtMax` up to 957 us).
*   **M2 — The phase lead is ≈ 1.2 ms, not 0.8 ms.** Three independent estimates agree:
    *   S3 at 30 RPM: τ = 1.16 ± 0.33 ms. The quadrature parts flip with the direction (+1.34 / −2.40 Iq), which is the delay signature. It was rejected only because σ = 0.33 ms is just above the 0.3 ms limit.
    *   Tier delays 10 / 15 / 30 RPM: 1.47 / 0.89 / 1.33 ms. A line through the origin gives 1.26 ms.
    *   The multi-tier line fit failed (τ = −1.92 ms) only because of 60 RPM (`phF-phB` = −0.60 rad, amplitudes 17.3 FWD vs 13.7 BWD: a timing artifact).
    *   A plausible budget: current loop ≈ 0.6 ms (−3 dB at 280 Hz) + ZOH 0.125 ms + encoder read and loop latency.
*   **M3 — C25 applied `speed_delta` on 2 unnamed secondary harmonics.** H36 was correctly rejected (δ = 1.1 ± 1.1 Iq). For small harmonics, the 2 Iq floor can be crossed by the noise of the incoherent 60 RPM tier.
*   **M4 — Order of the dependent steps.** The tiers were measured with the table at scale 1.0 and **no** phase lead, while the scale and the lead were identified afterwards. The tier residuals therefore did not describe the final compensation. (The question was raised by the user.)

**Is the order an algorithm error?** Partly yes. The right order follows from the dependencies between the quantities:

| Quantity | Depends on | Must be measured |
| :--- | :--- | :--- |
| Table (A, φ per harmonic) | nothing (speed ≈ 0: lead and ripple have no effect) | first |
| Scale | table | after the table, at low speed (12 RPM: lead effect ≈ 0.3%, negligible) |
| Lead τ | table and scale (signal $A_{eff}\,k\,\omega\,\tau$) | after the scale, at a medium speed, **without** lead (raw delay) |
| Ripple δ(ω) and τ refinement | table, scale and lead | last, with all of them applied |

The table itself must stay first and cannot use the lead or the scale: it is their reference (both are defined relative to it). The real error was to measure the tiers before the scale and the lead.

**Changes.**

| ID | Finding | Change |
| :--- | :--- | :--- |
| C26a | M4 | New pipeline order in `run()`: 4 table → 5 scale (`calibrateScale()`, now only the scale) → 6 S3 lead (`measurePhaseLead()`, new) → 7 tiers (`profileMultiSpeedRipple()`). `runStabilizedPass()` gets a `lead_s` argument and applies the run-time phase lead (k·2π·v_ref·lead, capped at ±1 rad per harmonic) to the calibration feedforward. The tiers run with the final scale and the provisional lead (S3 if plausible: 0–1.5 ms and σ < 0.6 ms; otherwise the current value). Reconstruction of the cogging seen at each tier: applied feedforward (with lead) + residual, divided by the scale, so the per-tier phase contains the **total** delay and the amplitude is comparable with A0. |
| C26b | M2 | Phase lead = inverse-variance weighted mean of S3 and the coherent tiers. Per-tier delay σ_t = max(0.05 rad, FWD/BWD asymmetry / A) / (2·w_k). Model through the origin. Up to 2 outliers removed one by one (> 3 combined σ). σ is inflated by the Birge ratio if the scatter exceeds the σ values. Accepted if ≥ 2 sources, 0–1.5 ms, σ < 0.25 ms and σ < 30%; otherwise default 0.8 ms. Replays: run #8 → 1.23 ± 0.16 ms (60 RPM dropped, z = 4.7), accepted; run #6 → 1.04 ± 0.14 ms (90 RPM dropped), accepted; run #7 (no S3) → 1.61 ± 0.31 ms, rejected. Replaces the C14/C16/C21/C22 line fit with offset. |
| C26c | M3 | Ripple: a tier enters the δ fit only if its main harmonic is FWD/BWD-coherent (asymmetry ≤ max(2 Iq, 15% A0)); each harmonic must also be coherent itself (≤ max(1.5 Iq, 25% A0)). Every applied harmonic is logged with order, A0, δ, σ and number of tiers. |
| C27 | — | Console layout. One header per step `== STEP n/8  Title ==`, sub-steps `-- n.m`, indented details, `   -> result`, `   ! warning`. No square brackets (the configurator mis-renders them). Tier passes: one line per pass (settle, error, Iq, jitter, max period); settle thresholds printed only when they differ from the reference. Final `== SUMMARY ==` block (harmonic, scale, lead and its source, ripple, tiers used, worst loop period). |

**Expected console (structure).**

```
=== COGGING CALIBRATION ===
== STEP 1/8  Encoder  (External, CPR 4194304) ==
== STEP 2/8  System identification  (breakout, inertia, friction) ==
-- 2.1 / 2.2 / 2.3 ...
== STEP 3/8  Tracking validation ==
== STEP 4/8  Static cogging table ==
== STEP 5/8  Cogging scale fit ==
== STEP 6/8  Phase lead measurement  (H36, 30 RPM, no lead applied) ==
== STEP 7/8  Speed tiers  (..., scale 1.015, lead 1.16 ms) ==
-- 7.1 Passes / 7.2 Inertia fit / 7.3 Main harmonic per tier / 7.4 Ripple / 7.5 Phase lead
== STEP 8/8  Save and return to center ==
== SUMMARY ==
```

**Cost:** unchanged (same passes, reordered). **Not compiled** (no ARM toolchain locally).

**Next run:** with the tiers run at lead ≈ 1.16 ms, the 10–30 RPM tier delays should be ≈ the total delay (≈ 1.2 ms). The 60 RPM tier should be marked `INCOHERENT` if it stays asymmetric. Check that the final lead is accepted (≈ 1.2 ms) and that `coggingLead?` returns it after a reboot. The `7.4 Ripple` lines name every applied harmonic.

---

### 11.19 Ninth Hardware Run (C26, C27) and Fixes (C28, C29)

**Findings.**

*   **N1 — In-hand feel clearly better.** The new console (C27) makes the run readable at a glance. Scale 0.9917, residual at scale 1: −0.13 Iq (from +15.91 at scale 0).
*   **N2 — The phase lead is ≈ 1.8 ms and was rejected only by the 1.5 ms upper bound.**
    *   Measured: S3 1.84 ± 0.23 ms; tiers 10 / 15 / 60 RPM at 1.43 / 1.73 / 1.86 ms. The weighted result is 1.83 ± 0.12 ms, from 4 consistent sources.
    *   It was rejected as "out of 0-1.5 ms" and the 0.8 ms default was kept.
    *   The same bound made the tiers run at 0.8 ms instead of the S3 value. This is harmless for the measurement, because the reconstruction adds the applied lead back.
    *   Run #8 vs run #9: the 10 RPM tier is identical (1.47 / 1.43 ms); the two S3 values (1.16 / 1.84 ms) agree within 1.7 σ.
    *   Plausible budget: current loop ≈ 0.6 ms + BiSS-C frame from the previous tick 0.25 ms + ZOH 0.125 ms + TMC4671 + loop latency.
*   **N3 — Ripple δ = +4.6 Iq applied on H36, on a fragile basis.** Only 3 tiers were used (30 RPM was INCOHERENT), so the slope rests entirely on 60 RPM. There, the growth is of the same size as the subtracted inertia term (`|JA|` 6–8 Iq). The better feel of this run comes from this δ: the lead stayed at 0.8 ms and the scale is nearly unchanged.
*   **N4 — Systematic J fit bias.**
    *   `J_fit / J_SysID` = 0.07 / 0.10 / 0.09 on runs #7 / #8 / #9.
    *   `|JA|` grows as ω² (×4.1 from 30 to 60 RPM, for ×4 in ω²) while `|U|` does not follow. Replay of run #9: `|A|/ω²` = 7.16e-4 at 30 RPM and 7.37e-4 at 60 RPM, a 3 % spread.
    *   An acceleration ∝ ω² that no torque explains is the signature of an **angle-fixed position ripple** on H36 (≈ 13 arcsec, ≈ 40 counts), seen through the second difference. Possible causes: an encoder error or a twist between rotor and encoder. This is a hypothesis, to be confirmed.
    *   Consequences if it is true:
        *   the static table is unaffected (A ≈ 0 at 3 RPM);
        *   subtracting J·A at 30–90 RPM fabricates a speed-dependent amplitude, i.e. a false ripple (N3);
        *   S3 is slightly biased (J·A ≈ 1.5–2 Iq at 30 RPM);
        *   it explains the incoherent 90 RPM tier (`|JA|` = 56).

**Fixes.**

| ID | Finding | Change |
| :--- | :--- | :--- |
| C28 | N2 | Lead upper bound raised from 1.5 to **2.5 ms** everywhere:<br>- `COGGING_LEAD_MAX_US` = 2500 and a new `COGGING_LEAD_MAX_S` (`TMC4671.h`);<br>- flash restore range and `coggingLead` command (0–2500 us);<br>- clip in `applyTorqueWithAnticogging()`;<br>- provisional S3 lead for the tiers, and acceptance of the weighted result, in `profileMultiSpeedRipple()`.<br>The ±1 rad per-harmonic cap still protects the high orders. On run #9: 1.83 ± 0.12 ms would be accepted and saved. |
| C28b | — | Summary cosmetics: the scale line shows the residual **measured** at scale 1, since the residual of the 2-point fit is 0 by construction. A default lead is shown without "+-0.00". |
| C29 | N3, N4 | J·A diagnostic in step 7.3: each tier logs `A(J=0)`, `A(J)` and `|A|/w2`.<br>Test over the 30–60 RPM tiers: if the spread of `|A|/w2` is < 25 % **and** `J_fit/J_SysID` < 0.3, the log reads `angle-fixed position error suspected` and every ripple δ is **blocked** (logged as `blocked (J*A bias suspected)`). The result is shown in the summary (`J diagnostic`).<br>Replay of run #9: spread 3 %, ratio 0.09 → suspected, δ = +4.6 blocked. |

**Note on the feel.** With C29, the δ that improved the feel on run #9 will be blocked, and the lead (≈ 1.8 ms) will be applied instead.

*   If the feel gets worse, the δ was compensating something real. In that case, the J·A model is wrong, not the δ (e.g. the run-time path does not see the angle-fixed error the same way).
*   Compare `A(J=0)` across the tiers: if it is flat, the cogging really is speed-independent and the lead alone should be enough.

**Next run:**
*   lead ≈ 1.8 ms accepted, and `coggingLead?` ≈ 1830 after a reboot;
*   the `J*A check` line (spread, ratio);
*   whether the ripple δ is blocked;
*   `A(J=0)` vs `A(J)` per tier;
*   in-hand comparison with run #9.

---

### 11.20 Tenth Hardware Run (C28, C29) and Fixes (C30)

**Findings.**

*   **P1 — In hand: 3 vibration points gone, 2 reappeared.** Three things changed at once compared with run #9: the lead (0.8 → 1.21 ms), the H36 δ (+4.6 → +2.9 Iq) and a new δ on **H4** (−4.3 Iq, clipped to −1.7).
*   **P2 — The δ on H4 is wrong by construction.**
    *   H4 (4 per rev = once per electrical period, 4 pole pairs) is an electrical ripple, not cogging. The `S(ω)` model does not apply to it.
    *   Two of its 3 tiers (10 and 15 RPM) put H4 below 1 Hz, where the measured amplitude reflects position tracking, not torque.
    *   This is the most likely cause of the 2 localized points that reappeared.
*   **P3 — The tiers are the reliable lead source, not S3.**

    | Source | Run #8 | Run #9 | Run #10 |
    | :--- | :--- | :--- | :--- |
    | Tiers (10–30 RPM) | 0.9–1.5 ms | 1.4–1.7 ms | 1.2–1.4 ms |
    | S3 | 1.16 ms | 1.84 ms | 0.43 ms |

    On run #10 both S3 quadratures are negative (−0.81 / −2.15): a symmetric part not explained by a delay dominates, and the in-run σ of S3 underestimates its run-to-run scatter.
*   **P4 — The J·A hypothesis is not confirmed.** The `|A|/w2` spread is 86 %, so no bias is flagged. `A(J=0)` ≈ `A(J)` from 10 to 30 RPM. However, `J_fit/J_SysID` ≈ 0.1 for the 4th run in a row: the bias is real, but it is not (only) an angle-fixed position error. The C29 gate is kept.

**Fixes (C30).**

| ID | Finding | Change |
| :--- | :--- | :--- |
| C30a | P2 | A harmonic enters the speed_delta fit only if:<br>- it is a **cogging order**, i.e. a multiple of the main order (36 / 72 / 108 here);<br>- and only from tiers where k·f ≥ 3 Hz.<br>H4 and the other electrical / eccentricity orders keep speed_delta = 0. On run #10, H4 would have been blocked; H36 is unchanged (10 RPM: 6 Hz). |
| C30b | P3 | The σ of S3 in the lead combination is floored at **0.6 ms** (observed run-to-run scatter), so S3 only weighs in when the tiers are missing. It is still used as the provisional lead for the tier passes.<br>Replays: run #8 → 1.25 ± 0.18 ms; run #10 → 1.22 ± 0.18 ms; run #9 → 1.83 ± 0.14 ms, still driven by its 60 RPM tier (σ 0.16 ms, which was coherent on that run). |

**Strategy.** No blind A/B test before the next run.
*   If the 2 points disappear, it was H4 and the calibration is done.
*   If they persist, run `coggingLead 800` then `coggingLead 1210` in hand (2 minutes) to decide between the lead and the H36 δ.

**Next run:** in the `7.4 Ripple` block, H4 should no longer appear (only cogging orders); lead ≈ 1.2–1.3 ms; in-hand check of the 2 points.
