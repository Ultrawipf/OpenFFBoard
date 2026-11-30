# Anti-Cogging, Dynamic Speed-Ripple & Motor Diagnostic Analysis (Continuous Multi-Speed DFT-128 Method)

This document describes the physical principles, mathematical design, and firmware implementation of the harmonic-based anti-cogging, dynamic speed-dependent torque ripple compensation, and motor diagnostic system for the OpenFFBoard (TMC4671).

---

## 1. Motor Typology & Electromechanical Physics

Direct-drive motors used with OpenFFBoard span two orders of magnitude in rotor inertia ($J$) and over an order of magnitude in pole-pair count ($P$). Understanding these physical regimes is essential to tuning the calibration speed loop and harmonic compensation across all hardware:

| Physical Characteristic | **Heavy Industrial Servos**<br>*(e.g., MiGe 130ST-M10010 / M15015)* | **Small Direct-Drive / Gimbal / Outrunners**<br>*(e.g., K52G, Hoverboard, 60ST/80ST)* | **Hybrid Stepper Motors**<br>*(e.g., NEMA 23 / NEMA 34)* | **Low-Cogging / Skewed Servos**<br>*(e.g., Kollmorgen AKM, Tamagawa)* |
| :--- | :--- | :--- | :--- | :--- |
| **Rotor Inertia ($J$)** | **Very High** ($J_{tmc} \approx 250\text{–}1500$; M15015 measured at 400 by the pulse method, likely over-estimated — see §11.2) | **Very Low** ($J_{tmc} \approx 15\text{–}120$) | **Low–Medium** ($J_{tmc} \approx 40\text{–}250$), near-zero viscous damping | **Medium–High** ($J_{tmc} \approx 200\text{–}800$) |
| **Pole Pairs ($P$) & Slots ($N_s$)** | $P = 4\text{–}5$, $N_s = 12\text{–}15$ | $P = 7\text{–}15$, $N_s = 12\text{–}36$ | **$P = 50$** (100 poles) | $P = 4\text{–}6$, skewed stator/rotor |
| **Dominant Harmonic Orders ($k$)** | Low spatial orders ($k = 12, 15, 24, 30, 36$) | Mid/High orders ($k = 14, 21, 24, 36, 42, 72$) | Very high orders ($k = 50, 100$) | Low detent cogging; load/speed ripple at $k = 6P, 12P$ |
| **Cogging Acceleration Ratio ($\frac{T_{cog}}{J}$)** | **Low** — Rotor mass naturally low-pass filters cogging pulses | **Critical ($10\times\text{–}50\times$ higher)** — Each slot tooth induces violent instantaneous acceleration ($\alpha = T_{cog}/J$) | **Critical & Resonant** — Magnetic tooth stiffness ($k \cdot A_k$) creates a mass-spring resonance | **Low** — Dominated by Back-EMF & eddy-current ripple at speed |
| **Coulomb Friction / Inertia Ratio ($\frac{T_C}{J}$)** | Low to moderate | **Very High** — Bearing/seal stiction dominates the light rotor | **High** + strong magnetic hysteresis | Moderate, linear viscous drag |

### Why Small Motors Require Active Velocity Damping ($K_v$) and Dry/Viscous Friction Separation
At the nominal slow calibration speed (**3.0 RPM** = 20 s/rev), a light rotor stores negligible kinetic energy. When approaching a magnetic tooth of stiffness $K_{cog} = k \cdot A_k$, the rotor decelerates rapidly toward $0\text{ RPM}$ and locks into **magnetic stick-slip**.
* A pure position PI controller ($K_d = 0$) driving a double-integrator plant $P_\theta(s) = \frac{1}{J s^2 + B s}$ yields a 3rd-order closed-loop characteristic polynomial $J s^3 + B s^2 + K_p s + K_i = 0$. By the **Routh–Hurwitz criterion**, stability requires $B \cdot K_p > J \cdot K_i$. On low-damping small motors ($B \to 0$), this condition is violated and the rotor oscillates violently.
* Furthermore, if Coulomb dry friction $T_C$ is not separated from viscous damping $B$, the over-estimated $B$ term subtracted in $K_p = 2\zeta\omega_n J - B$ drives $K_p$ negative (clamping it to the floor) on small motors where $T_C / J$ is large.
* **Solution**: Separate $T_C$ and $B_{phys}$ across two speeds over the **exact same angular sector**, compute $J_{phys}$ from the **net torque** $(T_{pulse} - T_C)$, and control the motor with a **Cascade Position + Active Velocity Damping ($K_p, K_v, K_i$) controller with conditional Anti-Windup**.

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
    *   **Step 2.2 — Two-Speed Friction Separation ($T_C$ vs $B_{phys}$) on the Identical 90° Sector**: Measures mean steady-state torque at **15 RPM** and **45 RPM** while traversing the **exact same 0.25-turn angular sector** $[\theta_{start} + 0.05,\ \theta_{start} + 0.30]$. Because both passes integrate over the exact same physical angle, local cogging and asymmetric steering wheel gravitational imbalance cancel out identically in the difference:
        $$B_{phys} = \text{clip}\left(\frac{\bar{T}_{45} - \bar{T}_{15}}{\omega_{45} - \omega_{15}},\ 0,\ 1000\right), \qquad T_C = \bar{T}_{15} - B_{phys} \cdot \omega_{15}$$
        *   *Known limitation (see §11.2.3)*: the sector is tracked by a pure P loop (`kp_sector`) whose settling time can exceed the sector entry delay at 45 RPM, so $\bar{T}_{45}$ may still contain accelerating torque $J\alpha$ and over-estimate $B_{phys}$.
    *   **Step 2.3 — Dual-Direction Mechanical Inertia ($J_{phys}$)** *(fix `181ede54`)*: Applies a strong torque pulse (`clip(3.5 * T_breakout, min(T_C + 700, 0.75 * T_max), 0.75 * T_max)`) in both `+1` and `-1` directions (max 120 ms, early-exit at 0.20 turns to prevent Back-EMF saturation on light rotors). The larger margin above $T_C$ reduces sensitivity to Coulomb friction or cogging slope bias, averaging `+1` and `-1` cancels local tooth slope, and subtracting $T_C$ isolates the net accelerating torque:
        $$J_{phys} = \frac{(T_{pulse} - T_C) \cdot \Delta t^2}{2 \cdot \Delta \theta_{rad}}$$
        *   *Known limitation (see §11.2.2)*: this constant-acceleration model ignores viscous torque $B\omega$ and initial stiction. On heavy servos the pulse reaches ~200 RPM before the 0.20 tr exit, where $B\omega$ is comparable to the net torque, biasing $J_{phys}$ upward.
    *   **Step 2.4 — Cascade Pole Placement ($K_p, K_v, K_i$) & Conditional Anti-Windup** *(fix `181ede54`, `56ff32fb`)*:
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
    *   **Separate FWD/BWD Accumulators**: Instead of summing FWD and BWD into a single accumulator (which attenuates amplitude by $\cos(\delta_k)$ when residual phase lag $\delta_k$ exists), FWD (`iq_fwd_cos/sin`) and BWD (`iq_acc_cos/sin`) are accumulated separately. The true unattenuated magnitude is $A_{k,0} = \frac{1}{2}(|\vec{V}_{k,FWD}| + |\vec{V}_{k,BWD}|)$ and the exact static magnetic phase is the unit-vector bisector between FWD and BWD.
    *   **Causal Real-Time Inertia Subtraction (Why FWD+BWD Addition Cannot Cancel Inertia)**:
        *   By the chain rule, angular acceleration as a function of spatial angle $\theta$ is $\alpha(\theta) = \frac{d\omega}{dt} = \omega \frac{d\omega}{d\theta} = \frac{1}{2}\frac{d(\omega^2)}{d\theta}$.
        *   Because $\alpha(\theta)$ depends on $\omega^2$, it is an **even function of velocity**: it has the **exact same spatial sign in both Forward and Backward passes** (unlike friction, which is odd and cancels in FWD+BWD). Thus, adding FWD and BWD *doubles* inertial artifacts instead of canceling them.
        *   Subtracting $J_{phys} \cdot \alpha$ in real time reconstructs 100% of the pure magnetic torque $-T_{cog}(\theta) = I_{q,cmd} - J_{phys}\alpha - T_{friction}$, even for high-order harmonics beyond the speed controller's bandwidth (and up to 95% of the ripple signal during high-speed passes!). **This holds only if $J_{phys}$ and the sample alignment are exact**: with a relative inertia error $\varepsilon$, the estimate becomes $T_{cog}\,(1 + \varepsilon\,S(j2\pi k\omega))$, where $S$ is the loop sensitivity — negligible at Tier 0 but dominant above the loop bandwidth (see §11.1).
        *   **Strict Causal Alignment & Unfiltered DFT (`iq_mag_raw`)** *(fix `1f0d0048`)*: Because backward-differenced acceleration $(v[n] - v[n-1]) / \Delta t$ is centered at sample $n - 1$, the causal magnetic torque is computed directly as `iq_mag_raw = prev_iq_cmd - iq_inertia` and accumulated **unfiltered** into the DFT. The previous 150–180 Hz DFT EMA filters (`iq_ema_alpha`, `tier_ema_alpha`, `scale_ema_alpha`) were removed because the DFT itself inherently rejects out-of-band high-frequency noise, whereas an EMA introduced severe attenuation (-5.3% on H36 and -30% on H108 at 90 RPM) and ~0.85 ms of artificial phase lag; only `sysid.ctrl.vel_alpha` is retained inside the cascade velocity loop. *Refinement (see §11.1.2)*: for a zero-order-hold double integrator, the second difference $p[n] - 2p[n-1] + p[n-2]$ responds to $\frac{1}{2}(u[n-1] + u[n-2])$, so `prev_iq_cmd` alone is still half a sample early, and the encoder read latency is not yet compensated.
    *   **Adaptive Harmonic Selection**: Selects the top 20 peaks for orders $k \ge k_{min}$ where $k_{min} = \text{clip}(\text{pole\_pairs},\ 4,\ 11)$, ignoring H1/H2 wheel gravitational imbalance while supporting low-pole-count motors.

4.  **Step 4.2 — Multi-Speed Ripple Profiling (Tiers 1, 2, 3: 12 RPM, 30 RPM, up to 60 RPM today — target 90 RPM, see §11.7)** *(fix `a5b07116`)*:
    *   **Physics of Speed-Dependent Torque Ripple (0..300 RPM)**:
        *   Non-sinusoidal Back-EMF harmonics ($5, 7, 11, 13$ electrical $\rightarrow$ $6P, 12P$ mechanical) and stator tooth eddy currents generate torque ripple that grows with speed $\omega$ as $k \cdot \omega$ exceeds the TMC4671 internal current PI bandwidth, then **plateaus toward an inductive asymptote** at high speed ($100\text{–}300\text{ RPM}$) where winding reactance $j k \omega L$ limits current ripple ($\Delta I_q \sim \frac{\Delta E_k}{k\omega L} \to \text{const}$).
        *   Measuring only two close speeds (e.g., 3 and 18 RPM) and linearly extrapolating to 300 RPM would amplify noise by $\sim 20\times$ and diverge past the inductive plateau.
    *   **Geometrically Spaced 4-Tier Profiling (Zero Net Unwinding)**:
        *   Performs FWD + BWD passes (returning to 0.0 net turns at each tier) at **12 RPM** (1.0 rev), **30 RPM** (2.0 rev), and **$\text{clip}(24000 / k_{max},\ 36,\ 60)\text{ RPM}$** (2.0 rev), with 600–700 ms warm-up per pass *(fix `a5b07116`)*. The 60 RPM cap is a temporary safeguard against the inertia-error artifact of §11.1; the target design (§11.7, action 6) restores a **90 RPM** top tier with a per-harmonic frequency gate instead of a global RPM cap.
        *   **Closed-Loop Residual DFT** *(fix `a5b07116`)*: the Tier 0 harmonic table is applied as feedforward (scale 1.0, no phase lead) during each pass, so the DFT measures only the residual $\vec{R}_i$; the total tier vector is reconstructed as $\vec{A}_i(\omega_m) = \vec{A}_{i,0} + \vec{R}_i$. This reduces the inertia-estimation error from $\varepsilon S \cdot T_{cog}$ to $\varepsilon S \cdot (T_{cog} - T_{comp})$ (see §11.1).
        *   Computes a targeted 20-harmonic DFT directly on unfiltered `iq_mag_raw` *(fix `1f0d0048`)* at each tier and performs a **least-squares regression** onto the bounded RL/PI asymptotic model $S(\omega) = \frac{|\omega|}{|\omega| + \omega_c}$ ($\omega_c = 0.6\text{ turns/s} = 36\text{ RPM}$):
            $$\Delta A_{i,\max} = \frac{\sum_{m=1}^{3} S_m \cdot (A_i(\omega_m) - A_{i,0})}{\sum_{m=1}^{3} S_m^2}$$
        *   **Outlier rejection & bounds** *(fix `a5b07116`)*: a tier whose main-harmonic amplitude exceeds $1.8 \times A_{main,0}$ is excluded from the regression (`[IGNORED]` in the log), and $\Delta A_{i,\max}$ is clipped to $[-0.3\,A_{i,0},\ +0.5\,A_{i,0}]$. These are mitigations, not a model fix: see §11.4 for the physical validity of this model.
        *   Stores $\Delta A_{i,\max}$ in `int16_t speed_delta` inside the existing 2-byte tail padding of `struct Harmonic` (keeping `sizeof(Harmonic) == 12` bytes and `COGGING_TABLE_SIZE == 240` bytes unchanged!).
        *   Directly extracts the real motor+driver **phase-lead latency** $\tau_{lead}$ (`cogging_phase_lead_time`, clamped to **`[0.1 ms, 1.5 ms]`** with the hardcoded `+0.5 ms` 1 kHz ZOH offset removed, *fix `53cd9159`*) from the FWD/BWD phase difference on the main harmonic at Tiers 2 & 3 to prevent $>90^\circ$ over-phasing and amplification of high-order harmonics such as H108 *(kept in RAM; defaults to `0.8 ms` on reboot, while `speed_delta` is persisted in Flash)*. In real time each harmonic's lead is additionally capped to $\pm 1.0$ rad *(fix `29540001`)*. *Known bias (see §11.5)*: the measured lag includes the calibration loop's own decimated feedforward hold and an inertia-error phase term, and is forced positive by `fabsf`.

5.  **Step 4.5 — Scale Calibration (Hybrid Secant + Gradient Descent at `TIM_TMC_ARR`) & Flash Persistence**:
    *   Runs at the same unified `TIM_TMC_ARR` frequency as Tier 0, evaluates harmonic synthesis and residual DFT projection on **`getFilteredPosition()`** *(fix `f7709946`)* (matching the exact phase origin of Tier 0 DFT and real-time feedforward), and computes the residual dot product on the unfiltered causal inertia-subtracted torque `iq_mag_raw` *(fix `1f0d0048`)*, with exact integer-period segments (of the main harmonic only, ≈0.3 rev, single direction) and an absolute-best safeguard. Each iteration resets the cascade controller, waits 150 ms between passes, and discards the first 450 ms *(fix `56ff32fb`)*. The logged residual is normalized by $1/N$ (half the harmonic amplitude); see §11.6 for the noise-floor limitation of the absolute-best selection.
    *   **Post-Scale Flash Persistence** *(fix `40f7c076`)*: `tmc.saveCoggingTable()` is executed **after** `calibrateScale()` completes and writes the 20-harmonic table (`Flash_WriteCoggingTable`) **plus** `flashAddrs.coggingEnable` and `flashAddrs.coggingScale`, ensuring the optimal calibrated scale and enabled state survive reboots.

6.  **Step 5 — Post-Acquisition Homing & Direct Safe Exit**:
    *   Uses the full tuned cascade controller at `TIM_TMC_ARR` to unwind back to `0.0` (with dynamic timeout, *fix `e3ae51b4`*).
    *   Transitions **directly** to `Running`, `Shutdown`, or `waitPower` (via `enterWaitPower()`) without re-running `EncoderInit` (unless `!encoderAligned`) and without injecting a spurious `setTargetVelocity(0)` step, preserving the calibrated magnetic phase origin *(fix `f7709946`)*.

---

## 3. Technical Specifications

### Memory Efficiency (Zero-Buffer Goal)
*   **DFT Accumulators**: Separate FWD/BWD 128-float pairs (`iq_acc_cos/sin`, `iq_fwd_cos/sin`, plus optional `id_acc_cos/sin`).
*   **Peak Heap RAM**: ~3 KB on the FreeRTOS heap during calibration, freed unconditionally in `cleanup:`.
*   **TMC Thread Stack Usage**: **1,016 bytes** worst-case static call chain (`Run()` → `handleStateCoggingCalibration()` → `TMC4671CoggingCalibrator::run()` [352 B] → `profileMultiSpeedRipple()` [640 B], verified via `-fstack-usage` in `TMC4671.su` and `TMC4671_cogging.su`), safely within `TMC_THREAD_MEM` (4096 bytes).
*   **4 kHz Feedforward Thread Stack (`TMCENC`)** *(fix `ac4c2f9a`)*: Increased from `80` words (320 B) to **`320` words (1,280 B)** at priority `33` to safely accommodate Cortex-M4F FPU context saves, 20-harmonic trigonometric synthesis, and asynchronous SPI dispatch.
*   **Permanent Flash / RAM**: Exactly **240 bytes** (`20 * 12 bytes`, `static_assert(sizeof(Harmonic) == 12)`). Legacy flash tables are automatically sanitized in `restoreFlash()` against NaN/Inf and out-of-range padding bytes.
*   **Compatibility**: Verified across **F407VG**, **F407VG_DISCO**, and **F411RE**.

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
| | 2.2 Two-Speed Friction | ~3.5s | 15 RPM & 45 RPM on identical 90° sector | Separate Coulomb $T_C$ from Viscous $B_{phys}$ without cogging/imbalance bias |
| | 2.3 Dual-Dir Inertia | ~1.0s | $+1/-1$ pulses ($T_C + 700$ min margin, $120\text{ ms}$ or $0.20\text{ tr}$) | Measure true $J_{phys}$ from net torque $(T_{pulse} - T_C)$ |
| | 2.4 Cascade Tuning | Instant | Pole Placement ($K_p, K_v, K_i$) + Discrete Caps + Anti-Windup | Guarantee stability on both heavy servos and light small motors |
| | 2.5 Validation | 2500ms | Cascade Control @ `TIM_TMC_ARR` | Verify tracking error $\le 5.0^\circ$ |
| **3. Tier 0 DFT** | Static Cogging | ~42s | FWD + BWD (1.0 rev each) @ 3.0 RPM | Capture 128-harmonic static cogging with separated FWD/BWD & unfiltered causal inertia (`iq_mag_raw`) |
| **4.2 Ripple Profile** | Tiers 1, 2, 3 | ~30s | FWD + BWD (1 / 2 / 2 rev) @ 12, 30, ≤60 RPM, Tier 0 feedforward active | Least-squares fit of asymptotic `speed_delta` and `cogging_phase_lead_time` (`0.1..1.5 ms`) on closed-loop residual |
| **4.5 Scaling & Save** | Secant + Gradient | ~15s | Cascade Control @ `TIM_TMC_ARR` (8 iters) | Refine `cogging_scale` on causal residual `iq_mag_raw`, then persist table + `coggingEnable` + `coggingScale` to Flash |
| **5. Return** | Centering & Exit | Variable | Cascade Ramp to `0.0` $\rightarrow$ Direct `Running`/`Shutdown` | Unwind to center and resume without re-running `EncoderInit` |

*Target timings after the §11.7 redesign*: Step 2.3 ≈ 1.5 s (4 rolling pulses), Step 4.2 ≈ 20 s (12 / 30 / 90 RPM, 1 rev FWD + 1 rev BWD each, warm-ups included), Step 4.5 removed or reduced to a single 1 rev FWD + BWD check (≈ 10 s at 12 RPM), return to center at 20–30 RPM (≈ 5 s for 2 tr instead of ≈ 44 s).

---

## 5. Diagnostics & Engineering Points

### Point 1: Electrical Diagnostic (`COGGING_CALIB_ENABLE_ID_DIAG`)
*   Analyzes the **Id axis** (Flux). Significant energy in **H3** or **H6** signals phase imbalance or partial winding short.

### Point 2: Mechanical Diagnostic (Eccentricity)
*   Analyzes **H1** magnitude on the Iq axis. High H1 indicates rotor eccentricity, bent shaft, or encoder misalignment.

### Point 3: Adaptive Harmonic Anti-Cogging
*   Scans all 128 harmonics and selects the **Top 20 peaks** with order $k \ge \text{clip}(\text{pole\_pairs}, 4, 11)$, rejecting low-order gravitational wheel imbalance while capturing fundamental cogging even on low-pole-pair motors.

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

Initial stiction (breakout 310 > $T_C$ 207) adds a further upward bias. Whatever the true $B$, $\hat{J}$ is high.

#### 11.2.3 Step 2.2 measures $B$ before settling
The sector loop is a pure P controller ($K_{p,sector} = 12 \times 310 = 3720$): natural frequency ≈ 1.9 Hz, $\zeta \approx 0.37$, settling ≈ 0.9 s, whereas the 45 RPM pass enters the sector after 0.2–0.4 s. $\bar{T}_{45}$ still contains $J\alpha$, which explains a $B_{phys}$ equivalent to 80 % of $T_C$ already at 45 RPM.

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
*   Reference log: $0.25(-0.2) + 0.45(1.4) + 0.62(-3.1) = -1.34$, $/\,0.649 \Rightarrow -2$: the fit averages a Tier 2 bump and a Tier 3 dip — no physical meaning. Until §11.2 is fixed, `speed_delta` should be forced to 0.

### 11.5 Phase-Lead Extraction Bias

*   **Calibration ≠ real time**: during tiers and scale, the compensation is evaluated only at the decimated control rate and without phase lead, while the real-time loop runs at 4 kHz with lead. The extracted $\tau_{lead}$ therefore includes a calibration-only hold delay (significant when decimation > 1; nil for the reference log where decimation = 1).
*   With the feedforward active, the residual is $\approx A\cdot j\varphi\cdot(1+\varepsilon S)$, so $\tau$ is scaled by ≈ $(1 + \text{Re}\,\varepsilon S)$: +20 to +35 % for $\varepsilon > 0$.
*   `fabsf(0.5 * dphi)` forces a positive lag even when the FWD/BWD asymmetry comes from $S$ conjugation.
*   Reference log: 0.94 ms → H108 at 60 RPM gets 0.64 rad (37°) of lead. A realistic chain delay (encoder latency + 125 µs hold + TMC4671 current loop) is expected in the 0.3–0.7 ms range.

### 11.6 Secondary Points

*   **Tier 0 is trustworthy** ($|S| \approx 0.01$): the harmonic table itself is not affected by the $J$ error.
*   **Scale**: a linear fit over the 8 iterations crosses zero near 0.99; iterations 3–8 oscillate within ±0.5 count (noise floor), so selecting the minimum $|residual|$ selects noise (0.9625 ≡ 1.0). The ≈ 0.3 rev window is integer-periodic only for the main harmonic (other orders leak into the projection) and runs in one direction only.
*   **`extractHarmonics()`**: magnitudes and unit vectors are averaged separately for FWD/BWD; averaging the complex vectors would also cancel direction-dependent position friction.
*   **Return to center** runs at `calib_rpm` (3 RPM): 2.18 tr take ≈ 44 s with no measurement; it can run at 20–30 RPM.

### 11.7 Validated Target Design (Action Plan Ordered by Impact)

The following design has been reviewed against the analysis above and applies to **all motor classes** of §1 (heavy servos, small direct-drive/gimbal motors, steppers, skewed servos). It restores the **90 RPM** top tier and standardizes all measurement windows on **1 full revolution FWD + 1 full revolution BWD**.

| # | Action | Target | Expected effect |
| :--- | :--- | :--- | :--- |
| 1 | **Differential inertia pulse in the angle domain**: two torques $T_1 < T_2$ per direction, each with a rolling start from the same angle (not from standstill, so stiction is excluded), evaluated over the same angular window $\Delta\theta$ equal to an integer number of main-harmonic periods. With the same entry speed $\omega_0$ for both pulses, the energy balance gives $J = \dfrac{2(T_2 - T_1)\,\Delta\theta}{\omega_{2,exit}^2 - \omega_{1,exit}^2}$, so $T_C$ and $\int T_{cog}\,d\theta$ cancel; only the difference of viscous work $B(\int\omega_2 - \int\omega_1)\,d\theta$ remains, kept small by the short window and corrected with the action 2 $B$. Window sized in angle, not in time, so it scales from light rotors (a few tens of ms) to heavy servos (≈ 100 ms). Warning if $B\omega_{end} > 10\,\%$ of net torque | `runSysId()` Step 2.3 | Removes $B\omega$, stiction and cogging bias on $J$ (§11.2.2) |
| 2 | **Steady-state friction ID** with the tuned cascade (Step 2.5 controller), ≥ 1 s settling, averaging over an integer number of main-harmonic periods at both speeds. Requires a provisional $J$ (action 1) before the cascade is tuned | `runSysId()` Step 2.2 | Unbiased $T_C$, $B$ (§11.2.3) |
| 3 | **Self-consistent $J$ from tiers**: accumulate per-harmonic, per-direction, per-tier DFTs of $u$ and $\alpha$ separately (instead of $u - \hat{J}\alpha$); solve by least squares for the complex $\hat{J}$ (gain + delay) that makes $\vec{U} - \hat{J}\vec{A}$ identical across Tiers 0–3 (cogging is speed-invariant). Tier 0 anchors the solution ($|S| \approx 0$) | `profileMultiSpeedRipple()` | Main fix: decouples the estimate from loop sensitivity (§11.1). Mandatory for small motors |
| 4 | **Sample alignment**: inertia-subtracted torque uses `0.5f*(u[n-1]+u[n-2])`, plus encoder read latency compensation | Tier 0, tiers, scale | Removes complex part of $\varepsilon$ (§11.1.2); required for 90 RPM where the phase error grows with $k\omega$ |
| 5 | **Calibration = real time**: evaluate the calibration feedforward at every base tick (not only decimated); remove `fabsf` in phase-lead extraction; force `speed_delta = 0` until actions 1–4 are validated | tiers, scale | Removes calibration-only biases (§11.4, §11.5) |
| 6 | **Restore 90 RPM top tier with a per-harmonic frequency gate**: tiers 12 / 30 / **90** RPM; replace the global $\text{clip}(24000/k_{max}, 36, 60)$ by a gate that uses harmonic $k$ at a tier only if $k\omega \le f_{gate}$, with $f_{gate} = \min(0.2 \cdot f_{base},\ f_{rolloff,start})$ (= 600 Hz at 4 kHz). Torque headroom check: $T_C + B\omega + J\alpha_{peak} + \sum A_k < $ `max_test_torque`, otherwise lower the top tier for that motor | `profileMultiSpeedRipple()` | 90 RPM restored without the inertia artifact; high orders automatically excluded where invalid (§11.8) |
| 7 | **1 rev FWD + 1 rev BWD for every measurement window** (tiers and scale): the only window integer-periodic for all 20 orders simultaneously (and for H1/H2); FWD/BWD symmetry required by action 3 (conjugated $S$) and to cancel direction-dependent friction. Integration starts after warm-up and stops on exactly 1.0 rev of measured angle | tiers, scale | No inter-harmonic leakage; net zero unwinding per tier |
| 8 | **Scale without iterative search**: the residual is linear in scale, so derive it from the Tier 1 closed-loop residual, $\text{scale} = 1 - \dfrac{\sum_k w_k\,\text{Re}(\vec{R}_k \vec{A}_{k,0}^*)}{\sum_k w_k |\vec{A}_{k,0}|^2}$, or by linear regression over 2–3 points if a dedicated pass is kept (1 rev FWD + BWD); $2/N$ normalization in logs | `calibrateScale()` / Tier 1 | Scale chosen above noise floor (§11.6) with bounded time |
| 9 | **Speed model**: once 1–5 are in place, fit `speed_delta` on $(S_m - S_0)$ only if a residual speed dependence remains. If it differs between orders, replace `speed_delta` + $\tau_{lead}$ by one shared actuation transfer function $H(f = k\omega)$ (gain + phase), fitted on all harmonics × tiers (≈ 60 points) and inverted in real time | model + `applyTorqueWithAnticogging()` | Physically consistent across orders (§11.4) |
| 10 | Complex FWD/BWD averaging in `extractHarmonics()`; stale encoder-sample counter in all passes; return to center at 20–30 RPM | misc. | Robustness and calibration time (§11.1.3, §11.6) |

**Implementation order**: 4 → 5 → 1 → 2 → 7 → 3 → 6 → 8 → 9 → 10. Actions 4/5/7 are low-risk code changes; 1/2 change SysID; 3 and 6 depend on 4/5/7 and must be validated together; 9 is only needed if a residual speed dependence remains.

### 11.8 Applicability to Small Motors and the 90 RPM Tier

#### 11.8.1 Small motors ($J_{tmc} \approx 15$–120, $P = 7$–15, dominant orders 14–72)
*   The error model of §11.1 is motor-independent, so the same design applies.
*   Their loop bandwidth reaches the 15 Hz cap and their harmonics have higher orders, so $k\omega$ crosses the sensitivity peak already at Tier 1–2: **action 3 is mandatory** for them.
*   Action 1 must use the angle-domain window: light rotors reach 0.2 tr in a few tens of ms.
*   Low-resolution internal encoders (decimation > 1) make actions 4–5 more important than on the reference servo (decimation = 1).
*   Remaining limitation: stick-slip and magnetic-stiffness resonance on steppers ($P = 50$, orders 50/100) are not addressed by this design; Tier 0 stays the reference there. The frequency gate of action 6 does not exclude their orders at 90 RPM (H50 = 75 Hz, H100 = 150 Hz, both < 600 Hz); the top tier is rather limited by torque headroom and by the low stepper inertia (high $J\alpha_{peak}$ sensitivity to $\varepsilon$).

#### 11.8.2 Why 90 RPM becomes valid again
*   The 60 RPM cap protected against the $\varepsilon S$ artifact, not against a sampling limit. With action 3, tier vectors stay valid above the loop bandwidth.
*   Reference servo at 90 RPM: H36 = 54 Hz, H108 = 162 Hz — both below the 600 Hz gate.
*   A wider speed span (12 → 90 RPM, $S$ from 0.25 to 0.71) improves the conditioning of the $\hat{J}$ fit (action 3) and of any residual speed model (action 9).
*   Constraints: torque headroom (action 6), encoder latency compensation (action 4), and 1 rev windows (action 7) — 1 rev + warm-up ≈ 1.3 s per direction at 90 RPM.

#### 11.8.3 Why 1 rev FWD + 1 rev BWD
*   A full mechanical revolution is the only window that is integer-periodic for all selected orders at once; partial windows (current scale pass ≈ 0.3 rev) are integer-periodic only for the main harmonic and leak the 19 others into the projection.
*   FWD/BWD symmetry is required by action 3 (sensitivity conjugated in reverse) and cancels direction-dependent friction.
*   2 rev is not needed once leakage is removed: it only halves noise variance at twice the time.

**Validation criterion**: after actions 1–7, the tier vectors (amplitude **and** phase) of the main harmonics must agree within the noise floor across Tiers 0–3 up to 90 RPM, the fitted `speed_delta` must be ≈ 0, the fitted $\hat{J}$ must be lower than the current pulse value on the reference servo (expected $\varepsilon$ of +10 to +55 %), and $\tau_{lead}$ should fall in the 0.3–0.7 ms range. A Tier 3 / Tier 0 amplitude ratio close to the residual $\hat{J}/J$ before the fix confirms the inertia hypothesis.

