# TMC4671 Anti-Cogging and Speed-Ripple Compensation

This document describes what the firmware does: the physical model, the offline calibration (`TMC4671CoggingCalibrator`, `TMC4671_cogging.h/.cpp`) and the real-time feedforward (`TMC4671::applyTorqueWithAnticogging()`).

Units: angle $\theta$ in turns ($[0, 1)$), torque in Iq counts, $J$ in Iq/(rad/s²), $B$ in Iq/(rad/s), speed $\omega$ in turns/s unless stated otherwise. $\omega_k = 2\pi k \omega$ is the angular frequency of harmonic $k$.

---

## 1. Model

### 1.1 Plant

$$T_{motor} = J\,\alpha + B\,\omega_{rad} + T_C\,\text{sign}(\omega) - T_{cog}(\theta)$$

The cogging torque is periodic in the mechanical angle and is stored as a short Fourier series:

$$T_{cog}(\theta) \approx \sum_{n=1}^{20} A_n \sin(2\pi k_n \theta + \varphi_n)$$

### 1.2 Real-time compensation

$$T_{comp}(\theta, \omega) = s \sum_{n} G_{aa}(k_n\omega)\,\bigl(A_n + \delta_n S(\omega)\bigr)\,\sin\bigl(2\pi k_n\theta + \text{clip}(\omega_{k_n}\tau,\ \pm 1\ \text{rad}) + \varphi_n\bigr)$$

| Term | Meaning |
| :--- | :--- |
| $s$ | `cogging_scale`, global amplitude correction |
| $A_n, \varphi_n, k_n$ | static table (`Harmonic::amplitude`, `phase`, `order`) |
| $\delta_n$ | `speed_delta`: amplitude change at high speed, 0 unless measured |
| $S(\omega) = \lvert\omega\rvert / (\lvert\omega\rvert + \omega_c)$ | bounded speed factor, $\omega_c$ = `COGGING_RIPPLE_CORNER_VEL` = 0.6 turns/s (36 RPM) |
| $\tau$ | `cogging_phase_lead_time`: the torque acts $\tau$ after the angle it was computed for, so the synthesis looks ahead by $\omega_k\tau$ (capped at ±1 rad per harmonic) |
| $G_{aa}$ | linear fade-out of harmonics between 600 and 1000 Hz at 4 kHz (200–350 Hz at 1 kHz), avoids ZOH phase inversion |

The amplitude term is clipped to $[0, 3A_n]$ and the total to the torque limit. Axis `invertForce` applies to the game torque only; the motor torque is inverted only for a reversed external encoder.

### 1.3 Execution

* External encoder: the feedforward runs at **4 kHz** in `TMC_ExternalEncoderUpdateThread` (priority 33, woken by `TIM_TMC`), together with the `PHI_E_EXT` write. `turn()` only stores the game torque in an atomic.
* Internal encoder: `turn()` calls the feedforward at the 1 kHz axis rate.
* Speed: $\omega$ = wrapped position difference over the real elapsed time (`micros()`), EMA ≈ 50 Hz.
* Position: `getFilteredPosition()`, absolute angle modulo one turn, independent of `zeroenc` (external: `getPosAbs() % CPR`; ABN: raw counter `0x27`; SinCos/UVW: `0x46`; Hall: `0x3A`).

---

## 2. Calibration pipeline

Each step runs with everything identified before it applied. The order follows the dependencies:

| Quantity | Depends on | Measured at |
| :--- | :--- | :--- |
| Table $A, \varphi$ | nothing (lead and ripple vanish at ω ≈ 0) | 3 RPM |
| Scale $s$ | table | 12 RPM, no lead (lead effect negligible) |
| Lead $\tau$ | table, scale | 30 RPM (S3), then refined on the tiers |
| Ripple $\delta$ | table, scale, lead | speed tiers, everything applied |

### Step 1 — Encoder

* Physical CPR: external `getCpr()`, ABN `abnconf.cpr`, SinCos/UVW `clip(aencconf.cpr, 1, 16) × 4096`.
* `calib_rpm` = 3 RPM (6–10 RPM below 16384 CPR).
* Decimation: $\lceil 4 f_{loop} / (\text{CPR} \cdot \text{rpm}/60) \rceil$, clipped to 1–16, so each control step sees ≥ 4 counts. Gains are derated by $1/\sqrt{\text{decimation}}$.

### Step 2 — System identification

1. **Breakout**: fine torque ramp (+25 / +50 / +100 Iq) until the rotor moves 0.005 rev.
2. **Inertia**: per direction, two torque pulses $T_1 < T_2$ from a 10 RPM rolling start, over the same window $\Delta\theta$ = 0.12 rev. Energy balance per pulse:

   $$T\Delta\theta - B W_v - W_{cog} - T_C\Delta\theta = \tfrac{J}{2}(\omega_{out}^2 - \omega_{in}^2), \qquad W_v = \int \omega\, d\theta$$

   The difference of the two pulses cancels $T_C$ and the cogging work:

   $$J = \frac{2(T_2 - T_1)\Delta\theta - B(W_{v,2} - W_{v,1})}{\Delta\omega_2^2 - \Delta\omega_1^2}$$

   Speeds are least-squares slopes over 2 ms (no filter lag). A pulse is aborted above 300 RPM; $T_2$ is retried lower (×0.7 / ×0.75, $T_2 - T_1 \ge 300$) if it overspeeds or exits above 90 RPM, where the viscous term dominates. The rotor is actively braked after each pulse.
3. **Friction**: steady-state torque at 15 and 45 RPM, FWD and BWD averaged, after 1 s settling, over an integer number of pole-pair periods:

   $$B = \frac{\bar T_{45} - \bar T_{15}}{\omega_{45} - \omega_{15}}, \qquad T_C = \bar T_{15} - B\,\omega_{15}$$

   $J$ is then refined with the measured $B$. A warning is logged if $B\omega_{exit}$ exceeds 10 % of the net pulse torque.
4. **Cascade** (turn units $J_t = 2\pi J$, $B_t = 2\pi B$, $\omega_n = 2\pi f_{bw}$, $f_{bw} = \text{clip}(16.5 - 0.0047\,J_{\times100},\ 6,\ 15)$ Hz):

   $$K_p = 1.6\,\omega_n^2 J_t, \quad K_v = 2.2\,\omega_n J_t - B_t, \quad K_i = 0.15\,\omega_n^3 J_t$$

   Characteristic polynomial $s^3 + 2.2\omega_n s^2 + 1.6\omega_n^2 s + 0.15\omega_n^3$: slow real pole ≈ $0.11\,\omega_n$, pair ≈ $(1.05 \pm 0.53j)\,\omega_n$. Discrete limits $K_p \le 0.25 J_t/\Delta t^2$, $K_v \le 0.35 J_t/\Delta t$, $K_i \le 5\times10^5$. Conditional anti-windup. Gains are tuned once with the provisional $J$, then again with the refined $J$ and $B$.

`coggingSpeedP` / `coggingSpeedI` ≠ 0 bypass the identification (manual gains, $K_v = 0$).

### Step 3 — Tracking validation

2.5 s at `calib_rpm`; abort if the tracking error exceeds 5°.

### Step 4 — Static table

1 rev FWD + 1 rev BWD of measured angle at `calib_rpm`, after a 1.5 s warm-up. The magnetic torque is the cascade command minus inertia:

$$-T_{cog}(\theta) = u_{aligned} - J\alpha - T_{friction}, \qquad u_{aligned} = \tfrac12(u[n-1] + u[n-2])$$

$u_{aligned}$ is the command the second difference $p[n] - 2p[n-1] + p[n-2]$ responds to (ZOH double integrator).

* $\alpha = \omega\, d\omega/d\theta$ is even in $\omega$ (same spatial sign FWD and BWD), so it is subtracted, not averaged out.
* Friction is odd in $\omega$ and cancels in the **complex** FWD/BWD average $\vec A_k = \tfrac12(\vec V_{k,FWD} + \vec V_{k,BWD})$.
* DFT over orders 1–127, unfiltered, with an exact `sinf`/`cosf` seed and angle-addition recurrence (full encoder precision up to H127). Convention: $c = \tfrac{2}{N}\sum x\cos k\theta$, $s = \tfrac{2}{N}\sum x\sin k\theta$, $A = \lvert(c, s)\rvert$, $\varphi = \text{atan2}(c, s)$.
* Selection: the 20 largest orders with $k \ge 4$ (H1–H3 are eccentricity or wheel imbalance). The **main harmonic** is the largest one; it is the reference for the scale, the lead and the tiers.
* Diagnostics: H1–H7 amplitudes are logged; H1 > 5000 flags eccentricity; with `COGGING_CALIB_ENABLE_ID_DIAG`, H3/H6 on Id > 500 flags a phase imbalance.

### Stabilized pass (steps 5, 6, 7)

Every pass has the same history in both directions:

`HOLD` (standstill under position control) → `RAMP` (jerk-limited S-curve, $J a$ feedforward) → `SETTLE` (mean errors stable) → `MEASURE` (1 rev of measured angle) → `RAMP DOWN` → `HOLD`.

* Ramp acceleration $v/0.3$ s, capped by the torque budget ($J a \le$ 30 % of the torque left after friction and the full table) and by 2 turns/s², floored at a 2 s ramp; acceleration rise/fall time 0.1 s.
* Settle: $\lvert\bar e\rvert$ < 0.1°, $\lvert\bar e_v\rvert$ < 5 % of $v$, for 200 ms, after at least $300 + 200\,v$ ms. Thresholds are raised when needed by the residual cogging ripple $x_{cog} = 0.5A / \max(K_p, K_v\omega_{cog}, J_t\omega_{cog}^2)$ and the stale-encoder sawtooth $x_{enc} = v(T_{enc} - \Delta t)$.
* Plant feedforward on the reference: $T_C\,\text{sat}(v/\varepsilon) + B\omega + J a$. Table feedforward at every tick, as in run time, with the pass scale and lead (on $v_{ref}$, noise-free).
* Velocity and acceleration use the **nominal** $\Delta t$: positions are sampled on the timer tick and stay regular, while the loop wake-up jitters (≈ 100 µs RMS). Dividing by the wake-up period would inject that jitter into $\omega$ and $\alpha$.
* Output: 2/N DFTs of $u_{aligned}$ ($\vec U$) and $\alpha$ ($\vec A$) on every table harmonic, and of the residual $r = u_{aligned} - J\alpha$ on the main harmonic. Statistics: settle time, max error, max Iq, stale samples, loop jitter, longest loop period.

### Step 5 — Scale

The main-harmonic residual, projected on the table phase ($r_c\sin\varphi + r_s\cos\varphi$), is linear in $s$:

$$R(s) = R(0) + s\,(R(1) - R(0)) \quad\Rightarrow\quad s = \text{clip}\left(\frac{-R(0)}{R(1) - R(0)},\ 0,\ 1.5\right)$$

Two passes pairs (scale 0 and 1), 1 rev FWD + 1 rev BWD at max(`calib_rpm`, 12) RPM, no lead. Fallback 1.0 if the slope is below 1 Iq. The log reports the residual measured at scale 1 (the 2-point fit is zero by construction).

### Step 6 — Phase lead S3

30 RPM FWD + BWD, final table and scale, **no lead**. A feedforward applied $\tau$ late acts as $A\sin(k\theta + \varphi - \omega_k\tau)$; the loop supplies the remainder $A\,\omega_k\tau\cos(k\theta + \varphi)$, which is the quadrature residual:

$$q = r_c\cos\varphi - r_s\sin\varphi = A_{eff}\,\omega_k\,\tau \quad (\omega \text{ signed})$$

$q$ flips with the direction, a table error does not:

$$\tau_{S3} = \frac{q_F - q_B}{2A_{eff}\,\lvert\omega_k\rvert}, \qquad \sigma_{S3} = \frac{2\max(0.2\ \text{Iq},\ \lvert q_F + q_B\rvert/2)}{2A_{eff}\,\lvert\omega_k\rvert}$$

$\tau_{S3}$ is the provisional lead of step 7 if it lies in $[0, \tau_{max}]$ with $\sigma$ < 0.6 ms, and one source of the final combination.

### Step 7 — Speed tiers

10 / 15 / 30 / 60 / 90 RPM, 1 rev FWD + 1 rev BWD each (the only window periodic for every harmonic at once), final table, scale and provisional lead applied.

* **Headroom**: $T_C + \sum A + B\omega \le 0.85\,T_{max}$ caps the tier speeds; a tier is skipped if it falls below its minimum (45 RPM for the 60 RPM tier, 72 RPM for the 90 RPM tier) or onto the previous one.
* **Frequency gate**: harmonic $k$ is used at speed $\omega$ only if $k\omega \le f_{gate} = \min(f_{control}/5,\ 600\ \text{Hz})$ (200 Hz on the 1 kHz path).

**7.1 Passes** — one line per pass (settle, error, Iq, loop jitter, longest loop period).

**7.2 Inertia fit** — outliers first, per (tier, direction): $\lvert\vec U - J\vec A\rvert > A_0\,(0.5 + S(\omega))$. Then, with $\vec U = J\vec A + \vec R$ and $\vec R$ speed-invariant per (direction, harmonic), centering over the tiers removes $\vec R$:

$$\hat J = \frac{\sum \vec U' \cdot \vec A'}{\sum \lvert\vec A'\rvert^2}, \qquad \sigma_J = \sqrt{\frac{\text{res}}{\text{dof}\cdot\sum\lvert\vec A'\rvert^2}}, \quad \text{dof} = 2\,n_{pts} - 2\,n_{groups} - 1$$

$\hat J$ is used ($J_{eff}$) only if $\hat J/\sigma_J \ge 3$ and $\hat J \in [0.3, 1.5]\,J$; it never overwrites $J$. A latency scan (0–500 µs) is logged for information.

**7.3 Per-tier reconstruction** — needed feedforward = applied feedforward + residual:

$$\vec F = s A e^{j(\varphi + \text{lead}_k)} + (\vec U - J_{eff}\vec A)$$

* $\lvert\vec F\rvert / s$ is the amplitude in table units (comparable with $A_0$ and $\delta$).
* $\arg\vec F$ contains the total delay. A delay $D$ shifts the phase by $+\omega_k D$ FWD and $-\omega_k D$ BWD:

  $$\tau_t = \frac{\varphi_F - \varphi_B}{2\omega_k}, \qquad \sigma_t = \frac{\max(0.05\ \text{rad},\ \lvert A_F - A_B\rvert / A)}{2\omega_k}$$

* A tier is **coherent** if $\lvert A_F - A_B\rvert \le \max(2,\ 0.15 A_0)$ and its amplitude stays below $A_0(1.3 + S(\omega))$. A real speed effect is symmetric, a timing artifact is not. Only coherent tiers feed the ripple fit and the lead.
* **J·A check** (30–60 RPM): an angle-fixed position error $x_0$ looks like an acceleration $A = \omega_k^2 x_0$, so $\lvert A\rvert/\omega^2$ is constant. If its spread is < 25 % and $\hat J/J$ < 0.3, the acceleration is not caused by torque (encoder error, rotor/encoder twist) and subtracting $J\vec A$ would fabricate a speed-dependent amplitude: every ripple $\delta$ is blocked. The log shows $A(J{=}0)$, $A(J)$ and $\lvert A\rvert/\omega^2$ per tier.

**7.4 Ripple** — per harmonic, line through the origin over the coherent tiers:

$$A_t - A_0 = \delta\,(S(\omega_t) - S_0), \qquad \delta = \frac{\sum \Delta S\,\Delta A}{\sum \Delta S^2}, \qquad \sigma_\delta = \sqrt{\frac{\text{res}/(n-1)}{\sum\Delta S^2}}$$

Only for **cogging orders** (multiples of the main order; electrical orders do not follow $S(\omega)$) and from tiers where $k\omega \ge 3$ Hz (below, the amplitude reflects tracking, not torque). Applied if $n \ge 3$, $\lvert\delta\rvert > 3\sigma_\delta$ and $\lvert\delta\rvert \ge \max(2\ \text{Iq},\ 0.15 A_0)$, clipped to $[-0.3, 0.5]\,A_0$, with the re-base $A_0' = A_0 - \delta S_0$ so that the run-time $A_0' + \delta S(\omega)$ matches the fit. Every applied harmonic is logged.

**7.5 Phase lead** — inverse-variance weighted mean of S3 (σ floored at 0.6 ms, its run-to-run scatter) and the coherent tiers:

$$\tau = \frac{\sum \tau_i/\sigma_i^2}{\sum 1/\sigma_i^2}, \qquad \sigma = \frac{\max(1, \text{Birge})}{\sqrt{\sum 1/\sigma_i^2}}, \qquad \text{Birge} = \sqrt{\chi^2/(n-1)}$$

Up to two outliers are removed (> 3 combined σ from the mean of the others). Accepted if $n \ge 2$, $0 \le \tau \le$ `COGGING_LEAD_MAX_S` (2.5 ms), $\sigma$ < 0.25 ms and $\sigma$ < 30 % of $\tau$; otherwise `COGGING_LEAD_DEFAULT_S` (0.8 ms).

### Step 8 — Save and return to center

* Flash: table, enable flag, scale (×10000) and lead (µs).
* Return to 0 with $v_{ref} = -\text{sign}(p)\min(v_{max}, \sqrt{2 a_{max}\lvert p\rvert})$, $v_{max}$ = 20–30 RPM, $a_{max}$ = 1 rev/s². Exit after $\lvert p\rvert$ < 0.005 rev and $\lvert\omega\rvert$ < 0.02 rev/s for 300 ms; dynamic timeout.
* Resume directly in `Running` / `Shutdown` / `waitPower` without `EncoderInit` (keeps the phase origin).

Without power, a synthetic DFT (H13 + H36) exercises the table path only.

---

## 3. Console output

```
=== COGGING CALIBRATION ===
== STEP 1/8  Encoder  (External, CPR 4194304) ==
== STEP 2/8  System identification  (breakout, inertia, friction) ==
-- 2.1 Breakout torque / 2.2 Inertia J / 2.3 Friction
== STEP 3/8  Tracking validation ==
== STEP 4/8  Static cogging table ==
-- 4.1 Harmonic extraction
== STEP 5/8  Cogging scale fit ==
== STEP 6/8  Phase lead measurement ==
== STEP 7/8  Speed tiers ==
-- 7.1 Passes / 7.2 Inertia fit / 7.3 Main harmonic per tier / 7.4 Ripple / 7.5 Phase lead
== STEP 8/8  Save and return to center ==
== SUMMARY ==
```

Lines: `   detail`, `   -> result`, `   ! warning`. Tier tags: `INCOHERENT` (FWD/BWD asymmetric), `IGNORED` (outlier), `EXCL` (direction excluded from the J fit), `DROPPED` (lead outlier). The summary reports the main harmonic, scale and residual, lead and its source (`measured` / `default`), J·A diagnostic, applied ripple, tiers used and worst loop period.

---

## 4. Commands and persistence

| Command | Meaning |
| :--- | :--- |
| `calibrateCogging` | Run the calibration (rejected on E-stop, HardError, missing motor type, unaligned encoder or ADC) |
| `cogging` | Enable / disable the compensation |
| `coggingScale` | Scale ×10000, clipped to ±1.5 |
| `coggingLead` | Phase lead in µs (0–2500, 0 = off); RAM until `save` |
| `coggingSpeedP`, `coggingSpeedI` | Manual calibration gains (0 = automatic) |
| `coggingTable` | Get: `lead_us:<us>,harm:(<k>:<A×10>:<phase_mrad>:<delta>,...)`; set 0: clear and save |

Flash: `Harmonic` = 12 bytes (`static_assert`), 20 entries at `COGGING_TABLE_FLASH_START_ADDRESS`; EEPROM `ADR_TMCx_COGGING_CAL / _SCALE / _LEAD`. On restore, invalid entries (NaN, negative, order ≥ 128) are cleared, `speed_delta` is clipped to $[-0.8, 2]\,A$, and a missing or erased lead falls back to 0.8 ms.

---

## 5. Constants (`TMC4671_cogging.h`)

| Constant | Value | Role |
| :--- | :--- | :--- |
| `COGGING_CALIB_TIME_PER_REV_S` | 20 | static pass: 3 RPM |
| `COGGING_CALIB_DFT_HARMONICS` | 128 | analysed orders |
| `COGGING_CALIB_ENABLE_ID_DIAG` | defined | Id phase-imbalance diagnostic |
| `COGGING_LEAD_DEFAULT_S` | 0.8 ms | default lead |
| `COGGING_LEAD_MIN_US` / `MAX_US` / `MAX_S` | 0 / 2500 / 2.5 ms | lead range |
| `COGGING_RIPPLE_CORNER_VEL` | 0.6 turns/s | $\omega_c$ of $S(\omega)$ |
| `COGGING_HARMONICS_COUNT` | 20 | table size (`target_constants.h`) |

---

## 6. Resources and safety

* **Memory**: static DFT 4 × 128 floats (+2 with the Id diagnostic), `CoggingTierBuffers` 5 × 2 × 20 × 4 floats (3.2 kB), pass statistics; all on the FreeRTOS heap during calibration, freed in `cleanup`. Permanent: 240 bytes of table.
* **Pacing**: calibration loops wait on `TIM_TMC` (external encoder) or `TIM_CALIBRATION`, with a 50 ms timeout so the watchdog is never blocked.
* **Safety**: `isEstopActive()` checks the emergency flag, `brake_failure`, `E_STOP_Pin` and TMC4671 `ENABLE_IN` (every 50 ms) inside every loop; `applySafeTorque()` clamps the torque and cuts the power stage on E-stop. Calibration-related configuration commands are rejected while a calibration runs.

---

## 7. Known limitations

* **Loop timing**: the calibration loop misses up to 3–4 ticks (longest period ≈ 950 µs for 250 µs). This blurs the command/position alignment at 60–90 RPM; those tiers are often incoherent and excluded automatically. Fixing it requires removing the preemption at the source.
* **Tier inertia fit**: $\hat J$ is typically ≈ 0.1 × the identified $J$ and rejected; $J$ from step 2 is used. The J·A check covers the angle-fixed-error case; other causes are not modelled.
* **Phase lead**: S3 alone scatters between runs; the tiers (10–30 RPM) are the reliable source, typically 1.2–1.4 ms on the reference servo.
* **Ripple**: applied only when the tiers show a significant, FWD/BWD-consistent trend on cogging orders; otherwise $\delta = 0$.
* **Small motors**: thresholds are adaptive (encoder refresh, residual ripple, loop gains) but have only been validated on the reference servo (MiGe 130ST-M15015, 4,194,304 CPR BiSS-C, 4 kHz).
