# Encoders, State Estimation and FFB Filtering — Consolidated Analysis (OpenFFBoard, `refactor/encoder`)

> This document replaces the previous French consolidated analysis (five merged reports plus the DMA to-do list). It keeps the conclusions and drops the exploratory material.
> Code references point to the `refactor/encoder` branch. Pre-PR references point to `development` (merge-base `028b517`).

## Contents

1. [Problem statement: cascaded Biquads, phase lag and damping](#1-problem-statement-cascaded-biquads-phase-lag-and-damping)
2. [Filtering algorithms study](#2-filtering-algorithms-study)
   - 2.1 [Comparison table](#21-comparison-table)
   - 2.2 [Focus on the PLL](#22-focus-on-the-pll-kinematicpll)
3. [Class and flow diagrams](#3-class-and-flow-diagrams)
   - 3.1 [Existing class diagram (before the PR)](#31-existing-class-diagram-before-the-pr)
   - 3.2 [Proposed class diagram](#32-proposed-class-diagram)
   - 3.3 [Existing data flow per encoder category](#33-existing-data-flow-per-encoder-category-before-the-pr)
   - 3.4 [Proposed unified data flow](#34-proposed-unified-data-flow)
4. [Impact per encoder](#4-impact-per-encoder)
5. [Work log (commits)](#5-work-log-commits)
6. [Remaining work (to-do)](#6-remaining-work-to-do)
7. [Kalman vs PLL: why the Kalman filter was unstable and rejected](#7-kalman-vs-pll-why-the-kalman-filter-was-unstable-and-rejected)

---

## 1. Problem statement: cascaded Biquads, phase lag and damping

On `development`, `Axis::updateMetrics()` runs at 1 kHz and derives speed and acceleration by backward Euler differentiation:

$$\omega[k] = \frac{\theta[k]-\theta[k-1]}{T_s}, \qquad a[k] = \frac{\omega[k]-\omega[k-1]}{T_s}$$

Differentiation amplifies quantization noise, so the result is smoothed by **two cascaded stages of 2nd-order IIR low-pass Biquads**:

| Stage | Location | Typical setting |
| :--- | :--- | :--- |
| 1. Metric filter | `Axis` (speed and accel) | $f_c$ = 40–180 Hz (speed), 40–120 Hz (accel), $Q$ = 0.30–0.55 |
| 2. Effect filter | `Axis` (`damperFilter`, `frictionFilter`, `inertiaFilter`) and `EffectsCalculator` (HID conditional effects) | $f_c$ ≈ 40–60 Hz |

**Consequences:**

- **Phase lag.** A 2nd-order Biquad at 40 Hz adds about 90° of phase at 40 Hz, i.e. about 6.25 ms of group delay. Two stages in series exceed 120° of phase in the 5–25 Hz band where the driver's hands act.
- **Damping becomes energy injection.** A damper must produce $T = -B\,\omega$, in phase opposition with the real speed. With a delayed $\omega$, the torque gets a component in phase with position or acceleration. The effect is no longer passive: it injects mechanical energy and causes hands-off oscillations (wobble).
- **Forced over-filtering.** The usual user workaround is to lower the cutoff or the damper gain, which makes the wheel feel vague and delayed. It treats the symptom by increasing the cause.

**Goal of the PR:** remove the derivative and the Biquads from `Axis`, and move the estimation of position, speed and acceleration into the `Encoder`. The estimator must be fast enough for FOC commutation and clean enough for FFB effects without extra filtering.

---

## 2. Filtering algorithms study

### 2.1 Comparison table

CPU cost is in Cortex-M4F cycles per update. Phase lag is the speed-estimate delay in the 5–25 Hz band.

| Algorithm | Noise | Phase lag | CPU | Stability / robustness | Verdict |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Euler + cascaded Biquads** (pre-PR) | High if $f_c$ > 60 Hz | **≈ 6 ms per stage** | ~15 | Filter is stable, but the closed haptic loop is not passive | **Removed** |
| **Kalman, 3 states $[\theta,\omega,\alpha]$** (first PR attempt) | Good in theory | Bad on shocks | ~180 (division, 3×3 matrix) | **Diverged on hardware** (see §7) | **Rejected** |
| **Kalman, 2 states $[\theta,\omega]$** | Good | < 0.5 ms | ~50 (`VDIV`) | Stable, but sensitive to `dt` jitter and to CRC losses; ζ ≈ 0.707 | **Rejected** (see §7.3) |
| **α-β / α-β-γ (fixed gains)** | Good | < 0.5 ms | ~15 | Linear time-invariant (LTI) | Equivalent to a PLL, but tuning is less intuitive |
| **Type-II tracking loop (PLL)** | Good, no static error | ≈ 0 at constant speed, < 0.3 ms | **~12**, no division | LTI, critical damping ζ = 1 imposed | **Selected** |
| **Causal Savitzky-Golay FIR** (N = 5 at 10 kHz) | Excellent on 22-bit encoders | Fixed, 0.2 ms | ~8 | FIR, always stable | Good for high resolution only; poor on low CPR |
| **T-method (EXTI pulse timing)** | Excellent at low speed | Variable | **>100 k IRQ/s at 600 rpm, 2500 PPR** | Saturates the RTOS | **Rejected** (EXTI removed from `EncoderLocal`) |
| **CIC decimation 10 kHz → 1 kHz** | +10 dB SNR | Small | 3 integer additions | Stable | Not needed: the PLL already band-limits |
| **Disturbance observer (DOB)** | — | 0 on motor-induced acceleration | Medium | Needs a motor model ($J$, $K_t$) | Out of scope |

### 2.2 Focus on the PLL (`KinematicPLL`)

`KinematicPLL` (`Firmware/FFBoard/Src/KinematicPLL.cpp`) is a Type-II tracking loop. It works in **continuous multi-turn rotations**, with no modulo wrapping, so it has no topological jump at half-turns.

**Core loop** (critical damping, $K_p = 2\zeta\omega_n$, $K_i = \omega_n^2$, $\zeta = 1$):

$$\begin{aligned}
e[k] &= \theta_{mes}[k] - \theta_{est}[k-1] \\
I[k] &= \mathrm{clip}\big(I[k-1] + K_i\,e[k]\,\Delta t,\ \pm V_{max}\big) \\
v_{est}[k] &= \mathrm{clip}\big(K_p\,e[k] + I[k],\ \pm V_{max}\big) \\
\theta_{est}[k] &= \theta_{est}[k-1] + v_{est}[k]\,\Delta t
\end{aligned}$$

Continuous-time transfer function, with no overshoot for ζ = 1:

$$H(s) = \frac{2\zeta\omega_n s + \omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$

**Three outputs, decoupled by consumer:**

| Getter | Signal | Consumer | Filtering |
| :--- | :--- | :--- | :--- |
| `getRawSpeed()` | $v_{est}$ (fast PI output) | `ExternalEncoderAdapter` (FOC phiE extrapolation) | None, minimum delay |
| `getSpeed()` | `vel_ffb`, low-pass on the integrator (`tau_vel`) | `Axis` Damper/Friction | Total 3rd order, no `kp·e` jumps |
| `getAccel()` | Derivative of `vel_ffb`, then RC (`tau_accel`) | Inertia, Hands-Off detection | Total 4th order, **never fed back** into the loop |

**Safeguards:**

- **Physical clamps:** `max_rps` (default 11.14 rot/s ≈ 668 rpm) and `MAX_ACCEL` = 318.3 rot/s² can be configured with `setVelocityLimits()`.
- **Outlier gating independent of saturation:** a sample is rejected if $|e| > $ `gating_rps·dt`. The PLL coasts down (`vel *= 0.95`), then re-anchors after 3 consecutive rejections. This absorbs CRC errors and EMI glitches.
- **`reanchor()`** on every `setPos()`: re-centering moves the estimate without creating a speed spike.
- **Reset if `dt` > 50 ms**, or if `dt` is zero or negative.
- **Discrete stability bound.** The explicit-Euler discretization is stable only if $\omega_n T < 2(\sqrt2-1) \approx 0.83$, i.e. $f_n < 0.13\,f_s$. Damping degrades from $\omega_n T \approx 0.3$. `update()` therefore enforces $f_n \le 0.05\,f_s$ (`c86a2ae`).
- **Tuning: one `KinematicPLL` per encoder, parameter set chosen by a functional key.**

  **Current state (`refactor/encoder` up to `eef9556`).** Coefficients are hardcoded in several files and selected with a lazy `last_cpr` test right before each update:

  | Encoder | $f_n$ / vel_fc / accel_fc | Where it is set today |
  | :--- | :--- | :--- |
  | External, CPR ≥ 65536 | 130 / 90 / 40 Hz | `Encoder.cpp:119` |
  | External, CPR 16384 – 65535 | 75 / 55 / 28 Hz | `Encoder.cpp:121` |
  | External, CPR < 16384 | 45 / 45 / 22 Hz | `Encoder.cpp:123` |
  | TMC4671 integrated (ABN/AENC, 1 kHz) | 65 / 55 / 28 Hz | `TMC4671.cpp:1932` |
  | TMC4671 Hall, ODrive, VESC, RMD, SimpleMotion | 30 / 32 / 18 Hz | `TMC4671.cpp:1923`, `ODriveCAN.cpp:431`, `VescCAN.cpp:497`, `RmdMotorCAN.cpp:177`, `MotorSimplemotion.cpp:127` |

  Note: the signature is `setTuning(fn, damping, accel_fc, vel_fc)`, so the code reads `130, 1, 40, 90`.

  Problems: values are duplicated across six files; `Encoder::updateState()` calls the virtual `getCpr()` on every tick (up to 10 kHz, in ISR); integrated-encoder drivers bypass `Encoder` entirely and call `pll.update()` directly; `TMC4671` uses `last_cpr = 1` as a "Hall mode" marker; a CDC CPR change can retune the PLL while an ISR `update()` runs.

  **Validated design (not yet implemented).** All coefficients move to a single table in `Encoder.h`, indexed by a functional key:

  ```cpp
  struct PllTuning { float fn_hz; float damping; float accel_fc_hz; float vel_fc_hz; };

  enum class PllTuningId : uint8_t {
      GENERIC_DEFAULT,     // fallback, CPR unknown
      GENERIC_LOW_RES,     // external, CPR < 16384
      GENERIC_MEDIUM_RES,  // external, 16384 <= CPR < 65536
      GENERIC_HIGH_RES,    // external, CPR >= 65536
      TMC_INTEGRATED,      // TMC4671 ABN / SinCos / UVW, 1 kHz
      TMC_HALL,            // TMC4671 Hall, velocity-fed
      BUS_DRIVER,          // ODrive, VESC, RMD, SimpleMotion
      COUNT
  };

  static constexpr PllTuning PLL_TUNINGS[] = { /* one row per PllTuningId */ };
  ```

  | `PllTuningId` | $f_n$ / vel_fc / accel_fc | Selected by |
  | :--- | :--- | :--- |
  | `GENERIC_DEFAULT` | 45 / 45 / 22 Hz | `Encoder::getPllTuningId()` when CPR = 0 |
  | `GENERIC_LOW_RES` | 45 / 45 / 22 Hz | `Encoder::getPllTuningId()` from CPR |
  | `GENERIC_MEDIUM_RES` | 75 / 55 / 28 Hz | idem |
  | `GENERIC_HIGH_RES` | 130 / 90 / 40 Hz | idem |
  | `TMC_INTEGRATED` | 65 / 55 / 28 Hz | `TMC4671::getPllTuningId()` |
  | `TMC_HALL` | 30 / 32 / 18 Hz | `TMC4671::getPllTuningId()` when `enctype == hall` |
  | `BUS_DRIVER` | 30 / 32 / 18 Hz | override in `ODriveCAN`, `VescCAN`, `RmdMotorCAN`, `MotorSimplemotion` |

  Mechanism:
  - `virtual PllTuningId Encoder::getPllTuningId()` — the base implementation maps CPR to `GENERIC_*`; drivers override it.
  - `Encoder::requestPllRetune()` sets a `pllRetunePending` flag. It is called from the constructor and from every setter that changes the key (CPR, bit length, `setEncoderType()`, mode switch). The `last_cpr` member disappears.
  - The single update path is split in two, and **every encoder (external and integrated) goes through it**:
    - `Encoder::updateStateFromPosition(float pos_rot, float dt)` (renamed from `updateState()`),
    - `Encoder::updateStateFromVelocity(float vel_rps, float dt)` (new, for Hall / ODrive).

    Both apply `setTuning(PLL_TUNINGS[getPllTuningId()])` only if `pllRetunePending` is set, then call `pll.update()` / `pll.updateFromVelocity()` and `EncoderManager::updateAdaptersForEncoder()`.
  - Effects: one place to tune; no virtual call per tick in steady state; no `last_cpr` tricks; integrated drivers get the same retune and adapter behavior as external encoders. The retune still happens in the update context, so the non-atomic `setTuning()` vs ISR race disappears.

**FFB side after the PR:** `Axis` reads `getSpeed()` and `getAccel()`, applies a light 1 kHz anti-imaging smoothing (0.43 on speed, 0.27 on acceleration), and computes friction as a continuous `tanhf(speed / 58)` with no `sign()` discontinuity. The effect Biquads have been removed from `Axis` and `EffectsCalculator` (`47a6627`). The HID/CDC commands (`damper_f`, `friction_f`, ...) are kept for Configurator compatibility.

---

## 3. Class and flow diagrams

### 3.1 Existing class diagram (before the PR)

On `development`, `Encoder` only exposes position. Speed and acceleration are computed in `Axis`. Each SPI encoder and each CAN driver owns its own FreeRTOS thread, and `TMC4671` forwards the external encoder angle from its own timer (`TIM_TMC`, 4 kHz).

```mermaid
classDiagram
    class Encoder {
        <<ChoosableClass>>
        +getPos() int32_t
        +getPos_f() float
        +getPosAbs() int32_t
        +getPosAbs_f() float
        +setPos(int32_t)
        +getCpr() uint32_t
    }
    class MotorDriver {
        <<ChoosableClass>>
        +turn(int16_t)
        +getEncoder() Encoder*
        +hasIntegratedEncoder() bool
    }
    class Axis {
        -Biquad speedFilter
        -Biquad accelFilter
        -Biquad damperFilter
        -Biquad frictionFilter
        -Biquad inertiaFilter
        +updateMetrics()
    }
    class EffectsCalculator {
        -Biquad per conditional effect
    }
    class EncoderLocal { ExtiHandler, TimerHandler }
    class EncoderBissC { Thread, SPIDevice }
    class MtEncoderSPI { Thread, SPIDevice }
    class EncoderTW39 { Thread, SPIDevice }
    class EncoderSSI { SPIDevice }
    class TMC4671 { TimerHandler TIM_TMC, reads drvEncoder }
    class ODriveCAN { Thread, CanHandler }
    class VescCAN { CanHandler }
    class RmdMotorCAN { Thread, CanHandler }
    class MotorSimplemotion { UARTDevice }

    Encoder <|-- EncoderLocal
    Encoder <|-- EncoderBissC
    Encoder <|-- MtEncoderSPI
    Encoder <|-- EncoderTW39
    Encoder <|-- EncoderSSI
    Encoder <|-- TMC4671
    Encoder <|-- ODriveCAN
    Encoder <|-- VescCAN
    Encoder <|-- RmdMotorCAN
    Encoder <|-- MotorSimplemotion
    MotorDriver <|-- TMC4671
    MotorDriver <|-- ODriveCAN
    MotorDriver <|-- VescCAN
    MotorDriver <|-- RmdMotorCAN
    MotorDriver <|-- MotorSimplemotion
    Axis --> Encoder : getPos_f() at 1 kHz
    Axis --> MotorDriver
    TMC4671 --> Encoder : drvEncoder (polled in TIM_TMC)
```

### 3.2 Proposed class diagram

Each `Encoder` owns a `KinematicPLL` and publishes position, speed and acceleration. `EncoderManager` (`TIM_ENC` plus one thread) schedules reads of external encoders. `ExternalEncoderAdapter` decouples the FOC phiE injection from the motor driver through `MotorDriver::setExternalPhiE()`.

```mermaid
classDiagram
    class KinematicPLL {
        -pos_est, vel_est, vel_ffb, accel_est
        +setTuning(fn, zeta, accel_fc, vel_fc)
        +setVelocityLimits(max_rps, gating_rps)
        +update(pos_rot, dt)
        +updateFromVelocity(vel_rps, dt)
        +reanchor(pos_rot)
        +getPos() / getRawSpeed() / getSpeed() / getAccel()
    }
    class Encoder {
        <<abstract>>
        #KinematicPLL pll
        +getPos()* int32_t
        +getCpr()* uint32_t
        +getPosAbs() int32_t  (passive)
        +getPos_f() / getPosAbs_f()
        +getSpeed() / getRawSpeed() / getAccel()
        +getScaler() uint32_t
        +triggerRead()  (only I/O entry point)
        +getLastUpdateTime() uint32_t
        +updateStateFromPosition(pos_rot, dt)
        +updateStateFromVelocity(vel_rps, dt)
        +getPllTuningId()* PllTuningId
        +requestPllRetune()
        +setPos(int32_t)  (calls pll.reanchor)
    }
    class PllTuning {
        <<struct>>
        fn_hz, damping, accel_fc_hz, vel_fc_hz
    }
    class PllTuningId {
        <<enumeration>>
        GENERIC_DEFAULT
        GENERIC_LOW_RES
        GENERIC_MEDIUM_RES
        GENERIC_HIGH_RES
        TMC_INTEGRATED
        TMC_HALL
        BUS_DRIVER
    }
    class EncoderManager {
        <<TimerHandler, Thread>>
        -active_encoders
        -adapters
        +registerEncoder() / deregisterEncoder()
        +registerAdapter() / deregisterAdapter()
        +updateAdaptersForEncoder(Encoder*)
        +timerElapsed()  (TIM_ENC)
        +updateTimerState()  (stops timer when idle)
    }
    class ExternalEncoderAdapter {
        -MotorDriver* motor
        -Encoder* encoder
        +update()  phiE = pos + rawSpeed * sample_age
    }
    class MotorDriver {
        <<interface>>
        +setExternalPhiE(float phiE)
        +hasIntegratedEncoder() bool
    }
    class TMC4671 {
        +setExternalPhiE()  lock-free mailbox, 0x1C
        +triggerRead()  0x6B (+0x6A Hall), 1 kHz
        +getPos()  passive, lastRawPos
        +getPllTuningId()  TMC_INTEGRATED / TMC_HALL
    }
    class Axis {
        +updateMetrics()  reads getSpeed()/getAccel()
    }

    Encoder *-- KinematicPLL
    Encoder ..> PllTuningId : getPllTuningId()
    Encoder ..> PllTuning : PLL_TUNINGS[id]
    Encoder <|-- EncoderLocal
    Encoder <|-- EncoderBissC
    Encoder <|-- MtEncoderSPI
    Encoder <|-- EncoderSSI
    Encoder <|-- EncoderTW39
    Encoder <|-- TMC4671
    Encoder <|-- ODriveCAN
    Encoder <|-- VescCAN
    Encoder <|-- RmdMotorCAN
    Encoder <|-- MotorSimplemotion
    MotorDriver <|-- TMC4671
    MotorDriver <|-- ODriveCAN
    MotorDriver <|-- VescCAN
    MotorDriver <|-- RmdMotorCAN
    MotorDriver <|-- MotorSimplemotion
    EncoderManager o-- Encoder : external encoders only
    EncoderManager o-- ExternalEncoderAdapter
    ExternalEncoderAdapter --> Encoder : getPosAbs_f(), getRawSpeed()
    ExternalEncoderAdapter --> MotorDriver : setExternalPhiE()
    Axis --> Encoder : getPos_f(), getSpeed(), getAccel()
```

### 3.3 Existing data flow per encoder category (before the PR)

```mermaid
flowchart LR
    subgraph A[External SPI encoders: BiSS-C, MT, TW39, SSI]
        A1[Own thread or sync SPI] --> A2[curPos]
    end
    subgraph B[Local ABZ: EncoderLocal]
        B1[TIM CNT + overflow IRQ] --> B2[pos]
        B3[EXTI on A/B] -.-> B2
    end
    subgraph C[TMC4671 integrated]
        C1[readReg 0x6B in getPos] --> C2[pos]
    end
    subgraph D[CAN / UART drivers]
        D1[CAN or UART frame] --> D2[lastPos]
    end
    A2 --> AX[Axis::updateMetrics 1 kHz<br/>Euler d/dt + Biquad]
    B2 --> AX
    C2 --> AX
    D2 --> AX
    AX --> FX[Damper / Friction / Inertia<br/>+ second Biquad]
    A2 -. TMC TIM_TMC 4 kHz .-> FOC[TMC4671 0x1C phiE]
    B2 -. TMC TIM_TMC 4 kHz .-> FOC
```

Each category has its own acquisition model (thread, IRQ, synchronous read). The FOC path polls the encoder from the TMC timer.

### 3.4 Proposed unified data flow

```mermaid
flowchart LR
    T[TIM_ENC tick<br/>up to 10 kHz, stopped if idle] --> EM[EncoderManager<br/>tick % scaler]
    EM --> TR[encoder.triggerRead]
    TR -->|SPI DMA/IT| ISR[SPI complete ISR<br/>decode + CRC]
    TR -->|sync register read<br/>TMC4671 0x6B / 0x6A| UPD
    TR -->|request frame| BUS[CAN / UART reply]
    ISR --> UPD[Encoder::updateStateFromPosition<br/>or updateStateFromVelocity<br/>retune if pllRetunePending<br/>KinematicPLL.update]
    BUS --> UPD
    UPD --> SNAP[(pos, rawSpeed, speed,<br/>accel, t_sample)]
    SNAP -->|if adapter| AD[ExternalEncoderAdapter<br/>phiE = pos + v * age]
    AD --> MB[lock-free mailbox]
    MB --> SPI[TMC4671 SPI owner<br/>writes 0x1C]
    SNAP --> AX[Axis 1 kHz<br/>getSpeed / getAccel, no Biquad]
    AX --> FX[Damper -B w, Friction tanh, Inertia]
```

Rules shared by all encoders:

- `getPos*()` / `getSpeed()` / `getAccel()` are **passive**: they read the last snapshot and never perform I/O.
- `triggerRead()` is the only I/O entry point, including for integrated encoders (`TMC4671`) and bus drivers (CAN/UART requests move from the getters to `triggerRead()`; an empty `triggerRead()` is only valid for cyclic/push frames).
- Every PLL update goes through `Encoder::updateStateFromPosition()` / `updateStateFromVelocity()`; no driver calls `pll.update*()` directly.
- PLL coefficients come only from `PLL_TUNINGS[getPllTuningId()]`, applied when `requestPllRetune()` has been called.
- `setPos()` always calls `pll.reanchor()`.
- Destruction order: stop triggers, abort the transfer, deregister, then destroy.

---

## 4. Impact per encoder

### 4.1 `EncoderBissC` (BiSS-C, SPI)
- `getPosAbs()` is passive: no more SPI conflict between `Axis` and `EncoderManager`. The PLL is updated in the SPI ISR, with scaler 1.
- DMA restored (`f0d1737`): IT mode caused overruns at 2.6 MHz (about 16 IRQ per frame). `spiRequestError()` now prevents deadlocks. Timeout recovery added (`0ca2e3f`). `setPos()` reanchors.

### 4.2 `MtEncoderSPI` (MT6825 / MT6835)
- Passive read, PLL updated in the ISR, scaler 1, `setPos()` reanchors.
- Still on SPI **IT** (~120 k IRQ/s at 10 kHz); a DMA option is planned (§6).

### 4.3 `EncoderSSI`
- Previously **two PLL updates per cycle**: a stale one from `Encoder::triggerRead()`, plus one from the ISR with dt ≈ 10 µs.
- Fixed by a passive `getPosAbs()` and an overridden `triggerRead()` (`81f4529`). Parity and raw MSB decoding fixed (`0ca2e3f`).

### 4.4 `EncoderTW39`
- Its thread and blocking semaphores are removed. They could block `ENCMGR` and fed the PLL with a position one period old.
- Now uses non-blocking `triggerRead()` plus DMA ISR update, with `abortTransfer()` in the destructor (`37608bd`).

### 4.5 `EncoderLocal` (ABZ quadrature)
- EXTI T-method removed (CPU saturation risk). `TIM->CNT` is read synchronously.
- `getPos()` is now atomic with a double-read loop on CNT and overflow (`ccbc71e`). Previously an overflow between the two reads caused ±65536-count glitches.
- Scaler = `clamp(80000/cpr, 1, 10)`.
- The PLL runs in **task** context, unlike SPI encoders (ISR).

### 4.6 `TMC4671` — integrated encoder (ABN / SinCos / UVW)
- Before the fix, it returned `speed = accel = 0` because it was not registered in `EncoderManager`, so damper, friction, inertia and Hands-Off were inactive.
- The PLL is now fed at 1 kHz from `PID_POSITION_ACTUAL` (`0x6B`, 65536 counts/turn), already read by `getPos()`, with **no extra SPI transaction**. `0x6A` is not used because it is quantized to 1 rpm.
- `setPos()` reanchors.
- **Planned (see [encoder_tmc_rework.md](encoder_tmc_rework.md), case A):** registered in `EncoderManager` with `getScaler()` = 10 (1 kHz); `triggerRead()` reads `0x6B` synchronously and calls `updateStateFromPosition()`; `getPos()` becomes passive (`lastRawPos`); private `readPosNow()` for calibration, `setPos()` with index and re-anchoring; tuning key `TMC_INTEGRATED`.

### 4.7 `TMC4671` — Hall
- Resolution is too coarse for position tracking. The PLL uses `updateFromVelocity()` from `0x6A` with `0x50` mode = 1 (PWM-synchronous timing), at 30/32/18 Hz.
- **Planned (case B):** both reads in `triggerRead()`, then `updateStateFromVelocity()`; tuning key `TMC_HALL`, `requestPllRetune()` in `setEncoderType()` replaces the `last_cpr = 1` trick.

### 4.8 `TMC4671` — external encoder FOC (`ExternalEncoderAdapter`)
- Uses `getPosAbs_f()`, which ignores the user offset, so re-centering no longer shifts phiE. Extrapolation uses the real sample age (`1557806`).
- The `0x1C` write goes through a lock-free mailbox chained in `endSpiTransfer()`, with no semaphore taken in ISR (`fc71bab`).
- TX-only SPI write (`1a772cf`): full-duplex caused OVR errors and froze phiE.
- Rate-limited to 4 kHz.
- `combineEncoder` / `encsrc` transitions are handled (`f415c73`).

### 4.9 `ODriveCAN`
- The PLL is updated with `updateFromVelocity()` from the CAN `0x09` speed. The loop is bypassed, so there is no stability risk.
- Acceleration is derived from a speed with variable cadence.
- **Planned:** `updateStateFromVelocity()` on frame reception; tuning key `BUS_DRIVER`; the position/speed request moves from the getters to `triggerRead()`.

### 4.10 `VescCAN`
- `pll.update()` in `decodeEncoderPosition()`.
- **Conditional stability:** with $f_n$ = 30 Hz, the frame rate must stay above ~230 Hz. The $f_n \le 0.05 f_s$ guard now protects it.
- **Planned:** `updateStateFromPosition()` in `decodeEncoderPosition()`; tuning key `BUS_DRIVER`; request moved to `triggerRead()`.

### 4.11 `RmdMotorCAN` / `MotorSimplemotion`
- `pll.update()` in `getPos()` at 1 kHz, with a `dt_us >= 200` guard.
- `setPos()` reanchors.
- **Planned:** request sent from `triggerRead()`, PLL fed through `updateStateFromPosition()` on reply, passive `getPos()`; tuning key `BUS_DRIVER`; `dt_us` guard and `last_cpr` removed.

### 4.12 `EncoderNone`
- Placeholder, no impact.

---

## 5. Work log (commits)

Type: **F** = feature / refactor, **B** = bug fix, **T** = tuning, **D** = documentation.

### 5.1 First implementation (Kalman, June 2026)

| Commit | Type | Content |
| :--- | :--- | :--- |
| `5daa199` | F | `KinematicKalman` and reorganized `Encoder` / `MotorDriver` hierarchy |
| `5147fdd` | F | Centralized `EncoderManager`, async `ExternalEncoderAdapter`, bypass of the `Axis` filters |
| `bf3c5f9`, `13fb1e1` | B | First fixes, MT encoder fix |
| `1afc43a` | F | `TMC4671::getEncoder()` simplified, unused `cached_pos` removed |
| `3179a43`, `73c0ba0` | D | Comments on `KinematicKalman` |
| `91fa48d` | T | Scaler update for encoder performance |
| `9c6cf57` | F | Useless metrics cleaned, torque update fixed |
| `71bbc08` | B | TMC update rate optimized with external encoder (2 TMC + 2 encoders) |
| `9871919` | F | Timers renamed `TIM_ENC` / `TIM_ENC_ABN_HW` |
| `fa2e801` | B | Warning message |
| `c0df856` | — | Merge conflict resolution |
| `8927f56` | B | Restored safety checks on external encoder and thread deletion |
| `3e03bab` | B | SPI crash on teardown; migration to a synchronous 10 kHz `EncoderManager` |
| `8facee5` | F | Dead code, empty virtuals and outdated DMA macros removed |
| `21dc577` | F | FreeRTOS threads removed from encoders (RAM, latency) |
| `5339b49` | F | SeqLock, RCU grace period, ISR cascade for hardware concurrency |
| `877d204` | B | Kalman speed error on factor |
| `d45fa1e` | F | Kalman velocity mode for low-resolution encoders |

### 5.2 Stabilization and Kalman → PLL migration (November 2026)

| Commit | Type | Content |
| :--- | :--- | :--- |
| `0ca2e3f` | B | BiSS-C timeout recovery; SSI parity / raw MSB decoding |
| `eb50511` | B | `Axis::updateSamplerate` declaration restored (EQ filters) |
| `ffe4072` | B | `timerElapsed` declaration guarded with `TIM_ENC` |
| `94cc86d` | F | `KinematicKalman` replaced by `KinematicPLL`; integrated encoders fixed (speed/accel no longer 0) |
| `f415c73` | F | `KinematicKalman` removed; TMC4671 Hall and dynamic `encsrc` / `combineEncoder` transitions; `tanh` friction |
| `81d07e4` | B | External phiE SPI writes rate-limited to 4 kHz |
| `2611f5c` | T | Decoupled 3rd-order FFB speed and 4th-order acceleration; `tanh` friction calibration |
| `28d0383` | T | Hall PLL speed/accel cutoffs (32 / 18 Hz) |
| `b86ee42`, `6d62e6d` | D | Consolidated analysis document |
| `bf10c14` | B | **P0** — `micros()` monotonic across HAL tick and timer wraparound (it caused spurious PLL resets) |
| `fc71bab` | B | **P0** — lock-free phiE mailbox and atomic `tryTakeSemaphoreFromISR()` (SPI collision on the motor bus) |
| `8b14748` | B | **P0** — real abort of IT and DMA transfers; `current_device` cleared before callbacks (use-after-free) |
| `81f4529` | B | **P1** — `EncoderSSI` passive `getPosAbs()` and overridden `triggerRead()` |
| `37608bd` | F | **P1** — `EncoderTW39` non-blocking (`triggerRead()` plus DMA ISR) |
| `c86a2ae` | B | **P1** — Euler stability bound $f_n \le 0.05 f_s$ in `KinematicPLL::update()` |
| `32e6627` | F | **P1** — configurable `max_rps`, gating decoupled from saturation |
| `f9c907e` | B | **P1** — `reanchor()` in `setPos()` of every external encoder |
| `ccbc71e` | B | **P2** — atomic CNT / overflow read in `EncoderLocal::getPos()` |
| `1557806` | F | **P2** — phiE extrapolation using the real sample age (bounded to 1 ms) |
| `0d78a42` | F | **P2** — `TIM_ENC` stopped without encoders; FFB-only polling capped at 2 kHz |
| `a492d28` | F | **P3** — dead `TMC4671::timerElapsed()` removed; `TIM_ENC_ARR` honored |
| `39cb807`, `882c16f` | D | P0–P3 traceability; DMA test strategy |
| `826ddc9` | B | `errprint` thread stack raised to 512 words (heap corruption, HardFault) |
| `f0d1737` | B | SPI DMA restored in `EncoderBissC` (overruns at 2.6 MHz); SPI errors handled |
| `1a772cf` | B | TX-only async SPI for `0x1C` (full-duplex OVR froze phiE) |
| `47a6627` | F | Conditional HID Biquads removed in `EffectsCalculator`; HID friction aligned with mechanical friction |

---

## 6. Remaining work (to-do)

### 6.1 Validation on target (prerequisite)
- [ ] Build and flash `refactor/encoder` on the F407VG target.
- [ ] Measure the `ENCMGR` stack high-water mark (128 words) under real load (BiSS-C / MT6835 with external FOC).
- [ ] Take a logic-analyzer baseline before any ISR/DMA rework: GPIO toggles in the `TIM_ENC` ISR, in the SPI-complete ISR and at the `0x1C` write (rate and jitter). Also count PLL resets and gating events, exposed through a CDC command.

### 6.2 Centralized PLL tuning and unified update path (validated, in progress)
See §2.2 for the design.
- [ ] Add `PllTuning`, `PllTuningId` and `PLL_TUNINGS[]` in `Encoder.h`.
- [ ] Add `virtual getPllTuningId()` (CPR → `GENERIC_*` in the base class) and `requestPllRetune()`; remove `last_cpr`.
- [ ] Rename `Encoder::updateState()` to `updateStateFromPosition()` and add `updateStateFromVelocity()`; update all external encoders.
- [ ] Call `requestPllRetune()` from constructors and from every CPR / bit-length / mode setter.
- [ ] Replace hardcoded `setTuning()` calls in `TMC4671`, `ODriveCAN`, `VescCAN`, `RmdMotorCAN`, `MotorSimplemotion` with `getPllTuningId()` overrides and `updateStateFrom*()` calls.

### 6.3 Passive getters for bus drivers
- [ ] `VescCAN`, `ODriveCAN`, `RmdMotorCAN`, `MotorSimplemotion`: move the active request from `getPos*()` to `triggerRead()`; getters return the last snapshot.

### 6.4 `TMC4671` alignment on `EncoderManager`
Detailed per-configuration sequences (cases A–E, current vs corrected) are in **[encoder_tmc_rework.md](encoder_tmc_rework.md)**.
- [ ] `getScaler()` = 10, `triggerRead()` with synchronous `readReg(0x6B)` (+ `0x6A` in Hall).
- [ ] Passive `getPos()` (`lastRawPos`), private `readPosNow()` for internal callers.
- [ ] `updateEncoderRegistration()` on `setEncoderType()` / `combineEncoder` transitions; no registration for `enctype == NONE`.

### 6.5 Task-free ISR chain (main latency gain)
- [ ] Start SPI transfers directly from `EncoderManager::timerElapsed()`, without waking `ENCMGR` at 10 kHz. Target: 2–3 IRQ per cycle and zero context switches.
- [ ] Check that every `triggerRead()` called from the ISR uses no blocking FreeRTOS primitive.
- [ ] Measure the gain (SystemView, `0x1C` jitter).

### 6.6 Optional SPI DMA (lower IRQ load)
- [ ] `MtEncoderSPI`: DMA mode behind a build flag (`ENCODER_MT_USE_DMA`), buffer in SRAM (**never CCMRAM**).
- [ ] `EncoderBissC`: DMA is restored (`f0d1737`); endurance validation is still needed.
- [ ] Keep `TMC4671` `0x1C` on IT: a 5-byte frame gives no meaningful DMA gain.
- [ ] Endurance tests: no SPI lockup or watchdog reset over long runs, mode changes and bus errors.

### 6.7 Deterministic timing
- [ ] Use a deterministic `dt` derived from the timer (`dt = N·T_tick`), with timestamps taken when the transfer is triggered, not at frame end. This allows precomputed PLL coefficients.
- [ ] Replace the 250 µs FOC rate-limit with an integer divider on the tick (e.g. 8 kHz timer → FOC at exactly 4 kHz, FFB at 1 kHz).

**Why this order (ISR chain first, then DMA):**

- DMA divides SPI IRQs by about 4–5 (BiSS-C ~160 k → ~30 k IRQ/s, MT6835 ~120 k → ~30 k IRQ/s). It does not remove the `TIM_ENC ISR → notify → ENCMGR` wakeup at every tick.
- Past DMA rollbacks (`80fecf6`, `0a9f678`, `4d311b0`, `13fb1e1`) are best explained by the `SPIPort` bugs fixed in `fc71bab` and `8b14748`. DMA is viable again, but must stay **opt-in** until endurance is validated.
- Hardware prerequisites are met on F407VG: SPI1/2/3 DMA streams are mapped with no conflict, DMA NVIC priority ≥ 5, and `ucHeap` is in SRAM.

---

## 7. Kalman vs PLL: why the Kalman filter was unstable and rejected

### 7.1 Root causes of the 3-state Kalman divergence

The first PR used a 3-state kinematic Kalman filter, $x = [\theta, \omega, \alpha]^T$, with a CWNA model ($\dot\alpha = w(t)$). On hardware it produced runaway speed estimates that saturated motor torque and endangered the power stage. Four mechanisms combined:

1. **Wrong physical model.** A free-running acceleration state has no intrinsic damping. In position-only mode ($H = [1,0,0]$), every position innovation is injected into $\alpha$ through $K_2 = P_{02}/S$. With $q$ tuned "reactive" (10000), $K_2$ became huge: one glitch caused an acceleration jump, which was integrated into $\omega$ on the next cycle.
2. **Non-deterministic `dt` under FreeRTOS.** $Q$ contains $\Delta t^5/20$, $\Delta t^4/8$, $\Delta t^3/3$, and the prediction contains $\tfrac12\alpha\Delta t^2$. A preemption that turned 100 µs into 2 ms projected a large displacement. The next measurement then produced a massive innovation and a violent correction on $\alpha$. The non-monotonic `micros()` (fixed in `bf10c14`) made this worse.
3. **Bug in the Joseph-form update of `updateVelocity()`.** A copy-paste error used $P_{11}$ instead of $P_{00}$ and wrong indices. The first velocity correction destroyed positive-definiteness, and the gains diverged or changed sign.
4. **No physical bounds.** Speed and acceleration had no clamps. The filter produced internal accelerations above 50 000 rad/s², which went straight into the damper torque and the phiE extrapolation.

Other issues found in review:

- The first discrete $Q$ used a constant $Q_{22}$ independent of `dt`, which inflated uncertainty with sample rate.
- The update was the naive $P = (I-KH)P$, which is numerically unstable in `float32`.
- The T-method variance law $R_v \propto 1/\Delta t^4$ overflowed `float32` at high speed.

### 7.2 Why fixing it was not worth it

A corrected 3-state filter would still model the human hand's torque as Gaussian white jerk. That leaves two bad options:

- Low $q$: tens of milliseconds of lag.
- High $q$: measurement noise is amplified into the structure.

The "zero-phase-lag" claim (back-projecting $\omega$ with $\alpha$) only moves the error onto an even noisier state. **Acceleration must not be a free state of the encoder estimator.**

### 7.3 Why the 2-state Kalman was also rejected

Dropping $\alpha$ ($x = [\theta,\omega]$) removes the runaway, but:

| Criterion | 2-state Kalman | PLL |
| :--- | :--- | :--- |
| Steady state | At fixed `dt` and stationary $R$, the gains converge to constants: **isomorphic to a PI PLL** ($K_0 = 2\zeta\omega_n\Delta t$, $K_1 = \omega_n^2\Delta t$) | Same optimum, by construction |
| Damping | Converges to ζ ≈ 0.707 (≈ 4.3 % overshoot); reduces damper passivity margin | ζ = 1 imposed, real double poles |
| `dt` jitter | $Q \propto \Delta t^3$: a ×3 `dt` gives ×27 on $Q_{00}$, gains are modulated, audible noise in the stator | Fixed $K_p$, $K_i$ |
| BiSS-C CRC loss | $P$ grows during predict-only cycles; the first valid frame gets an oversized gain and a torque jolt | No covariance; smooth coast-down, then re-anchor |
| `float32` on 22-bit encoders | $R \approx 10^{-13}$ rad², close to cancellation in $S = P_{00}+R$ | Linear arithmetic, no division |
| Tuning | $q_{vel}$ and $R$ coupled to CPR; bandwidth changes about ×20 between ABZ and BiSS-C | Physical $f_n$ in Hz, set from CPR |
| CPU at 10 kHz | ~50 cycles (includes `VDIV.F32`) | ~12 cycles |

### 7.4 Conclusion

A Kalman filter pays off when the measurement noise $R(k)$ varies strongly between samples (radar, GPS/INS fusion). With a digital encoder read at a fixed rate, quantization noise is stationary. The Kalman filter then reduces to a constant-gain observer, i.e. a PLL, while keeping the side effects of a dynamic covariance under RTOS jitter, CRC losses and `float32` limits.

The **Type-II PLL with critical damping** has the same asymptotic optimality, plus:

- zero overshoot;
- smooth reacquisition after lost frames;
- about 4× lower CPU cost;
- tuning in Hertz;
- an explicit stability bound ($f_n \le 0.05 f_s$) enforced in code.
