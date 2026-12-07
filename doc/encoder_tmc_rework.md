# TMC4671 — Position Acquisition by Configuration

> This document describes, configuration by configuration, who reads the position when using a TMC4671, in which execution context, and how `KinematicPLL` is fed. For each case, it then proposes the corrected sequence, consistent with other encoders: triggered by `EncoderManager::triggerRead()`, processed through `Encoder::updateStateFromPosition()` / `updateStateFromVelocity()`, with passive getters.
> SPI reads remain **synchronous** (`readReg()` polling) by design.
> Code references correspond to the `refactor/encoder` branch.

## 1. The Two Parameters Determining the Case

| Parameter | Values | Effect |
| :--- | :--- | :--- |
| `conf.motconf.enctype` | `abn`, `sincos`, `uvw`, `hall`, `ext`, `NONE` | Encoder used by the TMC for FOC commutation |
| `conf.combineEncoder` | `true` / `false` | FOC on the TMC internal encoder, but FFB position read from an external encoder |

They combine through two functions that drive everything else:

```cpp
// TMC4671.cpp:1875
bool TMC4671::hasIntegratedEncoder() {
    return conf.motconf.enctype != EncoderType_TMC::ext && !conf.combineEncoder;
}
// TMC4671.cpp:1847
Encoder* TMC4671::getEncoder() {
    if ((enctype == ext || combineEncoder) && drvEncoder && externalEncoderTimer) return drvEncoder.get();
    return static_cast<Encoder*>(this);
}
```

- **`hasIntegratedEncoder() == true`**: `Axis` does not create an external encoder and does not register anything in `EncoderManager` (`Axis.cpp:539-548`). The axis encoder is the TMC itself.
- **`hasIntegratedEncoder() == false`**: `Axis` creates the selected encoder (BiSS-C, MT, SSI, Local, etc.), passes it to the driver (`setEncoder()`), and registers it in `EncoderManager`.

## 2. Case Summary

| Case | `enctype` | `combineEncoder` | Encoder seen by `Axis` | Who feeds the PLL used by `Axis` | Context | FOC |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **A** | `abn` / `sincos` / `uvw` | `false` | `TMC4671` | `Axis` → `TMC4671::getPos()` → `readReg(0x6B)` → `pll.update()` | `Axis` task, 1 kHz | Internal to TMC (hardware) |
| **B** | `hall` | `false` | `TMC4671` | `Axis` → `TMC4671::getPos()` → `readReg(0x6B)` + `readReg(0x6A)` → `pll.updateFromVelocity()` | `Axis` task, 1 kHz | Internal to TMC (Hall) |
| **C** | `NONE` | `false` | `TMC4671` | Same as A (`0x6B` read, CPR `0xFFFF`) | `Axis` task | None |
| **D** | `ext` | — | External encoder | `EncoderManager` → `triggerRead()` → SPI ISR → `updateState()` | `ENCMGR` task + SPI ISR | **External**: `ExternalEncoderAdapter` → `0x1C` |
| **E** | `abn` / `sincos` / `uvw` / `hall` | `true` | External encoder | Same as D, without adapter | `ENCMGR` task + SPI ISR | Internal to TMC |

In cases A, B, and C, the TMC acts as both encoder and driver, and its PLL is only fed when someone calls `getPos()`. In cases D and E, the TMC's PLL is **not** used: `TMC4671::getPos()` only updates it when `hasIntegratedEncoder()` is `true`.

---

## 3. Case A — Integrated ABN / SinCos / UVW Encoder

### 3.1 Current Behavior

The trigger is the `Axis` loop. Reading the position from the axis initiates the SPI transaction and the PLL update.

```mermaid
sequenceDiagram
    autonumber
    participant AX as Axis (task, 1 kHz)
    participant TMC as TMC4671 (Encoder)
    participant PLL as KinematicPLL (TMC)
    participant SPI as Motor SPIPort

    AX->>TMC: getEncoder() → this
    AX->>TMC: getPos_f()
    TMC->>TMC: getPos()
    TMC->>SPI: takeSemaphore() (blocking, no timeout)
    TMC->>SPI: transmitReceive(0x6B) polling
    SPI-->>TMC: endSpiTransfer() → giveSemaphore()<br/>(or chains a pending phiE)
    alt hasIntegratedEncoder() and dt_us >= 200
        TMC->>TMC: dt = micros() - last_update_time
        opt last_cpr != cpr
            TMC->>PLL: setTuning(65, 1, 28, 55)
        end
        TMC->>PLL: update(pos / 0xFFFF, dt)
    end
    TMC-->>AX: pos
    AX->>TMC: getSpeed() / getAccel()
    TMC->>PLL: passive read vel_ffb / accel_est
```

**Characteristics:**
- `getPos()` is not passive: every call costs a blocking SPI frame, regardless of the caller (`Axis`, CDC `pos` command, calibration, etc.).
- `dt` depends on the `getPos()` call rate and includes semaphore wait time. The `dt_us >= 200` guard avoids multiple updates per millisecond.
- PLL tuning is done locally (`TMC4671.cpp:1930-1933`), outside `Encoder`.
- Internal callers that also call `getPos()` or read `0x6B` directly: calibration (`:1076-1100`), `setPos()` with index (`:1886`), offset adjustment (`:2346`, `:2377`), and re-anchoring when disabling `combineEncoder` (`:2876`).

### 3.2 Proposed Fix

The TMC is registered in `EncoderManager` like any other encoder. Reading `0x6B` is triggered by `triggerRead()` synchronously, then passed to `updateStateFromPosition()`. `getPos()` becomes passive.

```mermaid
sequenceDiagram
    autonumber
    participant TIM as TIM_ENC (ISR)
    participant EM as EncoderManager (ENCMGR task)
    participant TMC as TMC4671 (Encoder)
    participant ENC as Encoder (base)
    participant PLL as KinematicPLL (TMC)
    participant SPI as Motor SPIPort
    participant AX as Axis (task, 1 kHz)

    TIM->>EM: NotifyFromISR
    EM->>EM: tick % getScaler() == 0 (scaler 10 → 1 kHz)
    EM->>TMC: triggerRead()
    TMC->>SPI: readReg(0x6B) synchronous (takeSemaphore + polling)
    SPI-->>TMC: raw
    TMC->>TMC: lastRawPos = raw (cache)
    TMC->>ENC: updateStateFromPosition(raw / cpr, dt)
    opt pllRetunePending
        ENC->>PLL: setTuning(PLL_TUNINGS[getPllTuningId()])<br/>→ TMC_INTEGRATED
    end
    ENC->>PLL: update(pos, dt)
    ENC->>EM: updateAdaptersForEncoder(this) → no adapter

    AX->>TMC: getPos_f() / getSpeed() / getAccel()
    TMC-->>AX: passive read (lastRawPos, PLL)
```

**Changes:**
- `TMC4671::getScaler()` returns 10 (1 kHz). `dt` comes from the tick; the `dt_us >= 200` guard is removed.
- `TMC4671::getPos()` returns `lastRawPos` with no I/O.
- A private `readPosNow()` helper (direct `0x6B` read) is kept for internal callers that need a fresh value (calibration, `setPos()` with index, re-anchoring), especially while `ENCMGR` is suspended.
- Tuning goes through `getPllTuningId()` → `TMC_INTEGRATED`. Local `last_cpr` lines are removed.
- The read remains synchronous. It now blocks `ENCMGR` instead of `Axis` while waiting for the semaphore (see §8).

---

## 4. Case B — Integrated Hall

### 4.1 Current Behavior

Same trigger as case A, but the PLL is fed by hardware **velocity** (`0x6A`, PWM-synchronized time measurement, `0x50` mode 1). Each `getPos()` therefore performs **two** SPI frames.

```mermaid
sequenceDiagram
    autonumber
    participant AX as Axis (task, 1 kHz)
    participant TMC as TMC4671 (Encoder)
    participant PLL as KinematicPLL (TMC)
    participant SPI as Motor SPIPort

    AX->>TMC: getPos_f() → getPos()
    TMC->>SPI: readReg(0x6B) synchronous
    SPI-->>TMC: pos
    alt hasIntegratedEncoder() and dt_us >= 200
        opt last_cpr != 1
            TMC->>PLL: setTuning(30, 1, 18, 32)<br/>(last_cpr = 1 trick = "Hall mode")
        end
        TMC->>SPI: getVelocity() → readReg(0x6A) synchronous
        SPI-->>TMC: velocity in RPM
        TMC->>PLL: updateFromVelocity(rpm / 60, dt)
    end
    TMC-->>AX: pos
    AX->>TMC: getSpeed() / getAccel() (passive)
```

**Characteristics:**
- Position returned to `Axis` comes from `0x6B`, while speed and acceleration come from `0x6A` filtered by the PLL.
- Tuning selection relies on `last_cpr = 1`, which is not an actual CPR.

### 4.2 Proposed Fix

```mermaid
sequenceDiagram
    autonumber
    participant EM as EncoderManager (ENCMGR task)
    participant TMC as TMC4671 (Encoder)
    participant ENC as Encoder (base)
    participant PLL as KinematicPLL (TMC)
    participant SPI as Motor SPIPort
    participant AX as Axis (task, 1 kHz)

    EM->>TMC: triggerRead() (scaler 10 → 1 kHz)
    TMC->>SPI: readReg(0x6B) synchronous
    SPI-->>TMC: raw → lastRawPos
    TMC->>SPI: readReg(0x6A) synchronous
    SPI-->>TMC: rpm
    TMC->>ENC: updateStateFromVelocity(rpm / 60, dt)
    opt pllRetunePending
        ENC->>PLL: setTuning(PLL_TUNINGS[TMC_HALL])
    end
    ENC->>PLL: updateFromVelocity(vel, dt)
    ENC->>EM: updateAdaptersForEncoder(this) → none

    AX->>TMC: getPos_f() / getSpeed() / getAccel() (passive)
```

**Changes:**
- Both reads happen in `triggerRead()` at a fixed cadence.
- `getPllTuningId()` returns `TMC_HALL` when `enctype == hall`. Switching `abn` ↔ `hall` calls `requestPllRetune()` in `setEncoderType()`, replacing the `last_cpr = 1` trick.

---

## 5. Case C — No Encoder (`enctype = NONE`)

### 5.1 Current Behavior

`hasIntegratedEncoder()` is `true` and `getEncoder()` returns the TMC. Behavior matches case A: `0x6B` is read and the PLL is updated on every `getPos()`, with a CPR of `0xFFFF`. The position has no physical meaning (no sensor), yet the SPI read runs on every `Axis` cycle.

```mermaid
sequenceDiagram
    autonumber
    participant AX as Axis (task, 1 kHz)
    participant TMC as TMC4671 (Encoder)
    participant PLL as KinematicPLL (TMC)
    participant SPI as Motor SPIPort

    AX->>TMC: getPos_f() → getPos()
    TMC->>SPI: readReg(0x6B) synchronous
    TMC->>PLL: update(pos / 0xFFFF, dt) (if dt_us >= 200)
    TMC-->>AX: pos (no sensor)
```

### 5.2 Proposed Fix

The TMC does not register itself in `EncoderManager` when `enctype == NONE` (or `getEncoderType()` returns `EncoderType::NONE`, which `EncoderManager` already ignores, `EncoderManager.cpp:159`). No unnecessary SPI frames are sent. `getPos()` returns the last cached value (0).

```mermaid
sequenceDiagram
    autonumber
    participant EM as EncoderManager (ENCMGR task)
    participant TMC as TMC4671 (Encoder)
    participant AX as Axis (task, 1 kHz)

    Note over EM,TMC: TMC not registered, or getEncoderType() == NONE<br/>→ triggerRead() never called
    AX->>TMC: getPos_f() / getSpeed() / getAccel()
    TMC-->>AX: passive values (0)
```

---

## 6. Case D — External Encoder for FOC Commutation (`enctype = ext`)

### 6.1 Current Behavior

This already matches the target model. The external encoder is registered twice idempotently: by `Axis::setEncType()` (`Axis.cpp:548`) and by `TMC4671::setEncoderType()` (`TMC4671.cpp:1568`). `setUpExtEncTimer()` creates `ExternalEncoderAdapter`, which registers itself in `EncoderManager`.

```mermaid
sequenceDiagram
    autonumber
    participant TIM as TIM_ENC (ISR)
    participant EM as EncoderManager (ENCMGR task)
    participant EXT as External encoder (e.g. BiSS-C)
    participant ENC as Encoder (base)
    participant AD as ExternalEncoderAdapter
    participant TMC as TMC4671 (MotorDriver)
    participant SPI as Motor SPIPort
    participant AX as Axis (task, 1 kHz)

    TIM->>EM: NotifyFromISR
    EM->>EXT: triggerRead() (scaler 1 → ~10 kHz)
    EXT->>EXT: receive_DMA() (encoder bus, non-blocking)
    Note over EXT: Encoder SPI complete ISR
    EXT->>EXT: spiRxCompleted(): decode + CRC
    EXT->>ENC: updateState(pos, dt)
    ENC->>ENC: retune if CPR changed, pll.update()
    ENC->>EM: updateAdaptersForEncoder(this)
    EM->>AD: update()
    AD->>EXT: getPosAbs_f(), getRawSpeed(), getLastUpdateTime()
    AD->>TMC: setExternalPhiE(pos + v × age)
    TMC->>TMC: 4 kHz rate-limit, pendingExtPhiE mailbox
    alt motor bus free (tryTakeSemaphoreFromISR)
        TMC->>SPI: writeRegAsyncLocked(0x1C) TX-only IT/DMA
    else bus busy
        Note over TMC,SPI: chained by endSpiTransfer()<br/>when current transfer completes
    end

    AX->>TMC: getEncoder() → drvEncoder
    AX->>EXT: getPos_f() / getSpeed() / getAccel() (passive)
```

**Characteristics:**
- The TMC is not an encoder in this case: its PLL is not fed. `Axis` reads the external encoder.
- The PLL update, adapter, and `setExternalPhiE()` run inside the encoder SPI ISR (BiSS-C, MT, SSI) or in the `ENCMGR` task (Local, TW39).
- The motor bus is only used for writing `0x1C`, non-blockingly.

### 6.2 Proposed Fix

The sequence does not change. Only the method name and centralized tuning evolve:

```mermaid
sequenceDiagram
    autonumber
    participant EM as EncoderManager (ENCMGR task)
    participant EXT as External encoder
    participant ENC as Encoder (base)
    participant AD as ExternalEncoderAdapter
    participant TMC as TMC4671 (MotorDriver)

    EM->>EXT: triggerRead()
    Note over EXT: Encoder SPI complete ISR
    EXT->>ENC: updateStateFromPosition(pos, dt)
    opt pllRetunePending (setCpr, bits...)
        ENC->>ENC: setTuning(PLL_TUNINGS[getPllTuningId()])<br/>→ GENERIC_LOW/MEDIUM/HIGH_RES
    end
    ENC->>ENC: pll.update()
    ENC->>EM: updateAdaptersForEncoder(this)
    EM->>AD: update()
    AD->>TMC: setExternalPhiE() → mailbox → 0x1C
```

**Single change:** the duplicate registration (`Axis` + `TMC4671::setEncoderType()`) can be kept since it is idempotent. It is cleaner to leave it to `Axis` alone and keep only adapter creation in the TMC.

---

## 7. Case E — `combineEncoder = true`

### 7.1 Current Behavior

The TMC commutates on its internal encoder (ABN, SinCos, UVW, or Hall) in hardware. FFB position comes from the external encoder. `hasIntegratedEncoder()` is `false`, so `Axis` creates and registers the external encoder. The `combineEncoder` CDC command also registers it (`TMC4671.cpp:2878-2879`). Since `enctype != ext`, there is no adapter.

```mermaid
sequenceDiagram
    autonumber
    participant EM as EncoderManager (ENCMGR task)
    participant EXT as External encoder
    participant ENC as Encoder (base)
    participant TMC as TMC4671
    participant AX as Axis (task, 1 kHz)

    EM->>EXT: triggerRead()
    Note over EXT: Encoder SPI complete ISR
    EXT->>ENC: updateState(pos, dt)
    ENC->>ENC: pll.update()
    ENC->>EM: updateAdaptersForEncoder(this) → no adapter

    AX->>TMC: getEncoder() → drvEncoder
    AX->>EXT: getPos_f() / getSpeed() / getAccel() (passive)

    Note over TMC: Internal TMC FOC (hardware)<br/>TMC PLL not fed (hasIntegratedEncoder() == false)
    Note over TMC: Disabling combineEncoder:<br/>pll.reanchor(readReg(0x6B) / cpr) then back to case A or B
```

**Characteristics:**
- If internal TMC code calls `getPos()` in this mode (e.g. calibration), it reads `0x6B` without updating the PLL.
- When disabling `combineEncoder`, the TMC PLL is re-anchored on `0x6B`, but the external encoder **remains registered** in `EncoderManager` until `Axis` destroys it.

### 7.2 Proposed Fix

The sequence is the same as case D without an adapter, using `updateStateFromPosition()`. The **transitions** need to be fixed: when `combineEncoder` becomes `false`, the TMC becomes an encoder again (case A or B) and must register itself, and vice versa.

```mermaid
sequenceDiagram
    autonumber
    participant CDC as CDC Command / setEncoderType()
    participant TMC as TMC4671
    participant EM as EncoderManager

    CDC->>TMC: combineEncoder = false (or enctype changes)
    TMC->>TMC: updateEncoderRegistration()
    alt hasIntegratedEncoder() and enctype != NONE
        TMC->>EM: registerEncoder(this)
        TMC->>TMC: reanchor on readPosNow(), requestPllRetune()
    else
        TMC->>EM: deregisterEncoder(this)
    end
    opt drvEncoder present and (enctype == ext or combineEncoder)
        TMC->>EM: registerEncoder(drvEncoder)
    end
```

---

## 8. Summary of Fixes

### 8.1 Changes in `TMC4671`

| Item | Current | Proposed |
| :--- | :--- | :--- |
| Read trigger | `Axis` via `getPos()` | `EncoderManager` via `triggerRead()` |
| Registration in `EncoderManager` | Never (only `drvEncoder` is) | Yes, in cases A and B, via `updateEncoderRegistration()` called from `setEncoderType()` and the `combineEncoder` command |
| `getScaler()` | Default (1), unused | 10 (1 kHz) |
| `triggerRead()` | Not overridden | `readReg(0x6B)` (+ `0x6A` in Hall mode), synchronous |
| `getPos()` | `readReg(0x6B)` + PLL update | Passive: returns `lastRawPos` |
| Fresh read for internal use | Scattered `getPos()` / `readReg(0x6B)` | Private `readPosNow()` |
| PLL update | Direct `pll.update()` / `pll.updateFromVelocity()` | `updateStateFromPosition()` / `updateStateFromVelocity()` |
| Tuning | Local `last_cpr`, hardcoded values, `last_cpr = 1` trick | `getPllTuningId()` → `TMC_INTEGRATED` / `TMC_HALL`, `requestPllRetune()` in `setEncoderType()` |
| `dt` | `micros()` on `getPos()` call, 200 µs guard | Derived from `EncoderManager` tick |

### 8.2 Execution Context After Fix

| Case | Position Read | PLL Update | Read by `Axis` |
| :--- | :--- | :--- | :--- |
| A, B | `ENCMGR` task, synchronous motor SPI | `ENCMGR` task | Passive |
| C | None | None | Passive (0) |
| D, E | External encoder: `ENCMGR` → encoder SPI ISR | Encoder SPI ISR (or `ENCMGR` for Local / TW39) | Passive |

### 8.3 Watchpoints (Keeping Synchronous Reads)

- **Blocking `ENCMGR`.** `readReg()` waits on the semaphore without a timeout. If the TMC task or a second TMC on the same bus holds the bus, all encoders serviced by `ENCMGR` on that tick are delayed. On a single-axis setup with an integrated encoder, `ENCMGR` only services the TMC, so the impact is limited. On a dual-axis setup with a BiSS-C + external FOC axis, the delay would affect the latter. If this becomes an issue, a non-blocking variant (`Take(0)` and skip the tick) can be added without changing the rest.
- **`ENCMGR` suspension.** `Axis::setEncType()` suspends `ENCMGR` during an encoder change. During that window, the TMC cache is no longer updated. Internal callers needing a fresh value must use `readPosNow()`.
- **Calibration states.** During `FullCalibration`, `IndexSearch`, and `EncoderInit`, the PLL can keep being fed (reads remain serialized by the semaphore). The PLL only needs to be re-anchored when leaving those states, since the reference position may have changed (`setTmcPos()` already calls `pll.reanchor()`).
- **`ENCMGR` stack.** A synchronous frame from `triggerRead()` adds little overhead, but measuring the high-water mark remains to be done.
