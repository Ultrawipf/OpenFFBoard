/*
 * TMC4671_cogging.cpp
 *
 * Dedicated TMC4671CoggingCalibrator class implementing the 8-stage anti-cogging &
 * multi-speed ripple calibration pipeline with immediate hardware E-stop protection.
 */

#include "TMC4671.h"
#include "TMC4671_cogging.h"
#include "voltagesense.h"
#if defined(TMC4671DRIVER) && defined(COGGING_TABLE_FLASH_START_ADDRESS)

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>

namespace {
	constexpr uint32_t REVOLUTION_TIME_MS = COGGING_CALIB_TIME_PER_REV_S * 1500;
	constexpr uint32_t BREAKOUT_STEP_MS = 50;
	constexpr uint32_t VAL_TOTAL_DURATION_MS = 2500;
	constexpr uint32_t COGGING_WARMUP_MS = 1500;
}

// ============================================================================
// TMC4671 Real-Time Position / Safe Torque Helpers (used by turn() & calibrator)
// ============================================================================

void TMC4671::applySafeTorque(float torque_cmd) {
	// Immediate hardware cut-off if E-stop is engaged
	if (isEmergencyActive()) {
		disablePowerStage();
		return;
	}
	float totalPower = torque_cmd;

	// Invert torque only when using a reversed external encoder (never apply Axis-only invertForce).
	if (this->conf.encoderReversed && conf.motconf.enctype == EncoderType_TMC::ext) {
		totalPower = -totalPower;
	}

	// Clamp commanded torque to the configured safe driver limit.
	int16_t pwr = clampTorqueFlux((int32_t)totalPower);
	// Use zero flux (Id = 0) to ensure measured current is 100% dedicated to torque (Iq)
	setFluxTorque(0, pwr);
}

float TMC4671::getWrappedError(float target, float actual) {
	target = target - floorf(target);
	actual = actual - floorf(actual);
	float err = target - actual;
	if (err > 0.5f) err -= 1.0f;
	if (err < -0.5f) err += 1.0f;
	return err;
}

float TMC4671::getAbsolutePosition() {
	Encoder* activeEnc = usingExternalEncoder() ? drvEncoder.get() : static_cast<Encoder*>(this);
	return activeEnc->getPos_f();
}

float TMC4671::getFilteredPosition() {
	auto normalizeCounts = [](int32_t pos, int32_t cpr) -> float {
		if (cpr == 0) return 0.0f;
		int32_t remainder = pos % cpr;
		if (remainder < 0) remainder += cpr;
		return (float)remainder / (float)cpr;
	};

	if (usingExternalEncoder()) {
		// Use absolute encoder counts modulo CPR so user centering (zeroenc) never shifts cogging phase.
		return normalizeCounts(drvEncoder->getPosAbs(), drvEncoder->getCpr());
	}
	if (conf.motconf.enctype == EncoderType_TMC::abn && abnconf.cpr > 0) {
		// Read raw 32-bit ABN counter (0x27) to preserve full >16-bit encoder resolution and zeroenc invariance.
		uint32_t raw_cnt = readReg(0x27) % abnconf.cpr;
		float pos_f = ((float)raw_cnt / (float)abnconf.cpr) + ((float)(uint16_t)abnconf.phiMoffset / 65536.0f);
		return (pos_f >= 1.0f) ? (pos_f - 1.0f) : pos_f;
	}
	if (conf.motconf.enctype == EncoderType_TMC::sincos || conf.motconf.enctype == EncoderType_TMC::uvw) {
		// Read hardware mechanical angle PHI_M_AENC (0x46) so zeroenc on 0x6B never shifts cogging phase.
		return (float)(uint16_t)(readReg(0x46) & 0xffff) / 65536.0f;
	}
	if (conf.motconf.enctype == EncoderType_TMC::hall) {
		return (float)(uint16_t)(readReg(0x3A) & 0xffff) / 65536.0f;
	}
	return normalizeCounts(this->getPos(), this->getCpr());
}

void TMC4671::handleStateCoggingCalibration() {
	TMC4671CoggingCalibrator calibrator(*this);
	calibrator.run();
}

// ============================================================================
// TMC4671CoggingCalibrator: Shared Utilities & Immediate E-Stop Guards
// ============================================================================

void TMC4671CoggingCalibrator::broadcastLog(int val, const char* format, ...) {
	char buf[160];
	buf[0] = '(';
	buf[1] = '\"';
	va_list args;
	va_start(args, format);
	const int msg_cap = (int)sizeof(buf) - 16;
	int len = vsnprintf(buf + 2, (size_t)msg_cap, format, args);
	va_end(args);
	if (len < 0) return;
	// vsnprintf returns the untruncated length: clamp it, otherwise the suffix write runs out of bounds.
	if (len > msg_cap - 1) len = msg_cap - 1;
	snprintf(buf + 2 + len, sizeof(buf) - (size_t)len - 2, "\",%d)", val);
	tmc.broadcastCommandReply(CommandReply(std::string(buf)), (uint32_t)TMC4671::TMC4671_commands::calibrateCogging, CMDtype::get);
}

// C27: console layout
//   "== STEP n/8  Title =="     one header per pipeline step
//   "   detail"                 indented detail lines (3 spaces), "   -> result" for the step outcome
//   "   ! warning"              anomalies
static constexpr int COGGING_STEP_COUNT = 8;

void TMC4671CoggingCalibrator::logStep(int n, const char* title, const char* fmt, ...) {
	char extra[96] = {0};
	if (fmt) {
		va_list args;
		va_start(args, fmt);
		vsnprintf(extra, sizeof(extra), fmt, args);
		va_end(args);
	}
	broadcastLog(0, "== STEP %d/%d  %s%s%s ==", n, COGGING_STEP_COUNT, title, extra[0] ? "  " : "", extra);
}

void TMC4671CoggingCalibrator::logResult(const char* fmt, ...) {
	char msg[128];
	va_list args;
	va_start(args, fmt);
	vsnprintf(msg, sizeof(msg), fmt, args);
	va_end(args);
	broadcastLog(0, "   -> %s", msg);
}

void TMC4671CoggingCalibrator::logSummary() {
	broadcastLog(0, "== SUMMARY ==");
	broadcastLog(0, "   Main harmonic : H%u  A=%.1f Iq  phase=%.2f rad", summary.main_order, summary.main_amp, summary.main_phase);
	broadcastLog(0, "   Scale         : %.4f  (residual at scale 1: %+.2f Iq)", summary.scale, summary.scale_res);
	if (summary.lead_sigma_ms > 0.0f) {
		broadcastLog(0, "   Phase lead    : %.2f ms +-%.2f ms  (%s)", summary.lead_ms, summary.lead_sigma_ms, summary.lead_src);
	} else {
		broadcastLog(0, "   Phase lead    : %.2f ms  (%s)", summary.lead_ms, summary.lead_src);
	}
	if (summary.j_ratio > 0.0f) {
		broadcastLog(0, "   J diagnostic  : |JA|/w^2 spread %.0f%%  J_fit/J_SysID %.2f%s", summary.ja_w2_spread_pct, summary.j_ratio,
			summary.j_bias_suspected ? "  (angle-fixed bias suspected)" : "");
	}
	broadcastLog(0, "   Ripple delta  : %u harmonic(s) applied", (unsigned)summary.ripple_applied);
	broadcastLog(0, "   Speed tiers   : %u/%u used for the fits", (unsigned)summary.tiers_used, (unsigned)summary.tiers_total);
	broadcastLog(0, "   Loop timing   : worst dtMax %.0f us (nominal 250 us)", summary.worst_dt_max_us);
}

bool TMC4671CoggingCalibrator::isEstopActive() {
	if (tmc.isEmergencyActive()) return true;
	// Immediately abort calibration if brake resistor over-on fault occurred.
	if (brake_failure) {
		tmc.emergencyStop(false);
		return true;
	}
#ifdef E_STOP_Pin
	if (HAL_GPIO_ReadPin(E_STOP_GPIO_Port, E_STOP_Pin) == GPIO_PIN_RESET) {
		tmc.emergency = true;
		tmc.motorEnabledRequested = false;
		tmc.disablePowerStage();
		return true;
	}
#endif
	// Poll external hardware E-stop on TMC4671 ENABLE_IN pin (0x76 bit 15) every 50ms when DRV_ENABLE is high.
	uint32_t now_tick = HAL_GetTick();
	if (tmc.hasPower() && (now_tick - last_en_check_tick >= 50)) {
		last_en_check_tick = now_tick;
		if (tmc.checkHardwareEstop()) {
			return true;
		}
	}
	return false;
}

bool TMC4671CoggingCalibrator::safeDelay(uint32_t ms) {
	uint32_t start = HAL_GetTick();
	while ((HAL_GetTick() - start) < ms) {
		if (isEstopActive()) return false;
		refreshWatchdog();
		tmc.Delay(5);
	}
	return !isEstopActive();
}

void TMC4671CoggingCalibrator::waitNextTick(uint32_t next_tick) {
#ifdef TIM_TMC
	// Wait for TIM_TMC tick notification with a bounded timeout to prevent watchdog deadlock.
	if (tmc.usingExternalEncoder() && tmc.externalEncoderTimer != nullptr && tmc.calibTicksTarget > 0) {
		tmc.WaitForNotification(50);
		return;
	}
#endif
#ifdef TIM_CALIBRATION
	if (tmc.calibTimer != nullptr) {
		tmc.WaitForNotification(50);
		return;
	}
#endif
	while ((micros() - next_tick) & 0x80000000) {}
}

// ============================================================================
// Step 0 (Offline Debug): Simulation DFT when unpowered
// ============================================================================

void TMC4671CoggingCalibrator::runSimulationDft(CoggingDftBuffers& buf) {
	broadcastLog(0, "   no power: simulated acquisition");
	buf.total_samples = 2000;
	buf.dual_dir_separated = false;
	for (uint32_t i = 0; i < buf.total_samples; i++) {
		float pos_f = (float)i / (float)buf.total_samples;
		float angle_rad = pos_f * 2.0f * PI;
		float iq = 1500.0f * arm_sin_f32(angle_rad * 13.0f) + 800.0f * arm_sin_f32(angle_rad * 36.0f + (PI / 2.0f));
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
		float id = 100.0f;
#endif
		// Compute 24-bit FPU trigonometric seed to avoid table interpolation error accumulation across 127 harmonics.
		float s1 = sinf(angle_rad);
		float c1 = cosf(angle_rad);

		float cur_s = s1, cur_c = c1;
		for (int k = 1; k < COGGING_CALIB_DFT_HARMONICS; k++) {
			buf.iq_acc_cos[k] += (iq * cur_c);
			buf.iq_acc_sin[k] += (iq * cur_s);
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
			buf.id_acc_cos[k] += (id * cur_c);
			buf.id_acc_sin[k] += (id * cur_s);
#endif
			float next_c = cur_c * c1 - cur_s * s1;
			float next_s = cur_c * s1 + cur_s * c1;
			cur_c = next_c;
			cur_s = next_s;
		}
		if (i % 100 == 0) refreshWatchdog();
	}
}

// ============================================================================
// Step 1/4: Encoder Physical Resolution Identification & Dynamic Decimation
// ============================================================================

bool TMC4671CoggingCalibrator::identifyEncoder(CoggingEncoderProfile& enc, const char** err) {
	if (isEstopActive()) {
		*err = "Abort: Emergency stop engaged";
		return false;
	}

	uint32_t enc_cpr = tmc.getEncCpr();
	const char* enc_type_str = "External";
	if (!tmc.usingExternalEncoder()) {
		if (tmc.conf.motconf.enctype == EncoderType_TMC::abn) {
			enc_cpr = tmc.abnconf.cpr;
			enc_type_str = "Internal ABN";
		} else if (tmc.conf.motconf.enctype == EncoderType_TMC::sincos || tmc.conf.motconf.enctype == EncoderType_TMC::uvw) {
			enc_cpr = clip<uint32_t, uint32_t>(tmc.aencconf.cpr, 1, 16) * 4096;
			enc_type_str = "Internal SinCos/UVW";
		} else {
			enc_cpr = tmc.getCpr();
			enc_type_str = "Internal Other";
		}
	}

	logStep(1, "Encoder", "(%s, CPR %lu)", enc_type_str, enc_cpr);

	enc.physical_cpr = enc_cpr;
	enc.base_period_us = std::max<uint32_t>(1, tmc.getActualCalibPeriod(TIM_TMC_ARR));
	enc.base_loop_hz = 1000000.0f / (float)enc.base_period_us;
	enc.calib_rpm = 60.0f / (float)COGGING_CALIB_TIME_PER_REV_S;

	const char* enc_perf = "High-Res";
	if (enc_cpr > 0 && enc_cpr < 16384) {
		enc.calib_rpm = (enc_cpr < 8192) ? 10.0f : 6.0f;
		enc_perf = "Low-Res";
	} else if (enc_cpr >= 16384 && enc_cpr < 50000) {
		enc_perf = "Medium-Res";
	}

	// Guarantee >= 4 physical encoder ticks per PID/acceleration step
	float ticks_per_sec = (float)enc_cpr * (enc.calib_rpm / 60.0f);
	if (ticks_per_sec > 1.0f) {
		uint32_t needed_decim = (uint32_t)ceilf((4.0f * enc.base_loop_hz) / ticks_per_sec);
		enc.decimation_ratio = clip<uint32_t, uint32_t>(needed_decim, 1, 16);
	} else {
		enc.decimation_ratio = 16;
	}

	float pid_hz = enc.base_loop_hz / (float)enc.decimation_ratio;
	float ticks_per_pid_step = ticks_per_sec / pid_hz;
	enc.dt_decimated = ((float)enc.base_period_us / 1000000.0f) * (float)enc.decimation_ratio;
	enc.resolution_penalty = clip<float, float>(1.0f / sqrtf((float)enc.decimation_ratio), 0.25f, 1.0f);

	logResult("%s  loop %.0f Hz / %lu = %.0f Hz  calib %.1f RPM  (%.1f ticks/step, pen %.2f)",
		enc_perf, enc.base_loop_hz, enc.decimation_ratio, pid_hz, enc.calib_rpm, ticks_per_pid_step, enc.resolution_penalty);
	return true;
}

// ============================================================================
// Step 2/4: Physical System Identification (Breakout, Differential Inertia, 2-Speed Friction)
// ============================================================================

bool TMC4671CoggingCalibrator::runSysId(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err) {
	logStep(2, "System identification", "(breakout, inertia, friction)");

	sysid.max_test_torque = tmc.bangInitPower > 0 ? (float)tmc.bangInitPower * 0.8f : 2000.0f;
	float starting_torque = tmc.bangInitPower > 0 ? clip<float, float>((float)tmc.bangInitPower * 0.01f, 30.0f, 60.0f) : 50.0f;

	if (tmc.coggingSpeedP != 0.0f || tmc.coggingSpeedI != 0.0f) {
		sysid.ctrl.Kp = tmc.coggingSpeedP;
		sysid.ctrl.Kv = 0.0f;
		sysid.ctrl.Ki = tmc.coggingSpeedI;
		sysid.ctrl.int_limit = sysid.max_test_torque * 0.6f;
		sysid.ctrl.vel_alpha = 0.25f;
		logResult("Manual PID override  Kp %.0f  Ki %.0f  (Kv 0, maxT %.0f)",
			sysid.ctrl.Kp, sysid.ctrl.Ki, sysid.max_test_torque);
		return true;
	}

	// --- Step 2.1: Fine static friction (Breakout) ---
	float start_pos = tmc.getAbsolutePosition();
	float tuning_torque = starting_torque;
	bool friction_broken = false;
	broadcastLog(0, "-- 2.1 Breakout torque  (start %.0f, max %.0f)", starting_torque, sysid.max_test_torque);
	while (!friction_broken && tuning_torque < sysid.max_test_torque && !isEstopActive() && tmc.hasPower()) {
		tmc.applySafeTorque(tuning_torque);
		if (!safeDelay(BREAKOUT_STEP_MS)) { *err = "Abort: Emergency stop engaged"; return false; }
		if (fabsf(tmc.getWrappedError(start_pos, tmc.getAbsolutePosition())) > 0.005f) {
			friction_broken = true;
		} else {
			tuning_torque += (tuning_torque < 250.0f) ? 25.0f : ((tuning_torque < 500.0f) ? 50.0f : 100.0f);
		}
		refreshWatchdog();
	}
	tmc.applySafeTorque(0);
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
	if (!friction_broken) { *err = "Abort: Motor failed to break static friction"; return false; }

	float breakout_torque = tuning_torque;
	broadcastLog(0, "   breakout %.0f Iq", breakout_torque);
	if (!safeDelay(300)) { *err = "Abort: Emergency stop engaged"; return false; }

	float dt_sec = (float)enc.base_period_us / 1000000.0f;
	float kp_sector = clip<float, float>(breakout_torque * 12.0f, 1500.0f, 30000.0f);

	// Provisional friction prior to cascade tuning
	sysid.dynamic_friction = clip<float, float>(breakout_torque * 0.7f, 20.0f, sysid.max_test_torque * 0.7f);
	sysid.B_phys = 0.0f;

	// --- Step 2.2: Provisional Differential Inertia J in the angle domain (rolling start, Action 1 / R5) ---
	// Two torques T1 < T2 per direction starting from the same rolling speed & angle over the same angular window d_theta.
	// Generalized energy balance: J = (2*(T2 - T1)*d_theta - B*(Wv2 - Wv1)) / ((w2_out^2 - w2_in^2) - (w1_out^2 - w1_in^2)).
	// Cogging work cancels in (T2 - T1) because both pulses traverse the exact same angular window.
	broadcastLog(0, "-- 2.2 Inertia J  (differential pulses, same angle)");
	float t1_min = std::min<float>(breakout_torque * 1.6f, sysid.max_test_torque * 0.45f);
	float t1_torque = clip<float, float>(sysid.dynamic_friction + 400.0f, t1_min, sysid.max_test_torque * 0.45f);
	float t2_torque = clip<float, float>(std::max<float>(breakout_torque * 3.5f, t1_torque * 1.8f), t1_torque + 300.0f, sysid.max_test_torque * 0.78f);

	uint16_t pole_pairs = std::max<uint16_t>(1, tmc.conf.motconf.pole_pairs);
	float cog_period = 1.0f / (float)pole_pairs;
	float d_theta_turns = 0.12f;
	float d_theta_rad = d_theta_turns * 2.0f * PI;
	const float roll_vel_turns = 10.0f / 60.0f; // 10 RPM rolling start (above stiction)
	const float omega_max_rad = (300.0f / 60.0f) * 2.0f * PI; // 300 RPM overspeed safety limit (R5)
	const float j_exit_max_rad = (90.0f / 60.0f) * 2.0f * PI; // C4: target max exit speed of the J pulses
	const float kv_roll = clip<float, float>(kp_sector * 0.08f, 50.0f, 3000.0f);

	// Least-squares linear slope estimator over the last ~2 ms (max 16 samples at up to 8 kHz) — zero EMA lag (R5)
	constexpr int LS_MAX_N = 16;
	const int ls_n = clip<int, int>((int)roundf(2000.0f / (float)enc.base_period_us), 4, LS_MAX_N);
	auto computeLsSlopeRad = [&](const float* pos_ring, const float* t_ring, int count, int head) -> float {
		int n = std::min<int>(count, ls_n);
		if (n < 2) return 0.0f;
		float sum_t = 0.0f, sum_p = 0.0f;
		int start = (head - n + LS_MAX_N) % LS_MAX_N;
		float t0 = t_ring[start];
		for (int k = 0; k < n; k++) {
			int idx = (start + k) % LS_MAX_N;
			sum_t += (t_ring[idx] - t0);
			sum_p += pos_ring[idx];
		}
		float mean_t = sum_t / (float)n;
		float mean_p = sum_p / (float)n;
		float num = 0.0f, den = 0.0f;
		for (int k = 0; k < n; k++) {
			int idx = (start + k) % LS_MAX_N;
			float dt_k = (t_ring[idx] - t0) - mean_t;
			float dp_k = pos_ring[idx] - mean_p;
			num += dt_k * dp_k;
			den += dt_k * dt_k;
		}
		return (den > 1e-12f) ? ((num / den) * 2.0f * PI) : 0.0f;
	};

	float j_sum = 0.0f;
	int j_valid_cnt = 0;
	float base_angle = tmc.getAbsolutePosition();
	float saved_w_in_rad[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
	float saved_w_exit_rad[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
	float saved_vis_work[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
	float saved_t_used[2][2] = {{t1_torque, t2_torque}, {t1_torque, t2_torque}};
	bool saved_pulse_ok[2][2] = {{false, false}, {false, false}};

	for (int dir = 0; dir < 2 && !isEstopActive() && tmc.hasPower(); dir++) {
		float sign = (dir == 0) ? 1.0f : -1.0f;
		float pulse_torques[2] = {t1_torque, t2_torque};

		for (int p_idx = 0; p_idx < 2 && !isEstopActive() && tmc.hasPower(); p_idx++) {
			int t2_retries = 0;
			while (true) {
				// Return to base_angle so both pulses traverse the exact same cogging window
				uint32_t ret_start = HAL_GetTick();
				float ret_pos = tmc.getAbsolutePosition();
				float prev_ret_p = ret_pos;
				uint32_t next_tick = micros();
				tmc.startCalibTimers(TIM_TMC_ARR);
				while (fabsf(tmc.getAbsolutePosition() - base_angle) > 0.004f && (HAL_GetTick() - ret_start) < 2500 && !isEstopActive() && tmc.hasPower()) {
					next_tick += enc.base_period_us;
					float cur_p = tmc.getAbsolutePosition();
					float step_dir = (ret_pos > base_angle) ? -0.35f : 0.35f;
					ret_pos += step_dir * dt_sec;
					float raw_v = (cur_p - prev_ret_p) / dt_sec;
					prev_ret_p = cur_p;
					float cmd = clip<float, float>((ret_pos - cur_p) * kp_sector + (step_dir - raw_v) * kv_roll,
						-sysid.max_test_torque * 0.6f, sysid.max_test_torque * 0.6f);
					tmc.applySafeTorque(cmd);
					refreshWatchdog();
					waitNextTick(next_tick);
				}
				tmc.stopCalibTimers();
				tmc.applySafeTorque(0);
				if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
				if (!safeDelay(120)) { *err = "Abort: Emergency stop engaged"; return false; }

				// Rolling start (R5): P + velocity-damping loop until measured speed is within +-10% of roll_vel_turns for 50 ms
				float pos_ring[LS_MAX_N] = {0.0f};
				float t_ring[LS_MAX_N] = {0.0f};
				int ring_head = 0, ring_cnt = 0;
				uint32_t roll_start_ms = HAL_GetTick();
				uint32_t roll_t0_us = micros();
				float roll_target = tmc.getAbsolutePosition();
				float prev_roll_p = roll_target;
				uint32_t in_band_ms = 0;
				uint32_t in_band_start = 0;
				bool in_band = false;
				next_tick = roll_t0_us;

				tmc.startCalibTimers(TIM_TMC_ARR);
				while ((HAL_GetTick() - roll_start_ms) < 800 && !isEstopActive() && tmc.hasPower()) {
					next_tick += enc.base_period_us;
					roll_target += sign * roll_vel_turns * dt_sec;
					uint32_t now_us = micros();
					float cur_p = tmc.getAbsolutePosition();
					float raw_v = (cur_p - prev_roll_p) / dt_sec;
					prev_roll_p = cur_p;

					pos_ring[ring_head] = cur_p;
					t_ring[ring_head] = (float)(now_us - roll_t0_us) * 1e-6f;
					ring_head = (ring_head + 1) % LS_MAX_N;
					if (ring_cnt < LS_MAX_N) ring_cnt++;

					float cmd = clip<float, float>(
						(roll_target - cur_p) * kp_sector + (sign * roll_vel_turns - raw_v) * kv_roll + sign * sysid.dynamic_friction,
						-sysid.max_test_torque * 0.6f, sysid.max_test_torque * 0.6f);
					tmc.applySafeTorque(cmd);

					if (ring_cnt >= ls_n) {
						float w_meas_turns = (sign * computeLsSlopeRad(pos_ring, t_ring, ring_cnt, ring_head)) / (2.0f * PI);
						if (fabsf(w_meas_turns - roll_vel_turns) <= 0.10f * roll_vel_turns) {
							if (!in_band) { in_band = true; in_band_start = HAL_GetTick(); }
							in_band_ms = HAL_GetTick() - in_band_start;
							if (in_band_ms >= 50) break;
						} else {
							in_band = false;
							in_band_ms = 0;
						}
					}
					refreshWatchdog();
					waitNextTick(next_tick);
				}
				if (isEstopActive()) { tmc.stopCalibTimers(); tmc.applySafeTorque(0); *err = "Abort: Emergency stop engaged"; return false; }

				// Entry speed measured with the exact same 2 ms LS slope estimator as exit speed
				float w_in_rad = fabsf(computeLsSlopeRad(pos_ring, t_ring, ring_cnt, ring_head));
				if (w_in_rad < 0.2f) w_in_rad = roll_vel_turns * 2.0f * PI;

				// Apply constant torque pulse over d_theta_turns and measure exit velocity (with omega_max guard)
				float pulse_start_pos = tmc.getAbsolutePosition();
				float prev_p = pulse_start_pos;
				uint32_t pulse_start_us = micros();
				float int_w_dtheta = 0.0f;
				bool reached = false;
				bool overspeed = false;

				tmc.applySafeTorque(sign * pulse_torques[p_idx]);
				while ((micros() - pulse_start_us) < 600000 && !isEstopActive() && tmc.hasPower()) {
					next_tick += enc.base_period_us;
					uint32_t now_us = micros();
					float cur_p = tmc.getAbsolutePosition();
					float dp = cur_p - prev_p;

					pos_ring[ring_head] = cur_p;
					t_ring[ring_head] = (float)(now_us - roll_t0_us) * 1e-6f;
					ring_head = (ring_head + 1) % LS_MAX_N;
					if (ring_cnt < LS_MAX_N) ring_cnt++;

					float w_ls_rad = fabsf(computeLsSlopeRad(pos_ring, t_ring, ring_cnt, ring_head));
					int_w_dtheta += w_ls_rad * fabsf(dp) * 2.0f * PI;
					prev_p = cur_p;

					if (w_ls_rad > omega_max_rad) {
						overspeed = true;
						break;
					}
					if (sign * (cur_p - pulse_start_pos) >= d_theta_turns) {
						reached = true;
						break;
					}
					refreshWatchdog();
					waitNextTick(next_tick);
				}
				float w_exit_rad = fabsf(computeLsSlopeRad(pos_ring, t_ring, ring_cnt, ring_head));

				// R5: Active braking with velocity loop until |w| < roll_vel_turns (limited to 0.6 * max_test_torque)
				uint32_t brake_start_ms = HAL_GetTick();
				while ((HAL_GetTick() - brake_start_ms) < 800 && !isEstopActive() && tmc.hasPower()) {
					next_tick += enc.base_period_us;
					uint32_t now_us = micros();
					float cur_p = tmc.getAbsolutePosition();
					pos_ring[ring_head] = cur_p;
					t_ring[ring_head] = (float)(now_us - roll_t0_us) * 1e-6f;
					ring_head = (ring_head + 1) % LS_MAX_N;
					if (ring_cnt < LS_MAX_N) ring_cnt++;

					float w_cur_turns = computeLsSlopeRad(pos_ring, t_ring, ring_cnt, ring_head) / (2.0f * PI);
					if (fabsf(w_cur_turns) < roll_vel_turns) break;
					float brake_cmd = clip<float, float>(-w_cur_turns * kv_roll, -sysid.max_test_torque * 0.6f, sysid.max_test_torque * 0.6f);
					tmc.applySafeTorque(brake_cmd);
					refreshWatchdog();
					waitNextTick(next_tick);
				}
				tmc.stopCalibTimers();
				tmc.applySafeTorque(0);
				if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

				// R5: If T2 aborted on omega_max, retry with T2 <- 0.7 * T2 (keeping T2 - T1 >= 300).
				// C4: also retry (x0.75) when T2 reached the window but exited above 90 RPM: the viscous work then
				// dominates the energy balance (5th run: 57 % of the net torque) and J varies +-13 % between runs.
				const bool too_fast = reached && !overspeed && (w_exit_rad > j_exit_max_rad);
				if ((overspeed || too_fast) && p_idx == 1 && t2_retries < 3) {
					float reduced_t2 = pulse_torques[1] * (overspeed ? 0.7f : 0.75f);
					if (reduced_t2 - pulse_torques[0] >= 300.0f) {
						pulse_torques[1] = reduced_t2;
						t2_retries++;
						broadcastLog(0, "   ! pulse T2 %s (exit %.0f RPM), retry at %.0f Iq",
							overspeed ? "overspeed" : "too fast", w_exit_rad * 60.0f / (2.0f * PI), pulse_torques[1]);
						if (!safeDelay(150)) { *err = "Abort: Emergency stop engaged"; return false; }
						continue;
					}
				}

				if (reached && !overspeed && w_exit_rad > w_in_rad + 0.5f) {
					saved_w_in_rad[dir][p_idx] = w_in_rad;
					saved_w_exit_rad[dir][p_idx] = w_exit_rad;
					saved_vis_work[dir][p_idx] = int_w_dtheta;
					saved_t_used[dir][p_idx] = pulse_torques[p_idx];
					saved_pulse_ok[dir][p_idx] = true;
				}
				if (!safeDelay(200)) { *err = "Abort: Emergency stop engaged"; return false; }
				break;
			}
		}

		if (saved_pulse_ok[dir][0] && saved_pulse_ok[dir][1]) {
			float dw2_1 = (saved_w_exit_rad[dir][0] * saved_w_exit_rad[dir][0]) - (saved_w_in_rad[dir][0] * saved_w_in_rad[dir][0]);
			float dw2_2 = (saved_w_exit_rad[dir][1] * saved_w_exit_rad[dir][1]) - (saved_w_in_rad[dir][1] * saved_w_in_rad[dir][1]);
			float dw2 = dw2_2 - dw2_1;
			float dT = saved_t_used[dir][1] - saved_t_used[dir][0];
			if (dw2 > 1.0f && dT > 50.0f) {
				j_sum += (2.0f * dT * d_theta_rad) / dw2;
				j_valid_cnt++;
			}
		}
	}
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
	if (j_valid_cnt == 0) { *err = "Abort: Motor did not move during inertia measurement"; return false; }

	sysid.J_phys = j_sum / (float)j_valid_cnt;

	// Helper lambda to tune cascade gains from current (J_phys, B_phys)
	auto tuneCascade = [&](float& out_f_bw) {
		float J_scaled_local = sysid.J_phys * 100.0f;
		float J_turns = 2.0f * PI * sysid.J_phys;
		float B_turns = 2.0f * PI * sysid.B_phys;
		out_f_bw = clip<float>(16.5f - (0.0047f * J_scaled_local), 6.0f, 15.0f);
		float wn = 2.0f * PI * out_f_bw;

		float kv_discrete_limit = (enc.dt_decimated > 0.00005f) ? (0.35f * J_turns / enc.dt_decimated) : 50000.0f;
		float kp_max = (enc.dt_decimated > 0.00005f) ? std::min<float>(1500000.0f, 0.25f * J_turns / (enc.dt_decimated * enc.dt_decimated)) : 1500000.0f;
		float ki_max = std::min<float>(500000.0f, kp_max * 2.5f);
		sysid.ctrl.Kp = clip<float, float>(1.6f * wn * wn * J_turns * enc.resolution_penalty, 250.0f, std::max<float>(250.0f, kp_max));
		sysid.ctrl.Kv = clip<float, float>((2.2f * wn * J_turns - B_turns) * enc.resolution_penalty, 0.0f, kv_discrete_limit);
		sysid.ctrl.Ki = clip<float, float>(0.15f * wn * wn * wn * J_turns * enc.resolution_penalty * enc.resolution_penalty, 10.0f, std::max<float>(10.0f, ki_max));
		sysid.ctrl.int_limit = sysid.max_test_torque * 0.6f;

		float fc_vel = 3.0f * out_f_bw;
		sysid.ctrl.vel_alpha = clip<float, float>((2.0f * PI * fc_vel * enc.dt_decimated) / (1.0f + 2.0f * PI * fc_vel * enc.dt_decimated), 0.05f, 0.8f);
	};

	float f_bw = 10.0f;
	tuneCascade(f_bw);

	// --- Step 2.3: Steady-state friction separation with tuned cascade (>= 1 s settling, FWD + BWD, Action 2 / R9) ---
	broadcastLog(0, "-- 2.3 Friction  (15 and 45 RPM, FWD+BWD)");
	float mean_trq_speeds[2] = {0.0f, 0.0f};
	float mean_trq_dir[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
	constexpr float test_rpms[2] = {15.0f, 45.0f};
	// Measure over an integer number of pole-pair periods (~0.25 rev) after >= 1.0 s settling
	int fric_periods = std::max<int>(1, (int)roundf(0.25f / cog_period));
	float fric_span_turns = clip<float, float>((float)fric_periods * cog_period, 0.15f, 0.50f);

	for (int s_idx = 0; s_idx < 2 && !isEstopActive() && tmc.hasPower(); s_idx++) {
		const int8_t f_dirs[2] = {1, -1};
		float dir_trq_sum = 0.0f;
		int dir_ok = 0;
		for (int d = 0; d < 2 && !isEstopActive() && tmc.hasPower(); d++) {
			float dir_sign = (float)f_dirs[d];
			float w_turns = dir_sign * (test_rpms[s_idx] / 60.0f);
			float target_p = tmc.getAbsolutePosition();
			float prev_p = target_p;
			float b_sum_torque = 0.0f;
			uint32_t b_samples = 0;
			uint32_t b_start = HAL_GetTick();
			uint32_t settle_ms = 1000;
			uint32_t b_timeout = settle_ms + (uint32_t)((fric_span_turns * 60000.0f) / test_rpms[s_idx]) + 2500;
			uint32_t next_tick = micros();
			uint32_t dec_cnt = 0;
			float iq_cmd = 0.0f;
			bool measuring = false;
			float meas_start_pos = 0.0f;

			sysid.ctrl.reset(w_turns);
			tmc.startCalibTimers(TIM_TMC_ARR);
			while ((HAL_GetTick() - b_start) < b_timeout && !isEstopActive() && tmc.hasPower()) {
				next_tick += enc.base_period_us;
				target_p += w_turns * dt_sec;
				float cur_p = tmc.getAbsolutePosition();

				if (dec_cnt % enc.decimation_ratio == 0) {
					float err_p = target_p - cur_p;
					float raw_vel = (cur_p - prev_p) / enc.dt_decimated;
					prev_p = cur_p;
					float iq_pid = sysid.ctrl.update(err_p, w_turns, raw_vel, enc.dt_decimated, sysid.max_test_torque);
					iq_cmd = clip<float, float>(iq_pid + dir_sign * sysid.dynamic_friction, -sysid.max_test_torque, sysid.max_test_torque);
					tmc.applySafeTorque(iq_cmd);
				}
				dec_cnt++;

				if ((HAL_GetTick() - b_start) >= settle_ms) {
					if (!measuring) {
						measuring = true;
						meas_start_pos = cur_p;
					}
					b_sum_torque += dir_sign * iq_cmd;
					b_samples++;
					if (dir_sign * (cur_p - meas_start_pos) >= fric_span_turns) {
						break;
					}
				}
				refreshWatchdog();
				waitNextTick(next_tick);
			}
			tmc.stopCalibTimers();
			tmc.applySafeTorque(0);
			if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

			if (b_samples > 0) {
				mean_trq_dir[s_idx][d] = b_sum_torque / (float)b_samples;
				dir_trq_sum += mean_trq_dir[s_idx][d];
				dir_ok++;
			}
			if (!safeDelay(200)) { *err = "Abort: Emergency stop engaged"; return false; }
		}
		mean_trq_speeds[s_idx] = (dir_ok > 0) ? (dir_trq_sum / (float)dir_ok) : breakout_torque;
	}
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	float w1_rad = (test_rpms[0] / 60.0f) * 2.0f * PI;
	float w2_rad = (test_rpms[1] / 60.0f) * 2.0f * PI;
	sysid.B_phys = clip<float, float>((mean_trq_speeds[1] - mean_trq_speeds[0]) / (w2_rad - w1_rad), 0.0f, 1000.0f);
	sysid.dynamic_friction = clip<float, float>(mean_trq_speeds[0] - (sysid.B_phys * w1_rad), 20.0f, sysid.max_test_torque * 0.7f);
	float B_scaled = sysid.B_phys * 100.0f;
	float asym_15 = fabsf(mean_trq_dir[0][0] - mean_trq_dir[0][1]);
	float asym_45 = fabsf(mean_trq_dir[1][0] - mean_trq_dir[1][1]);

	broadcastLog(0, "   T@15 %.0f  T@45 %.0f  ->  Tc %.0f  B %.2f  (asym %.0f / %.0f)",
		mean_trq_speeds[0], mean_trq_speeds[1], sysid.dynamic_friction, sysid.B_phys, asym_15, asym_45);

	// Refine J_phys using the newly identified steady-state B_phys on the saved differential pulse work (R5 generalized energy balance)
	float j_ref_sum = 0.0f;
	int j_ref_cnt = 0;
	float max_viscous_ratio = 0.0f;
	for (int dir = 0; dir < 2; dir++) {
		if (saved_pulse_ok[dir][0] && saved_pulse_ok[dir][1]) {
			float dw2_1 = (saved_w_exit_rad[dir][0] * saved_w_exit_rad[dir][0]) - (saved_w_in_rad[dir][0] * saved_w_in_rad[dir][0]);
			float dw2_2 = (saved_w_exit_rad[dir][1] * saved_w_exit_rad[dir][1]) - (saved_w_in_rad[dir][1] * saved_w_in_rad[dir][1]);
			float dw2 = dw2_2 - dw2_1;
			float dT = saved_t_used[dir][1] - saved_t_used[dir][0];
			if (dw2 > 1.0f && dT > 50.0f) {
				float net_work = dT * d_theta_rad - sysid.B_phys * (saved_vis_work[dir][1] - saved_vis_work[dir][0]);
				if (net_work > 0.2f * dT * d_theta_rad) {
					j_ref_sum += (2.0f * net_work) / dw2;
					j_ref_cnt++;
				}
				float net_t2 = std::max<float>(100.0f, saved_t_used[dir][1] - sysid.dynamic_friction);
				float vis_ratio = (sysid.B_phys * saved_w_exit_rad[dir][1]) / net_t2;
				if (vis_ratio > max_viscous_ratio) max_viscous_ratio = vis_ratio;
			}
		}
	}
	if (j_ref_cnt > 0) {
		sysid.J_phys = j_ref_sum / (float)j_ref_cnt;
	}
	if (max_viscous_ratio > 0.10f) {
		broadcastLog(0, "   ! viscous torque during J pulse: %.0f%% of net torque", max_viscous_ratio * 100.0f);
	}
	float J_scaled = sysid.J_phys * 100.0f;

	// --- Step 2.4: Final Cascade Pole Placement (Kp, Kv, Ki) with refined J_phys & B_phys ---
	tuneCascade(f_bw);

	logResult("J %.1f  B %.1f  bw %.1f Hz  |  cascade Kp %.0f  Kv %.1f  Ki %.0f",
		J_scaled, B_scaled, f_bw, sysid.ctrl.Kp, sysid.ctrl.Kv, sysid.ctrl.Ki);
	return true;
}

// ============================================================================
// Step 2.5: Stability Validation Rotation
// ============================================================================

bool TMC4671CoggingCalibrator::validateTracking(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, char* errBuf, size_t errBufSize, const char** err) {
	logStep(3, "Tracking validation", "(%.1f RPM)", enc.calib_rpm);

	float val_target_pos = tmc.getAbsolutePosition();
	float val_prev_pos = val_target_pos;
	float max_err_deg = 0.0f;
	uint32_t val_start = HAL_GetTick();
	uint32_t next_tick = micros();
	float dt_sec = (float)enc.base_period_us / 1000000.0f;
	float val_target_vel = enc.calib_rpm / 60.0f;
	uint32_t dec_cnt = 0;

	sysid.ctrl.reset(val_target_vel);
	tmc.startCalibTimers(TIM_TMC_ARR);
	while (HAL_GetTick() - val_start < VAL_TOTAL_DURATION_MS && !isEstopActive() && tmc.hasPower()) {
		next_tick += enc.base_period_us;
		val_target_pos += val_target_vel * dt_sec;

		if (dec_cnt % enc.decimation_ratio == 0) {
			float cur_pos = tmc.getAbsolutePosition();
			float pos_err = val_target_pos - cur_pos;
			float raw_vel = (cur_pos - val_prev_pos) / enc.dt_decimated;
			val_prev_pos = cur_pos;

			float iq_pid = sysid.ctrl.update(pos_err, val_target_vel, raw_vel, enc.dt_decimated, sysid.max_test_torque);
			float iq_ff = sysid.dynamic_friction + (sysid.B_phys * 2.0f * PI * val_target_vel);
			tmc.applySafeTorque(clip<float, float>(iq_pid + iq_ff, -sysid.max_test_torque, sysid.max_test_torque));

			if (HAL_GetTick() - val_start > COGGING_WARMUP_MS) {
				if (fabsf(pos_err) * 360.0f > max_err_deg) max_err_deg = fabsf(pos_err) * 360.0f;
			}
		}
		dec_cnt++;
		refreshWatchdog();
		waitNextTick(next_tick);
	}
	tmc.stopCalibTimers();
	tmc.applySafeTorque(0);

	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
	if (max_err_deg > 5.0f) {
		snprintf(errBuf, errBufSize, "Abort: Stability check failed (%.2f deg > 5.0 deg)", max_err_deg);
		broadcastLog(0, "%s", errBuf);
		*err = errBuf;
		return false;
	}
	logResult("OK  max error %.2f deg (limit 5.0)", max_err_deg);
	if (!safeDelay(250)) { *err = "Abort: Emergency stop engaged"; return false; }
	return true;
}

// ============================================================================
// Step 3/4: Tier 0 Static Cogging DFT (Separated FWD/BWD + Causal Inertia)
// ============================================================================

bool TMC4671CoggingCalibrator::acquireTier0Dft(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingDftBuffers& buf, const char** err) {
	logStep(4, "Static cogging table", "(%.1f RPM, 1 rev FWD + 1 rev BWD)", enc.calib_rpm);
	const int8_t dirs[2] = {1, -1};
	buf.dual_dir_separated = true;
	float dt_sec = (float)enc.base_period_us / 1000000.0f;

	for (int8_t p : dirs) {
		if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

		float target_rpm = (p == 1) ? enc.calib_rpm : -enc.calib_rpm;
		float target_vel_turns = target_rpm / 60.0f;
		float target_pos_f = tmc.getFilteredPosition();
		float integrated_distance = 0.0f;
		float max_iq_cmd_used = 0.0f;
		float max_err_seen = 0.0f;
		uint32_t dec_total = 0;
		uint32_t stale_enc_cnt = 0;
		float* cur_cos_acc = (p == 1) ? buf.iq_fwd_cos : buf.iq_acc_cos;
		float* cur_sin_acc = (p == 1) ? buf.iq_fwd_sin : buf.iq_acc_sin;

		sysid.ctrl.reset(target_vel_turns);
		if (!safeDelay(1000)) { *err = "Abort: Emergency stop engaged"; return false; }

		if (!isEstopActive() && tmc.hasPower()) {
			tmc.calibStartTime = HAL_GetTick();
			uint32_t next_tick = micros();
			float prev_actual_pos_f = tmc.getFilteredPosition();
			float prev_meas_pos_f = prev_actual_pos_f;
			float prev_vel_turns = target_vel_turns;
			uint32_t dec_cnt = 0;
			float iq_cmd = 0.0f;
			float prev_iq_cmd = 0.0f;
			float prev2_iq_cmd = 0.0f;
			float iq_mag_raw = 0.0f;

			tmc.startCalibTimers(TIM_TMC_ARR);
			while (HAL_GetTick() - tmc.calibStartTime < REVOLUTION_TIME_MS && !isEstopActive() && tmc.hasPower()) {
				next_tick += enc.base_period_us;

				float step = target_vel_turns * dt_sec;
				target_pos_f += step;
				if (target_pos_f >= 1.0f) target_pos_f -= 1.0f;
				if (target_pos_f < 0.0f) target_pos_f += 1.0f;

				float actual_pos_f = tmc.getFilteredPosition();
				float meas_step = fabsf(tmc.getWrappedError(actual_pos_f, prev_meas_pos_f));
				prev_meas_pos_f = actual_pos_f;

				if (dec_cnt % enc.decimation_ratio == 0) {
					float error = tmc.getWrappedError(target_pos_f, actual_pos_f);
					// Compute forward displacement (actual - prev) so velocity damping and inertia have correct sign.
					float delta_pos = tmc.getWrappedError(actual_pos_f, prev_actual_pos_f);
					float current_vel_turns = delta_pos / enc.dt_decimated;
					float current_accel_rad = ((current_vel_turns - prev_vel_turns) / enc.dt_decimated) * 2.0f * PI;

					prev_actual_pos_f = actual_pos_f;
					prev_vel_turns = current_vel_turns;

					float iq_inertia = sysid.J_phys * current_accel_rad;
					float iq_pid = sysid.ctrl.update(error, target_vel_turns, current_vel_turns, enc.dt_decimated, sysid.max_test_torque);
					float iq_ff = ((target_rpm > 0) ? sysid.dynamic_friction : -sysid.dynamic_friction) + (sysid.B_phys * 2.0f * PI * target_vel_turns);
					prev2_iq_cmd = prev_iq_cmd;
					prev_iq_cmd = iq_cmd;
					iq_cmd = clip<float, float>(iq_pid + iq_ff, -sysid.max_test_torque, sysid.max_test_torque);

					// ZOH double-integrator alignment: backward second difference responds to 0.5*(u[n-1] + u[n-2]).
					iq_mag_raw = 0.5f * (prev_iq_cmd + prev2_iq_cmd) - iq_inertia;

					if (HAL_GetTick() - tmc.calibStartTime > COGGING_WARMUP_MS) {
						dec_total++;
						if (delta_pos == 0.0f) stale_enc_cnt++;
						if (fabsf(error) > max_err_seen) max_err_seen = fabsf(error);
						if (fabsf(iq_cmd) > max_iq_cmd_used) max_iq_cmd_used = fabsf(iq_cmd);
					}
					tmc.applySafeTorque(iq_cmd);
				}
				dec_cnt++;

				if (integrated_distance < 1.0f && (HAL_GetTick() - tmc.calibStartTime > COGGING_WARMUP_MS)) {
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
					float id = (float)tmc.getActualFlux();
#endif
					// Compute 24-bit FPU trigonometric seed to preserve full 22-bit encoder precision up to H127.
					float angle_rad = actual_pos_f * (2.0f * PI);
					float s1 = sinf(angle_rad);
					float c1 = cosf(angle_rad);

					float cur_s = s1, cur_c = c1;
					for (int k = 1; k < COGGING_CALIB_DFT_HARMONICS; k++) {
						cur_cos_acc[k] += (iq_mag_raw * cur_c);
						cur_sin_acc[k] += (iq_mag_raw * cur_s);
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
						buf.id_acc_cos[k] += (id * cur_c);
						buf.id_acc_sin[k] += (id * cur_s);
#endif
						float next_c = cur_c * c1 - cur_s * s1;
						float next_s = cur_c * s1 + cur_s * c1;
						cur_c = next_c;
						cur_s = next_s;
					}
					if (p == 1) buf.fwd_samples++; else buf.bwd_samples++;
					buf.total_samples++;
					integrated_distance += meas_step;
				}

				refreshWatchdog();
				waitNextTick(next_tick);
			}
			tmc.stopCalibTimers();
		}
		tmc.applySafeTorque(0);
		if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

		float stale_pct = (dec_total > 0) ? (100.0f * (float)stale_enc_cnt / (float)dec_total) : 0.0f;
		broadcastLog(0, "   %s  dist %.2f rev  err %.2f deg  Iq %3.0f  stale %.1f%%",
			(p == 1) ? "FWD" : "BWD", integrated_distance, (max_err_seen * 360.0f), max_iq_cmd_used, stale_pct);
	}
	return true;
}

// ============================================================================
// Step 4/8 (4.1): Harmonics Extraction & Electrical/Mechanical Diagnostics
// ============================================================================

bool TMC4671CoggingCalibrator::extractHarmonics(const CoggingDftBuffers& buf, int& main_h, uint16_t& max_order, const char** err) {
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
	if (buf.total_samples == 0) { *err = "Abort: No DFT samples collected"; return false; }

	broadcastLog(0, "-- 4.1 Harmonic extraction");

	struct TempHarmonic { float32_t mag; uint16_t k; float32_t phase; };
	TempHarmonic* candidates = (TempHarmonic*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(TempHarmonic));
	if (!candidates) {
		*err = "Abort: Memory fail (candidates)";
		return false;
	}

	float norm = 2.0f / (float)buf.total_samples;
	if (buf.dual_dir_separated && buf.fwd_samples > 0 && buf.bwd_samples > 0) {
		float norm_f = 2.0f / (float)buf.fwd_samples;
		float norm_b = 2.0f / (float)buf.bwd_samples;
		for (int k = 1; k < COGGING_CALIB_DFT_HARMONICS; k++) {
			// Action 10: complex FWD/BWD averaging cancels direction-dependent position friction
			float re_avg = 0.5f * (buf.iq_fwd_cos[k] * norm_f + buf.iq_acc_cos[k] * norm_b);
			float im_avg = 0.5f * (buf.iq_fwd_sin[k] * norm_f + buf.iq_acc_sin[k] * norm_b);
			candidates[k].mag = sqrtf(re_avg * re_avg + im_avg * im_avg);
			candidates[k].phase = atan2f(re_avg, im_avg);
			candidates[k].k = k;
		}
	} else {
		for (int k = 1; k < COGGING_CALIB_DFT_HARMONICS; k++) {
			float re = buf.iq_acc_cos[k] * norm;
			float im = buf.iq_acc_sin[k] * norm;
			candidates[k].mag = sqrtf(re * re + im * im);
			candidates[k].phase = atan2f(re, im);
			candidates[k].k = k;
		}
	}

	if (candidates[1].mag > 5000.0f) {
		broadcastLog(0, "   ! high eccentricity (H1 %.0f)", candidates[1].mag);
	}
	// C6: Diagnostic log of low-order amplitudes H1-H7 (FWD/BWD complex average)
	broadcastLog(0, "   low orders  H1 %.1f  H2 %.1f  H3 %.1f  H4 %.1f  H5 %.1f  H6 %.1f  H7 %.1f",
		candidates[1].mag, candidates[2].mag, candidates[3].mag, candidates[4].mag,
		candidates[5].mag, candidates[6].mag, candidates[7].mag);

	// C9: constant lower bound. The bound only serves to reject H1-H3 (eccentricity, or wheel imbalance if calibrated with a wheel);
	// clip(P, 4, 11) gave no benefit for high pole counts (electrical ripple starts at H=P anyway).
	const int k_min = 4;
	broadcastLog(0, "   top %d harmonics, order >= %d (pole pairs %u)", COGGING_HARMONICS_COUNT, k_min, tmc.conf.motconf.pole_pairs);
	memset(tmc.cogging_harmonics, 0, sizeof(tmc.cogging_harmonics));

	for (int n = 0; n < COGGING_HARMONICS_COUNT; n++) {
		float max_m = 0.0f;
		int best_idx = -1;
		for (int k = k_min; k < COGGING_CALIB_DFT_HARMONICS; k++) {
			bool taken = false;
			for (int j = 0; j < n; j++) {
				if (tmc.cogging_harmonics[j].order == candidates[k].k) { taken = true; break; }
			}
			if (!taken && candidates[k].mag > max_m) {
				max_m = candidates[k].mag;
				best_idx = k;
			}
		}
		if (best_idx != -1) {
			tmc.cogging_harmonics[n].order = candidates[best_idx].k;
			tmc.cogging_harmonics[n].amplitude = candidates[best_idx].mag;
			tmc.cogging_harmonics[n].phase = candidates[best_idx].phase;
			tmc.cogging_harmonics[n].speed_delta = 0;
		}
	}

#ifdef COGGING_CALIB_ENABLE_ID_DIAG
	float h3_id = sqrtf(powf(buf.id_acc_cos[3] * norm, 2) + powf(buf.id_acc_sin[3] * norm, 2));
	float h6_id = sqrtf(powf(buf.id_acc_cos[6] * norm, 2) + powf(buf.id_acc_sin[6] * norm, 2));
	if (h3_id > 500.0f || h6_id > 500.0f) {
		broadcastLog(0, "   ! possible electrical phase imbalance");
	}
#endif
	vPortFree(candidates);

	main_h = -1;
	float max_amp = 0.0f;
	max_order = 1;
	// C7: main_h is always a cogging order (k >= 4), independently of k_min, so the speed tiers,
	// tau_lead and the scale projection never run on eccentricity / wheel imbalance (H1, H2).
	const uint16_t main_h_min_order = 4;
	for (int n = 0; n < COGGING_HARMONICS_COUNT; n++) {
		if (tmc.cogging_harmonics[n].order >= main_h_min_order && tmc.cogging_harmonics[n].amplitude > max_amp) {
			max_amp = tmc.cogging_harmonics[n].amplitude;
			main_h = n;
		}
		if (tmc.cogging_harmonics[n].amplitude > 0.0f && tmc.cogging_harmonics[n].order > max_order) {
			max_order = tmc.cogging_harmonics[n].order;
		}
	}

	if (main_h != -1) {
		logResult("Main harmonic H%u  A %.1f Iq  phase %.2f rad  (max order %u)",
			tmc.cogging_harmonics[main_h].order, tmc.cogging_harmonics[main_h].amplitude, tmc.cogging_harmonics[main_h].phase, max_order);
	}
	return true;
}

// ============================================================================
// C12/C13: Stabilized pass (shared by Step 5 scale fit, Step 6 S3 lead and Step 7 speed tiers)
// ============================================================================

void TMC4671CoggingCalibrator::initPassContext(const CoggingEncoderProfile& enc, const CoggingSysIdResult& sysid, int main_h, CoggingPassContext& ctx) {
	float sum_amp = 0.0f;
	for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
		sum_amp += tmc.cogging_harmonics[i].amplitude;
	}
	// Acceleration limit: J*a uses at most 30 % of the torque budget left after friction and full table
	const float torque_margin_budget = sysid.max_test_torque * 0.85f;
	const float static_demand = sysid.dynamic_friction + sum_amp;
	const float accel_budget = std::max<float>(0.0f, torque_margin_budget - static_demand);
	ctx.a_torque_turns = (sysid.J_phys > 1e-4f) ? (0.3f * accel_budget / sysid.J_phys) / (2.0f * PI) : 0.0f;
	if (!ctx.valid) {
		ctx.enc_update_s = enc.dt_decimated;
		ctx.valid = true;
	}
	ctx.main_amp = (main_h >= 0) ? tmc.cogging_harmonics[main_h].amplitude : 0.0f;
	ctx.main_order = (main_h >= 0) ? (float)tmc.cogging_harmonics[main_h].order : 1.0f;
}

// C12: identical start/stop history for every pass (FWD and BWD alike):
//   HOLD (standstill under position control) -> RAMP (limited acceleration + inertia feedforward)
//   -> SETTLE (until mean tracking and velocity errors are stable) -> MEASURE (revs of measured angle)
//   -> RAMP DOWN -> HOLD -> torque off.
// Replaces the velocity step (ctrl.reset(v_target) on a motor at rest, near-saturated Kv*v kick), the fixed
// 600 ms warm-up and the uncontrolled 150 ms coast between passes (2nd run: BWD-only anomaly at 30/90 RPM).
// C12b: every threshold = max(reference-rig value, adaptive term), see doc §11.12.5. On the reference rig
// (4,194,304 CPR, 4 kHz, no stale samples, J ~ 375, H36 ~ 14.3) every max() returns the reference value.
// C13: also used by calibrateScale() (doc §11.13), which only needs the main-harmonic residual r = u - J*alpha.
bool TMC4671CoggingCalibrator::runStabilizedPass(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingPassContext& ctx,
	float signed_vel, float revs, float ff_scale, float lead_s, int main_h, CoggingPassDft& dft, CoggingPassStats& st, const char** err) {
	memset(&dft, 0, sizeof(dft));
	st = CoggingPassStats();

	enum class PassPhase : uint8_t { HoldStart, Ramp, Settle, Measure, RampDown, HoldEnd, Done };
	const float ramp_time_s = 0.3f;                          // nominal 0 -> v_target ramp duration
	const float hold_still_vel_ref = 0.5f / 60.0f;           // reference standstill threshold: 0.5 RPM (turns/s)
	const uint32_t hold_ok_ms_ref = 100, hold_timeout_ms_ref = 1500;
	const float settle_err_ref = 0.1f / 360.0f;              // reference |mean position error|: 0.1 deg
	const float settle_vel_rel_ref = 0.05f;                  // reference |mean velocity error|: 5 % of v_target
	const float settle_vel_rel_max = 0.25f;                  // cap on the adaptive velocity tolerance
	const float settle_err_max = 2.0f / 360.0f;              // cap on the adaptive position tolerance: 2 deg
	const uint32_t settle_min_ms_ref = 300, settle_ok_ms_ref = 200, settle_timeout_ms_ref = 3000;
	const float settle_min_ms_per_tps = 200.0f;              // C17: extra minimum settle per turn/s (90 RPM: 600 ms, 10 RPM: 333 ms)
	const float ramp_accel_cap = 2.0f;                       // C17: absolute ramp acceleration cap (turns/s^2)
	const float ramp_jerk_time_s = 0.1f;                     // C17: acceleration rise/fall time of the S-curve
	const uint32_t settle_timeout_cap_ms = 10000;
	const float settle_ema_tau_ref = 0.1f;                   // reference settle EMA (averages cogging ripple)
	const float hold_ema_tau_ref = 0.02f;                    // reference hold EMA
	const float count_turns = 1.0f / (float)std::max<uint32_t>(1, enc.physical_cpr);
	const float J_safe = std::max<float>(1e-4f, sysid.J_phys);
	const float tier_dt_sec = (float)enc.base_period_us / 1000000.0f;
	const float v_target = fabsf(signed_vel);
	const float dir_sign = (signed_vel >= 0.0f) ? 1.0f : -1.0f;
	if (v_target < 1e-4f) return true;

	// Ramp acceleration (turns/s^2): nominal ramp time, capped by the torque budget, floored at a 2 s ramp
	float a_ramp = v_target / ramp_time_s;
	if (ctx.a_torque_turns > 0.0f) a_ramp = std::min<float>(a_ramp, ctx.a_torque_turns);
	// C17: absolute acceleration cap (5th run: 5 tr/s^2 to 90 RPM gave a visible jolt). Only the fast tiers are
	// affected: 10/15/30 RPM keep v/0.3 s (0.56/0.83/1.67 tr/s^2).
	a_ramp = std::min<float>(a_ramp, ramp_accel_cap);
	a_ramp = std::max<float>(a_ramp, v_target / 2.0f);
	// C17: jerk-limited (S-curve) ramp: the acceleration, hence the inertia feedforward J*a, rises and falls
	// over ramp_jerk_time_s instead of stepping. Without this, J*2*pi*a (~78 Iq at 90 RPM) was applied and
	// removed in one sample at both ends of the ramp.
	const float j_ramp = a_ramp / ramp_jerk_time_s;
	float a_mag = 0.0f; // current |a_ref| during Ramp / RampDown
	// C17: minimum settle time grows with speed (faster tiers carry more ramp energy / ripple), see doc §11.15
	const uint32_t settle_min_ms = settle_min_ms_ref + (uint32_t)(settle_min_ms_per_tps * v_target);
	const float v_coulomb_eps = 0.5f / 60.0f;                // Coulomb feedforward blended in below 0.5 RPM
	const float meas_timeout_ms = 2000.0f * revs / v_target + 2000.0f; // 2x nominal duration + 2 s (as before)

	// C12b: hold thresholds (from the encoder update period known at pass start)
	const float hold_tau = std::max<float>(hold_ema_tau_ref, 4.0f * ctx.enc_update_s);
	const float hold_still_vel = std::max<float>(hold_still_vel_ref, 3.0f * count_turns / hold_tau);
	const uint32_t hold_ok_ms = std::max<uint32_t>(hold_ok_ms_ref, (uint32_t)(5000.0f * hold_tau));
	const uint32_t hold_timeout_ms = std::max<uint32_t>(hold_timeout_ms_ref, 10 * hold_ok_ms);
	// Settle thresholds: reference values until computed at Settle entry (after the ramp)
	float settle_tau = settle_ema_tau_ref;
	float settle_err_turns = settle_err_ref;
	float settle_vel_abs = settle_vel_rel_ref * v_target;
	uint32_t settle_ok_ms = settle_ok_ms_ref;
	uint32_t settle_timeout_ms = settle_timeout_ms_ref;
	const uint32_t pass_timeout_ms = 2 * hold_timeout_ms + settle_timeout_cap_ms + (uint32_t)meas_timeout_ms
		+ (uint32_t)(2000.0f * (v_target / a_ramp)) + 2000;

	// C12b: live encoder update-period estimate (fresh-sample ratio while >= 2 counts per PID step)
	uint32_t enc_n_tot = 0, enc_n_fresh = 0;
	auto estimateEncUpdate = [&]() {
		if (enc_n_tot < 50) return;
		float fresh = (float)enc_n_fresh / (float)enc_n_tot;
		ctx.enc_update_s = clip<float, float>(enc.dt_decimated / std::max<float>(fresh, 1.0f / 16.0f),
			enc.dt_decimated, 16.0f * enc.dt_decimated);
	};
	// C12b: settle thresholds, computed once at Settle entry (encoder estimate refined during the ramp)
	auto computeSettleThresholds = [&]() {
		estimateEncUpdate();
		settle_tau = std::max<float>(settle_ema_tau_ref, 8.0f * ctx.enc_update_s);
		const float w_tau = 2.0f * PI * settle_tau;
		// Residual cogging ripple through the closed loop (main harmonic, 50 % of A0 assumed left after the
		// feedforward). Disturbance stiffness ~ max(Kp, Kv*w, J*w^2) in Iq/turn.
		const float f_cog = ctx.main_order * v_target;
		const float w_cog = 2.0f * PI * f_cog;
		const float k_dist = std::max<float>(sysid.ctrl.Kp,
			std::max<float>(sysid.ctrl.Kv * w_cog, J_safe * 2.0f * PI * w_cog * w_cog));
		const float x_cog = (k_dist > 1e-3f) ? (0.5f * ctx.main_amp / k_dist) : 0.0f;
		const float g_cog = 1.0f / sqrtf(1.0f + (w_tau * f_cog) * (w_tau * f_cog));
		// Stale-encoder sawtooth: peak v*(Te - T_pid) at 1/Te, attenuated by the EMA
		const float f_enc = 1.0f / std::max<float>(1e-6f, ctx.enc_update_s);
		const float g_enc = 1.0f / sqrtf(1.0f + (w_tau * f_enc) * (w_tau * f_enc));
		const float x_enc = v_target * std::max<float>(0.0f, ctx.enc_update_s - enc.dt_decimated);
		float err_adapt = std::max<float>(3.0f * count_turns, 2.0f * (x_cog * g_cog + x_enc * g_enc));
		settle_err_turns = std::max<float>(settle_err_ref, std::min<float>(err_adapt, settle_err_max));
		float vel_adapt = std::max<float>(3.0f * count_turns / settle_tau,
			2.0f * (w_cog * x_cog * g_cog + 2.0f * PI * f_enc * x_enc * g_enc));
		settle_vel_abs = std::max<float>(settle_vel_rel_ref * v_target,
			std::min<float>(vel_adapt, settle_vel_rel_max * v_target));
		settle_ok_ms = std::max<uint32_t>(settle_ok_ms_ref, (uint32_t)(2000.0f * settle_tau));
		const float tau_i = (sysid.ctrl.Ki > 1e-3f) ? (sysid.ctrl.Kp / sysid.ctrl.Ki) : 0.0f;
		uint32_t to_adapt = settle_min_ms + settle_ok_ms + (uint32_t)(3000.0f * tau_i);
		settle_timeout_ms = std::min<uint32_t>(settle_timeout_cap_ms, std::max<uint32_t>(settle_timeout_ms_ref, to_adapt));
	};

	float target_pos_f = tmc.getFilteredPosition();
	float prev_pos_f = target_pos_f;
	float prev_vel = 0.0f;
	float integrated_dist = 0.0f;
	float prev_meas_pos_f = target_pos_f;
	bool meas_started = false;
	uint32_t t_samples = 0;
	float acc_u_c[COGGING_HARMONICS_COUNT] = {0.0f};
	float acc_u_s[COGGING_HARMONICS_COUNT] = {0.0f};
	float acc_a_c[COGGING_HARMONICS_COUNT] = {0.0f};
	float acc_a_s[COGGING_HARMONICS_COUNT] = {0.0f};
	float acc_r_c = 0.0f, acc_r_s = 0.0f;

	PassPhase phase = PassPhase::HoldStart;
	float v_ref = 0.0f;                                     // signed reference velocity (turns/s)
	float a_ref = 0.0f;                                     // signed reference acceleration (turns/s^2)
	float vel_ema = 0.0f, err_ema = 0.0f, verr_ema = 0.0f;
	uint32_t t_pass_start = HAL_GetTick();
	uint32_t t_phase_start = t_pass_start;
	uint32_t t_ok_since = 0;
	bool ok_tracking = false;

	sysid.ctrl.reset(0.0f);
	uint32_t next_tick = micros();
	uint32_t dec_cnt = 0;
	float iq_cmd = 0.0f, prev_iq_cmd = 0.0f, prev2_iq_cmd = 0.0f;
	float u_aligned = 0.0f;
	float cur_accel_rad_hold = 0.0f;
	float last_pos_err = 0.0f;
	bool last_dpos_zero = false;
	float pass_err_max = 0.0f, pass_iq_max = 0.0f;
	uint32_t pass_stale_cnt = 0;
	// C18: loop timing jitter (real micros() period) and double-length encoder steps during Measure
	uint32_t last_loop_us = 0;
	float dt_dev_sq_sum = 0.0f, dt_max_us = 0.0f;
	uint32_t dt_n = 0, dbl_cnt = 0, dbl_n = 0, dt_back_cnt = 0;
	float last_dpos_abs = 0.0f;

	tmc.startCalibTimers(TIM_TMC_ARR);
	while (phase != PassPhase::Done && (HAL_GetTick() - t_pass_start) < pass_timeout_ms && !isEstopActive() && tmc.hasPower()) {
		next_tick += enc.base_period_us;
		uint32_t now_ms = HAL_GetTick();
		uint32_t phase_ms = now_ms - t_phase_start;

		// Reference generator (velocity profile) for the current phase
		switch (phase) {
		case PassPhase::Ramp:
		case PassPhase::RampDown: {
			// C17: S-curve on |v|. Remaining speed change dv_rem; the acceleration starts falling (slope -j)
			// as soon as the speed still gained while it decays to 0 (a^2 / 2j) reaches dv_rem.
			const bool up = (phase == PassPhase::Ramp);
			float v_mag = v_ref * dir_sign;
			float dv_rem = up ? (v_target - v_mag) : v_mag;
			if (a_mag * a_mag / (2.0f * j_ramp) >= dv_rem) {
				a_mag = std::max<float>(0.0f, a_mag - j_ramp * tier_dt_sec);
			} else {
				a_mag = std::min<float>(a_ramp, a_mag + j_ramp * tier_dt_sec);
			}
			// Guarantee progress near the end so the ramp cannot stall at a ~0 acceleration
			float step = std::max<float>(a_mag, 0.02f * a_ramp) * tier_dt_sec;
			v_mag += up ? step : -step;
			a_ref = (up ? dir_sign : -dir_sign) * a_mag;
			if (up && v_mag >= v_target) {
				v_ref = signed_vel; a_ref = 0.0f; a_mag = 0.0f;
				phase = PassPhase::Settle; t_phase_start = now_ms; t_ok_since = 0; ok_tracking = false;
				err_ema = 0.0f; verr_ema = 0.0f;
				computeSettleThresholds();
			} else if (!up && v_mag <= 0.0f) {
				v_ref = 0.0f; a_ref = 0.0f; a_mag = 0.0f;
				phase = PassPhase::HoldEnd; t_phase_start = now_ms; t_ok_since = 0; ok_tracking = false;
			} else {
				v_ref = dir_sign * v_mag;
			}
			break;
		}
		case PassPhase::Settle:
		case PassPhase::Measure:
			v_ref = signed_vel; a_ref = 0.0f;
			break;
		default: // HoldStart, HoldEnd: standstill under position control
			v_ref = 0.0f; a_ref = 0.0f;
			break;
		}

		target_pos_f += v_ref * tier_dt_sec;
		if (target_pos_f >= 1.0f) target_pos_f -= 1.0f;
		if (target_pos_f < 0.0f) target_pos_f += 1.0f;

		float actual_pos_f = tmc.getFilteredPosition();
		if (dec_cnt % enc.decimation_ratio == 0) {
			// Nominal dt on purpose (C23 reverted): the encoder is sampled on the TIM_TMC tick, not when this loop
			// wakes up. Run #7 shows dtJit ~99 us RMS but DblStep 0.2%: position steps stay regular, so dividing
			// them by the loop wake-up period would inject the scheduling jitter into velocity and acceleration.
			const float dt_dec = enc.dt_decimated;

			float pos_err = tmc.getWrappedError(target_pos_f, actual_pos_f);
			// Forward displacement (actual - prev) so high-speed velocity damping stays stabilizing.
			float dpos = tmc.getWrappedError(actual_pos_f, prev_pos_f);
			last_pos_err = pos_err;
			last_dpos_zero = (dpos == 0.0f);
			last_dpos_abs = fabsf(dpos);
			float cur_vel = dpos / dt_dec;
			cur_accel_rad_hold = ((cur_vel - prev_vel) / dt_dec) * 2.0f * PI;
			prev_pos_f = actual_pos_f;
			prev_vel = cur_vel;

			// C12b: encoder freshness statistics, only while moving >= 2 counts per PID step
			if (fabsf(v_ref) * dt_dec >= 2.0f * count_turns) {
				enc_n_tot++;
				if (!last_dpos_zero) enc_n_fresh++;
			}

			// Smoothed tracking indicators for the hold / settle tests (EMA averages out cogging ripple)
			float k_hold = std::min<float>(1.0f, dt_dec / hold_tau);
			float k_set = std::min<float>(1.0f, dt_dec / settle_tau);
			vel_ema += k_hold * (cur_vel - vel_ema);
			err_ema += k_set * (pos_err - err_ema);
			verr_ema += k_set * ((v_ref - cur_vel) - verr_ema);

			float iq_pid = sysid.ctrl.update(pos_err, v_ref, cur_vel, dt_dec, sysid.max_test_torque);
			// Feedforward: Coulomb (blended through zero velocity) + viscous + inertia on the reference profile.
			// During Measure v_ref = signed_vel and a_ref = 0: identical to the former constant-speed feedforward.
			float coulomb = sysid.dynamic_friction * clip<float, float>(v_ref / v_coulomb_eps, -1.0f, 1.0f);
			float iq_ff = coulomb + (sysid.B_phys * 2.0f * PI * v_ref) + (sysid.J_phys * 2.0f * PI * a_ref);
			prev2_iq_cmd = prev_iq_cmd;
			prev_iq_cmd = iq_cmd;
			iq_cmd = clip<float, float>(iq_pid + iq_ff, -sysid.max_test_torque, sysid.max_test_torque);

			// ZOH double-integrator alignment: backward second difference responds to 0.5*(u[n-1] + u[n-2]).
			u_aligned = 0.5f * (prev_iq_cmd + prev2_iq_cmd);
		}
		dec_cnt++;

		// Phase transitions driven by the tracking state
		switch (phase) {
		case PassPhase::HoldStart:
		case PassPhase::HoldEnd: {
			bool still = fabsf(vel_ema) < hold_still_vel;
			if (still) { if (!ok_tracking) { ok_tracking = true; t_ok_since = now_ms; } }
			else ok_tracking = false;
			bool hold_done = ok_tracking && (now_ms - t_ok_since) >= hold_ok_ms;
			bool hold_to = phase_ms >= hold_timeout_ms;
			if (hold_done || hold_to) {
				if (hold_to && !hold_done) st.hold_to = true;
				phase = (phase == PassPhase::HoldStart) ? PassPhase::Ramp : PassPhase::Done;
				t_phase_start = now_ms;
			}
			break;
		}
		case PassPhase::Settle: {
			bool good = fabsf(err_ema) < settle_err_turns && fabsf(verr_ema) < settle_vel_abs;
			if (good) { if (!ok_tracking) { ok_tracking = true; t_ok_since = now_ms; } }
			else ok_tracking = false;
			bool settled = phase_ms >= settle_min_ms && ok_tracking && (now_ms - t_ok_since) >= settle_ok_ms;
			bool settle_to = phase_ms >= settle_timeout_ms;
			if (settled || settle_to) {
				st.settle_to = settle_to && !settled;
				st.settle_ms = phase_ms;
				phase = PassPhase::Measure; t_phase_start = now_ms;
			}
			break;
		}
		case PassPhase::Measure:
			if (integrated_dist >= revs || (float)phase_ms >= meas_timeout_ms) {
				phase = PassPhase::RampDown; t_phase_start = now_ms;
			}
			break;
		default:
			break;
		}

		// Calibration feedforward of the current table at every base tick (Action 5), scaled by ff_scale.
		// C26: same phase lead as the run-time path (k * 2*pi*v * lead, capped at +-1 rad per harmonic), on the
		// reference speed v_ref (noise-free), so the tiers measure what remains with the final lead applied.
		{
			float angle_rad = actual_pos_f * (2.0f * PI);
			float compensation = 0.0f;
			if (ff_scale != 0.0f) {
				const float lead_rad_per_order = 2.0f * PI * v_ref * lead_s;
				for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
					if (tmc.cogging_harmonics[i].amplitude > 0.0f) {
						const float k = (float)tmc.cogging_harmonics[i].order;
						const float lead_rad = clip<float, float>(lead_rad_per_order * k, -1.0f, 1.0f);
						compensation += tmc.cogging_harmonics[i].amplitude * arm_sin_f32(angle_rad * k + lead_rad + tmc.cogging_harmonics[i].phase);
					}
				}
			}
			tmc.applySafeTorque(clip<float, float>(iq_cmd + ff_scale * compensation, -sysid.max_test_torque, sysid.max_test_torque));
		}

		if (phase == PassPhase::Measure) {
			if (!meas_started) {
				meas_started = true;
				prev_meas_pos_f = actual_pos_f;
			} else {
				integrated_dist += fabsf(tmc.getWrappedError(actual_pos_f, prev_meas_pos_f));
				prev_meas_pos_f = actual_pos_f;
			}
			float pos_deg = actual_pos_f * 360.0f;
			for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
				if (tmc.cogging_harmonics[i].amplitude > 0.0f) {
					float s_h, c_h;
					arm_sin_cos_f32(pos_deg * (float)tmc.cogging_harmonics[i].order, &s_h, &c_h);
					acc_u_c[i] += u_aligned * c_h;
					acc_u_s[i] += u_aligned * s_h;
					acc_a_c[i] += cur_accel_rad_hold * c_h;
					acc_a_s[i] += cur_accel_rad_hold * s_h;
					if (i == (uint8_t)main_h) {
						// Scale-fit residual: aligned command minus causal inertia torque (former calibrateScale())
						float r = u_aligned - sysid.J_phys * cur_accel_rad_hold;
						acc_r_c += r * c_h;
						acc_r_s += r * s_h;
					}
				}
			}
			t_samples++;
			if (fabsf(last_pos_err) > pass_err_max) pass_err_max = fabsf(last_pos_err);
			if (fabsf(iq_cmd) > pass_iq_max) pass_iq_max = fabsf(iq_cmd);
			if (last_dpos_zero) pass_stale_cnt++;
			// C18: real loop period vs nominal, and encoder steps > 1.5x the nominal step (late/duplicated reads)
			uint32_t now_us = micros();
			if (last_loop_us != 0) {
				// Signed difference: a time going backwards is counted apart instead of wrapping to ~4.29e9 us
				int32_t dt_i = (int32_t)(now_us - last_loop_us);
				if (dt_i < 0) {
					dt_back_cnt++;
				} else {
					float dt_us = (float)dt_i;
					float dev = dt_us - (float)enc.base_period_us;
					dt_dev_sq_sum += dev * dev;
					if (dt_us > dt_max_us) dt_max_us = dt_us;
					dt_n++;
				}
			}
			last_loop_us = now_us;
			const float nominal_step = v_target * enc.dt_decimated;
			if (nominal_step >= 2.0f * count_turns) {
				dbl_n++;
				if (last_dpos_abs > 1.5f * nominal_step) dbl_cnt++;
			}
		}
		refreshWatchdog();
		waitNextTick(next_tick);
	}
	tmc.stopCalibTimers();
	tmc.applySafeTorque(0);
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	if (t_samples > 10) {
		float t_norm = 2.0f / (float)t_samples;
		for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
			dft.u_c[i] = acc_u_c[i] * t_norm;
			dft.u_s[i] = acc_u_s[i] * t_norm;
			dft.a_c[i] = acc_a_c[i] * t_norm;
			dft.a_s[i] = acc_a_s[i] * t_norm;
		}
		dft.r_c = acc_r_c * t_norm;
		dft.r_s = acc_r_s * t_norm;
	}
	st.samples = t_samples;
	st.done = (phase == PassPhase::Done);
	if (!st.done) st.hold_to = true;
	st.max_err_deg = pass_err_max * 360.0f;
	st.max_iq = pass_iq_max;
	st.stale_pct = (t_samples > 0) ? (100.0f * (float)pass_stale_cnt / (float)t_samples) : 0.0f;
	st.dt_jit_us = (dt_n > 0) ? sqrtf(dt_dev_sq_sum / (float)dt_n) : 0.0f;
	st.dt_max_us = dt_max_us;
	st.dbl_pct = (dbl_n > 0) ? (100.0f * (float)dbl_cnt / (float)dbl_n) : 0.0f;
	st.dt_back = dt_back_cnt;
	// Refine the encoder update period with the whole pass, for the next pass hold thresholds
	estimateEncUpdate();
	st.thr_err_deg = settle_err_turns * 360.0f;
	st.thr_vel_pct = 100.0f * settle_vel_abs / std::max<float>(1e-6f, v_target);
	st.thr_tau_ms = 1000.0f * settle_tau;
	st.enc_ms = 1000.0f * ctx.enc_update_s;
	// Motor already at standstill (HoldEnd): short pause only to let the current loop release
	if (!safeDelay(50)) { *err = "Abort: Emergency stop engaged"; return false; }
	return true;
}

// ============================================================================
// Step 7/8: Speed Tiers (10/15/30/60/90 RPM): J fit, ripple, phase lead combination
// ============================================================================

bool TMC4671CoggingCalibrator::profileMultiSpeedRipple(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingTierBuffers& tierBuf, int main_h, const char** err) {
	if (main_h == -1 || !tmc.hasPower()) return true;
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	// Action 6 / R7: 90 RPM top tier with unconditional torque headroom check (skip Tier 3 if no headroom or < 36 RPM)
	float sum_amp = 0.0f;
	for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
		sum_amp += tmc.cogging_harmonics[i].amplitude;
	}
	// C16: five tiers. The 60 RPM tier is what makes tau_lead usable (speed spread), 10/15 RPM pin the offset.
	// The torque headroom cap (formerly Tier 3 only) applies to every tier: a tier above the cap is clamped to it,
	// and skipped if the clamped speed collapses onto the previous tier or falls below its own minimum.
	constexpr int NT = (int)CoggingTierBuffers::NUM_TIERS;
	const float tier_nominal[NT] = {10.0f, 15.0f, 30.0f, 60.0f, 90.0f};
	const float tier_min_rpm[NT] = {0.0f, 0.0f, 0.0f, 45.0f, 72.0f};
	float rpm_cap = 90.0f;
	const float torque_margin_budget = sysid.max_test_torque * 0.85f;
	const float static_demand = sysid.dynamic_friction + sum_amp;
	if (static_demand >= torque_margin_budget) {
		rpm_cap = 30.0f;
		broadcastLog(0, "   ! tiers > 30 RPM skipped: no torque headroom (static %.0f >= budget %.0f)", static_demand, torque_margin_budget);
	} else if (sysid.B_phys > 1e-3f) {
		float w_max_rad = (torque_margin_budget - static_demand) / sysid.B_phys;
		rpm_cap = clip<float, float>((w_max_rad * 60.0f) / (2.0f * PI), 30.0f, 90.0f);
	}
	float tier_rpms[NT];
	bool tier_skip[NT];
	for (int t = 0; t < NT; t++) {
		tier_rpms[t] = std::min<float>(tier_nominal[t], rpm_cap);
		tier_skip[t] = (tier_rpms[t] < tier_min_rpm[t]) || (t > 0 && tier_rpms[t] <= tier_rpms[t - 1] + 0.5f);
	}

	// R3: Per-harmonic frequency gate based on decimated PID/accel sample rate and real-time roll-off start
	const float f_pid_hz = enc.base_loop_hz / (float)enc.decimation_ratio;
	const float f_rolloff_start = tmc.isExtEncTorqueLoopActive() ? 600.0f : 200.0f;
	const float f_gate_hz = std::min<float>(0.2f * f_pid_hz, f_rolloff_start);

	// Action 7: standardize all tier windows on exactly 1.0 rev FWD + 1.0 rev BWD of measured angle
	const float tier_revs[NT] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
	// C26: provisional lead for the tier passes. The tiers then measure the REMAINING delay (tau - lead), and the
	// total per-tier delay is lead + remainder. S3 is used if it is plausible, else the current value (default).
	const float tier_lead_s = (lead_s3.ok && lead_s3.tau >= 0.0f && lead_s3.tau <= TMC4671::COGGING_LEAD_MAX_S && lead_s3.sigma < 0.0006f)
		? lead_s3.tau : tmc.cogging_phase_lead_time;
	const float tier_scale = std::max<float>(0.05f, tmc.cogging_scale);
	logStep(7, "Speed tiers", "(%.0f/%.0f/%.0f/%.0f/%.0f RPM, cap %.0f, scale %.3f, lead %.2f ms)",
		tier_rpms[0], tier_rpms[1], tier_rpms[2], tier_rpms[3], tier_rpms[4], rpm_cap, tmc.cogging_scale, tier_lead_s * 1000.0f);
	for (int t = 0; t < NT; t++) {
		if (tier_skip[t]) broadcastLog(0, "   ! T%d %.0f RPM skipped (torque headroom cap %.1f RPM)", t + 1, tier_nominal[t], rpm_cap);
	}

	float reg_num[COGGING_HARMONICS_COUNT] = {0.0f};
	float reg_den[COGGING_HARMONICS_COUNT] = {0.0f};
	float reg_yy[COGGING_HARMONICS_COUNT] = {0.0f};   // C25: sum of squared amplitude deviations (fit residual)
	uint8_t reg_cnt[COGGING_HARMONICS_COUNT] = {0};   // C25: number of valid tiers per harmonic
	int tau_lead_cnt = 0;

	// R1: Heap-allocated per-tier, per-direction DFTs of u and alpha
	auto& U_c = tierBuf.U_c;
	auto& U_s = tierBuf.U_s;
	auto& A_c = tierBuf.A_c;
	auto& A_s = tierBuf.A_s;
	bool tier_dir_ok[NT][2] = {};
	// C10/C12/C12b: per-pass stabilization and tracking statistics
	// C16: 5x2 pass stats on the heap (R1: keep the calibration stack frame small)
	CoggingPassStats (*pass_st)[2] = (CoggingPassStats (*)[2])pvPortMalloc(sizeof(CoggingPassStats) * NT * 2);
	if (!pass_st) { *err = "Abort: Memory fail (pass stats)"; return false; }
	for (int t = 0; t < NT; t++) { pass_st[t][0] = CoggingPassStats(); pass_st[t][1] = CoggingPassStats(); }
	memset(&tierBuf, 0, sizeof(CoggingTierBuffers));

	// C12/C13: stabilized passes, shared helper (runStabilizedPass), state carried from pass to pass
	CoggingPassContext pctx;
	initPassContext(enc, sysid, main_h, pctx);
	CoggingPassDft* pdft = (CoggingPassDft*)pvPortMalloc(sizeof(CoggingPassDft));
	if (!pdft) { vPortFree(pass_st); *err = "Abort: Memory fail (pass DFT)"; return false; }

	for (int t = 0; t < NT && !isEstopActive() && tmc.hasPower(); t++) {
		if (tier_skip[t]) continue;
		const float cur_tier_vel = tier_rpms[t] / 60.0f;
		for (int d = 0; d < 2 && !isEstopActive() && tmc.hasPower(); d++) {
			const float signed_vel = (d == 0) ? cur_tier_vel : -cur_tier_vel;
			// C26: tiers run with the final scale and the provisional lead (S3 if valid, else the current value)
			if (!runStabilizedPass(enc, sysid, pctx, signed_vel, tier_revs[t], tmc.cogging_scale, tier_lead_s, main_h, *pdft, pass_st[t][d], err)) {
				vPortFree(pdft);
				vPortFree(pass_st);
				return false;
			}
			if (pass_st[t][d].samples > 10) {
				for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
					if (tmc.cogging_harmonics[i].amplitude > 0.0f) {
						U_c[t][d][i] = pdft->u_c[i];
						U_s[t][d][i] = pdft->u_s[i];
						A_c[t][d][i] = pdft->a_c[i];
						A_s[t][d][i] = pdft->a_s[i];
					}
				}
				tier_dir_ok[t][d] = true;
			}
		}
	}
	vPortFree(pdft);
	if (isEstopActive()) { vPortFree(pass_st); *err = "Abort: Emergency stop engaged"; return false; }

	// C10/C27: per-pass tracking quality, one compact line per pass (tracking + loop timing). Settle thresholds
	// are only printed when they differ from the reference (0.100 deg / 5 % / 100 ms / 0.25 ms).
	broadcastLog(0, "-- 7.1 Passes  (settle, max error, max Iq, loop jitter, max loop period)");
	for (int t = 0; t < NT; t++) {
		for (int d = 0; d < 2; d++) {
			if (!tier_dir_ok[t][d]) continue;
			const CoggingPassStats& ps = pass_st[t][d];
			broadcastLog(0, "   T%d %2.0f RPM %s  settle %4lu ms%s%s  err %.3f deg  Iq %3.0f  jit %3.0f us  max %4.0f us%s",
				t + 1, tier_rpms[t], d == 0 ? "FWD" : "BWD", (unsigned long)ps.settle_ms,
				ps.settle_to ? " TIMEOUT" : "", ps.hold_to ? " HOLD-TO" : "",
				ps.max_err_deg, ps.max_iq, ps.dt_jit_us, ps.dt_max_us, ps.dt_back ? "  BACK!" : "");
			const bool thr_ref = fabsf(ps.thr_err_deg - 0.1f) < 0.0005f && fabsf(ps.thr_vel_pct - 5.0f) < 0.5f &&
				fabsf(ps.thr_tau_ms - 100.0f) < 0.5f && fabsf(ps.enc_ms - 0.25f) < 0.005f;
			if (!thr_ref) {
				broadcastLog(0, "      thr err<%.3f deg  dV<%.0f%%  ema %.0f ms  enc %.2f ms",
					ps.thr_err_deg, ps.thr_vel_pct, ps.thr_tau_ms, ps.enc_ms);
			}
			if (ps.dt_max_us > summary.worst_dt_max_us) summary.worst_dt_max_us = ps.dt_max_us;
		}
	}
	vPortFree(pass_st);

	// C1 + C1b + C1c: Outlier test BEFORE the J_hat fit, per (tier, direction), using sysid.J_phys.
	// Criterion on the residual vector |U - J_phys*A| of the main harmonic, which catches both amplification
	// and cancellation. Per-direction rejection keeps the healthy direction of a tier for the fit.
	// C1c: the limit grows with the speed factor S(w) = w / (w + w_c) used by the real-time ripple model:
	// limit = A0 * (0.5 + S). A real speed-dependent residual (3rd run: symmetric FWD/BWD growth, 1.03 / 1.24 /
	// 1.76 x A0 at 12 / 30 / 90 RPM) is no longer rejected as an outlier, while a start-up transient or a
	// one-direction artifact (2nd run: Tier 3 BWD ~45 for A0 = 14.4) still is.
	bool tier_used[NT][2] = {};
	broadcastLog(0, "-- 7.2 Inertia fit on the tiers");
	{
		const float base_a = tmc.cogging_harmonics[main_h].amplitude;
		for (int t = 0; t < NT; t++) {
			if (!tier_dir_ok[t][0] || !tier_dir_ok[t][1]) continue;
			const float v_t = tier_rpms[t] / 60.0f;
			const float s_t = v_t / (v_t + TMC4671::COGGING_RIPPLE_CORNER_VEL);
			const float res_limit = base_a * (0.5f + s_t);
			for (int d = 0; d < 2; d++) {
				float re_res = U_c[t][d][main_h] - sysid.J_phys * A_c[t][d][main_h];
				float im_res = U_s[t][d][main_h] - sysid.J_phys * A_s[t][d][main_h];
				float res_mag = sqrtf(re_res * re_res + im_res * im_res);
				if (res_mag > res_limit) {
					broadcastLog(0, "   ! T%d %.0f RPM %s excluded (H%u |U-J*A| %.1f > %.1f)",
						t + 1, tier_rpms[t], d == 0 ? "FWD" : "BWD", tmc.cogging_harmonics[main_h].order, res_mag, res_limit);
				} else {
					tier_used[t][d] = true;
				}
			}
		}
	}

	// R2 + R4: Unbiased real self-consistent J_hat by mean-removing U and A across valid tiers per (d, k).
	// Subtracting the mean eliminates the unknown speed-invariant residual R_{d,k} = T_cog - T_comp + friction.
	float num_j = 0.0f, den_a2 = 0.0f, sum_u2 = 0.0f;
	int fit_pts = 0, fit_groups = 0; // C2: complex points and (d, k) groups, for the degrees of freedom
	for (int d = 0; d < 2; d++) {
		for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
			if (tmc.cogging_harmonics[i].amplitude <= 0.0f) continue;
			float mean_uc = 0.0f, mean_us = 0.0f, mean_ac = 0.0f, mean_as = 0.0f;
			int valid_t = 0;
			for (int t = 0; t < NT; t++) {
				if (!tier_used[t][d]) continue;
				float cur_tier_vel = tier_rpms[t] / 60.0f;
				if ((float)tmc.cogging_harmonics[i].order * cur_tier_vel > f_gate_hz) continue;
				mean_uc += U_c[t][d][i];
				mean_us += U_s[t][d][i];
				mean_ac += A_c[t][d][i];
				mean_as += A_s[t][d][i];
				valid_t++;
			}
			if (valid_t < 2) continue;
			fit_pts += valid_t;
			fit_groups++;
			float inv_n = 1.0f / (float)valid_t;
			mean_uc *= inv_n; mean_us *= inv_n;
			mean_ac *= inv_n; mean_as *= inv_n;

			for (int t = 0; t < NT; t++) {
				if (!tier_used[t][d]) continue;
				float cur_tier_vel = tier_rpms[t] / 60.0f;
				if ((float)tmc.cogging_harmonics[i].order * cur_tier_vel > f_gate_hz) continue;
				float up_c = U_c[t][d][i] - mean_uc;
				float up_s = U_s[t][d][i] - mean_us;
				float ap_c = A_c[t][d][i] - mean_ac;
				float ap_s = A_s[t][d][i] - mean_as;
				float a2 = ap_c * ap_c + ap_s * ap_s;
				if (a2 > 1e-4f) {
					num_j += (up_c * ap_c + up_s * ap_s);
					den_a2 += a2;
					sum_u2 += (up_c * up_c + up_s * up_s);
				}
			}
		}
	}

	float J_eff = sysid.J_phys;
	bool j_fit_accepted = false;
	if (den_a2 > 1.0f) {
		float j_fit = num_j / den_a2;
		float j_ratio = j_fit / std::max<float>(1e-4f, sysid.J_phys);
		summary.j_ratio = j_ratio;
		// C2: significance of the slope from the existing sums. LS residual: res = sum|U'|^2 - num^2/den.
		// Real degrees of freedom: 2 per complex point, minus 2 per centered (d, k) group, minus 1 for J.
		float res_fit = std::max<float>(0.0f, sum_u2 - (num_j * num_j) / den_a2);
		int dof = 2 * fit_pts - 2 * fit_groups - 1;
		float sigma_j = (dof > 0) ? sqrtf(res_fit / ((float)dof * den_a2)) : 1e30f;
		float j_snr = fabsf(j_fit) / std::max<float>(1e-9f, sigma_j);
		if (j_snr < 3.0f) {
			broadcastLog(0, "   J fit rejected (low SNR %.1f < 3, J_fit %.1f, ratio %.2f, dof %d) -> SysID J kept",
				j_snr, j_fit * 100.0f, j_ratio, dof);
		} else if (j_fit > sysid.J_phys * 0.3f && j_fit < sysid.J_phys * 1.5f) {
			J_eff = j_fit;
			j_fit_accepted = true;
			// Compute normalized fit residual sum |U' - J_eff * A'|^2 / sum |U'|^2 and 1-D latency scan (R4)
			float best_res = 1e30f;
			float best_delta_s = 0.0f;
			float zero_delta_res = 0.0f;
			for (int step = 0; step <= 20; step++) {
				float delta_s = (float)step * 0.000025f; // 0..500 us in 25 us steps
				float res_sum = 0.0f;
				for (int d = 0; d < 2; d++) {
					float dir_sign = (d == 0) ? 1.0f : -1.0f;
					for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
						if (tmc.cogging_harmonics[i].amplitude <= 0.0f) continue;
						float mean_uc = 0.0f, mean_us = 0.0f, mean_ac = 0.0f, mean_as = 0.0f;
						int valid_t = 0;
						for (int t = 0; t < NT; t++) {
							if (!tier_used[t][d]) continue;
							float cur_tier_vel = tier_rpms[t] / 60.0f;
							if ((float)tmc.cogging_harmonics[i].order * cur_tier_vel > f_gate_hz) continue;
							mean_uc += U_c[t][d][i]; mean_us += U_s[t][d][i];
							mean_ac += A_c[t][d][i]; mean_as += A_s[t][d][i];
							valid_t++;
						}
						if (valid_t < 2) continue;
						float inv_n = 1.0f / (float)valid_t;
						mean_uc *= inv_n; mean_us *= inv_n;
						mean_ac *= inv_n; mean_as *= inv_n;
						for (int t = 0; t < NT; t++) {
							if (!tier_used[t][d]) continue;
							float cur_tier_vel = tier_rpms[t] / 60.0f;
							if ((float)tmc.cogging_harmonics[i].order * cur_tier_vel > f_gate_hz) continue;
							float up_c = U_c[t][d][i] - mean_uc;
							float up_s = U_s[t][d][i] - mean_us;
							float ap_c = A_c[t][d][i] - mean_ac;
							float ap_s = A_s[t][d][i] - mean_as;
							float phi = -dir_sign * 2.0f * PI * (float)tmc.cogging_harmonics[i].order * cur_tier_vel * delta_s;
							float c_p = cosf(phi), s_p = sinf(phi);
							float ra_c = ap_c * c_p - ap_s * s_p;
							float ra_s = ap_c * s_p + ap_s * c_p;
							float ec = up_c - J_eff * ra_c;
							float es = up_s - J_eff * ra_s;
							res_sum += ec * ec + es * es;
						}
					}
				}
				if (step == 0) zero_delta_res = res_sum;
				if (res_sum < best_res) {
					best_res = res_sum;
					best_delta_s = delta_s;
				}
			}
			float norm_res = (sum_u2 > 1e-4f) ? (zero_delta_res / sum_u2) : 0.0f;
			// R2: Do NOT overwrite sysid.J_phys; use J_eff only for tier reconstruction and phase-lead extraction
			broadcastLog(0, "   J fit accepted: J_eff %.1f (SysID %.1f, ratio %.2f, res %.2f, lat %.0f us)",
				J_eff * 100.0f, sysid.J_phys * 100.0f, j_ratio, norm_res, best_delta_s * 1e6f);
		} else {
			broadcastLog(0, "   J fit rejected (out of range: J_fit %.1f vs SysID %.1f, ratio %.2f) -> SysID J kept",
				j_fit * 100.0f, sysid.J_phys * 100.0f, j_ratio);
		}
	} else {
		broadcastLog(0, "   J fit rejected (low excitation, den_a2 %.2f) -> SysID J kept", den_a2);
	}
	(void)j_fit_accepted;

	// C26: per-tier total delay of the main harmonic (tau_t, sigma_t) for the Step 7.4 combination
	float tier_tau[NT] = {};
	float tier_tau_sig[NT] = {};
	bool tier_tau_have[NT] = {};
	bool tier_coherent[NT] = {};
	// C29: |A| / w^2 per tier (main harmonic, FWD/BWD mean) and amplitude reconstructed without J*A
	float tier_a_w2[NT] = {};
	float tier_amp_j0[NT] = {};
	float tier_amp_main[NT] = {};

	// Reconstruct the cogging seen at each tier using real J_eff (R4: no J_im).
	// C26: the tiers ran with the APPLIED feedforward s*A*sin(k*theta + lead_k + phi) (final scale, provisional
	// lead), so the needed feedforward is applied + residual. Its phase directly contains the total delay
	// (lead + remaining), and its amplitude divided by the scale is comparable with the table amplitude A0.
	broadcastLog(0, "-- 7.3 Main harmonic H%u per tier  (amplitude, phase, FWD-BWD delay)", tmc.cogging_harmonics[main_h].order);
	const float v0_calib = enc.calib_rpm / 60.0f;
	const float s0_calib = v0_calib / (v0_calib + TMC4671::COGGING_RIPPLE_CORNER_VEL);
	for (int t = 0; t < NT; t++) {
		if (!tier_dir_ok[t][0] || !tier_dir_ok[t][1]) continue;
		float cur_tier_rpm = tier_rpms[t];
		float cur_tier_vel = cur_tier_rpm / 60.0f;
		float tier_amps_dir[2][COGGING_HARMONICS_COUNT];
		float tier_phase_main[2] = {0.0f, 0.0f};
		float main_u_mag[2] = {0.0f, 0.0f};
		float main_ja_mag[2] = {0.0f, 0.0f};
		float main_res_mag[2] = {0.0f, 0.0f};
		memset(tier_amps_dir, 0, sizeof(tier_amps_dir));

		for (int d = 0; d < 2; d++) {
			const float v_signed = (d == 0) ? cur_tier_vel : -cur_tier_vel;
			const float lead_rad_per_order = 2.0f * PI * v_signed * tier_lead_s;
			for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
				float base_a = tmc.cogging_harmonics[i].amplitude;
				if (base_a <= 0.0f) continue;
				const float k = (float)tmc.cogging_harmonics[i].order;
				const float ff_p = tmc.cogging_harmonics[i].phase + clip<float, float>(lead_rad_per_order * k, -1.0f, 1.0f);
				const float ff_a = tmc.cogging_scale * base_a;
				float re_res = U_c[t][d][i] - J_eff * A_c[t][d][i];
				float im_res = U_s[t][d][i] - J_eff * A_s[t][d][i];
				float re_tot = (ff_a * sinf(ff_p)) + re_res;
				float im_tot = (ff_a * cosf(ff_p)) + im_res;
				// In table units (divided by the scale), directly comparable with A0 and with speed_delta,
				// which the run-time path also multiplies by cogging_scale.
				tier_amps_dir[d][i] = sqrtf(re_tot * re_tot + im_tot * im_tot) / tier_scale;
				if (i == (uint8_t)main_h) {
					// C29: same reconstruction without the inertia term (J = 0)
					const float re0 = (ff_a * sinf(ff_p)) + U_c[t][d][i];
					const float im0 = (ff_a * cosf(ff_p)) + U_s[t][d][i];
					tier_amp_j0[t] += 0.5f * sqrtf(re0 * re0 + im0 * im0) / tier_scale;
					tier_a_w2[t] += 0.5f * sqrtf(A_c[t][d][i] * A_c[t][d][i] + A_s[t][d][i] * A_s[t][d][i]);
					tier_phase_main[d] = atan2f(re_tot, im_tot);
					main_u_mag[d] = sqrtf(U_c[t][d][i] * U_c[t][d][i] + U_s[t][d][i] * U_s[t][d][i]);
					main_ja_mag[d] = fabsf(J_eff) * sqrtf(A_c[t][d][i] * A_c[t][d][i] + A_s[t][d][i] * A_s[t][d][i]);
					main_res_mag[d] = sqrtf(re_res * re_res + im_res * im_res);
				}
			}
		}

		float s_val = cur_tier_vel / (cur_tier_vel + TMC4671::COGGING_RIPPLE_CORNER_VEL);
		float ds = s_val - s0_calib;
		const float a0_main = tmc.cogging_harmonics[main_h].amplitude;
		float main_amp_tier = 0.5f * (tier_amps_dir[0][main_h] + tier_amps_dir[1][main_h]);
		tier_amp_main[t] = main_amp_tier;
		{
			const float w_rad = 2.0f * PI * cur_tier_vel;
			tier_a_w2[t] = (w_rad > 1e-3f) ? tier_a_w2[t] / (w_rad * w_rad) : 0.0f;
		}
		// C1c: amplitude sanity bound grows with S(w): A0 * (1.3 + S)
		bool tier_outlier = !(tier_used[t][0] && tier_used[t][1]) || (main_amp_tier > a0_main * (1.3f + s_val));
		// C26: FWD/BWD coherence of the main harmonic. A real speed effect is symmetric; a timing artifact is not
		// (run #8: 60 RPM 17.3 / 13.7 for A0 = 14.1). Incoherent tiers feed neither the ripple fit nor the lead.
		const float asym_main = fabsf(tier_amps_dir[0][main_h] - tier_amps_dir[1][main_h]);
		const bool coherent = asym_main <= std::max<float>(2.0f, 0.15f * a0_main);
		tier_coherent[t] = coherent && !tier_outlier;
		if (tier_coherent[t]) {
			for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
				const float a0 = tmc.cogging_harmonics[i].amplitude;
				// C30: speed_delta only for cogging orders (multiples of the main cogging order, e.g. 36/72/108),
				// never for electrical / eccentricity orders (run #10: H4 got delta -4.3 and catches reappeared),
				// and only from tiers where k*f >= 3 Hz (below, the amplitude reflects tracking, not torque).
				const uint16_t ord = tmc.cogging_harmonics[i].order;
				const uint16_t main_ord = tmc.cogging_harmonics[main_h].order;
				const bool cogging_order = (main_ord > 0) && (ord % main_ord == 0);
				const float f_h = (float)ord * cur_tier_vel;
				if (a0 > 0.0f && cogging_order && f_h >= 3.0f && f_h <= f_gate_hz) {
					// Per-harmonic coherence as well, so a noisy small harmonic does not enter its own fit
					if (fabsf(tier_amps_dir[0][i] - tier_amps_dir[1][i]) > std::max<float>(1.5f, 0.25f * a0)) continue;
					float amp_tier = 0.5f * (tier_amps_dir[0][i] + tier_amps_dir[1][i]);
					float dy = amp_tier - a0;
					reg_num[i] += ds * dy;
					reg_den[i] += ds * ds;
					reg_yy[i] += dy * dy;
					reg_cnt[i]++;
				}
			}
		}

		// C11/C26: a delay D gives phase +k*w*D in FWD and -k*w*D in BWD: tau = (ph_FWD - ph_BWD) / (2*w_k).
		// sigma_t: phase noise from the FWD/BWD amplitude asymmetry, floored at 0.05 rad (covers a small
		// speed-independent FWD/BWD offset), divided by 2*w_k.
		float dphi_fb = tier_phase_main[0] - tier_phase_main[1];
		while (dphi_fb > PI) dphi_fb -= 2.0f * PI;
		while (dphi_fb < -PI) dphi_fb += 2.0f * PI;
		const float w_k_rad = 2.0f * PI * (float)tmc.cogging_harmonics[main_h].order * cur_tier_vel;
		if (w_k_rad > 1.0f) {
			tier_tau[t] = 0.5f * dphi_fb / w_k_rad;
			const float sphi = std::max<float>(0.05f, asym_main / std::max<float>(1e-3f, main_amp_tier));
			tier_tau_sig[t] = 0.5f * sphi / w_k_rad;
			tier_tau_have[t] = tier_coherent[t] && ((float)tmc.cogging_harmonics[main_h].order * cur_tier_vel <= f_gate_hz);
		}

		const char* tag = tier_outlier ? "  IGNORED" : (!coherent ? "  INCOHERENT" : "");
		broadcastLog(0, "   T%d %2.0f RPM  A %.1f (F %.1f  B %.1f)  ph F %+.2f  B %+.2f  delay %+.2f ms%s",
			t + 1, cur_tier_rpm, main_amp_tier, tier_amps_dir[0][main_h], tier_amps_dir[1][main_h],
			tier_phase_main[0], tier_phase_main[1], tier_tau[t] * 1000.0f, tag);
		for (int d = 0; d < 2; d++) {
			broadcastLog(0, "      %s  |U| %.1f  |JA| %.1f  |U-JA| %.1f%s",
				d == 0 ? "FWD" : "BWD", main_u_mag[d], main_ja_mag[d], main_res_mag[d], tier_used[t][d] ? "" : "  EXCL");
		}
		// C29: amplitude with J = 0 vs with J_SysID, and |A|/w^2 (constant if the "acceleration" is an angle-fixed
		// position error x0: A = k^2 * w^2 * x0, which no real torque explains)
		broadcastLog(0, "      A(J=0) %.1f  A(J) %.1f  |A|/w2 %.2e", tier_amp_j0[t], main_amp_tier, tier_a_w2[t]);
	}

	// C29: angle-fixed position error test on the main harmonic. Over the coherent-or-not tiers with a usable
	// acceleration (>= 30 RPM, |JA| meaningful), if |A|/w^2 is constant (spread < 25 %) AND the self-consistent J
	// fit is far below SysID (ratio < 0.3), the measured acceleration is not caused by torque: it is a fixed
	// position ripple (encoder error / rotor-encoder twist) seen through the second difference. Subtracting J*A
	// then fabricates a speed-dependent amplitude, so the ripple delta must not be trusted (gate below).
	{
		float mn = 1e30f, mx = 0.0f; int n = 0;
		for (int t = 0; t < NT; t++) {
			if (!tier_dir_ok[t][0] || !tier_dir_ok[t][1] || tier_rpms[t] < 29.0f || tier_rpms[t] > 61.0f) continue;
			if (tier_a_w2[t] <= 0.0f) continue;
			mn = std::min<float>(mn, tier_a_w2[t]); mx = std::max<float>(mx, tier_a_w2[t]); n++;
		}
		if (n >= 2) {
			const float mid = 0.5f * (mn + mx);
			summary.ja_w2_spread_pct = (mid > 0.0f) ? 100.0f * (mx - mn) / mid : 0.0f;
			summary.j_bias_suspected = summary.ja_w2_spread_pct < 25.0f && summary.j_ratio > 0.0f && summary.j_ratio < 0.3f;
			broadcastLog(0, "   J*A check: |A|/w2 spread %.0f%% (30-60 RPM), J_fit/J_SysID %.2f%s",
				summary.ja_w2_spread_pct, summary.j_ratio,
				summary.j_bias_suspected ? " -> angle-fixed position error suspected" : "");
		}
	}
	{
		uint8_t n_tot = 0, n_used = 0;
		for (int t = 0; t < NT; t++) {
			if (!tier_skip[t]) n_tot++;
			if (tier_coherent[t]) n_used++;
		}
		summary.tiers_total = n_tot;
		summary.tiers_used = n_used;
	}

	// C25/C26: gated application of speed_delta. Per harmonic, least-squares line through the origin
	//   A_tier - A0 = delta * (S(w) - S0)   (1 parameter, n - 1 DOF)
	// over the FWD/BWD-coherent tiers only (C26), applied if >= 3 tiers, |delta| > 3 * sigma_delta and
	// |delta| >= max(2 Iq, 15% A0). Every evaluated harmonic is logged (C26: run #8 applied 2 unnamed ones).
	// Re-base (R6): A0' = A0 - delta * S0 so that real-time A0' + delta * S(w) = A0 + delta * (S(w) - S0).
	broadcastLog(0, "-- 7.4 Ripple (speed-dependent amplitude, coherent tiers only)");
	{
		uint8_t applied_cnt = 0, eval_cnt = 0;
		for (uint8_t i = 0; i < COGGING_HARMONICS_COUNT; i++) {
			tmc.cogging_harmonics[i].speed_delta = 0;
			const float a0 = tmc.cogging_harmonics[i].amplitude;
			if (a0 <= 0.0f || reg_cnt[i] < 3 || reg_den[i] < 1e-4f) continue;
			const float delta = reg_num[i] / reg_den[i];
			const float ss_res = std::max<float>(0.0f, reg_yy[i] - reg_num[i] * delta);
			const float sigma_delta = sqrtf(ss_res / (float)(reg_cnt[i] - 1)) / sqrtf(reg_den[i]);
			bool significant = fabsf(delta) > 3.0f * sigma_delta && fabsf(delta) >= std::max<float>(2.0f, 0.15f * a0);
			const float delta_c = clip<float, float>(delta, -a0 * 0.3f, a0 * 0.5f);
			eval_cnt++;
			// C29: with an angle-fixed position error the amplitude growth is an artifact of J*A: do not apply
			if (significant && summary.j_bias_suspected) {
				broadcastLog(0, "   H%-3u delta %+5.1f +-%4.1f Iq  blocked (J*A bias suspected)",
					tmc.cogging_harmonics[i].order, delta, sigma_delta);
				significant = false;
				continue;
			}
			// Log the main harmonic always, the others only when applied (keeps the console short)
			if (i == (uint8_t)main_h || significant) {
				broadcastLog(0, "   H%-3u A0 %5.1f  delta %+5.1f +-%4.1f Iq  (%u tiers)  %s",
					tmc.cogging_harmonics[i].order, a0, delta, sigma_delta, (unsigned)reg_cnt[i],
					significant ? "APPLIED" : "not significant");
			}
			if (!significant) continue;
			tmc.cogging_harmonics[i].speed_delta = (int16_t)roundf(delta_c);
			tmc.cogging_harmonics[i].amplitude = std::max<float>(0.0f, a0 - delta_c * s0_calib);
			applied_cnt++;
		}
		summary.ripple_applied = applied_cnt;
		logResult("Ripple: %u of %u harmonic(s) applied", (unsigned)applied_cnt, (unsigned)eval_cnt);
	}

	// C26: phase lead, inverse-variance weighted mean of independent delay estimates of the same quantity:
	//   - S3 (Step 6, quadrature residual at 30 RPM, no lead applied): tau_S3 +- sigma_S3
	//   - each coherent tier: tau_t = (ph_F - ph_B) / (2 w_k) +- sigma_t (total delay, lead already included)
	// Model through the origin (a delay gives no phase at zero speed). Up to 2 outliers are removed one by one
	// (|tau_i - mean_without_i| > 3 * combined sigma). sigma of the mean is inflated by the Birge ratio if the
	// estimates scatter more than their sigmas. Accepted if >= 2 sources, 0-2.5 ms (C28), sigma < 0.25 ms and < 30%.
	// Replays: run #8 1.23 +-0.16 ms (60 RPM dropped), run #6 1.04 +-0.14 ms, run #7 rejected (sigma 0.31 ms).
	broadcastLog(0, "-- 7.5 Phase lead (S3 + coherent tiers, weighted)");
	{
		constexpr int NSRC = NT + 1;
		float src_tau[NSRC], src_sig[NSRC];
		bool src_use[NSRC];
		char src_name[NSRC][8];
		int ns = 0;
		if (lead_s3.ok) {
			// C30: S3 scatters far more between runs (1.16 / 1.84 / 0.43 ms on runs #8-#10) than its in-run sigma
			// says, while the tiers stay at 1.2-1.4 ms. Floor its sigma at 0.6 ms (observed run-to-run scatter) so
			// it only weighs in when the tiers are missing.
			src_tau[ns] = lead_s3.tau; src_sig[ns] = std::max<float>(lead_s3.sigma, 0.0006f); src_use[ns] = true;
			snprintf(src_name[ns], sizeof(src_name[ns]), "S3");
			ns++;
		}
		for (int t = 0; t < NT; t++) {
			if (!tier_tau_have[t]) continue;
			src_tau[ns] = tier_tau[t]; src_sig[ns] = std::max<float>(1e-6f, tier_tau_sig[t]); src_use[ns] = true;
			snprintf(src_name[ns], sizeof(src_name[ns]), "T%.0f", tier_rpms[t]);
			ns++;
		}
		struct WMean { float m, sig, chi2; int n; };
		auto wmean = [&](int skip) -> WMean {
			WMean r = {0.0f, 1e30f, 0.0f, 0};
			float sw = 0.0f, swx = 0.0f;
			for (int i = 0; i < ns; i++) {
				if (!src_use[i] || i == skip) continue;
				const float w = 1.0f / (src_sig[i] * src_sig[i]);
				sw += w; swx += w * src_tau[i]; r.n++;
			}
			if (r.n == 0 || sw <= 0.0f) return r;
			r.m = swx / sw;
			r.sig = 1.0f / sqrtf(sw);
			for (int i = 0; i < ns; i++) {
				if (!src_use[i] || i == skip) continue;
				const float e = (src_tau[i] - r.m) / src_sig[i];
				r.chi2 += e * e;
			}
			return r;
		};
		for (int iter = 0; iter < 2; iter++) {
			int n_act = 0;
			for (int i = 0; i < ns; i++) if (src_use[i]) n_act++;
			if (n_act <= 2) break;
			int worst = -1; float worst_z = 0.0f;
			for (int i = 0; i < ns; i++) {
				if (!src_use[i]) continue;
				WMean o = wmean(i);
				const float z = fabsf(src_tau[i] - o.m) / sqrtf(src_sig[i] * src_sig[i] + o.sig * o.sig);
				if (z > worst_z) { worst_z = z; worst = i; }
			}
			if (worst < 0 || worst_z <= 3.0f) break;
			src_use[worst] = false;
		}
		for (int i = 0; i < ns; i++) {
			broadcastLog(0, "   %-4s %+.2f +-%.2f ms%s", src_name[i], src_tau[i] * 1000.0f, src_sig[i] * 1000.0f,
				src_use[i] ? "" : "  DROPPED (> 3 sigma)");
		}
		WMean fin = wmean(-1);
		const float birge = (fin.n > 1) ? sqrtf(fin.chi2 / (float)(fin.n - 1)) : 1.0f;
		const float sig_fin = fin.sig * std::max<float>(1.0f, birge);
		const char* reject = nullptr;
		if (fin.n < 2) reject = "< 2 sources";
		else if (fin.m < 0.0f || fin.m > TMC4671::COGGING_LEAD_MAX_S) reject = "out of 0-2.5 ms";
		else if (sig_fin >= 0.00025f) reject = "sigma >= 0.25 ms";
		else if (sig_fin >= 0.3f * fin.m) reject = "sigma >= 30%";
		tau_lead_cnt = fin.n;
		if (!reject) {
			tmc.cogging_phase_lead_time = fin.m;
			summary.lead_src = "measured";
			logResult("Phase lead = %.2f ms +-%.2f ms  (%d sources)", fin.m * 1000.0f, sig_fin * 1000.0f, fin.n);
		} else {
			tmc.cogging_phase_lead_time = TMC4671::COGGING_LEAD_DEFAULT_S;
			summary.lead_src = "default";
			logResult("Phase lead rejected (%s: %.2f +-%.2f ms, %d sources) -> default %.2f ms",
				reject, fin.m * 1000.0f, sig_fin * 1000.0f, fin.n, tmc.cogging_phase_lead_time * 1000.0f);
		}
		summary.lead_ms = tmc.cogging_phase_lead_time * 1000.0f;
		summary.lead_sigma_ms = reject ? 0.0f : sig_fin * 1000.0f;
	}
	(void)tau_lead_cnt;
	return true;
}

// ============================================================================
// Step 5/8: Cogging Scale (2-Point Linear Fit at 12 RPM, 1 rev FWD + BWD, Action 8)
// ============================================================================

bool TMC4671CoggingCalibrator::calibrateScale(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err) {
	if (main_h == -1 || !tmc.hasPower()) return true;
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	float scale_rpm = std::max<float>(enc.calib_rpm, 12.0f);
	float scale_vel_mag = scale_rpm / 60.0f;

	logStep(5, "Cogging scale fit", "(H%u, A=%.1f, %.0f RPM, scale 0 and 1)",
		tmc.cogging_harmonics[main_h].order, tmc.cogging_harmonics[main_h].amplitude, scale_rpm);

	// Residual is linear in scale: R(s) = R(0) + s * (R(1) - R(0)) => s_opt = -R(0) / (R(1) - R(0)).
	// Measure at scale = 0.0 and scale = 1.0 over 1.0 rev FWD + 1.0 rev BWD with 2/N normalization.
	// C13: every pass uses the stabilized sequence of the Step 4.2 tiers (runStabilizedPass): no velocity step
	// at start, settle criterion instead of a fixed 600 ms warm-up, controlled stop instead of a 150 ms coast.
	// The residual itself is unchanged: aligned command minus J*alpha, projected on the main harmonic.
	// Free placement: the scale is not pulled back toward 1.0 (only the former [0, 1.5] sanity bound remains).
	const float test_scales[2] = {0.0f, 1.0f};
	float res_at_scale[2] = {0.0f, 0.0f};
	bool scale_ok[2] = {false, false};
	const float sin_p = sinf(tmc.cogging_harmonics[main_h].phase);
	const float cos_p = cosf(tmc.cogging_harmonics[main_h].phase);

	CoggingPassContext pctx;
	initPassContext(enc, sysid, main_h, pctx);
	CoggingPassDft* pdft = (CoggingPassDft*)pvPortMalloc(sizeof(CoggingPassDft));
	if (!pdft) { *err = "Abort: Memory fail (pass DFT)"; return false; }

	for (int s_idx = 0; s_idx < 2 && !isEstopActive() && tmc.hasPower(); s_idx++) {
		tmc.cogging_scale = test_scales[s_idx];
		float dot_dir[2] = {0.0f, 0.0f};
		bool ok_dir[2] = {false, false};
		CoggingPassStats st_dir[2];

		for (int d = 0; d < 2 && !isEstopActive() && tmc.hasPower(); d++) {
			const float signed_vel = (d == 0) ? scale_vel_mag : -scale_vel_mag;
			if (!runStabilizedPass(enc, sysid, pctx, signed_vel, 1.0f, test_scales[s_idx], 0.0f, main_h, *pdft, st_dir[d], err)) {
				vPortFree(pdft);
				return false;
			}
			if (st_dir[d].samples > 10) {
				// Projection of the residual on the table phase of the main harmonic (2/N, Action 8)
				dot_dir[d] = pdft->r_c * sin_p + pdft->r_s * cos_p;
				ok_dir[d] = true;
			}
		}

		int n_ok = (ok_dir[0] ? 1 : 0) + (ok_dir[1] ? 1 : 0);
		if (n_ok > 0) {
			res_at_scale[s_idx] = ((ok_dir[0] ? dot_dir[0] : 0.0f) + (ok_dir[1] ? dot_dir[1] : 0.0f)) / (float)n_ok;
			scale_ok[s_idx] = true;
			broadcastLog(0, "   scale %.2f : residual %+.2f Iq  (FWD %+.2f  BWD %+.2f)",
				test_scales[s_idx], res_at_scale[s_idx], dot_dir[0], dot_dir[1]);
			for (int d = 0; d < 2; d++) {
				broadcastLog(0, "      %s  settle %4lu ms%s%s  err %.3f deg  Iq %3.0f  stale %.1f%%",
					d == 0 ? "FWD" : "BWD", (unsigned long)st_dir[d].settle_ms,
					st_dir[d].settle_to ? " TIMEOUT" : "", st_dir[d].hold_to ? " HOLD-TO" : "",
					st_dir[d].max_err_deg, st_dir[d].max_iq, st_dir[d].stale_pct);
			}
		}
	}
	vPortFree(pdft);
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	float optimalScaleFound = 1.0f;
	float estimatedResidual = 0.0f;
	if (scale_ok[0] && scale_ok[1]) {
		float slope = res_at_scale[1] - res_at_scale[0];
		if (fabsf(slope) > 1.0f) {
			optimalScaleFound = clip<float, float>(-res_at_scale[0] / slope, 0.0f, 1.5f);
		}
		estimatedResidual = fabsf(res_at_scale[0] + optimalScaleFound * slope);
	} else if (scale_ok[1]) {
		estimatedResidual = fabsf(res_at_scale[1]);
	}

	tmc.cogging_scale = optimalScaleFound;
	tmc.cogging_enabled = true;
	// C28: the 2-point fit passes through zero by construction (estimatedResidual ~ 0): report the residual
	// actually measured at scale 1.0 instead, which is the real quality indicator of the table.
	(void)estimatedResidual;
	summary.scale = optimalScaleFound;
	summary.scale_res = scale_ok[1] ? res_at_scale[1] : 0.0f;
	logResult("Scale = %.4f  (measured residual at scale 1: %+.2f Iq, from %+.2f at scale 0)",
		optimalScaleFound, res_at_scale[1], res_at_scale[0]);
	return true;
}

// ============================================================================
// Step 6/8: Phase Lead Measurement S3 (30 RPM, quadrature residual, C24/C26)
// ============================================================================
// Runs right after the scale fit, BEFORE the speed tiers, so the tiers are measured with the final scale and a
// realistic lead already applied (C26). No lead is applied during S3 itself: it measures the raw delay.
// The feedforward A*sin(k*theta + phi) acts tau later than the angle it was computed for, i.e. as
// A*sin(k*theta + phi - k*w*tau). The PID supplies the remainder, A*k*w*tau*cos(k*theta + phi), which is the
// quadrature component q of the residual: q = r_c*cos(phi) - r_s*sin(phi) = A_eff*k*w*tau, w signed.
// It flips sign with the direction, whereas a table amplitude/phase error does not:
//   tau = (qF - qB) / (2*A_eff*k*|w|), sigma from the symmetric part (qF + qB)/2 with a 0.2 Iq noise floor.
// The result is not applied here: it is combined with the tier delays in Step 7.

bool TMC4671CoggingCalibrator::measurePhaseLead(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err) {
	lead_s3 = CoggingLeadMeas();
	if (main_h == -1 || !tmc.hasPower()) return true;
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	const float s3_rpm = 30.0f;
	const float s3_w = (s3_rpm / 60.0f) * 2.0f * PI; // rad/s
	const float k = (float)tmc.cogging_harmonics[main_h].order;
	const float a_eff = tmc.cogging_scale * tmc.cogging_harmonics[main_h].amplitude;
	const float sin_p = sinf(tmc.cogging_harmonics[main_h].phase);
	const float cos_p = cosf(tmc.cogging_harmonics[main_h].phase);
	logStep(6, "Phase lead measurement", "(H%u, %.0f RPM, no lead applied)", tmc.cogging_harmonics[main_h].order, s3_rpm);

	CoggingPassContext pctx;
	initPassContext(enc, sysid, main_h, pctx);
	CoggingPassDft* sdft = (CoggingPassDft*)pvPortMalloc(sizeof(CoggingPassDft));
	if (!sdft) { *err = "Abort: Memory fail (pass DFT)"; return false; }
	float q_dir[2] = {0.0f, 0.0f}, p_dir[2] = {0.0f, 0.0f};
	bool ok_dir[2] = {false, false};
	for (int d = 0; d < 2 && !isEstopActive() && tmc.hasPower(); d++) {
		CoggingPassStats st;
		const float signed_vel = (d == 0 ? 1.0f : -1.0f) * (s3_rpm / 60.0f);
		if (!runStabilizedPass(enc, sysid, pctx, signed_vel, 1.0f, tmc.cogging_scale, 0.0f, main_h, *sdft, st, err)) {
			vPortFree(sdft);
			return false;
		}
		if (st.samples > 10) {
			p_dir[d] = sdft->r_c * sin_p + sdft->r_s * cos_p;
			q_dir[d] = sdft->r_c * cos_p - sdft->r_s * sin_p;
			ok_dir[d] = true;
		}
		broadcastLog(0, "   %s  settle %4lu ms%s  err %.3f deg  Iq %3.0f  | in-phase %+.2f  quad %+.2f Iq",
			d == 0 ? "FWD" : "BWD", (unsigned long)st.settle_ms, st.settle_to ? " TIMEOUT" : "",
			st.max_err_deg, st.max_iq, p_dir[d], q_dir[d]);
	}
	vPortFree(sdft);
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	if (!ok_dir[0] || !ok_dir[1]) { logResult("S3 invalid (pass failed)"); return true; }
	const float denom = 2.0f * a_eff * k * s3_w;
	if (denom < 1e-3f) { logResult("S3 invalid (no signal)"); return true; }
	const float q_sym = 0.5f * (q_dir[0] + q_dir[1]);
	lead_s3.tau = (q_dir[0] - q_dir[1]) / denom;
	lead_s3.sigma = 2.0f * std::max<float>(0.2f, fabsf(q_sym)) / denom;
	lead_s3.quad_f = q_dir[0];
	lead_s3.quad_b = q_dir[1];
	lead_s3.ok = true;
	logResult("S3 delay = %.2f ms +-%.2f ms  (combined with the tiers in step 7)", lead_s3.tau * 1000.0f, lead_s3.sigma * 1000.0f);
	return true;
}

// ============================================================================
// Step 5: Return to Center (Unwinding Multi-Turn)
// ============================================================================

bool TMC4671CoggingCalibrator::returnToCenter(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err) {
	if (!tmc.hasPower()) return true;
	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }

	float actual_pos_f = tmc.getAbsolutePosition();
	broadcastLog(0, "-- 8.2 Return to center  (start %.3f rev)", actual_pos_f);

	float target_pos_f = actual_pos_f;
	// Action 10 / R8: trapezoidal velocity profile (20-30 RPM max, a_max = 1.0 rev/s^2) with speed-settled exit & 200 ms hold
	const float ret_rpm_mag = clip<float, float>(std::max<float>(enc.calib_rpm * 3.0f, 24.0f), 20.0f, 30.0f);
	const float v_max_turns = ret_rpm_mag / 60.0f;
	const float a_max_turns = 1.0f; // 1.0 rev/s^2 deceleration limit
	const float ret_dt_sec = (float)enc.base_period_us / 1000000.0f;
	float ret_prev_pos = actual_pos_f;
	float cur_vel_meas = 0.0f;
	uint32_t ret_dec_cnt = 0;
	sysid.ctrl.reset(0.0f);

	float distance_turns = fabsf(actual_pos_f);
	uint32_t dynamic_timeout_ms = (uint32_t)((distance_turns * 60000.0f) / ret_rpm_mag) + 6000;
	uint32_t return_start = HAL_GetTick();
	uint32_t settled_start = 0;
	bool settled = false;
	uint32_t next_tick = micros();

	tmc.startCalibTimers(TIM_TMC_ARR);
	while (!isEstopActive() && tmc.hasPower()) {
		next_tick += enc.base_period_us;
		actual_pos_f = tmc.getAbsolutePosition();

		// Trapezoidal deceleration profile toward 0.0
		float rem_dist = fabsf(target_pos_f);
		float v_mag = std::min<float>(v_max_turns, sqrtf(2.0f * a_max_turns * rem_dist));
		float cur_ref_vel = (target_pos_f > 0.0f) ? -v_mag : ((target_pos_f < 0.0f) ? v_mag : 0.0f);
		float prev_target = target_pos_f;
		target_pos_f += cur_ref_vel * ret_dt_sec;
		if ((prev_target > 0.0f && target_pos_f < 0.0f) || (prev_target < 0.0f && target_pos_f > 0.0f)) {
			target_pos_f = 0.0f;
			cur_ref_vel = 0.0f;
		}

		if (ret_dec_cnt % enc.decimation_ratio == 0) {
			float error = target_pos_f - actual_pos_f;
			cur_vel_meas = (actual_pos_f - ret_prev_pos) / enc.dt_decimated;
			ret_prev_pos = actual_pos_f;
			float iq_pid = sysid.ctrl.update(error, cur_ref_vel, cur_vel_meas, enc.dt_decimated, sysid.max_test_torque);
			float iq_ff = ((cur_ref_vel > 0.0f) ? sysid.dynamic_friction : ((cur_ref_vel < 0.0f) ? -sysid.dynamic_friction : 0.0f))
				+ (sysid.B_phys * 2.0f * PI * cur_ref_vel);
			tmc.applySafeTorque(clip<float, float>(iq_pid + iq_ff, -sysid.max_test_torque, sysid.max_test_torque));
		}
		ret_dec_cnt++;

		// Exit when |pos| < 0.005 rev AND |w| < 0.02 rev/s for 100 ms, then hold 200 ms (300 ms total) before releasing torque
		if (fabsf(actual_pos_f) < 0.005f && fabsf(cur_vel_meas) < 0.02f) {
			if (!settled) {
				settled = true;
				settled_start = HAL_GetTick();
			} else if ((HAL_GetTick() - settled_start) >= 300) {
				break;
			}
		} else {
			settled = false;
		}

		refreshWatchdog();
		if (HAL_GetTick() - return_start > dynamic_timeout_ms) {
			broadcastLog(0, "   ! return to center timeout");
			break;
		}
		waitNextTick(next_tick);
	}
	tmc.stopCalibTimers();
	tmc.applySafeTorque(0);

	if (isEstopActive()) { *err = "Abort: Emergency stop engaged"; return false; }
	logResult("Centered");
	return true;
}

// ============================================================================
// Main Orchestrator: TMC4671CoggingCalibrator::run()
// ============================================================================

void TMC4671CoggingCalibrator::run() {
	const char* errorMessage = nullptr;
	char errBuf[128] = {0};
	CoggingDftBuffers dftBuf;
	CoggingTierBuffers* tierBuf = nullptr;
	static_assert(CoggingTierBuffers::NUM_HARMONICS == COGGING_HARMONICS_COUNT, "CoggingTierBuffers size mismatch");
	static_assert(sizeof(CoggingPassDft::u_c) / sizeof(float) == COGGING_HARMONICS_COUNT, "CoggingPassDft size mismatch");

	tmc.prevCalibMode = tmc.getMotionMode();
	TMC4671PIDConf prevPids = tmc.curPids;
	TMC4671PIDConf calibPids = tmc.curPids;

	broadcastLog(0, "=== COGGING CALIBRATION ===");

	if (tmc.getCpr() == 0) {
		errorMessage = "Abort: CPR is 0";
		goto cleanup;
	}

	tmc.allowStateChange = false;
	tmc.clearCoggingTable();

	calibPids.velocityP = 1000;
	calibPids.velocityI = 100;
	tmc.setPids(calibPids);

	tmc.curFilters.flux.params.enable = false;
	tmc.setBiquadFlux(tmc.curFilters.flux);

	// 1. Allocate DFT accumulators & multi-speed tier buffers on FreeRTOS heap
	dftBuf.iq_acc_cos = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	dftBuf.iq_acc_sin = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	dftBuf.iq_fwd_cos = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	dftBuf.iq_fwd_sin = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	tierBuf = (CoggingTierBuffers*)pvPortMalloc(sizeof(CoggingTierBuffers));
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
	dftBuf.id_acc_cos = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	dftBuf.id_acc_sin = (float*)pvPortMalloc(COGGING_CALIB_DFT_HARMONICS * sizeof(float));
#endif

	if (!dftBuf.iq_acc_cos || !dftBuf.iq_acc_sin || !dftBuf.iq_fwd_cos || !dftBuf.iq_fwd_sin || !tierBuf
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
		|| !dftBuf.id_acc_cos || !dftBuf.id_acc_sin
#endif
	) {
		errorMessage = "Abort: Memory fail (Heap)";
		goto cleanup;
	}

	memset(dftBuf.iq_acc_cos, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	memset(dftBuf.iq_acc_sin, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	memset(dftBuf.iq_fwd_cos, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	memset(dftBuf.iq_fwd_sin, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	memset(tierBuf, 0, sizeof(CoggingTierBuffers));
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
	memset(dftBuf.id_acc_cos, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
	memset(dftBuf.id_acc_sin, 0, COGGING_CALIB_DFT_HARMONICS * sizeof(float));
#endif

	// 2. Run modular calibration pipeline
	{
		int main_h = -1;
		uint16_t max_order = 1;

		if (!tmc.hasPower()) {
			runSimulationDft(dftBuf);
			if (!extractHarmonics(dftBuf, main_h, max_order, &errorMessage)) goto cleanup;
			tmc.saveCoggingTable();
		} else {
			if (isEstopActive()) {
				errorMessage = "Abort: Emergency stop engaged";
				goto cleanup;
			}
			tmc.startMotor();
			tmc.setMotionMode(MotionMode::torque, true);

			CoggingEncoderProfile enc;
			CoggingSysIdResult sysid;

			if (!identifyEncoder(enc, &errorMessage))                                 goto cleanup;
			if (!runSysId(enc, sysid, &errorMessage))                                 goto cleanup;
			if (!validateTracking(enc, sysid, errBuf, sizeof(errBuf), &errorMessage)) goto cleanup;
			// C26: order of the dependent steps. Each step runs with everything identified before it applied:
			//   4 static table (A, phi per harmonic, speed ~ 0: no lead, no ripple involved)
			//   5 scale        (12 RPM, table only: lead effect ~0.3% at this speed)
			//   6 S3 lead      (30 RPM, final table and scale, no lead: measures the raw delay)
			//   7 tiers        (final table, scale and provisional lead applied: ripple + lead refinement)
			if (!acquireTier0Dft(enc, sysid, dftBuf, &errorMessage))                  goto cleanup;
			if (!extractHarmonics(dftBuf, main_h, max_order, &errorMessage))          goto cleanup;
			if (main_h >= 0) {
				summary.main_order = tmc.cogging_harmonics[main_h].order;
				summary.main_amp = tmc.cogging_harmonics[main_h].amplitude;
				summary.main_phase = tmc.cogging_harmonics[main_h].phase;
			}
			if (!calibrateScale(enc, sysid, main_h, &errorMessage))                   goto cleanup;
			if (!measurePhaseLead(enc, sysid, main_h, &errorMessage))                 goto cleanup;
			if (!profileMultiSpeedRipple(enc, sysid, *tierBuf, main_h, &errorMessage)) goto cleanup;

			logStep(8, "Save and return to center");
			tmc.saveCoggingTable();
			broadcastLog(0, "-- 8.1 Flash");
			broadcastLog(0, "   table, scale, lead and ripple saved");

			if (!returnToCenter(enc, sysid, &errorMessage))                           goto cleanup;
			logSummary();
		}
	}

cleanup:
	tmc.stopCalibTimers();
	tmc.setFluxTorque(0, 0);
	if (isEstopActive()) {
		tmc.disablePowerStage();
		if (!errorMessage) {
			errorMessage = "Abort: Emergency stop engaged";
		}
	}

	if (errorMessage) {
		broadcastLog(1, "%s", errorMessage);
	} else {
		broadcastLog(1, "Cogging detection finished");
	}

	if (dftBuf.iq_acc_cos) vPortFree(dftBuf.iq_acc_cos);
	if (dftBuf.iq_acc_sin) vPortFree(dftBuf.iq_acc_sin);
	if (dftBuf.iq_fwd_cos) vPortFree(dftBuf.iq_fwd_cos);
	if (dftBuf.iq_fwd_sin) vPortFree(dftBuf.iq_fwd_sin);
	if (tierBuf) vPortFree(tierBuf);
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
	if (dftBuf.id_acc_cos) vPortFree(dftBuf.id_acc_cos);
	if (dftBuf.id_acc_sin) vPortFree(dftBuf.id_acc_sin);
#endif

	tmc.setPids(prevPids);
	tmc.curFilters.flux.params.enable = true;
	tmc.setBiquadFlux(tmc.curFilters.flux);
	if (!isEstopActive()) {
		tmc.setMotionMode(tmc.prevCalibMode, true);
	}

	tmc.allowStateChange = true;
	// Transition directly to Running/Shutdown/waitPower without re-running EncoderInit to preserve phase origin.
	if (isEstopActive()) {
		tmc.enterShutdown();
	} else if (!tmc.hasPower()) {
		tmc.enterWaitPower();
	} else if (!tmc.encoderAligned) {
		tmc.changeState(tmc.usingExternalEncoder() ? TMC_ControlState::ExternalEncoderInit : TMC_ControlState::EncoderInit);
	} else if (tmc.motorEnabledRequested && tmc.isSetUp()) {
		tmc.changeState(TMC_ControlState::Running);
	} else {
		tmc.stopMotor();
		tmc.changeState(TMC_ControlState::Shutdown);
	}
}

#endif // TMC4671DRIVER && COGGING_TABLE_FLASH_START_ADDRESS
