/*
 * TMC4671_cogging.h
 *
 * Dedicated calibrator class & data structures for TMC4671 anti-cogging & speed-ripple calibration.
 */

#ifndef TMC4671_COGGING_H_
#define TMC4671_COGGING_H_

#include <stdint.h>
#include <stddef.h>
#include "cppmain.h"

#ifdef COGGING_TABLE_FLASH_START_ADDRESS

class TMC4671;

// Step 1 output: True physical encoder resolution & dynamic PID decimation profile
struct CoggingEncoderProfile {
	uint32_t physical_cpr = 65536;
	uint32_t base_period_us = 250;
	uint32_t decimation_ratio = 1;
	float base_loop_hz = 4000.0f;
	float dt_decimated = 0.00025f;
	float calib_rpm = 3.0f;
	float resolution_penalty = 1.0f;
};

// 2-DOF Cascade Position + Active Velocity Damping + Conditional Anti-Windup Controller
// Stabilizes both heavy industrial servos and low-inertia small motors / steppers
struct CoggingCascadeController {
	float Kp = 0.0f;            // Position stiffness (Iq counts / turn)
	float Kv = 0.0f;            // Active velocity damping (Iq counts / (turn/s))
	float Ki = 0.0f;            // Continuous integral gain (Iq counts / (turn * s))
	float int_limit = 1500.0f;  // Anti-windup integrator clamp (Iq counts)
	float vel_alpha = 0.25f;    // EMA low-pass coefficient on velocity derivative
	float integrator = 0.0f;
	float vel_filt = 0.0f;

	void reset(float initial_vel_turns = 0.0f) {
		integrator = 0.0f;
		vel_filt = initial_vel_turns;
	}

	float update(float pos_err_turns, float target_vel_turns, float raw_vel_turns, float dt, float max_torque) {
		vel_filt += vel_alpha * (raw_vel_turns - vel_filt);
		float vel_err = target_vel_turns - vel_filt;
		float p_term = Kp * pos_err_turns;
		float v_term = Kv * vel_err;
		float pre_sat = p_term + v_term + integrator;
		// Conditional integration (Anti-windup): only integrate if not pushing further into saturation
		if ((pre_sat < max_torque && pre_sat > -max_torque) ||
			(pre_sat >= max_torque && pos_err_turns < 0.0f) ||
			(pre_sat <= -max_torque && pos_err_turns > 0.0f)) {
			integrator = clip<float, float>(integrator + (Ki * pos_err_turns * dt), -int_limit, int_limit);
		}
		return p_term + v_term + integrator;
	}
};

// Step 2 output: Physical system identification parameters & tuned cascade controller
struct CoggingSysIdResult {
	float max_test_torque = 2000.0f;
	float dynamic_friction = 0.0f; // Coulomb friction Tc (Iq counts)
	float B_phys = 0.0f;           // True viscous damping (Iq counts / (rad/s))
	float J_phys = 0.0f;           // True mechanical inertia (Iq counts / (rad/s^2))
	CoggingCascadeController ctrl;
};

// Heap-allocated DFT accumulators (separate FWD/BWD buffers for complex averaging)
struct CoggingDftBuffers {
	float* iq_acc_cos = nullptr;
	float* iq_acc_sin = nullptr;
	float* iq_fwd_cos = nullptr;
	float* iq_fwd_sin = nullptr;
#ifdef COGGING_CALIB_ENABLE_ID_DIAG
	float* id_acc_cos = nullptr;
	float* id_acc_sin = nullptr;
#endif
	uint32_t total_samples = 0;
	uint32_t fwd_samples = 0;
	uint32_t bwd_samples = 0;
	bool dual_dir_separated = false;
};

// Heap-allocated multi-speed tier DFT buffers (prevents ~2 KB stack frame in profileMultiSpeedRipple)
struct CoggingTierBuffers {
	static constexpr size_t NUM_TIERS = 5; // C16: 10, 15, 30, 60, 90 RPM
	static constexpr size_t NUM_DIRS = 2;
	static constexpr size_t NUM_HARMONICS = 20;
	float U_c[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float U_s[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float A_c[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float A_s[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
};

// C12/C13: state shared by successive stabilized passes (Step 4.2 tiers and Step 4.5 scale fit)
struct CoggingPassContext {
	bool valid = false;            // enc_update_s already estimated during this calibration
	float enc_update_s = 0.00025f; // live encoder update period estimate (s), carried from pass to pass
	float a_torque_turns = 0.0f;   // ramp acceleration cap from the torque budget (turns/s^2), 0 = none
	float main_amp = 0.0f;         // main harmonic amplitude (settle-threshold ripple model)
	float main_order = 1.0f;       // main harmonic order
};


// C12/C13: per-pass stabilization and tracking statistics
struct CoggingPassStats {
	uint32_t settle_ms = 0;
	bool settle_to = false;
	bool hold_to = false;
	float max_err_deg = 0.0f;
	float max_iq = 0.0f;
	float stale_pct = 0.0f;
	float thr_err_deg = 0.0f;
	float thr_vel_pct = 0.0f;
	float thr_tau_ms = 0.0f;
	float enc_ms = 0.0f;
	uint32_t samples = 0;
	bool done = false;      // pass reached HoldEnd normally (false: pass timeout)
	// C18: loop timing jitter during Measure (real micros() period vs nominal)
	float dt_jit_us = 0.0f; // RMS deviation of the loop period (us)
	float dt_max_us = 0.0f; // max loop period (us)
	float dbl_pct = 0.0f;   // % of samples with a double-length step (|dpos| > 1.5x nominal)
	uint32_t dt_back = 0;   // number of loop periods where micros() went backwards (excluded from the stats)
};

// C13: per-pass DFT output of one stabilized pass, normalized 2/N.
// u_* / a_*: aligned command and measured acceleration on every table harmonic (Step 4.2).
// r_*: scale-fit residual (aligned command minus J*alpha) on the main harmonic only (Step 4.5).
struct CoggingPassDft {
	float u_c[20];
	float u_s[20];
	float a_c[20];
	float a_s[20];
	float r_c;
	float r_s;
};

// C24/C26: S3 phase-lead measurement (Step 6), combined with the tier delays in Step 7
struct CoggingLeadMeas {
	bool ok = false;        // both S3 passes valid and signal present
	float tau = 0.0f;       // s
	float sigma = 1e30f;    // s
	float quad_f = 0.0f;    // quadrature residual FWD (Iq)
	float quad_b = 0.0f;    // quadrature residual BWD (Iq)
};

// C27: values gathered along the pipeline for the final summary block
struct CoggingRunSummary {
	float main_amp = 0.0f;
	float main_phase = 0.0f;
	uint16_t main_order = 0;
	float scale = 1.0f;
	float scale_res = 0.0f;
	float lead_ms = 0.0f;
	float lead_sigma_ms = 0.0f;
	const char* lead_src = "default";
	uint8_t ripple_applied = 0;
	float worst_dt_max_us = 0.0f;
	uint8_t tiers_used = 0;
	uint8_t tiers_total = 0;
	// C29: J*A diagnostic
	float j_ratio = 0.0f;          // J_fit / J_SysID (0 = not available)
	float ja_w2_spread_pct = 0.0f; // relative spread of |A|/w^2 over the coherent tiers (%)
	bool j_bias_suspected = false; // |A| ~ w^2 and J_fit << J_SysID: angle-fixed position error
};

// Dedicated calibrator encapsulating the entire 8-stage cogging & multi-speed ripple pipeline
class TMC4671CoggingCalibrator {
public:
	explicit TMC4671CoggingCalibrator(TMC4671& driver) : tmc(driver) {}

	void run();

private:
	TMC4671& tmc;
	uint32_t last_en_check_tick = 0; // Per-instance timestamp for periodic TMC4671 ENABLE_IN polling.
	CoggingLeadMeas lead_s3;         // C26: S3 result, consumed by profileMultiSpeedRipple()
	CoggingRunSummary summary;       // C27: final summary block

	// Shared calibration utilities & immediate E-stop safety
	void broadcastLog(int val, const char* format, ...);
	// C27: console formatting helpers
	void logStep(int n, const char* title, const char* fmt = nullptr, ...);
	void logResult(const char* fmt, ...);
	void logSummary();
	bool isEstopActive();
	bool safeDelay(uint32_t ms);
	void waitNextTick(uint32_t next_tick);

	// 8 modular pipeline stages with explicit typed inputs/outputs
	void runSimulationDft(CoggingDftBuffers& buf);
	bool identifyEncoder(CoggingEncoderProfile& enc, const char** err);
	bool runSysId(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err);
	bool validateTracking(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, char* errBuf, size_t errBufSize, const char** err);
	bool acquireTier0Dft(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingDftBuffers& buf, const char** err);
	bool extractHarmonics(const CoggingDftBuffers& buf, int& main_h, uint16_t& max_order, const char** err);
	bool profileMultiSpeedRipple(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingTierBuffers& tierBuf, int main_h, const char** err);
	bool calibrateScale(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err);
	// C26: Step 6, S3 phase-lead measurement at 30 RPM (before the speed tiers)
	bool measurePhaseLead(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err);
	// C12/C13: one stabilized pass (HoldStart -> Ramp -> Settle -> Measure 1 rev -> RampDown -> HoldEnd),
	// shared by the speed tiers, the scale fit and the S3 lead pass. ff_scale scales the table feedforward,
	// lead_s (C26) applies the run-time phase lead k*2*pi*v_ref*lead_s to every harmonic of the feedforward.
	bool runStabilizedPass(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingPassContext& ctx,
		float signed_vel, float revs, float ff_scale, float lead_s, int main_h, CoggingPassDft& dft, CoggingPassStats& st, const char** err);
	void initPassContext(const CoggingEncoderProfile& enc, const CoggingSysIdResult& sysid, int main_h, CoggingPassContext& ctx);
	bool returnToCenter(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err);
};

#endif // COGGING_TABLE_FLASH_START_ADDRESS
#endif /* TMC4671_COGGING_H_ */
