/*
 * TMC4671_cogging.h
 *
 * Anti-cogging and speed-ripple compensation for the TMC4671:
 * harmonic table format, tuning constants and the offline calibrator.
 */

#ifndef TMC4671_COGGING_H_
#define TMC4671_COGGING_H_

#include <stdint.h>
#include <stddef.h>
#include "cppmain.h"

#ifdef COGGING_TABLE_FLASH_START_ADDRESS

// ---------------------------------------------------------------------------
// Calibration constants
// ---------------------------------------------------------------------------
#define COGGING_CALIB_TIME_PER_REV_S 20  // Static table pass duration per rev (20 s = 3 RPM)
#define COGGING_CALIB_DFT_HARMONICS  128 // Spatial orders analysed by the static DFT (k = 1..127)
#define COGGING_CALIB_ENABLE_ID_DIAG     // Also accumulate Id: H3/H6 on Id flags a phase imbalance

// Phase lead tau: the feedforward is applied ~tau after the angle it was computed for,
// so the run-time synthesis uses theta + w*tau (per harmonic: k*w*tau, capped at +-1 rad).
constexpr float    COGGING_LEAD_DEFAULT_S = 0.0008f; // Used when nothing valid is measured or stored
constexpr uint16_t COGGING_LEAD_MIN_US    = 0;       // 0 = lead off
constexpr uint16_t COGGING_LEAD_MAX_US    = 2500;
constexpr float    COGGING_LEAD_MAX_S     = 0.0025f;

// Speed-ripple model: A(w) = A0 + delta * S(w), S(w) = |w| / (|w| + w_c), bounded in [0, 1).
constexpr float COGGING_RIPPLE_CORNER_VEL = 0.6f; // w_c in turns/s (36 RPM)

// ---------------------------------------------------------------------------
// Harmonic table entry (persisted in flash, COGGING_TABLE_SIZE = 12 bytes per entry)
//   T_comp(theta, w) = scale * (A0 + delta * S(w)) * sin(k*theta + k*w*tau + phi)
// ---------------------------------------------------------------------------
struct Harmonic {
	float amplitude;     // A0: static amplitude (Iq counts)
	float phase;         // phi: static phase (rad)
	uint16_t order;      // k: spatial order per mechanical rev
	int16_t speed_delta; // delta: high-speed amplitude change (Iq counts), 0 = none
};
static_assert(sizeof(Harmonic) == 12, "Harmonic must stay 12 bytes (COGGING_TABLE_SIZE)");

class TMC4671;

// ---------------------------------------------------------------------------
// Calibrator data structures
// ---------------------------------------------------------------------------

// Step 1: encoder resolution and control-loop decimation
struct CoggingEncoderProfile {
	uint32_t physical_cpr = 65536;
	uint32_t base_period_us = 250;
	uint32_t decimation_ratio = 1;  // >= 4 encoder counts per control step at calib_rpm
	float base_loop_hz = 4000.0f;
	float dt_decimated = 0.00025f;  // control period (s)
	float calib_rpm = 3.0f;
	float resolution_penalty = 1.0f; // 1/sqrt(decimation): gain derating for discrete phase margin
};

// Position cascade with velocity damping and conditional anti-windup:
//   u = Kp*e + Kv*(v_ref - v_filt) + Ki * integral(e) dt
struct CoggingCascadeController {
	float Kp = 0.0f;           // Iq / turn
	float Kv = 0.0f;           // Iq / (turn/s)
	float Ki = 0.0f;           // Iq / (turn*s)
	float int_limit = 1500.0f; // integrator clamp (Iq)
	float vel_alpha = 0.25f;   // velocity EMA coefficient
	float integrator = 0.0f;
	float vel_filt = 0.0f;

	void reset(float initial_vel_turns = 0.0f) {
		integrator = 0.0f;
		vel_filt = initial_vel_turns;
	}

	float update(float pos_err_turns, float target_vel_turns, float raw_vel_turns, float dt, float max_torque) {
		vel_filt += vel_alpha * (raw_vel_turns - vel_filt);
		float p_term = Kp * pos_err_turns;
		float v_term = Kv * (target_vel_turns - vel_filt);
		float pre_sat = p_term + v_term + integrator;
		// Integrate unless the output is saturated and the error pushes further into saturation
		if ((pre_sat < max_torque && pre_sat > -max_torque) ||
			(pre_sat >= max_torque && pos_err_turns < 0.0f) ||
			(pre_sat <= -max_torque && pos_err_turns > 0.0f)) {
			integrator = clip<float, float>(integrator + (Ki * pos_err_turns * dt), -int_limit, int_limit);
		}
		return p_term + v_term + integrator;
	}
};

// Step 2: identified plant T = J*alpha + B*w + Tc*sign(w) and tuned cascade
struct CoggingSysIdResult {
	float max_test_torque = 2000.0f;
	float dynamic_friction = 0.0f; // Tc (Iq)
	float B_phys = 0.0f;           // B (Iq / (rad/s))
	float J_phys = 0.0f;           // J (Iq / (rad/s^2))
	CoggingCascadeController ctrl;
};

// Static DFT accumulators (heap), FWD and BWD kept apart for complex averaging
struct CoggingDftBuffers {
	float* iq_acc_cos = nullptr; // BWD
	float* iq_acc_sin = nullptr;
	float* iq_fwd_cos = nullptr; // FWD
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

// Speed-tier DFTs (heap): aligned command U and acceleration A per tier, direction and harmonic
struct CoggingTierBuffers {
	static constexpr size_t NUM_TIERS = 5; // 10, 15, 30, 60, 90 RPM
	static constexpr size_t NUM_DIRS = 2;
	static constexpr size_t NUM_HARMONICS = 20;
	float U_c[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float U_s[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float A_c[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
	float A_s[NUM_TIERS][NUM_DIRS][NUM_HARMONICS];
};

// State carried between stabilized passes
struct CoggingPassContext {
	bool valid = false;
	float enc_update_s = 0.00025f; // estimated encoder refresh period (s)
	float a_torque_turns = 0.0f;   // ramp acceleration cap from the torque budget (turns/s^2), 0 = none
	float main_amp = 0.0f;         // main harmonic amplitude (settle threshold model)
	float main_order = 1.0f;
};

// Tracking and timing statistics of one stabilized pass
struct CoggingPassStats {
	uint32_t settle_ms = 0;
	bool settle_to = false;
	bool hold_to = false;
	float max_err_deg = 0.0f;
	float max_iq = 0.0f;
	float stale_pct = 0.0f;   // % of control steps without a new encoder count
	float thr_err_deg = 0.0f; // effective settle thresholds
	float thr_vel_pct = 0.0f;
	float thr_tau_ms = 0.0f;
	float enc_ms = 0.0f;
	uint32_t samples = 0;
	bool done = false;        // reached HoldEnd (false: pass timeout)
	float dt_jit_us = 0.0f;   // RMS deviation of the loop period during Measure
	float dt_max_us = 0.0f;   // longest loop period during Measure
	float dbl_pct = 0.0f;     // % of encoder steps > 1.5x nominal
	uint32_t dt_back = 0;     // loop periods where micros() went backwards
};

// DFT of one stabilized pass, normalized 2/N (harmonic amplitude units)
struct CoggingPassDft {
	float u_c[20]; // ZOH-aligned command, every table harmonic
	float u_s[20];
	float a_c[20]; // measured acceleration, every table harmonic
	float a_s[20];
	float r_c;     // residual u - J*alpha, main harmonic only
	float r_s;
};

// Phase lead measured by the S3 pass (step 6)
struct CoggingLeadMeas {
	bool ok = false;
	float tau = 0.0f;    // s
	float sigma = 1e30f; // s
	float quad_f = 0.0f; // quadrature residual FWD (Iq)
	float quad_b = 0.0f; // quadrature residual BWD (Iq)
};

// Values reported in the final summary block
struct CoggingRunSummary {
	float main_amp = 0.0f;
	float main_phase = 0.0f;
	uint16_t main_order = 0;
	float scale = 1.0f;
	float scale_res = 0.0f;        // residual measured at scale 1 (Iq)
	float lead_ms = 0.0f;
	float lead_sigma_ms = 0.0f;
	const char* lead_src = "default";
	uint8_t ripple_applied = 0;
	float worst_dt_max_us = 0.0f;
	uint8_t tiers_used = 0;
	uint8_t tiers_total = 0;
	float j_ratio = 0.0f;          // J_fit / J_SysID (0 = not available)
	float ja_w2_spread_pct = 0.0f; // spread of |A|/w^2 over 30-60 RPM
	bool j_bias_suspected = false; // acceleration ~ w^2 without torque: angle-fixed position error
};

// ---------------------------------------------------------------------------
// Offline calibrator. Pipeline (each step uses everything identified before it):
//   1 encoder  2 system ID  3 tracking check  4 static table  5 scale
//   6 S3 phase lead  7 speed tiers (ripple, lead refinement)  8 save + return to center
// ---------------------------------------------------------------------------
class TMC4671CoggingCalibrator {
public:
	explicit TMC4671CoggingCalibrator(TMC4671& driver) : tmc(driver) {}

	void run();

private:
	TMC4671& tmc;
	uint32_t last_en_check_tick = 0; // ENABLE_IN polling timestamp
	CoggingLeadMeas lead_s3;         // step 6 result, consumed by step 7
	CoggingRunSummary summary;

	// Logging and safety
	void broadcastLog(int val, const char* format, ...);
	void logStep(int n, const char* title, const char* fmt = nullptr, ...);
	void logResult(const char* fmt, ...);
	void logSummary();
	bool isEstopActive();
	bool safeDelay(uint32_t ms);
	void waitNextTick(uint32_t next_tick);

	// Pipeline steps
	void runSimulationDft(CoggingDftBuffers& buf);
	bool identifyEncoder(CoggingEncoderProfile& enc, const char** err);
	bool runSysId(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err);
	bool validateTracking(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, char* errBuf, size_t errBufSize, const char** err);
	bool acquireTier0Dft(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingDftBuffers& buf, const char** err);
	bool extractHarmonics(const CoggingDftBuffers& buf, int& main_h, uint16_t& max_order, const char** err);
	bool calibrateScale(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err);
	bool measurePhaseLead(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, int main_h, const char** err);
	bool profileMultiSpeedRipple(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingTierBuffers& tierBuf, int main_h, const char** err);
	bool returnToCenter(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, const char** err);

	// Stabilized pass: Hold -> Ramp -> Settle -> Measure (revs of measured angle) -> RampDown -> Hold.
	// The table feedforward is applied with ff_scale and lead_s; the pass returns the DFTs of U, A and r.
	bool runStabilizedPass(const CoggingEncoderProfile& enc, CoggingSysIdResult& sysid, CoggingPassContext& ctx,
		float signed_vel, float revs, float ff_scale, float lead_s, int main_h, CoggingPassDft& dft, CoggingPassStats& st, const char** err);
	void initPassContext(const CoggingEncoderProfile& enc, const CoggingSysIdResult& sysid, int main_h, CoggingPassContext& ctx);
};

#endif // COGGING_TABLE_FLASH_START_ADDRESS
#endif /* TMC4671_COGGING_H_ */
