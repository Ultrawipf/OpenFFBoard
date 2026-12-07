/*
 * TMC4671.h
 *
 *  Created on: Feb 1, 2020
 *      Author: Yannick, Vincent
 */

#ifndef TMC4671_H_
#define TMC4671_H_
#include "constants.h"
#ifdef TMC4671DRIVER
#include <vector>
#include <atomic>
#include "cppmain.h"
#include "MotorDriver.h"
#include "Encoder.h"
#include "ChoosableClass.h"
#include "PersistentStorage.h"
#include "CommandHandler.h"
#include "SpiHandler.h"
#include "thread.hpp"
#include "ExtiHandler.h"
#include "SPI.h"
#include "TimerHandler.h"
#include <span>
#include "semaphore.hpp"

#ifdef USE_DSP_FUNCTIONS
#include "dsp/controller_functions.h"
#include "dsp/fast_math_functions.h"
#endif
#include <GPIOPin.h>
#include "cpp_target_config.h"
#include "Filters.h"

#define SPITIMEOUT 500
#define TMC_THREAD_MEM 1024
#define TMC_THREAD_PRIO 25 		// Must be higher than main thread
#define TMC_ADCOFFSETFAIL 5000 	// How much offset from 0x7fff to allow before a calibration is failed

#ifdef COGGING_TABLE_FLASH_START_ADDRESS
// --- Constants for anti-cogging calibration ---
#define COGGING_CALIB_LUT_RESOLUTION    2880 	// Resolution for legacy protocol communication
#define COGGING_CALIB_TIME_PER_REV_S    20 	 	// Time in seconds to complete one revolution (20s = 3.0 RPM)
#define COGGING_CALIB_DFT_HARMONICS      128     // Number of harmonics to analyze during calibration
#define COGGING_CALIB_ENABLE_ID_DIAG            // Enable Point 1 diagnostic (Id axis analysis)
#endif

extern SPI_HandleTypeDef HSPIDRV;

#ifdef TIM_TMC
extern TIM_HandleTypeDef TIM_TMC;
#endif

#ifdef TIM_CALIBRATION
// Hardware timer configuration used for non-blocking anticogging torque calibration.
extern TIM_HandleTypeDef TIM_CALIBRATION;
#endif

#ifndef TMC4671_DEFAULT_CURRENT_SCALER
#define TMC4671_DEFAULT_CURRENT_SCALER 0
#endif
#ifndef TMC4671_DEFAULT_CLOCKFREQ
#define TMC4671_DEFAULT_CLOCKFREQ 25e6
#endif
#ifndef TMC4671_DEFAULT_BBM
#define TMC4671_DEFAULT_BBM 20
#endif
#ifndef TMC4671_DEFAULT_ANALOGENC_SKIPCAL
#define TMC4671_DEFAULT_ANALOGENC_SKIPCAL 0
#endif
#ifndef TMC4671_ITUNE_CUTOFF
#define TMC4671_ITUNE_CUTOFF 0.04
#endif
#ifndef TIM_TMC_ARR
#define TIM_TMC_ARR 250
#endif

struct Harmonic {
	float32_t amplitude;   // A_0: Static cogging amplitude at low speed (Iq counts)
	float32_t phase;       // Phi_0: Static magnetic phase (radians)
	uint16_t order;        // k: Harmonic spatial order (1..127)
	int16_t speed_delta;   // Delta A_max: Asymptotic high-speed ripple amplitude delta (Iq counts), uses existing 2B padding
};
static_assert(sizeof(Harmonic) == 12, "Harmonic struct must remain 12 bytes to match COGGING_TABLE_SIZE");

enum class TMC_ControlState : uint32_t {uninitialized,waitPower,Shutdown,Running,EncoderInit,EncoderFinished,HardError,OverTemp,IndexSearch,FullCalibration,ExternalEncoderInit,Pidautotune
#ifdef COGGING_TABLE_FLASH_START_ADDRESS
	,CoggingCalibration
#endif
	,SlewRateCalibration, NONE
};

enum class TMC_PwmMode : uint8_t {off = 0,HSlow_LShigh = 1, HShigh_LSlow = 2, res2 = 3, res3 = 4, PWM_LS = 5, PWM_HS = 6, PWM_FOC = 7};

enum class TMC_StartupType{NONE,coldStart,warmStart};

enum class TMC_GpioMode{DebugSpi,DSAdcClkOut,DSAdcClkIn,Aout_Bin,Ain_Bout,Aout_Bout,Ain_Bin};
enum class MotorType : uint8_t {NONE=0,DC=1,STEPPER=2,BLDC=3};
enum class PhiE : uint8_t {ext=1,openloop=2,abn=3,hall=5,aenc=6,aencE=7,NONE,extEncoder};
enum class MotionMode : uint8_t {stop=0,torque=1,velocity=2,position=3,prbsflux=4,prbstorque=5,prbsvelocity=6,uqudext=8,encminimove=9,NONE};
enum class FFMode : uint8_t {none=0,velocity=1,torque=2};
enum class PosSelection : uint8_t {PhiE=0, PhiE_ext=1, PhiE_openloop=2, PhiE_abn=3, res1=4, PhiE_hal=5, PhiE_aenc=6, PhiA_aenc=7, res2=8, PhiM_abn=9, PhiM_abn2=10, PhiM_aenc=11, PhiM_hal=12};
enum class VelSelection : uint8_t {PhiE=0, PhiE_ext=1, PhiE_openloop=2, PhiE_abn=3, res1=4, PhiE_hal=5, PhiE_aenc=6, PhiA_aenc=7, res2=8, PhiM_abn=9, PhiM_abn2=10, PhiM_aenc=11, PhiM_hal=12};
enum class EncoderType_TMC : uint8_t {NONE=0,abn=1,sincos=2,uvw=3,hall=4,ext=5}; // max 7

//// Hardware versions for identifying different types. 31 versions valid
enum class TMC_HW_Ver : uint8_t {NONE=0,v1_0,v1_2,v1_2_2,v1_2_2_LEM20,v1_2_2_100mv,v1_3_66mv};

struct TMC4671MotConf{
	MotorType motor_type = MotorType::NONE; //saved
	EncoderType_TMC enctype = EncoderType_TMC::NONE; //saved
	PhiE phiEsource 	= PhiE::ext;
	uint16_t pole_pairs = 4; //saved
	PosSelection pos_sel = PosSelection::PhiE;
	VelSelection vel_sel = VelSelection::PhiE;
	bool svpwm = true; // enable space vector PWM for 3 phase motors
};

/**
 * Settings that depend on the hardware version
 */
struct TMC4671HardwareTypeConf{
	const char* name="CUSTOM";
	uint8_t hwVersion = 0;
	int adcOffset = 0;

	struct ThermistorSettings{
		float thermistor_R2 = 1500;
		float thermistor_R = 22000;
		float thermistor_Beta = 4300;
		float temp_limit = 90;
		bool temperatureEnabled = false; // Enables temperature readings
	};
	ThermistorSettings thermistorSettings;


	float currentScaler = TMC4671_DEFAULT_CURRENT_SCALER; // Converts from adc counts to current in Amps
	uint16_t brakeLimLow = 0xffff;
	uint16_t brakeLimHigh = 0xffff;
	float vmScaler = (2.5 / 0x7fff) * ((1.5+71.5)/1.5);
	float vSenseMult = VOLTAGE_MULT_DEFAULT;
	float clockfreq = TMC4671_DEFAULT_CLOCKFREQ;
	uint8_t bbm = TMC4671_DEFAULT_BBM;
	float fluxDissipationScaler = 0.5;

	/**
	 * Flags which features are enabled in this hardware type
	 */
	struct SupportedModes_s {
		uint32_t mot_none: 1 = 1,
		mot_dc : 1 = 1,
		mot_bldc: 1 = 1,
		mot_stepper:1 = 1,

		enc_none:1 = 1,
		enc_abn:1 = 1,
		enc_sincos:1 = 1,
		enc_uvw:1 = 1,
		enc_hall:1 = 1,
		enc_ext:1 = 1,

		analog_enc_skip_cal:1 = TMC4671_DEFAULT_ANALOGENC_SKIPCAL,

		allowFluxDissipationDeactivation:1 = 1;
	};
	SupportedModes_s flags;
	bool isEncSupported(EncoderType_TMC type){
		switch(type){
		case EncoderType_TMC::NONE: return flags.enc_none;
		case EncoderType_TMC::abn: return flags.enc_abn;
		case EncoderType_TMC::ext: return flags.enc_ext;
		case EncoderType_TMC::sincos: return flags.enc_sincos;
		case EncoderType_TMC::hall: return flags.enc_hall;
		case EncoderType_TMC::uvw: return flags.enc_uvw;
		default: return false;
		}
	}
	bool isMotSupported(MotorType type){
		switch(type){
		case MotorType::NONE: return flags.mot_none;
		case MotorType::DC: return flags.mot_dc;
		case MotorType::STEPPER: return flags.mot_stepper;
		case MotorType::BLDC: return flags.mot_bldc;
		default: return false;
		}
	}
};


// Mapping of bits in status flag register and mask
union StatusFlags {
	struct StatusFlags_s {
		uint32_t pid_x_target_limit : 1,
		pid_x_target_ddt_limit : 1,
		pid_x_errsum_limit : 1,
		pid_x_output_limit : 1,
		pid_v_target_limit : 1,
		pid_v_target_ddt_limit : 1,
		pid_v_errsum_limit : 1,
		pid_v_output_limit : 1,
		pid_id_target_limit : 1,
		pid_id_target_ddt_limit : 1,
		pid_id_errsum_limit : 1,
		pid_id_output_limit : 1,
		pid_iq_target_limit : 1,
		pid_iq_target_ddt_limit : 1,
		pid_iq_errsum_limit : 1,
		pid_iq_output_limit : 1,
		ipark_cirlim_limit_u_d : 1,
		ipark_cirlim_limit_u_q : 1,
		ipark_cirlim_limit_u_r : 1,
		not_PLL_locked : 1,
		ref_sw_r : 1,
		ref_sw_h : 1,
		ref_sw_l : 1,
		res1:1,
		pwm_min : 1,
		pwm_max : 1,
		adc_i_clipped : 1,
		adc_aenc_clipped : 1,
		ENC_N : 1,
		ENC2_N : 1,
		AENC_N : 1,
		wd_err : 1;
	};
    uint32_t asInt;
    StatusFlags_s flags;
};


// Basic failsafe hardware boot config for inits
struct TMC4671MainConfig{
	TMC4671HardwareTypeConf hwconf;
	TMC4671MotConf motconf;
	uint16_t pwmcnt 		= 4095; // PWM resolution is 12 bit internally
	uint8_t bbmL			= 50;
	uint8_t bbmH			= 50;
	uint16_t mdecA 			= 660; // 334 default. 331 recommended by datasheet,662 double. 660 lowest noise
	uint16_t mdecB 			= 331; // Encoder ADC fast rate recommended
	uint32_t mclkA			= 0x20000000; //0x20000000 default
	uint32_t mclkB			= 0x20000000; // For AENC
	uint16_t adc_I0_offset 	= 33415;
	uint16_t adc_I1_offset 	= 33415;
	uint16_t adc_I0_scale	= 256;
	uint16_t adc_I1_scale	= 256;
	bool encoderReversed	= false;
	bool combineEncoder		= false;
	bool invertForce		= false;
	bool enableFluxDissipation = false;
};

struct TMC4671PIDConf{
	uint16_t fluxI		= 800;
	uint16_t fluxP		= 700;
	uint16_t torqueI	= 800;
	uint16_t torqueP	= 700;
	uint16_t velocityI	= 0;
	uint16_t velocityP	= 256;
	uint16_t positionI	= 0;
	uint16_t positionP	= 128;
	bool sequentialPI	= true; // Advanced pid
};

struct TMC4671Limits{
	uint16_t pid_torque_flux_ddt	= 32767;
	uint16_t pid_uq_ud				= 30000;
	uint16_t pid_torque_flux		= 30000;
	uint32_t pid_acc_lim			= 2147483647;
	uint32_t pid_vel_lim			= 2147483647;
	int32_t pid_pos_low				= -2147483647;
	int32_t pid_pos_high			= 2147483647;
};

struct TMC4671PidPrecision{ // Switch between Q8.8 (false) and Q4.12 (true) precision for pid controller
	bool current_I	= false;
	bool current_P	= false;
	bool velocity_I	= false;
	bool velocity_P	= false;
	bool position_I	= false;
	bool position_P	= false;
};

struct TMC4671FlashAddrs{
	uint16_t mconf = ADR_TMC1_MOTCONF;
	uint16_t cpr = ADR_TMC1_CPR;
	uint16_t encA = ADR_TMC1_ENCA;
	uint16_t offsetFlux = ADR_TMC1_OFFSETFLUX;
	uint16_t torque_p = ADR_TMC1_TORQUE_P;
	uint16_t torque_i = ADR_TMC1_TORQUE_I;
	uint16_t flux_p = ADR_TMC1_FLUX_P;
	uint16_t flux_i = ADR_TMC1_FLUX_I;
	uint16_t ADC_i0_ofs = ADR_TMC1_ADC_I0_OFS;
	uint16_t ADC_i1_ofs = ADR_TMC1_ADC_I1_OFS;
	uint16_t encOffset = ADR_TMC1_ENC_OFFSET;
	uint16_t phieOffset = ADR_TMC1_PHIE_OFS;
	uint16_t torqueFilter = ADR_TMC1_TRQ_FILT;
#ifdef COGGING_TABLE_FLASH_START_ADDRESS
	uint16_t coggingEnable = ADR_TMC1_COGGING_CAL;
	uint16_t coggingScale = ADR_TMC1_COGGING_SCALE;
	uint16_t coggingLead = ADR_TMC1_COGGING_LEAD;
#endif
};

struct TMC4671ABNConf{
	uint32_t cpr = 10000;
	bool apol 	= true;
	bool bpol 	= true;
	bool npol	= true;
	bool rdir 	= false;
	bool ab_as_n = false;
	bool latch_on_N = false; // Restore ABN_DECODER_COUNT_N into encoder count if true on pulse. otherwise store encoder count in ABN_DECODER_COUNT_N
	int16_t phiEoffset = 0;	// Depends on phiM!
	int16_t phiMoffset = 0;
	int16_t posOffsetFromIndex = 0; // offset position to load after homing
	bool useIndex = false;

};

struct TMC4671AENCConf{
	uint32_t cpr = 1; //0x40
	int16_t phiAoffset = 0; // Main offset. 0x3e

	int16_t phiEoffset = 0; // 0x45&0xffff
	int16_t phiMoffset = 0;	// 0x45&0xffff0000

	uint16_t AENC0_offset = 0x7fff;
	int16_t AENC0_scale = 256;
	uint16_t AENC1_offset = 0x7fff;
	int16_t AENC1_scale = 256;
	uint16_t AENC2_offset = 0x7fff;
	int16_t AENC2_scale = 256;

	int16_t nMask = 0; // 0x3c & 0xffff0000
	int16_t nThreshold = 0; // 0x3c & 0xffff
	// 0x3b
	bool uvwmode = false; // 0 = sincos, 1 = uvw
	bool rdir = false;

};

struct TMC4671HALLConf{
	bool hallEnabled = false;
	bool polarity = true;
	bool interpolation = true;
	bool direction = false;
	bool filter = true;
	uint16_t blank = 100;
	int16_t pos0 = 0;
	int16_t pos60 = 10922;
	int16_t pos120 = 21845;
	int16_t pos180 = -32768;
	int16_t pos240 = -21846;
	int16_t pos300 = -10923;
	int16_t phiEoffset = 0;
	int16_t phiMoffset = 0;
	uint16_t dPhiMax = 10922;
};

enum class TMCbiquadpreset : uint8_t {none=0,lowpass=1,notch=2,peak=3};
// Use TMCL IDE with TMC4671 devkit to generate values
struct TMC4671Biquad_t{
	int32_t a1 = 0;
	int32_t a2 = 0;
	int32_t b0 = 0;
	int32_t b1 = 0;
	int32_t b2 = 0;
	bool enable = false;
};
struct TMC4671Biquad_conf{
	TMCbiquadpreset mode = TMCbiquadpreset::none;
	biquad_constant_t params = {1000,50}; // Q = 1/100 for lowpass and 1/10 for notch and peak mode
	float gain = 10.0; // Gain for peak mode
};

class TMC4671Biquad{
public:
	TMC4671Biquad(bool enable = false){
		params.enable = enable;
	}
	TMC4671Biquad(const TMC4671Biquad_t bq) : params(bq){}
	TMC4671Biquad(const Biquad& bq,bool enable = true){
		this->params.b0 = (int32_t)(bq.a0 * (float)(1 << 29));
		this->params.b1 = (int32_t)(bq.a1 * (float)(1 << 29));
		this->params.b2 = (int32_t)(bq.a2 * (float)(1 << 29));
		this->params.a1 = (int32_t)(bq.b1 * (float)(1 << 29));
		this->params.a2 = (int32_t)(bq.b2 * (float)(1 << 29));
		this->params.enable = bq.getFc() > 0 ? enable : false;
	}
	void enable(bool enable){
		params.enable = enable;
	}

	TMC4671Biquad_t params;
};

// Stores currently active filters
struct TMC4671BiquadFilters{
	TMC4671Biquad torque;
	TMC4671Biquad flux;
	TMC4671Biquad pos;
	TMC4671Biquad vel;
};



class TMC4671 :
		public MotorDriver, public PersistentStorage, public Encoder,
		public CommandHandler, public SPIDevice, public ExtiHandler, public cpp_freertos::Thread,ErrorHandler
#if defined(TIM_TMC) || defined(TIM_CALIBRATION)
		// Inherit from TimerHandler to receive hardware timer elapsed interrupts
		,public TimerHandler
#endif
{

	enum class TMC4671_commands : uint32_t{
		cpr,mtype,encsrc,tmcHwType,encalign,poles,acttrq,pwmlim,
		torqueP,torqueI,fluxP,fluxI,velocityP,velocityI,posP,posI,
		tmctype,pidPrec,phiesrc,fluxoffset,seqpi,tmcIscale,encdir,temp,reg,
		svpwm,fullCalibration,calibrated,abnindexenabled,findIndex,getState,encpol,combineEncoder,invertForce,vmTmc,
		extphie,torqueFilter_mode,torqueFilter_f,torqueFilter_q,pidautotune,fluxbrake,pwmfreq,
#ifdef COGGING_TABLE_FLASH_START_ADDRESS
		cogging,calibrateCogging, coggingTable, coggingScale, coggingSpeedP, coggingSpeedI, coggingLead
#endif
	};

#ifdef TMCDEBUG
friend class TMCDebugBridge;
#endif
#ifdef COGGING_TABLE_FLASH_START_ADDRESS
friend class TMC4671CoggingCalibrator;
#endif

public:

	static ClassIdentifier info;
	const ClassIdentifier getInfo();
	const ClassType getClassType() override {return ClassType::Motordriver;};

	static TMC4671MotConf decodeMotFromInt(uint16_t val);
	static uint16_t encodeMotToInt(TMC4671MotConf mconf);


	TMC4671(SPIPort& spiport,OutputPin cspin,uint8_t address=1);

	void setHwType(uint8_t type);

	void setAddress(uint8_t address);

	uint8_t getSpiAddr();
	bool setSpiAddr(uint8_t chan);
	virtual ~TMC4671();

	TMC4671MainConfig conf;

	void setupDriver();
	bool initialize();
	bool initializeWithPower();

	void Run();
	bool motorReady();

	bool hasPower();
	int32_t getTmcVM();
	bool isSetUp();

	uint32_t readReg(uint8_t reg);
	void writeReg(uint8_t reg,uint32_t dat);
	void writeRegAsync(uint8_t reg,uint32_t dat);
	void updateReg(uint8_t reg,uint32_t dat,uint32_t mask,uint8_t shift);
	//void SpiTxCplt(SPI_HandleTypeDef *hspi);

	void setMotorType(MotorType motor,uint16_t poles);

	void runOpenLoop(uint16_t ud,uint16_t uq,int32_t speed,int32_t accel,bool torqueMode = false);
	void setOpenLoopSpeedAccel(int32_t speed,uint32_t accel);

	// Setup routines
	bool calibrateAdcOffset(uint16_t time = 500);
	void setup_ABN_Enc(TMC4671ABNConf encconf);
	void setup_AENC(TMC4671AENCConf encconf);
	void setup_HALL(TMC4671HALLConf hallconf);
	void bangInitEnc(int16_t power);
	void estimateABNparams();
	void estimateExtEnc();
	bool checkEncoder();
	void calibrateAenc();
	void calibrateEncoder();
#ifdef COGGING_TABLE_FLASH_START_ADDRESS
	void calibrateCogging();
#endif

	void setEncoderType(EncoderType_TMC type);
	uint32_t getEncCpr();

	void setAdcOffset(uint32_t adc_I0_offset,uint32_t adc_I1_offset);
	void setAdcScale(uint32_t adc_I0_scale,uint32_t adc_I1_scale);

	void setupFeedForwardTorque(int32_t gain, int32_t constant);
	void setupFeedForwardVelocity(int32_t gain, int32_t constant);
	void setFFMode(FFMode mode);
	void setSequentialPI(bool sequential);

	void setBiquadFlux(const TMC4671Biquad &filter);
	void setBiquadTorque(const TMC4671Biquad &filter);
	void setBiquadPos(const TMC4671Biquad &filter);
	void setBiquadVel(const TMC4671Biquad &filter);;
	void setTorqueFilter(TMC4671Biquad_conf& conf);

	bool pingDriver();
	std::pair<uint32_t,std::string> getTmcType();

	void changeState(TMC_ControlState newState,bool force = false);

	bool externalEncoderAllowed();
	void setExternalEncoderAllowed(bool allow);

	float getPwmFreq();
	void setPwmFreq(float freq);

	void setBBM(uint8_t bbml,uint8_t bbmh);

	
	// Slew rate calibration control
	uint16_t getDrvSlewRate();
	bool startSlewRateCalibration();
	bool isSlewRateCalibrationInProgress();
	bool isCalibrationInProgress() override;

#if defined(TIM_TMC) || defined(TIM_CALIBRATION)
	// Callback triggered when a hardware timer expires
	void timerElapsed(TIM_HandleTypeDef* htim);
#endif

	void setPositionExt(int32_t pos); // External position register (For external encoders. Choose external phiE).

	void stopMotor();
	void startMotor();

	void setPowerLimit(uint16_t power) override;

	void emergencyStop(bool reset);
	volatile bool emergency = false;
	volatile bool estopTriggered = false;
	void turn(int16_t power);

	int16_t nextFlux = 0;
	int16_t idleFlux = 0;
	uint16_t maxOffsetFlux = 0;

	int16_t bangInitPower = 5000; // Default current in setup routines
	uint16_t maxPowerAxis = 0;

	int16_t controlFluxDissipate();
	static constexpr float FLUX_DISSIPATION_LIMIT = 1000.0f;

	void setTorque(int16_t torque);

	void setTargetPos(int32_t pos);
	int32_t getTargetPos();
	void setTargetVelocity(int32_t vel);
	int32_t getTargetVelocity();
	int32_t getVelocity();
	int16_t getTorque();
	void setFlux(int16_t flux);
	int16_t getFlux();
	void setFluxTorque(int16_t flux, int16_t torque);
	void setFluxTorqueFF(int16_t flux, int16_t torque);
	std::pair<int32_t,int32_t> getActualTorqueFlux();

	int32_t getActualFlux();
	int32_t getActualTorque();

	void rampFlux(uint16_t target,uint16_t time_ms);

	bool checkAdc();

	float getTemp();
	TMC_ControlState getState();

	void setPhiEtype(PhiE type);
	PhiE getPhiEtype();
	void setPhiE_ext(int16_t phiE);
	int16_t getPhiE();
	int16_t getPhiEfromExternalEncoder();
	int16_t getPhiE_Enc();

	void setGpioMode(TMC_GpioMode mode);
	uint8_t getGpioPins();
	void setGpioPins(uint8_t pins);

	void setPosSel(PosSelection psel);
	void setVelSel(VelSelection vsel,uint8_t mode = 0);

	void setMotionMode(MotionMode mode,bool force = false); // force true sets it immediately. use false to change mode when tmc is ready on startMotor
	MotionMode getMotionMode();

	void setUdUq(int16_t ud,int16_t uq);
	void setBrakeLimits(uint16_t low, uint16_t high); // Raw brake resistor limits (see tmc reg 0x75)

	bool reachedPosition(uint16_t tolerance);

	// Pids
	void setPids(TMC4671PIDConf pids);
	TMC4671PIDConf getPids();
	TMC4671PIDConf curPids;

	TMC4671Limits curLimits;
	void setLimits(TMC4671Limits limits);
	TMC4671Limits getLimits();

	void setUqUdLimit(uint16_t limit);
	void setTorqueLimit(uint16_t limit);

	void setPidPrecision(TMC4671PidPrecision setting);
	TMC4671PidPrecision pidPrecision;

	TMC4671ABNConf abnconf;
	TMC4671HALLConf hallconf;
	TMC4671AENCConf aencconf;

	//Encoder
	Encoder* getEncoder() override;
	void setEncoder(std::shared_ptr<Encoder>& encoder) override;
	bool hasIntegratedEncoder() override;
	inline bool usingExternalEncoder(){return conf.motconf.enctype == EncoderType_TMC::ext && drvEncoder != nullptr && drvEncoder->getEncoderType() != EncoderType::NONE;}
	int32_t getPos() override;
	int32_t getPosAbs() override;
	void setPos(int32_t pos) override;
	void setTmcPos(int32_t pos);
	//uint32_t getPosCpr();
	uint32_t getCpr();
	void setCpr(uint32_t cpr);
	EncoderType getEncoderType() override;
	uint32_t posToEnc(uint32_t pos);
	uint32_t encToPos(uint32_t enc);

	void exti(uint16_t GPIO_Pin);


	bool findEncoderIndex(int32_t speed=10, uint16_t power=2500,bool offsetPhiM=false,bool zeroCount=false);
	bool autohome();
	void zeroAbnUsingPhiM(bool offsetPhiE=false);

	StatusFlags readFlags(bool maskedOnly = true);
	void setStatusMask(StatusFlags mask);
	void setStatusMask(uint32_t mask); // Mask for status pin.
	void setStatusFlags(uint32_t flags);
	void setStatusFlags(StatusFlags flags);
	void setEncoderIndexFlagEnabled(bool enabled,bool zeroEncoder = false);
	void statusCheck();
	volatile bool flagCheckInProgress = false;
	volatile bool flagCheckPending = false;
	StatusFlags statusFlags = {0};
	StatusFlags statusMask = {0};

	void saveFlash() override;
	void restoreFlash() override;
	TMC4671FlashAddrs flashAddrs;

	uint16_t encodeEncHallMisc();
	void restoreEncHallMisc(uint16_t val);

	bool allowSlowSPI = true; // For engineering sample

	void beginSpiTransfer(SPIPort* port);
	void endSpiTransfer(SPIPort* port);
	//void spiTxCompleted(SPIPort* port);

	CommandStatus command(const ParsedCommand& cmd,std::vector<CommandReply>& replies);
	void registerCommands();

	virtual std::string getHelpstring(){return "TMC4671 interface";}

protected:
	class TMC_ExternalEncoderUpdateThread : public cpp_freertos::Thread{
	public:
	TMC_ExternalEncoderUpdateThread(TMC4671* tmc);
		//~TMC_ExternalEncoderUpdateThread();
		void Run();
		void updateFromIsr();

	private:
		TMC4671* tmc;
	};

	static std::span<const TMC4671HardwareTypeConf> tmc4671_hw_configs; // Can override in external target file

private:
	uint8_t drv_address = 0;
	OutputPin enablePin = OutputPin(*DRV_ENABLE_GPIO_Port,DRV_ENABLE_Pin);
	const Error INDEX_NOT_HIT_ERROR = Error(ErrorCode::encoderIndexMissed,ErrorType::critical,"Encoder index missed");
	const Error LOW_VOLTAGE_ERROR = Error(ErrorCode::undervoltage,ErrorType::warning,"Low motor voltage");
	const Error COMMUNICATION_ERROR = Error(ErrorCode::tmcCommunicationError, ErrorType::warning, "TMC not responding");
	const Error ESTOP_ERROR = Error(ErrorCode::emergencyStop, ErrorType::critical, "TMC emergency stop triggered");
	const Error BRAKE_RES_ERROR = Error(ErrorCode::brakeResistorFailure, ErrorType::critical, "Brake resistor stuck on");

	volatile TMC_ControlState state = TMC_ControlState::uninitialized;
	TMC_ControlState laststate = TMC_ControlState::uninitialized;
	volatile TMC_ControlState requestedState = TMC_ControlState::Shutdown;
	TMC_ControlState postPowerState = TMC_ControlState::NONE;
	MotionMode curMotionMode = MotionMode::stop;
	MotionMode lastMotionMode = MotionMode::stop;
	MotionMode nextMotionMode = MotionMode::stop;

	TMC_StartupType startupType = TMC_StartupType::NONE;

	bool ES_TMCdetected = false; // ES versions are not made anymore and have some critical issues

	volatile bool encoderAligned = false;
	//bool encoderIndexFound = false;
	volatile bool initialized = false; // Init ran once
	volatile bool powerInitialized = false;
	volatile bool adcCalibrated = false;
	bool adcSettingsStored = false;
	volatile bool motorEnabledRequested = false;
	volatile bool encoderIndexHitFlag = false;
	bool zeroEncoderOnIndexHit = false;
	bool fullCalibrationInProgress = false;
	bool phiErestored = false;
	bool encHallRestored = false;
	bool canChangeHwType 	= true; // Allows changing the hardware version by commands
	//int32_t phiEOffsetRestored = 0; //-0x8000 to 0x7fff
	uint8_t powerCheckCounter = 0;
	uint8_t calibrationFailCount = 2;

	int16_t externalEncoderPhieOffset = 0; // PhiE offset for external encoders
#ifdef TIM_TMC
	bool allowExternalEncoder = true;
#else
	bool allowExternalEncoder = false;
#endif

	volatile bool allowStateChange = false;
	bool recalibrationRequired = false;

	uint8_t enc_retry = 0;
	static constexpr uint8_t ENC_RETRY_MAX = 3;

	uint32_t lastStatTime = 0;
	int32_t cached_pos = 0;

	uint8_t spi_buf[5] = {0};

#ifdef COGGING_TABLE_FLASH_START_ADDRESS
	// Cogging Calibration
	Harmonic cogging_harmonics[COGGING_HARMONICS_COUNT];
	bool cogging_enabled = false;
	float cogging_scale = 0.5f;
	float cogging_phase_lead_time = 0.0008f; // Predictive phase-lead time (seconds) calibrated on high-speed passes
	static constexpr float COGGING_LEAD_DEFAULT_S = 0.0008f; // Default when nothing valid is stored
	static constexpr uint16_t COGGING_LEAD_MIN_US = 0;        // Accepted stored range (0 = lead off, for A/B tests)
	static constexpr uint16_t COGGING_LEAD_MAX_US = 2500;     // C28: raised from 1500 (runs #8/#9 measured 1.2-1.8 ms)
	static constexpr float COGGING_LEAD_MAX_S = 0.0025f;
	void saveCoggingParams(); // Persist enable flag, scale and phase lead (C15)
	static constexpr float COGGING_RIPPLE_CORNER_VEL = 0.6f; // Corner speed (0.6 turns/s = 36 RPM) for RL/PI asymptotic ripple model
	uint32_t last_turn_us = 0;
	float last_turn_pos_f = 0.0f;
	float turn_vel_filtered = 0.0f;
	int32_t last_anticogging_torque = 0;
	void saveCoggingTable();
	void clearCoggingTable();

	uint32_t calibStartTime = 0;
	MotionMode prevCalibMode = MotionMode::stop;
	float coggingSpeedP = 0.0f;
	float coggingSpeedI = 0.0f;
	void handleStateCoggingCalibration();
#endif

	uint16_t maxSlewRate = MAX_SLEW_RATE; // in mA/ms
	void measureMaxSlewRate();

	uint16_t tuneFluxI = 0, tuneFluxP = 100;
	int32_t tuneMeasurePeak = 0;
	PhiE lastPidTunePhiE = PhiE::NONE;
	MotionMode lastPidTuneMode = MotionMode::stop;
	TMC4671PIDConf pidTuneNewPids;
	void handleStatePidAutoTune();

	void initAdc(uint16_t mdecA, uint16_t mdecB,uint32_t mclkA,uint32_t mclkB);
	void setPwm(uint8_t val,uint16_t maxcnt,uint8_t bbmL,uint8_t bbmH);// 100MHz/maxcnt+1
	void setPwm(TMC_PwmMode val);// pwm mode
	void setPwmMaxCnt(uint16_t maxcnt);
	void setSvPwm(bool enable);
	void encInit();
	void encoderIndexHit();
	void saveAdcParams();
	void calibFailCb();


// state machine
//	void ABN_init();
//	void AENC_init();

	void handleStateWaitPower();
	void handleStateRunning();
	void handleStateFullCalibration();

	// Calibration helpers
	void applySafeTorque(float torque_cmd);
	float getAbsolutePosition();
	float getWrappedError(float target, float actual);
	float getFilteredPosition();

	// Safety and power-stage helpers
	inline bool isEmergencyActive() const { return emergency || estopTriggered; }
	bool canRunMotor();
	bool enablePowerStageForCalibration(bool requireAdcCalib = true);
	inline int32_t getSafeTorqueLimit() const { return (curLimits.pid_torque_flux > 0) ? (int32_t)curLimits.pid_torque_flux : 30000; }
	inline int16_t clampTorqueFlux(int32_t val) const { int32_t lim = getSafeTorqueLimit(); return (int16_t)clip<int32_t, int32_t>(val, -lim, lim); }
	void disablePowerStage(bool resetEnablePin = true);
	void enterShutdown();
	void enterWaitPower();
	void enterHardError();
	bool isHardwareEnableHigh();
	bool checkHardwareEstop();
	void applyTorqueWithAnticogging(int16_t power, bool highRate4kHz);
	std::atomic<int16_t> baseTorqueCmd{0};
	inline bool isExtEncTorqueLoopActive() { return usingExternalEncoder() && externalEncoderAllowed() && conf.motconf.phiEsource == PhiE::extEncoder && extEncUpdater != nullptr; }

	void encoderInit();
	void errorCallback(const Error &error, bool cleared);
	bool pidAutoTune();

	void replyHardwareVersions(const std::span<const TMC4671HardwareTypeConf>& versions,std::vector<CommandReply>& replies);

	uint32_t initTime = 0;
	bool manualEncAlign = false;
	bool spiActive = false; // Flag for tx interrupt that the transfer was started by this instance


	TMC4671Biquad_conf torqueFilterConf;
	TMC4671BiquadFilters curFilters;
	static constexpr float FLUX_FILTER_FREQ = 350.0f;

	// --- Calibration & External Encoder Timing Variables ---
	
	// Utility: Timer driving the external encoder updater thread. When using an external encoder, 
	// this timer must continue running unaffected to avoid desynchronizing the encoder.
	// Pacing of the calibration is then synchronized to this timer via tick counting.
	// Expected Value: Points to &TIM_TMC (typically htim6, configured with TIM_TMC_ARR) or nullptr.
	TIM_HandleTypeDef* externalEncoderTimer = 
#ifdef TIM_TMC
		&TIM_TMC;
#else
		nullptr;
#endif

	// Utility: Dedicated FreeRTOS helper thread to write external encoder positions to the TMC4671 
	// register 0x1C asynchronously over SPI, keeping long SPI transfers out of the ISR.
	// Expected Value: Valid std::unique_ptr when usingExternalEncoder() is true, or nullptr.
	std::unique_ptr<TMC_ExternalEncoderUpdateThread> extEncUpdater = nullptr;

	// Utility: Timer used for pacing the calibration loops when no external encoder is used.
	// Shared with TIM_USER (MidiMain) and reconfigured dynamically during calibration.
	// Expected Value: Points to &TIM_CALIBRATION (typically htim9) or nullptr if not defined/available.
	TIM_HandleTypeDef* calibTimer = 
#ifdef TIM_CALIBRATION
		&TIM_CALIBRATION;
#else
		nullptr;
#endif

	// Utility: Active tick counter incremented inside the external encoder timer (TIM_TMC) ISR.
	// Used only when calibration pacing is driven by the external encoder timer.
	// Expected Value / Range: Increments from 0 up to (calibTicksTarget - 1).
	volatile uint32_t calibTicksCount = 0;

	// Utility: The target tick threshold from TIM_TMC that corresponds to the requested calibration period.
	// Set to 0 when tick-based pacing is inactive.
	// Expected Value: Typically 1 for fast calibration loops (e.g., 250 us loop / 250 us ARR)
	// and 4 for slow calibration loops (e.g., 1000 us loop / 250 us ARR). Value is 0 when inactive.
	volatile uint32_t calibTicksTarget = 0;

	void setUpExtEncTimer();

	// Configures and starts the calibration hardware timer with the specified period (in microseconds).
	void startCalibTimers(uint32_t period_us);

	// Stops the calibration hardware timer and restores default external encoder timer behavior if needed.
	void stopCalibTimers();

	// Returns the actual calibration period in microseconds based on the active timer pacing source.
	uint32_t getActualCalibPeriod(uint32_t target_period_us);
};



class TMC_1 : public TMC4671 {
public:
	TMC_1() : TMC4671{motor_spi,*motor_spi.getCsPin(0),1} {}

	//const ClassIdentifier getInfo() override;
	static bool isCreatable();
	static ClassIdentifier info;
};

class TMC_2 : public TMC4671 {
public:
	TMC_2() : TMC4671{motor_spi,*motor_spi.getCsPin(1),2} {}

	//const ClassIdentifier getInfo() override;
	static bool isCreatable();
	static ClassIdentifier info;
};
#endif
#endif /* TMC4671_H_ */
