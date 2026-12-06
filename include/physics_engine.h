/*
 * Longxiang Zero-OS — Clean-Room First-Principles Fixed-Point Physics Engine
 * Target: MindMotion MM32SPIN05PF (72 MHz ARM Cortex-M0, 32 KB Flash, 4 KB SRAM)
 *         + Host C11 Digital-Twin Simulator (identical source, zero float)
 *
 * Strictly clean-room C11 using <stdint.h> only.
 * All hot-path math uses 32-bit fixed-point (Q12/Q14/Q15/Q24) and SI milli-units.
 */
#ifndef LONGXIANG_PHYSICS_ENGINE_H
#define LONGXIANG_PHYSICS_ENGINE_H

#include <stdint.h>

/* --- Verified Hardware & Timing Constants (Longxiang V1.8 Board B) --- */
#define PE_SYSCLK_HZ            72000000UL
#define PE_PWM_ARR              576U        /* TIM1 center-aligned period -> 15,625.0 Hz */
#define PE_PWM_MID              288U        /* 50% duty = 0 V differential */
#define PE_PWM_SAFE_MIN         12U         /* Bootstrap recharge floor (>= 667 ns) */
#define PE_PWM_SAFE_MAX         564U        /* Below TIM1 CCR4=565 ADC trigger */
#define PE_FAST_HZ              15625UL     /* dt_fast = 64 us exactly (1/15625 s) */
#define PE_FAST_DT_US           64UL
#define PE_SLOW_DIV             40U         /* 15,625 / 40 = 390.625 Hz */
#define PE_SLOW_DT_US           2560UL      /* TIM2 ARR=2560 @ 1 MHz = 2.560 ms */
#define PE_TIM14_TICK_HZ        358209UL    /* 72 MHz / (200 + 1) = 2.79167 us/tick */
#define PE_DEFAULT_POLE_PAIRS   15U         /* 27S/30P hub wheel */

/* --- Operating Modes --- */
typedef enum {
    PE_MODE_IDLE             = 0U,  /* Disarmed, MOE=0, CCR={0,0,0} */
    PE_MODE_AUTO_ID          = 1U,  /* On-board R, L, Ke self-calibration virtual dyno */
    PE_MODE_TORQUE           = 2U,  /* Direct Iq/Id FOC + active VBUS regen clamp */
    PE_MODE_HAPTIC_IMPEDANCE = 3U,  /* Virtual spring + viscous damper + N-detent ratchet */
    PE_MODE_REACTION_WHEEL   = 4U,  /* 1-DOF coupled IMU + hub-wheel inverted pendulum */
    PE_MODE_SAFETY_FAULT     = 5U   /* Sticky fault latch, zero torque until explicit clear */
} pe_mode_t;

/* --- Sticky Fault Bitmask (uint16_t) --- */
#define PE_FAULT_NONE           0x0000U
#define PE_FAULT_OCP_HW         (1U << 0)   /* PB12 EXTI12 hardware overcurrent latch */
#define PE_FAULT_VBUS_OV        (1U << 1)   /* DC bus overvoltage */
#define PE_FAULT_VBUS_UV        (1U << 2)   /* DC bus undervoltage */
#define PE_FAULT_OVERCURR       (1U << 3)   /* Software phase shunt overcurrent */
#define PE_FAULT_HALL           (1U << 4)   /* Hall disconnect (0b000 or 0b111) */
#define PE_FAULT_IMU_TIMEOUT    (1U << 5)   /* IMU missing/dead/frozen in Reaction Wheel */
#define PE_FAULT_OVERSPEED      (1U << 6)   /* Mechanical overspeed trip */

/* --- Auto-ID Stage Enum --- */
typedef enum {
    PE_AUTOD_IDLE     = 0U,
    PE_AUTOD_ALIGN    = 1U,
    PE_AUTOD_R_LOW    = 2U,
    PE_AUTOD_R_HIGH   = 3U,
    PE_AUTOD_L_HF     = 4U,
    PE_AUTOD_KE_SPIN  = 5U,
    PE_AUTOD_KE_COAST = 6U,
    PE_AUTOD_DONE     = 7U
} pe_autoid_stage_t;

/* --- Engine Configuration (Motor, Shunts, Safety, Gains) --- */
typedef struct {
    /* Motor electromagnetic parameters */
    uint32_t r_mohm;                /* Stator phase resistance [mOhm], default 350 */
    uint32_t l_uh;                  /* Stator phase inductance [uH], default 450 */
    uint32_t ke_uwb;                /* PM electrical flux linkage [uWb = uV*s/rad_e], default 55000 */
    uint16_t pole_pairs;            /* Rotor pole pairs, default 15 (27S/30P) */
    uint16_t foc_bw_rad_s;          /* Current-loop bandwidth [rad/s], default 1500 */

    /* Shunt / VBUS ADC scaling & inverter dead-time */
    int32_t  adc_i_ma_per_lsb_q8;   /* Signed mA per ADC LSB in Q8 (default 4096 = 16.0 mA/LSB) */
    uint32_t adc_vbus_mv_per_lsb_q8;/* mV per ADC LSB in Q8 (default 4096 = 16.0 mV/LSB) */
    uint16_t deadtime_comp_counts;  /* TIM1 CCR counts to cancel 833 ns dead-time (default 7; 0 for ideal sim) */
    uint16_t hall_angle_table[8];   /* Electrical angle [0..65535] center for 3-bit Hall 0..7 */

    /* Protection & regenerative braking thresholds */
    int32_t  i_max_ma;              /* Maximum commanded phase current [mA], default 15000 */
    int32_t  i_trip_ma;             /* Instantaneous SW overcurrent trip [mA], default 25000 */
    uint16_t vbus_uv_mv;            /* Undervoltage fault threshold [mV], default 18000 */
    uint16_t vbus_regen_start_mv;   /* Start tapering regen Iq [mV], default 40000 */
    uint16_t vbus_regen_max_mv;     /* Zero regen Iq ceiling [mV], default 42000 */
    uint16_t vbus_ov_mv;            /* Hard overvoltage fault trip [mV], default 43500 */

    /* Flux observer & IMU AHRS parameters */
    int32_t  obs_omega_lo_mrad_s;   /* Hall->Flux blend start [mrad/s elec], default 25000 (~16 RPM) */
    int32_t  obs_omega_hi_mrad_s;   /* Full sensorless Flux above [mrad/s elec], default 60000 (~38 RPM) */
    uint16_t obs_gamma_rad_s;       /* Flux observer radial gain [rad/s], default 450 */
    uint16_t imu_gyro_scale_q12;    /* mrad/s per gyro LSB in Q12 (default 1091 = +-500 dps) */
    int16_t  imu_pitch_trim_cdeg;   /* Factory pitch trim [0.01 deg], default 0 (board B: 481) */
    int16_t  imu_roll_trim_cdeg;    /* Factory roll trim [0.01 deg], default 0 (board B: 50) */
    uint16_t imu_kp_mrad_s;         /* Mahony proportional gain [mrad/s per rad], default 2000 */
    uint16_t imu_ki_mrad_s2;        /* Mahony integral bias gain [mrad/s^2 per rad], default 50 */
    uint8_t  imu_timeout_ticks;     /* Slow ticks before IMU timeout fault, default 10 (25.6 ms) */
    uint8_t  hall_fault_ticks;      /* Fast ticks of 0b000/0b111 before Hall fault, default 4 (256 us) */
    uint8_t  rw_fall_deg;           /* Reaction-wheel tilt disarm threshold [deg], default 45 */
    int8_t   rw_sign;               /* +1 or -1 depending on IMU Y-axis vs wheel axis, default +1 */
} pe_config_t;

/* --- Sub-Module States (all owned inside pe_engine_t, zero global RAM) --- */
typedef struct {
    int32_t  kp_q10;
    int32_t  ki_dt_q12;
    int32_t  r_mul_q12;
    int32_t  ke_ff_scale;
    int32_t  int_d_q12;
    int32_t  int_q_q12;
    int32_t  id_ma;
    int32_t  iq_ma;
    int32_t  i_alpha_ma;
    int32_t  i_beta_ma;
    int32_t  vd_mv;
    int32_t  vq_mv;
    int32_t  v_alpha_mv;
    int32_t  v_beta_mv;
    int32_t  bemf_q_filt_mv;
    uint16_t vbus_mv;
    uint8_t  sat_flag;
    uint8_t  regen_clamp_active;
} pe_foc_state_t;

typedef struct {
    int32_t  psi_alpha_nwb;
    int32_t  psi_beta_nwb;
    int32_t  v_alpha_prev_mv;
    int32_t  v_beta_prev_mv;
    int32_t  psi_nom_nwb;
    int32_t  psi_s2;
    int32_t  inv_psi_s2_q12;
    int32_t  hall_theta_q8;
    int32_t  hall_dtheta_q8;
    uint32_t ticks_since_edge;
    int32_t  pll_theta_q16;
    int32_t  pll_omega_q16;
    int32_t  omega_e_mrad_s;
    int32_t  omega_m_mrad_s;
    int32_t  mech_turns;
    int32_t  elec_in_rev;
    int32_t  mech_pos_mdeg;
    uint16_t gamma_dt_half_q15;
    uint16_t inv_pp_q15_x2;
    uint16_t theta_e;
    uint16_t theta_flux;
    uint16_t theta_hall;
    uint16_t prev_theta_e;
    uint16_t blend_q15;
    uint8_t  e_shift;
    uint8_t  prev_hall_state;
    uint8_t  hall_bad_cnt;
    int8_t   hall_dir;
    uint8_t  hall_init;
    uint8_t  pad[3];
} pe_flux_state_t;

typedef struct {
    int32_t  q_q24[4];              /* Unit quaternion [w, x, y, z] in Q24 (1.0 = 1<<24) */
    int32_t  err_int_mrad_s[3];     /* Mahony gyro-bias integrator [mrad/s] */
    int32_t  gyro_mrad_s[3];        /* Calibrated body angular rate [mrad/s] */
    int32_t  pitch_mdeg;            /* Pitch around Y [0.001 deg] */
    int32_t  roll_mdeg;             /* Roll around X [0.001 deg] */
    int32_t  yaw_mdeg;              /* Yaw around Z [0.001 deg] */
    int16_t  prev_raw[6];           /* Last raw {ax,ay,az,gx,gy,gz} for freeze detection */
    uint8_t  timeout_cnt;
    uint8_t  freeze_cnt;
    uint8_t  initialized;
    uint8_t  valid;
} pe_ahrs_state_t;

typedef struct {
    int32_t  sum_v;
    int32_t  sum_i;
    int32_t  v1_mv;
    int32_t  i1_ma;
    int32_t  v2_mv;
    int32_t  i2_ma;
    int32_t  v_ctrl_q12;
    int32_t  hf_imax;
    int32_t  hf_imin;
    int32_t  hf_sum_pp;
    int32_t  ke_sum_emf;
    int32_t  ke_sum_omega;
    uint32_t id_r_mohm;
    uint32_t id_l_uh;
    uint32_t id_ke_uwb;
    uint16_t stage_ticks;
    uint16_t sample_cnt;
    uint8_t  stage;
    uint8_t  done;
    uint8_t  pad[2];
} pe_autoid_state_t;

/* --- Complete Physics Engine Instance (target < 600 bytes SRAM) --- */
typedef struct {
    pe_config_t       cfg;
    pe_foc_state_t    foc;
    pe_flux_state_t   flux;
    pe_ahrs_state_t   ahrs;
    pe_autoid_state_t autoid;

    int32_t           cmd_iq_ma;
    int32_t           cmd_id_ma;
    volatile int32_t  rw_iq_target_ma;
    int32_t           haptic_target_mdeg;
    int32_t           haptic_kp_ma_per_deg;
    int32_t           haptic_kd_ma_per_rad_s;
    int32_t           haptic_detent_amp_ma;
    int32_t           rw_k_th_ma_per_deg;
    int32_t           rw_k_w_ma_per_rad_s;
    int32_t           rw_k_wheel_ma_per_rad_s;
    int32_t           active_iq_ref_ma;
    int32_t           active_id_ref_ma;

    volatile uint16_t fault_flags;
    volatile uint16_t slow_fault_req;
    volatile uint8_t  hw_ocp_sticky;
    uint8_t           mode;
    uint8_t           haptic_detent_count;
    uint8_t           pad;
} pe_engine_t;

/* --- Fast Loop (15,625 Hz, TIM1_UP ISR) I/O --- */
typedef struct {
    int16_t  ia_adc_delta;          /* Phase A shunt (ADC CH7/PA7) minus boot zero offset */
    int16_t  ib_adc_delta;          /* Phase B shunt (ADC CH8/PB0) minus boot zero offset */
    int16_t  ibus_adc_delta;        /* DC bus shunt (ADC CH6/PA6) minus boot zero offset */
    uint16_t vbus_adc;              /* Raw 12-bit VBAT ADC (CH4/PA4) */
    uint16_t aux_adc;               /* Optional raw 12-bit aux ADC (CH5/PA5) */
    uint16_t hall_period_ticks;     /* TIM14 ticks @ 2.79167 us (0xFFFF=stalled, 0=internal timer) */
    uint8_t  hall_state;            /* 3-bit Hall code (1..6 valid; 0 or 7 = disconnect fault) */
    uint8_t  hall_edge;             /* 1 if new TIM14 edge captured this tick, else 0 */
    uint8_t  hw_ocp_latched;        /* 1 if PB12 EXTI12 hardware OCP tripped */
    uint8_t  pad;
} pe_fast_in_t;

typedef struct {
    uint16_t ccr[3];                /* TIM1 CCR1, CCR2, CCR3 in [0..576] ({0,0,0} when disarmed) */
    uint16_t fault_flags;           /* Current sticky fault bitmask */
    uint8_t  pwm_enable;            /* 0 = drop TIM1 MOE; 1 = enable outputs if !hw_ocp */
    uint8_t  regen_clamp_active;    /* 1 if VBUS regen braking clamp is actively limiting Iq */
    uint8_t  mode;                  /* Active pe_mode_t */
    uint8_t  pad;
} pe_fast_out_t;

/* --- UART2 / Host Command Packet for Slow Loop --- */
typedef struct {
    int32_t  iq_ref_ma;             /* Torque setpoint (MODE_TORQUE) or haptic target_mdeg (HAPTIC) */
    int32_t  id_ref_ma;             /* D-axis setpoint (MODE_TORQUE, usually 0) */
    int32_t  param_a;               /* Optional: haptic Kp [mA/deg] or RW K_th [mA/deg] */
    int32_t  param_b;               /* Optional: haptic Kd [mA/(rad/s)] or RW K_w [mA/(rad/s)] */
    int32_t  param_c;               /* Optional: haptic detent amp [mA] or RW K_wheel [mA/(rad/s)] */
    uint8_t  mode;                  /* Requested pe_mode_t */
    uint8_t  arm;                   /* 0 = disarm to IDLE, 1 = arm requested mode */
    uint8_t  clear_fault;           /* 1 = explicit fault clear (moves SAFETY_FAULT -> IDLE) */
    uint8_t  update_params;         /* 1 = apply param_a/b/c + detent_count */
    uint8_t  detent_count;          /* Optional: N detents for MODE_HAPTIC_IMPEDANCE */
    uint8_t  pad[3];
} pe_cmd_t;

/* --- Compact Telemetry Snapshot (for DMA1_CH4 UART2 TX & Diagnostics) --- */
typedef struct {
    int32_t  iq_ma;
    int32_t  id_ma;
    int32_t  mech_pos_mdeg;
    uint32_t id_r_mohm;
    uint32_t id_l_uh;
    uint32_t id_ke_uwb;
    int16_t  mech_rpm_x10;          /* Mechanical speed in 0.1 RPM */
    int16_t  pitch_cdeg;            /* Pitch in 0.01 deg (matches UART pitch16*100) */
    int16_t  roll_cdeg;             /* Roll in 0.01 deg */
    int16_t  pitch_q15;             /* Q15 sin(pitch) */
    uint16_t vbus_mv;
    uint16_t elec_angle;            /* 0..65535 = 0..360 deg */
    uint16_t flux_blend_q15;        /* 0 = Hall, 32768 = Sensorless Flux */
    uint16_t fault_flags;
    uint8_t  mode;
    uint8_t  auto_id_done;
    uint8_t  regen_clamp_active;
    uint8_t  imu_valid;
} pe_telemetry_t;

/* --- Slow Loop (390.625 Hz, TIM2 @ 2.560 ms) I/O --- */
typedef struct {
    int16_t  accel[3];              /* Raw 16-bit signed accelerometer {ax, ay, az} */
    int16_t  gyro[3];               /* Raw 16-bit signed gyroscope {gx, gy, gz} */
    uint8_t  imu_valid;             /* 1 if fresh I2C IMU sample, 0 on NACK/timeout */
    uint8_t  cmd_valid;             /* 1 if cmd contains a newly parsed command */
    uint8_t  pad[2];
    pe_cmd_t cmd;
} pe_slow_in_t;

typedef struct {
    int32_t        iq_target_ma;
    int32_t        id_target_ma;
    pe_telemetry_t tlm;
} pe_slow_out_t;

/* =========================================================================
 * Public API
 * ========================================================================= */

/* Initialization & configuration */
void    pe_config_default(pe_config_t *cfg);
void    pe_init(pe_engine_t *eng, const pe_config_t *cfg);
void    pe_recalc_params(pe_engine_t *eng);

/* Real-time loop entry points */
void    pe_fast_tick(pe_engine_t *eng, const pe_fast_in_t *in, pe_fast_out_t *out);
void    pe_slow_tick(pe_engine_t *eng, const pe_slow_in_t *in, pe_slow_out_t *out);

/* Mode, command & safety helpers */
uint8_t pe_set_mode(pe_engine_t *eng, pe_mode_t mode);
void    pe_set_torque_cmd(pe_engine_t *eng, int32_t iq_ref_ma, int32_t id_ref_ma);
void    pe_set_haptic_cmd(pe_engine_t *eng, int32_t target_mdeg,
                          int32_t kp_ma_per_deg, int32_t kd_ma_per_rad_s,
                          uint8_t detent_count, int32_t detent_amp_ma);
void    pe_set_rw_gains(pe_engine_t *eng, int32_t k_th_ma_per_deg,
                        int32_t k_w_ma_per_rad_s, int32_t k_wheel_ma_per_rad_s);
void    pe_latch_hw_ocp(pe_engine_t *eng);
uint8_t pe_clear_faults(pe_engine_t *eng);
void    pe_get_telemetry(const pe_engine_t *eng, pe_telemetry_t *tlm);

/* Clean-room Q15 fixed-point math primitives (foc_q15.c) */
int16_t  pe_sin_q15(uint16_t angle_u16);
int16_t  pe_cos_q15(uint16_t angle_u16);
uint16_t pe_atan2_u16(int32_t y, int32_t x);
uint32_t pe_isqrt_u32(uint32_t x);
uint8_t  pe_hall_from_angle(uint16_t theta_e);

/* Internal module entry points (called by modes_delusional.c, also testable directly) */
void pe_foc_reset(pe_foc_state_t *foc);
void pe_foc_recalc(pe_foc_state_t *foc, const pe_config_t *cfg);
void pe_foc_clarke(int32_t ia_ma, int32_t ib_ma, int32_t *i_alpha, int32_t *i_beta);
void pe_foc_step(pe_foc_state_t *foc, const pe_config_t *cfg,
                 int32_t ia_ma, int32_t ib_ma, uint16_t vbus_mv,
                 uint16_t theta_e, int32_t omega_e_mrad_s,
                 int32_t id_ref_ma, int32_t iq_ref_ma,
                 uint16_t ccr_out[3]);
void pe_foc_svpwm_ab(pe_foc_state_t *foc, const pe_config_t *cfg,
                     int32_t v_alpha_mv, int32_t v_beta_mv,
                     int32_t ia_ma, int32_t ib_ma, uint16_t vbus_mv,
                     uint16_t ccr_out[3]);

void pe_flux_reset(pe_flux_state_t *flux, const pe_config_t *cfg);
void pe_flux_recalc(pe_flux_state_t *flux, const pe_config_t *cfg);
uint8_t pe_flux_step(pe_flux_state_t *flux, const pe_config_t *cfg,
                     int32_t v_alpha_mv, int32_t v_beta_mv,
                     int32_t i_alpha_ma, int32_t i_beta_ma,
                     uint8_t hall_state, uint16_t hall_period_ticks, uint8_t hall_edge);

void pe_ahrs_reset(pe_ahrs_state_t *ahrs);
uint8_t pe_ahrs_step(pe_ahrs_state_t *ahrs, const pe_config_t *cfg,
                     const int16_t accel[3], const int16_t gyro[3], uint8_t imu_valid);

#endif /* LONGXIANG_PHYSICS_ENGINE_H */
