/*
 * Longxiang Zero-OS — Clean-Room Bare-Metal Kernel Entry (Longxiang V1.8 Board B)
 * Target: MindMotion MM32SPIN05PF (72 MHz Cortex-M0, 32 KB Flash, 4 KB SRAM)
 *
 * Boot sequence:
 *   1. 72 MHz HSI72 clock + 2 WS Flash + peripheral gates
 *   2. Fail-safe GPIO (PA8/9/10 LOW, PB13/14/15 HIGH for EG2131 LIN#)
 *   3. Priority-1 PB12 EXTI12 hardware OCP latch
 *   4. TIM1 15,625 Hz center-aligned PWM (MOE=0!) + ADC1 CH4..CH8 hardware trigger
 *   5. 64-sample zero-current shunt offset calibration (with MOE=0)
 *   6. Bit-banged I2C U1 IMU discovery (PB6/PB7 with 9-clock recovery)
 *   7. UART2 115.2k DMA1_CH4 telemetry + command RX parser (incl. PIN_PROBE)
 *   8. Physics engine init (IDLE / disarmed) + TIM2/TIM14/TIM1 IRQ enable
 */
#include <stdint.h>
#include "mm32spin05_regs.h"
#include "board_longxiang_v18.h"
#include "physics_engine.h"

/* Global kernel state (static SRAM footprint tightly bounded) */
static pe_engine_t        g_engine;
static hal_adc_cal_t      g_adc_cal;
static hal_imu_info_t     g_imu_boot_info;
static volatile uint8_t   g_boot_selftest_ok = 0u;

/* Shared snapshots between Priority-2 TIM1_UP ISR, Priority-3 TIM2 ISR, and main */
static volatile uint8_t   g_outer_tick_flag  = 0u;
static volatile uint32_t  g_outer_tick_count = 0u;
static volatile uint16_t  g_last_fault_flags = 0u;
static volatile uint16_t  g_snap_adc[5]; /* CH4, CH5, CH6, CH7, CH8 */

/* Bounded safe bench-crawl & live haptic/audio showcase state (0 at boot -> MOE=0!):
 *   g_demo_mode:
 *     0 = OFF (disarmed unless physics engine arms)
 *     1 = CAL_HALL (2.4s CW+CCW slow sweep -> measures exact g_demo_hall_lut[1..6])
 *     2 = CHIME (0.65s 4-note rising musical arpeggio from motor coils, zero torque)
 *     3 = HAPTIC_KNOB (15-detent 24-deg magnetic crown + crisp acoustic Taptic tick)
 *     4 = VIRTUAL_SPRING (torsion spring returning smoothly to home=0 deg)
 *     5 = IMU_TILT_DRIVE (tilt Board B forward/back -> smooth slow proportional spin)
 */
volatile uint32_t g_bench_crawl_cmd  = 0u;
volatile uint16_t g_bench_crawl_amp  = 48u;
volatile uint16_t g_bench_crawl_step = 12u;
volatile uint16_t g_bench_crawl_ang  = 0u;
volatile uint16_t g_bench_crawl_peak = 0u;
volatile uint8_t  g_bench_crawl_hlog[16];
volatile uint8_t  g_bench_crawl_hlen = 0u;

volatile uint32_t g_demo_ticks_rem   = 0u;    /* Auto-disarm countdown (15,625 Hz) */
volatile uint16_t g_demo_hall_lut[8] = {      /* Live silicon-calibrated stator d-axis angle per Hall 1..6 */
    0u, 17367u, 38430u, 27744u, 60749u, 6135u, 49844u, 0u
};
volatile int32_t  g_demo_step_pos    = 0;     /* Continuous Hall-step position (90 steps = 360 deg) */
volatile uint16_t g_demo_peak_shunt  = 0u;
volatile uint16_t g_demo_click_cnt   = 0u;    /* Detent clicks felt in HAPTIC_KNOB */
volatile uint8_t  g_demo_mode        = 0u;
volatile uint8_t  g_demo_prev_mode   = 0u;
volatile uint8_t  g_demo_prev_hall   = 0u;
volatile uint8_t  g_demo_amp_cap     = 105u;  /* ~3.8 V L-L @ 12V (~4-5 A real phase torque!) */
static uint16_t   g_cal_cw[8];
static uint16_t   g_cal_ccw[8];
static uint8_t    g_cal_cw_seen[8];
static uint8_t    g_cal_ccw_seen[8];
static uint16_t   g_cal_ang          = 0u;
static uint16_t   g_click_ticks      = 0u;
static uint8_t    g_tone_phase       = 0u;
static int32_t    g_detent_idx       = 0;
static int32_t    g_spring_home      = 0;
static volatile int16_t g_imu_pitch_cdeg_live = 0;
static uint32_t   g_arm_ang_q8       = 0u;
static uint32_t   g_arm_elapsed      = 0u;
volatile uint8_t  g_arm_seg          = 0u;

/* Real silicon-proven forward Hall cycle on Board B (PB11, PC14, PA1):
 * 3 -> 2 -> 6 -> 4 -> 5 -> 1 -> 3 (returns +1 fwd, -1 rev, 0 same/invalid) */
static int8_t board_hall_step_delta(uint8_t prev, uint8_t cur)
{
    static const int8_t k_idx[8] = { -1, 5, 1, 0, 3, 4, 2, -1 };
    int8_t ip = k_idx[prev & 7u];
    int8_t ic = k_idx[cur  & 7u];
    if ((ip < 0) || (ic < 0) || (ip == ic)) { return 0; }
    int8_t d = (int8_t)(ic - ip);
    if (d > 3)  { d = (int8_t)(d - 6); }
    if (d < -3) { d = (int8_t)(d + 6); }
    if (d > 1)  { return 1; }
    if (d < -1) { return -1; }
    return d;
}

static void drive_3phase_angle(uint16_t ang, int32_t amp_signed)
{
    if (amp_signed < 0) {
        ang = (uint16_t)(ang + 32768u);
        amp_signed = -amp_signed;
    }
    if (amp_signed > 165) { amp_signed = 165; }
    int32_t sa = pe_sin_q15(ang);
    int32_t sb = pe_sin_q15((uint16_t)(ang - 21845u));
    int32_t sc = pe_sin_q15((uint16_t)(ang + 21845u));
    uint16_t c1 = (uint16_t)(288 + ((sa * amp_signed) >> 15));
    uint16_t c2 = (uint16_t)(288 + ((sb * amp_signed) >> 15));
    uint16_t c3 = (uint16_t)(288 + ((sc * amp_signed) >> 15));
    hal_pwm_set_duty(c1, c2, c3);
    hal_pwm_arm();
}

static uint16_t circular_mid_u16(uint16_t a, uint16_t b)
{
    int16_t diff = (int16_t)(b - a);
    return (uint16_t)(a + (uint16_t)(diff / 2));
}

static inline int32_t abs_i32_local(int32_t v)
{
    return (v < 0) ? -v : v;
}

static uint8_t g_cal_last_h = 0u;

/* Little-endian serialization helpers */
static inline int16_t get_i16_le(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[1] << 8u) | (uint16_t)p[0]);
}

static inline int32_t get_i32_le(const uint8_t *p)
{
    uint32_t v = ((uint32_t)p[0]) |
                 ((uint32_t)p[1] << 8u) |
                 ((uint32_t)p[2] << 16u) |
                 ((uint32_t)p[3] << 24u);
    return (int32_t)v;
}

static inline void put_u16_le(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static inline void put_i16_le(uint8_t *dst, int16_t v)
{
    put_u16_le(dst, (uint16_t)v);
}

static inline void put_u32_le(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

/* =========================================================================
 * Priority-1 ISR Hook (PB12 EXTI12): Propagate HW OCP Latch into Engine
 * (TIM1->BDTR.MOE is already cleared in hardware before this hook runs.)
 * ========================================================================= */
void app_hw_ocp_isr(void)
{
    pe_latch_hw_ocp(&g_engine);
}

/* =========================================================================
 * Priority-2 ISR (15,625 Hz): Inner-Loop FOC + Flux Observer + HW Interlock
 * Strictly zero float helpers, zero blocking I/O.
 * ========================================================================= */
void app_fast_foc_isr(void)
{
    hal_adc_raw_t raw;
    hal_adc_read_all(&raw);

    /* Keep atomic snapshot for on-demand PIN_PROBE telemetry */
    g_snap_adc[0] = raw.ch4_raw;
    g_snap_adc[1] = raw.ch5_raw;
    g_snap_adc[2] = raw.ch6_dc_raw;
    g_snap_adc[3] = raw.ch7_a_raw;
    g_snap_adc[4] = raw.ch8_b_raw;

    uint8_t  hall_state  = 0u;
    uint16_t hall_period = 0xFFFFu;
    uint8_t  hall_edge   = 0u;
    hal_hall_sample(&hall_state, &hall_period, &hall_edge);

    uint8_t hw_ocp = (hal_ocp_is_latched() != 0u || hal_ocp_pin_active_low() != 0u) ? 1u : 0u;

    pe_fast_in_t fin;
    fin.ia_adc_delta      = (int16_t)((int32_t)raw.ch7_a_raw  - (int32_t)g_adc_cal.offset_a);
    fin.ib_adc_delta      = (int16_t)((int32_t)raw.ch8_b_raw  - (int32_t)g_adc_cal.offset_b);
    fin.ibus_adc_delta    = (int16_t)((int32_t)raw.ch6_dc_raw - (int32_t)g_adc_cal.offset_dc);
    fin.vbus_adc          = raw.ch4_raw;
    fin.aux_adc           = raw.ch5_raw;
    fin.hall_period_ticks = hall_period;
    fin.hall_state        = hall_state;
    fin.hall_edge         = hall_edge;
    fin.hw_ocp_latched    = hw_ocp;
    fin.pad               = 0u;

    pe_fast_out_t fout;
    pe_fast_tick(&g_engine, &fin, &fout);
    g_last_fault_flags = fout.fault_flags;

    /* Track continuous Hall step position (90 steps = 360 deg mech) at all times */
    if ((hall_state >= 1u) && (hall_state <= 6u)) {
        if (g_demo_prev_hall == 0u) {
            g_demo_prev_hall = hall_state;
        } else if (hall_state != g_demo_prev_hall) {
            g_demo_step_pos += (int32_t)board_hall_step_delta(g_demo_prev_hall, hall_state);
            g_demo_prev_hall = hall_state;
        }
    }

    /* Optional live haptic / acoustic / Hall-cal showcase (0 at boot -> MOE=0;
     * bounded by auto-disarm timer, PB12 HW OCP, and 980-LSB shunt guard). */
    uint8_t dm = g_demo_mode;
    if ((dm != 0u) && (g_boot_selftest_ok != 0u) &&
        (hal_ocp_is_latched() == 0u) && (hal_ocp_pin_active_low() == 0u)) {
        int16_t da = fin.ia_adc_delta;
        int16_t db = fin.ib_adc_delta;
        uint16_t ada = (uint16_t)((da < 0) ? -da : da);
        uint16_t adb = (uint16_t)((db < 0) ? -db : db);
        uint16_t pk  = (ada > adb) ? ada : adb;
        if (pk > g_demo_peak_shunt) { g_demo_peak_shunt = pk; }

        if (dm != g_demo_prev_mode) {
            g_demo_prev_mode  = dm;
            g_demo_peak_shunt = 0u;
            g_click_ticks     = 0u;
            g_tone_phase      = 0u;
            if (dm == 1u) {
                /* 2.8s CW+CCW auto-Hall alignment sweep */
                for (uint8_t k = 0u; k < 8u; k++) {
                    g_cal_cw_seen[k]  = 0u;
                    g_cal_ccw_seen[k] = 0u;
                }
                g_cal_ang        = 0u;
                g_cal_last_h     = hall_state;
                g_demo_ticks_rem = 44000UL;
            } else if (dm == 2u) {
                /* 0.64s 4-note rising chime (C5-E5-G5-C6) */
                g_demo_ticks_rem = 10000UL;
            } else if (dm == 6u) {
                /* 9.5s silky minimum-jerk S-curve robot-arm choreography (+90 -> -90 -> 0 deg):
                 * Starts from live rotor angle g_demo_hall_lut[hall_state] with 0.25s soft ramp! */
                uint16_t start_ang = ((hall_state >= 1u) && (hall_state <= 6u)) ? g_demo_hall_lut[hall_state] : 0u;
                g_arm_ang_q8     = ((uint32_t)start_ang) << 8;
                g_arm_elapsed    = 0UL;
                g_arm_seg        = 0u;
                g_demo_ticks_rem = 148000UL; /* 9.47 s total */
            } else if (dm == 7u) {
                /* 16.5s QDD Actuator Showreel (boot symphony -> slow +90 -> 3x30 snap-index+chirps
                 * -> fast back-EMF-FF -270/+270 whips -> silky -180 return to 0.0 -> victory chime!) */
                uint16_t start_ang = ((hall_state >= 1u) && (hall_state <= 6u)) ? g_demo_hall_lut[hall_state] : 0u;
                g_arm_ang_q8     = ((uint32_t)start_ang) << 8;
                g_arm_elapsed    = 0UL;
                g_arm_seg        = 0u;
                g_demo_ticks_rem = 258000UL; /* 16.51 s total */
            } else {
                /* 20.0s bounded interactive haptic / spring / tilt window */
                g_demo_ticks_rem = 312500UL;
                g_spring_home    = g_demo_step_pos;
                g_detent_idx     = (g_demo_step_pos >= 0) ? ((g_demo_step_pos + 3) / 6) : ((g_demo_step_pos - 3) / 6);
                g_demo_click_cnt = 0u;
            }
        }

        /* Note: MOE=0->1 shifts shunt op-amp baseline ~820 counts (2850->2030 mid-rail),
         * so pk_trip=1850 corresponds to ~1030 counts real phase current (~12-15A),
         * while hardware PB12 EXTI12 OCP remains active at Priority 1 at all times. */
        if ((g_demo_ticks_rem == 0UL) || (pk > 1850u)) {
            g_demo_mode      = 0u;
            g_demo_prev_mode = 0u;
            hal_pwm_disarm();
            return;
        }
        g_demo_ticks_rem--;

        uint8_t cap = g_demo_amp_cap;
        if (cap > 160u) { cap = 160u; }

        if (dm == 1u) {
            /* CAL_HALL: first half (22000 ticks) CW +10/tick (~3.3 elec rev), second half CCW */
            uint8_t is_cw = (g_demo_ticks_rem > 22000UL) ? 1u : 0u;
            if (is_cw != 0u) {
                g_cal_ang = (uint16_t)(g_cal_ang + 10u);
            } else {
                g_cal_ang = (uint16_t)(g_cal_ang - 10u);
            }
            if ((hall_state >= 1u) && (hall_state <= 6u)) {
                if ((g_cal_last_h >= 1u) && (g_cal_last_h <= 6u) && (hall_state != g_cal_last_h)) {
                    /* Exact exit edge of g_cal_last_h: CW_exit = center+30+lag, CCW_exit = center-30-lag */
                    if ((is_cw != 0u) && (g_demo_ticks_rem < 38000UL)) {
                        g_cal_cw[g_cal_last_h]      = g_cal_ang;
                        g_cal_cw_seen[g_cal_last_h] = 1u;
                    } else if ((is_cw == 0u) && (g_demo_ticks_rem < 16000UL)) {
                        g_cal_ccw[g_cal_last_h]      = g_cal_ang;
                        g_cal_ccw_seen[g_cal_last_h] = 1u;
                    }
                }
                g_cal_last_h = hall_state;
            }
            if (g_demo_ticks_rem == 0UL) {
                for (uint8_t h = 1u; h <= 6u; h++) {
                    if ((g_cal_cw_seen[h] != 0u) && (g_cal_ccw_seen[h] != 0u)) {
                        g_demo_hall_lut[h] = circular_mid_u16(g_cal_cw[h], g_cal_ccw[h]);
                    }
                }
                g_demo_mode      = 0u;
                g_demo_prev_mode = 0u;
                hal_pwm_disarm();
                return;
            }
            drive_3phase_angle(g_cal_ang, 44);
            return;
        } else if (dm == 2u) {
            /* CHIME: pure d-axis 4-note rising chord (zero torque -> wheel stays still!) */
            static const uint8_t k_half_per[4] = { 15u, 12u, 10u, 7u }; /* ~521, 651, 781, 1116 Hz */
            uint32_t elapsed = 10000UL - g_demo_ticks_rem;
            uint32_t note    = elapsed / 2500UL;
            if (note > 3UL) { note = 3UL; }
            uint8_t hp = k_half_per[note];
            g_tone_phase++;
            if (g_tone_phase >= (uint8_t)(hp * 2u)) { g_tone_phase = 0u; }
            int32_t tone_amp = (g_tone_phase < hp) ? 20 : -20;
            uint16_t d_ang = ((hall_state >= 1u) && (hall_state <= 6u)) ? g_demo_hall_lut[hall_state] : 0u;
            drive_3phase_angle(d_ang, tone_amp);
            return;
        } else if ((dm == 3u) || (dm == 4u)) {
            /* HAPTIC_KNOB (15 detents @ 24 deg + acoustic Taptic tick) or VIRTUAL_SPRING */
            uint16_t d_ang = ((hall_state >= 1u) && (hall_state <= 6u)) ? g_demo_hall_lut[hall_state] : 0u;
            int32_t err_steps;
            if (dm == 3u) {
                int32_t target_step = g_detent_idx * 6;
                err_steps = g_demo_step_pos - target_step;
                if (err_steps > 3) {
                    g_detent_idx++;
                    g_demo_click_cnt++;
                    g_click_ticks = 260u; /* ~16.6 ms crisp 1.1 kHz Taptic click! */
                    err_steps = g_demo_step_pos - (g_detent_idx * 6);
                } else if (err_steps < -3) {
                    g_detent_idx--;
                    g_demo_click_cnt++;
                    g_click_ticks = 260u;
                    err_steps = g_demo_step_pos - (g_detent_idx * 6);
                }
            } else {
                err_steps = g_demo_step_pos - g_spring_home;
            }

            if (g_click_ticks > 0u) {
                /* Crisp d-axis Taptic click pulse (~1.1 kHz, 16 ms) */
                g_click_ticks--;
                int32_t click_v = ((g_click_ticks & 8u) != 0u) ? 55 : -55;
                drive_3phase_angle(d_ang, click_v);
                return;
            }

            if (err_steps == 0) {
                /* Velvety smooth magnetic detent / home center hold (zero chatter) */
                drive_3phase_angle(d_ang, (dm == 3u) ? 48 : 36);
            } else {
                /* True Q-axis restoring torque (+/-90 deg electrical) */
                int32_t mag = (dm == 3u) ? (42 + (abs_i32_local(err_steps) * 24))
                                         : (38 + (abs_i32_local(err_steps) * 14));
                if (mag > (int32_t)cap) { mag = (int32_t)cap; }
                uint16_t q_ang = (err_steps > 0) ? (uint16_t)(d_ang - 16384u)
                                                 : (uint16_t)(d_ang + 16384u);
                drive_3phase_angle(q_ang, mag);
            }
            return;
        } else if (dm == 5u) {
            /* IMU_TILT_DRIVE: tilt Board B past +/-5 deg -> smooth slow proportional spin */
            int32_t p_deg = (int32_t)g_imu_pitch_cdeg_live / 100;
            if ((p_deg > -5) && (p_deg < 5)) {
                hal_pwm_disarm();
                return;
            }
            int32_t spd = (p_deg > 0) ? (p_deg - 4) : (p_deg + 4);
            if (spd > 20)  { spd = 20; }
            if (spd < -20) { spd = -20; }
            g_cal_ang = (uint16_t)(g_cal_ang + (uint16_t)((int16_t)spd));
            drive_3phase_angle(g_cal_ang, 44);
            return;
        } else if (dm == 6u) {
            /* ROBOT_ARM: silky C2 minimum-jerk cosine S-curve choreography:
             *   0.00..0.26s (4000):  soft ramp amp 0 -> cap at current rotor angle (zero clunk!)
             *   0.26..2.46s (34375): smooth +90 deg CW S-curve
             *   2.46..3.06s (9375):  velvety hold at +90 deg
             *   3.06..6.46s (53125): smooth -180 deg CCW S-curve (+90 -> -90 deg)
             *   6.46..7.06s (9375):  velvety hold at -90 deg
             *   7.06..9.26s (34375): smooth +90 deg CW S-curve back to exact 0.0 deg home
             *   9.26..9.47s (3375):  soft ramp amp cap -> 0 -> clean disarm (zero clunk!) */
            uint32_t t = g_arm_elapsed++;
            int32_t amp_now = (int32_t)cap;
            if (t < 4000UL) {
                g_arm_seg = 1u;
                amp_now = (int32_t)(((uint32_t)cap * t) / 4000UL);
            } else if (t < 38375UL) {
                g_arm_seg = 2u;
                uint32_t u = t - 4000UL;
                uint16_t phi = (uint16_t)(((u << 12) / 34375UL) << 4);
                int32_t bell = (32767 - (int32_t)pe_cos_q15(phi)) >> 1; /* 0..32767 C2 bell */
                g_arm_ang_q8 += (uint32_t)((3660L * bell) >> 15);
            } else if (t < 47750UL) {
                g_arm_seg = 3u;
            } else if (t < 100875UL) {
                g_arm_seg = 4u;
                uint32_t u = t - 47750UL;
                uint16_t phi = (uint16_t)(((u << 12) / 53125UL) << 4);
                int32_t bell = (32767 - (int32_t)pe_cos_q15(phi)) >> 1;
                g_arm_ang_q8 -= (uint32_t)((4737L * bell) >> 15);
            } else if (t < 110250UL) {
                g_arm_seg = 5u;
            } else if (t < 144625UL) {
                g_arm_seg = 6u;
                uint32_t u = t - 110250UL;
                uint16_t phi = (uint16_t)(((u << 12) / 34375UL) << 4);
                int32_t bell = (32767 - (int32_t)pe_cos_q15(phi)) >> 1;
                g_arm_ang_q8 += (uint32_t)((3660L * bell) >> 15);
            } else {
                g_arm_seg = 7u;
                uint32_t rem_r = (t < 148000UL) ? (148000UL - t) : 0UL;
                amp_now = (int32_t)(((uint32_t)cap * rem_r) / 3375UL);
            }
            drive_3phase_angle((uint16_t)(g_arm_ang_q8 >> 8), amp_now);
            return;
        } else if (dm == 7u) {
            /* QDD_SHOWREEL: 16.5s camera-ready robotic actuator showreel (net displacement = 0.00 deg!)
             * Uses table-driven C2 minimum-jerk S-curves + back-EMF feed-forward + copper-coil chimes. */
            typedef struct {
                uint32_t dur;      /* Segment length in 15,625 Hz ticks */
                int16_t  vp_q8;    /* Signed peak speed (Q8 angle/tick); 0 = hold/ramp/chime */
                uint8_t  kind;     /* 0=chime_up, 1=ramp_in, 2=move, 3=hold, 4=chirp, 5=chime_dn, 6=ramp_out */
                uint8_t  ff_boost; /* Peak back-EMF feed-forward amp boost added to base 76 */
            } qdd_seg_t;
            static const qdd_seg_t k_reel[] = {
                { 14000UL,     0, 0u,  0u }, /* 0.90s Act 1: 5-note sci-fi coil boot symphony (C5-E5-G5-B5-C6) */
                {  4000UL,     0, 1u,  0u }, /* 0.26s Soft magnetic lock-in (zero clunk) */
                { 34375UL,  3660, 2u, 14u }, /* 2.20s Act 2: Ultra-slow +90 deg surgical glide (13.6 RPM) */
                {  5000UL,     0, 3u,  0u }, /* 0.32s Velvety hold */
                {   450UL,     0, 4u,  0u }, /* 0.03s Acoustic LOCK chirp */
                {  5625UL,  7456, 2u, 48u }, /* 0.36s Act 3a: Crisp +30 deg QDD snap-index */
                {   360UL,     0, 4u,  0u }, /* 0.02s Taptic tick */
                {  3200UL,     0, 3u,  0u }, /* 0.20s Crisp stop */
                {  5625UL,  7456, 2u, 48u }, /* 0.36s Act 3b: Crisp +30 deg QDD snap-index */
                {   360UL,     0, 4u,  0u }, /* 0.02s Taptic tick */
                {  3200UL,     0, 3u,  0u }, /* 0.20s Crisp stop */
                {  5625UL,  7456, 2u, 48u }, /* 0.36s Act 3c: Crisp +30 deg QDD snap-index (+180 total) */
                {   360UL,     0, 4u,  0u }, /* 0.02s Taptic tick */
                {  6500UL,     0, 3u,  0u }, /* 0.42s Pause before dynamic whip */
                { 45312UL, -8327, 2u, 72u }, /* 2.90s Act 4a: Fast back-EMF-FF -270 deg whip (31 RPM!) */
                {  5500UL,     0, 3u,  0u }, /* 0.35s Crisp brake & hold */
                {   450UL,     0, 4u,  0u }, /* 0.03s Acoustic chirp */
                { 45312UL,  8327, 2u, 72u }, /* 2.90s Act 4b: Fast back-EMF-FF +270 deg whip back! */
                {  6500UL,     0, 3u,  0u }, /* 0.42s Crisp brake & hold */
                { 43750UL, -5752, 2u, 28u }, /* 2.80s Act 5: Silky -180 deg return to exact 0.0 deg home */
                {  4500UL,     0, 3u,  0u }, /* 0.29s Home hold */
                {  3500UL,     0, 6u,  0u }, /* 0.22s Soft ramp-down to 0 (zero clunk) */
                { 10500UL,     0, 5u,  0u }, /* 0.67s Act 6: 3-note futuristic victory chime -> MOE OFF */
            };
            const uint8_t n_seg = (uint8_t)(sizeof(k_reel) / sizeof(k_reel[0]));
            if (g_arm_seg >= n_seg) {
                g_demo_mode      = 0u;
                g_demo_prev_mode = 0u;
                hal_pwm_disarm();
                return;
            }
            const qdd_seg_t *s = &k_reel[g_arm_seg];
            uint32_t u = g_arm_elapsed++;
            if (g_arm_elapsed >= s->dur) {
                g_arm_elapsed = 0UL;
                g_arm_seg++;
            }
            uint16_t cur_ang = (uint16_t)(g_arm_ang_q8 >> 8);
            int32_t  base_a  = 76;
            if (s->kind == 0u) {
                /* 5-note rising sci-fi melody: C5, E5, G5, B5, C6 (~521, 651, 781, 976, 1116 Hz) */
                static const uint8_t k_up[5] = { 15u, 12u, 10u, 8u, 7u };
                uint32_t idx = u / 2800UL;
                if (idx > 4UL) { idx = 4UL; }
                uint8_t hp = k_up[idx];
                g_tone_phase++;
                if (g_tone_phase >= (uint8_t)(hp * 2u)) { g_tone_phase = 0u; }
                drive_3phase_angle(cur_ang, (g_tone_phase < hp) ? 44 : -44);
            } else if (s->kind == 1u) {
                int32_t a = (int32_t)(((uint32_t)base_a * u) / s->dur);
                drive_3phase_angle(cur_ang, a);
            } else if (s->kind == 2u) {
                uint16_t phi = (uint16_t)(((u << 12) / s->dur) << 4);
                int32_t bell = (32767 - (int32_t)pe_cos_q15(phi)) >> 1;
                int32_t step_q8 = ((int32_t)s->vp_q8 * bell) >> 15;
                g_arm_ang_q8 = (uint32_t)((int32_t)g_arm_ang_q8 + step_q8);
                int32_t a = base_a + (((int32_t)s->ff_boost * bell) >> 15);
                drive_3phase_angle((uint16_t)(g_arm_ang_q8 >> 8), a);
            } else if (s->kind == 3u) {
                drive_3phase_angle(cur_ang, base_a);
            } else if (s->kind == 4u) {
                /* Crisp 1.3 kHz acoustic Taptic lock chirp on d-axis */
                int32_t a = ((u & 6u) < 3u) ? 56 : -56;
                drive_3phase_angle(cur_ang, a);
            } else if (s->kind == 5u) {
                /* 3-note descending victory chime: G5 -> E5 -> C5 */
                static const uint8_t k_dn[3] = { 10u, 12u, 15u };
                uint32_t idx = u / 3500UL;
                if (idx > 2UL) { idx = 2UL; }
                uint8_t hp = k_dn[idx];
                g_tone_phase++;
                if (g_tone_phase >= (uint8_t)(hp * 2u)) { g_tone_phase = 0u; }
                drive_3phase_angle(cur_ang, (g_tone_phase < hp) ? 44 : -44);
            } else {
                uint32_t rem_r = (u < s->dur) ? (s->dur - u) : 0UL;
                int32_t a = (int32_t)(((uint32_t)base_a * rem_r) / s->dur);
                drive_3phase_angle(cur_ang, a);
            }
            return;
        }
    } else if (dm == 0u) {
        g_demo_prev_mode = 0u;
    }

    /* Optional bounded SWD bench-crawl override (only when explicitly triggered,
     * never at power-on; auto-disarms on countdown, PB12 OCP, or >900 LSB shunt). */
    uint32_t ccmd = g_bench_crawl_cmd;
    if (((ccmd & 0xFFFF0000UL) == 0xC0010000UL) && (g_boot_selftest_ok != 0u) &&
        (hal_ocp_is_latched() == 0u) && (hal_ocp_pin_active_low() == 0u)) {
        uint32_t rem = ccmd & 0xFFFFUL;
        int16_t da = fin.ia_adc_delta;
        int16_t db = fin.ib_adc_delta;
        uint16_t ada = (uint16_t)((da < 0) ? -da : da);
        uint16_t adb = (uint16_t)((db < 0) ? -db : db);
        uint16_t pk  = (ada > adb) ? ada : adb;
        if (pk > g_bench_crawl_peak) { g_bench_crawl_peak = pk; }
        if (rem > 62500UL) { rem = 62500UL; } /* Hard 4.0 s ceiling */
        if ((rem == 0UL) || (pk > 900u)) {
            g_bench_crawl_cmd = 0u;
            hal_pwm_disarm();
        } else {
            uint16_t amp = g_bench_crawl_amp;
            if (amp > 120u) { amp = 120u; } /* Hard ~41% duty (~4.3 V L-L @ 12 V) ceiling */
            uint16_t stp = g_bench_crawl_step;
            if (stp > 24u) { stp = 24u; }   /* Hard ~22 RPM slow-spin ceiling */
            uint16_t ang = (uint16_t)(g_bench_crawl_ang + stp);
            g_bench_crawl_ang = ang;
            int32_t sa = pe_sin_q15(ang);
            int32_t sb = pe_sin_q15((uint16_t)(ang - 21845u));
            int32_t sc = pe_sin_q15((uint16_t)(ang + 21845u));
            uint16_t c1 = (uint16_t)(288 + ((sa * (int32_t)amp) >> 15));
            uint16_t c2 = (uint16_t)(288 + ((sb * (int32_t)amp) >> 15));
            uint16_t c3 = (uint16_t)(288 + ((sc * (int32_t)amp) >> 15));
            if (g_bench_crawl_hlen < 16u) {
                if ((g_bench_crawl_hlen == 0u) || (g_bench_crawl_hlog[g_bench_crawl_hlen - 1u] != hall_state)) {
                    g_bench_crawl_hlog[g_bench_crawl_hlen++] = hall_state;
                }
            }
            rem--;
            g_bench_crawl_cmd = (rem > 0UL) ? (0xC0010000UL | rem) : 0u;
            hal_pwm_set_duty(c1, c2, c3);
            hal_pwm_arm();
        }
        return;
    }

    /* Final fail-safe gate: MOE may only assert when self-test passed,
     * physics engine requests enable, and hardware OCP is completely clear. */
    if ((fout.pwm_enable != 0u) && (g_boot_selftest_ok != 0u) &&
        (hal_ocp_is_latched() == 0u) && (hal_ocp_pin_active_low() == 0u)) {
        hal_pwm_set_duty(fout.ccr[0], fout.ccr[1], fout.ccr[2]);
        hal_pwm_arm();
    } else {
        hal_pwm_disarm();
    }
}

/* =========================================================================
 * Priority-3 ISR (390.625 Hz): Signals Main Loop Outer Tick
 * ========================================================================= */
void app_outer_loop_isr(void)
{
    g_outer_tick_flag = 1u;
    g_outer_tick_count++;
}

/* =========================================================================
 * UART2 Command Processing & Telemetry Framing (Main Loop Context)
 * ========================================================================= */
static void send_ack(uint8_t cmd_id, uint8_t status)
{
    uint8_t ack[2];
    ack[0] = cmd_id;
    ack[1] = status;
    (void)hal_uart2_send_frame(FRAME_TX_ACK, ack, 2u);
}

static inline int16_t clamp_i16(int32_t v)
{
    if (v > 32767)  { return 32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

static void send_telemetry_frame(const pe_telemetry_t *tlm)
{
    /* 28-byte compact binary telemetry payload (total wire frame = 34 bytes) */
    uint8_t buf[28];
    buf[0] = tlm->mode;
    buf[1] = (uint8_t)((hal_pwm_is_armed()      ? 0x01u : 0x00u) |
                       (tlm->imu_valid          ? 0x02u : 0x00u) |
                       (tlm->regen_clamp_active ? 0x04u : 0x00u) |
                       (tlm->auto_id_done       ? 0x08u : 0x00u) |
                       (g_boot_selftest_ok      ? 0x10u : 0x00u) |
                       (hal_ocp_is_latched()    ? 0x20u : 0x00u));
    put_u16_le(&buf[2],  tlm->fault_flags);
    put_u16_le(&buf[4],  tlm->vbus_mv);
    put_i16_le(&buf[6],  clamp_i16(tlm->iq_ma));
    put_i16_le(&buf[8],  clamp_i16(tlm->id_ma));
    put_u16_le(&buf[10], tlm->elec_angle);
    put_i16_le(&buf[12], tlm->mech_rpm_x10);
    put_i16_le(&buf[14], tlm->pitch_cdeg);
    put_i16_le(&buf[16], tlm->roll_cdeg);
    put_u16_le(&buf[18], tlm->flux_blend_q15);
    put_u16_le(&buf[20], (uint16_t)tlm->id_r_mohm);
    put_u16_le(&buf[22], (uint16_t)tlm->id_l_uh);
    put_u32_le(&buf[24], tlm->id_ke_uwb);

    (void)hal_uart2_send_frame(FRAME_TX_TELEMETRY, buf, (uint8_t)sizeof(buf));
}

static void snapshot_adc_atomic(hal_adc_raw_t *out)
{
    uint32_t primask = cpu_irq_save();
    out->ch4_raw    = g_snap_adc[0];
    out->ch5_raw    = g_snap_adc[1];
    out->ch6_dc_raw = g_snap_adc[2];
    out->ch7_a_raw  = g_snap_adc[3];
    out->ch8_b_raw  = g_snap_adc[4];
    cpu_irq_restore(primask);
}

static void handle_uart_cmd(const hal_uart_cmd_t *ucmd,
                            pe_cmd_t *pending_cmd, uint8_t *cmd_valid,
                            uint8_t *pin_probe_pending)
{
    switch (ucmd->cmd_id) {
    case CMD_SET_MODE:
        if (ucmd->len >= 6u) {
            pending_cmd->mode          = ucmd->payload[0];
            pending_cmd->arm           = (ucmd->payload[1] != 0u) ? 1u : 0u;
            pending_cmd->clear_fault   = 0u;
            pending_cmd->update_params = 0u;
            if (ucmd->len >= 10u) {
                pending_cmd->iq_ref_ma = get_i32_le(&ucmd->payload[2]);
                pending_cmd->id_ref_ma = get_i32_le(&ucmd->payload[6]);
            } else {
                pending_cmd->iq_ref_ma = (int32_t)get_i16_le(&ucmd->payload[2]);
                pending_cmd->id_ref_ma = (int32_t)get_i16_le(&ucmd->payload[4]);
            }
            *cmd_valid = 1u;
            send_ack(ucmd->cmd_id, 1u);
        }
        break;

    case CMD_DISARM_CLEAR_FAULT:
        if ((ucmd->len >= 1u) && (ucmd->payload[0] == CMD_CLEAR_FAULT_MAGIC)) {
            /* Mask TIM1_UP synchronously (with DSB+ISB) so fast ISR cannot
             * re-arm MOE while disarming and clearing sticky fault state. */
            uint8_t ocp_ok = 0u;
            nvic_disable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
            hal_pwm_disarm();

            /* Brief PRIMASK critical section ensures a concurrent Prio-1
             * PB12 EXTI12 trip can never be overwritten by pe_clear_faults(). */
            uint32_t primask = cpu_irq_save();
            ocp_ok = hal_ocp_try_clear_latch();
            if (ocp_ok != 0u) {
                (void)pe_clear_faults(&g_engine);
            } else {
                pe_latch_hw_ocp(&g_engine);
            }
            cpu_irq_restore(primask);
            nvic_enable_irq(IRQ_TIM1_BRK_UP_TRG_COM);

            /* Discard any queued pre-disarm setpoint and stay in safe IDLE */
            pending_cmd->mode          = (uint8_t)PE_MODE_IDLE;
            pending_cmd->arm           = 0u;
            pending_cmd->clear_fault   = 0u;
            pending_cmd->update_params = 0u;
            pending_cmd->iq_ref_ma     = 0;
            pending_cmd->id_ref_ma     = 0;
            *cmd_valid = 0u;
            send_ack(ucmd->cmd_id, ocp_ok);
        } else {
            send_ack(ucmd->cmd_id, 0u);
        }
        break;

    case CMD_SET_HAPTIC_PARAMS:
        if (ucmd->len >= 8u) {
            int32_t  pa     = (int32_t)get_i16_le(&ucmd->payload[0]);
            int32_t  pb     = (int32_t)get_i16_le(&ucmd->payload[2]);
            int32_t  pc     = (int32_t)get_i16_le(&ucmd->payload[4]);
            uint8_t  detent = ucmd->payload[6];
            uint8_t  target_mode = ucmd->payload[7];
            nvic_disable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
            if (target_mode == (uint8_t)PE_MODE_HAPTIC_IMPEDANCE) {
                pe_set_haptic_cmd(&g_engine, g_engine.haptic_target_mdeg,
                                  pa, pb, detent, pc);
                send_ack(ucmd->cmd_id, 1u);
            } else if (target_mode == (uint8_t)PE_MODE_REACTION_WHEEL) {
                pe_set_rw_gains(&g_engine, pa, pb, pc);
                send_ack(ucmd->cmd_id, 1u);
            } else {
                send_ack(ucmd->cmd_id, 0u);
            }
            nvic_enable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
        }
        break;

    case CMD_SELECT_HALL3_PIN:
        if ((ucmd->len >= 1u) && (ucmd->payload[0] <= (uint8_t)HALL3_PIN_PD3)) {
            hal_hall_set_third_pin((hal_hall3_pin_t)ucmd->payload[0]);
            send_ack(ucmd->cmd_id, 1u);
        } else {
            send_ack(ucmd->cmd_id, 0u);
        }
        break;

    case CMD_PIN_PROBE:
        *pin_probe_pending = 1u;
        break;

    case CMD_RECAL_SHUNTS:
        nvic_disable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
        if (hal_pwm_is_armed() == 0u) {
            g_boot_selftest_ok = hal_adc_calibrate_shunts(&g_adc_cal);
            send_ack(ucmd->cmd_id, g_boot_selftest_ok);
        } else {
            send_ack(ucmd->cmd_id, 0u);
        }
        nvic_clear_pending(IRQ_TIM1_BRK_UP_TRG_COM);
        nvic_enable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
        break;

    default:
        send_ack(ucmd->cmd_id, 0u);
        break;
    }
}

/* =========================================================================
 * Main Kernel Entry Point
 * ========================================================================= */
int main(void)
{
    /* 1. Silicon clock tree & fail-safe GPIO (inverter OFF, SWD untouched) */
    hal_clock_init_72mhz();
    hal_gpio_init();

    /* 2. Priority-1 PB12 hardware OCP latch before enabling any timer */
    hal_ocp_init();

    /* 3. TIM1 15,625 Hz center-aligned (MOE=0!) + ADC1 CH4..CH8 hardware trig */
    hal_pwm_adc_init();

    /* 3b. Wait ~128 ms (2000 PWM/ADC cycles) for 5V shunt op-amps to settle on cold 12V/24V boot */
    for (uint32_t settle = 0u; settle < 2000u; settle++) {
        ADC1->ADSTA = ADC_ADSTA_ADIF;
        uint32_t wt = 20000u;
        while (((ADC1->ADSTA & ADC_ADSTA_ADIF) == 0u) && (--wt != 0u)) { }
    }

    /* 4. Boot zero-current shunt calibration while bridge is guaranteed OFF */
    g_boot_selftest_ok = hal_adc_calibrate_shunts(&g_adc_cal);

    /* 5. Bit-banged I2C U1 IMU discovery (PB6/PB7 + 9-clock recovery) */
    (void)hal_imu_init(&g_imu_boot_info);

    /* 6. TIM14 Hall timer, TIM2 390.625 Hz outer tick, UART2 115.2k DMA link */
    hal_timers_init();
    hal_uart2_init();

    /* 7. Initialize physics engine in safe IDLE mode with Board B trim */
    pe_config_t cfg;
    pe_config_default(&cfg);
    cfg.imu_pitch_trim_cdeg = 0;    /* Raw geometric PCB horizon (factory hoverboard frame trim was +4.81/+0.50 deg) */
    cfg.imu_roll_trim_cdeg  = 0;
    cfg.adc_vbus_mv_per_lsb_q8 = 6250u; /* Live 24.0V silicon cal on PA4: raw=983 -> 24.414 mV/LSB (30.3:1 divider) */
    cfg.vbus_uv_mv          = 9500u; /* Supports both 12V bench single-supply and 24V/36V battery cleanly */
    pe_init(&g_engine, &cfg);

    /* 8. Enable TIM1_UP (Prio 2) & TIM2 (Prio 3) IRQs and global interrupts */
    hal_enable_control_irqs();
    cpu_enable_irq();

    /* Main deterministic service loop */
    pe_cmd_t  pending_cmd;
    uint8_t   cmd_valid         = 0u;
    uint8_t   pin_probe_pending = 0u;
    uint8_t   tlm_divider       = 0u;

    pending_cmd.iq_ref_ma     = 0;
    pending_cmd.id_ref_ma     = 0;
    pending_cmd.param_a       = 0;
    pending_cmd.param_b       = 0;
    pending_cmd.param_c       = 0;
    pending_cmd.mode          = (uint8_t)PE_MODE_IDLE;
    pending_cmd.arm           = 0u;
    pending_cmd.clear_fault   = 0u;
    pending_cmd.update_params = 0u;
    pending_cmd.detent_count  = 0u;

    for (;;) {
        /* Drain incoming framed commands in strict FIFO order: stop once
         * pending_cmd holds an unconsumed slow-loop command so back-to-back
         * UART frames never overwrite each other before pe_slow_tick(). */
        hal_uart_cmd_t ucmd;
        while ((cmd_valid == 0u) && (hal_uart2_poll_cmd(&ucmd) != 0u)) {
            handle_uart_cmd(&ucmd, &pending_cmd, &cmd_valid, &pin_probe_pending);
        }

        /* Service PIN_PROBE immediately when DMA TX is free */
        if ((pin_probe_pending != 0u) && (hal_uart2_tx_busy() == 0u)) {
            hal_adc_raw_t snap;
            snapshot_adc_atomic(&snap);
            hal_uart2_send_pin_probe(&snap, g_last_fault_flags, hal_pwm_is_armed());
            pin_probe_pending = 0u;
        }

        /* 390.625 Hz outer-loop tick: IMU read -> AHRS/modes -> LEDs + DMA telemetry */
        if (g_outer_tick_flag != 0u) {
            g_outer_tick_flag = 0u;

            hal_imu_sample_t imu;
            imu.accel[0] = 0; imu.accel[1] = 0; imu.accel[2] = 0;
            imu.gyro[0]  = 0; imu.gyro[1]  = 0; imu.gyro[2]  = 0;
            imu.valid    = 0u;
            (void)hal_imu_read(&imu);

            pe_slow_in_t sin;
            sin.accel[0]  = imu.accel[0];
            sin.accel[1]  = imu.accel[1];
            sin.accel[2]  = imu.accel[2];
            sin.gyro[0]   = imu.gyro[0];
            sin.gyro[1]   = imu.gyro[1];
            sin.gyro[2]   = imu.gyro[2];
            sin.imu_valid = imu.valid;
            sin.cmd_valid = cmd_valid;
            sin.pad[0]    = 0u;
            sin.pad[1]    = 0u;
            sin.cmd       = pending_cmd;
            cmd_valid     = 0u;

            /* Mask only TIM1_UP (Prio 2) during short state update;
             * Priority-1 PB12 EXTI12 hardware OCP remains 100% unmasked. */
            pe_slow_out_t sout;
            nvic_disable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
            pe_slow_tick(&g_engine, &sin, &sout);
            nvic_enable_irq(IRQ_TIM1_BRK_UP_TRG_COM);
            g_imu_pitch_cdeg_live = sout.tlm.pitch_cdeg;

            /* Update board status LEDs */
            hal_led_set_status((uint8_t)((g_outer_tick_count >> 7u) & 1u));
            hal_led_set_armed(hal_pwm_is_armed());
            hal_led_set_fault((sout.tlm.fault_flags != 0u || hal_ocp_is_latched() != 0u) ? 1u : 0u);

            /* Transmit framed telemetry every 4th slow tick (~97.65 Hz) */
            tlm_divider++;
            if ((tlm_divider >= 4u) && (pin_probe_pending == 0u) && (hal_uart2_tx_busy() == 0u)) {
                tlm_divider = 0u;
                send_telemetry_frame(&sout.tlm);
            }
        } else {
            cpu_wfi();
        }
    }
}
