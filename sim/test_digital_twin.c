/*
 * Longxiang Zero-OS — Independent Closed-Loop Physics Digital Twin (Gate 3)
 * Compiles directly against the REAL target C11 sources:
 *   src/foc_q15.c, src/flux_observer.c, src/imu_ahrs_q15.c, src/modes_delusional.c
 *
 * Plant physics (27S/30P 15-pp hub motor + EG2131 833 ns dead-time inverter +
 * 12-bit shunt/VBUS ADC quantization + TIM14 Hall period timer + coupled 1-DOF
 * rigid-body reaction-wheel inverted pendulum):
 *   R    = 0.35 Ohm (also cross-checked on a second motor R=0.62, L=0.80 mH)
 *   L    = 0.45 mH
 *   Ke   = 0.055 V*s/rad_e (electrical PM flux linkage)
 *   J    = 0.004 kg*m^2
 *   Vbus = 36.0 V
 *   Fast loop: 15,625.0 Hz (64 us), Slow loop: 390.625 Hz (2.560 ms)
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "physics_engine.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DT_FAST          (1.0 / 15625.0)
#define SUBSTEPS         16
#define DT_SUB           (DT_FAST / (double)SUBSTEPS)
#define TIM14_TICK_S     (201.0 / 72000000.0) /* 2.7916667 us/tick */
#define EG2131_DEAD_S    (60.0 / 72000000.0)  /* 833.333 ns */
#define SQRT3            1.7320508075688772935
#define TWO_PI           (2.0 * M_PI)

typedef struct {
    /* Electromagnetic & mechanical plant parameters */
    double R;
    double L;
    double Ke;          /* V*s/rad_e (PM flux linkage psi_m) */
    double J;           /* Rotor inertia [kg*m^2] */
    double B_visc;      /* Viscous friction [N*m*s/rad] */
    double Vbus;        /* DC bus voltage [V] */
    double dead_time_s; /* Inverter dead-time [s] */
    int    pole_pairs;

    /* Dynamic states */
    double i_alpha;     /* [A] */
    double i_beta;      /* [A] */
    double theta_m;     /* Mechanical angle [rad] */
    double omega_m;     /* Mechanical angular velocity [rad/s] */

    /* Hall edge timer emulator (TIM14 @ 2.79167 us/tick) */
    uint8_t  prev_hall;
    double   time_since_hall;
    uint16_t last_hall_period_ticks;
    uint8_t  hall_initialized;

    /* Applied PWM command from previous tick (1-tick zero-order hold) */
    uint16_t ccr[3];
    uint8_t  pwm_enable;
} motor_plant_t;

static double wrap_rad_pm_pi(double a)
{
    a = fmod(a + M_PI, TWO_PI);
    if (a < 0.0) {
        a += TWO_PI;
    }
    return a - M_PI;
}

static uint16_t rad_to_u16(double rad)
{
    double w = fmod(rad, TWO_PI);
    if (w < 0.0) {
        w += TWO_PI;
    }
    long v = lround((w / TWO_PI) * 65536.0);
    return (uint16_t)((unsigned long)v & 0xFFFFUL);
}

static void motor_plant_init(motor_plant_t *p, double R, double L, double Ke,
                             double J, double B_visc, double Vbus,
                             double dead_time_s, int pp, double init_theta_m)
{
    p->R = R;
    p->L = L;
    p->Ke = Ke;
    p->J = J;
    p->B_visc = B_visc;
    p->Vbus = Vbus;
    p->dead_time_s = dead_time_s;
    p->pole_pairs = pp;

    p->i_alpha = 0.0;
    p->i_beta = 0.0;
    p->theta_m = init_theta_m;
    p->omega_m = 0.0;

    p->prev_hall = pe_hall_from_angle(rad_to_u16(init_theta_m * (double)pp));
    p->time_since_hall = 1.0;
    p->last_hall_period_ticks = 0xFFFFu;
    p->hall_initialized = 1u;

    p->ccr[0] = 0u;
    p->ccr[1] = 0u;
    p->ccr[2] = 0u;
    p->pwm_enable = 0u;
}

static double smooth_sign(double i_a)
{
    /* Smooth dead-time polarity transition over +-50 mA */
    if (i_a > 0.05) {
        return 1.0;
    }
    if (i_a < -0.05) {
        return -1.0;
    }
    return i_a / 0.05;
}

/* Advance motor plant by one 64 us fast tick using 16x sub-stepping.
 * Returns instantaneous electromagnetic torque [N*m] averaged over the tick. */
static double motor_plant_step(motor_plant_t *p, double tau_load, double body_ddphi)
{
    double tau_sum = 0.0;
    double dead_frac = p->dead_time_s / DT_FAST;

    for (int s = 0; s < SUBSTEPS; s++) {
        double theta_e = p->theta_m * (double)p->pole_pairs;
        double omega_e = p->omega_m * (double)p->pole_pairs;
        double se = sin(theta_e);
        double ce = cos(theta_e);

        /* Phase currents from amplitude-invariant alpha-beta */
        double ia = p->i_alpha;
        double ib = -0.5 * p->i_alpha + 0.5 * SQRT3 * p->i_beta;
        double ic = -(ia + ib);

        double v_alpha = 0.0;
        double v_beta = 0.0;

        if (p->pwm_enable != 0u) {
            double da = (double)p->ccr[0] / (double)PE_PWM_ARR;
            double db = (double)p->ccr[1] / (double)PE_PWM_ARR;
            double dc = (double)p->ccr[2] / (double)PE_PWM_ARR;

            /* Leg voltages with realistic dead-time distortion */
            double vla = (da - dead_frac * smooth_sign(ia)) * p->Vbus;
            double vlb = (db - dead_frac * smooth_sign(ib)) * p->Vbus;
            double vlc = (dc - dead_frac * smooth_sign(ic)) * p->Vbus;
            double vn  = (vla + vlb + vlc) / 3.0;
            double va  = vla - vn;
            double vb  = vlb - vn;

            v_alpha = va;
            v_beta  = (va + 2.0 * vb) / SQRT3;

            double e_alpha = -p->Ke * omega_e * se;
            double e_beta  =  p->Ke * omega_e * ce;

            double dia = (v_alpha - p->R * p->i_alpha - e_alpha) / p->L;
            double dib = (v_beta  - p->R * p->i_beta  - e_beta)  / p->L;

            p->i_alpha += dia * DT_SUB;
            p->i_beta  += dib * DT_SUB;
        } else {
            /* Disarmed high-Z bridge: current rapidly freewheels to zero */
            p->i_alpha *= exp(-DT_SUB * 20000.0);
            p->i_beta  *= exp(-DT_SUB * 20000.0);
        }

        /* Lorentz electromagnetic torque: tau_e = (3/2) * pp * Ke * i_q */
        double iq = -p->i_alpha * se + p->i_beta * ce;
        double tau_e = 1.5 * (double)p->pole_pairs * p->Ke * iq;
        tau_sum += tau_e;

        /* Mechanical dynamics (includes optional pendulum frame acceleration) */
        double alpha_m = (tau_e - p->B_visc * p->omega_m - tau_load) / p->J - body_ddphi;
        p->omega_m += alpha_m * DT_SUB;
        p->theta_m += p->omega_m * DT_SUB;
    }

    return tau_sum / (double)SUBSTEPS;
}

/* Sample quantized 12-bit ADC shunts, VBUS, and TIM14 Hall edge into pe_fast_in_t */
static void motor_plant_sample(motor_plant_t *p, const pe_config_t *cfg, pe_fast_in_t *in)
{
    double ia_ma = p->i_alpha * 1000.0;
    double ib_ma = (-0.5 * p->i_alpha + 0.5 * SQRT3 * p->i_beta) * 1000.0;
    double i_lsb = (double)cfg->adc_i_ma_per_lsb_q8 / 256.0;
    double v_lsb = (double)cfg->adc_vbus_mv_per_lsb_q8 / 256.0;

    long ia_cnt = lround(ia_ma / i_lsb);
    long ib_cnt = lround(ib_ma / i_lsb);
    if (ia_cnt > 2047)  { ia_cnt = 2047; }
    if (ia_cnt < -2048) { ia_cnt = -2048; }
    if (ib_cnt > 2047)  { ib_cnt = 2047; }
    if (ib_cnt < -2048) { ib_cnt = -2048; }

    long vb_cnt = lround((p->Vbus * 1000.0) / v_lsb);
    if (vb_cnt < 0)    { vb_cnt = 0; }
    if (vb_cnt > 4095) { vb_cnt = 4095; }

    /* Hall sensor state + exact TIM14 period capture */
    p->time_since_hall += DT_FAST;
    uint16_t th_u16 = rad_to_u16(p->theta_m * (double)p->pole_pairs);
    uint8_t cur_hall = pe_hall_from_angle(th_u16);
    uint8_t edge = 0u;

    if (cur_hall != p->prev_hall) {
        double ticks = p->time_since_hall / TIM14_TICK_S;
        if (ticks >= 65535.0) {
            p->last_hall_period_ticks = 0xFFFFu;
        } else if (ticks < 1.0) {
            p->last_hall_period_ticks = 1u;
        } else {
            p->last_hall_period_ticks = (uint16_t)lround(ticks);
        }
        p->time_since_hall = 0.0;
        p->prev_hall = cur_hall;
        edge = 1u;
    } else if (p->time_since_hall >= 65535.0 * TIM14_TICK_S) {
        p->last_hall_period_ticks = 0xFFFFu;
    }

    in->ia_adc_delta      = (int16_t)ia_cnt;
    in->ib_adc_delta      = (int16_t)ib_cnt;
    in->ibus_adc_delta    = 0;
    in->vbus_adc          = (uint16_t)vb_cnt;
    in->aux_adc           = 0u;
    in->hall_period_ticks = p->last_hall_period_ticks;
    in->hall_state        = cur_hall;
    in->hall_edge         = edge;
    in->hw_ocp_latched    = 0u;
    in->pad               = 0u;
}

/* =========================================================================
 * Gate 3a: MODE_AUTO_ID recovers planted R and L within <= 12%
 *          (starting from DELIBERATELY WRONG initial config guesses!)
 * ========================================================================= */
static int test_auto_id_case(const char *label, double true_R, double true_L,
                             double true_Ke, double dead_s)
{
    motor_plant_t plant;
    pe_config_t cfg;
    pe_engine_t eng;

    motor_plant_init(&plant, true_R, true_L, true_Ke, 0.004, 0.002, 36.0,
                     dead_s, 15, 0.123); /* arbitrary non-zero start angle */
    pe_config_default(&cfg);
    /* Deliberately poison initial R/L/Ke guesses by ~2x so Auto-ID cannot cheat */
    cfg.r_mohm = 720u;
    cfg.l_uh   = 920u;
    cfg.ke_uwb = 28000u;
    cfg.deadtime_comp_counts = (dead_s > 0.0) ? 7u : 0u;
    pe_init(&eng, &cfg);

    if (pe_set_mode(&eng, PE_MODE_AUTO_ID) == 0u) {
        printf("  [FAIL] %s: could not enter PE_MODE_AUTO_ID\n", label);
        return 0;
    }

    int done_tick = -1;
    const int max_ticks = (int)(2.0 / DT_FAST);
    for (int k = 0; k < max_ticks; k++) {
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);

        plant.ccr[0] = fout.ccr[0];
        plant.ccr[1] = fout.ccr[1];
        plant.ccr[2] = fout.ccr[2];
        plant.pwm_enable = fout.pwm_enable;

        (void)motor_plant_step(&plant, 0.0, 0.0);

        if (fout.fault_flags != PE_FAULT_NONE) {
            printf("  [FAIL] %s: unexpected fault 0x%04X at tick %d\n",
                   label, fout.fault_flags, k);
            return 0;
        }
        if (eng.autoid.done != 0u) {
            done_tick = k;
            break;
        }
    }

    pe_telemetry_t tlm;
    pe_get_telemetry(&eng, &tlm);

    double true_r_mohm = true_R * 1000.0;
    double true_l_uh   = true_L * 1e6;
    double true_ke_uwb = true_Ke * 1e6;

    double r_err_pct  = 100.0 * fabs((double)tlm.id_r_mohm - true_r_mohm) / true_r_mohm;
    double l_err_pct  = 100.0 * fabs((double)tlm.id_l_uh   - true_l_uh)   / true_l_uh;
    double ke_err_pct = 100.0 * fabs((double)tlm.id_ke_uwb - true_ke_uwb) / true_ke_uwb;

    int pass = (done_tick > 0) && (r_err_pct <= 12.0) && (l_err_pct <= 12.0);
    printf("  [%s] %s (done in %.3f s):\n"
           "         R  = %u mOhm (true %.0f, err %.2f%%, gate <= 12%%)\n"
           "         L  = %u uH   (true %.0f, err %.2f%%, gate <= 12%%)\n"
           "         Ke = %u uWb  (true %.0f, err %.2f%%)\n",
           pass ? "PASS" : "FAIL", label,
           (done_tick > 0) ? ((double)done_tick * DT_FAST) : -1.0,
           (unsigned)tlm.id_r_mohm, true_r_mohm, r_err_pct,
           (unsigned)tlm.id_l_uh,   true_l_uh,   l_err_pct,
           (unsigned)tlm.id_ke_uwb, true_ke_uwb, ke_err_pct);
    return pass;
}

/* =========================================================================
 * Gate 3b: MODE_TORQUE + Flux Observer accelerates smoothly and tracks
 *          rotor electrical angle with RMS error <= 10 deg in sensorless regime
 * ========================================================================= */
static int test_torque_flux_case(const char *label, int32_t iq_cmd_ma)
{
    motor_plant_t plant;
    pe_config_t cfg;
    pe_engine_t eng;

    motor_plant_init(&plant, 0.35, 0.45e-3, 0.055, 0.004, 0.012, 36.0,
                     EG2131_DEAD_S, 15, 0.05);
    pe_config_default(&cfg);
    cfg.deadtime_comp_counts = 7u;
    pe_init(&eng, &cfg);

    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_set_torque_cmd(&eng, iq_cmd_ma, 0);

    double sum_sq_e = 0.0;
    double sum_sq_flux = 0.0;
    double max_abs_e = 0.0;
    int    sens_samples = 0;
    double rpm_t0 = 0.0;
    double rpm_t1 = 0.0;
    double rpm_t2 = 0.0;
    uint16_t max_blend = 0u;
    double iq_err_sum = 0.0;
    int    iq_samples = 0;

    const int total_ticks = (int)(1.5 / DT_FAST);
    const double dir = (iq_cmd_ma >= 0) ? 1.0 : -1.0;
    for (int k = 0; k < total_ticks; k++) {
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);

        if (fout.fault_flags != PE_FAULT_NONE) {
            printf("  [FAIL] %s: unexpected fault 0x%04X at tick %d\n",
                   label, fout.fault_flags, k);
            return 0;
        }

        plant.ccr[0] = fout.ccr[0];
        plant.ccr[1] = fout.ccr[1];
        plant.ccr[2] = fout.ccr[2];
        plant.pwm_enable = fout.pwm_enable;

        /* Apply light quadratic drag + opposing load torque so rotor cruises ~200 RPM */
        double tau_load = dir * 0.25 + 0.008 * plant.omega_m * fabs(plant.omega_m);
        (void)motor_plant_step(&plant, tau_load, 0.0);

        double rpm = plant.omega_m * 60.0 / TWO_PI;
        if (k == 50)               { rpm_t0 = rpm; }  /* 3.2 ms */
        if (k == 250)              { rpm_t1 = rpm; }  /* 16.0 ms */
        if (k == total_ticks - 1)  { rpm_t2 = rpm; }  /* 1.50 s steady cruise */
        if (eng.flux.blend_q15 > max_blend) {
            max_blend = eng.flux.blend_q15;
        }

        /* Measure angle accuracy once fully in sensorless observer regime */
        if ((eng.flux.blend_q15 == 32768u) && (k > total_ticks / 3)) {
            double true_te = plant.theta_m * (double)plant.pole_pairs;
            double est_te  = ((double)eng.flux.theta_e    / 65536.0) * TWO_PI;
            double flx_te  = ((double)eng.flux.theta_flux / 65536.0) * TWO_PI;
            double err_e   = wrap_rad_pm_pi(est_te - true_te) * (180.0 / M_PI);
            double err_flx = wrap_rad_pm_pi(flx_te - true_te) * (180.0 / M_PI);

            sum_sq_e    += err_e * err_e;
            sum_sq_flux += err_flx * err_flx;
            if (fabs(err_e) > max_abs_e) {
                max_abs_e = fabs(err_e);
            }
            iq_err_sum += fabs((double)eng.foc.iq_ma - (double)iq_cmd_ma);
            iq_samples++;
            sens_samples++;
        }
    }

    double rms_e_deg    = (sens_samples > 0) ? sqrt(sum_sq_e    / (double)sens_samples) : 999.0;
    double rms_flux_deg = (sens_samples > 0) ? sqrt(sum_sq_flux / (double)sens_samples) : 999.0;
    double mean_iq_err  = (iq_samples > 0)   ? (iq_err_sum / (double)iq_samples) : 9999.0;

    int smooth_accel = (fabs(rpm_t2) > fabs(rpm_t1)) && (fabs(rpm_t1) > fabs(rpm_t0)) &&
                       (fabs(rpm_t2) > 100.0) && ((rpm_t2 * dir) > 0.0);
    int pass = smooth_accel && (max_blend == 32768u) && (sens_samples > 5000) &&
               (rms_e_deg <= 10.0) && (rms_flux_deg <= 10.0);

    printf("  [%s] %s (Iq=%d mA, 833 ns dead-time):\n"
           "         Speed ramp: %.1f -> %.1f -> %.1f RPM (blend_q15=%u/32768)\n"
           "         Sensorless RMS angle err: %.2f deg (raw flux %.2f deg, peak %.2f deg, gate <= 10.0 deg)\n"
           "         Mean |Iq - ref|: %.1f mA (%d sensorless ticks)\n",
           pass ? "PASS" : "FAIL", label, (int)iq_cmd_ma,
           rpm_t0, rpm_t1, rpm_t2, (unsigned)max_blend,
           rms_e_deg, rms_flux_deg, max_abs_e, mean_iq_err, sens_samples);
    return pass;
}

/* =========================================================================
 * Gate 3c: MODE_HAPTIC_IMPEDANCE pulls displaced wheel back to equilibrium
 *          within <= 2.0 deg steady-state error (spring + N-detent tests)
 * ========================================================================= */
static int test_haptic_case(const char *label, double start_deg, double target_deg,
                            int32_t kp, int32_t kd, uint8_t detents, int32_t det_amp,
                            double expected_eq_deg)
{
    motor_plant_t plant;
    pe_config_t cfg;
    pe_engine_t eng;

    motor_plant_init(&plant, 0.35, 0.45e-3, 0.055, 0.004, 0.004, 36.0,
                     EG2131_DEAD_S, 15, start_deg * (M_PI / 180.0));
    pe_config_default(&cfg);
    cfg.deadtime_comp_counts = 7u;
    pe_init(&eng, &cfg);

    /* Let observer seed initial Hall position in IDLE for 1 tick, then anchor */
    {
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);
        /* Express target/expected relative to initial booted Hall origin */
    }

    /* Re-init cleanly at 0 deg, move wheel to start_deg by hand while IDLE so
     * unwrapped mechanical coordinate frame is exact (just like real hand displacement). */
    motor_plant_init(&plant, 0.35, 0.45e-3, 0.055, 0.004, 0.004, 36.0,
                     EG2131_DEAD_S, 15, 0.0);
    pe_init(&eng, &cfg);
    const int drag_ticks = 3000;
    for (int k = 0; k < drag_ticks; k++) {
        plant.theta_m = (start_deg * (M_PI / 180.0)) * ((double)(k + 1) / (double)drag_ticks);
        plant.omega_m = 0.0;
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);
    }
    /* Hold still briefly at start_deg before engaging haptic mode */
    for (int k = 0; k < 400; k++) {
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);
    }

    pe_set_haptic_cmd(&eng, (int32_t)lround(target_deg * 1000.0),
                      kp, kd, detents, det_amp);
    (void)pe_set_mode(&eng, PE_MODE_HAPTIC_IMPEDANCE);

    const int sim_ticks = (int)(1.8 / DT_FAST);
    double max_ss_err = 0.0;
    double final_deg = 0.0;
    for (int k = 0; k < sim_ticks; k++) {
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&plant, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);
        if (fout.fault_flags != PE_FAULT_NONE) {
            printf("  [FAIL] %s: unexpected fault 0x%04X at tick %d\n",
                   label, fout.fault_flags, k);
            return 0;
        }
        plant.ccr[0] = fout.ccr[0];
        plant.ccr[1] = fout.ccr[1];
        plant.ccr[2] = fout.ccr[2];
        plant.pwm_enable = fout.pwm_enable;

        (void)motor_plant_step(&plant, 0.0, 0.0);

        double cur_deg = plant.theta_m * (180.0 / M_PI);
        final_deg = cur_deg;
        if (k >= sim_ticks - 3125) { /* last 200 ms steady-state window */
            double err = fabs(cur_deg - expected_eq_deg);
            if (err > max_ss_err) {
                max_ss_err = err;
            }
        }
    }

    double final_err = fabs(final_deg - expected_eq_deg);
    int pass = (final_err <= 2.0) && (max_ss_err <= 2.0);
    printf("  [%s] %s:\n"
           "         Displaced %.1f deg -> settled %.3f deg (target eq %.1f deg)\n"
           "         Final err = %.3f deg, last-200ms peak err = %.3f deg (gate <= 2.0 deg)\n",
           pass ? "PASS" : "FAIL", label,
           start_deg, final_deg, expected_eq_deg, final_err, max_ss_err);
    return pass;
}

/* =========================================================================
 * Gate 3d: MODE_REACTION_WHEEL stabilizes +10 deg initial tilt perturbation
 *          back within +/- 1.0 deg in < 2.0 s without Q15 overflow
 * ========================================================================= */
static int test_reaction_wheel_case(const char *label, double init_tilt_deg, int add_imu_noise)
{
    motor_plant_t wheel;
    pe_config_t cfg;
    pe_engine_t eng;

    /* Hub motor + reaction-wheel inverted pendulum rigid body */
    const double J_p   = 0.040; /* Pendulum body inertia about pivot [kg*m^2] */
    const double m_p   = 1.50;  /* Pendulum body mass [kg] */
    const double l_p   = 0.15;  /* COM height above pivot [m] */
    const double b_p   = 0.015; /* Pivot viscous damping [N*m*s/rad] */
    const double g_acc = 9.81;  /* Gravity [m/s^2] */
    const double r_imu = 0.04;  /* IMU radial distance from pivot [m] */

    double phi  = init_tilt_deg * (M_PI / 180.0);
    double dphi = 0.0;
    double ddphi = 0.0;
    uint32_t lfsr = 0x12345678UL;

    motor_plant_init(&wheel, 0.35, 0.45e-3, 0.055, 0.004, 0.002, 36.0,
                     EG2131_DEAD_S, 15, 0.0);
    pe_config_default(&cfg);
    cfg.deadtime_comp_counts = 7u;
    pe_init(&eng, &cfg);

    (void)pe_set_mode(&eng, PE_MODE_REACTION_WHEEL);

    /* Gyro scale: +-500 dps = 65.536 LSB/(deg/s) = 3754.94 LSB/(rad/s); Accel +-8g = 4096 LSB/g */
    const double accel_lsb_per_g = 4096.0;
    const double gyro_lsb_per_rad_s = (32768.0 / 500.0) * (180.0 / M_PI);

    const int total_ticks = (int)(3.0 / DT_FAST);
    double settle_time_s = -1.0;
    int    inside_band_streak = 0;
    double max_abs_phi_after_2s = 0.0;
    double max_ahrs_err_deg = 0.0;
    double max_q_norm_err = 0.0;
    double max_wheel_rpm = 0.0;
    int32_t max_abs_iq = 0;
    int    q15_overflow = 0;

    for (int k = 0; k < total_ticks; k++) {
        /* 390.625 Hz outer IMU + Reaction-Wheel loop (every 40 fast ticks) */
        if ((k % (int)PE_SLOW_DIV) == 0) {
            pe_slow_in_t sin_pkt;
            pe_slow_out_t sout;

            /* Exact body-frame accelerometer including tangential/centripetal terms */
            double ax_g = (-g_acc * sin(phi) + r_imu * ddphi) / g_acc;
            double ay_g = 0.0;
            double az_g = ( g_acc * cos(phi) + r_imu * dphi * dphi) / g_acc;

            double gx_lsb = 0.0;
            double gy_lsb = dphi * gyro_lsb_per_rad_s;
            double gz_lsb = 0.0;

            int16_t n_ax = 0, n_az = 0, n_gy = 0;
            if (add_imu_noise != 0) {
                lfsr = lfsr * 1664525UL + 1013904223UL;
                n_ax = (int16_t)((int32_t)((lfsr >> 16) & 31U) - 16);
                lfsr = lfsr * 1664525UL + 1013904223UL;
                n_az = (int16_t)((int32_t)((lfsr >> 16) & 31U) - 16);
                lfsr = lfsr * 1664525UL + 1013904223UL;
                n_gy = (int16_t)((int32_t)((lfsr >> 16) & 15U) - 8);
            }

            sin_pkt.accel[0]  = (int16_t)(lround(ax_g * accel_lsb_per_g) + n_ax);
            sin_pkt.accel[1]  = (int16_t)lround(ay_g * accel_lsb_per_g);
            sin_pkt.accel[2]  = (int16_t)(lround(az_g * accel_lsb_per_g) + n_az);
            sin_pkt.gyro[0]   = (int16_t)lround(gx_lsb);
            sin_pkt.gyro[1]   = (int16_t)(lround(gy_lsb) + n_gy);
            sin_pkt.gyro[2]   = (int16_t)lround(gz_lsb);
            sin_pkt.imu_valid = 1u;
            sin_pkt.cmd_valid = 0u;

            pe_slow_tick(&eng, &sin_pkt, &sout);

            if (sout.tlm.fault_flags != PE_FAULT_NONE) {
                printf("  [FAIL] %s: unexpected slow fault 0x%04X at t=%.3f s\n",
                       label, sout.tlm.fault_flags, (double)k * DT_FAST);
                return 0;
            }

            /* Check AHRS accuracy & quaternion norm (no Q15/Q24 overflow!) */
            double q0 = (double)eng.ahrs.q_q24[0] / 16777216.0;
            double q1 = (double)eng.ahrs.q_q24[1] / 16777216.0;
            double q2 = (double)eng.ahrs.q_q24[2] / 16777216.0;
            double q3 = (double)eng.ahrs.q_q24[3] / 16777216.0;
            double qnorm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
            double qerr = fabs(qnorm - 1.0);
            if (qerr > max_q_norm_err) { max_q_norm_err = qerr; }
            if ((qerr > 0.05) || (abs((int)sout.tlm.pitch_q15) > 32767)) {
                q15_overflow = 1;
            }

            double est_deg = (double)eng.ahrs.pitch_mdeg / 1000.0;
            double true_deg = phi * (180.0 / M_PI);
            double aerr = fabs(est_deg - true_deg);
            if (aerr > max_ahrs_err_deg) { max_ahrs_err_deg = aerr; }
        }

        /* 15,625 Hz inner FOC loop */
        pe_fast_in_t fin;
        pe_fast_out_t fout;
        motor_plant_sample(&wheel, &eng.cfg, &fin);
        pe_fast_tick(&eng, &fin, &fout);
        if (fout.fault_flags != PE_FAULT_NONE) {
            printf("  [FAIL] %s: unexpected fast fault 0x%04X at t=%.3f s\n",
                   label, fout.fault_flags, (double)k * DT_FAST);
            return 0;
        }

        wheel.ccr[0] = fout.ccr[0];
        wheel.ccr[1] = fout.ccr[1];
        wheel.ccr[2] = fout.ccr[2];
        wheel.pwm_enable = fout.pwm_enable;

        /* Coupled rigid-body pendulum + wheel integration */
        double tau_m = motor_plant_step(&wheel, 0.0, ddphi);
        ddphi = (m_p * g_acc * l_p * sin(phi) - b_p * dphi - tau_m) / J_p;
        dphi += ddphi * DT_FAST;
        phi  += dphi  * DT_FAST;

        double phi_deg = phi * (180.0 / M_PI);
        double t_s = (double)k * DT_FAST;

        if (fabs(phi_deg) <= 1.0) {
            inside_band_streak++;
            /* Require continuous stay inside +/-1.0 deg for 100 ms to count as settled */
            if ((settle_time_s < 0.0) && (inside_band_streak >= 1562)) {
                settle_time_s = t_s - 0.1;
            }
        } else {
            inside_band_streak = 0;
            settle_time_s = -1.0;
        }

        if (t_s >= 2.0) {
            if (fabs(phi_deg) > max_abs_phi_after_2s) {
                max_abs_phi_after_2s = fabs(phi_deg);
            }
        }
        double wrpm = fabs(wheel.omega_m * 60.0 / TWO_PI);
        if (wrpm > max_wheel_rpm) { max_wheel_rpm = wrpm; }
        if (abs(eng.foc.iq_ma) > max_abs_iq) { max_abs_iq = abs(eng.foc.iq_ma); }
    }

    double final_deg = phi * (180.0 / M_PI);
    int pass = (settle_time_s >= 0.0) && (settle_time_s < 2.0) &&
               (max_abs_phi_after_2s <= 1.0) && (q15_overflow == 0);

    printf("  [%s] %s (%+.1f deg tilt, Jp=%.3f, Jw=0.004):\n"
           "         Settled inside +/-1.0 deg at t = %.3f s (gate < 2.0 s)\n"
           "         Final tilt = %+.4f deg, max |tilt| after 2.0 s = %.4f deg (gate <= 1.0 deg)\n"
           "         Peak AHRS err = %.2f deg, max |q_norm-1| = %.5f, peak |Iq| = %d mA, peak wheel = %.1f RPM\n",
           pass ? "PASS" : "FAIL", label, init_tilt_deg, J_p, settle_time_s,
           final_deg, max_abs_phi_after_2s,
           max_ahrs_err_deg, max_q_norm_err, (int)max_abs_iq, max_wheel_rpm);
    return pass;
}

int main(void)
{
    int all_ok = 1;
    printf("=== Longxiang Zero-OS Closed-Loop Physics Digital Twin (Gate 3) ===\n");

    printf("\n[Gate 3a] MODE_AUTO_ID (R, L, Ke identification from 2x-wrong initial guesses)\n");
    all_ok &= test_auto_id_case("27S/30P Nominal (833ns dead-time)", 0.35, 0.45e-3, 0.055, EG2131_DEAD_S);
    all_ok &= test_auto_id_case("Alt Motor Plant (R=0.62, L=0.80mH)", 0.62, 0.80e-3, 0.042, EG2131_DEAD_S);

    printf("\n[Gate 3b] MODE_TORQUE + Hybrid Hall/Flux Observer\n");
    all_ok &= test_torque_flux_case("Forward Torque + Sensorless Flux",  3500);
    all_ok &= test_torque_flux_case("Reverse Torque + Sensorless Flux", -3500);

    printf("\n[Gate 3c] MODE_HAPTIC_IMPEDANCE (Spring + N-Detent Ratchet)\n");
    all_ok &= test_haptic_case("Virtual Spring (+45 deg -> 0 deg)", 45.0, 0.0, 300, 450, 0u, 0, 0.0);
    all_ok &= test_haptic_case("Offset Spring (-52 deg -> -15 deg)", -52.0, -15.0, 300, 450, 0u, 0, -15.0);
    all_ok &= test_haptic_case("12-Detent Knob (+41 deg -> +30 deg detent)", 41.0, 0.0, 0, 400, 12u, 1500, 30.0);

    printf("\n[Gate 3d] MODE_REACTION_WHEEL (Coupled 1-DOF Inverted Pendulum + Q15 AHRS)\n");
    all_ok &= test_reaction_wheel_case("Reaction-Wheel Nominal", +10.0, 0);
    all_ok &= test_reaction_wheel_case("Reaction-Wheel Negative + IMU Noise", -10.0, 1);

    printf("\n=== Gate 3 Summary: %s ===\n", all_ok ? "ALL PASSED" : "FAILED");
    return all_ok ? 0 : 1;
}
