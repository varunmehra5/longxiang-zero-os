/*
 * Longxiang Zero-OS — Hybrid Hall + Nonlinear Flux-Linkage Observer
 * Clean-room derivation from Faraday's Law:
 *   d(psi_ab)/dt = v_ab - R*i_ab + gamma*(psi_nom^2 - ||psi_ab - L*i_ab||^2)*(psi_ab - L*i_ab)
 * Blends smoothly from 3-bit Hall + TIM14 period interpolation at low RPM
 * into continuous sub-degree sensorless flux angle above crossover.
 */
#include "physics_engine.h"

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

void pe_flux_recalc(pe_flux_state_t *flux, const pe_config_t *cfg)
{
    uint32_t pp = (cfg->pole_pairs == 0U) ? 1U : (uint32_t)cfg->pole_pairs;
    int32_t psi_nom_nwb;
    int32_t psi_s;
    int32_t psi_s2;
    uint8_t shift = 0U;
    int32_t denom;
    uint32_t g_dt_half;

    /* ke_uwb [uWb] * 1000 = nanoWebers */
    psi_nom_nwb = (int32_t)(cfg->ke_uwb * 1000UL);
    if (psi_nom_nwb < 1000000) {
        psi_nom_nwb = 1000000; /* 1 mWb floor */
    }
    flux->psi_nom_nwb = psi_nom_nwb;

    /* Scale down by 2^14 for overflow-proof squared-norm in int32_t */
    psi_s = psi_nom_nwb >> 14;
    if (psi_s < 16) {
        psi_s = 16;
    } else if (psi_s > 20000) {
        psi_s = 20000;
    }
    psi_s2 = psi_s * psi_s;
    flux->psi_s2 = psi_s2;

    /* Choose e_shift so (psi_s2 >> e_shift) sits in [1024, 4095] */
    denom = psi_s2;
    while (denom > 4095) {
        denom >>= 1;
        shift++;
    }
    if (denom < 1) {
        denom = 1;
    }
    flux->e_shift = shift;
    flux->inv_psi_s2_q12 = (int32_t)((32768UL * 4096UL) / (uint32_t)denom);

    /* Linearized radial convergence rate: lambda = 2*gamma*psi_nom^2
     * Per-tick dimensionless gain: (lambda * dt / 2) in Q15.
     * dt = 64e-6 s -> lambda * 32e-6 * 32768 = lambda * 1.048576 */
    g_dt_half = ((uint32_t)cfg->obs_gamma_rad_s * 1074U) >> 10;
    if (g_dt_half < 16U) {
        g_dt_half = 16U;
    } else if (g_dt_half > 4096U) {
        g_dt_half = 4096U;
    }
    flux->gamma_dt_half_q15 = (uint16_t)g_dt_half;

    /* Precompute 65536 / pole_pairs for division-free mechanical angle/speed */
    flux->inv_pp_q15_x2 = (uint16_t)((65536UL + (pp >> 1)) / pp);
}

void pe_flux_reset(pe_flux_state_t *flux, const pe_config_t *cfg)
{
    pe_flux_recalc(flux, cfg);
    flux->psi_alpha_nwb = flux->psi_nom_nwb;
    flux->psi_beta_nwb = 0;
    flux->v_alpha_prev_mv = 0;
    flux->v_beta_prev_mv = 0;
    flux->hall_theta_q8 = 0;
    flux->hall_dtheta_q8 = 0;
    flux->ticks_since_edge = 65535U;
    flux->pll_theta_q16 = 0;
    flux->pll_omega_q16 = 0;
    flux->omega_e_mrad_s = 0;
    flux->omega_m_mrad_s = 0;
    flux->mech_turns = 0;
    flux->elec_in_rev = 0;
    flux->mech_pos_mdeg = 0;
    flux->theta_e = 0U;
    flux->theta_flux = 0U;
    flux->theta_hall = 0U;
    flux->prev_theta_e = 0U;
    flux->blend_q15 = 0U;
    flux->prev_hall_state = 0U;
    flux->hall_bad_cnt = 0U;
    flux->hall_dir = 0;
    flux->hall_init = 0U;
}

uint8_t pe_flux_step(pe_flux_state_t *flux, const pe_config_t *cfg,
                     int32_t v_alpha_mv, int32_t v_beta_mv,
                     int32_t i_alpha_ma, int32_t i_beta_ma,
                     uint8_t hall_state, uint16_t hall_period_ticks, uint8_t hall_edge)
{
    uint8_t hall_fault = 0U;
    int32_t r_mul_q12 = (int32_t)((cfg->r_mohm * 4194UL) >> 10);
    int32_t vr_a;
    int32_t vr_b;
    int32_t li_a;
    int32_t li_b;
    int32_t eta_a;
    int32_t eta_b;
    int32_t ea_s;
    int32_t eb_s;
    int32_t norm2_s;
    int32_t err_s2;
    int32_t frac_q15;
    int32_t corr_q15;
    int32_t pll_err;
    int32_t omega_e_hall;
    int32_t omega_e_flux;
    int32_t w_abs;
    uint16_t target_blend;
    int16_t angle_diff;
    uint16_t active_center = 0U;

    /* ---------------------------------------------------------------------
     * 1. 3-bit Hall Sector Decoding, Fault Detection & TIM14 Interpolation
     * --------------------------------------------------------------------- */
    hall_state &= 0x07U;
    if ((hall_state == 0U) || (hall_state == 7U)) {
        if (flux->hall_bad_cnt < 255U) {
            flux->hall_bad_cnt++;
        }
        if (flux->hall_bad_cnt >= cfg->hall_fault_ticks) {
            hall_fault = 1U;
        }
    } else {
        uint16_t center = cfg->hall_angle_table[hall_state];
        active_center = center;
        flux->hall_bad_cnt = 0U;

        if (flux->hall_init == 0U) {
            int32_t sc = (int32_t)(int16_t)center;
            flux->hall_init = 1U;
            flux->prev_hall_state = hall_state;
            flux->theta_hall = center;
            flux->hall_theta_q8 = ((int32_t)center) << 8;
            flux->hall_dtheta_q8 = 0;
            flux->ticks_since_edge = 65535U;
            /* Seed flux vector and drift-free integer Hall sector index at boot */
            flux->psi_alpha_nwb = ((flux->psi_nom_nwb >> 15) * (int32_t)pe_cos_q15(center)) +
                                  (int32_t)cfg->l_uh * i_alpha_ma;
            flux->psi_beta_nwb  = ((flux->psi_nom_nwb >> 15) * (int32_t)pe_sin_q15(center)) +
                                  (int32_t)cfg->l_uh * i_beta_ma;
            flux->theta_flux = center;
            flux->theta_e = center;
            flux->prev_theta_e = center;
            flux->pll_theta_q16 = ((int32_t)center) << 16;
            flux->mech_turns = (sc >= 0) ? ((sc * 6) >> 16)
                                         : -(((-sc) * 6) >> 16) - 1;
            flux->elec_in_rev = 0;
        } else if ((hall_state != flux->prev_hall_state) || (hall_edge != 0U)) {
            uint16_t prev_center = cfg->hall_angle_table[flux->prev_hall_state];
            int16_t step_ang = (int16_t)(center - prev_center);
            uint16_t boundary = center;
            int32_t step_q8 = 0;
            int8_t new_dir = 0;
            int32_t dsec = (step_ang >= 0) ? ((step_ang + 5461) / 10923)
                                           : ((step_ang - 5461) / 10923);

            flux->mech_turns += dsec;

            if (step_ang > 0) {
                new_dir = 1;
                boundary = (uint16_t)(center - 5461U);
            } else if (step_ang < 0) {
                new_dir = -1;
                boundary = (uint16_t)(center + 5461U);
            }

            /* Only divide 60 deg by edge period when traversing a full sector in
             * the SAME direction; a direction reversal crossed the same edge twice
             * (0 deg net width, passed through zero velocity -> no false speed spike!) */
            if ((new_dir != 0) && (new_dir == flux->hall_dir)) {
                if ((hall_period_ticks > 0U) && (hall_period_ticks < 0xFFFFU)) {
                    /* 1 sector = 10923 counts * 256 (Q8) * (64us / 2.79167us) = 64,106,000 */
                    uint32_t per = (uint32_t)hall_period_ticks;
                    if (per < 20U) {
                        per = 20U;
                    }
                    step_q8 = (int32_t)(64106000UL / per);
                } else if ((flux->ticks_since_edge > 0U) && (flux->ticks_since_edge < 15625U)) {
                    /* Internal fast-tick fallback: 10923 * 256 = 2,796,288 */
                    step_q8 = (int32_t)(2796288UL / flux->ticks_since_edge);
                }
                if (new_dir < 0) {
                    step_q8 = -step_q8;
                }
            }
            flux->hall_dir = new_dir;
            /* Clamp max Hall interpolation step to ~1500 RPM equivalent */
            flux->hall_dtheta_q8 = clamp_i32(step_q8, -262144, 262144);
            flux->hall_theta_q8 = ((int32_t)boundary) << 8;
            flux->prev_hall_state = hall_state;
            flux->ticks_since_edge = 0U;
        } else {
            if (flux->ticks_since_edge < 65535U) {
                flux->ticks_since_edge++;
            }
            /* Stall decay if no Hall edge for > 160 ms or TIM14 reports 0xFFFF */
            if ((flux->ticks_since_edge > 2500U) || (hall_period_ticks == 0xFFFFU)) {
                flux->hall_dtheta_q8 -= (flux->hall_dtheta_q8 >> 4);
                if (abs_i32(flux->hall_dtheta_q8) < 16) {
                    flux->hall_dtheta_q8 = 0;
                }
            }
            flux->hall_theta_q8 += flux->hall_dtheta_q8;
        }

        /* Keep interpolated Hall angle bounded inside the active 60-deg sector */
        {
            uint16_t raw_th = (uint16_t)((uint32_t)flux->hall_theta_q8 >> 8);
            int16_t off = (int16_t)(raw_th - center);
            if (off > 5461) {
                raw_th = (uint16_t)(center + 5461U);
                flux->hall_theta_q8 = ((int32_t)raw_th) << 8;
            } else if (off < -5461) {
                raw_th = (uint16_t)(center - 5461U);
                flux->hall_theta_q8 = ((int32_t)raw_th) << 8;
            }
            flux->theta_hall = raw_th;
        }
    }

    omega_e_hall = (flux->hall_dtheta_q8 * 1498) >> 8;

    /* ---------------------------------------------------------------------
     * 2. Nonlinear Flux-Linkage Observer (Faraday + Lyapunov Norm Correction)
     * --------------------------------------------------------------------- */
    vr_a = (i_alpha_ma * r_mul_q12) >> 12;
    vr_b = (i_beta_ma * r_mul_q12) >> 12;
    li_a = (int32_t)cfg->l_uh * i_alpha_ma; /* uH * mA = nWb exact */
    li_b = (int32_t)cfg->l_uh * i_beta_ma;

    eta_a = flux->psi_alpha_nwb - li_a;
    eta_b = flux->psi_beta_nwb - li_b;

    ea_s = clamp_i32(eta_a >> 14, -25000, 25000);
    eb_s = clamp_i32(eta_b >> 14, -25000, 25000);
    norm2_s = ea_s * ea_s + eb_s * eb_s;
    err_s2 = clamp_i32(flux->psi_s2 - norm2_s, -flux->psi_s2, flux->psi_s2);

    frac_q15 = ((err_s2 >> flux->e_shift) * flux->inv_psi_s2_q12) >> 12;
    frac_q15 = clamp_i32(frac_q15, -32768, 32768);
    corr_q15 = (frac_q15 * (int32_t)flux->gamma_dt_half_q15) >> 15;

    /* dt = 64 us -> mV * 64 us = (mV << 6) nWb exact */
    flux->psi_alpha_nwb += ((v_alpha_mv - vr_a) << 6) + (((eta_a >> 12) * corr_q15) >> 3);
    flux->psi_beta_nwb  += ((v_beta_mv - vr_b) << 6) + (((eta_b >> 12) * corr_q15) >> 3);

    /* Clamp total flux magnitude to prevent numerical runaway during faults */
    {
        int32_t psi_lim = flux->psi_nom_nwb * 4;
        flux->psi_alpha_nwb = clamp_i32(flux->psi_alpha_nwb, -psi_lim, psi_lim);
        flux->psi_beta_nwb = clamp_i32(flux->psi_beta_nwb, -psi_lim, psi_lim);
    }

    /* Low-speed standstill seeding OR disarmed flying-start seeding from Hall:
     * when PWM is off (v=0, i~0), keep flux vector aligned with Hall so a hand-spun
     * wheel tracks cleanly and catches smoothly on arming. */
    {
        uint8_t disarmed_coast = ((v_alpha_mv == 0) && (v_beta_mv == 0) &&
                                  (abs_i32(i_alpha_ma) < 100) &&
                                  (abs_i32(i_beta_ma) < 100)) ? 1U : 0U;
        if ((flux->hall_init != 0U) && (hall_fault == 0U) &&
            ((disarmed_coast != 0U) ||
             ((abs_i32(omega_e_hall) < (cfg->obs_omega_lo_mrad_s >> 1)) &&
              (flux->blend_q15 == 0U)))) {
            int32_t target_a = ((flux->psi_nom_nwb >> 15) * (int32_t)pe_cos_q15(flux->theta_hall)) + li_a;
            int32_t target_b = ((flux->psi_nom_nwb >> 15) * (int32_t)pe_sin_q15(flux->theta_hall)) + li_b;
            if (disarmed_coast != 0U) {
                flux->psi_alpha_nwb = target_a;
                flux->psi_beta_nwb = target_b;
            } else {
                flux->psi_alpha_nwb += (target_a - flux->psi_alpha_nwb) >> 5;
                flux->psi_beta_nwb += (target_b - flux->psi_beta_nwb) >> 5;
            }
        }
    }

    flux->v_alpha_prev_mv = v_alpha_mv;
    flux->v_beta_prev_mv = v_beta_mv;

    eta_a = flux->psi_alpha_nwb - li_a;
    eta_b = flux->psi_beta_nwb - li_b;
    flux->theta_flux = pe_atan2_u16(eta_b, eta_a);

    /* ---------------------------------------------------------------------
     * 3. 2nd-Order Fixed-Point Angle-Tracking PLL on Flux Angle
     * --------------------------------------------------------------------- */
    pll_err = (int32_t)(int16_t)(flux->theta_flux - (uint16_t)((uint32_t)flux->pll_theta_q16 >> 16));
    flux->pll_omega_q16 = clamp_i32(flux->pll_omega_q16 + (pll_err * 6),
                                    -(1500 << 16), (1500 << 16));
    flux->pll_theta_q16 += flux->pll_omega_q16 + (pll_err * 890);
    omega_e_flux = ((flux->pll_omega_q16 >> 8) * 1498) >> 8;

    /* ---------------------------------------------------------------------
     * 4. Smooth Speed-Dependent Blending (Hall -> Sensorless Flux Observer)
     * Use Hall speed when Hall sensors are healthy so standstill flux jitter
     * can never hold blend_q15 open at 0 RPM; fall back to flux speed only if
     * Hall is uninitialized or faulted.
     * --------------------------------------------------------------------- */
    if ((flux->hall_init != 0U) && (hall_fault == 0U)) {
        w_abs = abs_i32(omega_e_hall);
    } else {
        w_abs = abs_i32(omega_e_flux);
    }

    if (w_abs <= cfg->obs_omega_lo_mrad_s) {
        target_blend = 0U;
    } else if (w_abs >= cfg->obs_omega_hi_mrad_s) {
        target_blend = 32768U;
    } else {
        int32_t span = cfg->obs_omega_hi_mrad_s - cfg->obs_omega_lo_mrad_s;
        if (span < 1) {
            span = 1;
        }
        target_blend = (uint16_t)(((uint32_t)(w_abs - cfg->obs_omega_lo_mrad_s) * 32768UL) /
                                  (uint32_t)span);
    }

    /* Rate-limit blend transition (~32 ms full sweep) for bumpless torque */
    if (flux->blend_q15 + 64U < target_blend) {
        flux->blend_q15 = (uint16_t)(flux->blend_q15 + 64U);
    } else if (flux->blend_q15 > target_blend + 64U) {
        flux->blend_q15 = (uint16_t)(flux->blend_q15 - 64U);
    } else {
        flux->blend_q15 = target_blend;
    }

    angle_diff = (int16_t)(flux->theta_flux - flux->theta_hall);
    flux->theta_e = (uint16_t)(flux->theta_hall +
                               (((int32_t)angle_diff * (int32_t)flux->blend_q15) >> 15));

    flux->omega_e_mrad_s = omega_e_hall +
                           ((((omega_e_flux - omega_e_hall) >> 4) * (int32_t)flux->blend_q15) >> 11);
    flux->omega_m_mrad_s = ((flux->omega_e_mrad_s >> 2) * (int32_t)flux->inv_pp_q15_x2) >> 14;

    /* ---------------------------------------------------------------------
     * 5. Drift-Free Sector-Fused Unwrapped Mechanical Position Tracking
     * Anchors mechanical angle to exact integer Hall sector counts (zero
     * wrap drift across rapid reversals) + bounded sub-sector interpolation.
     * --------------------------------------------------------------------- */
    flux->prev_theta_e = flux->theta_e;
    if ((flux->hall_init != 0U) && (hall_fault == 0U)) {
        int32_t pp = (cfg->pole_pairs == 0U) ? 1 : (int32_t)cfg->pole_pairs;
        int32_t sub_u16 = clamp_i32((int32_t)(int16_t)(flux->theta_e - active_center),
                                    -5461, 5461);
        int32_t sub_mdeg = (sub_u16 * 5625) >> 10;
        /* Exact algebraic split: for any integer groups near mech_turns/pp,
         * groups*60000 + ((mech_turns - groups*pp)*60000)/pp == mech_turns*60000/pp */
        int32_t groups = (flux->mech_turns * (int32_t)flux->inv_pp_q15_x2) >> 16;
        int32_t rem_sec = flux->mech_turns - (groups * pp);
        int32_t rem_elec_mdeg = (rem_sec * 60000) + 30000 + sub_mdeg;
        flux->mech_pos_mdeg = (groups * 60000) +
                              (((rem_elec_mdeg >> 2) * (int32_t)flux->inv_pp_q15_x2) >> 14);
    }

    return hall_fault;
}
