/*
 * Longxiang Zero-OS — Unified 5-Mode Control Core & Deterministic Safety State Machine
 * Modes:
 *   1. PE_MODE_AUTO_ID          : On-board R (2-pt DC), L (HF square), Ke (active coast) virtual dyno
 *   2. PE_MODE_TORQUE           : Direct Iq/Id FOC + active bus-overvoltage regen braking clamp
 *   3. PE_MODE_HAPTIC_IMPEDANCE : Zero-backlash spring + damper + N-detent knob + sub-sector lock
 *   4. PE_MODE_REACTION_WHEEL   : Coupled 1-DOF IMU + hub-wheel self-balancing inverted pendulum
 *   5. PE_MODE_SAFETY_FAULT     : Sticky hardware/software fault latch until explicit clear
 */
#include "physics_engine.h"

_Static_assert(sizeof(pe_engine_t) <= 600U, "pe_engine_t exceeds 600-byte SRAM budget");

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

/* Convert milli-units (mdeg or mrad/s) to Q4 whole units: 131/8192 = 0.015991 ~= 16/1000 */
static int32_t milli_to_q4(int32_t milli)
{
    int32_t c = clamp_i32(milli, -10000000, 10000000);
    return (c * 131) >> 13;
}

static void autoid_reset(pe_autoid_state_t *a)
{
    a->sum_v = 0;
    a->sum_i = 0;
    a->v1_mv = 0;
    a->i1_ma = 0;
    a->v2_mv = 0;
    a->i2_ma = 0;
    a->v_ctrl_q12 = 0;
    a->hf_imax = -1000000;
    a->hf_imin = 1000000;
    a->hf_sum_pp = 0;
    a->ke_sum_emf = 0;
    a->ke_sum_omega = 0;
    a->id_r_mohm = 0U;
    a->id_l_uh = 0U;
    a->id_ke_uwb = 0U;
    a->stage_ticks = 0U;
    a->sample_cnt = 0U;
    a->stage = (uint8_t)PE_AUTOD_ALIGN;
    a->done = 0U;
}

void pe_config_default(pe_config_t *cfg)
{
    /* 27S/30P 36V BLDC hub wheel defaults */
    cfg->r_mohm = 350U;
    cfg->l_uh = 450U;
    cfg->ke_uwb = 55000U;
    cfg->pole_pairs = (uint16_t)PE_DEFAULT_POLE_PAIRS;
    cfg->foc_bw_rad_s = 1500U;

    /* 16.0 mA/LSB phase shunt, 16.0 mV/LSB VBUS divider, 833 ns EG2131 dead-time */
    cfg->adc_i_ma_per_lsb_q8 = 4096;
    cfg->adc_vbus_mv_per_lsb_q8 = 4096U;
    cfg->deadtime_comp_counts = 7U;

    /* Standard 120-deg electrical Hall table: 5->30, 4->90, 6->150, 2->210, 3->270, 1->330 */
    cfg->hall_angle_table[0] = 0U;
    cfg->hall_angle_table[1] = 60075U;
    cfg->hall_angle_table[2] = 38229U;
    cfg->hall_angle_table[3] = 49152U;
    cfg->hall_angle_table[4] = 16384U;
    cfg->hall_angle_table[5] = 5461U;
    cfg->hall_angle_table[6] = 27307U;
    cfg->hall_angle_table[7] = 0U;

    /* Safety & regen braking envelope for 36V pack / bench supply */
    cfg->i_max_ma = 15000;
    cfg->i_trip_ma = 25000;
    cfg->vbus_uv_mv = 18000U;
    cfg->vbus_regen_start_mv = 40000U;
    cfg->vbus_regen_max_mv = 42000U;
    cfg->vbus_ov_mv = 43500U;

    /* Observer crossover (~16..38 RPM) & IMU Mahony defaults (+-500 dps gyro) */
    cfg->obs_omega_lo_mrad_s = 25000;
    cfg->obs_omega_hi_mrad_s = 60000;
    cfg->obs_gamma_rad_s = 450U;
    cfg->imu_gyro_scale_q12 = 1091U;
    cfg->imu_pitch_trim_cdeg = 0;
    cfg->imu_roll_trim_cdeg = 0;
    cfg->imu_kp_mrad_s = 2000U;
    cfg->imu_ki_mrad_s2 = 50U;
    cfg->imu_timeout_ticks = 10U;
    cfg->hall_fault_ticks = 4U;
    cfg->rw_fall_deg = 45U;
    cfg->rw_sign = 1;
}

void pe_recalc_params(pe_engine_t *eng)
{
    pe_foc_recalc(&eng->foc, &eng->cfg);
    pe_flux_recalc(&eng->flux, &eng->cfg);
}

static void copy_bytes_no_libc(void *dst, const void *src, uint32_t n)
{
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    uint32_t i;
    for (i = 0U; i < n; i++) {
        d[i] = s[i];
    }
}

void pe_init(pe_engine_t *eng, const pe_config_t *cfg)
{
    if (cfg != (const pe_config_t *)0) {
        copy_bytes_no_libc(&eng->cfg, cfg, (uint32_t)sizeof(pe_config_t));
    } else {
        pe_config_default(&eng->cfg);
    }

    pe_foc_reset(&eng->foc);
    pe_foc_recalc(&eng->foc, &eng->cfg);
    pe_flux_reset(&eng->flux, &eng->cfg);
    pe_ahrs_reset(&eng->ahrs);
    autoid_reset(&eng->autoid);
    eng->autoid.stage = (uint8_t)PE_AUTOD_IDLE;

    eng->cmd_iq_ma = 0;
    eng->cmd_id_ma = 0;
    eng->rw_iq_target_ma = 0;

    /* Default haptic virtual spring + 12-detent ratchet knob */
    eng->haptic_target_mdeg = 0;
    eng->haptic_kp_ma_per_deg = 300;
    eng->haptic_kd_ma_per_rad_s = 450;
    eng->haptic_detent_count = 12U;
    eng->haptic_detent_amp_ma = 1200;

    /* Routh-Hurwitz proven 1-DOF reaction-wheel inverted pendulum gains */
    eng->rw_k_th_ma_per_deg = 564;
    eng->rw_k_w_ma_per_rad_s = 3636;
    eng->rw_k_wheel_ma_per_rad_s = 24;

    eng->active_iq_ref_ma = 0;
    eng->active_id_ref_ma = 0;
    eng->fault_flags = PE_FAULT_NONE;
    eng->slow_fault_req = PE_FAULT_NONE;
    eng->hw_ocp_sticky = 0U;
    eng->mode = (uint8_t)PE_MODE_IDLE;
    eng->pad = 0U;
}

uint8_t pe_set_mode(pe_engine_t *eng, pe_mode_t mode)
{
    /* Sticky fault guard: cannot leave SAFETY_FAULT without explicit pe_clear_faults() */
    if ((eng->fault_flags != PE_FAULT_NONE) || (eng->hw_ocp_sticky != 0U) ||
        (eng->mode == (uint8_t)PE_MODE_SAFETY_FAULT)) {
        eng->mode = (uint8_t)PE_MODE_SAFETY_FAULT;
        return 0U;
    }
    if ((uint8_t)mode > (uint8_t)PE_MODE_SAFETY_FAULT) {
        return 0U;
    }
    if (mode == PE_MODE_SAFETY_FAULT) {
        eng->mode = (uint8_t)PE_MODE_SAFETY_FAULT;
        return 1U;
    }

    if ((uint8_t)mode != eng->mode) {
        eng->foc.int_d_q12 = 0;
        eng->foc.int_q_q12 = 0;
        eng->foc.bemf_q_filt_mv = 0;
        eng->rw_iq_target_ma = 0;
        if (mode == PE_MODE_AUTO_ID) {
            autoid_reset(&eng->autoid);
        }
        eng->mode = (uint8_t)mode;
    }
    return 1U;
}

void pe_set_torque_cmd(pe_engine_t *eng, int32_t iq_ref_ma, int32_t id_ref_ma)
{
    eng->cmd_iq_ma = clamp_i32(iq_ref_ma, -eng->cfg.i_max_ma, eng->cfg.i_max_ma);
    eng->cmd_id_ma = clamp_i32(id_ref_ma, -eng->cfg.i_max_ma, eng->cfg.i_max_ma);
}

void pe_set_haptic_cmd(pe_engine_t *eng, int32_t target_mdeg,
                       int32_t kp_ma_per_deg, int32_t kd_ma_per_rad_s,
                       uint8_t detent_count, int32_t detent_amp_ma)
{
    eng->haptic_target_mdeg = target_mdeg;
    eng->haptic_kp_ma_per_deg = clamp_i32(kp_ma_per_deg, 0, 5000);
    eng->haptic_kd_ma_per_rad_s = clamp_i32(kd_ma_per_rad_s, 0, 5000);
    eng->haptic_detent_count = detent_count;
    eng->haptic_detent_amp_ma = clamp_i32(detent_amp_ma, 0, eng->cfg.i_max_ma);
}

void pe_set_rw_gains(pe_engine_t *eng, int32_t k_th_ma_per_deg,
                     int32_t k_w_ma_per_rad_s, int32_t k_wheel_ma_per_rad_s)
{
    eng->rw_k_th_ma_per_deg = k_th_ma_per_deg;
    eng->rw_k_w_ma_per_rad_s = k_w_ma_per_rad_s;
    eng->rw_k_wheel_ma_per_rad_s = k_wheel_ma_per_rad_s;
}

void pe_latch_hw_ocp(pe_engine_t *eng)
{
    eng->hw_ocp_sticky = 1U;
    eng->fault_flags = (uint16_t)(eng->fault_flags | PE_FAULT_OCP_HW);
    eng->mode = (uint8_t)PE_MODE_SAFETY_FAULT;
}

uint8_t pe_clear_faults(pe_engine_t *eng)
{
    eng->hw_ocp_sticky = 0U;
    eng->slow_fault_req = PE_FAULT_NONE;
    eng->fault_flags = PE_FAULT_NONE;
    eng->flux.hall_bad_cnt = 0U;
    eng->ahrs.timeout_cnt = 0U;
    eng->ahrs.freeze_cnt = 0U;
    eng->foc.int_d_q12 = 0;
    eng->foc.int_q_q12 = 0;
    eng->rw_iq_target_ma = 0;
    eng->active_iq_ref_ma = 0;
    eng->active_id_ref_ma = 0;
    /* Always return to safe disarmed IDLE, never directly into an active torque mode */
    eng->mode = (uint8_t)PE_MODE_IDLE;
    return 1U;
}

void pe_get_telemetry(const pe_engine_t *eng, pe_telemetry_t *tlm)
{
    /* Mechanical RPM * 10 from omega_m_mrad_s:
     * RPM*10 = omega_m_rad_s * (600 / (2*pi)) = omega_m_mrad_s * 0.095493
     * 0.095493 * 4096 = 391.14 -> (omega_m_mrad_s * 391) >> 12 */
    int32_t rpm_x10 = (clamp_i32(eng->flux.omega_m_mrad_s, -300000, 300000) * 391) >> 12;
    int32_t pitch_cdeg = eng->ahrs.pitch_mdeg / 10;
    int32_t roll_cdeg = eng->ahrs.roll_mdeg / 10;
    /* pitch_q15 = sin(pitch) using pitch_mdeg -> uint16 angle (746 / 4096) */
    uint16_t p_u16 = (uint16_t)(((eng->ahrs.pitch_mdeg >> 3) * 746) >> 9);

    tlm->iq_ma = eng->foc.iq_ma;
    tlm->id_ma = eng->foc.id_ma;
    tlm->mech_pos_mdeg = eng->flux.mech_pos_mdeg;
    tlm->id_r_mohm = eng->autoid.id_r_mohm;
    tlm->id_l_uh = eng->autoid.id_l_uh;
    tlm->id_ke_uwb = eng->autoid.id_ke_uwb;
    tlm->mech_rpm_x10 = (int16_t)clamp_i32(rpm_x10, -32767, 32767);
    tlm->pitch_cdeg = (int16_t)clamp_i32(pitch_cdeg, -32767, 32767);
    tlm->roll_cdeg = (int16_t)clamp_i32(roll_cdeg, -32767, 32767);
    tlm->pitch_q15 = pe_sin_q15(p_u16);
    tlm->vbus_mv = eng->foc.vbus_mv;
    tlm->elec_angle = eng->flux.theta_e;
    tlm->flux_blend_q15 = eng->flux.blend_q15;
    tlm->fault_flags = eng->fault_flags;
    tlm->mode = eng->mode;
    tlm->auto_id_done = eng->autoid.done;
    tlm->regen_clamp_active = eng->foc.regen_clamp_active;
    tlm->imu_valid = eng->ahrs.valid;
}

/* Active bus-overvoltage regenerative braking clamp */
static int32_t apply_regen_clamp(pe_engine_t *eng, int32_t iq_ref_ma, uint16_t vbus_mv)
{
    int32_t w_e = eng->flux.omega_e_mrad_s;
    uint8_t is_regen = 0U;

    eng->foc.regen_clamp_active = 0U;
    if (vbus_mv <= eng->cfg.vbus_regen_start_mv) {
        return iq_ref_ma;
    }

    if ((w_e > 5000) && (iq_ref_ma < 0)) {
        is_regen = 1U;
    } else if ((w_e < -5000) && (iq_ref_ma > 0)) {
        is_regen = 1U;
    } else if ((w_e >= -5000) && (w_e <= 5000) && (iq_ref_ma < 0)) {
        is_regen = 1U;
    }

    if (is_regen == 0U) {
        return iq_ref_ma;
    }

    eng->foc.regen_clamp_active = 1U;
    if (vbus_mv >= eng->cfg.vbus_regen_max_mv) {
        return 0;
    }

    {
        uint32_t span = (uint32_t)(eng->cfg.vbus_regen_max_mv - eng->cfg.vbus_regen_start_mv);
        uint32_t rem = (uint32_t)(eng->cfg.vbus_regen_max_mv - vbus_mv);
        uint32_t scale_q15 = (span > 0U) ? ((rem << 15) / span) : 0U;
        return (iq_ref_ma * (int32_t)scale_q15) >> 15;
    }
}

/* First-principles Auto-ID state machine (runs inside 15,625 Hz fast loop) */
static void step_mode_auto_id(pe_engine_t *eng, int32_t ia_ma, int32_t ib_ma,
                              uint16_t vbus_mv, uint16_t ccr_out[3])
{
    pe_autoid_state_t *a = &eng->autoid;
    int32_t i_alpha = eng->foc.i_alpha_ma;
    int32_t v_cmd = 0;
    int32_t v_lim = (int32_t)((vbus_mv > 3000U) ? (vbus_mv / 3U) : 1000U);

    a->stage_ticks++;

    switch ((pe_autoid_stage_t)a->stage) {
    case PE_AUTOD_ALIGN: {
        /* Gentle alignment to theta_e = 0 at 2000 mA */
        int32_t err = 2000 - i_alpha;
        a->v_ctrl_q12 = clamp_i32(a->v_ctrl_q12 + (err * 8), 0, v_lim << 12);
        v_cmd = clamp_i32((a->v_ctrl_q12 >> 12) + ((err * 128) >> 10), 0, v_lim);
        pe_foc_svpwm_ab(&eng->foc, &eng->cfg, v_cmd, 0, ia_ma, ib_ma, vbus_mv, ccr_out);
        if (a->stage_ticks >= 1024U) {
            a->stage = (uint8_t)PE_AUTOD_R_LOW;
            a->stage_ticks = 0U;
            a->sum_v = 0;
            a->sum_i = 0;
        }
        break;
    }

    case PE_AUTOD_R_LOW: {
        /* Point 1: regulate i_alpha = 2000 mA, then hold constant V and average 256 ticks */
        if (a->stage_ticks <= 512U) {
            int32_t err = 2000 - i_alpha;
            a->v_ctrl_q12 = clamp_i32(a->v_ctrl_q12 + (err * 8), 0, v_lim << 12);
            v_cmd = clamp_i32((a->v_ctrl_q12 >> 12) + ((err * 128) >> 10), 0, v_lim);
        } else {
            v_cmd = clamp_i32(a->v_ctrl_q12 >> 12, 0, v_lim);
            a->sum_v += eng->foc.v_alpha_mv;
            a->sum_i += i_alpha;
        }
        pe_foc_svpwm_ab(&eng->foc, &eng->cfg, v_cmd, 0, ia_ma, ib_ma, vbus_mv, ccr_out);
        if (a->stage_ticks >= 768U) {
            a->v1_mv = a->sum_v >> 8;
            a->i1_ma = a->sum_i >> 8;
            a->stage = (uint8_t)PE_AUTOD_R_HIGH;
            a->stage_ticks = 0U;
            a->sum_v = 0;
            a->sum_i = 0;
        }
        break;
    }

    case PE_AUTOD_R_HIGH: {
        /* Point 2: regulate i_alpha = 5000 mA -> differential R = (V2-V1)/(I2-I1)
         * cancels inverter dead-time & diode voltage drops identically! */
        if (a->stage_ticks <= 512U) {
            int32_t err = 5000 - i_alpha;
            a->v_ctrl_q12 = clamp_i32(a->v_ctrl_q12 + (err * 8), 0, v_lim << 12);
            v_cmd = clamp_i32((a->v_ctrl_q12 >> 12) + ((err * 128) >> 10), 0, v_lim);
        } else {
            v_cmd = clamp_i32(a->v_ctrl_q12 >> 12, 0, v_lim);
            a->sum_v += eng->foc.v_alpha_mv;
            a->sum_i += i_alpha;
        }
        pe_foc_svpwm_ab(&eng->foc, &eng->cfg, v_cmd, 0, ia_ma, ib_ma, vbus_mv, ccr_out);
        if (a->stage_ticks >= 768U) {
            int32_t dv;
            int32_t di;
            a->v2_mv = a->sum_v >> 8;
            a->i2_ma = a->sum_i >> 8;
            dv = a->v2_mv - a->v1_mv;
            di = a->i2_ma - a->i1_ma;
            if ((dv > 20) && (di > 200)) {
                a->id_r_mohm = ((uint32_t)dv * 1000UL) / (uint32_t)di;
            } else if ((a->v2_mv > 20) && (a->i2_ma > 200)) {
                a->id_r_mohm = ((uint32_t)a->v2_mv * 1000UL) / (uint32_t)a->i2_ma;
            }
            a->stage = (uint8_t)PE_AUTOD_L_HF;
            a->stage_ticks = 0U;
            a->hf_imax = -1000000;
            a->hf_imin = 1000000;
            a->hf_sum_pp = 0;
        }
        break;
    }

    case PE_AUTOD_L_HF: {
        /* High-frequency square wave +-V_hf (T_h = 4 ticks = 256 us) riding on
         * positive DC bias (v1+v2)/2 (~3.5 A) so phase currents never cross zero
         * -> dead-time offset stays constant and cancels completely! */
        int32_t v_dc = (a->v1_mv + a->v2_mv) >> 1;
        int32_t v_hf = 2500;
        int32_t max_hf = (int32_t)(vbus_mv / 6U);
        uint16_t sub = (uint16_t)((a->stage_ticks - 1U) & 7U);

        if (v_hf > max_hf) {
            v_hf = max_hf;
        }
        if (v_hf < 500) {
            v_hf = 500;
        }
        v_cmd = (sub < 4U) ? (v_dc + v_hf) : (v_dc - v_hf);
        pe_foc_svpwm_ab(&eng->foc, &eng->cfg, v_cmd, 0, ia_ma, ib_ma, vbus_mv, ccr_out);

        /* Skip first 16 cycles (128 ticks), average peak-to-peak over next 64 cycles */
        if (a->stage_ticks > 128U) {
            if (i_alpha > a->hf_imax) {
                a->hf_imax = i_alpha;
            }
            if (i_alpha < a->hf_imin) {
                a->hf_imin = i_alpha;
            }
            if (sub == 7U) {
                a->hf_sum_pp += (a->hf_imax - a->hf_imin);
                a->hf_imax = -1000000;
                a->hf_imin = 1000000;
            }
        }

        if (a->stage_ticks >= 640U) {
            int32_t di_pp = a->hf_sum_pp >> 6;
            if (di_pp > 40) {
                /* L_uH = V_hf_mV * T_h_us / dI_pp_mA */
                a->id_l_uh = ((uint32_t)v_hf * 256UL) / (uint32_t)di_pp;
            }
            /* Update live R & L immediately before Ke spin-up */
            if ((a->id_r_mohm >= 20U) && (a->id_r_mohm <= 20000U)) {
                eng->cfg.r_mohm = a->id_r_mohm;
            }
            if ((a->id_l_uh >= 20U) && (a->id_l_uh <= 50000U)) {
                eng->cfg.l_uh = a->id_l_uh;
            }
            pe_recalc_params(eng);
            eng->foc.int_d_q12 = 0;
            eng->foc.int_q_q12 = 0;

            a->stage = (uint8_t)PE_AUTOD_KE_SPIN;
            a->stage_ticks = 0U;
            a->sample_cnt = 0U;
            a->ke_sum_emf = 0;
            a->ke_sum_omega = 0;
        }
        break;
    }

    case PE_AUTOD_KE_SPIN: {
        /* Gentle Hall-commutated spin-up to ~120 rad/s electrical (~76 RPM) */
        pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                    eng->flux.theta_hall, eng->flux.omega_e_mrad_s,
                    0, 3000, ccr_out);
        if ((abs_i32(eng->flux.omega_e_mrad_s) >= 120000) || (a->stage_ticks >= 2344U)) {
            a->stage = (uint8_t)PE_AUTOD_KE_COAST;
            a->stage_ticks = 0U;
            a->sample_cnt = 0U;
            a->ke_sum_emf = 0;
            a->ke_sum_omega = 0;
        }
        break;
    }

    case PE_AUTOD_KE_COAST: {
        /* Active zero-current coast: with id=iq=0, FOC v_q = omega_e * Ke directly! */
        pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                    eng->flux.theta_hall, eng->flux.omega_e_mrad_s,
                    0, 0, ccr_out);
        if ((a->stage_ticks > 256U) && (a->sample_cnt < 1024U)) {
            int32_t w_e = eng->flux.omega_e_mrad_s;
            if ((abs_i32(w_e) >= 30000) && (abs_i32(eng->foc.iq_ma) < 800)) {
                int32_t vr_q = (eng->foc.iq_ma * eng->foc.r_mul_q12) >> 12;
                int32_t emf_mv = eng->foc.vq_mv - vr_q;
                if (w_e < 0) {
                    emf_mv = -emf_mv;
                    w_e = -w_e;
                }
                if (emf_mv > 100) {
                    a->ke_sum_emf += emf_mv;
                    a->ke_sum_omega += (w_e >> 4);
                    a->sample_cnt++;
                }
            }
        }
        if ((a->stage_ticks >= 1536U) || (a->sample_cnt >= 1024U)) {
            if ((a->sample_cnt >= 64U) && (a->ke_sum_omega > 1000)) {
                int32_t avg_emf = a->ke_sum_emf / (int32_t)a->sample_cnt;
                int32_t avg_w = a->ke_sum_omega / (int32_t)a->sample_cnt;
                if ((avg_emf > 100) && (avg_w > 100)) {
                    uint32_t ke = ((uint32_t)avg_emf * 62500UL) / (uint32_t)avg_w;
                    a->id_ke_uwb = ke;
                    if ((ke >= 5000U) && (ke <= 300000U)) {
                        eng->cfg.ke_uwb = ke;
                        pe_recalc_params(eng);
                    }
                }
            }
            a->done = 1U;
            a->stage = (uint8_t)PE_AUTOD_DONE;
            a->stage_ticks = 0U;
        }
        break;
    }

    case PE_AUTOD_DONE:
    case PE_AUTOD_IDLE:
    default:
        pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                    eng->flux.theta_e, eng->flux.omega_e_mrad_s,
                    0, 0, ccr_out);
        break;
    }
}

/* Programmable zero-backlash haptic spring + damper + N-detent knob */
static void step_mode_haptic(pe_engine_t *eng, int32_t ia_ma, int32_t ib_ma,
                             uint16_t vbus_mv, uint16_t ccr_out[3])
{
    int32_t err_mdeg = eng->haptic_target_mdeg - eng->flux.mech_pos_mdeg;
    int32_t eq_mdeg = eng->haptic_target_mdeg;
    int32_t dist_eq_mdeg;
    int32_t iq_spring = 0;
    int32_t iq_damp = 0;
    int32_t iq_detent = 0;
    int32_t iq_cmd;

    /* Find nearest detent equilibrium when operating in pure detent mode (Kp == 0) */
    if ((eng->haptic_kp_ma_per_deg == 0) && (eng->haptic_detent_count > 0U)) {
        int32_t step_mdeg = 360000 / (int32_t)eng->haptic_detent_count;
        if (step_mdeg > 0) {
            int32_t rel = eng->flux.mech_pos_mdeg - eng->haptic_target_mdeg;
            int32_t half = step_mdeg >> 1;
            int32_t idx = (rel >= 0) ? ((rel + half) / step_mdeg)
                                     : ((rel - half) / step_mdeg);
            eq_mdeg = eng->haptic_target_mdeg + (idx * step_mdeg);
        }
    }

    dist_eq_mdeg = abs_i32(eq_mdeg - eng->flux.mech_pos_mdeg);

    /* Sub-sector synchronous magnetic-detent locking inside +-3.0 deg of equilibrium:
     * regulates d-axis holding current along exact theta_e_eq while setting
     * v_q = -R_add * i_q (passive virtual shunt resistor -> unconditionally
     * overdamped settling to <0.2 deg steady-state error with zero Hall chatter!). */
    if ((dist_eq_mdeg <= 3000) && (abs_i32(eng->flux.omega_m_mrad_s) < 2500)) {
        int32_t pp = (eng->cfg.pole_pairs == 0U) ? 1 : (int32_t)eng->cfg.pole_pairs;
        int32_t elec_rev_mdeg = 360000 / pp;
        int32_t eq_mod = (elec_rev_mdeg > 0) ? (eq_mdeg % elec_rev_mdeg) : 0;
        uint16_t theta_e_eq = (uint16_t)(((eq_mod * pp) * 746) >> 12);
        int32_t s14 = (int32_t)pe_sin_q15(theta_e_eq) >> 1;
        int32_t c14 = (int32_t)pe_cos_q15(theta_e_eq) >> 1;
        int32_t i_alpha = eng->foc.i_alpha_ma;
        int32_t i_beta = eng->foc.i_beta_ma;
        int32_t id_eq = (i_alpha * c14 + i_beta * s14) >> 14;
        int32_t iq_eq = (-i_alpha * s14 + i_beta * c14) >> 14;
        int32_t i_lock = clamp_i32((eng->haptic_kp_ma_per_deg * 4) +
                                   eng->haptic_detent_amp_ma,
                                   1000, 4500);
        int32_t err_d = i_lock - id_eq;
        int32_t v_max_mv = ((int32_t)((vbus_mv < 1000U) ? 1000U : vbus_mv) * 17900) >> 15;
        int32_t v_lim_q12 = v_max_mv << 12;
        int32_t vd_mv;
        int32_t vq_mv;
        int32_t va_mv;
        int32_t vb_mv;

        eng->foc.id_ma = id_eq;
        eng->foc.iq_ma = iq_eq;
        eng->foc.int_d_q12 = clamp_i32(eng->foc.int_d_q12 + (err_d * eng->foc.ki_dt_q12),
                                       -v_lim_q12, v_lim_q12);
        eng->foc.int_q_q12 = 0;

        vd_mv = clamp_i32(((err_d * eng->foc.kp_q10) >> 10) + (eng->foc.int_d_q12 >> 12),
                          -v_max_mv, v_max_mv);
        /* Passive virtual series resistance R_add = 0.65 Ohm (~2662/4096) on q-axis */
        vq_mv = clamp_i32(-((iq_eq * 2662) >> 12), -v_max_mv, v_max_mv);

        eng->foc.vd_mv = vd_mv;
        eng->foc.vq_mv = vq_mv;
        eng->active_id_ref_ma = i_lock;
        eng->active_iq_ref_ma = 0;
        eng->foc.regen_clamp_active = 0U;

        va_mv = (vd_mv * c14 - vq_mv * s14) >> 14;
        vb_mv = (vd_mv * s14 + vq_mv * c14) >> 14;
        pe_foc_svpwm_ab(&eng->foc, &eng->cfg, va_mv, vb_mv, ia_ma, ib_ma, vbus_mv, ccr_out);
        return;
    }

    /* Full-range impedance control: tau = Kp*e - Kd*w - A_detent*sin(N*(theta - target)) */
    if (eng->haptic_kp_ma_per_deg > 0) {
        int32_t err_q4 = milli_to_q4(clamp_i32(err_mdeg, -360000, 360000));
        iq_spring = (err_q4 * eng->haptic_kp_ma_per_deg) >> 4;
    }
    if (eng->haptic_kd_ma_per_rad_s > 0) {
        int32_t w_q4 = milli_to_q4(eng->flux.omega_m_mrad_s);
        iq_damp = -((w_q4 * eng->haptic_kd_ma_per_rad_s) >> 4);
    }
    if ((eng->haptic_detent_count > 0U) && (eng->haptic_detent_amp_ma > 0)) {
        int32_t rel_mdeg = clamp_i32(-err_mdeg, -3600000, 3600000);
        uint16_t mech_u16 = (uint16_t)(((rel_mdeg >> 3) * 746) >> 9);
        uint16_t det_phase = (uint16_t)((uint32_t)mech_u16 * (uint32_t)eng->haptic_detent_count);
        iq_detent = -((eng->haptic_detent_amp_ma * (int32_t)pe_sin_q15(det_phase)) >> 15);
    }

    iq_cmd = clamp_i32(iq_spring + iq_damp + iq_detent,
                       -eng->cfg.i_max_ma, eng->cfg.i_max_ma);
    iq_cmd = apply_regen_clamp(eng, iq_cmd, vbus_mv);

    eng->active_id_ref_ma = 0;
    eng->active_iq_ref_ma = iq_cmd;
    pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                eng->flux.theta_e, eng->flux.omega_e_mrad_s,
                0, iq_cmd, ccr_out);
}

void pe_fast_tick(pe_engine_t *eng, const pe_fast_in_t *in, pe_fast_out_t *out)
{
    int32_t ia_ma = ((int32_t)in->ia_adc_delta * eng->cfg.adc_i_ma_per_lsb_q8) >> 8;
    int32_t ib_ma = ((int32_t)in->ib_adc_delta * eng->cfg.adc_i_ma_per_lsb_q8) >> 8;
    int32_t ic_ma = -(ia_ma + ib_ma);
    uint16_t vbus_mv = (uint16_t)(((uint32_t)in->vbus_adc * eng->cfg.adc_vbus_mv_per_lsb_q8) >> 8);
    int32_t i_alpha;
    int32_t i_beta;
    uint8_t hall_fault;
    uint16_t new_faults = eng->slow_fault_req;
    uint8_t active_mode;

    eng->foc.vbus_mv = vbus_mv;

    /* 1. Hardware OCP & electrical protection checks */
    if ((in->hw_ocp_latched != 0U) || (eng->hw_ocp_sticky != 0U)) {
        eng->hw_ocp_sticky = 1U;
        new_faults = (uint16_t)(new_faults | PE_FAULT_OCP_HW);
    }
    if (vbus_mv > eng->cfg.vbus_ov_mv) {
        new_faults = (uint16_t)(new_faults | PE_FAULT_VBUS_OV);
    }
    active_mode = ((eng->mode != (uint8_t)PE_MODE_IDLE) &&
                   (eng->mode != (uint8_t)PE_MODE_SAFETY_FAULT)) ? 1U : 0U;
    if ((active_mode != 0U) && (vbus_mv < eng->cfg.vbus_uv_mv)) {
        new_faults = (uint16_t)(new_faults | PE_FAULT_VBUS_UV);
    }
    if ((abs_i32(ia_ma) > eng->cfg.i_trip_ma) ||
        (abs_i32(ib_ma) > eng->cfg.i_trip_ma) ||
        (abs_i32(ic_ma) > eng->cfg.i_trip_ma)) {
        new_faults = (uint16_t)(new_faults | PE_FAULT_OVERCURR);
    }

    /* 2. Always update Clarke & Hybrid Hall + Flux Observer using previous-tick v_ab */
    pe_foc_clarke(ia_ma, ib_ma, &i_alpha, &i_beta);
    eng->foc.i_alpha_ma = i_alpha;
    eng->foc.i_beta_ma = i_beta;

    hall_fault = pe_flux_step(&eng->flux, &eng->cfg,
                              eng->foc.v_alpha_mv, eng->foc.v_beta_mv,
                              i_alpha, i_beta,
                              in->hall_state, in->hall_period_ticks, in->hall_edge);
    if (hall_fault != 0U) {
        new_faults = (uint16_t)(new_faults | PE_FAULT_HALL);
    }

    /* 3. Sticky safety fault latch */
    if (new_faults != PE_FAULT_NONE) {
        eng->fault_flags = (uint16_t)(eng->fault_flags | new_faults);
        eng->mode = (uint8_t)PE_MODE_SAFETY_FAULT;
    }

    /* 4. Safe disarmed output for IDLE or SAFETY_FAULT */
    if ((eng->fault_flags != PE_FAULT_NONE) ||
        (eng->mode == (uint8_t)PE_MODE_SAFETY_FAULT) ||
        (eng->mode == (uint8_t)PE_MODE_IDLE)) {
        eng->foc.int_d_q12 = 0;
        eng->foc.int_q_q12 = 0;
        eng->foc.vd_mv = 0;
        eng->foc.vq_mv = 0;
        eng->foc.v_alpha_mv = 0;
        eng->foc.v_beta_mv = 0;
        eng->foc.regen_clamp_active = 0U;
        eng->active_iq_ref_ma = 0;
        eng->active_id_ref_ma = 0;

        out->ccr[0] = 0U;
        out->ccr[1] = 0U;
        out->ccr[2] = 0U;
        out->pwm_enable = 0U;
        out->regen_clamp_active = 0U;
        out->fault_flags = eng->fault_flags;
        out->mode = eng->mode;
        return;
    }

    /* 5. Dispatch active operating mode */
    switch ((pe_mode_t)eng->mode) {
    case PE_MODE_AUTO_ID:
        step_mode_auto_id(eng, ia_ma, ib_ma, vbus_mv, out->ccr);
        break;

    case PE_MODE_TORQUE: {
        int32_t iq_ref = apply_regen_clamp(eng, eng->cmd_iq_ma, vbus_mv);
        int32_t id_ref = eng->cmd_id_ma;
        eng->active_iq_ref_ma = iq_ref;
        eng->active_id_ref_ma = id_ref;
        pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                    eng->flux.theta_e, eng->flux.omega_e_mrad_s,
                    id_ref, iq_ref, out->ccr);
        break;
    }

    case PE_MODE_HAPTIC_IMPEDANCE:
        step_mode_haptic(eng, ia_ma, ib_ma, vbus_mv, out->ccr);
        break;

    case PE_MODE_REACTION_WHEEL: {
        int32_t iq_ref = apply_regen_clamp(eng, eng->rw_iq_target_ma, vbus_mv);
        eng->active_iq_ref_ma = iq_ref;
        eng->active_id_ref_ma = 0;
        pe_foc_step(&eng->foc, &eng->cfg, ia_ma, ib_ma, vbus_mv,
                    eng->flux.theta_e, eng->flux.omega_e_mrad_s,
                    0, iq_ref, out->ccr);
        break;
    }

    case PE_MODE_IDLE:
    case PE_MODE_SAFETY_FAULT:
    default:
        out->ccr[0] = 0U;
        out->ccr[1] = 0U;
        out->ccr[2] = 0U;
        out->pwm_enable = 0U;
        out->regen_clamp_active = 0U;
        out->fault_flags = eng->fault_flags;
        out->mode = eng->mode;
        return;
    }

    out->pwm_enable = 1U;
    out->regen_clamp_active = eng->foc.regen_clamp_active;
    out->fault_flags = eng->fault_flags;
    out->mode = eng->mode;
}

void pe_slow_tick(pe_engine_t *eng, const pe_slow_in_t *in, pe_slow_out_t *out)
{
    uint8_t imu_fault;

    /* 1. Apply incoming UART2 / host command packet if present */
    if (in->cmd_valid != 0U) {
        const pe_cmd_t *c = &in->cmd;
        if (c->clear_fault != 0U) {
            (void)pe_clear_faults(eng);
        }
        if (c->arm == 0U) {
            if (eng->fault_flags == PE_FAULT_NONE) {
                (void)pe_set_mode(eng, PE_MODE_IDLE);
            }
        } else if (eng->fault_flags == PE_FAULT_NONE) {
            if (pe_set_mode(eng, (pe_mode_t)c->mode) != 0U) {
                if (c->mode == (uint8_t)PE_MODE_TORQUE) {
                    pe_set_torque_cmd(eng, c->iq_ref_ma, c->id_ref_ma);
                } else if (c->mode == (uint8_t)PE_MODE_HAPTIC_IMPEDANCE) {
                    eng->haptic_target_mdeg = c->iq_ref_ma;
                    if (c->update_params != 0U) {
                        pe_set_haptic_cmd(eng, c->iq_ref_ma, c->param_a, c->param_b,
                                          c->detent_count, c->param_c);
                    }
                } else if (c->mode == (uint8_t)PE_MODE_REACTION_WHEEL) {
                    if (c->update_params != 0U) {
                        pe_set_rw_gains(eng, c->param_a, c->param_b, c->param_c);
                    }
                }
            }
        }
    }

    /* 2. Run 390.625 Hz Fixed-Point Mahony AHRS */
    imu_fault = pe_ahrs_step(&eng->ahrs, &eng->cfg, in->accel, in->gyro, in->imu_valid);

    /* 3. Reaction-Wheel Coupled 1-DOF Inverted Pendulum Control Law */
    if (eng->mode == (uint8_t)PE_MODE_REACTION_WHEEL) {
        if (imu_fault != 0U) {
            eng->rw_iq_target_ma = 0;
            eng->slow_fault_req = (uint16_t)(eng->slow_fault_req | PE_FAULT_IMU_TIMEOUT);
            eng->fault_flags = (uint16_t)(eng->fault_flags | PE_FAULT_IMU_TIMEOUT);
            eng->mode = (uint8_t)PE_MODE_SAFETY_FAULT;
        } else if (eng->ahrs.valid != 0U) {
            int32_t tilt_mdeg = eng->ahrs.pitch_mdeg * (int32_t)eng->cfg.rw_sign;
            int32_t gyro_mrad_s = eng->ahrs.gyro_mrad_s[1] * (int32_t)eng->cfg.rw_sign;
            int32_t wheel_mrad_s = eng->flux.omega_m_mrad_s;
            int32_t fall_mdeg = (int32_t)eng->cfg.rw_fall_deg * 1000;

            if (abs_i32(tilt_mdeg) > fall_mdeg) {
                eng->rw_iq_target_ma = 0;
            } else {
                int32_t tilt_q4 = milli_to_q4(tilt_mdeg);
                int32_t gyro_q4 = milli_to_q4(gyro_mrad_s);
                int32_t wheel_q4 = milli_to_q4(wheel_mrad_s);
                int32_t iq_rw = ((tilt_q4 * eng->rw_k_th_ma_per_deg) >> 4) +
                                ((gyro_q4 * eng->rw_k_w_ma_per_rad_s) >> 4) +
                                ((wheel_q4 * eng->rw_k_wheel_ma_per_rad_s) >> 4);
                eng->rw_iq_target_ma = clamp_i32(iq_rw, -eng->cfg.i_max_ma, eng->cfg.i_max_ma);
            }
        } else {
            eng->rw_iq_target_ma = 0;
        }
    } else {
        eng->rw_iq_target_ma = 0;
    }

    /* 4. Populate outputs & compact telemetry snapshot */
    out->iq_target_ma = eng->active_iq_ref_ma;
    out->id_target_ma = eng->active_id_ref_ma;
    pe_get_telemetry(eng, &out->tlm);
}
