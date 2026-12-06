/*
 * Longxiang Zero-OS — Pure Q15/Fixed-Point FOC & Min-Max SVPWM Core
 * Clean-room derivation from Maxwell/Lorentz/Clarke/Park equations.
 * Zero floating-point operations; zero 64-bit divisions.
 */
#include "physics_engine.h"

/* Quarter-wave sine table for [0, pi/2] in 64 steps, Q15 (32767 = 1.0) */
static const uint16_t k_sin_q15_lut[65] = {
        0U,   804U,  1608U,  2410U,  3212U,  4011U,  4808U,  5602U,
     6393U,  7179U,  7962U,  8739U,  9512U, 10278U, 11039U, 11793U,
    12539U, 13279U, 14010U, 14732U, 15446U, 16151U, 16846U, 17530U,
    18204U, 18868U, 19519U, 20159U, 20787U, 21403U, 22005U, 22594U,
    23170U, 23731U, 24279U, 24811U, 25329U, 25832U, 26319U, 26790U,
    27245U, 27683U, 28105U, 28510U, 28898U, 29268U, 29621U, 29956U,
    30273U, 30571U, 30852U, 31113U, 31356U, 31580U, 31785U, 31971U,
    32137U, 32285U, 32412U, 32521U, 32609U, 32678U, 32728U, 32757U,
    32767U
};

/* First-octant atan(i/64) mapped to uint16 angle (8192 = 45.0 deg) */
static const uint16_t k_atan_u16_lut[65] = {
       0U,  163U,  326U,  489U,  651U,  813U,  975U, 1136U,
    1297U, 1457U, 1617U, 1775U, 1933U, 2090U, 2246U, 2401U,
    2555U, 2708U, 2860U, 3010U, 3159U, 3307U, 3453U, 3599U,
    3742U, 3884U, 4025U, 4164U, 4302U, 4438U, 4572U, 4705U,
    4836U, 4966U, 5094U, 5220U, 5344U, 5467U, 5589U, 5708U,
    5826U, 5943U, 6058U, 6171U, 6282U, 6392U, 6500U, 6607U,
    6712U, 6815U, 6917U, 7018U, 7117U, 7214U, 7310U, 7405U,
    7498U, 7589U, 7679U, 7768U, 7856U, 7942U, 8026U, 8110U,
    8192U
};

/* Standard 120-deg electrical Hall sequence (H_A<<2 | H_B<<1 | H_C) for sectors 0..5 */
static const uint8_t k_sec_to_hall[6] = { 5U, 4U, 6U, 2U, 3U, 1U };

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

static uint32_t abs_u32(int32_t v)
{
    if (v < 0) {
        return (uint32_t)(-(v + 1)) + 1U;
    }
    return (uint32_t)v;
}

int16_t pe_sin_q15(uint16_t angle_u16)
{
    uint16_t quad = (uint16_t)(angle_u16 >> 14);
    uint16_t phase = (uint16_t)(angle_u16 & 0x3FFFU);
    int32_t val;

    if ((quad & 1U) != 0U) {
        phase = (uint16_t)(0x4000U - phase);
    }

    if (phase == 0x4000U) {
        val = 32767;
    } else {
        uint16_t idx = (uint16_t)(phase >> 8);
        uint16_t frac = (uint16_t)(phase & 0xFFU);
        int32_t y0 = (int32_t)k_sin_q15_lut[idx];
        int32_t y1 = (int32_t)k_sin_q15_lut[idx + 1U];
        val = y0 + (((y1 - y0) * (int32_t)frac) >> 8);
    }

    if (quad >= 2U) {
        val = -val;
    }
    return (int16_t)val;
}

int16_t pe_cos_q15(uint16_t angle_u16)
{
    return pe_sin_q15((uint16_t)(angle_u16 + 16384U));
}

uint16_t pe_atan2_u16(int32_t y, int32_t x)
{
    uint32_t ax = abs_u32(x);
    uint32_t ay = abs_u32(y);
    uint32_t num;
    uint32_t den;
    uint8_t swap;
    uint32_t u;
    uint32_t idx;
    uint32_t frac;
    uint32_t ang;

    if ((ax == 0U) && (ay == 0U)) {
        return 0U;
    }

    if (ay > ax) {
        num = ax;
        den = ay;
        swap = 1U;
    } else {
        num = ay;
        den = ax;
        swap = 0U;
    }

    /* Scale both down so den <= 65535 and (num << 12) fits in uint32_t */
    if (den >= (1UL << 24)) {
        num >>= 12;
        den >>= 12;
    } else if (den >= (1UL << 16)) {
        num >>= 8;
        den >>= 8;
    }
    while (den >= 65536U) {
        num >>= 1;
        den >>= 1;
    }
    if (den == 0U) {
        den = 1U;
    }

    u = (num << 12) / den;
    if (u >= 4096U) {
        ang = k_atan_u16_lut[64];
    } else {
        idx = u >> 6;
        frac = u & 63U;
        ang = (uint32_t)k_atan_u16_lut[idx] +
              ((((uint32_t)k_atan_u16_lut[idx + 1U] -
                 (uint32_t)k_atan_u16_lut[idx]) * frac) >> 6);
    }

    if (swap != 0U) {
        ang = 16384U - ang;
    }
    if (x < 0) {
        ang = 32768U - ang;
    }
    if (y < 0) {
        ang = (65536U - ang) & 0xFFFFU;
    }
    return (uint16_t)ang;
}

uint32_t pe_isqrt_u32(uint32_t x)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30;

    while (bit > x) {
        bit >>= 2;
    }
    while (bit != 0U) {
        if (x >= (res + bit)) {
            x -= (res + bit);
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

uint8_t pe_hall_from_angle(uint16_t theta_e)
{
    uint32_t sec = ((uint32_t)theta_e * 6U) >> 16;
    if (sec > 5U) {
        sec = 5U;
    }
    return k_sec_to_hall[sec];
}

void pe_foc_reset(pe_foc_state_t *foc)
{
    foc->int_d_q12 = 0;
    foc->int_q_q12 = 0;
    foc->id_ma = 0;
    foc->iq_ma = 0;
    foc->i_alpha_ma = 0;
    foc->i_beta_ma = 0;
    foc->vd_mv = 0;
    foc->vq_mv = 0;
    foc->v_alpha_mv = 0;
    foc->v_beta_mv = 0;
    foc->bemf_q_filt_mv = 0;
    foc->sat_flag = 0U;
    foc->regen_clamp_active = 0U;
}

void pe_foc_recalc(pe_foc_state_t *foc, const pe_config_t *cfg)
{
    /* Pole-zero cancelled current loop gains: Kp = L * bw, Ki = R * bw */
    uint32_t kp = (cfg->l_uh * (uint32_t)cfg->foc_bw_rad_s) / 977U;
    uint32_t ki = (cfg->r_mohm * (uint32_t)cfg->foc_bw_rad_s) / 3815U;

    if (kp < 32U) {
        kp = 32U;
    } else if (kp > 32768U) {
        kp = 32768U;
    }
    if (ki < 4U) {
        ki = 4U;
    } else if (ki > 8192U) {
        ki = 8192U;
    }

    foc->kp_q10 = (int32_t)kp;
    foc->ki_dt_q12 = (int32_t)ki;
    foc->r_mul_q12 = (int32_t)((cfg->r_mohm * 4096U + 500U) / 1000U);
    foc->ke_ff_scale = (int32_t)((cfg->ke_uwb + 30U) / 61U);
}

void pe_foc_clarke(int32_t ia_ma, int32_t ib_ma, int32_t *i_alpha, int32_t *i_beta)
{
    /* Amplitude-invariant Clarke: i_a = ia, i_b = (ia + 2*ib) / sqrt(3)
     * 1/sqrt(3) in Q14 = 9459 (safe up to +-75 A in int32_t). */
    *i_alpha = ia_ma;
    *i_beta = ((ia_ma + (ib_ma << 1)) * 9459) >> 14;
}

static int32_t deadtime_comp_phase(int32_t i_ma, uint16_t max_cnt)
{
    int32_t c = (int32_t)max_cnt;
    if (c <= 0) {
        return 0;
    }
    if (i_ma >= 256) {
        return c;
    }
    if (i_ma <= -256) {
        return -c;
    }
    return (i_ma * c) >> 8;
}

void pe_foc_svpwm_ab(pe_foc_state_t *foc, const pe_config_t *cfg,
                     int32_t v_alpha_mv, int32_t v_beta_mv,
                     int32_t ia_ma, int32_t ib_ma, uint16_t vbus_mv,
                     uint16_t ccr_out[3])
{
    uint32_t vbus_safe = (vbus_mv < 1000U) ? 1000U : (uint32_t)vbus_mv;
    /* Inscribed SVPWM circle limit: 0.946 * Vbus / sqrt(3) = 0.5463 * Vbus */
    int32_t v_max_mv = ((int32_t)vbus_safe * 17900) >> 15;
    int32_t va_s = v_alpha_mv >> 2;
    int32_t vb_s = v_beta_mv >> 2;
    int32_t vm_s = v_max_mv >> 2;
    uint32_t mag_sq = (uint32_t)(va_s * va_s) + (uint32_t)(vb_s * vb_s);
    uint32_t max_sq = (uint32_t)(vm_s * vm_s);
    uint32_t inv_vbus_q28;
    int32_t u_alpha;
    int32_t u_beta;
    int32_t u_a;
    int32_t u_b;
    int32_t u_c;
    int32_t u_max;
    int32_t u_min;
    int32_t u_0;
    int32_t ic_ma;
    int32_t c0;
    int32_t c1;
    int32_t c2;

    if ((mag_sq > max_sq) && (mag_sq > 0U)) {
        uint32_t mag = pe_isqrt_u32(mag_sq);
        if (mag > 0U) {
            uint32_t scale_q15 = ((uint32_t)vm_s << 15) / mag;
            v_alpha_mv = (v_alpha_mv * (int32_t)scale_q15) >> 15;
            v_beta_mv = (v_beta_mv * (int32_t)scale_q15) >> 15;
        }
        foc->sat_flag = 1U;
    }

    foc->v_alpha_mv = v_alpha_mv;
    foc->v_beta_mv = v_beta_mv;
    foc->vbus_mv = vbus_mv;

    /* Normalize to Q15 fraction of Vbus: |v| <= 0.546*Vbus guarantees no overflow */
    inv_vbus_q28 = (1UL << 28) / vbus_safe;
    u_alpha = (v_alpha_mv * (int32_t)inv_vbus_q28) >> 13;
    u_beta = (v_beta_mv * (int32_t)inv_vbus_q28) >> 13;

    /* Inverse Clarke (sqrt(3)/2 in Q15 = 28378) */
    u_a = u_alpha;
    u_b = -(u_alpha >> 1) + ((u_beta * 28378) >> 15);
    u_c = -(u_alpha >> 1) - ((u_beta * 28378) >> 15);

    /* Min-max zero-sequence centering (exact 7-segment SVPWM) */
    u_max = u_a;
    if (u_b > u_max) {
        u_max = u_b;
    }
    if (u_c > u_max) {
        u_max = u_c;
    }
    u_min = u_a;
    if (u_b < u_min) {
        u_min = u_b;
    }
    if (u_c < u_min) {
        u_min = u_c;
    }
    u_0 = -((u_max + u_min) >> 1);
    u_a += u_0;
    u_b += u_0;
    u_c += u_0;

    /* Map centered [-0.5, +0.5] Q15 to TIM1 CCR [0..576] + dead-time compensation */
    ic_ma = -(ia_ma + ib_ma);
    c0 = (int32_t)PE_PWM_MID + ((u_a * (int32_t)PE_PWM_ARR) >> 15) +
         deadtime_comp_phase(ia_ma, cfg->deadtime_comp_counts);
    c1 = (int32_t)PE_PWM_MID + ((u_b * (int32_t)PE_PWM_ARR) >> 15) +
         deadtime_comp_phase(ib_ma, cfg->deadtime_comp_counts);
    c2 = (int32_t)PE_PWM_MID + ((u_c * (int32_t)PE_PWM_ARR) >> 15) +
         deadtime_comp_phase(ic_ma, cfg->deadtime_comp_counts);

    ccr_out[0] = (uint16_t)clamp_i32(c0, (int32_t)PE_PWM_SAFE_MIN, (int32_t)PE_PWM_SAFE_MAX);
    ccr_out[1] = (uint16_t)clamp_i32(c1, (int32_t)PE_PWM_SAFE_MIN, (int32_t)PE_PWM_SAFE_MAX);
    ccr_out[2] = (uint16_t)clamp_i32(c2, (int32_t)PE_PWM_SAFE_MIN, (int32_t)PE_PWM_SAFE_MAX);
}

void pe_foc_step(pe_foc_state_t *foc, const pe_config_t *cfg,
                 int32_t ia_ma, int32_t ib_ma, uint16_t vbus_mv,
                 uint16_t theta_e, int32_t omega_e_mrad_s,
                 int32_t id_ref_ma, int32_t iq_ref_ma,
                 uint16_t ccr_out[3])
{
    int32_t i_alpha;
    int32_t i_beta;
    int32_t s14;
    int32_t c14;
    int32_t id_ma;
    int32_t iq_ma;
    int32_t err_d;
    int32_t err_q;
    int32_t p_d;
    int32_t p_q;
    int32_t w_s;
    int32_t psi_ld_s;
    int32_t psi_lq_s;
    int32_t v_ff_d;
    int32_t v_ff_q;
    int32_t vd_raw;
    int32_t vq_raw;
    int32_t vd_mv;
    int32_t vq_mv;
    uint32_t vbus_safe;
    int32_t v_max_mv;
    int32_t v_int_lim;
    int32_t vd_s;
    int32_t vq_s;
    int32_t vm_s;
    uint32_t mag_sq;
    uint32_t max_sq;
    uint8_t sat = 0U;
    int32_t v_alpha_mv;
    int32_t v_beta_mv;
    int32_t vr_q;
    int32_t bemf_inst;

    pe_foc_clarke(ia_ma, ib_ma, &i_alpha, &i_beta);
    foc->i_alpha_ma = i_alpha;
    foc->i_beta_ma = i_beta;

    /* Park transform using Q14 sin/cos (overflow-proof up to +-90 A) */
    s14 = (int32_t)pe_sin_q15(theta_e) >> 1;
    c14 = (int32_t)pe_cos_q15(theta_e) >> 1;
    id_ma = (i_alpha * c14 + i_beta * s14) >> 14;
    iq_ma = (-i_alpha * s14 + i_beta * c14) >> 14;
    foc->id_ma = id_ma;
    foc->iq_ma = iq_ma;

    /* Decoupled dq PI + cross-coupling & back-EMF feedforward */
    err_d = id_ref_ma - id_ma;
    err_q = iq_ref_ma - iq_ma;
    p_d = (err_d * foc->kp_q10) >> 10;
    p_q = (err_q * foc->kp_q10) >> 10;

    w_s = omega_e_mrad_s >> 10;
    psi_ld_s = ((int32_t)cfg->l_uh * id_ma) >> 10;
    psi_lq_s = ((int32_t)cfg->l_uh * iq_ma) >> 10;
    v_ff_d = -((w_s * psi_lq_s) >> 10);
    v_ff_q = ((w_s * psi_ld_s) >> 10) +
             (((omega_e_mrad_s >> 6) * foc->ke_ff_scale) >> 8);

    vd_raw = p_d + (foc->int_d_q12 >> 12) + v_ff_d;
    vq_raw = p_q + (foc->int_q_q12 >> 12) + v_ff_q;

    /* Voltage-circle magnitude clamping before inverse Park */
    vbus_safe = (vbus_mv < 1000U) ? 1000U : (uint32_t)vbus_mv;
    v_max_mv = ((int32_t)vbus_safe * 17900) >> 15;
    vd_mv = vd_raw;
    vq_mv = vq_raw;

    vd_s = vd_raw >> 2;
    vq_s = vq_raw >> 2;
    vm_s = v_max_mv >> 2;
    mag_sq = (uint32_t)(vd_s * vd_s) + (uint32_t)(vq_s * vq_s);
    max_sq = (uint32_t)(vm_s * vm_s);

    if ((mag_sq > max_sq) && (mag_sq > 0U)) {
        uint32_t mag = pe_isqrt_u32(mag_sq);
        if (mag > 0U) {
            uint32_t scale_q15 = ((uint32_t)vm_s << 15) / mag;
            vd_mv = (vd_raw * (int32_t)scale_q15) >> 15;
            vq_mv = (vq_raw * (int32_t)scale_q15) >> 15;
        }
        sat = 1U;
    }
    foc->sat_flag = sat;
    foc->vd_mv = vd_mv;
    foc->vq_mv = vq_mv;

    /* Conditional anti-windup integrator update (never wind further into clamp) */
    v_int_lim = v_max_mv << 12;
    if ((sat == 0U) || ((err_d > 0) != (vd_raw > 0))) {
        foc->int_d_q12 = clamp_i32(foc->int_d_q12 + (err_d * foc->ki_dt_q12),
                                   -v_int_lim, v_int_lim);
    }
    if ((sat == 0U) || ((err_q > 0) != (vq_raw > 0))) {
        foc->int_q_q12 = clamp_i32(foc->int_q_q12 + (err_q * foc->ki_dt_q12),
                                   -v_int_lim, v_int_lim);
    }

    /* Low-pass filtered q-axis back-EMF (used for micro-velocity haptic damping) */
    vr_q = (iq_ma * foc->r_mul_q12) >> 12;
    bemf_inst = vq_mv - vr_q;
    foc->bemf_q_filt_mv += (bemf_inst - foc->bemf_q_filt_mv) >> 6;

    /* Inverse Park transform */
    v_alpha_mv = (vd_mv * c14 - vq_mv * s14) >> 14;
    v_beta_mv = (vd_mv * s14 + vq_mv * c14) >> 14;

    /* Min-max zero-sequence SVPWM + dead-time compensation */
    pe_foc_svpwm_ab(foc, cfg, v_alpha_mv, v_beta_mv, ia_ma, ib_ma, vbus_mv, ccr_out);
}
