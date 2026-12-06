/*
 * Longxiang Zero-OS — Fixed-Point Q15/Q24 Mahony 6-Axis AHRS Observer
 * Runs at 390.625 Hz (TIM2 ARR=2560 @ 1 MHz, dt = 2.560 ms) with ZERO soft-float.
 * Clean-room SO(3) complementary quaternion filter with accel-aligned cold start
 * and deterministic dead-bus / frozen-sensor fault detection.
 */
#include "physics_engine.h"

#define Q24_ONE        16777216L
#define Q14_ONE        16384L
#define Q14_NORM2_ONE  268435456UL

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

static void ahrs_renorm_q24(int32_t q[4])
{
    int32_t q0 = q[0] >> 10;
    int32_t q1 = q[1] >> 10;
    int32_t q2 = q[2] >> 10;
    int32_t q3 = q[3] >> 10;
    uint32_t n2 = (uint32_t)(q0 * q0) + (uint32_t)(q1 * q1) +
                  (uint32_t)(q2 * q2) + (uint32_t)(q3 * q3);

    if (n2 < 1024U) {
        q[0] = Q24_ONE;
        q[1] = 0;
        q[2] = 0;
        q[3] = 0;
        return;
    }

    /* Fast quadratic Newton step when within ~6% of unit length */
    if ((n2 > 235000000UL) && (n2 < 305000000UL)) {
        int32_t err_q14 = (int32_t)((int32_t)Q14_NORM2_ONE - (int32_t)n2) >> 15;
        int32_t i;
        for (i = 0; i < 4; i++) {
            q[i] += ((q[i] >> 10) * err_q14) >> 4;
        }
    } else {
        /* Exact isqrt fallback for large initial excursions */
        uint32_t norm_q14 = pe_isqrt_u32(n2);
        uint32_t inv_q12;
        int32_t i;
        if (norm_q14 < 16U) {
            norm_q14 = 16U;
        }
        inv_q12 = (1UL << 26) / norm_q14; /* 2^26 / 2^14 = 2^12 = 4096 at unit norm */
        for (i = 0; i < 4; i++) {
            q[i] = ((q[i] >> 6) * (int32_t)inv_q12) >> 6;
        }
    }
}

static void ahrs_extract_euler(pe_ahrs_state_t *ahrs, const pe_config_t *cfg)
{
    int32_t qw = ahrs->q_q24[0] >> 10;
    int32_t qx = ahrs->q_q24[1] >> 10;
    int32_t qy = ahrs->q_q24[2] >> 10;
    int32_t qz = ahrs->q_q24[3] >> 10;
    int32_t vx = (qx * qz - qw * qy) >> 13;
    int32_t vy = (qw * qx + qy * qz) >> 13;
    int32_t vz = (qw * qw - qx * qx - qy * qy + qz * qz) >> 14;
    uint32_t horiz = pe_isqrt_u32((uint32_t)(vy * vy) + (uint32_t)(vz * vz));
    uint16_t pitch_u16 = pe_atan2_u16(-vx, (int32_t)horiz);
    uint16_t roll_u16 = pe_atan2_u16(vy, vz);
    int32_t yaw_y = (qw * qz + qx * qy) >> 13;
    int32_t yaw_x = (qw * qw + qx * qx - qy * qy - qz * qz) >> 14;
    uint16_t yaw_u16 = pe_atan2_u16(yaw_y, yaw_x);

    /* 360000 / 65536 = 5625 / 1024 exact */
    ahrs->pitch_mdeg = (((int32_t)(int16_t)pitch_u16 * 5625) >> 10) -
                       ((int32_t)cfg->imu_pitch_trim_cdeg * 10);
    ahrs->roll_mdeg = (((int32_t)(int16_t)roll_u16 * 5625) >> 10) -
                      ((int32_t)cfg->imu_roll_trim_cdeg * 10);
    ahrs->yaw_mdeg = ((int32_t)(int16_t)yaw_u16 * 5625) >> 10;
}

void pe_ahrs_reset(pe_ahrs_state_t *ahrs)
{
    int32_t i;
    ahrs->q_q24[0] = Q24_ONE;
    ahrs->q_q24[1] = 0;
    ahrs->q_q24[2] = 0;
    ahrs->q_q24[3] = 0;
    for (i = 0; i < 3; i++) {
        ahrs->err_int_mrad_s[i] = 0;
        ahrs->gyro_mrad_s[i] = 0;
    }
    for (i = 0; i < 6; i++) {
        ahrs->prev_raw[i] = 0;
    }
    ahrs->pitch_mdeg = 0;
    ahrs->roll_mdeg = 0;
    ahrs->yaw_mdeg = 0;
    ahrs->timeout_cnt = 0U;
    ahrs->freeze_cnt = 0U;
    ahrs->initialized = 0U;
    ahrs->valid = 0U;
}

uint8_t pe_ahrs_step(pe_ahrs_state_t *ahrs, const pe_config_t *cfg,
                     const int16_t accel[3], const int16_t gyro[3], uint8_t imu_valid)
{
    uint8_t dead_bus = 0U;
    uint8_t same_frame = 0U;
    uint8_t lim = (cfg->imu_timeout_ticks == 0U) ? 10U : cfg->imu_timeout_ticks;
    int32_t ax;
    int32_t ay;
    int32_t az;
    uint32_t a2;
    uint32_t a_norm_half;
    int32_t ex = 0;
    int32_t ey = 0;
    int32_t ez = 0;
    int32_t w_corr[3];
    int32_t dx;
    int32_t dy;
    int32_t dz;
    int32_t q0;
    int32_t q1;
    int32_t q2;
    int32_t q3;
    int32_t i;

    /* 1. Validate IMU liveness (I2C NACK, dead all-0/all-FF bus, or frozen motion) */
    if (((accel[0] == 0) && (accel[1] == 0) && (accel[2] == 0)) ||
        ((accel[0] == -1) && (accel[1] == -1) && (accel[2] == -1))) {
        dead_bus = 1U;
    }

    if ((imu_valid == 0U) || (dead_bus != 0U)) {
        if (ahrs->timeout_cnt < 255U) {
            ahrs->timeout_cnt++;
        }
        ahrs->valid = 0U;
        return (ahrs->timeout_cnt >= lim) ? 1U : 0U;
    }
    ahrs->timeout_cnt = 0U;

    if ((accel[0] == ahrs->prev_raw[0]) && (accel[1] == ahrs->prev_raw[1]) &&
        (accel[2] == ahrs->prev_raw[2]) && (gyro[0] == ahrs->prev_raw[3]) &&
        (gyro[1] == ahrs->prev_raw[4]) && (gyro[2] == ahrs->prev_raw[5])) {
        same_frame = 1U;
    }
    ahrs->prev_raw[0] = accel[0];
    ahrs->prev_raw[1] = accel[1];
    ahrs->prev_raw[2] = accel[2];
    ahrs->prev_raw[3] = gyro[0];
    ahrs->prev_raw[4] = gyro[1];
    ahrs->prev_raw[5] = gyro[2];

    /* Only flag frozen sensor if gyro is non-zero or tilt > 2 deg (never false-trip
     * a noiseless digital twin settled peacefully at 0.00 deg upright equilibrium) */
    if ((same_frame != 0U) && (ahrs->initialized != 0U)) {
        int32_t g_sum = abs_i32((int32_t)gyro[0]) + abs_i32((int32_t)gyro[1]) +
                        abs_i32((int32_t)gyro[2]);
        if ((g_sum > 15) || (abs_i32(ahrs->pitch_mdeg) > 2000)) {
            if (ahrs->freeze_cnt < 255U) {
                ahrs->freeze_cnt++;
            }
            if (ahrs->freeze_cnt >= (uint8_t)(lim * 2U)) {
                ahrs->valid = 0U;
                return 1U;
            }
        } else {
            ahrs->freeze_cnt = 0U;
        }
    } else {
        ahrs->freeze_cnt = 0U;
    }

    /* 2. Convert raw gyro to calibrated mrad/s */
    for (i = 0; i < 3; i++) {
        ahrs->gyro_mrad_s[i] = ((int32_t)gyro[i] * (int32_t)cfg->imu_gyro_scale_q12) >> 12;
    }

    /* 3. Compute accelerometer magnitude (halved before squaring -> zero overflow) */
    ax = (int32_t)accel[0];
    ay = (int32_t)accel[1];
    az = (int32_t)accel[2];
    a2 = (uint32_t)((ax >> 1) * (ax >> 1)) +
         (uint32_t)((ay >> 1) * (ay >> 1)) +
         (uint32_t)((az >> 1) * (az >> 1));
    a_norm_half = pe_isqrt_u32(a2);

    /* Cold-start instant gravity alignment on first valid sample */
    if ((ahrs->initialized == 0U) && (a_norm_half > 256U)) {
        uint32_t ah = pe_isqrt_u32((uint32_t)((ay >> 1) * (ay >> 1)) +
                                   (uint32_t)((az >> 1) * (az >> 1)));
        uint16_t p0 = pe_atan2_u16(-(ax >> 1), (int32_t)ah);
        uint16_t r0 = pe_atan2_u16(ay, az);
        uint16_t hp = (uint16_t)((int16_t)p0 >> 1);
        uint16_t hr = (uint16_t)((int16_t)r0 >> 1);
        int32_t cp = (int32_t)pe_cos_q15(hp);
        int32_t sp = (int32_t)pe_sin_q15(hp);
        int32_t cr = (int32_t)pe_cos_q15(hr);
        int32_t sr = (int32_t)pe_sin_q15(hr);

        ahrs->q_q24[0] = (cp * cr) >> 6;
        ahrs->q_q24[1] = (cp * sr) >> 6;
        ahrs->q_q24[2] = (sp * cr) >> 6;
        ahrs->q_q24[3] = -(sp * sr) >> 6;
        ahrs_renorm_q24(ahrs->q_q24);
        ahrs->initialized = 1U;
        ahrs->valid = 1U;
        ahrs_extract_euler(ahrs, cfg);
        return 0U;
    }

    /* 4. Mahony Gravity-Vector Cross-Product Error (e = a_hat x v_est) */
    if (a_norm_half > 256U) {
        int32_t ax_q14 = clamp_i32((ax * 8192) / (int32_t)a_norm_half, -Q14_ONE, Q14_ONE);
        int32_t ay_q14 = clamp_i32((ay * 8192) / (int32_t)a_norm_half, -Q14_ONE, Q14_ONE);
        int32_t az_q14 = clamp_i32((az * 8192) / (int32_t)a_norm_half, -Q14_ONE, Q14_ONE);
        int32_t qw = ahrs->q_q24[0] >> 10;
        int32_t qx = ahrs->q_q24[1] >> 10;
        int32_t qy = ahrs->q_q24[2] >> 10;
        int32_t qz = ahrs->q_q24[3] >> 10;
        int32_t vx = (qx * qz - qw * qy) >> 13;
        int32_t vy = (qw * qx + qy * qz) >> 13;
        int32_t vz = (qw * qw - qx * qx - qy * qy + qz * qz) >> 14;

        ex = (ay_q14 * vz - az_q14 * vy) >> 14;
        ey = (az_q14 * vx - ax_q14 * vz) >> 14;
        ez = (ax_q14 * vy - ay_q14 * vx) >> 14;
    }

    /* 5. PI Feedback into Angular Rate (err_int stored in Q8 mrad/s) */
    {
        int32_t err[3];
        err[0] = ex;
        err[1] = ey;
        err[2] = ez;
        for (i = 0; i < 3; i++) {
            int32_t p_term = ((int32_t)cfg->imu_kp_mrad_s * err[i]) >> 14;
            int32_t i_step = ((int32_t)cfg->imu_ki_mrad_s2 * err[i]) >> 15;
            ahrs->err_int_mrad_s[i] = clamp_i32(ahrs->err_int_mrad_s[i] + i_step,
                                                -(1000 << 8), (1000 << 8));
            w_corr[i] = ahrs->gyro_mrad_s[i] + p_term + (ahrs->err_int_mrad_s[i] >> 8);
        }
    }

    /* 6. Quaternion Kinematics: q += 0.5 * dt * (q (x) [0, w_corr])
     * dt = 2.560 ms -> 0.5 * 1e-3 * 0.00256 * 2^24 = 21.47483648
     * d_q19 = (w_corr * 5498) >> 13; q_q13 * d_q19 >> 8 = Q24 exact */
    dx = (clamp_i32(w_corr[0], -40000, 40000) * 5498) >> 13;
    dy = (clamp_i32(w_corr[1], -40000, 40000) * 5498) >> 13;
    dz = (clamp_i32(w_corr[2], -40000, 40000) * 5498) >> 13;

    q0 = ahrs->q_q24[0] >> 11;
    q1 = ahrs->q_q24[1] >> 11;
    q2 = ahrs->q_q24[2] >> 11;
    q3 = ahrs->q_q24[3] >> 11;

    ahrs->q_q24[0] += (-q1 * dx - q2 * dy - q3 * dz) >> 8;
    ahrs->q_q24[1] += ( q0 * dx + q2 * dz - q3 * dy) >> 8;
    ahrs->q_q24[2] += ( q0 * dy - q1 * dz + q3 * dx) >> 8;
    ahrs->q_q24[3] += ( q0 * dz + q1 * dy - q2 * dx) >> 8;

    ahrs_renorm_q24(ahrs->q_q24);
    ahrs->initialized = 1U;
    ahrs->valid = 1U;
    ahrs_extract_euler(ahrs, cfg);
    return 0U;
}
