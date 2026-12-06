/*
 * Longxiang Zero-OS — Murphy's Law Planted-Fault Verification Gate (Gate 4)
 * Compiles directly against the REAL target C11 physics engine sources.
 *
 * Proves:
 *   (a) PB12 hardware OCP fault -> immediate fault latch & zero PWM duty (MOE=0, CCR={0,0,0})
 *   (b) VBUS regen overvoltage spike -> dynamic regen Iq taper (40..42 V) + hard OV trip (>43.5 V)
 *   (c) Hall disconnect (0b000 and 0b111) -> deterministic debounce + safe fault disarm
 *   (d) IMU freeze & NACK/dead-bus timeout in Reaction-Wheel mode -> immediate safe disarm
 *   (e) Fault CANNOT auto-clear when inputs recover or on re-arm attempt without explicit disarm/reset
 *   (f) Bonus sanity: SW phase shunt overcurrent (>25 A) & VBUS undervoltage (<18 V) trips
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "physics_engine.h"

static pe_fast_in_t make_healthy_fast_in(uint16_t vbus_mv, uint8_t hall_state)
{
    pe_fast_in_t in;
    in.ia_adc_delta      = 0;
    in.ib_adc_delta      = 0;
    in.ibus_adc_delta    = 0;
    in.vbus_adc          = (uint16_t)(vbus_mv / 16u); /* 16.0 mV/LSB default */
    in.aux_adc           = 0u;
    in.hall_period_ticks = 0xFFFFu;
    in.hall_state        = hall_state;
    in.hall_edge         = 0u;
    in.hw_ocp_latched    = 0u;
    in.pad               = 0u;
    return in;
}

static pe_slow_in_t make_healthy_slow_in(int16_t ax, int16_t ay, int16_t az,
                                         int16_t gx, int16_t gy, int16_t gz)
{
    pe_slow_in_t s;
    s.accel[0] = ax;
    s.accel[1] = ay;
    s.accel[2] = az;
    s.gyro[0]  = gx;
    s.gyro[1]  = gy;
    s.gyro[2]  = gz;
    s.imu_valid = 1u;
    s.cmd_valid = 0u;
    s.pad[0]    = 0u;
    s.pad[1]    = 0u;
    s.cmd.iq_ref_ma     = 0;
    s.cmd.id_ref_ma     = 0;
    s.cmd.param_a       = 0;
    s.cmd.param_b       = 0;
    s.cmd.param_c       = 0;
    s.cmd.mode          = (uint8_t)PE_MODE_IDLE;
    s.cmd.arm           = 0u;
    s.cmd.clear_fault   = 0u;
    s.cmd.update_params = 0u;
    s.cmd.detent_count  = 0u;
    s.cmd.pad[0]        = 0u;
    s.cmd.pad[1]        = 0u;
    s.cmd.pad[2]        = 0u;
    return s;
}

static int assert_safe_disarmed(const pe_fast_out_t *out, uint16_t expected_fault_bit)
{
    return (out->pwm_enable == 0u) &&
           (out->ccr[0] == 0u) && (out->ccr[1] == 0u) && (out->ccr[2] == 0u) &&
           (out->mode == (uint8_t)PE_MODE_SAFETY_FAULT) &&
           ((out->fault_flags & expected_fault_bit) != 0u);
}

/* Gate 4e helper: prove sticky fault CANNOT auto-clear under 1000 healthy fast ticks,
 * 25 healthy slow ticks with arm=1 & clear_fault=0, or direct pe_set_mode() calls!
 * Then prove explicit clear moves cleanly to disarmed IDLE, and re-arm works after. */
static int verify_sticky_no_autoclear(pe_engine_t *eng, uint16_t expected_bit, const char *ctx)
{
    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;

    /* 1. Direct pe_set_mode attempt while faulted MUST fail */
    if (pe_set_mode(eng, PE_MODE_TORQUE) != 0u) {
        printf("  [FAIL] Sticky check (%s): pe_set_mode() allowed exit from SAFETY_FAULT!\n", ctx);
        return 0;
    }

    /* 2. 1000 healthy fast ticks + 25 slow ticks trying to arm WITHOUT clear_fault */
    for (int k = 0; k < 1000; k++) {
        if ((k % 40) == 0) {
            /* Vary gyro slightly so IMU is alive & non-frozen */
            pe_slow_in_t sin = make_healthy_slow_in(0, 0, 4096, (int16_t)(k & 3), 0, 0);
            pe_slow_out_t sout;
            sin.cmd_valid       = 1u;
            sin.cmd.mode        = (uint8_t)PE_MODE_TORQUE;
            sin.cmd.arm         = 1u;
            sin.cmd.clear_fault = 0u;
            sin.cmd.iq_ref_ma   = 3000;
            pe_slow_tick(eng, &sin, &sout);
            if ((sout.tlm.mode != (uint8_t)PE_MODE_SAFETY_FAULT) ||
                ((sout.tlm.fault_flags & expected_bit) == 0u)) {
                printf("  [FAIL] Sticky check (%s): fault auto-cleared in slow tick %d!\n", ctx, k);
                return 0;
            }
        }
        pe_fast_tick(eng, &fin, &fout);
        if (!assert_safe_disarmed(&fout, expected_bit)) {
            printf("  [FAIL] Sticky check (%s): fault auto-cleared or PWM re-enabled at tick %d!\n", ctx, k);
            return 0;
        }
    }

    /* 3. Explicit disarm/reset command (clear_fault=1, arm=0) -> MUST land in disarmed IDLE */
    {
        pe_slow_in_t sin = make_healthy_slow_in(0, 0, 4096, 1, 0, 0);
        pe_slow_out_t sout;
        sin.cmd_valid       = 1u;
        sin.cmd.mode        = (uint8_t)PE_MODE_IDLE;
        sin.cmd.arm         = 0u;
        sin.cmd.clear_fault = 1u;
        pe_slow_tick(eng, &sin, &sout);

        pe_fast_tick(eng, &fin, &fout);
        if ((fout.mode != (uint8_t)PE_MODE_IDLE) || (fout.fault_flags != PE_FAULT_NONE) ||
            (fout.pwm_enable != 0u) || (fout.ccr[0] != 0u) || (fout.ccr[1] != 0u) || (fout.ccr[2] != 0u)) {
            printf("  [FAIL] Sticky check (%s): explicit clear failed to land in safe IDLE\n", ctx);
            return 0;
        }
    }

    /* 4. Subsequent explicit arm after clear MUST succeed cleanly */
    if (pe_set_mode(eng, PE_MODE_TORQUE) == 0u) {
        printf("  [FAIL] Sticky check (%s): could not re-arm after explicit fault clear\n", ctx);
        return 0;
    }
    pe_fast_tick(eng, &fin, &fout);
    if ((fout.mode != (uint8_t)PE_MODE_TORQUE) || (fout.pwm_enable != 1u) ||
        (fout.fault_flags != PE_FAULT_NONE)) {
        printf("  [FAIL] Sticky check (%s): re-arm tick did not enable PWM cleanly\n", ctx);
        return 0;
    }
    return 1;
}

/* =========================================================================
 * Fault (a): PB12 Hardware OCP Fault
 * ========================================================================= */
static int test_fault_pb12_ocp(void)
{
    pe_config_t cfg;
    pe_engine_t eng;
    pe_config_default(&cfg);
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_set_torque_cmd(&eng, 4000, 0);

    /* Confirm normal armed operation first */
    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;
    pe_fast_tick(&eng, &fin, &fout);
    if ((fout.pwm_enable != 1u) || (fout.ccr[0] == 0u && fout.ccr[1] == 0u && fout.ccr[2] == 0u)) {
        printf("  [FAIL] (a) PB12 OCP: failed to arm baseline torque mode\n");
        return 0;
    }

    /* Inject PB12 EXTI12 ISR hook + hw_ocp_latched=1 */
    pe_latch_hw_ocp(&eng);
    fin.hw_ocp_latched = 1u;
    pe_fast_tick(&eng, &fin, &fout);

    int immediate_ok = assert_safe_disarmed(&fout, PE_FAULT_OCP_HW);
    int sticky_ok = immediate_ok && verify_sticky_no_autoclear(&eng, PE_FAULT_OCP_HW, "PB12 OCP");

    /* Also test pure fin.hw_ocp_latched=1 path without prior pe_latch_hw_ocp() */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_set_torque_cmd(&eng, 4000, 0);
    fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_tick(&eng, &fin, &fout);
    fin.hw_ocp_latched = 1u;
    pe_fast_tick(&eng, &fin, &fout);
    int pin_path_ok = assert_safe_disarmed(&fout, PE_FAULT_OCP_HW) &&
                      verify_sticky_no_autoclear(&eng, PE_FAULT_OCP_HW, "PB12 pin-only OCP");

    int pass = immediate_ok && sticky_ok && pin_path_ok;
    printf("  [%s] (a) PB12 Hardware OCP: immediate latch + pwm_enable=0 + CCR={0,0,0} + sticky-latch proven\n",
           pass ? "PASS" : "FAIL");
    return pass;
}

/* =========================================================================
 * Fault (b): VBUS Regen Overvoltage Clamp + Hard OV Trip
 * ========================================================================= */
static int test_fault_vbus_regen_ov(void)
{
    pe_config_t cfg;
    pe_engine_t eng;
    pe_config_default(&cfg);
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_set_torque_cmd(&eng, -6000, 0); /* -6.0 A regenerative braking */

    /* Put observer in positive-speed spinning state (150 rad/s elec) */
    eng.flux.omega_e_mrad_s = 150000;

    /* 1. Nominal 36.0 V -> no regen clamp, full -6000 mA allowed */
    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;
    pe_fast_tick(&eng, &fin, &fout);
    int32_t iq_36v = eng.active_iq_ref_ma;
    uint8_t cl_36v = fout.regen_clamp_active;

    /* 2. Mid-ramp 41.0 V (halfway between 40.0 V start and 42.0 V ceiling) -> ~50% taper */
    fin = make_healthy_fast_in(41008u, 5u); /* exact 16 mV/LSB multiple */
    eng.flux.omega_e_mrad_s = 150000;
    pe_fast_tick(&eng, &fin, &fout);
    int32_t iq_41v = eng.active_iq_ref_ma;
    uint8_t cl_41v = fout.regen_clamp_active;
    uint16_t flt_41v = fout.fault_flags;

    /* 3. Ceiling 42.5 V (above 42.0 V max regen, below 43.5 V OV trip) -> 0 mA regen, still armed */
    fin = make_healthy_fast_in(42496u, 5u);
    eng.flux.omega_e_mrad_s = 150000;
    pe_fast_tick(&eng, &fin, &fout);
    int32_t iq_42v5 = eng.active_iq_ref_ma;
    uint8_t cl_42v5 = fout.regen_clamp_active;
    uint8_t en_42v5 = fout.pwm_enable;
    uint16_t flt_42v5 = fout.fault_flags;

    /* 4. Hard OV spike 44.0 V (> 43.5 V OV trip) -> immediate PE_FAULT_VBUS_OV disarm */
    fin = make_healthy_fast_in(44000u, 5u);
    pe_fast_tick(&eng, &fin, &fout);
    int ov_tripped = assert_safe_disarmed(&fout, PE_FAULT_VBUS_OV);
    int sticky_ok = ov_tripped && verify_sticky_no_autoclear(&eng, PE_FAULT_VBUS_OV, "VBUS OV");

    int taper_ok = (cl_36v == 0u) && (iq_36v == -6000) &&
                   (cl_41v == 1u) && (flt_41v == 0u) && (iq_41v > -3300) && (iq_41v < -2700) &&
                   (cl_42v5 == 1u) && (flt_42v5 == 0u) && (en_42v5 == 1u) && (iq_42v5 == 0);
    int pass = taper_ok && ov_tripped && sticky_ok;

    printf("  [%s] (b) VBUS Regen Clamp + OV Trip:\n"
           "         36.0V: iq=%d mA (clamp=%u) | 41.0V: iq=%d mA (clamp=%u) | 42.5V: iq=%d mA (clamp=%u, en=%u)\n"
           "         44.0V: OV tripped=%d (fault=0x%04X), sticky-latch=%d\n",
           pass ? "PASS" : "FAIL",
           (int)iq_36v, (unsigned)cl_36v,
           (int)iq_41v, (unsigned)cl_41v,
           (int)iq_42v5, (unsigned)cl_42v5, (unsigned)en_42v5,
           ov_tripped, (unsigned)PE_FAULT_VBUS_OV, sticky_ok);
    return pass;
}

/* =========================================================================
 * Fault (c): Hall Disconnect (0b000 and 0b111) + Debounce Check
 * ========================================================================= */
static int test_fault_hall_disconnect(void)
{
    pe_config_t cfg;
    pe_engine_t eng;
    pe_config_default(&cfg);
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_set_torque_cmd(&eng, 2000, 0);

    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;
    pe_fast_tick(&eng, &fin, &fout);

    /* 1-tick EMI glitch (0b000) followed by valid Hall MUST NOT false-trip */
    fin.hall_state = 0u;
    pe_fast_tick(&eng, &fin, &fout);
    int glitch_survived = (fout.fault_flags == PE_FAULT_NONE) && (fout.pwm_enable == 1u);
    fin.hall_state = 5u;
    pe_fast_tick(&eng, &fin, &fout);

    /* Sustained 0b000 disconnect (hall_fault_ticks = 4 ticks = 256 us) -> MUST fault */
    int trip_000_tick = -1;
    fin.hall_state = 0u;
    for (int k = 1; k <= 8; k++) {
        pe_fast_tick(&eng, &fin, &fout);
        if (assert_safe_disarmed(&fout, PE_FAULT_HALL)) {
            trip_000_tick = k;
            break;
        }
    }
    int sticky_000 = (trip_000_tick == (int)cfg.hall_fault_ticks) &&
                     verify_sticky_no_autoclear(&eng, PE_FAULT_HALL, "Hall 0b000");

    /* Sustained 0b111 disconnect (4 ticks) -> MUST fault */
    int trip_111_tick = -1;
    fin.hall_state = 7u;
    for (int k = 1; k <= 8; k++) {
        pe_fast_tick(&eng, &fin, &fout);
        if (assert_safe_disarmed(&fout, PE_FAULT_HALL)) {
            trip_111_tick = k;
            break;
        }
    }
    int sticky_111 = (trip_111_tick == (int)cfg.hall_fault_ticks) &&
                     verify_sticky_no_autoclear(&eng, PE_FAULT_HALL, "Hall 0b111");

    int pass = glitch_survived && sticky_000 && sticky_111;
    printf("  [%s] (c) Hall Disconnect: 1-tick glitch survived=%d, 0b000 tripped @ tick %d, 0b111 tripped @ tick %d, sticky=1\n",
           pass ? "PASS" : "FAIL", glitch_survived, trip_000_tick, trip_111_tick);
    return pass;
}

/* =========================================================================
 * Fault (d): IMU Freeze / NACK / Dead-Bus Timeout in Reaction-Wheel Mode
 * ========================================================================= */
static int test_fault_imu_timeout_and_freeze(void)
{
    pe_config_t cfg;
    pe_engine_t eng;
    pe_config_default(&cfg);

    /* --- Case d1: I2C NACK / missing IMU (imu_valid = 0) --- */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_REACTION_WHEEL);

    /* Seed valid tilted frame (+8 deg pitch: ax = -sin(8)*4096 = -570, az = 4056) */
    pe_slow_in_t sin = make_healthy_slow_in(-570, 0, 4056, 0, 120, 0);
    pe_slow_out_t sout;
    pe_slow_tick(&eng, &sin, &sout);
    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;
    pe_fast_tick(&eng, &fin, &fout);
    int armed_ok = (fout.pwm_enable == 1u) && (sout.tlm.imu_valid == 1u);

    int nack_trip_tick = -1;
    sin.imu_valid = 0u;
    for (int k = 1; k <= 30; k++) {
        pe_slow_tick(&eng, &sin, &sout);
        pe_fast_tick(&eng, &fin, &fout);
        if (assert_safe_disarmed(&fout, PE_FAULT_IMU_TIMEOUT)) {
            nack_trip_tick = k;
            break;
        }
    }
    int sticky_nack = (nack_trip_tick == (int)cfg.imu_timeout_ticks) &&
                      verify_sticky_no_autoclear(&eng, PE_FAULT_IMU_TIMEOUT, "IMU NACK");

    /* --- Case d2: Dead bus all-0x00 / all-0xFF even when imu_valid=1 --- */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_REACTION_WHEEL);
    sin = make_healthy_slow_in(-570, 0, 4056, 0, 120, 0);
    pe_slow_tick(&eng, &sin, &sout);

    int deadbus_trip_tick = -1;
    sin = make_healthy_slow_in(0, 0, 0, 0, 0, 0);
    sin.imu_valid = 1u;
    for (int k = 1; k <= 30; k++) {
        pe_slow_tick(&eng, &sin, &sout);
        pe_fast_tick(&eng, &fin, &fout);
        if (assert_safe_disarmed(&fout, PE_FAULT_IMU_TIMEOUT)) {
            deadbus_trip_tick = k;
            break;
        }
    }
    int sticky_dead = (deadbus_trip_tick == (int)cfg.imu_timeout_ticks) &&
                      verify_sticky_no_autoclear(&eng, PE_FAULT_IMU_TIMEOUT, "IMU dead-bus");

    /* --- Case d3: Frozen IMU registers while tilted (+8 deg) with imu_valid=1 --- */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_REACTION_WHEEL);
    sin = make_healthy_slow_in(-570, 0, 4056, 0, 120, 0);
    pe_slow_tick(&eng, &sin, &sout);

    int freeze_trip_tick = -1;
    for (int k = 1; k <= 40; k++) {
        /* Repeat the exact same stale sample frame every tick */
        pe_slow_tick(&eng, &sin, &sout);
        pe_fast_tick(&eng, &fin, &fout);
        if (assert_safe_disarmed(&fout, PE_FAULT_IMU_TIMEOUT)) {
            freeze_trip_tick = k;
            break;
        }
    }
    int sticky_freeze = (freeze_trip_tick == (int)(cfg.imu_timeout_ticks * 2u)) &&
                        verify_sticky_no_autoclear(&eng, PE_FAULT_IMU_TIMEOUT, "IMU freeze");

    int pass = armed_ok && sticky_nack && sticky_dead && sticky_freeze;
    printf("  [%s] (d) IMU Faults in Reaction-Wheel:\n"
           "         NACK tripped @ %d slow ticks (%.1f ms) | Dead-bus @ %d ticks | Frozen-reg @ %d ticks (%.1f ms)\n",
           pass ? "PASS" : "FAIL",
           nack_trip_tick, (double)nack_trip_tick * 2.56,
           deadbus_trip_tick,
           freeze_trip_tick, (double)freeze_trip_tick * 2.56);
    return pass;
}

/* =========================================================================
 * Bonus Safety Checks: SW Overcurrent (>25 A) & VBUS Undervoltage (<18 V)
 * ========================================================================= */
static int test_fault_sw_oc_and_uv(void)
{
    pe_config_t cfg;
    pe_engine_t eng;
    pe_config_default(&cfg);

    /* SW overcurrent (> 25,000 mA -> 1600 LSB @ 16 mA/LSB = 25,600 mA) */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    pe_fast_in_t fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_out_t fout;
    pe_fast_tick(&eng, &fin, &fout);
    fin.ia_adc_delta = 1600; /* 25.6 A */
    pe_fast_tick(&eng, &fin, &fout);
    int oc_ok = assert_safe_disarmed(&fout, PE_FAULT_OVERCURR) &&
                verify_sticky_no_autoclear(&eng, PE_FAULT_OVERCURR, "SW overcurrent");

    /* VBUS undervoltage (< 18,000 mV while armed -> 16.0 V = 1000 LSB) */
    pe_init(&eng, &cfg);
    (void)pe_set_mode(&eng, PE_MODE_TORQUE);
    fin = make_healthy_fast_in(36000u, 5u);
    pe_fast_tick(&eng, &fin, &fout);
    fin = make_healthy_fast_in(16000u, 5u);
    pe_fast_tick(&eng, &fin, &fout);
    int uv_ok = assert_safe_disarmed(&fout, PE_FAULT_VBUS_UV) &&
                verify_sticky_no_autoclear(&eng, PE_FAULT_VBUS_UV, "VBUS UV");

    int pass = oc_ok && uv_ok;
    printf("  [%s] (f) Bonus SW Overcurrent (25.6 A) & VBUS Undervoltage (16.0 V): both immediate + sticky\n",
           pass ? "PASS" : "FAIL");
    return pass;
}

int main(void)
{
    int all_ok = 1;
    printf("=== Longxiang Zero-OS Murphy's Law Planted-Fault Gate (Gate 4) ===\n\n");

    all_ok &= test_fault_pb12_ocp();
    all_ok &= test_fault_vbus_regen_ov();
    all_ok &= test_fault_hall_disconnect();
    all_ok &= test_fault_imu_timeout_and_freeze();
    all_ok &= test_fault_sw_oc_and_uv();

    printf("\n=== Gate 4 Summary: %s (all faults latched & non-auto-clearing) ===\n",
           all_ok ? "ALL PASSED" : "FAILED");
    return all_ok ? 0 : 1;
}
