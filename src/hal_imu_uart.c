/*
 * Clean-room HAL: Bit-Banged Open-Drain I2C Master on PB6/PB7 (with 9-clock
 * bus-stuck recovery, auto pin-swap probe, and WHO_AM_I discovery for U1 IMU)
 * + UART2 115,200 baud DMA1_CH4 TX & Interrupt-Driven RX Frame Parser.
 */
#include "mm32spin05_regs.h"
#include "board_longxiang_v18.h"

/* =========================================================================
 * Bit-Banged I2C State & Primitives (PB6 / PB7 Open-Drain)
 * ========================================================================= */
static uint32_t g_i2c_scl_mask = (1UL << PIN_IMU_I2C_A); /* Default SCL = PB6 */
static uint32_t g_i2c_sda_mask = (1UL << PIN_IMU_I2C_B); /* Default SDA = PB7 */
static hal_imu_info_t g_imu_info = { IMU_TYPE_NONE, 0u, 0u, 0u };
volatile uint8_t g_imu_raw_dbg[16]; /* Live SWD debug: raw burst + status */
volatile int16_t g_imu_gyro_bias[3]; /* 64-sample boot gyro bias (LSB) */

/* Half-period delay (~3.5 us @ 72 MHz -> ~120-150 kHz safe for 4.7k-10k pull-ups) */
static void i2c_delay_half(void)
{
    for (volatile uint32_t i = 0u; i < 45u; i++) {
        cpu_nop();
    }
}

static inline void i2c_scl_low(void)  { GPIOB->BRR  = g_i2c_scl_mask; }
static inline void i2c_sda_low(void)  { GPIOB->BRR  = g_i2c_sda_mask; }
static inline void i2c_sda_high(void) { GPIOB->BSRR = g_i2c_sda_mask; }
static inline uint8_t i2c_sda_read(void)
{
    return ((GPIOB->IDR & g_i2c_sda_mask) != 0u) ? 1u : 0u;
}

/* Release SCL HIGH with bounded clock-stretching timeout (never hangs MCU) */
static uint8_t i2c_scl_high(void)
{
    GPIOB->BSRR = g_i2c_scl_mask;
    uint32_t timeout = 200u;
    while ((GPIOB->IDR & g_i2c_scl_mask) == 0u) {
        if (--timeout == 0u) {
            return 0u;
        }
    }
    return 1u;
}

static void i2c_stop(void)
{
    i2c_sda_low();
    i2c_delay_half();
    (void)i2c_scl_high();
    i2c_delay_half();
    i2c_sda_high();
    i2c_delay_half();
}

static uint8_t i2c_start(void)
{
    i2c_sda_high();
    i2c_delay_half();
    if (i2c_scl_high() == 0u) {
        return 0u;
    }
    i2c_delay_half();
    i2c_sda_low();
    i2c_delay_half();
    i2c_scl_low();
    i2c_delay_half();
    return 1u;
}

/* Unconditional 9-clock bus-stuck recovery: clocks out any mid-byte slave state
 * even when the current slave output bit happens to be HIGH (e.g. after SWD reset). */
static void i2c_bus_recover_9clocks(void)
{
    i2c_sda_high();
    (void)i2c_scl_high();
    i2c_delay_half();

    for (uint8_t clk = 0u; clk < 9u; clk++) {
        i2c_scl_low();
        i2c_delay_half();
        (void)i2c_scl_high();
        i2c_delay_half();
    }
    i2c_stop();
}

static uint8_t i2c_write_byte(uint8_t byte)
{
    for (uint8_t bit = 0u; bit < 8u; bit++) {
        if ((byte & 0x80u) != 0u) {
            i2c_sda_high();
        } else {
            i2c_sda_low();
        }
        byte = (uint8_t)(byte << 1u);
        i2c_delay_half();
        if (i2c_scl_high() == 0u) {
            return 0u;
        }
        i2c_delay_half();
        i2c_scl_low();
    }

    /* Release SDA for 9th-clock ACK sample (0 = ACK, 1 = NACK) */
    i2c_sda_high();
    i2c_delay_half();
    if (i2c_scl_high() == 0u) {
        return 0u;
    }
    uint8_t ack = (i2c_sda_read() == 0u) ? 1u : 0u;
    i2c_delay_half();
    i2c_scl_low();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t send_ack, uint8_t *out)
{
    uint8_t val = 0u;
    i2c_sda_high();

    for (uint8_t bit = 0u; bit < 8u; bit++) {
        val = (uint8_t)(val << 1u);
        i2c_delay_half();
        if (i2c_scl_high() == 0u) {
            return 0u;
        }
        i2c_delay_half();
        if (i2c_sda_read() != 0u) {
            val |= 1u;
        }
        i2c_scl_low();
    }

    if (send_ack != 0u) {
        i2c_sda_low();
    } else {
        i2c_sda_high();
    }
    i2c_delay_half();
    if (i2c_scl_high() == 0u) {
        return 0u;
    }
    i2c_delay_half();
    i2c_scl_low();
    i2c_sda_high();

    *out = val;
    return 1u;
}

static uint8_t i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    if (i2c_start() == 0u) { return 0u; }
    if (i2c_write_byte((uint8_t)(addr7 << 1u)) == 0u) { i2c_stop(); return 0u; }
    if (i2c_write_byte(reg) == 0u)                    { i2c_stop(); return 0u; }
    if (i2c_write_byte(val) == 0u)                    { i2c_stop(); return 0u; }
    i2c_stop();
    return 1u;
}

static uint8_t i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (i2c_start() == 0u) { return 0u; }
    if (i2c_write_byte((uint8_t)(addr7 << 1u)) == 0u) { i2c_stop(); return 0u; }
    if (i2c_write_byte(reg) == 0u)                    { i2c_stop(); return 0u; }
    if (i2c_start() == 0u)                            { i2c_stop(); return 0u; }
    if (i2c_write_byte((uint8_t)((addr7 << 1u) | 1u)) == 0u) { i2c_stop(); return 0u; }

    for (uint8_t i = 0u; i < len; i++) {
        uint8_t send_ack = (i + 1u < len) ? 1u : 0u;
        if (i2c_read_byte(send_ack, &buf[i]) == 0u) {
            i2c_stop();
            return 0u;
        }
    }
    i2c_stop();
    return 1u;
}

/* Probe common 6-axis QFN-24 IMUs on currently selected SCL/SDA pins */
static uint8_t imu_probe_current_pins(uint8_t swapped)
{
    uint8_t who = 0u;
    i2c_bus_recover_9clocks();

    /* 0. ICM-20948 / Bank-0 clone layout (Longxiang V1.8 real silicon: 0x68, WHO_AM_I @ 0x00 = 0xA8/0xEA/0xE0) */
    const uint8_t mpu_addrs[2] = { 0x68u, 0x69u };
    for (uint8_t i = 0u; i < 2u; i++) {
        (void)i2c_write_reg(mpu_addrs[i], 0x7Fu, 0x00u); /* Ensure Bank 0 selected */
        who = 0u;
        if ((i2c_read_regs(mpu_addrs[i], 0x00u, &who, 1u) != 0u) &&
            ((who == 0xA8u) || (who == 0xEAu) || (who == 0xE0u))) {
            (void)i2c_write_reg(mpu_addrs[i], 0x06u, 0x01u); /* PWR_MGMT_1: wake auto-clk */
            (void)i2c_write_reg(mpu_addrs[i], 0x07u, 0x00u); /* PWR_MGMT_2: all 6 axes ON */
            for (volatile uint32_t d = 0u; d < 60000u; d++) { cpu_nop(); }
            g_imu_info.type         = (uint8_t)IMU_TYPE_ICM_2D;
            g_imu_info.i2c_addr     = mpu_addrs[i];
            g_imu_info.who_am_i     = who;
            g_imu_info.pins_swapped = swapped;
            return 1u;
        }
    }

    /* 1. Classic MPU6050 / MPU6500 / ICM20602 (0x68, 0x69; WHO_AM_I @ 0x75) */
    for (uint8_t i = 0u; i < 2u; i++) {
        who = 0u;
        if ((i2c_read_regs(mpu_addrs[i], 0x75u, &who, 1u) != 0u) &&
            (who != 0x00u) && (who != 0xFFu)) {
            (void)i2c_write_reg(mpu_addrs[i], 0x6Bu, 0x00u);
            for (volatile uint32_t d = 0u; d < 80000u; d++) { cpu_nop(); }
            (void)i2c_write_reg(mpu_addrs[i], 0x6Cu, 0x00u);
            (void)i2c_write_reg(mpu_addrs[i], 0x19u, 0x00u);
            (void)i2c_write_reg(mpu_addrs[i], 0x1Au, 0x02u);
            (void)i2c_write_reg(mpu_addrs[i], 0x1Bu, 0x08u);
            (void)i2c_write_reg(mpu_addrs[i], 0x1Cu, 0x00u);
            g_imu_info.type         = (uint8_t)IMU_TYPE_MPU6050;
            g_imu_info.i2c_addr     = mpu_addrs[i];
            g_imu_info.who_am_i     = who;
            g_imu_info.pins_swapped = swapped;
            return 1u;
        }
    }

    /* 2. QMI8658A/C (0x6B, 0x6A; WHO_AM_I @ 0x00 == 0x05) */
    const uint8_t qmi_addrs[2] = { 0x6Bu, 0x6Au };
    for (uint8_t i = 0u; i < 2u; i++) {
        if ((i2c_read_regs(qmi_addrs[i], 0x00u, &who, 1u) != 0u) && (who == 0x05u)) {
            (void)i2c_write_reg(qmi_addrs[i], 0x02u, 0x60u); /* CTRL1 auto-inc */
            (void)i2c_write_reg(qmi_addrs[i], 0x03u, 0x24u); /* CTRL2 +-8g 500 Hz */
            (void)i2c_write_reg(qmi_addrs[i], 0x04u, 0x54u); /* CTRL3 +-512 dps 500 Hz */
            (void)i2c_write_reg(qmi_addrs[i], 0x08u, 0x03u); /* CTRL7 enable A+G */
            g_imu_info.type         = (uint8_t)IMU_TYPE_QMI8658;
            g_imu_info.i2c_addr     = qmi_addrs[i];
            g_imu_info.who_am_i     = who;
            g_imu_info.pins_swapped = swapped;
            return 1u;
        }
    }

    /* 3. LSM6DS3 / LSM6DSL (0x6A, 0x6B; WHO_AM_I @ 0x0F == 0x69 or 0x6A) */
    for (uint8_t i = 0u; i < 2u; i++) {
        if ((i2c_read_regs(qmi_addrs[i], 0x0Fu, &who, 1u) != 0u) &&
            ((who == 0x69u) || (who == 0x6Au))) {
            (void)i2c_write_reg(qmi_addrs[i], 0x10u, 0x6Cu); /* CTRL1_XL 416 Hz +-8g */
            (void)i2c_write_reg(qmi_addrs[i], 0x11u, 0x64u); /* CTRL2_G  416 Hz +-500 dps */
            (void)i2c_write_reg(qmi_addrs[i], 0x12u, 0x44u); /* CTRL3_C  BDU + auto-inc */
            g_imu_info.type         = (uint8_t)IMU_TYPE_LSM6DS;
            g_imu_info.i2c_addr     = qmi_addrs[i];
            g_imu_info.who_am_i     = who;
            g_imu_info.pins_swapped = swapped;
            return 1u;
        }
    }

    /* 4. Fallback 7-bit I2C bus scan (records first ACKing device for live diagnostics) */
    for (uint8_t a = 0x08u; a <= 0x77u; a++) {
        if (i2c_start() != 0u) {
            uint8_t ack = i2c_write_byte((uint8_t)(a << 1u));
            i2c_stop();
            if (ack != 0u) {
                g_imu_info.i2c_addr     = a;
                g_imu_info.pins_swapped = swapped;
                (void)i2c_read_regs(a, 0x75u, &who, 1u);
                g_imu_info.who_am_i     = who;
                return 0u;
            }
        }
    }

    return 0u;
}

uint8_t hal_imu_init(hal_imu_info_t *info_out)
{
    g_imu_info.type         = (uint8_t)IMU_TYPE_NONE;
    g_imu_info.i2c_addr     = 0u;
    g_imu_info.who_am_i     = 0u;
    g_imu_info.pins_swapped = 0u;

    /* Wait ~50 ms for IMU internal POR before first I2C probe */
    for (volatile uint32_t w = 0u; w < 600000u; w++) {
        cpu_nop();
    }

    /* Try up to 3 probe attempts (recovers reliably even after mid-byte SWD reset) */
    for (uint8_t attempt = 0u; attempt < 3u; attempt++) {
        g_i2c_scl_mask = (1UL << PIN_IMU_I2C_A);
        g_i2c_sda_mask = (1UL << PIN_IMU_I2C_B);
        if (imu_probe_current_pins(0u) != 0u) {
            break;
        }
        g_i2c_scl_mask = (1UL << PIN_IMU_I2C_B);
        g_i2c_sda_mask = (1UL << PIN_IMU_I2C_A);
        if (imu_probe_current_pins(1u) != 0u) {
            break;
        }
        g_i2c_scl_mask = (1UL << PIN_IMU_I2C_A);
        g_i2c_sda_mask = (1UL << PIN_IMU_I2C_B);
        for (volatile uint32_t d = 0u; d < 80000u; d++) { cpu_nop(); }
    }

    g_imu_gyro_bias[0] = 0;
    g_imu_gyro_bias[1] = 0;
    g_imu_gyro_bias[2] = 0;

    if (g_imu_info.type != (uint8_t)IMU_TYPE_NONE) {
        /* 64-sample stationary gyro bias auto-calibration (~64 ms at boot) */
        int32_t sgx = 0, sgy = 0, sgz = 0;
        uint8_t good = 0u;
        hal_imu_sample_t tmp_s;
        for (uint8_t k = 0u; k < 64u; k++) {
            if (hal_imu_read(&tmp_s) != 0u) {
                sgx += (int32_t)tmp_s.gyro[0];
                sgy += (int32_t)tmp_s.gyro[1];
                sgz += (int32_t)tmp_s.gyro[2];
                good++;
            }
            for (volatile uint32_t d = 0u; d < 12000u; d++) { cpu_nop(); }
        }
        if (good >= 32u) {
            int32_t bx = sgx / (int32_t)good;
            int32_t by = sgy / (int32_t)good;
            int32_t bz = sgz / (int32_t)good;
            if ((bx > -500) && (bx < 500) && (by > -500) && (by < 500) && (bz > -500) && (bz < 500)) {
                g_imu_gyro_bias[0] = (int16_t)bx;
                g_imu_gyro_bias[1] = (int16_t)by;
                g_imu_gyro_bias[2] = (int16_t)bz;
            }
        }
    }

    if (info_out != (hal_imu_info_t *)0) {
        *info_out = g_imu_info;
    }
    return (g_imu_info.type != (uint8_t)IMU_TYPE_NONE) ? 1u : 0u;
}

uint8_t hal_imu_read(hal_imu_sample_t *sample_out)
{
    uint8_t raw[14];
    sample_out->valid = 0u;

    if (g_imu_info.type == (uint8_t)IMU_TYPE_ICM_2D) {
        if (i2c_read_regs(g_imu_info.i2c_addr, 0x2Du, raw, 14u) == 0u) {
            g_imu_raw_dbg[15] = 0xEEu;
            i2c_bus_recover_9clocks();
            return 0u;
        }
        for (uint8_t k = 0u; k < 14u; k++) { g_imu_raw_dbg[k] = raw[k]; }
        g_imu_raw_dbg[14] = g_imu_info.who_am_i;
        g_imu_raw_dbg[15] = 0x04u;
        /* Big-endian ICM-20948 Bank 0: AX(2D), AY(2F), AZ(31), GX(33), GY(35), GZ(37), TEMP(39) */
        sample_out->accel[0] = (int16_t)(((uint16_t)raw[0]  << 8u) | raw[1]);
        sample_out->accel[1] = (int16_t)(((uint16_t)raw[2]  << 8u) | raw[3]);
        sample_out->accel[2] = (int16_t)(((uint16_t)raw[4]  << 8u) | raw[5]);
        sample_out->gyro[0]  = (int16_t)((int32_t)(int16_t)(((uint16_t)raw[6]  << 8u) | raw[7])  - (int32_t)g_imu_gyro_bias[0]);
        sample_out->gyro[1]  = (int16_t)((int32_t)(int16_t)(((uint16_t)raw[8]  << 8u) | raw[9])  - (int32_t)g_imu_gyro_bias[1]);
        sample_out->gyro[2]  = (int16_t)((int32_t)(int16_t)(((uint16_t)raw[10] << 8u) | raw[11]) - (int32_t)g_imu_gyro_bias[2]);
        sample_out->valid    = 1u;
        return 1u;
    }

    if (g_imu_info.type == (uint8_t)IMU_TYPE_MPU6050) {
        if (i2c_read_regs(g_imu_info.i2c_addr, 0x3Bu, raw, 14u) == 0u) {
            g_imu_raw_dbg[15] = 0xEEu;
            i2c_bus_recover_9clocks();
            return 0u;
        }
        for (uint8_t k = 0u; k < 14u; k++) { g_imu_raw_dbg[k] = raw[k]; }
        g_imu_raw_dbg[14] = g_imu_info.who_am_i;
        g_imu_raw_dbg[15] = 0x01u;
        /* Big-endian: AX, AY, AZ, TEMP, GX, GY, GZ */
        sample_out->accel[0] = (int16_t)(((uint16_t)raw[0]  << 8u) | raw[1]);
        sample_out->accel[1] = (int16_t)(((uint16_t)raw[2]  << 8u) | raw[3]);
        sample_out->accel[2] = (int16_t)(((uint16_t)raw[4]  << 8u) | raw[5]);
        sample_out->gyro[0]  = (int16_t)(((uint16_t)raw[8]  << 8u) | raw[9]);
        sample_out->gyro[1]  = (int16_t)(((uint16_t)raw[10] << 8u) | raw[11]);
        sample_out->gyro[2]  = (int16_t)(((uint16_t)raw[12] << 8u) | raw[13]);
        sample_out->valid    = 1u;
        return 1u;
    }

    if (g_imu_info.type == (uint8_t)IMU_TYPE_QMI8658) {
        if (i2c_read_regs(g_imu_info.i2c_addr, 0x35u, raw, 12u) == 0u) {
            i2c_bus_recover_9clocks();
            return 0u;
        }
        /* Little-endian: AX, AY, AZ, GX, GY, GZ */
        sample_out->accel[0] = (int16_t)(((uint16_t)raw[1]  << 8u) | raw[0]);
        sample_out->accel[1] = (int16_t)(((uint16_t)raw[3]  << 8u) | raw[2]);
        sample_out->accel[2] = (int16_t)(((uint16_t)raw[5]  << 8u) | raw[4]);
        sample_out->gyro[0]  = (int16_t)(((uint16_t)raw[7]  << 8u) | raw[6]);
        sample_out->gyro[1]  = (int16_t)(((uint16_t)raw[9]  << 8u) | raw[8]);
        sample_out->gyro[2]  = (int16_t)(((uint16_t)raw[11] << 8u) | raw[10]);
        sample_out->valid    = 1u;
        return 1u;
    }

    if (g_imu_info.type == (uint8_t)IMU_TYPE_LSM6DS) {
        if (i2c_read_regs(g_imu_info.i2c_addr, 0x22u, raw, 12u) == 0u) {
            i2c_bus_recover_9clocks();
            return 0u;
        }
        /* Little-endian: GX, GY, GZ (0x22..0x27), AX, AY, AZ (0x28..0x2D) */
        sample_out->gyro[0]  = (int16_t)(((uint16_t)raw[1]  << 8u) | raw[0]);
        sample_out->gyro[1]  = (int16_t)(((uint16_t)raw[3]  << 8u) | raw[2]);
        sample_out->gyro[2]  = (int16_t)(((uint16_t)raw[5]  << 8u) | raw[4]);
        sample_out->accel[0] = (int16_t)(((uint16_t)raw[7]  << 8u) | raw[6]);
        sample_out->accel[1] = (int16_t)(((uint16_t)raw[9]  << 8u) | raw[8]);
        sample_out->accel[2] = (int16_t)(((uint16_t)raw[11] << 8u) | raw[10]);
        sample_out->valid    = 1u;
        return 1u;
    }

    return 0u;
}

void hal_imu_get_info(hal_imu_info_t *info_out)
{
    g_imu_gyro_bias[0] = 0;
    g_imu_gyro_bias[1] = 0;
    g_imu_gyro_bias[2] = 0;

    if (g_imu_info.type != (uint8_t)IMU_TYPE_NONE) {
        /* 64-sample stationary gyro bias auto-calibration (~64 ms at boot) */
        int32_t sgx = 0, sgy = 0, sgz = 0;
        uint8_t good = 0u;
        hal_imu_sample_t tmp_s;
        for (uint8_t k = 0u; k < 64u; k++) {
            if (hal_imu_read(&tmp_s) != 0u) {
                sgx += (int32_t)tmp_s.gyro[0];
                sgy += (int32_t)tmp_s.gyro[1];
                sgz += (int32_t)tmp_s.gyro[2];
                good++;
            }
            for (volatile uint32_t d = 0u; d < 12000u; d++) { cpu_nop(); }
        }
        if (good >= 32u) {
            int32_t bx = sgx / (int32_t)good;
            int32_t by = sgy / (int32_t)good;
            int32_t bz = sgz / (int32_t)good;
            if ((bx > -500) && (bx < 500) && (by > -500) && (by < 500) && (bz > -500) && (bz < 500)) {
                g_imu_gyro_bias[0] = (int16_t)bx;
                g_imu_gyro_bias[1] = (int16_t)by;
                g_imu_gyro_bias[2] = (int16_t)bz;
            }
        }
    }

    if (info_out != (hal_imu_info_t *)0) {
        *info_out = g_imu_info;
    }
}

/* =========================================================================
 * UART2 115,200 Baud + DMA1_CH4 TX + Lock-Free Ring-Buffer RX Parser
 * ========================================================================= */
#define UART_TX_BUF_SIZE    40u
#define UART_RX_RING_SIZE   64u
#define UART_RX_RING_MASK   (UART_RX_RING_SIZE - 1u)

static uint8_t           g_uart_tx_buf[UART_TX_BUF_SIZE];
static uint8_t           g_uart_tx_started = 0u;

static uint8_t           g_rx_ring[UART_RX_RING_SIZE];
static volatile uint8_t  g_rx_head = 0u;
static volatile uint8_t  g_rx_tail = 0u;

/* RX parser state machine */
typedef enum {
    RX_WAIT_HDR0 = 0,
    RX_WAIT_HDR1,
    RX_WAIT_CMD,
    RX_WAIT_LEN,
    RX_WAIT_PAYLOAD,
    RX_WAIT_CRC,
    RX_WAIT_TAIL
} rx_parse_state_t;

static rx_parse_state_t g_rx_state = RX_WAIT_HDR0;
static hal_uart_cmd_t   g_rx_cur;
static uint8_t          g_rx_idx = 0u;
static uint8_t          g_rx_crc = 0u;

/* CRC-8/ATM (poly 0x07, init 0x00) */
static uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t i = 0u; i < 8u; i++) {
        if ((crc & 0x80u) != 0u) {
            crc = (uint8_t)((crc << 1u) ^ 0x07u);
        } else {
            crc = (uint8_t)(crc << 1u);
        }
    }
    return crc;
}

void hal_uart2_init(void)
{
    UART2->GCR = 0u;
    UART2->IER = 0u;
    UART2->ICR = 0xFFFFFFFFUL;

    /* 8N1 (CCR=0x30), 115,385 bps on 36 MHz PCLK1 (BRR=19, FRA=8) */
    UART2->CCR = UART_CCR_CHAR_8BIT;
    UART2->BRR = BOARD_UART2_BRR;
    UART2->FRA = BOARD_UART2_FRA;

    /* Configure DMA1 Channel 4 -> UART2->TDR (0x40004400) */
    DMA1_CH4->CCR   = 0u;
    DMA1->IFCR      = DMA_IFCR_CGIF4 | DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4;
    DMA1_CH4->CPAR  = (uint32_t)&UART2->TDR;
    DMA1_CH4->CNDTR = 0u;

    /* Enable UART2 + DMA TX + RX + TX (GCR=0x1B) and RX IRQ */
    UART2->GCR = UART_GCR_UARTEN | UART_GCR_DMAMODE | UART_GCR_RXEN | UART_GCR_TXEN;
    UART2->IER = UART_IER_RXIEN | UART_IER_RXOERR_IEN;

    g_uart_tx_started = 0u;
    g_rx_head = 0u;
    g_rx_tail = 0u;
    g_rx_state = RX_WAIT_HDR0;

    nvic_set_priority(IRQ_UART2, 3u);
    nvic_clear_pending(IRQ_UART2);
    nvic_enable_irq(IRQ_UART2);
}

void UART2_IRQHandler(void)
{
    uint32_t isr = UART2->ISR;

    while ((UART2->CSR & UART_CSR_RXAVL) != 0u) {
        uint8_t b = (uint8_t)(UART2->RDR & 0xFFu);
        uint8_t next = (uint8_t)((g_rx_head + 1u) & UART_RX_RING_MASK);
        if (next != g_rx_tail) {
            g_rx_ring[g_rx_head] = b;
            g_rx_head = next;
        }
    }

    /* Clear RX & error flags */
    UART2->ICR = isr & (UART_ISR_RX_INTF | UART_ISR_RXOERR_INTF |
                        UART_ISR_RXPERR_INTF | UART_ISR_RXFERR_INTF);
}

uint8_t hal_uart2_tx_busy(void)
{
    if (g_uart_tx_started == 0u) {
        return 0u;
    }
    if ((DMA1_CH4->CNDTR != 0u) || ((DMA1->ISR & DMA_ISR_TCIF4) == 0u)) {
        return 1u;
    }
    if ((UART2->CSR & UART_CSR_TXEPT) == 0u) {
        return 1u;
    }
    return 0u;
}

uint8_t hal_uart2_send_frame(uint8_t frame_type, const uint8_t *payload, uint8_t len)
{
    if ((len > 32u) || (hal_uart2_tx_busy() != 0u)) {
        return 0u;
    }

    uint8_t idx = 0u;
    g_uart_tx_buf[idx++] = PROTO_HDR0;
    g_uart_tx_buf[idx++] = PROTO_HDR1;
    g_uart_tx_buf[idx++] = frame_type;
    g_uart_tx_buf[idx++] = len;

    uint8_t crc = 0u;
    crc = crc8_update(crc, frame_type);
    crc = crc8_update(crc, len);
    for (uint8_t i = 0u; i < len; i++) {
        uint8_t b = payload[i];
        g_uart_tx_buf[idx++] = b;
        crc = crc8_update(crc, b);
    }
    g_uart_tx_buf[idx++] = crc;
    g_uart_tx_buf[idx++] = PROTO_TAIL;

    /* Launch DMA1_CH4 memory-to-UART2->TDR burst (matches verified CPAR=0x40004400) */
    DMA1_CH4->CCR   = 0u;
    DMA1->IFCR      = DMA_IFCR_CGIF4 | DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4;
    DMA1_CH4->CPAR  = (uint32_t)&UART2->TDR;
    DMA1_CH4->CMAR  = (uint32_t)&g_uart_tx_buf[0];
    DMA1_CH4->CNDTR = (uint32_t)idx;
    DMA1_CH4->CCR   = DMA_CCR_PL_HIGH | DMA_CCR_MSIZE_8 | DMA_CCR_PSIZE_8 |
                      DMA_CCR_MINC | DMA_CCR_DIR_MEM2PERIPH | DMA_CCR_EN;
    g_uart_tx_started = 1u;
    return 1u;
}

uint8_t hal_uart2_poll_cmd(hal_uart_cmd_t *cmd_out)
{
    while (g_rx_tail != g_rx_head) {
        uint8_t b = g_rx_ring[g_rx_tail];
        g_rx_tail = (uint8_t)((g_rx_tail + 1u) & UART_RX_RING_MASK);

        switch (g_rx_state) {
        case RX_WAIT_HDR0:
            if (b == PROTO_HDR0) {
                g_rx_state = RX_WAIT_HDR1;
            }
            break;

        case RX_WAIT_HDR1:
            if (b == PROTO_HDR1) {
                g_rx_state = RX_WAIT_CMD;
            } else if (b != PROTO_HDR0) {
                g_rx_state = RX_WAIT_HDR0;
            }
            break;

        case RX_WAIT_CMD:
            g_rx_cur.cmd_id = b;
            g_rx_crc        = crc8_update(0u, b);
            g_rx_state      = RX_WAIT_LEN;
            break;

        case RX_WAIT_LEN:
            if (b > sizeof(g_rx_cur.payload)) {
                g_rx_state = RX_WAIT_HDR0;
            } else {
                g_rx_cur.len = b;
                g_rx_crc     = crc8_update(g_rx_crc, b);
                g_rx_idx     = 0u;
                g_rx_state   = (b == 0u) ? RX_WAIT_CRC : RX_WAIT_PAYLOAD;
            }
            break;

        case RX_WAIT_PAYLOAD:
            g_rx_cur.payload[g_rx_idx++] = b;
            g_rx_crc = crc8_update(g_rx_crc, b);
            if (g_rx_idx >= g_rx_cur.len) {
                g_rx_state = RX_WAIT_CRC;
            }
            break;

        case RX_WAIT_CRC:
            if (b == g_rx_crc) {
                g_rx_state = RX_WAIT_TAIL;
            } else {
                g_rx_state = RX_WAIT_HDR0;
            }
            break;

        case RX_WAIT_TAIL:
            g_rx_state = RX_WAIT_HDR0;
            if (b == PROTO_TAIL) {
                *cmd_out = g_rx_cur;
                return 1u;
            }
            break;
        }
    }
    return 0u;
}

static inline void put_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8u) & 0xFFu);
}

/* Live bench PIN_PROBE response:
 * [0..7]   GPIOA..GPIOD 16-bit IDR snapshots (locks 3rd Hall pin & ST150 optos)
 * [8..17]  ADC1 CH4..CH8 raw 12-bit readings (locks VBAT divider & shunts)
 * [18..21] IMU type, 7-bit I2C addr, WHO_AM_I, pins_swapped
 * [22..25] fault_flags (u16), armed|hw_ocp_latched|hall3_sel (u8), hall_raw (u8)
 */
void hal_uart2_send_pin_probe(const hal_adc_raw_t *adc,
                              uint16_t fault_flags, uint8_t armed)
{
    uint8_t payload[26];
    put_u16_le(&payload[0],  (uint16_t)(GPIOA->IDR & 0xFFFFu));
    put_u16_le(&payload[2],  (uint16_t)(GPIOB->IDR & 0xFFFFu));
    put_u16_le(&payload[4],  (uint16_t)(GPIOC->IDR & 0xFFFFu));
    put_u16_le(&payload[6],  (uint16_t)(GPIOD->IDR & 0xFFFFu));

    put_u16_le(&payload[8],  adc->ch4_raw);
    put_u16_le(&payload[10], adc->ch5_raw);
    put_u16_le(&payload[12], adc->ch6_dc_raw);
    put_u16_le(&payload[14], adc->ch7_a_raw);
    put_u16_le(&payload[16], adc->ch8_b_raw);

    payload[18] = g_imu_info.type;
    payload[19] = g_imu_info.i2c_addr;
    payload[20] = g_imu_info.who_am_i;
    payload[21] = g_imu_info.pins_swapped;

    put_u16_le(&payload[22], fault_flags);
    payload[24] = (uint8_t)((armed ? 0x01u : 0x00u) |
                            (hal_ocp_is_latched() ? 0x02u : 0x00u) |
                            (((uint8_t)hal_hall_get_third_pin() & 0x03u) << 2u));
    payload[25] = hal_hall_read_raw();

    (void)hal_uart2_send_frame(FRAME_TX_PIN_PROBE, payload, (uint8_t)sizeof(payload));
}
