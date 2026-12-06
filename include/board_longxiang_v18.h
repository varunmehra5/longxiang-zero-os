/*
 * Board Hardware Map & HAL Driver Interfaces for Longxiang V1.8 Board B
 * MCU: MindMotion MM32SPIN05PF (LQFP48, 72 MHz, 32 KB Flash, 4 KB SRAM)
 * Gate drivers: 3x EG2131 SOIC-8 (active-HIGH HIN, active-LOW LIN#)
 */
#ifndef BOARD_LONGXIANG_V18_H
#define BOARD_LONGXIANG_V18_H

#include <stdint.h>

/* =========================================================================
 * System Clock & Loop Timing Constants (silicon-verified)
 * ========================================================================= */
#define BOARD_SYSCLK_HZ             72000000UL
#define BOARD_HCLK_HZ               72000000UL
#define BOARD_PCLK2_HZ              72000000UL
#define BOARD_PCLK1_HZ              36000000UL

#define BOARD_PWM_TIM1_PSC          3u      /* 72 MHz / 4 = 18 MHz */
#define BOARD_PWM_TIM1_ARR          576u    /* Center-aligned (CMS=2): 15,625.0 Hz */
#define BOARD_PWM_TIM1_RCR          1u      /* 1 update IRQ per full PWM cycle */
#define BOARD_PWM_TIM1_DTG          0x3Cu   /* 60 ticks @ 72 MHz = 833.3 ns dead-time */
#define BOARD_PWM_TIM1_CCR4_TRIG    565u    /* ADC1 hardware trigger near valley/peak */
#define BOARD_PWM_NEUTRAL_CCR       288u    /* 50% duty */

#define BOARD_FOC_FREQ_HZ           15625u
#define BOARD_OUTER_TIM2_PSC        71u     /* 72 MHz / 72 = 1 MHz */
#define BOARD_OUTER_TIM2_ARR        2559u   /* 2560 ticks @ 1 MHz = exact 390.625 Hz */
#define BOARD_HALL_TIM14_PSC        200u    /* 72 MHz / 201 = 358,208.96 Hz (2.792 us/tick) */

#define BOARD_UART2_BRR             19u     /* 36 MHz / (16*19 + 8) = 115,385 bps */
#define BOARD_UART2_FRA             8u

/* =========================================================================
 * Pin Definitions (LQFP48)
 * ========================================================================= */
/* 3-Phase Inverter TIM1 AF2 */
#define PIN_PWM_HI_A                8u      /* PA8  TIM1_CH1  active-HIGH */
#define PIN_PWM_HI_B                9u      /* PA9  TIM1_CH2  active-HIGH */
#define PIN_PWM_HI_C                10u     /* PA10 TIM1_CH3  active-HIGH */
#define PIN_PWM_LO_A                13u     /* PB13 TIM1_CH1N active-LOW (EG2131 LIN#) */
#define PIN_PWM_LO_B                14u     /* PB14 TIM1_CH2N active-LOW (EG2131 LIN#) */
#define PIN_PWM_LO_C                15u     /* PB15 TIM1_CH3N active-LOW (EG2131 LIN#) */

/* Hardware Overcurrent Protection */
#define PIN_OCP_PB12                12u     /* PB12 IN_PU, EXTI12 falling-edge, Prio 1 */
#define EXTI_LINE_OCP_PB12          (1UL << 12)

/* Analog Channels (ADC1 CH4..CH8) */
#define ADC_CH_VBUS_OR_OPTO_A       4u      /* PA4 */
#define ADC_CH_VBUS_OR_OPTO_B       5u      /* PA5 */
#define ADC_CH_SHUNT_DC             6u      /* PA6 */
#define ADC_CH_SHUNT_A              7u      /* PA7 */
#define ADC_CH_SHUNT_B              8u      /* PB0 */

/* Onboard IMU (bit-banged open-drain I2C) */
#define PIN_IMU_I2C_A               6u      /* PB6 OUT_OD_50M */
#define PIN_IMU_I2C_B               7u      /* PB7 OUT_OD_50M */

/* Twin-Board / Host Telemetry UART2 */
#define PIN_UART2_TX                2u      /* PA2 AF1 */
#define PIN_UART2_RX                3u      /* PA3 AF1 */

/* Proven Hall Inputs + Selectable 3rd Hall Candidate */
#define PIN_HALL1_PB11              11u     /* PB11 IN_FLOAT */
#define PIN_HALL2_PC14              14u     /* PC14 IN_FLOAT */

/* Board LEDs (active-HIGH NPN/MOSFET drivers Q3..Q9) */
#define PIN_LED_STATUS_PA15         15u     /* PA15 */
#define PIN_LED_ARMED_PB2           2u      /* PB2 */
#define PIN_LED_FAULT_PB3           3u      /* PB3 */

/* Boot shunt zero-offset sanity bounds (12-bit ADC) */
#define SHUNT_CAL_MIN_COUNTS        256u
#define SHUNT_CAL_MAX_COUNTS        3840u
#define SHUNT_CAL_SAMPLES           64u

/* =========================================================================
 * Runtime-Selectable 3rd Hall Pin (locked on bench via PIN_PROBE)
 * ========================================================================= */
typedef enum {
    HALL3_PIN_PC15 = 0, /* Pin 4, IN_PU   (default) */
    HALL3_PIN_PA0  = 1, /* Pin 10, IN_FLOAT */
    HALL3_PIN_PA1  = 2, /* Pin 11, IN_FLOAT */
    HALL3_PIN_PD3  = 3  /* Pin 36, IN_FLOAT */
} hal_hall3_pin_t;

/* =========================================================================
 * ADC Calibration & Raw Sample Structs
 * ========================================================================= */
typedef struct {
    uint16_t offset_dc;     /* CH6 PA6 zero-current offset */
    uint16_t offset_a;      /* CH7 PA7 zero-current offset */
    uint16_t offset_b;      /* CH8 PB0 zero-current offset */
    uint8_t  valid;         /* 1 if calibration passed within analog bounds */
} hal_adc_cal_t;

typedef struct {
    uint16_t ch4_raw;       /* PA4 */
    uint16_t ch5_raw;       /* PA5 */
    uint16_t ch6_dc_raw;    /* PA6 */
    uint16_t ch7_a_raw;     /* PA7 */
    uint16_t ch8_b_raw;     /* PB0 */
} hal_adc_raw_t;

/* =========================================================================
 * IMU Probe & Sample Structs
 * ========================================================================= */
typedef enum {
    IMU_TYPE_NONE    = 0,
    IMU_TYPE_MPU6050 = 1,   /* MPU6050 / MPU6500 / ICM206xx (reg 0x75 / 0x3B) */
    IMU_TYPE_QMI8658 = 2,   /* QMI8658A/C (reg 0x00=0x05 / 0x35) */
    IMU_TYPE_LSM6DS  = 3,   /* LSM6DS3/DSL (reg 0x0F=0x69/0x6A / 0x22) */
    IMU_TYPE_ICM_2D  = 4    /* ICM-20948 / clone Bank-0 layout (reg 0x00=0xA8/0xEA/0xE0, data @ 0x2D..0x38 BE) */
} hal_imu_type_t;

typedef struct {
    uint8_t type;           /* hal_imu_type_t */
    uint8_t i2c_addr;       /* 7-bit I2C address */
    uint8_t who_am_i;       /* WHO_AM_I register value */
    uint8_t pins_swapped;   /* 0: SCL=PB6/SDA=PB7, 1: SCL=PB7/SDA=PB6 */
} hal_imu_info_t;

typedef struct {
    int16_t accel[3];       /* Raw signed 16-bit X, Y, Z */
    int16_t gyro[3];        /* Raw signed 16-bit X, Y, Z */
    uint8_t valid;          /* 1 if latest I2C burst succeeded */
} hal_imu_sample_t;

/* =========================================================================
 * UART2 Framed Binary Protocol Constants
 * Frame: [0xAA][0x55][TYPE][LEN][PAYLOAD...][CRC8][0xFD]
 * ========================================================================= */
#define PROTO_HDR0                  0xAAu
#define PROTO_HDR1                  0x55u
#define PROTO_TAIL                  0xFDu

/* Outbound frame types (Board -> Host) */
#define FRAME_TX_TELEMETRY          0x01u
#define FRAME_TX_PIN_PROBE          0x02u
#define FRAME_TX_ACK                0x03u

/* Inbound command IDs (Host -> Board) */
#define CMD_SET_MODE                0x10u
#define CMD_DISARM_CLEAR_FAULT      0x11u
#define CMD_SET_HAPTIC_PARAMS       0x12u
#define CMD_SELECT_HALL3_PIN        0x13u
#define CMD_PIN_PROBE               0x14u
#define CMD_RECAL_SHUNTS            0x15u

#define CMD_CLEAR_FAULT_MAGIC       0x5Au

typedef struct {
    uint8_t cmd_id;
    uint8_t len;
    uint8_t payload[16];
} hal_uart_cmd_t;

/* =========================================================================
 * HAL Driver API: Clock, GPIO, TIM1 PWM, ADC1, TIM2, TIM14, PB12 OCP
 * ========================================================================= */
void     hal_clock_init_72mhz(void);
void     hal_gpio_init(void);
void     hal_ocp_init(void);
void     hal_pwm_adc_init(void);
void     hal_timers_init(void);
void     hal_enable_control_irqs(void);

uint8_t  hal_adc_calibrate_shunts(hal_adc_cal_t *cal_out);
void     hal_adc_read_all(hal_adc_raw_t *out);

void     hal_pwm_set_duty(uint16_t ccr1, uint16_t ccr2, uint16_t ccr3);
void     hal_pwm_arm(void);
void     hal_pwm_disarm(void);
uint8_t  hal_pwm_is_armed(void);

uint8_t  hal_ocp_is_latched(void);
uint8_t  hal_ocp_pin_active_low(void);
uint16_t hal_ocp_get_trip_count(void);
uint8_t  hal_ocp_try_clear_latch(void);

void     hal_hall_set_third_pin(hal_hall3_pin_t pin_sel);
hal_hall3_pin_t hal_hall_get_third_pin(void);
uint8_t  hal_hall_read_raw(void);
void     hal_hall_sample(uint8_t *state_out, uint16_t *period_ticks_out, uint8_t *edge_out);

void     hal_led_set_status(uint8_t on);
void     hal_led_set_armed(uint8_t on);
void     hal_led_set_fault(uint8_t on);

/* =========================================================================
 * HAL Driver API: Bit-Banged I2C IMU (PB6/PB7) & DMA UART2 (PA2/PA3)
 * ========================================================================= */
uint8_t  hal_imu_init(hal_imu_info_t *info_out);
uint8_t  hal_imu_read(hal_imu_sample_t *sample_out);
void     hal_imu_get_info(hal_imu_info_t *info_out);

void     hal_uart2_init(void);
uint8_t  hal_uart2_tx_busy(void);
uint8_t  hal_uart2_send_frame(uint8_t frame_type, const uint8_t *payload, uint8_t len);
uint8_t  hal_uart2_poll_cmd(hal_uart_cmd_t *cmd_out);
void     hal_uart2_send_pin_probe(const hal_adc_raw_t *adc,
                                  uint16_t fault_flags, uint8_t armed);

/* Application ISR hooks implemented in src/main.c */
void     app_hw_ocp_isr(void);
void     app_fast_foc_isr(void);
void     app_outer_loop_isr(void);

#endif /* BOARD_LONGXIANG_V18_H */
