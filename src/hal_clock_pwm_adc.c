/*
 * Clean-room HAL: 72 MHz HSI72 Clock, Fail-Safe EG2131 TIM1 15,625 Hz PWM,
 * Priority-1 PB12 EXTI12 Hardware OCP, ADC1 CH4..CH8 Boot Shunt Calibration,
 * TIM2 390.625 Hz Outer Loop, and TIM14 2.792 us Hall Edge Timer.
 */
#include "mm32spin05_regs.h"
#include "board_longxiang_v18.h"

/* Sticky hardware OCP state mutated by Priority-1 EXTI4_15 ISR */
static volatile uint8_t  g_hw_ocp_latched = 0u;
static volatile uint16_t g_ocp_trip_count = 0u;

/* Hall sensor edge-period tracker (overflow-safe across slow/stopped rotor) */
static volatile hal_hall3_pin_t g_hall3_pin = HALL3_PIN_PA1; /* Live-silicon proven: PB11, PC14, PA1 */
static uint8_t  g_hall_prev_state   = 0xFFu;
static uint16_t g_hall_prev_tim14   = 0u;
static uint32_t g_hall_accum_ticks  = 0xFFFFUL;
static uint16_t g_hall_last_period  = 0xFFFFu;

/* =========================================================================
 * 1. Clock Tree: 72 MHz HSI72 (RCC_CR bit 20), 2 WS Flash, APB1=/2 (36 MHz)
 * ========================================================================= */
void hal_clock_init_72mhz(void)
{
    /* Enable 2 wait states + prefetch before raising HCLK to 72 MHz (reads 0x32) */
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2WS;
    while ((FLASH->ACR & FLASH_ACR_LATENCY_MASK) != FLASH_ACR_LATENCY_2WS) {
        cpu_nop();
    }

    /* Preserve factory HSICAL trim bits; enable HSI + 72 MHz select (bit 20) */
    RCC->CR |= (RCC_CR_HSION | RCC_CR_HSI72_SEL);
    while ((RCC->CR & RCC_CR_HSIRDY) == 0u) {
        cpu_nop();
    }

    /* HCLK = 72 MHz, PCLK2 = 72 MHz, PCLK1 = 36 MHz (/2), SYSCLK = HSI72 (SW=2) */
    uint32_t cfgr = RCC->CFGR;
    cfgr &= ~(RCC_CFGR_HPRE_MASK | RCC_CFGR_PPRE1_MASK |
              RCC_CFGR_PPRE2_MASK | RCC_CFGR_SW_MASK);
    cfgr |= (RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_SW_HSI72);
    RCC->CFGR = cfgr;

    while ((RCC->CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_HSI72) {
        cpu_nop();
    }

    /* Gate clocks for verified peripherals (matches periph_dump AHB/APB2/APB1) */
    RCC->AHBENR  |= (RCC_AHBENR_DMA1EN | RCC_AHBENR_IOPAEN | RCC_AHBENR_IOPBEN |
                     RCC_AHBENR_IOPCEN | RCC_AHBENR_IOPDEN);
    RCC->APB2ENR |= (RCC_APB2ENR_SYSCFGEN | RCC_APB2ENR_ADC1EN |
                     RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM14EN);
    RCC->APB1ENR |= (RCC_APB1ENR_TIM2EN | RCC_APB1ENR_UART2EN);
}

/* =========================================================================
 * 2. GPIO Bring-Up (SWD PA13/PA14 untouched; inverter pins held safe until TIM1)
 * ========================================================================= */
void hal_gpio_init(void)
{
    /* Pre-load safe inverter ODR states before touching mode registers:
     * PA8/9/10 = LOW (HIN OFF), PB13/14/15 = HIGH (EG2131 active-LOW LIN# OFF). */
    GPIOA->BRR  = (1UL << PIN_PWM_HI_A) | (1UL << PIN_PWM_HI_B) | (1UL << PIN_PWM_HI_C);
    GPIOB->BSRR = (1UL << PIN_PWM_LO_A) | (1UL << PIN_PWM_LO_B) | (1UL << PIN_PWM_LO_C);

    /* Hold PA8/9/10 and PB13/14/15 as safe push-pull outputs while TIM1 configures */
    gpio_config_pin(GPIOA, PIN_PWM_HI_A, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOA, PIN_PWM_HI_B, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOA, PIN_PWM_HI_C, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_PWM_LO_A, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_PWM_LO_B, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_PWM_LO_C, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);

    /* Analog inputs: ADC1 CH4..CH8 (PA4, PA5, PA6, PA7, PB0) */
    gpio_config_pin(GPIOA, 4u, GPIO_CFG_ANALOG, GPIO_AF_NONE);
    gpio_config_pin(GPIOA, 5u, GPIO_CFG_ANALOG, GPIO_AF_NONE);
    gpio_config_pin(GPIOA, 6u, GPIO_CFG_ANALOG, GPIO_AF_NONE);
    gpio_config_pin(GPIOA, 7u, GPIO_CFG_ANALOG, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, 0u, GPIO_CFG_ANALOG, GPIO_AF_NONE);

    /* PB12 hardware OCP: input with internal pull-up (active-LOW trip) */
    GPIOB->BSRR = (1UL << PIN_OCP_PB12);
    gpio_config_pin(GPIOB, PIN_OCP_PB12, GPIO_CFG_IN_PUPD, GPIO_AF_NONE);

    /* Proven Hall inputs + 3rd Hall candidate pins (leave PA13/PA14 SWD untouched!) */
    gpio_config_pin(GPIOB, PIN_HALL1_PB11, GPIO_CFG_IN_FLOAT, GPIO_AF_NONE);
    gpio_config_pin(GPIOC, PIN_HALL2_PC14, GPIO_CFG_IN_FLOAT, GPIO_AF_NONE);
    GPIOC->BSRR = (1UL << 15);
    gpio_config_pin(GPIOC, 15u, GPIO_CFG_IN_PUPD,  GPIO_AF_NONE);
    gpio_config_pin(GPIOA,  0u, GPIO_CFG_IN_FLOAT, GPIO_AF_NONE);
    gpio_config_pin(GPIOA,  1u, GPIO_CFG_IN_FLOAT, GPIO_AF_NONE);
    gpio_config_pin(GPIOD,  3u, GPIO_CFG_IN_FLOAT, GPIO_AF_NONE);

    /* Bit-banged I2C open-drain pins PB6/PB7 released HIGH */
    GPIOB->BSRR = (1UL << PIN_IMU_I2C_A) | (1UL << PIN_IMU_I2C_B);
    gpio_config_pin(GPIOB, PIN_IMU_I2C_A, GPIO_CFG_OUT_OD_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_IMU_I2C_B, GPIO_CFG_OUT_OD_50M, GPIO_AF_NONE);

    /* UART2: PA2 TX (AF1 PP 50M), PA3 RX (AF1 IN_FLOAT) */
    gpio_config_pin(GPIOA, PIN_UART2_TX, GPIO_CFG_AF_PP_50M, GPIO_AF1_UART2);
    gpio_config_pin(GPIOA, PIN_UART2_RX, GPIO_CFG_IN_FLOAT,  GPIO_AF1_UART2);

    /* Status LEDs initially OFF */
    GPIOA->BRR = (1UL << PIN_LED_STATUS_PA15);
    GPIOB->BRR = (1UL << PIN_LED_ARMED_PB2) | (1UL << PIN_LED_FAULT_PB3);
    gpio_config_pin(GPIOA, PIN_LED_STATUS_PA15, GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_LED_ARMED_PB2,   GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
    gpio_config_pin(GPIOB, PIN_LED_FAULT_PB3,   GPIO_CFG_OUT_PP_50M, GPIO_AF_NONE);
}

/* =========================================================================
 * 3. Hardware Overcurrent Protection: PB12 EXTI12 Falling-Edge @ NVIC Prio 1
 * ========================================================================= */
void hal_ocp_init(void)
{
    /* Route PB12 to EXTI12 via SYSCFG_EXTICR4 bits [3:0] = 0b0001 (Port B) */
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~0x0FUL) | 0x01UL;

    EXTI->RTSR &= ~EXTI_LINE_OCP_PB12;
    EXTI->FTSR |=  EXTI_LINE_OCP_PB12;
    EXTI->PR    =  EXTI_LINE_OCP_PB12;
    EXTI->IMR  |=  EXTI_LINE_OCP_PB12;

    /* If OCP comparator is already asserting LOW at boot, latch fault immediately */
    if ((GPIOB->IDR & (1UL << PIN_OCP_PB12)) == 0u) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        g_hw_ocp_latched = 1u;
    }

    nvic_set_priority(IRQ_EXTI4_15, 1u);
    nvic_clear_pending(IRQ_EXTI4_15);
    nvic_enable_irq(IRQ_EXTI4_15);
}

void EXTI4_15_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_LINE_OCP_PB12) != 0u) {
        /* Immediate hardware bridge shutdown before any software bookkeeping */
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        g_hw_ocp_latched = 1u;
        g_ocp_trip_count++;
        EXTI->PR = EXTI_LINE_OCP_PB12;
        app_hw_ocp_isr();
    }
}

uint8_t hal_ocp_is_latched(void)
{
    return g_hw_ocp_latched;
}

uint8_t hal_ocp_pin_active_low(void)
{
    return ((GPIOB->IDR & (1UL << PIN_OCP_PB12)) == 0u) ? 1u : 0u;
}

uint16_t hal_ocp_get_trip_count(void)
{
    return g_ocp_trip_count;
}

uint8_t hal_ocp_try_clear_latch(void)
{
    uint32_t primask = cpu_irq_save();
    /* Refuse to clear latch if inverter is still armed or PB12 is still LOW */
    if ((hal_pwm_is_armed() != 0u) || (hal_ocp_pin_active_low() != 0u)) {
        cpu_irq_restore(primask);
        return 0u;
    }
    EXTI->PR = EXTI_LINE_OCP_PB12;
    g_hw_ocp_latched = 0u;
    cpu_dsb();
    cpu_irq_restore(primask);
    return 1u;
}

/* =========================================================================
 * 4. Fail-Safe TIM1 15,625 Hz Center-Aligned PWM + ADC1 CH4..CH8 Trigger
 * ========================================================================= */
void hal_pwm_adc_init(void)
{
    /* Stop TIM1 and guarantee MOE=0 throughout configuration */
    TIM1->CR1  = 0u;
    TIM1->DIER = 0u;
    TIM1->BDTR = 0u;

    TIM1->PSC  = BOARD_PWM_TIM1_PSC;      /* 3 -> 18 MHz counter clock */
    TIM1->ARR  = BOARD_PWM_TIM1_ARR;      /* 576 -> 15,625.0 Hz center-aligned */
    TIM1->RCR  = BOARD_PWM_TIM1_RCR;      /* 1 -> 1 update IRQ per full cycle */

    TIM1->CCR1 = BOARD_PWM_NEUTRAL_CCR;
    TIM1->CCR2 = BOARD_PWM_NEUTRAL_CCR;
    TIM1->CCR3 = BOARD_PWM_NEUTRAL_CCR;
    TIM1->CCR4 = BOARD_PWM_TIM1_CCR4_TRIG; /* 565 -> ADC1 hardware trigger */

    /* PWM mode 1 with preload on CH1..CH4 (verified 0x6868) */
    TIM1->CCMR1 = TIM_CCMR_OC1PE | TIM_CCMR_OC1M_PWM1 |
                  TIM_CCMR_OC2PE | TIM_CCMR_OC2M_PWM1;
    TIM1->CCMR2 = TIM_CCMR_OC1PE | TIM_CCMR_OC1M_PWM1 |
                  TIM_CCMR_OC2PE | TIM_CCMR_OC2M_PWM1;

    /* Fail-safe idle polarity when MOE=0:
     * OIS1/2/3 = 0 (PA8/9/10 LOW), OIS1N/2N/3N = 1 (PB13/14/15 HIGH for EG2131 LIN#) */
    TIM1->CR2 = TIM_CR2_MMS_UPDATE |
                TIM_CR2_OIS1N | TIM_CR2_OIS2N | TIM_CR2_OIS3N;

    /* Active-HIGH CH1..CH3, active-LOW CH1N..CH3N, CH4 enabled for ADC (verified 0x1DDD) */
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC1NP |
                 TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC2NP |
                 TIM_CCER_CC3E | TIM_CCER_CC3NE | TIM_CCER_CC3NP |
                 TIM_CCER_CC4E;

    /* Dead-time = 60 ticks @ 72 MHz = 833.3 ns, OSSI+OSSR active, Level-1 lock, MOE=0! */
    TIM1->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | TIM_BDTR_LOCK_LVL1 |
                 (uint32_t)BOARD_PWM_TIM1_DTG;

    /* Load shadow registers and start counter with MOE=0 (bridge safely OFF) */
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR  = 0u;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_CENTER2 | TIM_CR1_URS | TIM_CR1_CEN;

    /* Now switch inverter pins to TIM1 AF2 — outputs are already held in OISx idle state */
    gpio_config_pin(GPIOA, PIN_PWM_HI_A, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);
    gpio_config_pin(GPIOA, PIN_PWM_HI_B, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);
    gpio_config_pin(GPIOA, PIN_PWM_HI_C, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);
    gpio_config_pin(GPIOB, PIN_PWM_LO_A, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);
    gpio_config_pin(GPIOB, PIN_PWM_LO_B, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);
    gpio_config_pin(GPIOB, PIN_PWM_LO_C, GPIO_CFG_AF_PP_50M, GPIO_AF2_TIM1);

    /* Configure ADC1 for single-cycle scan of CH4..CH8 triggered by TIM1_CC4 */
    ADC1->ADCFG = ADC_ADCFG_VERIFIED;
    ADC1->ADCHS = ADC_ADCHS_CH4_TO_CH8;
    ADC1->ADSTA = ADC_ADSTA_ADIF;
    ADC1->ADCR  = ADC_ADCR_VERIFIED;
}

uint8_t hal_adc_calibrate_shunts(hal_adc_cal_t *cal_out)
{
    if (cal_out == (hal_adc_cal_t *)0) {
        return 0u;
    }

    /* Guarantee inverter is disarmed during zero-current shunt offset capture */
    hal_pwm_disarm();

    uint32_t sum_dc = 0u;
    uint32_t sum_a  = 0u;
    uint32_t sum_b  = 0u;
    const uint32_t discard = 8u;
    const uint32_t total   = discard + SHUNT_CAL_SAMPLES;

    for (uint32_t i = 0u; i < total; i++) {
        ADC1->ADSTA = ADC_ADSTA_ADIF;
        uint32_t timeout = 20000u; /* > 1 ms at 72 MHz; PWM cycle is 64 us */
        while ((ADC1->ADSTA & ADC_ADSTA_ADIF) == 0u) {
            if (--timeout == 0u) {
                cal_out->valid = 0u;
                return 0u;
            }
        }
        uint16_t dc = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_DC] & ADC_ADDR_DATA_MASK);
        uint16_t ia = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_A]  & ADC_ADDR_DATA_MASK);
        uint16_t ib = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_B]  & ADC_ADDR_DATA_MASK);
        if (i >= discard) {
            sum_dc += dc;
            sum_a  += ia;
            sum_b  += ib;
        }
    }

    cal_out->offset_dc = (uint16_t)(sum_dc / SHUNT_CAL_SAMPLES);
    cal_out->offset_a  = (uint16_t)(sum_a  / SHUNT_CAL_SAMPLES);
    cal_out->offset_b  = (uint16_t)(sum_b  / SHUNT_CAL_SAMPLES);

    /* Verify all three shunt op-amp biases sit inside healthy linear window */
    if ((cal_out->offset_dc < SHUNT_CAL_MIN_COUNTS) || (cal_out->offset_dc > SHUNT_CAL_MAX_COUNTS) ||
        (cal_out->offset_a  < SHUNT_CAL_MIN_COUNTS) || (cal_out->offset_a  > SHUNT_CAL_MAX_COUNTS) ||
        (cal_out->offset_b  < SHUNT_CAL_MIN_COUNTS) || (cal_out->offset_b  > SHUNT_CAL_MAX_COUNTS)) {
        cal_out->valid = 0u;
        return 0u;
    }

    cal_out->valid = 1u;
    return 1u;
}

void hal_adc_read_all(hal_adc_raw_t *out)
{
    out->ch4_raw    = (uint16_t)(ADC1->ADDR[ADC_CH_VBUS_OR_OPTO_A] & ADC_ADDR_DATA_MASK);
    out->ch5_raw    = (uint16_t)(ADC1->ADDR[ADC_CH_VBUS_OR_OPTO_B] & ADC_ADDR_DATA_MASK);
    out->ch6_dc_raw = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_DC]       & ADC_ADDR_DATA_MASK);
    out->ch7_a_raw  = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_A]        & ADC_ADDR_DATA_MASK);
    out->ch8_b_raw  = (uint16_t)(ADC1->ADDR[ADC_CH_SHUNT_B]        & ADC_ADDR_DATA_MASK);
    ADC1->ADSTA     = ADC_ADSTA_ADIF;
}

void hal_pwm_set_duty(uint16_t ccr1, uint16_t ccr2, uint16_t ccr3)
{
    if (ccr1 > BOARD_PWM_TIM1_ARR) { ccr1 = BOARD_PWM_TIM1_ARR; }
    if (ccr2 > BOARD_PWM_TIM1_ARR) { ccr2 = BOARD_PWM_TIM1_ARR; }
    if (ccr3 > BOARD_PWM_TIM1_ARR) { ccr3 = BOARD_PWM_TIM1_ARR; }
    TIM1->CCR1 = ccr1;
    TIM1->CCR2 = ccr2;
    TIM1->CCR3 = ccr3;
}

void hal_pwm_arm(void)
{
    /* Atomic hardware interlock: prevent Prio-1 EXTI4_15 (PB12 OCP) from
     * preempting between the latch/pin check and setting TIM1->BDTR.MOE. */
    uint32_t primask = cpu_irq_save();
    if ((g_hw_ocp_latched != 0u) || (hal_ocp_pin_active_low() != 0u)) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    } else {
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
    cpu_dsb();
    cpu_irq_restore(primask);
}

void hal_pwm_disarm(void)
{
    uint32_t primask = cpu_irq_save();
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1  = BOARD_PWM_NEUTRAL_CCR;
    TIM1->CCR2  = BOARD_PWM_NEUTRAL_CCR;
    TIM1->CCR3  = BOARD_PWM_NEUTRAL_CCR;
    cpu_dsb();
    cpu_irq_restore(primask);
}

uint8_t hal_pwm_is_armed(void)
{
    return ((TIM1->BDTR & TIM_BDTR_MOE) != 0u) ? 1u : 0u;
}

/* =========================================================================
 * 5. TIM2 (390.625 Hz Outer Loop) & TIM14 (2.792 us Free-Running Hall Timer)
 * ========================================================================= */
void hal_timers_init(void)
{
    /* TIM14: 72 MHz / (200 + 1) = 358,208.96 Hz (2.79167 us/tick) */
    TIM14->CR1 = 0u;
    TIM14->PSC = BOARD_HALL_TIM14_PSC;
    TIM14->ARR = 0xFFFFu;
    TIM14->EGR = TIM_EGR_UG;
    TIM14->SR  = 0u;
    TIM14->CR1 = TIM_CR1_CEN;

    g_hall_prev_state  = hal_hall_read_raw();
    g_hall_prev_tim14  = (uint16_t)TIM14->CNT;
    g_hall_accum_ticks = 0xFFFFUL;
    g_hall_last_period = 0xFFFFu;

    /* TIM2: 72 MHz / 72 = 1 MHz; ARR = 2559 -> 2560 us = exact 390.625 Hz
     * (Note: stock dump used 0x0A00 = 2560, which yields 2561 us = 390.47 Hz.) */
    TIM2->CR1  = 0u;
    TIM2->DIER = 0u;
    TIM2->PSC  = BOARD_OUTER_TIM2_PSC;
    TIM2->ARR  = BOARD_OUTER_TIM2_ARR;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0u;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1  = TIM_CR1_ARPE | TIM_CR1_URS | TIM_CR1_CEN;
}

void hal_enable_control_irqs(void)
{
    /* TIM1 Update (15,625 Hz FOC) at Priority 2 (below PB12 OCP Priority 1) */
    TIM1->SR   = 0u;
    TIM1->DIER = TIM_DIER_UIE;
    nvic_set_priority(IRQ_TIM1_BRK_UP_TRG_COM, 2u);
    nvic_clear_pending(IRQ_TIM1_BRK_UP_TRG_COM);
    nvic_enable_irq(IRQ_TIM1_BRK_UP_TRG_COM);

    /* TIM2 Update (390.625 Hz outer tick) at Priority 3 */
    TIM2->SR = 0u;
    nvic_set_priority(IRQ_TIM2, 3u);
    nvic_clear_pending(IRQ_TIM2);
    nvic_enable_irq(IRQ_TIM2);
}

void TIM1_BRK_UP_TRG_COM_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) != 0u) {
        TIM1->SR = ~TIM_SR_UIF;
        app_fast_foc_isr();
    }
}

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_UIF) != 0u) {
        TIM2->SR = ~TIM_SR_UIF;
        app_outer_loop_isr();
    }
}

/* =========================================================================
 * 6. Hall Sensor Reader & Overflow-Safe Period Tracker
 * ========================================================================= */
void hal_hall_set_third_pin(hal_hall3_pin_t pin_sel)
{
    if ((uint8_t)pin_sel <= (uint8_t)HALL3_PIN_PD3) {
        g_hall3_pin = pin_sel;
    }
}

hal_hall3_pin_t hal_hall_get_third_pin(void)
{
    return g_hall3_pin;
}

uint8_t hal_hall_read_raw(void)
{
    uint8_t h0 = ((GPIOB->IDR & (1UL << PIN_HALL1_PB11)) != 0u) ? 1u : 0u;
    uint8_t h1 = ((GPIOC->IDR & (1UL << PIN_HALL2_PC14)) != 0u) ? 1u : 0u;
    uint8_t h2 = 0u;

    switch (g_hall3_pin) {
    case HALL3_PIN_PC15:
        h2 = ((GPIOC->IDR & (1UL << 15)) != 0u) ? 1u : 0u;
        break;
    case HALL3_PIN_PA0:
        h2 = ((GPIOA->IDR & (1UL << 0)) != 0u) ? 1u : 0u;
        break;
    case HALL3_PIN_PA1:
        h2 = ((GPIOA->IDR & (1UL << 1)) != 0u) ? 1u : 0u;
        break;
    case HALL3_PIN_PD3:
        h2 = ((GPIOD->IDR & (1UL << 3)) != 0u) ? 1u : 0u;
        break;
    default:
        h2 = 0u;
        break;
    }

    return (uint8_t)(h0 | (uint8_t)(h1 << 1u) | (uint8_t)(h2 << 2u));
}

void hal_hall_sample(uint8_t *state_out, uint16_t *period_ticks_out, uint8_t *edge_out)
{
    uint16_t now   = (uint16_t)TIM14->CNT;
    uint16_t delta = (uint16_t)(now - g_hall_prev_tim14);
    g_hall_prev_tim14 = now;

    if ((g_hall_accum_ticks + (uint32_t)delta) >= 0xFFFFUL) {
        g_hall_accum_ticks = 0xFFFFUL;
        g_hall_last_period = 0xFFFFu; /* Motor stalled (> 183 ms without edge) */
    } else {
        g_hall_accum_ticks += (uint32_t)delta;
    }

    uint8_t cur = hal_hall_read_raw();
    uint8_t edge = 0u;
    if (cur != g_hall_prev_state) {
        g_hall_prev_state = cur;
        g_hall_last_period = (uint16_t)g_hall_accum_ticks;
        g_hall_accum_ticks = 0u;
        edge = 1u;
    }

    *state_out        = cur;
    *period_ticks_out = g_hall_last_period;
    *edge_out         = edge;
}

/* =========================================================================
 * 7. Board LED Helpers
 * ========================================================================= */
void hal_led_set_status(uint8_t on)
{
    if (on != 0u) {
        GPIOA->BSRR = (1UL << PIN_LED_STATUS_PA15);
    } else {
        GPIOA->BRR  = (1UL << PIN_LED_STATUS_PA15);
    }
}

void hal_led_set_armed(uint8_t on)
{
    if (on != 0u) {
        GPIOB->BSRR = (1UL << PIN_LED_ARMED_PB2);
    } else {
        GPIOB->BRR  = (1UL << PIN_LED_ARMED_PB2);
    }
}

void hal_led_set_fault(uint8_t on)
{
    if (on != 0u) {
        GPIOB->BSRR = (1UL << PIN_LED_FAULT_PB3);
    } else {
        GPIOB->BRR  = (1UL << PIN_LED_FAULT_PB3);
    }
}
