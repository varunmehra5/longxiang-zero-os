/*
 * Clean-room register map for MindMotion MM32SPIN05PF (ARM Cortex-M0, 72 MHz)
 * Derived strictly from live read-only SWD peripheral dumps (periph_dump.txt)
 * and silicon verification on Longxiang V1.8 Board B.
 */
#ifndef MM32SPIN05_REGS_H
#define MM32SPIN05_REGS_H

#include <stddef.h>
#include <stdint.h>

/* =========================================================================
 * Peripheral Base Addresses (verified from live periph_dump.txt)
 * ========================================================================= */
#define TIM2_BASE       0x40000000UL
#define IWDG_BASE       0x40003000UL
#define UART2_BASE      0x40004400UL

#define SYSCFG_BASE     0x40010000UL
#define EXTI_BASE       0x40010400UL
#define ADC1_BASE       0x40012400UL
#define TIM1_BASE       0x40012C00UL
#define TIM14_BASE      0x40014000UL

#define DMA1_BASE       0x40020000UL
#define RCC_BASE        0x40021000UL
#define FLASH_BASE      0x40022000UL

#define GPIOA_BASE      0x48000000UL
#define GPIOB_BASE      0x48000400UL
#define GPIOC_BASE      0x48000800UL
#define GPIOD_BASE      0x48000C00UL

#define SYSTICK_BASE    0xE000E010UL
#define NVIC_BASE       0xE000E100UL
#define SCB_BASE        0xE000ED00UL

/* =========================================================================
 * IRQ Numbers (verified via NVIC_ISER=0x0000A080, IPR1=0x40000000, IPR3=0xC0008000)
 * ========================================================================= */
#define IRQ_EXTI4_15            7u
#define IRQ_TIM1_BRK_UP_TRG_COM 13u
#define IRQ_TIM2                15u
#define IRQ_UART2               28u

/* =========================================================================
 * RCC (0x40021000)
 * Live silicon snapshot:
 *   CR      = 0x00104E03 (HSION=1, HSIRDY=1, HSI72 bit 20 = 1)
 *   CFGR    = 0x0000040A (PPRE1=/2, SW=2, SWS=2)
 *   AHBENR  = 0x001E0015 (DMA1 | SRAM | FLITF | IOPA..IOPD)
 *   APB2ENR = 0x00010A01 (SYSCFG | ADC1 | TIM1 | TIM14)
 *   APB1ENR = 0x00020001 (TIM2 | UART2)
 * ========================================================================= */
typedef struct {
    volatile uint32_t CR;       /* +0x00 */
    volatile uint32_t CFGR;     /* +0x04 */
    volatile uint32_t CIR;      /* +0x08 */
    volatile uint32_t APB2RSTR; /* +0x0C */
    volatile uint32_t APB1RSTR; /* +0x10 */
    volatile uint32_t AHBENR;   /* +0x14 */
    volatile uint32_t APB2ENR;  /* +0x18 */
    volatile uint32_t APB1ENR;  /* +0x1C */
    volatile uint32_t BDCR;     /* +0x20 */
    volatile uint32_t CSR;      /* +0x24 */
    volatile uint32_t AHBRSTR;  /* +0x28 */
    volatile uint32_t CFGR2;    /* +0x2C */
} RCC_TypeDef;

_Static_assert(offsetof(RCC_TypeDef, AHBENR)  == 0x14u, "RCC AHBENR offset");
_Static_assert(offsetof(RCC_TypeDef, APB2ENR) == 0x18u, "RCC APB2ENR offset");
_Static_assert(offsetof(RCC_TypeDef, APB1ENR) == 0x1Cu, "RCC APB1ENR offset");

#define RCC                     ((RCC_TypeDef *)RCC_BASE)

#define RCC_CR_HSION            (1UL << 0)
#define RCC_CR_HSIRDY           (1UL << 1)
#define RCC_CR_HSEON            (1UL << 16)
#define RCC_CR_HSERDY           (1UL << 17)
#define RCC_CR_HSI72_SEL        (1UL << 20) /* 0x00100000: enables 72 MHz HSI */

#define RCC_CFGR_SW_MASK        (0x3UL << 0)
#define RCC_CFGR_SW_HSI_DIV6    (0x0UL << 0)
#define RCC_CFGR_SW_HSE         (0x1UL << 0)
#define RCC_CFGR_SW_HSI72       (0x2UL << 0)
#define RCC_CFGR_SWS_MASK       (0x3UL << 2)
#define RCC_CFGR_SWS_HSI72      (0x2UL << 2)
#define RCC_CFGR_HPRE_MASK      (0xFUL << 4)
#define RCC_CFGR_PPRE1_MASK     (0x7UL << 8)
#define RCC_CFGR_PPRE1_DIV2     (0x4UL << 8) /* PCLK1 = 36 MHz */
#define RCC_CFGR_PPRE2_MASK     (0x7UL << 11)

#define RCC_AHBENR_DMA1EN       (1UL << 0)
#define RCC_AHBENR_SRAMEN       (1UL << 2)
#define RCC_AHBENR_FLITFEN      (1UL << 4)
#define RCC_AHBENR_IOPAEN       (1UL << 17)
#define RCC_AHBENR_IOPBEN       (1UL << 18)
#define RCC_AHBENR_IOPCEN       (1UL << 19)
#define RCC_AHBENR_IOPDEN       (1UL << 20)

#define RCC_APB2ENR_SYSCFGEN    (1UL << 0)
#define RCC_APB2ENR_ADC1EN      (1UL << 9)
#define RCC_APB2ENR_TIM1EN      (1UL << 11)
#define RCC_APB2ENR_TIM14EN     (1UL << 16)

#define RCC_APB1ENR_TIM2EN      (1UL << 0)
#define RCC_APB1ENR_UART2EN     (1UL << 17)

/* =========================================================================
 * FLASH (0x40022000) — live FLASH_ACR = 0x32 (2 WS + prefetch active)
 * ========================================================================= */
typedef struct {
    volatile uint32_t ACR;      /* +0x00 */
} FLASH_TypeDef;

#define FLASH                   ((FLASH_TypeDef *)FLASH_BASE)
#define FLASH_ACR_LATENCY_MASK  (0x7UL << 0)
#define FLASH_ACR_LATENCY_2WS   (0x2UL << 0)
#define FLASH_ACR_PRFTBE        (1UL << 4)
#define FLASH_ACR_PRFTBS        (1UL << 5)

/* =========================================================================
 * GPIO (0x48000000..0x48000C00)
 * MM32SPIN05PF uses CRL/CRH (4-bit mode/cnf per pin) + AFRL/AFRH at +0x20/+0x24.
 * ========================================================================= */
typedef struct {
    volatile uint32_t CRL;      /* +0x00 pins 0..7  */
    volatile uint32_t CRH;      /* +0x04 pins 8..15 */
    volatile uint32_t IDR;      /* +0x08 */
    volatile uint32_t ODR;      /* +0x0C */
    volatile uint32_t BSRR;     /* +0x10 */
    volatile uint32_t BRR;      /* +0x14 */
    volatile uint32_t LCKR;     /* +0x18 */
    volatile uint32_t DCR;      /* +0x1C */
    volatile uint32_t AFRL;     /* +0x20 pins 0..7  */
    volatile uint32_t AFRH;     /* +0x24 pins 8..15 */
} GPIO_TypeDef;

_Static_assert(offsetof(GPIO_TypeDef, IDR)  == 0x08u, "GPIO IDR offset");
_Static_assert(offsetof(GPIO_TypeDef, ODR)  == 0x0Cu, "GPIO ODR offset");
_Static_assert(offsetof(GPIO_TypeDef, AFRL) == 0x20u, "GPIO AFRL offset");
_Static_assert(offsetof(GPIO_TypeDef, AFRH) == 0x24u, "GPIO AFRH offset");

#define GPIOA                   ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB                   ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC                   ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOD                   ((GPIO_TypeDef *)GPIOD_BASE)

#define GPIO_CFG_ANALOG         0x0UL /* MODE=00, CNF=00 */
#define GPIO_CFG_IN_FLOAT       0x4UL /* MODE=00, CNF=01 */
#define GPIO_CFG_IN_PUPD        0x8UL /* MODE=00, CNF=10 (ODR selects PU/PD) */
#define GPIO_CFG_OUT_PP_50M     0x3UL /* MODE=11, CNF=00 */
#define GPIO_CFG_OUT_OD_50M     0x7UL /* MODE=11, CNF=01 */
#define GPIO_CFG_AF_PP_50M      0xBUL /* MODE=11, CNF=10 */
#define GPIO_CFG_AF_OD_50M      0xFUL /* MODE=11, CNF=11 */

#define GPIO_AF0_SWD            0x0UL
#define GPIO_AF1_UART2          0x1UL
#define GPIO_AF2_TIM1           0x2UL
#define GPIO_AF_NONE            0xFUL

/* =========================================================================
 * TIM1 (0x40012C00), TIM2 (0x40000000), TIM14 (0x40014000)
 * ========================================================================= */
typedef struct {
    volatile uint32_t CR1;      /* +0x00 */
    volatile uint32_t CR2;      /* +0x04 */
    volatile uint32_t SMCR;     /* +0x08 */
    volatile uint32_t DIER;     /* +0x0C */
    volatile uint32_t SR;       /* +0x10 */
    volatile uint32_t EGR;      /* +0x14 */
    volatile uint32_t CCMR1;    /* +0x18 */
    volatile uint32_t CCMR2;    /* +0x1C */
    volatile uint32_t CCER;     /* +0x20 */
    volatile uint32_t CNT;      /* +0x24 */
    volatile uint32_t PSC;      /* +0x28 */
    volatile uint32_t ARR;      /* +0x2C */
    volatile uint32_t RCR;      /* +0x30 */
    volatile uint32_t CCR1;     /* +0x34 */
    volatile uint32_t CCR2;     /* +0x38 */
    volatile uint32_t CCR3;     /* +0x3C */
    volatile uint32_t CCR4;     /* +0x40 */
    volatile uint32_t BDTR;     /* +0x44 */
    volatile uint32_t DCR;      /* +0x48 */
    volatile uint32_t DMAR;     /* +0x4C */
} TIM_TypeDef;

_Static_assert(offsetof(TIM_TypeDef, CCER) == 0x20u, "TIM CCER offset");
_Static_assert(offsetof(TIM_TypeDef, PSC)  == 0x28u, "TIM PSC offset");
_Static_assert(offsetof(TIM_TypeDef, ARR)  == 0x2Cu, "TIM ARR offset");
_Static_assert(offsetof(TIM_TypeDef, RCR)  == 0x30u, "TIM RCR offset");
_Static_assert(offsetof(TIM_TypeDef, CCR4) == 0x40u, "TIM CCR4 offset");
_Static_assert(offsetof(TIM_TypeDef, BDTR) == 0x44u, "TIM BDTR offset");

#define TIM1                    ((TIM_TypeDef *)TIM1_BASE)
#define TIM2                    ((TIM_TypeDef *)TIM2_BASE)
#define TIM14                   ((TIM_TypeDef *)TIM14_BASE)

#define TIM_CR1_CEN             (1UL << 0)
#define TIM_CR1_UDIS            (1UL << 1)
#define TIM_CR1_URS             (1UL << 2)
#define TIM_CR1_OPM             (1UL << 3)
#define TIM_CR1_DIR             (1UL << 4)
#define TIM_CR1_CMS_CENTER2     (2UL << 5)
#define TIM_CR1_ARPE            (1UL << 7)

#define TIM_CR2_MMS_UPDATE      (2UL << 4)
#define TIM_CR2_OIS1            (1UL << 8)
#define TIM_CR2_OIS1N           (1UL << 9)
#define TIM_CR2_OIS2            (1UL << 10)
#define TIM_CR2_OIS2N           (1UL << 11)
#define TIM_CR2_OIS3            (1UL << 12)
#define TIM_CR2_OIS3N           (1UL << 13)

#define TIM_DIER_UIE            (1UL << 0)
#define TIM_SR_UIF              (1UL << 0)
#define TIM_EGR_UG              (1UL << 0)

#define TIM_CCMR_OC1PE          (1UL << 3)
#define TIM_CCMR_OC1M_PWM1      (6UL << 4)
#define TIM_CCMR_OC2PE          (1UL << 11)
#define TIM_CCMR_OC2M_PWM1      (6UL << 12)

#define TIM_CCER_CC1E           (1UL << 0)
#define TIM_CCER_CC1P           (1UL << 1)
#define TIM_CCER_CC1NE          (1UL << 2)
#define TIM_CCER_CC1NP          (1UL << 3)
#define TIM_CCER_CC2E           (1UL << 4)
#define TIM_CCER_CC2P           (1UL << 5)
#define TIM_CCER_CC2NE          (1UL << 6)
#define TIM_CCER_CC2NP          (1UL << 7)
#define TIM_CCER_CC3E           (1UL << 8)
#define TIM_CCER_CC3P           (1UL << 9)
#define TIM_CCER_CC3NE          (1UL << 10)
#define TIM_CCER_CC3NP          (1UL << 11)
#define TIM_CCER_CC4E           (1UL << 12)

#define TIM_BDTR_DTG_MASK       0x00FFUL
#define TIM_BDTR_LOCK_LVL1      (1UL << 8)
#define TIM_BDTR_OSSI           (1UL << 10)
#define TIM_BDTR_OSSR           (1UL << 11)
#define TIM_BDTR_BKE            (1UL << 12)
#define TIM_BDTR_BKP            (1UL << 13)
#define TIM_BDTR_AOE            (1UL << 14)
#define TIM_BDTR_MOE            (1UL << 15)

/* =========================================================================
 * ADC1 (0x40012400) — MindMotion per-channel ADDR[0..11] architecture
 * Live silicon snapshot:
 *   ADCFG = 0x00000421 (ADEN=1, ADCPRE=/6, SAMCTL)
 *   ADCR  = 0x00040304 (TRGEN=1, ADST=1, single-cycle scan, TIM1_CC4 trig)
 *   ADCHS = 0x000001F0 (CH4..CH8 enabled)
 *   ADDR[4..8] @ +0x28, +0x2C, +0x30, +0x34, +0x38
 * ========================================================================= */
typedef struct {
    volatile uint32_t ADDATA;    /* +0x00 */
    volatile uint32_t ADCFG;     /* +0x04 */
    volatile uint32_t ADCR;      /* +0x08 */
    volatile uint32_t ADCHS;     /* +0x0C */
    volatile uint32_t ADCMPR;    /* +0x10 */
    volatile uint32_t ADSTA;     /* +0x14 */
    volatile uint32_t ADDR[12];  /* +0x18..+0x44 (CH0..CH11) */
} ADC_TypeDef;

_Static_assert(offsetof(ADC_TypeDef, ADCHS) == 0x0Cu, "ADC ADCHS offset");
_Static_assert(offsetof(ADC_TypeDef, ADSTA) == 0x14u, "ADC ADSTA offset");
_Static_assert(offsetof(ADC_TypeDef, ADDR)  == 0x18u, "ADC ADDR0 offset");

#define ADC1                    ((ADC_TypeDef *)ADC1_BASE)

#define ADC_ADCFG_ADEN          (1UL << 0)
#define ADC_ADCFG_VERIFIED      0x00000421UL /* Live dump: ADEN + prescaler + sample time */

#define ADC_ADCR_ADIE           (1UL << 0)
#define ADC_ADCR_TRGEN          (1UL << 2)
#define ADC_ADCR_DMAEN          (1UL << 3)
#define ADC_ADCR_ADST           (1UL << 8)
#define ADC_ADCR_ADMD_SCAN      (1UL << 9)
#define ADC_ADCR_TRG_TIM1_CC4   (1UL << 18)
#define ADC_ADCR_VERIFIED       0x00040304UL /* Live dump: TRGEN | ADST | SCAN | TIM1_CC4 */

#define ADC_ADCHS_CH4           (1UL << 4)
#define ADC_ADCHS_CH5           (1UL << 5)
#define ADC_ADCHS_CH6           (1UL << 6)
#define ADC_ADCHS_CH7           (1UL << 7)
#define ADC_ADCHS_CH8           (1UL << 8)
#define ADC_ADCHS_CH4_TO_CH8    0x000001F0UL

#define ADC_ADSTA_ADIF          (1UL << 0)
#define ADC_ADDR_DATA_MASK      0x00000FFFUL
#define ADC_ADDR_VALID          (1UL << 21)

/* =========================================================================
 * DMA1 (0x40020000) — Channel 4 @ +0x44 drives UART2->TDR (0x40004400)
 * ========================================================================= */
typedef struct {
    volatile uint32_t CCR;      /* +0x00 */
    volatile uint32_t CNDTR;    /* +0x04 */
    volatile uint32_t CPAR;     /* +0x08 */
    volatile uint32_t CMAR;     /* +0x0C */
    volatile uint32_t RESERVED; /* +0x10 */
} DMA_Channel_TypeDef;

typedef struct {
    volatile uint32_t ISR;              /* +0x00 */
    volatile uint32_t IFCR;             /* +0x04 */
    DMA_Channel_TypeDef CH[5];          /* +0x08..+0x6B (CH1..CH5) */
} DMA_TypeDef;

_Static_assert(sizeof(DMA_Channel_TypeDef) == 0x14u, "DMA channel stride");
_Static_assert(offsetof(DMA_TypeDef, CH) + 3u * sizeof(DMA_Channel_TypeDef) == 0x44u,
               "DMA1 CH4 offset");

#define DMA1                    ((DMA_TypeDef *)DMA1_BASE)
#define DMA1_CH4                (&DMA1->CH[3])

#define DMA_ISR_GIF4            (1UL << 12)
#define DMA_ISR_TCIF4           (1UL << 13)
#define DMA_ISR_HTIF4           (1UL << 14)
#define DMA_ISR_TEIF4           (1UL << 15)
#define DMA_IFCR_CGIF4          (1UL << 12)
#define DMA_IFCR_CTCIF4         (1UL << 13)
#define DMA_IFCR_CHTIF4         (1UL << 14)
#define DMA_IFCR_CTEIF4         (1UL << 15)

#define DMA_CCR_EN              (1UL << 0)
#define DMA_CCR_TCIE            (1UL << 1)
#define DMA_CCR_DIR_MEM2PERIPH  (1UL << 4)
#define DMA_CCR_CIRC            (1UL << 5)
#define DMA_CCR_PINC            (1UL << 6)
#define DMA_CCR_MINC            (1UL << 7)
#define DMA_CCR_PSIZE_8         (0UL << 8)
#define DMA_CCR_PSIZE_16        (1UL << 8)
#define DMA_CCR_MSIZE_8         (0UL << 10)
#define DMA_CCR_PL_HIGH         (2UL << 12)

/* =========================================================================
 * UART2 (0x40004400) — MindMotion UART register block
 * Live silicon snapshot: GCR=0x1B, CCR=0x30, BRR=0x13 (19), FRA=0x08 (8)
 * ========================================================================= */
typedef struct {
    volatile uint32_t TDR;      /* +0x00 */
    volatile uint32_t RDR;      /* +0x04 */
    volatile uint32_t CSR;      /* +0x08 */
    volatile uint32_t ISR;      /* +0x0C */
    volatile uint32_t IER;      /* +0x10 */
    volatile uint32_t ICR;      /* +0x14 */
    volatile uint32_t GCR;      /* +0x18 */
    volatile uint32_t CCR;      /* +0x1C */
    volatile uint32_t BRR;      /* +0x20 */
    volatile uint32_t FRA;      /* +0x24 */
    volatile uint32_t RXAR;     /* +0x28 */
    volatile uint32_t RXMR;     /* +0x2C */
    volatile uint32_t ABRCR;    /* +0x30 */
    volatile uint32_t IRDA;     /* +0x34 */
} UART_TypeDef;

_Static_assert(offsetof(UART_TypeDef, GCR) == 0x18u, "UART GCR offset");
_Static_assert(offsetof(UART_TypeDef, BRR) == 0x20u, "UART BRR offset");
_Static_assert(offsetof(UART_TypeDef, FRA) == 0x24u, "UART FRA offset");

#define UART2                   ((UART_TypeDef *)UART2_BASE)

#define UART_CSR_TXC            (1UL << 0)
#define UART_CSR_RXAVL          (1UL << 1)
#define UART_CSR_TXFULL         (1UL << 2)
#define UART_CSR_TXEPT          (1UL << 3)

#define UART_ISR_TX_INTF        (1UL << 0)
#define UART_ISR_RX_INTF        (1UL << 1)
#define UART_ISR_TXC_INTF       (1UL << 2)
#define UART_ISR_RXOERR_INTF    (1UL << 3)
#define UART_ISR_RXPERR_INTF    (1UL << 4)
#define UART_ISR_RXFERR_INTF    (1UL << 5)

#define UART_IER_TXIEN          (1UL << 0)
#define UART_IER_RXIEN          (1UL << 1)
#define UART_IER_RXOERR_IEN     (1UL << 3)

#define UART_GCR_UARTEN         (1UL << 0)
#define UART_GCR_DMAMODE        (1UL << 1)
#define UART_GCR_AUTOFLOWEN     (1UL << 2)
#define UART_GCR_RXEN           (1UL << 3)
#define UART_GCR_TXEN           (1UL << 4)

#define UART_CCR_CHAR_8BIT      (3UL << 4) /* 8N1 = 0x30 */

/* =========================================================================
 * SYSCFG (0x40010000) & EXTI (0x40010400)
 * Live silicon snapshot: SYSCFG_EXTICR4 (+0x14) = 0x01 (PB12 -> EXTI12),
 * EXTI_IMR = 0x1000, EXTI_FTSR = 0x1000.
 * ========================================================================= */
typedef struct {
    volatile uint32_t CFGR;      /* +0x00 */
    volatile uint32_t RESERVED0; /* +0x04 */
    volatile uint32_t EXTICR[4]; /* +0x08..+0x14 */
} SYSCFG_TypeDef;

_Static_assert(offsetof(SYSCFG_TypeDef, EXTICR) + 3u * 4u == 0x14u,
               "SYSCFG EXTICR4 offset");

typedef struct {
    volatile uint32_t IMR;      /* +0x00 */
    volatile uint32_t EMR;      /* +0x04 */
    volatile uint32_t RTSR;     /* +0x08 */
    volatile uint32_t FTSR;     /* +0x0C */
    volatile uint32_t SWIER;    /* +0x10 */
    volatile uint32_t PR;       /* +0x14 */
} EXTI_TypeDef;

_Static_assert(offsetof(EXTI_TypeDef, FTSR) == 0x0Cu, "EXTI FTSR offset");
_Static_assert(offsetof(EXTI_TypeDef, PR)   == 0x14u, "EXTI PR offset");

#define SYSCFG                  ((SYSCFG_TypeDef *)SYSCFG_BASE)
#define EXTI                    ((EXTI_TypeDef *)EXTI_BASE)

/* =========================================================================
 * IWDG (0x40003000)
 * ========================================================================= */
typedef struct {
    volatile uint32_t KR;       /* +0x00 */
    volatile uint32_t PR;       /* +0x04 */
    volatile uint32_t RLR;      /* +0x08 */
    volatile uint32_t SR;       /* +0x0C */
} IWDG_TypeDef;

#define IWDG                    ((IWDG_TypeDef *)IWDG_BASE)

/* =========================================================================
 * Cortex-M0 Core: SysTick (0xE000E010), NVIC (0xE000E100), SCB (0xE000ED00)
 * ========================================================================= */
typedef struct {
    volatile uint32_t CSR;      /* +0x00 */
    volatile uint32_t RVR;      /* +0x04 */
    volatile uint32_t CVR;      /* +0x08 */
    volatile uint32_t CALIB;    /* +0x0C */
} SYSTICK_TypeDef;

typedef struct {
    volatile uint32_t ISER;         /* +0x000 */
    volatile uint32_t RESERVED0[31];
    volatile uint32_t ICER;         /* +0x080 */
    volatile uint32_t RESERVED1[31];
    volatile uint32_t ISPR;         /* +0x100 */
    volatile uint32_t RESERVED2[31];
    volatile uint32_t ICPR;         /* +0x180 */
    volatile uint32_t RESERVED3[95];
    volatile uint32_t IPR[8];       /* +0x300 (0xE000E400) */
} NVIC_TypeDef;

_Static_assert(offsetof(NVIC_TypeDef, ICER) == 0x080u, "NVIC ICER offset");
_Static_assert(offsetof(NVIC_TypeDef, ICPR) == 0x180u, "NVIC ICPR offset");
_Static_assert(offsetof(NVIC_TypeDef, IPR)  == 0x300u, "NVIC IPR offset");

typedef struct {
    volatile uint32_t CPUID;    /* +0x00 */
    volatile uint32_t ICSR;     /* +0x04 */
    volatile uint32_t RESERVED0;
    volatile uint32_t AIRCR;    /* +0x0C */
    volatile uint32_t SCR;      /* +0x10 */
    volatile uint32_t CCR;      /* +0x14 */
    volatile uint32_t RESERVED1;
    volatile uint32_t SHPR2;    /* +0x1C */
    volatile uint32_t SHPR3;    /* +0x20 */
} SCB_TypeDef;

#define SYSTICK                 ((SYSTICK_TypeDef *)SYSTICK_BASE)
#define NVIC                    ((NVIC_TypeDef *)NVIC_BASE)
#define SCB                     ((SCB_TypeDef *)SCB_BASE)

/* =========================================================================
 * Cortex-M0 Core & NVIC Helpers (32-bit word-safe IPR access for ARMv6-M)
 * ========================================================================= */
static inline void cpu_disable_irq(void)
{
#ifdef __arm__
    __asm__ volatile("cpsid i" ::: "memory");
#endif
}

static inline void cpu_enable_irq(void)
{
#ifdef __arm__
    __asm__ volatile("cpsie i" ::: "memory");
#endif
}

static inline uint32_t cpu_irq_save(void)
{
#ifdef __arm__
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
    return primask;
#else
    return 0u;
#endif
}

static inline void cpu_irq_restore(uint32_t primask)
{
#ifdef __arm__
    __asm__ volatile("msr primask, %0" :: "r"(primask) : "memory");
#else
    (void)primask;
#endif
}

static inline void cpu_dsb(void)
{
#ifdef __arm__
    __asm__ volatile("dsb" ::: "memory");
#endif
}

static inline void cpu_isb(void)
{
#ifdef __arm__
    __asm__ volatile("isb" ::: "memory");
#endif
}

static inline void cpu_wfi(void)
{
#ifdef __arm__
    __asm__ volatile("wfi" ::: "memory");
#endif
}

static inline void cpu_nop(void)
{
#ifdef __arm__
    __asm__ volatile("nop");
#endif
}

static inline void nvic_set_priority(uint8_t irq, uint8_t prio_0_to_3)
{
    uint32_t reg_idx = (uint32_t)(irq >> 2u);
    uint32_t shift   = (uint32_t)(irq & 0x3u) * 8u;
    uint32_t val     = NVIC->IPR[reg_idx];
    val &= ~(0xFFUL << shift);
    val |= (((uint32_t)(prio_0_to_3 & 0x3u) << 6u) << shift);
    NVIC->IPR[reg_idx] = val;
}

static inline void nvic_clear_pending(uint8_t irq)
{
    NVIC->ICPR = (1UL << (irq & 0x1Fu));
}

static inline void nvic_enable_irq(uint8_t irq)
{
    NVIC->ISER = (1UL << (irq & 0x1Fu));
}

static inline void nvic_disable_irq(uint8_t irq)
{
    NVIC->ICER = (1UL << (irq & 0x1Fu));
    /* ARM AN321 Cortex-M0 barrier: ensure IRQ cannot fire after disable */
    cpu_dsb();
    cpu_isb();
}

/* Pin configuration helper for MM32SPIN05PF CRL/CRH + AFRL/AFRH */
static inline void gpio_config_pin(GPIO_TypeDef *port, uint8_t pin,
                                   uint32_t cfg_4bit, uint32_t af_4bit)
{
    if (pin < 8u) {
        uint32_t shift = (uint32_t)pin * 4u;
        port->CRL  = (port->CRL  & ~(0xFUL << shift)) | ((cfg_4bit & 0xFUL) << shift);
        port->AFRL = (port->AFRL & ~(0xFUL << shift)) | ((af_4bit  & 0xFUL) << shift);
    } else {
        uint32_t shift = (uint32_t)(pin - 8u) * 4u;
        port->CRH  = (port->CRH  & ~(0xFUL << shift)) | ((cfg_4bit & 0xFUL) << shift);
        port->AFRH = (port->AFRH & ~(0xFUL << shift)) | ((af_4bit  & 0xFUL) << shift);
    }
}

#endif /* MM32SPIN05_REGS_H */
