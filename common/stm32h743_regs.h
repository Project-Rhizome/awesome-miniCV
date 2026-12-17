#ifndef MINORCV_STM32H743_REGS_H
#define MINORCV_STM32H743_REGS_H

#include <stdint.h>

/* ============================================================================
 * Minimal Self-Contained STM32H743 Register Definitions (ST RM0433)
 * ============================================================================ */

#define __IO volatile

/* Peripheral Base Addresses */
#define PERIPH_BASE         (0x40000000UL)
#define APB1PERIPH_BASE     (0x40000000UL)
#define APB2PERIPH_BASE     (0x40010000UL)
#define AHB1PERIPH_BASE     (0x40020000UL)
#define AHB2PERIPH_BASE     (0x48020000UL)
#define AHB3PERIPH_BASE     (0x52000000UL)
#define AHB4PERIPH_BASE     (0x58020000UL)

#define TIM2_BASE           (APB1PERIPH_BASE + 0x0000UL) /* 0x40000000 */
#define TIM4_BASE           (APB1PERIPH_BASE + 0x0800UL) /* 0x40000800 */
#define TIM12_BASE          (APB1PERIPH_BASE + 0x1800UL) /* 0x40001800 */
#define SPI2_BASE           (APB1PERIPH_BASE + 0x3800UL) /* 0x40003800 */
#define USART3_BASE         (APB1PERIPH_BASE + 0x4800UL) /* 0x40004800 */
#define I2C1_BASE           (APB1PERIPH_BASE + 0x5400UL) /* 0x40005400 */
#define TIM1_BASE           (APB2PERIPH_BASE + 0x0000UL) /* 0x40010000 */
#define USART1_BASE         (APB2PERIPH_BASE + 0x1000UL) /* 0x40011000 */
#define DMA1_BASE           (AHB1PERIPH_BASE + 0x0000UL) /* 0x40020000 */
#define DMA2_BASE           (AHB1PERIPH_BASE + 0x0400UL) /* 0x40020400 */
#define DMAMUX1_BASE        (AHB1PERIPH_BASE + 0x0800UL) /* 0x40020800 */
#define DCMI_BASE           (AHB2PERIPH_BASE + 0x0000UL) /* 0x48020000 */
#define DMA2D_BASE          (AHB3PERIPH_BASE + 0x1000UL) /* 0x52001000 */
#define FLASH_R_BASE        (AHB3PERIPH_BASE + 0x2000UL) /* 0x52002000 */
#define JPEG_BASE           (AHB3PERIPH_BASE + 0x3000UL) /* 0x52003000 */
#define SYSCFG_BASE         (0x58000400UL)
#define IWDG1_BASE          (0x58004800UL)
#define GPIOA_BASE          (AHB4PERIPH_BASE + 0x0000UL) /* 0x58020000 */
#define GPIOB_BASE          (AHB4PERIPH_BASE + 0x0400UL) /* 0x58020400 */
#define GPIOC_BASE          (AHB4PERIPH_BASE + 0x0800UL) /* 0x58020800 */
#define GPIOD_BASE          (AHB4PERIPH_BASE + 0x0C00UL) /* 0x58020C00 */
#define GPIOE_BASE          (AHB4PERIPH_BASE + 0x1000UL) /* 0x58021000 */
#define RCC_BASE            (AHB4PERIPH_BASE + 0x4400UL) /* 0x58024400 */
#define PWR_BASE            (AHB4PERIPH_BASE + 0x4800UL) /* 0x58024800 */

/* ----------------------------------------------------------------------------
 * FLASH Interface Registers (0x52002000, Bank 1 @ +0x000, Bank 2 @ +0x100)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t ACR;              /* 0x000: Access Control Register */
    __IO uint32_t KEYR1;            /* 0x004: Bank 1 Key Register */
    __IO uint32_t OPTKEYR;          /* 0x008: Option Key Register */
    __IO uint32_t CR1;              /* 0x00C: Bank 1 Control Register */
    __IO uint32_t SR1;              /* 0x010: Bank 1 Status Register */
    __IO uint32_t CCR1;             /* 0x014: Bank 1 Clear Control Register */
    uint32_t      RESERVED0[58];    /* 0x018 .. 0x0FC */
    __IO uint32_t ACR2;             /* 0x100: Access Control Register (Bank 2 mirror) */
    __IO uint32_t KEYR2;            /* 0x104: Bank 2 Key Register */
    uint32_t      RESERVED1;        /* 0x108 */
    __IO uint32_t CR2;              /* 0x10C: Bank 2 Control Register */
    __IO uint32_t SR2;              /* 0x110: Bank 2 Status Register */
    __IO uint32_t CCR2;             /* 0x114: Bank 2 Clear Control Register */
} FLASH_TypeDef;

#define FLASH                       ((FLASH_TypeDef *)FLASH_R_BASE)
#define FLASH_ACR_LATENCY_Pos       (0U)
#define FLASH_ACR_LATENCY_Msk       (0x0FUL << FLASH_ACR_LATENCY_Pos)
#define FLASH_ACR_WRHIGHFREQ_Pos    (4U)
#define FLASH_ACR_WRHIGHFREQ_Msk    (0x03UL << FLASH_ACR_WRHIGHFREQ_Pos)

#define FLASH_KEY1                  (0x45670123UL)
#define FLASH_KEY2                  (0xCDEF89ABUL)

#define FLASH_CR_LOCK               (1UL << 0)
#define FLASH_CR_PG                 (1UL << 1)
#define FLASH_CR_SER                (1UL << 2)
#define FLASH_CR_PSIZE_32           (2UL << 4)
#define FLASH_CR_PSIZE_64           (3UL << 4)
#define FLASH_CR_FW                 (1UL << 6)
#define FLASH_CR_START              (1UL << 7)
#define FLASH_CR_SNB_Pos            (8U)
#define FLASH_CR_SNB_Msk            (0x07UL << FLASH_CR_SNB_Pos)

#define FLASH_SR_BSY                (1UL << 0)
#define FLASH_SR_WBNE               (1UL << 1)
#define FLASH_SR_QW                 (1UL << 2)
#define FLASH_SR_EOP                (1UL << 16)
#define FLASH_SR_ERR_MASK           (0x07EE0000UL)
#define FLASH_CCR_CLR_ALL           (0x07FF0000UL)

/* ----------------------------------------------------------------------------
 * PWR Registers (0x58024800)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR1;      /* 0x00 */
    __IO uint32_t CSR1;     /* 0x04 */
    __IO uint32_t CR2;      /* 0x08 */
    __IO uint32_t CR3;      /* 0x0C */
    __IO uint32_t CPUCR;    /* 0x10 */
    uint32_t      RESERVED0;/* 0x14 */
    __IO uint32_t D3CR;     /* 0x18 */
} PWR_TypeDef;

#define PWR                 ((PWR_TypeDef *)PWR_BASE)
#define PWR_CSR1_ACTVOSRDY  (1UL << 13)
#define PWR_CR3_LDOEN       (1UL << 1)
#define PWR_CR3_SCUEN       (1UL << 2)
#define PWR_CR3_USB33DEN    (1UL << 24)
#define PWR_CR3_USBREGEN    (1UL << 25)
#define PWR_CR3_USB33RDY    (1UL << 26)
#define PWR_D3CR_VOSRDY     (1UL << 13)
#define PWR_D3CR_VOS_Pos    (14U)
#define PWR_D3CR_VOS_Msk    (0x03UL << PWR_D3CR_VOS_Pos)
#define PWR_D3CR_VOS_SCALE1 (0x03UL << PWR_D3CR_VOS_Pos)

/* ----------------------------------------------------------------------------
 * RCC Registers (0x58024400)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR;           /* 0x00 */
    __IO uint32_t HSICFGR;      /* 0x04 */
    __IO uint32_t CRRCR;        /* 0x08 */
    __IO uint32_t CSICFGR;      /* 0x0C */
    __IO uint32_t CFGR;         /* 0x10 */
    uint32_t      RESERVED0;    /* 0x14 */
    __IO uint32_t D1CFGR;       /* 0x18 */
    __IO uint32_t D2CFGR;       /* 0x1C */
    __IO uint32_t D3CFGR;       /* 0x20 */
    uint32_t      RESERVED1;    /* 0x24 */
    __IO uint32_t PLLCKSELR;    /* 0x28 */
    __IO uint32_t PLLCFGR;      /* 0x2C */
    __IO uint32_t PLL1DIVR;     /* 0x30 */
    __IO uint32_t PLL1FRACR;    /* 0x34 */
    __IO uint32_t PLL2DIVR;     /* 0x38 */
    __IO uint32_t PLL2FRACR;    /* 0x3C */
    __IO uint32_t PLL3DIVR;     /* 0x40 */
    __IO uint32_t PLL3FRACR;    /* 0x44 */
    uint32_t      RESERVED2;    /* 0x48 */
    __IO uint32_t D1CCIPR;      /* 0x4C */
    __IO uint32_t D2CCIP1R;     /* 0x50 */
    __IO uint32_t D2CCIP2R;     /* 0x54 */
    __IO uint32_t D3CCIPR;      /* 0x58 */
    uint32_t      RESERVED2B[13]; /* 0x5C .. 0x8C */
    __IO uint32_t APB1LRSTR;    /* 0x90 */
    uint32_t      RESERVED2C[15]; /* 0x94 .. 0xCC */
    __IO uint32_t RSR;          /* 0xD0: Reset Status Register */
    __IO uint32_t AHB3ENR;      /* 0xD4 */
    __IO uint32_t AHB1ENR;      /* 0xD8 */
    __IO uint32_t AHB2ENR;      /* 0xDC */
    __IO uint32_t AHB4ENR;      /* 0xE0 */
    __IO uint32_t APB3ENR;      /* 0xE4 */
    __IO uint32_t APB1LENR;     /* 0xE8 */
    __IO uint32_t APB1HENR;     /* 0xEC */
    __IO uint32_t APB2ENR;      /* 0xF0 */
    __IO uint32_t APB4ENR;      /* 0xF4 */
} RCC_TypeDef;

#define RCC                     ((RCC_TypeDef *)RCC_BASE)

#define RCC_CR_HSION            (1UL << 0)
#define RCC_CR_HSIRDY           (1UL << 2)
#define RCC_CR_HSEON            (1UL << 16)
#define RCC_CR_HSERDY           (1UL << 17)
#define RCC_CR_PLL1ON           (1UL << 24)
#define RCC_CR_PLL1RDY          (1UL << 25)

#define RCC_CFGR_SW_Msk         (0x07UL << 0)
#define RCC_CFGR_SW_HSI         (0x00UL << 0)
#define RCC_CFGR_SW_PLL1        (0x03UL << 0)
#define RCC_CFGR_SWS_Msk        (0x07UL << 3)
#define RCC_CFGR_SWS_PLL1       (0x03UL << 3)

#define RCC_D1CFGR_HPRE_DIV2    (0x08UL << 0)
#define RCC_D1CFGR_D1PPRE_DIV2  (0x04UL << 4)
#define RCC_D1CFGR_D1CPRE_DIV1  (0x00UL << 8)

#define RCC_D2CFGR_D2PPRE1_DIV2 (0x04UL << 4)
#define RCC_D2CFGR_D2PPRE2_DIV2 (0x04UL << 8)

#define RCC_D3CFGR_D3PPRE_DIV2  (0x04UL << 4)

#define RCC_PLLCKSELR_PLLSRC_HSI    (0x00UL << 0)
#define RCC_PLLCKSELR_DIVM1_Pos     (4U)

#define RCC_PLLCFGR_PLL1RGE_8_16M   (0x03UL << 2)
#define RCC_PLLCFGR_DIVP1EN         (1UL << 16)
#define RCC_PLLCFGR_DIVQ1EN         (1UL << 17)
#define RCC_PLLCFGR_DIVR1EN         (1UL << 18)

#define RCC_RSR_RMVF            (1UL << 16)
#define RCC_RSR_PINRSTF         (1UL << 22)
#define RCC_RSR_PORRSTF         (1UL << 23)
#define RCC_RSR_SFTRSTF         (1UL << 24)
#define RCC_RSR_IWDG1RSTF       (1UL << 26)

#define RCC_AHB3ENR_DMA2DEN     (1UL << 4)
#define RCC_AHB3ENR_JPGDECEN    (1UL << 5)
#define RCC_AHB1ENR_DMA1EN      (1UL << 0)
#define RCC_AHB1ENR_DMA2EN      (1UL << 1)
#define RCC_AHB2ENR_DCMIEN      (1UL << 0)
#define RCC_AHB4ENR_GPIOAEN     (1UL << 0)
#define RCC_AHB4ENR_GPIOBEN     (1UL << 1)
#define RCC_AHB4ENR_GPIOCEN     (1UL << 2)
#define RCC_AHB4ENR_GPIODEN     (1UL << 3)
#define RCC_AHB4ENR_GPIOEEN     (1UL << 4)
#define RCC_APB1LENR_TIM2EN     (1UL << 0)
#define RCC_APB1LENR_TIM4EN     (1UL << 2)
#define RCC_APB1LENR_TIM12EN    (1UL << 6)
#define RCC_APB1LENR_SPI2EN     (1UL << 14)
#define RCC_APB1LENR_USART3EN   (1UL << 18)
#define RCC_APB1LENR_I2C1EN     (1UL << 21)
#define RCC_APB2ENR_TIM1EN      (1UL << 0)
#define RCC_APB2ENR_USART1EN    (1UL << 4)
#define RCC_APB4ENR_SYSCFGEN    (1UL << 1)

/* ----------------------------------------------------------------------------
 * SYSCFG Registers (0x58000400) — Rev V Overdrive VOS0 (480 MHz)
 * ---------------------------------------------------------------------------- */
typedef struct {
    uint32_t      RESERVED0[11]; /* 0x00 .. 0x28 */
    __IO uint32_t PWRCR;         /* 0x2C: Power Control Register (ODEN bit 0) */
} SYSCFG_TypeDef;

#define SYSCFG                  ((SYSCFG_TypeDef *)SYSCFG_BASE)
#define SYSCFG_PWRCR_ODEN       (1UL << 0)

/* ----------------------------------------------------------------------------
 * GPIO Registers (0x58020000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t MODER;    /* 0x00 */
    __IO uint32_t OTYPER;   /* 0x04 */
    __IO uint32_t OSPEEDR;  /* 0x08 */
    __IO uint32_t PUPDR;    /* 0x0C */
    __IO uint32_t IDR;      /* 0x10 */
    __IO uint32_t ODR;      /* 0x14 */
    __IO uint32_t BSRR;     /* 0x18 */
    __IO uint32_t LCKR;     /* 0x1C */
    __IO uint32_t AFRL;     /* 0x20 */
    __IO uint32_t AFRH;     /* 0x24 */
} GPIO_TypeDef;

#define GPIOA               ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB               ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC               ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOD               ((GPIO_TypeDef *)GPIOD_BASE)
#define GPIOE               ((GPIO_TypeDef *)GPIOE_BASE)

/* ----------------------------------------------------------------------------
 * USART Registers (STM32H743 / STM32F7 compatible, 0x40011000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR1;      /* 0x00: Control register 1          */
    __IO uint32_t CR2;      /* 0x04: Control register 2          */
    __IO uint32_t CR3;      /* 0x08: Control register 3          */
    __IO uint32_t BRR;      /* 0x0C: Baud rate register          */
    __IO uint32_t GTPR;     /* 0x10: Guard time & prescaler      */
    __IO uint32_t RTOR;     /* 0x14: Receiver timeout register   */
    __IO uint32_t RQR;      /* 0x18: Request register            */
    __IO uint32_t ISR;      /* 0x1C: Interrupt & status register */
    __IO uint32_t ICR;      /* 0x20: Interrupt flag clear reg    */
    __IO uint32_t RDR;      /* 0x24: Receive data register       */
    __IO uint32_t TDR;      /* 0x28: Transmit data register      */
    __IO uint32_t PRESC;    /* 0x2C: Prescaler register          */
} USART_TypeDef;

#define USART1              ((USART_TypeDef *)USART1_BASE)
#define USART3              ((USART_TypeDef *)USART3_BASE)

#define USART_CR1_UE        (1UL << 0)  /* USART Enable                */
#define USART_CR1_RE        (1UL << 2)  /* Receiver Enable             */
#define USART_CR1_TE        (1UL << 3)  /* Transmitter Enable          */

#define USART_CR3_DMAR      (1UL << 6)  /* DMA Enable Receiver         */
#define USART_CR3_DMAT      (1UL << 7)  /* DMA Enable Transmitter      */
#define USART_CR3_OVRDIS    (1UL << 12) /* Overrun Disable (safe circ RX DMA) */

#define USART_ISR_RXNE      (1UL << 5)  /* Read data register not empty */
#define USART_ISR_TC        (1UL << 6)  /* Transmission complete        */
#define USART_ISR_TXE       (1UL << 7)  /* Transmit data reg empty      */

/* ----------------------------------------------------------------------------
 * DMA1 & DMAMUX1 Registers (0x40020000 / 0x40020800)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR;       /* +0x00: Configuration register */
    __IO uint32_t NDTR;     /* +0x04: Number of data items   */
    __IO uint32_t PAR;      /* +0x08: Peripheral address     */
    __IO uint32_t M0AR;     /* +0x0C: Memory 0 address       */
    __IO uint32_t M1AR;     /* +0x10: Memory 1 address       */
    __IO uint32_t FCR;      /* +0x14: FIFO control           */
} DMA_Stream_TypeDef;

typedef struct {
    __IO uint32_t LISR;     /* 0x00 */
    __IO uint32_t HISR;     /* 0x04 */
    __IO uint32_t LIFCR;    /* 0x08 */
    __IO uint32_t HIFCR;    /* 0x0C */
    DMA_Stream_TypeDef STREAM[8]; /* 0x10 .. 0xCC */
} DMA_TypeDef;

typedef struct {
    __IO uint32_t CCR[16];  /* 0x00 .. 0x3C: Channel mux config */
} DMAMUX_TypeDef;

#define DMA1                    ((DMA_TypeDef *)DMA1_BASE)
#define DMA2                    ((DMA_TypeDef *)DMA2_BASE)
#define DMAMUX1                 ((DMAMUX_TypeDef *)DMAMUX1_BASE)

#define DMA_SxCR_EN             (1UL << 0)
#define DMA_SxCR_TCIE           (1UL << 4)
#define DMA_SxCR_DIR_P2M        (0UL << 6)
#define DMA_SxCR_DIR_M2P        (1UL << 6)
#define DMA_SxCR_CIRC           (1UL << 8)
#define DMA_SxCR_MINC           (1UL << 10)
#define DMA_SxCR_PSIZE_32       (2UL << 11)
#define DMA_SxCR_MSIZE_32       (2UL << 13)
#define DMA_SxCR_PL_HIGH        (2UL << 16)
#define DMA_SxCR_DBM            (1UL << 18)
#define DMA_SxCR_CT             (1UL << 19)
#define DMA_SxFCR_DMDIS         (1UL << 2)
#define DMA_SxFCR_FTH_FULL      (3UL << 0)

#define DMAMUX1_REQ_USART1_RX   (41UL)
#define DMAMUX1_REQ_USART1_TX   (42UL)
#define DMAMUX1_REQ_USART3_RX   (45UL)
#define DMAMUX1_REQ_USART3_TX   (46UL)
#define DMAMUX1_REQ_DCMI        (75UL)

/* NVIC Interrupt Control Registers */
#define NVIC_ISER               ((volatile uint32_t *)0xE000E100UL)
#define NVIC_ICER               ((volatile uint32_t *)0xE000E180UL)
#define NVIC_ICPR               ((volatile uint32_t *)0xE000E280UL)
#define NVIC_IRQ_DMA1_STREAM0   (11U)
#define NVIC_IRQ_DMA2_STREAM1   (57U)
#define NVIC_IRQ_DCMI           (78U)

/* ----------------------------------------------------------------------------
 * I2C1 Registers (STM32H743, 0x40005400) — SCCB Camera Control Bus
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR1;      /* 0x00 */
    __IO uint32_t CR2;      /* 0x04 */
    __IO uint32_t OAR1;     /* 0x08 */
    __IO uint32_t OAR2;     /* 0x0C */
    __IO uint32_t TIMINGR;  /* 0x10 */
    __IO uint32_t TIMEOUTR; /* 0x14 */
    __IO uint32_t ISR;      /* 0x18 */
    __IO uint32_t ICR;      /* 0x1C */
    __IO uint32_t PECR;     /* 0x20 */
    __IO uint32_t RXDR;     /* 0x24 */
    __IO uint32_t TXDR;     /* 0x28 */
} I2C_TypeDef;

#define I2C1                    ((I2C_TypeDef *)I2C1_BASE)
#define I2C_CR1_PE              (1UL << 0)
#define I2C_CR2_RD_WRN          (1UL << 10)
#define I2C_CR2_START           (1UL << 13)
#define I2C_CR2_STOP            (1UL << 14)
#define I2C_CR2_NBYTES_Pos      (16U)
#define I2C_CR2_AUTOEND         (1UL << 25)
#define I2C_ISR_TXIS            (1UL << 1)
#define I2C_ISR_RXNE            (1UL << 2)
#define I2C_ISR_NACKF           (1UL << 4)
#define I2C_ISR_STOPF           (1UL << 5)
#define I2C_ISR_TC              (1UL << 6)
#define I2C_ISR_BUSY            (1UL << 15)
#define I2C_ICR_NACKCF          (1UL << 4)
#define I2C_ICR_STOPCF          (1UL << 5)

/* ----------------------------------------------------------------------------
 * TIM1 Advanced Timer Registers (0x40010000) — 24 MHz Camera XCLK on PA8
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR1;      /* 0x00 */
    __IO uint32_t CR2;      /* 0x04 */
    __IO uint32_t SMCR;     /* 0x08 */
    __IO uint32_t DIER;     /* 0x0C */
    __IO uint32_t SR;       /* 0x10 */
    __IO uint32_t EGR;      /* 0x14 */
    __IO uint32_t CCMR1;    /* 0x18 */
    __IO uint32_t CCMR2;    /* 0x1C */
    __IO uint32_t CCER;     /* 0x20 */
    __IO uint32_t CNT;      /* 0x24 */
    __IO uint32_t PSC;      /* 0x28 */
    __IO uint32_t ARR;      /* 0x2C */
    __IO uint32_t RCR;      /* 0x30 */
    __IO uint32_t CCR1;     /* 0x34 */
    __IO uint32_t CCR2;     /* 0x38 */
    __IO uint32_t CCR3;     /* 0x3C */
    __IO uint32_t CCR4;     /* 0x40 */
    __IO uint32_t BDTR;     /* 0x44 */
} TIM_TypeDef;

#define TIM1                    ((TIM_TypeDef *)TIM1_BASE)
#define TIM2                    ((TIM_TypeDef *)TIM2_BASE)
#define TIM4                    ((TIM_TypeDef *)TIM4_BASE)
#define TIM12                   ((TIM_TypeDef *)TIM12_BASE)
#define TIM_CR1_CEN             (1UL << 0)
#define TIM_CR1_ARPE            (1UL << 7)
#define TIM_EGR_UG              (1UL << 0)
#define TIM_CCMR1_OC1PE         (1UL << 3)
#define TIM_CCMR1_OC1M_PWM1     (6UL << 4)
#define TIM_CCMR1_OC2PE         (1UL << 11)
#define TIM_CCMR1_OC2M_PWM1     (6UL << 12)
#define TIM_CCMR2_OC3PE         (1UL << 3)
#define TIM_CCMR2_OC3M_PWM1     (6UL << 4)
#define TIM_CCMR2_OC4PE         (1UL << 11)
#define TIM_CCMR2_OC4M_PWM1     (6UL << 12)
#define TIM_CCER_CC1E           (1UL << 0)
#define TIM_CCER_CC2E           (1UL << 4)
#define TIM_CCER_CC3E           (1UL << 8)
#define TIM_CCER_CC4E           (1UL << 12)
#define TIM_BDTR_MOE            (1UL << 15)

/* ----------------------------------------------------------------------------
 * Independent Watchdog 1 (IWDG1 @ 0x58004800, 32 kHz LSI)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t KR;       /* 0x00: Key Register */
    __IO uint32_t PR;       /* 0x04: Prescaler Register */
    __IO uint32_t RLR;      /* 0x08: Reload Register */
    __IO uint32_t SR;       /* 0x0C: Status Register */
    __IO uint32_t WINR;     /* 0x10: Window Register */
} IWDG_TypeDef;

#define IWDG1                   ((IWDG_TypeDef *)IWDG1_BASE)
#define IWDG_KEY_ENABLE         (0x0000CCCCUL)
#define IWDG_KEY_RELOAD         (0x0000AAAAUL)
#define IWDG_KEY_UNLOCK         (0x00005555UL)
#define IWDG_SR_PVU             (1UL << 0)
#define IWDG_SR_RVU             (1UL << 1)

/* ----------------------------------------------------------------------------
 * DCMI Digital Camera Interface Registers (0x48020000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR;       /* 0x00: Control */
    __IO uint32_t SR;       /* 0x04: Status */
    __IO uint32_t RIS;      /* 0x08: Raw Interrupt Status */
    __IO uint32_t IER;      /* 0x0C: Interrupt Enable */
    __IO uint32_t MIS;      /* 0x10: Masked Interrupt Status */
    __IO uint32_t ICR;      /* 0x14: Interrupt Clear */
    __IO uint32_t ESCR;     /* 0x18: Embedded Sync Code */
    __IO uint32_t ESUR;     /* 0x1C: Embedded Sync Unmask */
    __IO uint32_t CWSTRT;   /* 0x20: Crop Window Start */
    __IO uint32_t CWSIZE;   /* 0x24: Crop Window Size */
    __IO uint32_t DR;       /* 0x28: Data Register (32-bit FIFO) */
} DCMI_TypeDef;

#define DCMI                    ((DCMI_TypeDef *)DCMI_BASE)
#define DCMI_CR_CAPTURE         (1UL << 0)
#define DCMI_CR_CM_SNAPSHOT     (1UL << 1)
#define DCMI_CR_CROP            (1UL << 2)
#define DCMI_CR_PCKPOL          (1UL << 5)
#define DCMI_CR_HSPOL           (1UL << 6)
#define DCMI_CR_VSPOL           (1UL << 7)
#define DCMI_CR_ENABLE          (1UL << 14)
#define DCMI_CR_BSM_1_OF_2      (1UL << 16) /* Capture every other byte (YUV422 -> Y8!) */
#define DCMI_CR_OEBS_ODD        (1UL << 18) /* Select odd byte when BSM=1_OF_2 */
#define DCMI_IER_FRAME_IE       (1UL << 0)
#define DCMI_IER_OVR_IE         (1UL << 1)
#define DCMI_IER_VSYNC_IE       (1UL << 3)
#define DCMI_MIS_FRAME_MIS      (1UL << 0)
#define DCMI_MIS_OVR_MIS        (1UL << 1)
#define DCMI_ICR_ALL            (0x1FUL)

/* ----------------------------------------------------------------------------
 * DMA2D Chrom-ART Hardware 2D Accelerator (0x52001000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR;       /* 0x00: Control */
    __IO uint32_t ISR;      /* 0x04: Interrupt Status */
    __IO uint32_t IFCR;     /* 0x08: Interrupt Flag Clear */
    __IO uint32_t FGMAR;    /* 0x0C: Foreground Memory Address */
    __IO uint32_t FGOR;     /* 0x10: Foreground Offset */
    __IO uint32_t BGMAR;    /* 0x14: Background Memory Address */
    __IO uint32_t BGOR;     /* 0x18: Background Offset */
    __IO uint32_t FGPFCCR;  /* 0x1C: Foreground PFC Control */
    __IO uint32_t FGCOLR;   /* 0x20: Foreground Color */
    __IO uint32_t BGPFCCR;  /* 0x24: Background PFC Control */
    __IO uint32_t BGCOLR;   /* 0x28: Background Color */
    __IO uint32_t FGCMAR;   /* 0x2C: Foreground CLUT Memory Address */
    __IO uint32_t BGCMAR;   /* 0x30: Background CLUT Memory Address */
    __IO uint32_t OPFCCR;   /* 0x34: Output PFC Control */
    __IO uint32_t OCOLR;    /* 0x38: Output Color */
    __IO uint32_t OMAR;     /* 0x3C: Output Memory Address */
    __IO uint32_t OOR;      /* 0x40: Output Offset */
    __IO uint32_t NLR;      /* 0x44: Number of Lines (PL[29:16] | NL[15:0]) */
} DMA2D_TypeDef;

#define DMA2D                   ((DMA2D_TypeDef *)DMA2D_BASE)
#define DMA2D_CR_START          (1UL << 0)
#define DMA2D_CR_MODE_M2M       (0UL << 16)
#define DMA2D_CR_MODE_R2M       (3UL << 16)
#define DMA2D_ISR_TCIF          (1UL << 1)
#define DMA2D_IFCR_CTCIF        (1UL << 1)
#define DMA2D_PFCCR_RGB565      (2UL)

/* ----------------------------------------------------------------------------
 * STM32H743 Hardware JPEG Codec (0x52003000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CONFR0;   /* 0x00: Codec Control (START bit 0) */
    __IO uint32_t CONFR1;   /* 0x04: Codec Config 1 (DE/NF/COLORSPACE/NS/HDR/YSIZE) */
    __IO uint32_t CONFR2;   /* 0x08: Codec Config 2 (NMCU) */
    __IO uint32_t CONFR3;   /* 0x0C: Codec Config 3 (XSIZE) */
    __IO uint32_t CONFRN[4];/* 0x10..0x1C */
    uint32_t      RESERVED0[4];
    __IO uint32_t CR;       /* 0x30: Control Register (JCEN bit 0) */
    __IO uint32_t SR;       /* 0x34: Status Register */
    __IO uint32_t CFR;      /* 0x38: Clear Flag Register */
    uint32_t      RESERVED1;
    __IO uint32_t DIR;      /* 0x40: Data Input FIFO */
    __IO uint32_t DOR;      /* 0x44: Data Output FIFO */
} JPEG_TypeDef;

#define JPEG                    ((JPEG_TypeDef *)JPEG_BASE)
#define JPEG_CONFR0_START       (1UL << 0)
#define JPEG_CR_JCEN            (1UL << 0)
#define JPEG_CR_IFF             (1UL << 13)
#define JPEG_CR_OFF             (1UL << 14)
#define JPEG_SR_COF             (1UL << 7)
#define JPEG_SR_EOCF            (1UL << 5)

/* ----------------------------------------------------------------------------
 * STM32H743 SPIv2 Registers (SPI2 @ 0x40003800 — OpenMV4 H7 R2 1.8" LCD Shield)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t CR1;          /* 0x00: Control Register 1 */
    __IO uint32_t CR2;          /* 0x04: Control Register 2 (TSIZE) */
    __IO uint32_t CFG1;         /* 0x08: Configuration Register 1 (MBR, FTHLV, DSIZE) */
    __IO uint32_t CFG2;         /* 0x0C: Configuration Register 2 (AFCNTR, SSM, MASTER, COMM) */
    __IO uint32_t IER;          /* 0x10: Interrupt Enable Register */
    __IO uint32_t SR;           /* 0x14: Status Register */
    __IO uint32_t IFCR;         /* 0x18: Interrupt/Status Flags Clear Register */
    uint32_t      RESERVED0;    /* 0x1C */
    __IO uint32_t TXDR;         /* 0x20: Transmit Data Register (access 8/16/32-bit!) */
    uint32_t      RESERVED1[3]; /* 0x24..0x2C */
    __IO uint32_t RXDR;         /* 0x30: Receive Data Register */
} SPI_TypeDef;

#define SPI2                    ((SPI_TypeDef *)SPI2_BASE)
#define SPI_CR1_SPE             (1UL << 0)
#define SPI_CR1_CSTART          (1UL << 9)
#define SPI_CR1_CSUSP           (1UL << 10)
#define SPI_CR1_SSI             (1UL << 12)
#define SPI_CFG1_DSIZE_8BIT     (7UL << 0)
#define SPI_CFG1_DSIZE_16BIT    (15UL << 0)
#define SPI_CFG1_MBR_DIV8       (2UL << 28) /* 240 MHz PLL1_Q / 8  = 30.0 MHz */
#define SPI_CFG1_MBR_DIV16      (3UL << 28) /* 240 MHz PLL1_Q / 16 = 15.0 MHz */
#define SPI_CFG1_MBR_DIV32      (4UL << 28) /* 240 MHz PLL1_Q / 32 =  7.5 MHz */
#define SPI_CFG2_COMM_FULLDUP   (0UL << 17)
#define SPI_CFG2_COMM_SIMPLEXTX (1UL << 17)
#define SPI_CFG2_MASTER         (1UL << 22)
#define SPI_CFG2_CPHA           (1UL << 24)
#define SPI_CFG2_CPOL           (1UL << 25)
#define SPI_CFG2_SSM            (1UL << 26)
#define SPI_CFG2_AFCNTR         (1UL << 31)
#define SPI_SR_RXP              (1UL << 0)
#define SPI_SR_TXP              (1UL << 1)
#define SPI_SR_EOT              (1UL << 3)
#define SPI_SR_TXTF             (1UL << 4)
#define SPI_SR_TXC              (1UL << 12)
#define SPI_IFCR_EOTC           (1UL << 3)
#define SPI_IFCR_TXTFC          (1UL << 4)
#define SPI_IFCR_ALL            (0x0FF8UL)

/* ----------------------------------------------------------------------------
 * ARMv7-M Core SysTick Registers (0xE000E010)
 * ---------------------------------------------------------------------------- */
#define SYSTICK_BASE        (0xE000E010UL)

typedef struct {
    __IO uint32_t CTRL;     /* 0x00: Control and Status Register */
    __IO uint32_t LOAD;     /* 0x04: Reload Value Register       */
    __IO uint32_t VAL;      /* 0x08: Current Value Register      */
    __IO uint32_t CALIB;    /* 0x0C: Calibration Register        */
} SysTick_TypeDef;

#define SYSTICK             ((SysTick_TypeDef *)SYSTICK_BASE)

#define SYSTICK_CTRL_ENABLE     (1UL << 0)
#define SYSTICK_CTRL_TICKINT    (1UL << 1)
#define SYSTICK_CTRL_CLKSOURCE  (1UL << 2)
#define SYSTICK_CTRL_COUNTFLAG  (1UL << 16)

#endif /* MINORCV_STM32H743_REGS_H */
