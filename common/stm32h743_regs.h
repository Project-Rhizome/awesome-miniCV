#ifndef MINORCV_STM32H743_REGS_H
#define MINORCV_STM32H743_REGS_H

#include <stdint.h>

/* ============================================================================
 * Minimal Self-Contained STM32H743 Register Definitions (ST RM0433)
 * ============================================================================ */

#define __IO volatile

/* Peripheral Base Addresses */
#define PERIPH_BASE         (0x40000000UL)
#define APB2PERIPH_BASE     (0x40010000UL)
#define AHB1PERIPH_BASE     (0x40020000UL)
#define AHB2PERIPH_BASE     (0x48020000UL)
#define AHB3PERIPH_BASE     (0x52000000UL)
#define AHB4PERIPH_BASE     (0x58020000UL)

#define USART1_BASE         (APB2PERIPH_BASE + 0x1000UL) /* 0x40011000 */
#define FLASH_R_BASE        (AHB3PERIPH_BASE + 0x2000UL) /* 0x52002000 */
#define GPIOA_BASE          (AHB4PERIPH_BASE + 0x0000UL) /* 0x58020000 */
#define RCC_BASE            (AHB4PERIPH_BASE + 0x4400UL) /* 0x58024400 */
#define PWR_BASE            (AHB4PERIPH_BASE + 0x4800UL) /* 0x58024800 */

/* ----------------------------------------------------------------------------
 * FLASH Interface Registers (0x52002000)
 * ---------------------------------------------------------------------------- */
typedef struct {
    __IO uint32_t ACR;      /* 0x00: Access Control Register */
} FLASH_TypeDef;

#define FLASH               ((FLASH_TypeDef *)FLASH_R_BASE)
#define FLASH_ACR_LATENCY_Pos       (0U)
#define FLASH_ACR_LATENCY_Msk       (0x0FUL << FLASH_ACR_LATENCY_Pos)
#define FLASH_ACR_WRHIGHFREQ_Pos    (4U)
#define FLASH_ACR_WRHIGHFREQ_Msk    (0x03UL << FLASH_ACR_WRHIGHFREQ_Pos)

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
    uint32_t      RESERVED2[38];/* 0x48 .. 0xDC */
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

#define RCC_AHB4ENR_GPIOAEN     (1UL << 0)
#define RCC_APB2ENR_USART1EN    (1UL << 4)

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

#define USART_CR1_UE        (1UL << 0)  /* USART Enable                */
#define USART_CR1_RE        (1UL << 2)  /* Receiver Enable             */
#define USART_CR1_TE        (1UL << 3)  /* Transmitter Enable          */

#define USART_ISR_RXNE      (1UL << 5)  /* Read data register not empty */
#define USART_ISR_TC        (1UL << 6)  /* Transmission complete        */
#define USART_ISR_TXE       (1UL << 7)  /* Transmit data reg empty      */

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
