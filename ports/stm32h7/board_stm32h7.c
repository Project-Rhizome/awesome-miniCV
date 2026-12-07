#if !defined(TARGET_STM32H7_HW)
#error "board_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "board.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

/* UART DMA staging buffer placed in D2 SRAM (DMA1/DMA2 accessible) */
MEM_SECTION_D2_DMA static uint8_t s_uart_dma_staging[256];

/*
 * Crystal-independent real hardware clock tree using internal 64 MHz HSI:
 *   HSI = 64 MHz
 *   DIVM1 = 4  -> ref1_ck = 16 MHz (8..16 MHz range)
 *   DIVN1 = 50 -> vco1_ck = 800 MHz
 *   DIVP1 = 2  -> SYSCLK  = 400 MHz (VOS1 safe on all Rev Y & Rev V STM32H743)
 *   HPRE  = /2 -> AHB     = 200 MHz (FLASH WS = 4, WRHIGHFREQ = 2)
 *   APB1/2/3/4 = /2 -> PCLK = 100 MHz
 */
#define HW_SYSCLK_HZ        (400000000UL)
#define HW_APB2_CLK_HZ      (100000000UL)
#define HW_USART1_BAUD      (115200UL)

void board_early_init(void) {
    /* 1. Power supply config: LDO enable, Voltage Scale 1 (VOS1) */
    PWR->CR3 = (PWR->CR3 & ~PWR_CR3_SCUEN) | PWR_CR3_LDOEN;
    while ((PWR->CSR1 & PWR_CSR1_ACTVOSRDY) == 0U) {
    }

    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS_SCALE1;
    while ((PWR->D3CR & PWR_D3CR_VOSRDY) == 0U) {
    }

    /* 2. Ensure 64 MHz HSI is ON and ready */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }

    /* 3. Disable PLL1 before reprogramming */
    RCC->CR &= ~RCC_CR_PLL1ON;
    while ((RCC->CR & RCC_CR_PLL1RDY) != 0U) {
    }

    /* 4. Configure PLL1: HSI / 4 * 50 / 2 = 400 MHz */
    RCC->PLLCKSELR = RCC_PLLCKSELR_PLLSRC_HSI | (4UL << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLLCFGR   = RCC_PLLCFGR_PLL1RGE_8_16M
                   | RCC_PLLCFGR_DIVP1EN
                   | RCC_PLLCFGR_DIVQ1EN
                   | RCC_PLLCFGR_DIVR1EN;

    /* DIVN1=50 (reg=49), DIVP1=2 (reg=1), DIVQ1=4 (reg=3), DIVR1=2 (reg=1) */
    RCC->PLL1DIVR = ((50UL - 1UL) << 0)
                  | ((2UL  - 1UL) << 9)
                  | ((4UL  - 1UL) << 16)
                  | ((2UL  - 1UL) << 24);

    /* 5. Enable PLL1 and wait for lock */
    RCC->CR |= RCC_CR_PLL1ON;
    while ((RCC->CR & RCC_CR_PLL1RDY) == 0U) {
    }

    /* 6. Set Flash wait states (4 WS, WRHIGHFREQ=2) for 200 MHz AXI/Flash @ VOS1 */
    FLASH->ACR = (4UL << FLASH_ACR_LATENCY_Pos) | (2UL << FLASH_ACR_WRHIGHFREQ_Pos);
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != 4UL) {
    }

    /* 7. Configure bus prescalers: D1CPRE=/1, HPRE=/2 (200MHz), APB1..4=/2 (100MHz) */
    RCC->D1CFGR = RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_D1PPRE_DIV2 | RCC_D1CFGR_HPRE_DIV2;
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

    /* 8. Switch SYSCLK source to PLL1 and wait for confirmation */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL1;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL1) {
    }
}

void board_init(void) {
    s_uart_dma_staging[0] = 0U;

    /* Enable GPIOA and USART1 peripheral clocks */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    /* Configure PA9 (USART1_TX) and PA10 (USART1_RX) to Alternate Function 7 */
    GPIOA->MODER   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->MODER   |=  ((2UL << (9U * 2U)) | (2UL << (10U * 2U)));

    GPIOA->OSPEEDR |=  ((3UL << (9U * 2U)) | (3UL << (10U * 2U))); /* Very high speed */

    GPIOA->PUPDR   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR   |=  ((1UL << (9U * 2U)) | (1UL << (10U * 2U))); /* Pull-up */

    GPIOA->AFRH    &= ~((0xFUL << ((9U - 8U) * 4U)) | (0xFUL << ((10U - 8U) * 4U)));
    GPIOA->AFRH    |=  ((7UL   << ((9U - 8U) * 4U)) | (7UL   << ((10U - 8U) * 4U)));

    /* Configure USART1: 115200 8N1 */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (HW_APB2_CLK_HZ + (HW_USART1_BAUD / 2U)) / HW_USART1_BAUD;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void board_uart_putc(char c) {
    while ((USART1->ISR & USART_ISR_TXE) == 0U) {
        /* Wait for transmit data register empty */
    }
    USART1->TDR = (uint32_t)(uint8_t)c;
}

int board_uart_getc(void) {
    while ((USART1->ISR & USART_ISR_RXNE) == 0U) {
        /* Wait for received byte */
    }
    return (int)(USART1->RDR & 0xFFU);
}

void board_uart_write(const char *buf, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (buf[i] == '\n') {
            board_uart_putc('\r');
        }
        board_uart_putc(buf[i]);
    }
}

void board_uart_write_raw(const uint8_t *buf, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        board_uart_putc((char)buf[i]);
    }
}

const char *board_target_name(void) {
    return "TARGET_STM32H7_HW (STM32H743 Silicon)";
}

uint32_t board_sysclk_hz(void) {
    return HW_SYSCLK_HZ;
}

static volatile uint32_t s_tick_ms = 0U;
static volatile board_systick_cb_t s_systick_cb = NULL;

void board_systick_init(void) {
    uint32_t reload = (HW_SYSCLK_HZ / 1000UL) - 1UL;
    SYSTICK->CTRL = 0U;
    SYSTICK->LOAD = reload & 0x00FFFFFFUL;
    SYSTICK->VAL  = 0U;
    SYSTICK->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;
}

uint32_t board_millis(void) {
    return s_tick_ms;
}

void board_set_systick_callback(board_systick_cb_t cb) {
    s_systick_cb = cb;
}

void SysTick_Handler(void) {
    uint32_t now = ++s_tick_ms;
    board_systick_cb_t cb = s_systick_cb;
    if (cb != NULL) {
        cb(now);
    }
}
