#if !defined(TARGET_RENODE)
#error "board_renode.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "board.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

/* Example UART staging buffer explicitly placed in D2 SRAM DMA pool */
MEM_SECTION_D2_DMA static uint8_t s_uart_dma_staging[256];

/* Renode stm32h7.repl default peripheral clock for USART1 is 200 MHz */
#define RENODE_SYSCLK_HZ        (480000000UL)
#define RENODE_USART1_CLK_HZ    (200000000UL)
#define RENODE_USART1_BAUD      (115200UL)

void board_early_init(void) {
    /*
     * TARGET_RENODE Clock Isolation:
     * Renode's STM32H7 RCC peripheral does not model analog HSE/PLL1 lock
     * transients identically to silicon; polling HSERDY/PLL1RDY/SWS bits can
     * stall indefinitely in simulation.
     *
     * Therefore we intentionally skip PLL configuration under TARGET_RENODE
     * and only ungate peripheral clocks required by GPIOA and USART1.
     */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    /* Read-back barrier to guarantee clock gate write completes */
    (void)RCC->APB2ENR;
}

void board_init(void) {
    /* Touch staging buffer to keep D2 DMA section layout exercised */
    s_uart_dma_staging[0] = 0U;

    /* Ensure USART1 peripheral clock is enabled */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    /* Disable USART1 before reconfiguration */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;

    /* 115200 8N1 */
    USART1->BRR = RENODE_USART1_CLK_HZ / RENODE_USART1_BAUD;

    /* Enable TX, RX, and USART1 */
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void board_uart_putc(char c) {
    while ((USART1->ISR & USART_ISR_TXE) == 0U) {
        /* Wait for transmit data register empty */
    }
    USART1->TDR = (uint32_t)(uint8_t)c;
}

int board_uart_try_getc(void) {
    if ((USART1->ISR & USART_ISR_RXNE) != 0U) {
        return (int)(USART1->RDR & 0xFFU);
    }
    return -1;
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
    return "TARGET_RENODE (STM32H743 Simulation)";
}

uint32_t board_sysclk_hz(void) {
    return RENODE_SYSCLK_HZ;
}

static volatile uint32_t s_tick_ms = 0U;
static volatile board_systick_cb_t s_systick_cb = NULL;

void board_systick_init(void) {
    uint32_t reload = (RENODE_SYSCLK_HZ / 1000UL) - 1UL;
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

void board_enter_dfu(void) {
    /* No-op in Renode simulation */
}

void SysTick_Handler(void) {
    uint32_t now = ++s_tick_ms;
    board_systick_cb_t cb = s_systick_cb;
    if (cb != NULL) {
        cb(now);
    }
}
