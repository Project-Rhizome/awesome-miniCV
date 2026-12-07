#if !defined(TARGET_STM32H7_HW)
#error "board_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "board.h"
#include "cortex_m7_cache.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

#include <string.h>

/* ============================================================================
 * STM32H743 Silicon Board Layer:
 *   - Rev V 480 MHz VOS0 Overdrive (fallback 400 MHz VOS1 via macro)
 *   - Cortex-M7 MPU (.d2_dma Non-Cacheable, AXI_SRAM Write-Back) + I/D-Cache
 *   - Non-blocking USART1 TX/RX via DMA1 Stream0/Stream1 + D2 SRAM Ring Buffers
 * ============================================================================ */

#ifndef STM32H7_ENABLE_VOS0_480MHZ
#define STM32H7_ENABLE_VOS0_480MHZ  (1)
#endif

#if STM32H7_ENABLE_VOS0_480MHZ
/* Rev V 480 MHz: HSI 64 MHz / 4 * 60 / 2 = 480 MHz, AHB = 240 MHz, APB = 120 MHz */
#define HW_PLL1_N           (60UL)
#define HW_SYSCLK_HZ        (480000000UL)
#define HW_APB2_CLK_HZ      (120000000UL)
#else
/* Rev Y safe 400 MHz: HSI 64 MHz / 4 * 50 / 2 = 400 MHz, AHB = 200 MHz, APB = 100 MHz */
#define HW_PLL1_N           (50UL)
#define HW_SYSCLK_HZ        (400000000UL)
#define HW_APB2_CLK_HZ      (100000000UL)
#endif

#ifndef HW_USART1_BAUD
#define HW_USART1_BAUD      (921600UL)
#endif

#define UART_TX_RING_SIZE   (2048U)
#define UART_RX_RING_SIZE   (512U)

/* Non-Cacheable D2 SRAM (.d2_dma) ring buffers — zero cache maintenance needed */
MEM_SECTION_D2_DMA static uint8_t s_uart_tx_ring[UART_TX_RING_SIZE];
MEM_SECTION_D2_DMA static uint8_t s_uart_rx_ring[UART_RX_RING_SIZE];

static volatile uint16_t s_tx_head      = 0U;
static volatile uint16_t s_tx_tail      = 0U;
static volatile uint16_t s_tx_dma_len   = 0U;
static volatile uint8_t  s_tx_dma_busy  = 0U;
static uint16_t          s_rx_tail      = 0U;

static inline uint32_t uart_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i\n" : "=r"(primask) :: "memory");
    return primask;
}

static inline void uart_irq_unlock(uint32_t primask) {
    __asm__ volatile("msr primask, %0\n" :: "r"(primask) : "memory");
}

static void uart_dma_kick_tx_locked(void) {
    if (s_tx_dma_busy || s_tx_head == s_tx_tail) {
        return;
    }

    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    uint16_t chunk = (head > tail) ? (uint16_t)(head - tail)
                                   : (uint16_t)(UART_TX_RING_SIZE - tail);

    s_tx_dma_len  = chunk;
    s_tx_dma_busy = 1U;

    DMA_Stream_TypeDef *st = &DMA1->STREAM[0];
    st->CR &= ~DMA_SxCR_EN;
    while ((st->CR & DMA_SxCR_EN) != 0U) {
    }

    /* Clear all Stream0 interrupt flags */
    DMA1->LIFCR = 0x3DUL;

    st->PAR  = (uint32_t)(uintptr_t)&USART1->TDR;
    st->M0AR = (uint32_t)(uintptr_t)&s_uart_tx_ring[tail];
    st->NDTR = (uint32_t)chunk;
    st->CR   = DMA_SxCR_DIR_M2P | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_EN;
}

void DMA1_Stream0_IRQHandler(void) {
    /* Clear Stream0 transfer-complete / error flags */
    DMA1->LIFCR = 0x3DUL;

    s_tx_tail     = (uint16_t)((s_tx_tail + s_tx_dma_len) % UART_TX_RING_SIZE);
    s_tx_dma_len  = 0U;
    s_tx_dma_busy = 0U;

    uart_dma_kick_tx_locked();
}

void board_early_init(void) {
    /* 1. Configure MPU domain cacheability (.d2_dma Non-Cacheable, AXI Write-Back)
     *    and enable Cortex-M7 L1 I-Cache & D-Cache */
    mpu_configure_stm32h7_domains();
    scb_enable_icache();
    scb_enable_dcache();

    /* 2. Power supply config: LDO enable + Voltage Scale 1 (VOS1) */
    PWR->CR3 = (PWR->CR3 & ~PWR_CR3_SCUEN) | PWR_CR3_LDOEN;
    while ((PWR->CSR1 & PWR_CSR1_ACTVOSRDY) == 0U) {
    }

    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS_SCALE1;
    while ((PWR->D3CR & PWR_D3CR_VOSRDY) == 0U) {
    }

#if STM32H7_ENABLE_VOS0_480MHZ
    /* Rev V Overdrive VOS0 (480 MHz): enable SYSCFG clock and ODEN */
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN;
    while ((PWR->D3CR & PWR_D3CR_VOSRDY) == 0U) {
    }
#endif

    /* 3. Ensure 64 MHz HSI is ON and ready */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }

    /* 4. Disable PLL1 before reprogramming */
    RCC->CR &= ~RCC_CR_PLL1ON;
    while ((RCC->CR & RCC_CR_PLL1RDY) != 0U) {
    }

    /* 5. Configure PLL1: HSI / 4 * HW_PLL1_N / 2 = 480 MHz (or 400 MHz) */
    RCC->PLLCKSELR = RCC_PLLCKSELR_PLLSRC_HSI | (4UL << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLLCFGR   = RCC_PLLCFGR_PLL1RGE_8_16M
                   | RCC_PLLCFGR_DIVP1EN
                   | RCC_PLLCFGR_DIVQ1EN
                   | RCC_PLLCFGR_DIVR1EN;

    RCC->PLL1DIVR = ((HW_PLL1_N - 1UL) << 0)
                  | ((2UL       - 1UL) << 9)
                  | ((4UL       - 1UL) << 16)
                  | ((2UL       - 1UL) << 24);

    RCC->CR |= RCC_CR_PLL1ON;
    while ((RCC->CR & RCC_CR_PLL1RDY) == 0U) {
    }

    /* 6. Set Flash wait states (4 WS, WRHIGHFREQ=2) for 240 MHz AXI @ VOS0 */
    FLASH->ACR = (4UL << FLASH_ACR_LATENCY_Pos) | (2UL << FLASH_ACR_WRHIGHFREQ_Pos);
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != 4UL) {
    }

    /* 7. Bus prescalers: D1CPRE=/1, HPRE=/2 (240 MHz), APB1..4=/2 (120 MHz) */
    RCC->D1CFGR = RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_D1PPRE_DIV2 | RCC_D1CFGR_HPRE_DIV2;
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

    /* 8. Switch SYSCLK source to PLL1 */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL1;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL1) {
    }
}

void board_init(void) {
    s_tx_head = s_tx_tail = s_tx_dma_len = 0U;
    s_tx_dma_busy = 0U;
    s_rx_tail = 0U;

    /* Enable GPIOA, DMA1, and USART1 clocks */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    /* Configure PA9 (USART1_TX) and PA10 (USART1_RX) to AF7 */
    GPIOA->MODER   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->MODER   |=  ((2UL << (9U * 2U)) | (2UL << (10U * 2U)));
    GPIOA->OSPEEDR |=  ((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR   |=  ((1UL << (9U * 2U)) | (1UL << (10U * 2U)));
    GPIOA->AFRH    &= ~((0xFUL << ((9U - 8U) * 4U)) | (0xFUL << ((10U - 8U) * 4U)));
    GPIOA->AFRH    |=  ((7UL   << ((9U - 8U) * 4U)) | (7UL   << ((10U - 8U) * 4U)));

    /* Route DMAMUX1 Channel 0 -> USART1_TX, Channel 1 -> USART1_RX */
    DMAMUX1->CCR[0] = DMAMUX1_REQ_USART1_TX;
    DMAMUX1->CCR[1] = DMAMUX1_REQ_USART1_RX;

    /* Start circular RX DMA on DMA1 Stream1 into D2 Non-Cacheable ring buffer */
    DMA_Stream_TypeDef *rx_st = &DMA1->STREAM[1];
    rx_st->CR &= ~DMA_SxCR_EN;
    while ((rx_st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA1->LIFCR = (0x3DUL << 6);
    rx_st->PAR  = (uint32_t)(uintptr_t)&USART1->RDR;
    rx_st->M0AR = (uint32_t)(uintptr_t)s_uart_rx_ring;
    rx_st->NDTR = UART_RX_RING_SIZE;
    rx_st->CR   = DMA_SxCR_DIR_P2M | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_EN;

    /* Enable DMA1 Stream0 IRQ in NVIC for non-blocking TX chaining */
    NVIC_ISER[NVIC_IRQ_DMA1_STREAM0 >> 5] = (1UL << (NVIC_IRQ_DMA1_STREAM0 & 31U));

    /* Configure USART1 with DMA TX + RX enabled */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = USART_CR3_DMAT | USART_CR3_DMAR;
    USART1->BRR = (HW_APB2_CLK_HZ + (HW_USART1_BAUD / 2U)) / HW_USART1_BAUD;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void board_uart_putc(char c) {
    uint8_t byte = (uint8_t)c;
    board_uart_write_raw(&byte, 1U);
}

int board_uart_getc(void) {
    /* Poll circular DMA1 Stream1 RX ring head without blocking TX */
    for (;;) {
        uint16_t rx_head = (uint16_t)((UART_RX_RING_SIZE - (uint16_t)DMA1->STREAM[1].NDTR) % UART_RX_RING_SIZE);
        if (rx_head != s_rx_tail) {
            int ch = (int)s_uart_rx_ring[s_rx_tail];
            s_rx_tail = (uint16_t)((s_rx_tail + 1U) % UART_RX_RING_SIZE);
            return ch;
        }
        __asm__ volatile("wfi");
    }
}

void board_uart_write_raw(const uint8_t *buf, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        for (;;) {
            uint32_t key = uart_irq_lock();
            uint16_t next_head = (uint16_t)((s_tx_head + 1U) % UART_TX_RING_SIZE);
            if (next_head != s_tx_tail) {
                s_uart_tx_ring[s_tx_head] = buf[i];
                s_tx_head = next_head;
                uart_dma_kick_tx_locked();
                uart_irq_unlock(key);
                break;
            }
            uart_irq_unlock(key);
            /* Ring temporarily full: sleep until DMA1_Stream0_IRQ frees space */
            __asm__ volatile("wfi");
        }
    }
}

void board_uart_write(const char *buf, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        if (buf[i] == '\n') {
            board_uart_putc('\r');
        }
        board_uart_putc(buf[i]);
    }
}

const char *board_target_name(void) {
#if STM32H7_ENABLE_VOS0_480MHZ
    return "TARGET_STM32H7_HW (STM32H743 RevV 480MHz VOS0 + Cache + DMA UART)";
#else
    return "TARGET_STM32H7_HW (STM32H743 400MHz VOS1 + Cache + DMA UART)";
#endif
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
