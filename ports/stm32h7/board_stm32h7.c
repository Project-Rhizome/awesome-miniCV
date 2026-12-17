#if !defined(TARGET_STM32H7_HW)
#error "board_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "board.h"
#include "cortex_m7_cache.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"
#include "usb_cdc.h"

#include <string.h>

/* ============================================================================
 * STM32H743 Silicon Board Layer (OpenMV4 H7 R2 & Generic STM32H743):
 *   - Rev V 480 MHz VOS0 Overdrive (fallback 400 MHz VOS1 via macro)
 *   - Cortex-M7 MPU (.d2_dma Non-Cacheable, AXI_SRAM Write-Back) + I/D-Cache
 *   - BOARD_OPENMV_H7_R2=1 (default):
 *       * Console/Telemetry UART: USART3 on P4 (PB10 TX) / P5 (PB11 RX) AF7
 *         (100% conflict-free with LCD Shield SPI2, Light Shield P6, and
 *          MT9M114 RESET on PA10!)
 *       * Onboard RGB LEDs: PC0 (Red), PC1 (Green), PC2 (Blue), active-low
 *   - BOARD_OPENMV_H7_R2=0 (e.g. WeAct MiniSTM32H743):
 *       * Console/Telemetry UART: USART1 on PA9 (TX) / PA10 (RX) AF7
 *   - Non-blocking TX/RX via DMA1 Stream0/Stream1 + D2 SRAM Ring Buffers
 * ============================================================================ */

#ifndef STM32H7_ENABLE_VOS0_480MHZ
#define STM32H7_ENABLE_VOS0_480MHZ  (1)
#endif

#ifndef BOARD_OPENMV_H7_R2
#define BOARD_OPENMV_H7_R2          (1)
#endif

#if STM32H7_ENABLE_VOS0_480MHZ
/* Rev V 480 MHz: HSI 64 MHz / 4 * 60 / 2 = 480 MHz, AHB = 240 MHz, APB1/2 = 120 MHz */
#define HW_PLL1_N           (60UL)
#define HW_SYSCLK_HZ        (480000000UL)
#define HW_APB_UART_CLK_HZ  (120000000UL)
#else
/* Rev Y safe 400 MHz: HSI 64 MHz / 4 * 50 / 2 = 400 MHz, AHB = 200 MHz, APB1/2 = 100 MHz */
#define HW_PLL1_N           (50UL)
#define HW_SYSCLK_HZ        (400000000UL)
#define HW_APB_UART_CLK_HZ  (100000000UL)
#endif

#ifndef HW_CONSOLE_BAUD
#define HW_CONSOLE_BAUD     (921600UL)
#endif

#if BOARD_OPENMV_H7_R2
#define CONSOLE_USART       USART3
#define CONSOLE_DMAMUX_TX   DMAMUX1_REQ_USART3_TX
#define CONSOLE_DMAMUX_RX   DMAMUX1_REQ_USART3_RX
#else
#define CONSOLE_USART       USART1
#define CONSOLE_DMAMUX_TX   DMAMUX1_REQ_USART1_TX
#define CONSOLE_DMAMUX_RX   DMAMUX1_REQ_USART1_RX
#endif

#define UART_TX_RING_SIZE   (2048U)
#define UART_RX_RING_SIZE   (2048U)

/* Non-Cacheable D2 SRAM (.d2_dma) ring buffers — zero cache maintenance needed */
MEM_SECTION_D2_DMA static uint8_t s_uart_tx_ring[UART_TX_RING_SIZE];
MEM_SECTION_D2_DMA static uint8_t s_uart_rx_ring[UART_RX_RING_SIZE];

static volatile uint16_t s_tx_head      = 0U;
static volatile uint16_t s_tx_tail      = 0U;
static volatile uint16_t s_tx_dma_len   = 0U;
static volatile uint8_t  s_tx_dma_busy  = 0U;
static uint16_t          s_rx_tail         = 0U;
static volatile uint8_t  s_uart_claimed    = 0U;
static volatile uint8_t  s_console_via_usb = 0U;

static inline uint32_t uart_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i\n" : "=r"(primask) :: "memory");
    return primask;
}

static inline void uart_irq_unlock(uint32_t primask) {
    __asm__ volatile("msr primask, %0\n" :: "r"(primask) : "memory");
}

#if BOARD_OPENMV_H7_R2
static void board_rgb_led_init(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    (void)RCC->AHB4ENR;

    /* PC0 (Red), PC1 (Green), PC2 (Blue): Push-Pull Output, Active-Low */
    GPIOC->MODER  &= ~((3UL << 0) | (3UL << 2) | (3UL << 4));
    GPIOC->MODER  |=  ((1UL << 0) | (1UL << 2) | (1UL << 4));
    GPIOC->OTYPER &= ~((1UL << 0) | (1UL << 1) | (1UL << 2));
    /* All OFF initially (active-low -> set high), brief Blue pulse during early boot only */
    GPIOC->BSRR    = (1UL << 0) | (1UL << 1) | (1UL << (2 + 16));
}

static inline void board_leds_off(void) {
    GPIOC->BSRR = (1UL << 0) | (1UL << 1) | (1UL << 2); /* Active-low: HIGH = ALL OFF */
}
#endif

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

    /* Flush Cortex-M7 write buffer to .d2_dma SRAM before DMA1 reads it! */
    __asm__ volatile("dsb" ::: "memory");

    st->PAR  = (uint32_t)(uintptr_t)&CONSOLE_USART->TDR;
    st->M0AR = (uint32_t)(uintptr_t)&s_uart_tx_ring[tail];
    st->NDTR = (uint32_t)chunk;
    st->FCR  = 0U; /* Direct mode, zero stale FIFO bytes */
    st->CR   = DMA_SxCR_DIR_M2P | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_EN;
}

void DMA1_Stream0_IRQHandler(void) {
    DMA1->LIFCR = 0x3DUL;

    s_tx_tail     = (uint16_t)((s_tx_tail + s_tx_dma_len) % UART_TX_RING_SIZE);
    s_tx_dma_len  = 0U;
    s_tx_dma_busy = 0U;

    uart_dma_kick_tx_locked();
}

#define STM32H7_ROM_DFU_VT  (0x1FF09800UL) /* ST AN2606 STM32H743 Rev Y/V System Bootloader */

static board_reset_cause_t s_reset_cause = BOARD_RESET_POWER;

void board_reset(void) {
    __asm__ volatile("dsb\nisb" ::: "memory");
    /* SCB->AIRCR = VECTKEY(0x05FA) | SYSRESETREQ(1 << 2) */
    *(volatile uint32_t *)0xE000ED0CUL = 0x05FA0004UL;
    for (;;) {
        __asm__ volatile("nop");
    }
}

board_reset_cause_t board_reset_cause(void) {
    return s_reset_cause;
}

const char *board_reset_cause_name(void) {
    switch (s_reset_cause) {
    case BOARD_RESET_WATCHDOG: return "WDT";
    case BOARD_RESET_SOFT:     return "SOFT";
    case BOARD_RESET_PIN:      return "PIN";
    default:                   return "POWER";
    }
}

int board_wdt_init(uint32_t timeout_ms) {
    if (timeout_ms < 10U || timeout_ms > 32000U) {
        return -1;
    }
    /* IWDG1 runs on 32 kHz LSI:
     *   PR=4 (/64  -> 500 Hz = 2 ms/tick, up to 8190 ms)
     *   PR=6 (/256 -> 125 Hz = 8 ms/tick, up to 32768 ms) */
    uint32_t pr;
    uint32_t rlr;
    if (timeout_ms <= 8000U) {
        pr  = 4UL;
        rlr = (timeout_ms / 2U);
    } else {
        pr  = 6UL;
        rlr = (timeout_ms / 8U);
    }
    if (rlr > 0U) {
        rlr -= 1U;
    }
    if (rlr > 4095U) {
        rlr = 4095U;
    }

    IWDG1->KR = IWDG_KEY_ENABLE;
    IWDG1->KR = IWDG_KEY_UNLOCK;
    uint32_t guard = 1000000UL;
    while ((IWDG1->SR & IWDG_SR_PVU) != 0U && --guard > 0U) {
    }
    IWDG1->PR = pr;
    guard = 1000000UL;
    while ((IWDG1->SR & IWDG_SR_RVU) != 0U && --guard > 0U) {
    }
    IWDG1->RLR = rlr;
    guard = 1000000UL;
    while ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U && --guard > 0U) {
    }
    IWDG1->KR = IWDG_KEY_RELOAD;
    return 0;
}

void board_wdt_feed(void) {
    IWDG1->KR = IWDG_KEY_RELOAD;
}

void board_enter_dfu(void) {
    usb_cdc_disconnect();
    *(volatile uint32_t *)BOOT_MAGIC_DFU_ADDR = BOOT_MAGIC_DFU_VAL;
    board_reset();
}

void board_early_init(void) {
    /* 0. Software-requested jump into factory ROM USB DFU right after clean HW reset
     *    (clocks are default 64 MHz HSI, caches & peripherals are clean at reset!) */
    if (*(volatile uint32_t *)BOOT_MAGIC_DFU_ADDR == BOOT_MAGIC_DFU_VAL) {
        *(volatile uint32_t *)BOOT_MAGIC_DFU_ADDR = 0UL;
        __asm__ volatile("dsb\nisb" ::: "memory");
        volatile uint32_t *vt = (volatile uint32_t *)STM32H7_ROM_DFU_VT;
        uint32_t boot_sp = vt[0];
        uint32_t boot_pc = vt[1];
        *(volatile uint32_t *)0xE000ED08UL = STM32H7_ROM_DFU_VT; /* SCB->VTOR */
        __asm__ volatile(
            "dsb\n"
            "isb\n"
            "msr msp, %0\n"
            "cpsie i\n"
            "bx  %1\n"
            :: "r"(boot_sp), "r"(boot_pc) : "memory"
        );
    }

    /* 0b. Defensive cleanup after ROM DFU :leave (which jumps to 0x08000000
     *     without a hardware reset): mask & clear all NVIC IRQs and SysTick so
     *     no stale ROM USB/timer interrupt can fire before board_init(). */
    SYSTICK->CTRL = 0UL;
    for (uint32_t i = 0U; i < 5U; ++i) {
        NVIC_ICER[i] = 0xFFFFFFFFUL;
        NVIC_ICPR[i] = 0xFFFFFFFFUL;
    }
    __asm__ volatile("dsb\nisb" ::: "memory");

    /* 1. Configure MPU domain cacheability (.d2_dma Non-Cacheable, AXI Write-Back)
     *    and enable Cortex-M7 L1 I-Cache & D-Cache */
    mpu_configure_stm32h7_domains();
    scb_enable_icache();
    scb_enable_dcache();

    /* 2. Power supply config: LDO enable + USB 3.3V supply detector/regulator
     *    (enable USB33DEN|USBREGEN right at POR before SCUEN locks PWR->CR3!) */
    PWR->CR3 = (PWR->CR3 & ~PWR_CR3_SCUEN) | PWR_CR3_LDOEN | PWR_CR3_USB33DEN | PWR_CR3_USBREGEN;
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

    /* 3. Ensure 64 MHz HSI is ON and ready, and switch SYSCLK to HSI before touching PLL1 */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    if ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0UL) {
        RCC->CFGR &= ~RCC_CFGR_SW_Msk;
        while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0UL) {
        }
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

    /* PLL1: VCO = 960 MHz -> P = 480 MHz (SYSCLK), Q = 120 MHz (SPI123 <= 200 MHz!), R = 480 MHz */
    RCC->PLL1DIVR = ((HW_PLL1_N - 1UL) << 0)
                  | ((2UL       - 1UL) << 9)
                  | ((8UL       - 1UL) << 16)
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
    /* Capture and clear hardware reset cause flags */
    uint32_t rsr = RCC->RSR;
    if (*(volatile uint32_t *)BOOT_MAGIC_USB_RETRY_ADDR == BOOT_MAGIC_USB_RETRY_VAL) {
        /* 1-shot cold-POR USB PHY latch recovery soft-reset -> report POWER */
        s_reset_cause = BOARD_RESET_POWER;
    } else if ((rsr & RCC_RSR_IWDG1RSTF) != 0U) {
        s_reset_cause = BOARD_RESET_WATCHDOG;
    } else if ((rsr & RCC_RSR_SFTRSTF) != 0U) {
        s_reset_cause = BOARD_RESET_SOFT;
    } else if ((rsr & RCC_RSR_PINRSTF) != 0U && (rsr & RCC_RSR_PORRSTF) == 0U) {
        s_reset_cause = BOARD_RESET_PIN;
    } else {
        s_reset_cause = BOARD_RESET_POWER;
    }
    RCC->RSR |= RCC_RSR_RMVF;

    s_tx_head = s_tx_tail = s_tx_dma_len = 0U;
    s_tx_dma_busy = 0U;
    s_rx_tail = 0U;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;

#if BOARD_OPENMV_H7_R2
    board_rgb_led_init();

    /* Enable GPIOB and USART3 clocks (OpenMV4 H7 R2: P4=PB10 TX, P5=PB11 RX) */
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
    (void)RCC->APB1LENR;

    /* Configure PB10 (USART3_TX) and PB11 (USART3_RX) to AF7 */
    GPIOB->MODER   &= ~((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    GPIOB->MODER   |=  ((2UL << (10U * 2U)) | (2UL << (11U * 2U)));
    GPIOB->OSPEEDR |=  ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    GPIOB->PUPDR   &= ~((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    GPIOB->PUPDR   |=  ((1UL << (10U * 2U)) | (1UL << (11U * 2U)));
    GPIOB->AFRH    &= ~((0xFUL << ((10U - 8U) * 4U)) | (0xFUL << ((11U - 8U) * 4U)));
    GPIOB->AFRH    |=  ((7UL   << ((10U - 8U) * 4U)) | (7UL   << ((11U - 8U) * 4U)));
#else
    /* Enable GPIOA and USART1 clocks (PA9 TX, PA10 RX) */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    GPIOA->MODER   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->MODER   |=  ((2UL << (9U * 2U)) | (2UL << (10U * 2U)));
    GPIOA->OSPEEDR |=  ((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR   &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR   |=  ((1UL << (9U * 2U)) | (1UL << (10U * 2U)));
    GPIOA->AFRH    &= ~((0xFUL << ((9U - 8U) * 4U)) | (0xFUL << ((10U - 8U) * 4U)));
    GPIOA->AFRH    |=  ((7UL   << ((9U - 8U) * 4U)) | (7UL   << ((10U - 8U) * 4U)));
#endif

    /* Route DMAMUX1 Channel 0 -> TX, Channel 1 -> RX */
    DMAMUX1->CCR[0] = CONSOLE_DMAMUX_TX;
    DMAMUX1->CCR[1] = CONSOLE_DMAMUX_RX;

    /* Start circular RX DMA on DMA1 Stream1 into D2 Non-Cacheable ring buffer */
    DMA_Stream_TypeDef *rx_st = &DMA1->STREAM[1];
    rx_st->CR &= ~DMA_SxCR_EN;
    while ((rx_st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA1->LIFCR = (0x3DUL << 6);
    rx_st->PAR  = (uint32_t)(uintptr_t)&CONSOLE_USART->RDR;
    rx_st->M0AR = (uint32_t)(uintptr_t)s_uart_rx_ring;
    rx_st->NDTR = UART_RX_RING_SIZE;
    rx_st->CR   = DMA_SxCR_DIR_P2M | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_EN;

    /* Enable DMA1 Stream0 IRQ in NVIC for non-blocking TX chaining */
    NVIC_ISER[NVIC_IRQ_DMA1_STREAM0 >> 5] = (1UL << (NVIC_IRQ_DMA1_STREAM0 & 31U));

    /* Configure Console USART with DMA TX + RX enabled */
    CONSOLE_USART->CR1   = 0U;
    CONSOLE_USART->CR2   = 0U;
    CONSOLE_USART->CR3   = USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_OVRDIS;
    CONSOLE_USART->PRESC = 0U;
    CONSOLE_USART->BRR   = (HW_APB_UART_CLK_HZ + (HW_CONSOLE_BAUD / 2U)) / HW_CONSOLE_BAUD;
    CONSOLE_USART->CR1   = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* Bring up native single-cable USB 2.0 Full-Speed CDC-ACM on PA11/PA12 */
    usb_cdc_init();
}

static int hw_uart_ring_try_getc(void) {
    uint16_t rx_head = (uint16_t)((UART_RX_RING_SIZE - (uint16_t)DMA1->STREAM[1].NDTR) % UART_RX_RING_SIZE);
    if (rx_head != s_rx_tail) {
        int ch = (int)s_uart_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % UART_RX_RING_SIZE);
        return ch;
    }
    return -1;
}

static void hw_uart_ring_write_raw(const uint8_t *buf, size_t len) {
    size_t i = 0U;
    while (i < len) {
        uint32_t key = uart_irq_lock();
        while (i < len) {
            uint16_t next_head = (uint16_t)((s_tx_head + 1U) % UART_TX_RING_SIZE);
            if (next_head == s_tx_tail) {
                break;
            }
            s_uart_tx_ring[s_tx_head] = buf[i++];
            s_tx_head = next_head;
        }
        uart_dma_kick_tx_locked();
        uart_irq_unlock(key);
        if (i < len) {
            __asm__ volatile("wfi");
        }
    }
}

void board_uart_putc(char c) {
    uint8_t byte = (uint8_t)c;
    board_uart_write_raw(&byte, 1U);
}

int board_uart_try_getc(void) {
    int usb_ch = usb_cdc_try_getc();
    if (usb_ch >= 0) {
        s_console_via_usb = 1U;
        return usb_ch;
    }
    if (!s_uart_claimed) {
        int uart_ch = hw_uart_ring_try_getc();
        if (uart_ch >= 0) {
            s_console_via_usb = 0U;
            return uart_ch;
        }
    }
    return -1;
}

int board_uart_consume_if(uint8_t target) {
    if (usb_cdc_consume_if(target)) {
        s_console_via_usb = 1U;
        return 1;
    }
    if (!s_uart_claimed) {
        uint16_t rx_head = (uint16_t)((UART_RX_RING_SIZE - (uint16_t)DMA1->STREAM[1].NDTR) % UART_RX_RING_SIZE);
        uint16_t cur = s_rx_tail;
        while (cur != rx_head) {
            if (s_uart_rx_ring[cur] == target) {
                s_rx_tail = (uint16_t)((cur + 1U) % UART_RX_RING_SIZE);
                s_console_via_usb = 0U;
                return 1;
            }
            cur = (uint16_t)((cur + 1U) % UART_RX_RING_SIZE);
        }
    }
    return 0;
}

int board_uart_getc(void) {
    for (;;) {
        int ch = board_uart_try_getc();
        if (ch >= 0) {
            return ch;
        }
        __asm__ volatile("wfi");
    }
}

void board_uart_write_raw(const uint8_t *buf, size_t len) {
    /* When an interactive host is actively communicating over native USB 2.0 FS CDC,
     * stream directly to USB CDC without stalling on 921.6 kbps USART3 TX FIFO!
     * Falls back seamlessly to USART3 whenever USB DTR drops or host talks on UART3. */
    if (s_console_via_usb && usb_cdc_is_connected()) {
        usb_cdc_write(buf, len);
        return;
    }
    if (!usb_cdc_is_connected()) {
        s_console_via_usb = 0U;
    }
    if (!s_uart_claimed) {
        hw_uart_ring_write_raw(buf, len);
    }
    if (usb_cdc_is_connected()) {
        usb_cdc_write(buf, len);
    }
}

int board_usb_connected(void) {
    return usb_cdc_is_connected();
}

static void uart_wait_tx_idle(void) {
    while (s_tx_dma_busy || s_tx_head != s_tx_tail) {
        __asm__ volatile("wfi");
    }
    /* Wait until USART shift register finishes clocking out the final stop bit
     * before disabling UE or switching BRR (prevents chopping the last 1-2 bytes!). */
    uint32_t t0 = board_millis();
    while ((CONSOLE_USART->ISR & USART_ISR_TC) == 0U &&
           (uint32_t)(board_millis() - t0) < 50U) {
        __asm__ volatile("nop");
    }
}

int board_user_uart_claim(uint32_t baud) {
    if (baud < 1200UL || baud > 4000000UL) {
        return -1;
    }
    /* Select USART_PRESC so BRR always fits in 16-bit BRR[15:0] (even at 1200 baud!) */
    uint32_t presc = 0UL;
    uint32_t clk   = HW_APB_UART_CLK_HZ;
    uint32_t brr   = (clk + (baud / 2U)) / baud;
    if (brr > 65535UL) {
        presc = 1UL; /* /2 -> 60 MHz (1200 baud -> BRR = 50000 <= 65535) */
        clk   = HW_APB_UART_CLK_HZ / 2UL;
        brr   = (clk + (baud / 2U)) / baud;
    }
    if (brr < 16UL || brr > 65535UL) {
        return -1;
    }
    /* Wait for any pending console DMA TX & shift register to finish before changing baud */
    uart_wait_tx_idle();
    s_uart_claimed = 1U;
    CONSOLE_USART->CR1  &= ~USART_CR1_UE;
    CONSOLE_USART->PRESC = presc;
    CONSOLE_USART->BRR   = brr;
    CONSOLE_USART->CR1  |= USART_CR1_UE;
    /* Flush stale console bytes from RX ring */
    s_rx_tail = (uint16_t)((UART_RX_RING_SIZE - (uint16_t)DMA1->STREAM[1].NDTR) % UART_RX_RING_SIZE);
    return 0;
}

void board_user_uart_release(void) {
    if (!s_uart_claimed) {
        return;
    }
    uart_wait_tx_idle();
    CONSOLE_USART->CR1  &= ~USART_CR1_UE;
    CONSOLE_USART->PRESC = 0UL;
    CONSOLE_USART->BRR   = (HW_APB_UART_CLK_HZ + (HW_CONSOLE_BAUD / 2U)) / HW_CONSOLE_BAUD;
    CONSOLE_USART->CR1  |= USART_CR1_UE;
    /* Discard any unread user-UART RX bytes so external binary traffic never leaks into REPL stdin */
    s_rx_tail = (uint16_t)((UART_RX_RING_SIZE - (uint16_t)DMA1->STREAM[1].NDTR) % UART_RX_RING_SIZE);
    s_uart_claimed = 0U;
}

int board_user_uart_write(const uint8_t *buf, size_t len) {
    if (!s_uart_claimed || buf == NULL) {
        return -1;
    }
    hw_uart_ring_write_raw(buf, len);
    return (int)len;
}

int board_user_uart_try_getc(void) {
    if (!s_uart_claimed) {
        return -1;
    }
    return hw_uart_ring_try_getc();
}

void board_uart_write(const char *buf, size_t len) {
    uint8_t tmp[128];
    size_t n = 0U;
    for (size_t i = 0U; i < len; ++i) {
        if (buf[i] == '\n') {
            if (n + 2U > sizeof(tmp)) {
                board_uart_write_raw(tmp, n);
                n = 0U;
            }
            tmp[n++] = '\r';
            tmp[n++] = '\n';
        } else {
            if (n + 1U > sizeof(tmp)) {
                board_uart_write_raw(tmp, n);
                n = 0U;
            }
            tmp[n++] = (uint8_t)buf[i];
        }
    }
    if (n > 0U) {
        board_uart_write_raw(tmp, n);
    }
}

const char *board_target_name(void) {
#if BOARD_OPENMV_H7_R2
    return "TARGET_STM32H7_HW (OpenMV4 H7 R2 480MHz VOS0 + USART3 P4/P5 + MT9M114)";
#elif STM32H7_ENABLE_VOS0_480MHZ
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
#if BOARD_OPENMV_H7_R2
    /* Turn OFF onboard RGB LEDs after 150 ms boot indicator so bright blue/green
     * light right next to the M12 lens NEVER glares into the MT9M114 sensor! */
    if (now == 150U) {
        board_leds_off();
    }
#endif
    board_systick_cb_t cb = s_systick_cb;
    if (cb != NULL) {
        cb(now);
    }
}
