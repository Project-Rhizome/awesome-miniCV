#ifndef MINORCV_BOARD_H
#define MINORCV_BOARD_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Board Abstraction Layer (Implemented in ports/renode/ or ports/stm32h7/)
 * ============================================================================ */

/* Early clock & power setup invoked from Reset_Handler before main().
 * TARGET_RENODE skips PLL lock polling; TARGET_STM32H7_HW configures PWR+PLL. */
void board_early_init(void);

/* Peripheral initialization (USART1 115200 8N1 console, GPIO mux, etc.) */
void board_init(void);

/* Blocking single-byte, non-blocking poll, text (\n -> \r\n), raw binary TX, and RX */
void board_uart_putc(char c);
int  board_uart_getc(void);
int  board_uart_try_getc(void);
int  board_uart_consume_if(uint8_t target);
void board_uart_write(const char *buf, size_t len);
void board_uart_write_raw(const uint8_t *buf, size_t len);

/* Target metadata */
const char *board_target_name(void);
uint32_t board_sysclk_hz(void);

/* 1 ms system tick timer (Cortex-M7 SysTick) */
typedef void (*board_systick_cb_t)(uint32_t tick_ms);

void board_systick_init(void);
uint32_t board_millis(void);
void board_set_systick_callback(board_systick_cb_t cb);

/* Reboot cleanly into STM32H743 factory ROM USB DFU bootloader (0x1FF09800) */
void board_enter_dfu(void);

/* Clean software system reset (SYSRESETREQ) */
void board_reset(void);

/* Reset cause flags captured on boot */
typedef enum {
    BOARD_RESET_POWER    = 0,
    BOARD_RESET_PIN      = 1,
    BOARD_RESET_SOFT     = 2,
    BOARD_RESET_WATCHDOG = 3,
} board_reset_cause_t;

board_reset_cause_t board_reset_cause(void);
const char         *board_reset_cause_name(void);

/* Hardware Independent Watchdog (IWDG1 on 32 kHz LSI, 10..32000 ms) */
int  board_wdt_init(uint32_t timeout_ms);
void board_wdt_feed(void);

/* Single-cable USB CDC status & user-claimed hardware UART3 (P4/P5) */
int  board_usb_connected(void);
int  board_user_uart_claim(uint32_t baud);
void board_user_uart_release(void);
int  board_user_uart_write(const uint8_t *buf, size_t len);
int  board_user_uart_try_getc(void);

#endif /* MINORCV_BOARD_H */
