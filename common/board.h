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

#endif /* MINORCV_BOARD_H */
