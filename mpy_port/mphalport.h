#ifndef MINORCV_MPHALPORT_H
#define MINORCV_MPHALPORT_H

#include <stddef.h>
#include <stdint.h>

#include "py/mpconfig.h"

/* MicroPython HAL hooks bridged to minorCV board layer (USART1 + SysTick) */
int       mp_hal_stdin_rx_chr(void);
mp_uint_t mp_hal_stdout_tx_strn(const char *str, size_t len);
void      mp_hal_stdout_tx_str(const char *str);
void      mp_hal_stdout_tx_strn_cooked(const char *str, size_t len);
mp_uint_t mp_hal_ticks_ms(void);
void      mp_hal_delay_ms(mp_uint_t ms);

static inline void mp_hal_set_interrupt_char(int c) {
    (void)c;
}

#endif /* MINORCV_MPHALPORT_H */
