#ifndef MINORCV_MPY_RUNTIME_H
#define MINORCV_MPY_RUNTIME_H

#include <stddef.h>

/* Initialize MicroPython VM with 128 KB GC Heap strictly in D2 SRAM */
void mpy_runtime_init(void);

/* Execute a Python script string; returns 0 on success, -1 on uncaught exception */
int  mpy_runtime_exec_str(const char *src);

/* Enter interactive MicroPython REPL over USART1 */
void mpy_runtime_repl(void);

/* Shut down MicroPython VM */
void mpy_runtime_deinit(void);

#endif /* MINORCV_MPY_RUNTIME_H */
