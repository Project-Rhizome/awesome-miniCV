#ifndef MINORCV_MPCONFIGPORT_H
#define MINORCV_MPCONFIGPORT_H

#include <alloca.h>
#include <stdint.h>

/* ============================================================================
 * Minimal MicroPython Configuration for minorCV (STM32H743 Cortex-M7)
 *
 * Strictly minimal footprint:
 *   - Compiler + Interactive REPL + GC (128 KB Heap strictly in D2 SRAM)
 *   - Zero filesystem / networking / USB / BLE bloat
 *   - Hardware single-precision float + MPZ arbitrary precision integers
 * ============================================================================ */

#define MICROPY_CONFIG_ROM_LEVEL                (MICROPY_CONFIG_ROM_LEVEL_MINIMUM)

/* Core VM features */
#define MICROPY_ENABLE_COMPILER                 (1)
#define MICROPY_ENABLE_GC                       (1)
#define MICROPY_HELPER_REPL                     (1)
#define MICROPY_REPL_AUTO_INDENT                (1)
#define MICROPY_ENABLE_SOURCE_LINE              (1)
#define MICROPY_ERROR_REPORTING                 (MICROPY_ERROR_REPORTING_DETAILED)
#define MICROPY_KBD_EXCEPTION                   (1)
#define MICROPY_STACK_CHECK                     (1)
#define MICROPY_STACK_CHECK_MARGIN              (8192)
#define MICROPY_ALLOC_PARSE_CHUNK_INIT          (32)

#ifndef __ASSEMBLER__
extern void mpy_poll_kbd_interrupt(void);
#endif
#define MICROPY_VM_HOOK_LOOP                    mpy_poll_kbd_interrupt();

/* Numeric types */
#define MICROPY_FLOAT_IMPL                      (MICROPY_FLOAT_IMPL_FLOAT)
#define MICROPY_LONGINT_IMPL                    (MICROPY_LONGINT_IMPL_MPZ)

/* Built-in minimal modules & essentials */
#define MICROPY_PY_GC                           (1)
#define MICROPY_PY_MATH                         (1)
#define MICROPY_PY_BUILTINS_SLICE               (1)
#define MICROPY_PY_BUILTINS_MIN_MAX             (1)
#define MICROPY_PY_BUILTINS_STR_OP_MODULO       (1)
#define MICROPY_PY_BUILTINS_BYTEARRAY           (1)
#define MICROPY_PY_BUILTINS_ENUMERATE           (1)
#define MICROPY_PY_BUILTINS_DIR                 (1)
#define MICROPY_PY_BUILTINS_REVERSED            (1)
#define MICROPY_PY_FSTRINGS                     (1)
#define MICROPY_PY_BUILTINS_HELP                (0)
#define MICROPY_PY_SYS                          (1)
#define MICROPY_PY_SYS_MODULES                  (0)
#define MICROPY_PY_SYS_EXIT                     (0)
#define MICROPY_PY_SYS_PATH                     (0)
#define MICROPY_PY_SYS_ARGV                     (0)
#define MICROPY_ENABLE_EXTERNAL_IMPORT          (0)
#define MICROPY_MODULE_FROZEN_MPY               (0)

/* Native ARM Thumb-2 NLR & GC register scanning */
#define MICROPY_GCREGS_SETJMP                   (0)
#define MICROPY_NLR_THUMB                       (1)

/* Board identification */
#define MICROPY_HW_BOARD_NAME                   "minorCV-STM32H743"
#define MICROPY_HW_MCU_NAME                     "STM32H743-Cortex-M7"

/* Architecture type definitions */
typedef intptr_t  mp_int_t;
typedef uintptr_t mp_uint_t;
typedef long      mp_off_t;

#define MP_STATE_PORT MP_STATE_VM

#endif /* MINORCV_MPCONFIGPORT_H */
