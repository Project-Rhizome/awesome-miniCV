#include "mpy_runtime.h"
#include "board.h"
#include "mem_layout.h"

#include "py/builtin.h"
#include "py/compile.h"
#include "py/cstack.h"
#include "py/gc.h"
#include "py/mperrno.h"
#include "py/mphal.h"
#include "py/nlr.h"
#include "py/runtime.h"
#include "shared/readline/readline.h"
#include "shared/runtime/gchelper.h"
#include "shared/runtime/pyexec.h"

#include <stdio.h>
#include <string.h>

/* ============================================================================
 * MicroPython Runtime Glue (STM32H743)
 *
 * Memory enforcement:
 *   - C stack lives in DTCM (__stack_limit__ .. __stack_top__, >= 32 KB).
 *   - GC Heap lives strictly in D2 SRAM (__mpy_heap_start__ .. __mpy_heap_end__,
 *     128 KB), NEVER touching AXI SRAM (_fb_base .. _fb_end).
 * ============================================================================ */

static volatile int s_interrupt_char = -1;

void mp_hal_set_interrupt_char(int c) {
    s_interrupt_char = c;
}

MEM_SECTION_ITCM void mpy_poll_kbd_interrupt(void) {
    int ic = s_interrupt_char;
    if (ic >= 0 && board_uart_consume_if((uint8_t)ic)) {
        mp_sched_keyboard_interrupt();
    }
}

void mpy_runtime_init(void) {
    /* Register DTCM main stack boundaries for GC root scanning & overflow check */
    mp_cstack_init_with_top(__stack_top__, mem_span(__stack_limit__, __stack_top__));

    /* Initialize 128 KB GC Heap strictly inside D2 SRAM (.d2_mpy_heap) */
    gc_init(__mpy_heap_start__, __mpy_heap_end__);

    mp_init();
    readline_init0();
}

int mpy_runtime_exec_buf(const char *src, size_t len) {
    if (src == NULL) {
        return -1;
    }

    nlr_buf_t nlr;
    if (nlr_push(&nlr) == 0) {
        mp_lexer_t *lex = mp_lexer_new_from_str_len(
            MP_QSTR__lt_stdin_gt_, src, len, 0
        );
        qstr source_name = lex->source_name;
        mp_parse_tree_t parse_tree = mp_parse(lex, MP_PARSE_FILE_INPUT);
        mp_obj_t module_fun = mp_compile(&parse_tree, source_name, false);
        mp_hal_set_interrupt_char(3); /* Allow Ctrl-C to stop running main.py cleanly */
        mp_call_function_0(module_fun);
        mp_hal_set_interrupt_char(-1);
        mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_EXCEPTIONS);
        nlr_pop();
        return 0;
    } else {
        mp_hal_set_interrupt_char(-1);
        mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_CLEAR_EXCEPTIONS);
        mp_obj_print_exception(&mp_plat_print, MP_OBJ_FROM_PTR(nlr.ret_val));
        return -1;
    }
}

int mpy_runtime_exec_str(const char *src) {
    if (src == NULL) {
        return -1;
    }
    return mpy_runtime_exec_buf(src, strlen(src));
}

void mpy_runtime_repl(void) {
    for (;;) {
        if (pyexec_mode_kind == PYEXEC_MODE_RAW_REPL) {
            if (pyexec_raw_repl() != 0) {
                break;
            }
        } else {
            if (pyexec_friendly_repl() != 0) {
                break;
            }
        }
    }
}

void mpy_runtime_deinit(void) {
    mp_deinit();
}

/* ----------------------------------------------------------------------------
 * MicroPython Required Port Hooks
 * ---------------------------------------------------------------------------- */

void gc_collect(void) {
    gc_collect_start();
    gc_helper_collect_regs_and_stack();
    gc_collect_end();
}

mp_lexer_t *mp_lexer_new_from_file(qstr filename) {
    (void)filename;
    mp_raise_OSError(MP_ENOENT);
}

mp_import_stat_t mp_import_stat(const char *path) {
    (void)path;
    return MP_IMPORT_STAT_NO_EXIST;
}

void nlr_jump_fail(void *val) {
    printf("[FATAL] MicroPython nlr_jump_fail: %p\n", val);
    while (1) {
        __asm__ volatile("wfi");
    }
}

int mp_hal_stdin_rx_chr(void) {
    return board_uart_getc();
}

mp_uint_t mp_hal_stdout_tx_strn(const char *str, size_t len) {
    board_uart_write_raw((const uint8_t *)str, len);
    return len;
}

mp_uint_t mp_hal_ticks_ms(void) {
    return (mp_uint_t)board_millis();
}

void mp_hal_delay_ms(mp_uint_t ms) {
    uint32_t start = board_millis();
    while ((uint32_t)(board_millis() - start) < (uint32_t)ms) {
        mpy_poll_kbd_interrupt();
        if (MP_STATE_THREAD(mp_pending_exception) != MP_OBJ_NULL) {
            break;
        }
        __asm__ volatile("wfi");
    }
}
