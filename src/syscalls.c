#include "board.h"
#include "mem_layout.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <unistd.h>

/* ============================================================================
 * Newlib-nano System Call Retargeting
 *
 * 1. _write(): Redirects stdout/stderr (printf) to USART1 via board_uart_write().
 * 2. _sbrk():  Hard-locks dynamic small heap strictly inside D2 SRAM
 *              [__heap_start__, __heap_limit__] (64 KB max).
 *              Prevents standard malloc() from EVER allocating big image buffers
 *              or touching DTCM / AXI SRAM.
 * ============================================================================ */

static uint8_t *s_heap_cur = NULL;

void *_sbrk(ptrdiff_t incr) {
    if (s_heap_cur == NULL) {
        s_heap_cur = __heap_start__;
    }

    uintptr_t cur   = (uintptr_t)s_heap_cur;
    uintptr_t start = (uintptr_t)__heap_start__;
    uintptr_t limit = (uintptr_t)__heap_limit__;

    if (incr > 0) {
        size_t req = ((size_t)incr + 7U) & ~(size_t)7U;
        if (req < (size_t)incr || req > (limit - cur)) {
            errno = ENOMEM;
            return (void *)-1;
        }
        s_heap_cur = (uint8_t *)(cur + req);
    } else if (incr < 0) {
        size_t dec = (size_t)(-(incr + 1)) + 1U;
        if (dec > (cur - start)) {
            errno = EINVAL;
            return (void *)-1;
        }
        s_heap_cur = (uint8_t *)(cur - dec);
    }

    return (void *)cur;
}

int _write(int fd, const void *buf, size_t count) {
    if (fd != STDOUT_FILENO && fd != STDERR_FILENO) {
        errno = EBADF;
        return -1;
    }
    board_uart_write((const char *)buf, count);
    return (int)count;
}

int _read(int fd, void *buf, size_t count) {
    (void)fd;
    (void)buf;
    (void)count;
    errno = ENOSYS;
    return -1;
}

int _close(int fd) {
    (void)fd;
    return -1;
}

int _fstat(int fd, struct stat *st) {
    if (st == NULL) {
        errno = EINVAL;
        return -1;
    }
    if (fd == STDOUT_FILENO || fd == STDERR_FILENO) {
        st->st_mode = S_IFCHR;
        return 0;
    }
    errno = EBADF;
    return -1;
}

int _isatty(int fd) {
    return (fd == STDOUT_FILENO || fd == STDERR_FILENO) ? 1 : 0;
}

off_t _lseek(int fd, off_t offset, int whence) {
    (void)fd;
    (void)offset;
    (void)whence;
    return 0;
}

int _kill(int pid, int sig) {
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

int _getpid(void) {
    return 1;
}

void _exit(int status) {
    (void)status;
    while (1) {
        __asm__ volatile("wfi");
    }
}
