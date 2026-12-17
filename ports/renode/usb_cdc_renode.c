#if !defined(TARGET_RENODE)
#error "usb_cdc_renode.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "usb_cdc.h"

void usb_cdc_init(void) {}
void usb_cdc_disconnect(void) {}
int  usb_cdc_is_connected(void) { return 0; }
int  usb_cdc_try_getc(void) { return -1; }
void usb_cdc_write(const uint8_t *buf, size_t len) { (void)buf; (void)len; }
void usb_cdc_get_debug(uint32_t out[6]) { for (int i = 0; i < 6; ++i) out[i] = 0U; }
