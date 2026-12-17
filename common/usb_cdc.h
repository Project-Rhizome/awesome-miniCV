#ifndef MINORCV_USB_CDC_H
#define MINORCV_USB_CDC_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Zero-HAL Bare-Metal USB 2.0 Full-Speed CDC-ACM Virtual COM Port
 * (STM32H743 USB2_OTG_FS on PA11/PA12 with HSI48 + CRS SOF Auto-Trim)
 * ============================================================================ */

void usb_cdc_init(void);
void usb_cdc_disconnect(void);
int  usb_cdc_is_connected(void);
int  usb_cdc_try_getc(void);
int  usb_cdc_consume_if(uint8_t target);
void usb_cdc_write(const uint8_t *buf, size_t len);
void usb_cdc_get_debug(uint32_t out[6]);

#endif /* MINORCV_USB_CDC_H */
