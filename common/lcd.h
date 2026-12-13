#ifndef MINORCV_LCD_H
#define MINORCV_LCD_H

#include "framebuffer.h"
#include <stdint.h>

/* ============================================================================
 * Bare-Metal 1.8" SPI2 ST7735 LCD Shield Driver Abstraction (160x128)
 *
 * OpenMV4 H7 R2 Pinout (100% conflict-free with USART3 P4/P5 & MT9M114 DCMI):
 *   - P0 = PB15 : SPI2_MOSI (AF5)
 *   - P2 = PB13 : SPI2_SCK  (AF5)
 *   - P3 = PB12 : CS        (GPIO PP)
 *   - P6 = PA5  : BL        (GPIO PP, HIGH = ON)
 *   - P7 = PD12 : RST       (GPIO PP, active-LOW)
 *   - P8 = PD13 : RS / DC   (GPIO PP, 0 = Cmd, 1 = Data)
 * ============================================================================ */

#define LCD_OK          (0)
#define LCD_ERR_INVALID (-1)

int      lcd_init(uint8_t rotation, int bgr);
void     lcd_deinit(void);
void     lcd_set_backlight(int on);
void     lcd_fill(uint16_t rgb565);
int      lcd_display_image(const image_t *img);
uint32_t lcd_width(void);
uint32_t lcd_height(void);

#endif /* MINORCV_LCD_H */
