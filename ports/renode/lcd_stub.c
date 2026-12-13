#if !defined(TARGET_RENODE)
#error "lcd_stub.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "lcd.h"

static uint32_t s_w = 160U;
static uint32_t s_h = 128U;

int lcd_init(uint8_t rotation, int bgr) {
    (void)bgr;
    if ((rotation & 1U) != 0U) {
        s_w = 160U; s_h = 128U;
    } else {
        s_w = 128U; s_h = 160U;
    }
    return LCD_OK;
}

void lcd_deinit(void) {}
void lcd_set_backlight(int on) { (void)on; }
void lcd_fill(uint16_t rgb565) { (void)rgb565; }

int lcd_display_image(const image_t *img) {
    return (img != NULL && img->data != NULL) ? LCD_OK : LCD_ERR_INVALID;
}

uint32_t lcd_width(void)  { return s_w; }
uint32_t lcd_height(void) { return s_h; }
