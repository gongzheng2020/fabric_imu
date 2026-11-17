#pragma once

#include <lvgl.h>

bool oled_init();
void oled_lvgl_flush(lv_disp_drv_t *drv, const lv_area_t *area,
                     lv_color_t *color_p);
void oled_clear();
