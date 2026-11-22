#pragma once

#include "esp_err.h"

typedef enum {
    ATOMS3LITE_LED_OFF,
    ATOMS3LITE_LED_BLUE,
    ATOMS3LITE_LED_RED,
} atoms3lite_led_color_t;

esp_err_t atoms3lite_led_init(void);
esp_err_t atoms3lite_led_set(atoms3lite_led_color_t color);
