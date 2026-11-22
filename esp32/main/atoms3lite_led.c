/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "atoms3lite_led.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "led_strip.h"

#define ATOMS3LITE_LED_GPIO GPIO_NUM_35
#define ATOMS3LITE_LED_RMT_RES_HZ (10 * 1000 * 1000)
#define ATOMS3LITE_LED_LEVEL 32

static const char *TAG = "link.atoms3lite_led";
static led_strip_handle_t s_strip;

esp_err_t atoms3lite_led_set(atoms3lite_led_color_t color)
{
    if (!s_strip) return ESP_ERR_INVALID_STATE;

    uint8_t red = 0, green = 0, blue = 0;
    switch (color) {
        case ATOMS3LITE_LED_OFF:
            break;
        case ATOMS3LITE_LED_BLUE:
            blue = ATOMS3LITE_LED_LEVEL;
            break;
        case ATOMS3LITE_LED_RED:
            red = ATOMS3LITE_LED_LEVEL;
            break;
        default:
            return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = led_strip_set_pixel(s_strip, 0, red, green, blue);
    if (err == ESP_OK) err = led_strip_refresh(s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to set LED color: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t atoms3lite_led_init(void)
{
    if (s_strip) return atoms3lite_led_set(ATOMS3LITE_LED_OFF);

    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = ATOMS3LITE_LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = { .invert_out = false },
    };
    const led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = ATOMS3LITE_LED_RMT_RES_HZ,
        .mem_block_symbols = 0,
        .flags = { .with_dma = false },
    };
    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "WS2812 init failed on GPIO%d: %s",
                 ATOMS3LITE_LED_GPIO, esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "WS2812 ready on GPIO%d", ATOMS3LITE_LED_GPIO);
    return atoms3lite_led_set(ATOMS3LITE_LED_OFF);
}
