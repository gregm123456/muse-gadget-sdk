#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

static inline uint8_t atoms3lite_sht30_crc(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xff;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31)
                               : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static inline bool atoms3lite_sht30_decode(const uint8_t raw[6],
                                           float *temperature_c,
                                           float *humidity_pct)
{
    if (atoms3lite_sht30_crc(raw, 2) != raw[2] ||
        atoms3lite_sht30_crc(raw + 3, 2) != raw[5]) {
        return false;
    }
    uint16_t raw_temperature = (uint16_t)((raw[0] << 8) | raw[1]);
    uint16_t raw_humidity = (uint16_t)((raw[3] << 8) | raw[4]);
    float temperature = -45.0f + 175.0f * (float)raw_temperature / 65535.0f;
    float humidity = 100.0f * (float)raw_humidity / 65535.0f;
    if (!isfinite(temperature) || !isfinite(humidity) ||
        temperature < -20.0f || temperature > 60.0f) {
        return false;
    }
    if (humidity < 0.0f) humidity = 0.0f;
    if (humidity > 100.0f) humidity = 100.0f;
    *temperature_c = temperature;
    *humidity_pct = humidity;
    return true;
}
