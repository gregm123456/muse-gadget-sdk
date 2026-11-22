#include <assert.h>
#include <math.h>
#include <stdint.h>

#include "atoms3lite_sht30_protocol.h"

int main(void)
{
    uint8_t raw[6] = {0x66, 0x66, 0, 0x80, 0x00, 0};
    raw[2] = atoms3lite_sht30_crc(raw, 2);
    raw[5] = atoms3lite_sht30_crc(raw + 3, 2);
    float temperature_c = 0;
    float humidity_pct = 0;
    assert(atoms3lite_sht30_decode(raw, &temperature_c, &humidity_pct));
    assert(fabsf(temperature_c - 25.0f) < 0.01f);
    assert(fabsf(humidity_pct - 50.0f) < 0.01f);

    raw[2] ^= 0x01;
    assert(!atoms3lite_sht30_decode(raw, &temperature_c, &humidity_pct));

    uint8_t out_of_range[6] = {0x00, 0x00, 0, 0x80, 0x00, 0};
    out_of_range[2] = atoms3lite_sht30_crc(out_of_range, 2);
    out_of_range[5] = atoms3lite_sht30_crc(out_of_range + 3, 2);
    assert(!atoms3lite_sht30_decode(out_of_range, &temperature_c, &humidity_pct));
    return 0;
}
