#include "atoms3u_sht30_protocol.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>

static void set_crc(uint8_t raw[6])
{
    raw[2] = atoms3u_sht30_crc(raw, 2);
    raw[5] = atoms3u_sht30_crc(raw + 3, 2);
}

int main(void)
{
    uint8_t room_reading[6] = {0x66, 0x66, 0, 0x80, 0x00, 0};
    set_crc(room_reading);
    float temperature_c = 0;
    float humidity_pct = 0;
    assert(atoms3u_sht30_decode(room_reading, &temperature_c, &humidity_pct));
    assert(fabsf(temperature_c - 25.0f) < 0.01f);
    assert(fabsf(humidity_pct - 50.0f) < 0.01f);

    room_reading[2] ^= 0x01;
    assert(!atoms3u_sht30_decode(room_reading, &temperature_c, &humidity_pct));

    uint8_t implausible_reading[6] = {0x00, 0x00, 0, 0x80, 0x00, 0};
    set_crc(implausible_reading);
    assert(!atoms3u_sht30_decode(implausible_reading, &temperature_c, &humidity_pct));
    return 0;
}
