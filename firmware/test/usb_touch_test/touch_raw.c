/* Rev A workaround for DEF-01 (MPR121 corner pins 1/11 and 5/15 swapped):
 * the chip must never report a touch itself, because its IRQ output is wired
 * to touch pads. So its own touch detection is off and the filtered data is
 * evaluated here. Register map: NXP MPR121 datasheet, AN3889 (auto-config). */
#include "touch_raw.h"

#ifndef HOST_TEST
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#endif

#define BASE_BITS   10

zone_t zones[N_ZONES];
volatile uint32_t touch_errors[3];

bool zone_is_dead(int zone)
{
    int ele = zone % 12;
    return ele == 3 || ele == 7;
}

void zone_update(zone_t *z, int filt)
{
    if (!z->valid)
    {
        z->base = filt << BASE_BITS;
        z->valid = true;
    }
    int delta = (z->base >> BASE_BITS) - filt;
    z->delta = (int16_t)delta;
    z->touched = delta >= (z->touched ? TH_RELEASE : TH_TOUCH);
    if (!z->touched)
    {
        /* Follow slow drift. Upwards is faster: a reading above the baseline
         * can only mean that the baseline is too low (e.g. finger on the pad
         * at power-up). */
        int32_t err = (filt << BASE_BITS) - z->base;
        z->base += err / (err > 0 ? 64 : 1024);
    }
}

#ifndef HOST_TEST

#define I2C_TMO_US      3000
#define RETRY_SCANS     500     /* re-init a failed chip after this many scans */

static const uint8_t ADDR[3]  = {0x5A, 0x5B, 0x5C};
static const uint8_t N_ELE[3] = {12, 12, 7};    /* chip 2: ELE7 is dead */
static bool     online[3];
static uint32_t offline_scans[3];

static bool wr(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(i2c0, addr, b, 2, false, I2C_TMO_US) == 2;
}

static bool rd(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, I2C_TMO_US) != 1)
    {
        return false;
    }
    return i2c_read_timeout_us(i2c0, addr, buf, len, false, I2C_TMO_US) == (int)len;
}

static bool chip_init(int c)
{
    static const uint8_t cfg[][2] =
    {
        {0x5E, 0x00},                           /* stop mode                 */
        {0x5B, 0x00},                           /* no debounce               */
        {0x5C, 0x10}, {0x5D, 0x20},             /* 6 samples, 0.5 us, 1 ms   */
        {0x7B, 0x0B},                           /* auto-config on            */
        {0x7D, 201}, {0x7E, 131}, {0x7F, 181},  /* its limits for 3.3 V      */
    };
    uint8_t a = ADDR[c];
    uint8_t v[2] = {0};
    bool ok = wr(a, 0x80, 0x63);                /* soft reset */
    sleep_ms(1);
    ok = ok && rd(a, 0x5D, v, 1) && v[0] == 0x24;   /* reset value */
    for (size_t i = 0; i < count_of(cfg); i++)
    {
        ok = ok && wr(a, cfg[i][0], cfg[i][1]);
    }
    for (uint8_t e = 0; e < 12; e++)            /* thresholds out of reach */
    {
        ok = ok && wr(a, 0x41 + 2 * e, 255) && wr(a, 0x42 + 2 * e, 255);
    }
    ok = ok && wr(a, 0x5E, 0x40 | N_ELE[c]);    /* run, chip baseline off */
    sleep_ms(30);                               /* first filtered results */
    ok = ok && rd(a, 0x00, v, 2);               /* clears a pending IRQ   */
    for (int e = 0; e < N_ELE[c]; e++)
    {
        zones[12 * c + e] = (zone_t){0};
    }
    return ok;
}

void touch_raw_init(void)
{
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);        /* external 2.2 k pull-ups */
    gpio_set_function(5, GPIO_FUNC_I2C);
    for (int c = 0; c < 3; c++)
    {
        online[c] = chip_init(c);
        touch_errors[c] += online[c] ? 0u : 1u;
    }
}

uint32_t touch_raw_scan(void)
{
    uint32_t mask = 0;
    for (int c = 0; c < 3; c++)
    {
        if (!online[c])                         /* its zones read 0 */
        {
            if (++offline_scans[c] >= RETRY_SCANS)
            {
                offline_scans[c] = 0;
                online[c] = chip_init(c);
            }
            continue;
        }
        uint8_t r[24];                          /* 0x04..: 2 bytes per ELE */
        if (!rd(ADDR[c], 0x04, r, 2u * N_ELE[c]))
        {
            touch_errors[c]++;
            online[c] = false;
            continue;
        }
        for (int e = 0; e < N_ELE[c]; e++)
        {
            int z = 12 * c + e;
            if (zone_is_dead(z))
            {
                continue;                       /* stays 0, not copied */
            }
            zone_update(&zones[z], r[2 * e] | ((r[2 * e + 1] & 0x03) << 8));
            mask |= zones[z].touched ? (1u << z) : 0u;
        }
    }
    return mask;
}

#endif /* HOST_TEST */
