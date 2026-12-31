/**
 * @file    leds.c
 * @brief   LED frame builder and current limiter. Contract: leds.h
 *
 * Pure logic, no pico-sdk includes.
 */
#include <string.h>

#include "svc/leds.h"

#define SCALE_ONE   256u        /* scale factor 1.0 */

typedef struct { uint8_t r, g, b; } rgb_t;

static leds_config_t cfg;
static uint8_t  host_brg[LEDS_BRG_BYTES];
static uint32_t host_time_us;
static bool     host_seen;
static uint8_t  brightness_pct;
static uint32_t last_ma;

/* Estimated current in mA for the sum of all R+G+B values of a frame.
 * 255 on one channel = ma_per_channel_x10 / 10 mA. */
static uint32_t sum_to_ma(uint32_t sum)
{
    return sum * cfg.ma_per_channel_x10 / 2550u;
}

/**
 * How much a frame must be dimmed to stay within cfg.allowance_ma.
 * @param  sum  sum of all R+G+B values of the frame
 * @return SCALE_ONE (256) = leave unchanged, 128 = half brightness, ...
 */
static uint32_t limit_scale(uint32_t sum)
{
    /*   1. ma = sum_to_ma(sum)
     *   2. within the allowance: return SCALE_ONE
     *   3. otherwise return the fraction allowance / ma, in 1/256 steps.
     *      Integer maths: multiply before you divide.
     *
     * Until then every frame gets a fixed 27 %. That is safe even for all
     * LEDs white, but needlessly dark for normal frames. */
    uint32_t ma = sum_to_ma(sum);
    if (ma <= cfg.allowance_ma) {
        return SCALE_ONE;
    }
    return SCALE_ONE * cfg.allowance_ma / ma;
}

void leds_init(const leds_config_t *config)
{
    cfg = *config;
    memset(host_brg, 0, sizeof host_brg);
    host_seen = false;
    last_ma = 0;
    leds_set_brightness_pct(cfg.max_pct);
}

void leds_set_brg(const uint8_t *brg, size_t len, uint32_t now_us)
{
    if (len == LEDS_BRG_BYTES)
    {
        memcpy(host_brg, brg, LEDS_BRG_BYTES);
        host_time_us = now_us;
        host_seen = true;
    }
}

void leds_set_brightness_pct(uint8_t pct)
{
    if (pct > cfg.max_pct)
    {
        pct = cfg.max_pct;
    }
    if (pct < LEDS_MIN_PCT)
    {
        pct = LEDS_MIN_PCT;
    }
    brightness_pct = pct;
}

bool leds_host_active(uint32_t now_us)
{
    return host_seen && (now_us - host_time_us) < cfg.host_timeout_us;
}

/* Host frame. The host numbers the LEDs from the right, like the slider
 * cells; LED 0 of the board is the leftmost one (U5). */
static rgb_t host_colour(uint32_t led)
{
    const uint8_t *p = &host_brg[3u * (LEDS_N - 1u - led)];
    return (rgb_t){ .b = p[0], .r = p[1], .g = p[2] };
}

/* No host data: dim dividers, and a key lights up while touched. Even LEDs
 * are keys (column led / 2), odd LEDs are the dividers between them. */
static rgb_t local_colour(uint32_t led, uint32_t touch_mask)
{
    if (led % 2u != 0u)
    {
        return (rgb_t){ .r = 0, .g = 0, .b = 40 };
    }
    uint32_t col = led / 2u;
    bool top = (touch_mask >> (2u * col)) & 1u;
    bool bottom = (touch_mask >> (2u * col + 1u)) & 1u;
    if (top)
    {
        return (rgb_t){ .r = 0, .g = 255, .b = bottom ? 255 : 60 };
    }
    if (bottom)
    {
        return (rgb_t){ .r = 255, .g = 80, .b = 0 };
    }
    return (rgb_t){ 0, 0, 0 };
}

void leds_build_frame(uint32_t touch_mask, uint32_t now_us, uint32_t *grb_out)
{
    rgb_t    px[LEDS_N];
    uint32_t sum = 0;
    bool     host = leds_host_active(now_us);

    for (uint32_t i = 0; i < LEDS_N; i++)
    {
        rgb_t c = host ? host_colour(i) : local_colour(i, touch_mask);
        px[i].r = (uint8_t)((uint32_t)c.r * brightness_pct / 100u);
        px[i].g = (uint8_t)((uint32_t)c.g * brightness_pct / 100u);
        px[i].b = (uint8_t)((uint32_t)c.b * brightness_pct / 100u);
        sum += (uint32_t)px[i].r + px[i].g + px[i].b;
    }

    uint32_t scale = limit_scale(sum);
    if (scale > SCALE_ONE)
    {
        scale = SCALE_ONE;                  /* a limiter never brightens */
    }

    sum = 0;
    for (uint32_t i = 0; i < LEDS_N; i++)
    {
        uint32_t r = px[i].r * scale / SCALE_ONE;
        uint32_t g = px[i].g * scale / SCALE_ONE;
        uint32_t b = px[i].b * scale / SCALE_ONE;
        sum += r + g + b;
        grb_out[i] = ((g << 16) | (r << 8) | b) << 8;
    }
    last_ma = sum_to_ma(sum);
}

uint32_t leds_estimate_ma(void)
{
    return last_ma;
}
