/* Checks for redboard_hid_leds.c, lzfx.c and leds.c. Runs on the target at
 * start-up; no pico-sdk includes, so it also runs on the host. */
#include "led_selftest.h"

#include <string.h>

#include "app/redboard_hid.h"
#include "svc/leds.h"

#define T0          1000u
#define GRB(r, g, b) ((((uint32_t)(g) << 16) | ((uint32_t)(r) << 8) | (uint32_t)(b)) << 8)

static const leds_config_t CFG =
{
    .ma_per_channel_x10 = 120, .allowance_ma = 313, .max_pct = 100,
    .host_timeout_us = 1000000
};

/* 93 bytes: byte i = (i / 12) * 16, compressed with the DLL's own encoder */
static const uint8_t LZFX_VEC[] = {
#include "lzfx_vector.inc"
};

static uint32_t failed;
static selftest_print_t print_cb;
static uint32_t out[LEDS_N];

static void check(const char *name, bool ok)
{
    failed += ok ? 0u : 1u;
    if (print_cb)
    {
        print_cb(name, ok);
    }
}

static bool send(uint8_t id, const uint8_t *buf, size_t len)
{
    return redboard_hid_on_led_report(id, buf, len, T0);
}

static void black(uint8_t *buf)
{
    memset(buf, 0, 64);
    (void)send(REDBOARD_REPORT_ID_LED_A, buf, REDBOARD_LED_A_LEN);
    (void)send(REDBOARD_REPORT_ID_LED_B, buf, REDBOARD_LED_B_LEN);
}

uint32_t led_selftest(selftest_print_t print)
{
    uint8_t buf[64];
    bool ok;

    failed = 0;
    print_cb = print;
    leds_init(&CFG);

    /* Host LED 0 = rightmost = board LED 30. Bytes are B, R, G. */
    black(buf);
    buf[0] = 10; buf[1] = 20; buf[2] = 30;
    ok = send(REDBOARD_REPORT_ID_LED_A, buf, REDBOARD_LED_A_LEN);
    leds_build_frame(0, T0, out);
    check("report 4: host LED 0 -> rightmost", ok && out[30] == GRB(20, 30, 10));

    memset(buf, 0, sizeof buf);
    buf[42] = 40; buf[43] = 50; buf[44] = 60;       /* host LED 30 */
    buf[45] = buf[46] = buf[47] = 99;               /* padding: ignore it */
    ok = send(REDBOARD_REPORT_ID_LED_B, buf, REDBOARD_LED_B_LEN);
    leds_build_frame(0, T0, out);
    check("report 5: host LED 30 -> leftmost", ok && out[0] == GRB(50, 60, 40));
    check("report 5 keeps the data of report 4", out[30] == GRB(20, 30, 10));

    ok = send(REDBOARD_REPORT_ID_LED_A, buf, REDBOARD_LED_A_LEN - 1u)
         || send(REDBOARD_REPORT_ID_LED_B, buf, REDBOARD_LED_B_LEN - 1u);
    leds_build_frame(0, T0, out);
    check("wrong length is rejected", !ok && out[30] == GRB(20, 30, 10));

    /* Limiter */
    black(buf);
    memset(buf, 255, 3);
    (void)send(REDBOARD_REPORT_ID_LED_A, buf, REDBOARD_LED_A_LEN);
    leds_build_frame(0, T0, out);
    check("limiter: one white LED is not dimmed", out[30] == GRB(255, 255, 255));

    memset(buf, 255, sizeof buf);
    (void)send(REDBOARD_REPORT_ID_LED_A, buf, REDBOARD_LED_A_LEN);
    (void)send(REDBOARD_REPORT_ID_LED_B, buf, REDBOARD_LED_B_LEN);
    leds_build_frame(0, T0, out);
    uint32_t ma = leds_estimate_ma();
    check("limiter: all white stays <= 313 mA", ma <= 313u);
    check("limiter: all white uses the budget", ma >= 300u);

    /* Already implemented: compressed report, tower report, unknown ID */
    memset(buf, 0, sizeof buf);
    buf[0] = sizeof LZFX_VEC;
    memcpy(&buf[1], LZFX_VEC, sizeof LZFX_VEC);
    ok = send(REDBOARD_REPORT_ID_LED_LZFX, buf, REDBOARD_LZFX_REPORT_LEN);
    leds_build_frame(0, T0, out);
    check("report 0x0B: decompressed frame", ok && out[30] == 0u && out[0] == GRB(112, 112, 112));
    buf[0] = sizeof LZFX_VEC - 1u;
    check("report 0x0B: truncated data rejected",
          !send(REDBOARD_REPORT_ID_LED_LZFX, buf, REDBOARD_LZFX_REPORT_LEN));
    check("report 6 accepted, unknown ID rejected",
          send(REDBOARD_REPORT_ID_AIR_LED, buf, REDBOARD_AIR_LED_LEN) && !send(0x42, buf, 48));
    black(buf);         /* leave no test colours in the frame buffer */
    return failed;
}
