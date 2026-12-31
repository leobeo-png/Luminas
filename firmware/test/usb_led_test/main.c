/* Luminas: USB HID + real touch + LEDs over USB, step 3.
 * Core 1 scans the pads, core 0 runs USB and the LEDs (D6).
 * LEDs show the host's colours; without host data for 1 s they light up
 * under your fingers.
 * COM port: LED self-test at start, then status once per second.
 *   '+' / '-' brightness, 't' touch log on/off, 'b' reboot to BOOTSEL. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "hardware/adc.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "tusb.h"

#include "app/redboard_hid.h"
#include "board/luminas_pins.h"
#include "hal/ws2812_pio.h"
#include "led_selftest.h"
#include "svc/leds.h"
#include "touch_raw.h"

#define STATUS_US       1000000u
#define LED_PERIOD_US   8000u       /* 125 frames/s (SR-P-07: >= 60) */
#define MIN_5V_MV       4300u       /* below this the LEDs are switched off */
#define START_PCT       30u

static const leds_config_t LED_CFG =
{
    .ma_per_channel_x10 = 120,      /* 12 mA, datasheet typical */
    .allowance_ma = 313,            /* power budget, SR-E-01 */
    .max_pct = 100,
    .host_timeout_us = 1000000      /* SR-F-07 */
};

/* Written by core 1 only. Aligned 32-bit accesses are atomic on the M0+. */
static volatile uint32_t shared_zone_mask;
static volatile uint32_t shared_scans;

static redboard_input_report_t report;
static uint32_t n_sent;
static uint32_t n_light_ok, n_light_bad;

/* Game cell for a pad (layout comment in RedBoard's chuniio.h):
 * cell 0 = top right, 1 = bottom right, 30 = top left, 31 = bottom left. */
static uint32_t zones_to_cells(uint32_t zone_mask)
{
    uint32_t cells = 0;
    for (uint32_t z = 0; z < N_ZONES; z++)
    {
        if ((zone_mask >> z) & 1u)
        {
            cells |= 1u << (30u - 2u * (z / 2u) + (z % 2u));
        }
    }
    return cells;
}

static void core1_main(void)
{
    touch_raw_init();
    while (true)
    {
        shared_zone_mask = touch_raw_scan();
        shared_scans++;
    }
}

static bool cdc_printf(const char *fmt, ...)
{
    char s[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s, sizeof s, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof s - 1)
    {
        n = (int)sizeof s - 1;
    }
    /* Never blocks: if nobody reads the port, the text is dropped */
    if (n > 0 && tud_cdc_connected() && tud_cdc_write_available() >= (uint32_t)n)
    {
        tud_cdc_write(s, (uint32_t)n);
        tud_cdc_write_flush();
        return true;
    }
    return false;
}

/* ---- Self-test results, printed when the COM port is opened --------------- */

static struct { const char *name; int ok; } results[16];
static uint32_t n_results;

static void store_result(const char *name, int ok)
{
    if (n_results < count_of(results))
    {
        results[n_results].name = name;
        results[n_results].ok = ok;
        n_results++;
    }
}

/* ---- 5V_SW ---------------------------------------------------------------- */

static uint32_t v5sw_mv(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++)
    {
        sum += adc_read();
    }
    return sum * 2u * 3300u / (16u * 4096u);        /* 100k/100k divider */
}

static void print_touches(uint32_t mask)
{
    char s[140] = "";
    size_t n = 0;
    for (uint32_t z = 0; z < N_ZONES && n < sizeof s - 16; z++)
    {
        if ((mask >> z) & 1u)
        {
            n += (size_t)snprintf(s + n, sizeof s - n, " %s%lu=%d",
                                  (z % 2u) ? "bot" : "top",
                                  (unsigned long)(z / 2u + 1u), zones[z].delta);
        }
    }
    cdc_printf("touch:%s\r\n", n ? s : " -");
}

/* ---- TinyUSB callbacks --------------------------------------------------- */

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t type, uint8_t *buffer,
                               uint16_t reqlen)
{
    const uint16_t len = sizeof report - 1;
    if (instance != REDBOARD_INTERFACE_INPUT || type != HID_REPORT_TYPE_INPUT
        || report_id != REDBOARD_REPORT_ID_INPUT || reqlen < len)
    {
        return 0;
    }
    memcpy(buffer, (const uint8_t *)&report + 1, len);
    return len;
}

/* Light reports arrive over the control pipe. For those TinyUSB has already
 * removed the report ID from the buffer. */
void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t type, uint8_t const *buffer,
                           uint16_t len)
{
    (void)type;
    if (instance == REDBOARD_INTERFACE_LIGHTS)
    {
        if (redboard_hid_on_led_report(report_id, buffer, len, time_us_32()))
        {
            n_light_ok++;
        }
        else
        {
            n_light_bad++;
        }
    }
}

/* ---- Main ---------------------------------------------------------------- */

int main(void)
{
    const uint off[] = {13, 14, 15};            /* IR, 5V_SW, LED data low */
    for (size_t i = 0; i < count_of(off); i++)
    {
        gpio_init(off[i]);
        gpio_put(off[i], 0);
        gpio_set_dir(off[i], GPIO_OUT);
    }

    uint32_t failed = led_selftest(store_result);
    leds_init(&LED_CFG);
    uint8_t pct = START_PCT;
    leds_set_brightness_pct(pct);

    adc_init();
    adc_gpio_init(PIN_V5SW_SENSE);
    adc_select_input(ADC_CH_V5SW_SENSE);
    bool leds_on = ws2812_pio_init(PIN_LED_DATA, LEDS_N);
    gpio_put(PIN_LED_5V_EN, 1);                 /* soft start, about 5 ms */
    sleep_ms(50);

    tud_init(0);
    multicore_launch_core1(core1_main);

    static uint32_t frame[2][LEDS_N];           /* DMA reads one, we build one */
    uint32_t cur = 0, t_led = time_us_32(), printed = 0;
    bool log_touch = true;

    uint32_t t_status = time_us_32();
    uint32_t sent_before = 0, scans_before = 0, shown = 0;

    while (true)
    {
        tud_task();
        uint32_t now = time_us_32();
        uint32_t mask = shared_zone_mask;

        if (tud_hid_n_ready(REDBOARD_INTERFACE_INPUT))
        {
            redboard_hid_build(&report, zones_to_cells(mask), 0);
            if (tud_hid_n_report(REDBOARD_INTERFACE_INPUT,
                                 REDBOARD_REPORT_ID_INPUT,
                                 (const uint8_t *)&report + 1,
                                 sizeof report - 1))
            {
                n_sent++;
            }
        }

        if (mask != shown)
        {
            shown = mask;
            if (log_touch)
            {
                print_touches(mask);
            }
        }

        if (leds_on && now - t_led >= LED_PERIOD_US && !ws2812_pio_busy())
        {
            t_led = now;
            leds_build_frame(mask, now, frame[cur]);
            if (ws2812_pio_show(frame[cur], LEDS_N))
            {
                cur ^= 1u;
            }
        }

        if (!tud_cdc_connected())
        {
            printed = 0;
        }
        else if (printed < n_results)
        {
            if (cdc_printf("%s  %s\r\n", results[printed].ok ? "PASS" : "FAIL",
                           results[printed].name))
            {
                printed++;
            }
        }

        if (now - t_status >= STATUS_US)
        {
            t_status += STATUS_US;
            uint32_t scans = shared_scans;
            uint32_t mv = v5sw_mv();
            if (leds_on && mv < MIN_5V_MV)
            {
                leds_on = false;
                gpio_put(PIN_LED_5V_EN, 0);
            }
            cdc_printf("LEDs: %s, %u%%, est. %lu mA, 5V_SW %lu mV%s, reports ok %lu bad %lu, self-test %s\r\n",
                       leds_host_active(now) ? "host" : "local", pct,
                       (unsigned long)leds_estimate_ma(), (unsigned long)mv,
                       leds_on ? "" : " LEDS SWITCHED OFF",
                       (unsigned long)n_light_ok, (unsigned long)n_light_bad,
                       failed ? "FAIL" : "PASS");
            cdc_printf("reports/s %lu  scans/s %lu  I2C errors %lu/%lu/%lu\r\n",
                       (unsigned long)(n_sent - sent_before),
                       (unsigned long)(scans - scans_before),
                       (unsigned long)touch_errors[0],
                       (unsigned long)touch_errors[1],
                       (unsigned long)touch_errors[2]);
            sent_before = n_sent;
            scans_before = scans;
        }

        if (tud_cdc_available())
        {
            switch (tud_cdc_read_char())
            {
                case '+': pct = (uint8_t)(pct < 100u ? pct + 10u : 100u); break;
                case '-': pct = (uint8_t)(pct > 10u ? pct - 10u : 10u); break;
                case 't': log_touch = !log_touch; break;
                case 'b': reset_usb_boot(0, 0); break;
                default: break;
            }
            leds_set_brightness_pct(pct);
        }
    }
}
