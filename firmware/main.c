/* Luminas firmware, rev A.
 *
 * Core 1 reads the touch pads, nothing else.
 * Core 0 runs USB (game input, lights, COM port) and the LEDs.
 *
 * The LEDs show the game's colours. Without colours from the PC for 1 s they
 * light up under your fingers.
 *
 * COM port: status once per second. Keys:
 *   '+' / '-' brightness, 't' touch log on/off, 'b' reboot to BOOTSEL. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "hardware/adc.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "tusb.h"

#include "leds.h"
#include "pins.h"
#include "redboard_hid.h"
#include "touch.h"
#include "ws2812_pio.h"
#include "air.h"

#define STATUS_US       1000000u
#define LED_PERIOD_US   8000u       /* 125 frames/s (SR-P-07: >= 60)      */
#define MIN_5V_MV       4300u       /* below this the LEDs are switched off */
#define START_PCT       30u         /* brightness after power-up          */
#define WATCHDOG_MS     500

static const leds_config_t LED_CFG =
{
    .ma_per_channel_x10 = 120,      /* 12 mA, datasheet typical, not measured */
    .allowance_ma = 313,            /* power budget, SR-E-01 */
    .max_pct = 100,
    .host_timeout_us = 1000000      /* SR-F-07 */
};

/* ---- Core 1: touch -------------------------------------------------------- */

/* Written by core 1 only, read by core 0. One aligned 32-bit access is atomic
 * on the Cortex-M0+, so no lock is needed. */
static volatile uint32_t shared_zone_mask;
static volatile uint32_t shared_scans;

static void core1_main(void)
{
    touch_init();
    while (true)
    {
        shared_zone_mask = touch_scan();
        shared_scans++;
    }
}

/* ---- COM port ------------------------------------------------------------- */

/* Never blocks: if nobody reads the port, the text is dropped. */
static void cdc_printf(const char *fmt, ...)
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
    if (n > 0 && tud_cdc_connected() && tud_cdc_write_available() >= (uint32_t)n)
    {
        tud_cdc_write(s, (uint32_t)n);
        tud_cdc_write_flush();
    }
}

static void print_touches(uint32_t mask)
{
    char   s[140] = "";
    size_t n = 0;
    for (uint32_t z = 0; z < TOUCH_N_ZONES && n < sizeof s - 16; z++)
    {
        if ((mask >> z) & 1u)
        {
            n += (size_t)snprintf(s + n, sizeof s - n, " %s%lu=%d",
                                  (z % 2u) ? "bot" : "top",
                                  (unsigned long)(z / 2u + 1u),
                                  touch_zones[z].delta);
        }
    }
    cdc_printf("touch:%s\r\n", n ? s : " -");
}

/* ---- USB: game input and lights ------------------------------------------- */

static redboard_input_report_t report;
static uint32_t n_sent;
static uint32_t n_light_ok, n_light_bad;

/* Sends the next report as soon as the PC has fetched the last one (1 kHz).
 * TinyUSB adds the report ID itself, so we pass the bytes after it. */
static void send_input_report(uint32_t zone_mask)
{
    if (!tud_hid_n_ready(REDBOARD_INTERFACE_INPUT))
    {
        return;
    }
    redboard_hid_build(&report, zones_to_cells(zone_mask), (uint8_t)air_mask());  
    if (tud_hid_n_report(REDBOARD_INTERFACE_INPUT, REDBOARD_REPORT_ID_INPUT,
                         (const uint8_t *)&report + 1, sizeof report - 1))
    {
        n_sent++;
    }
}

/* TinyUSB callback: the PC asks for a report over the control pipe. The game
 * DLL doesn't do this, but Windows may. */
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

/* TinyUSB callback: a light report from the game. The report ID has already
 * been removed from the buffer. */
void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t type, uint8_t const *buffer,
                           uint16_t len)
{
    (void)type;
    if (instance != REDBOARD_INTERFACE_LIGHTS)
    {
        return;
    }
    if (redboard_hid_on_led_report(report_id, buffer, len, time_us_32()))
    {
        n_light_ok++;
    }
    else
    {
        n_light_bad++;
    }
}

/* ---- LEDs and 5V_SW ------------------------------------------------------- */

static bool    leds_on;
static uint8_t brightness = START_PCT;

static void leds_start(void)
{
    leds_init(&LED_CFG);
    leds_set_brightness_pct(brightness);
    adc_init();
    adc_gpio_init(PIN_V5SW_SENSE);
    adc_select_input(ADC_CH_V5SW_SENSE);
    leds_on = ws2812_pio_init(PIN_LED_DATA, LEDS_N);
    gpio_put(PIN_LED_5V_EN, 1);                 /* soft start, about 5 ms */
    sleep_ms(50);
}

static void leds_update(uint32_t zone_mask, uint32_t now)
{
    static uint32_t frame[2][LEDS_N];           /* DMA reads one, we build one */
    static uint32_t cur, t_last;

    if (!leds_on || now - t_last < LED_PERIOD_US || ws2812_pio_busy())
    {
        return;
    }
    t_last = now;
    leds_build_frame(zone_mask, now, frame[cur]);
    if (ws2812_pio_show(frame[cur], LEDS_N))
    {
        cur ^= 1u;
    }
}

static uint32_t v5sw_mv(void)
{
    uint32_t sum = 0;
    adc_select_input(ADC_CH_V5SW_SENSE);
    for (int i = 0; i < 16; i++)
    {
        sum += adc_read();
    }
    return sum * 2u * 3300u / (16u * 4096u);    /* 100k/100k divider */
}

/* ---- Status and keys ------------------------------------------------------ */

static void status_update(uint32_t now)
{
    static uint32_t t_last, sent_before, scans_before;

    if (now - t_last < STATUS_US)
    {
        return;
    }
    t_last += STATUS_US;

    uint32_t mv = v5sw_mv();
    if (leds_on && mv < MIN_5V_MV)
    {
        leds_on = false;
        gpio_put(PIN_LED_5V_EN, 0);
    }
    uint32_t scans = shared_scans;
    cdc_printf("reports/s %lu  scans/s %lu  I2C errors %lu/%lu/%lu\r\n",
               (unsigned long)(n_sent - sent_before),
               (unsigned long)(scans - scans_before),
               (unsigned long)touch_errors[0], (unsigned long)touch_errors[1],
               (unsigned long)touch_errors[2]);
    cdc_printf("LEDs: %s, %u%%, est. %lu mA, 5V_SW %lu mV%s, light reports ok %lu bad %lu\r\n",
               leds_host_active(now) ? "game" : "local", brightness,
               (unsigned long)leds_estimate_ma(), (unsigned long)mv,
               leds_on ? "" : " LEDS SWITCHED OFF",
               (unsigned long)n_light_ok, (unsigned long)n_light_bad);
    sent_before = n_sent;
    scans_before = scans;
}

static bool log_touch = true;


// testing
static void print_deltas(void) 
{
    for (uint32_t col = 0; col < 16; col++) {
        uint32_t top = col * 2u;
        uint32_t bottom = top + 1u ;
        cdc_printf("col %2lu  top %4d  bot %4d\r\n", (unsigned long)(col + 1u), touch_zones[top].delta, touch_zones[bottom].delta);
    }
}

static void print_air(void) 
{
    for (uint32_t beam = 0; beam < AIR_N_BEAMS; beam++)
    {
        cdc_printf("beam %lu  signal %4d  %s\r\n", (unsigned long)(beam + 1u), air_measure(beam), ((air_mask() >> beam) & 1u) ? "blocked" : "free");
    }
}


static void handle_key(void)
{
    if (!tud_cdc_available())
    {
        return;
    }
    switch (tud_cdc_read_char())
    {
        case '+': brightness = (uint8_t)(brightness < 90u ? brightness + 10u : 100u); break;
        case '-': brightness = (uint8_t)(brightness > 20u ? brightness - 10u : 10u);  break;
        case 't': log_touch = !log_touch; break;
        case 'b': watchdog_disable(); reset_usb_boot(0, 0); break;
        case 'd': print_deltas(); break;
        case 'a': print_air(); break;
        case 'c': air_calibrate(); break;
        default: break;
    }
    leds_set_brightness_pct(brightness);
}

static void watchdog_feed(void)
{
    static uint32_t last_scans;
    uint32_t scans = shared_scans;

    if (scans != last_scans)
    {
        last_scans = scans;
        watchdog_update();
    }
}


/* ---- Main ----------------------------------------------------------------- */

int main(void)
{
    /* First of all: IR, 5V_SW and LED data off */
    const uint off[] = {PIN_IR_EN, PIN_LED_5V_EN, PIN_LED_DATA};
    for (size_t i = 0; i < count_of(off); i++)
    {
        gpio_init(off[i]);
        gpio_put(off[i], 0);
        gpio_set_dir(off[i], GPIO_OUT);
    }

    leds_start();
    air_init();
    air_calibrate();
    tud_init(0);
    multicore_launch_core1(core1_main);

    watchdog_enable(WATCHDOG_MS, true);
    uint32_t logged = 0;
    while (true)
    {
        tud_task();
        uint32_t now = time_us_32();
        uint32_t mask = shared_zone_mask;

        air_update(now);
        send_input_report(mask);
        leds_update(mask, now);
        if (mask != logged)
        {
            logged = mask;
            if (log_touch)
            {
                print_touches(mask);
            }
        }
        status_update(now);
        handle_key();
        watchdog_feed();
    }
}
