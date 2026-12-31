/* Luminas: USB HID + real touch, step 2.
 * Core 1 scans the pads, core 0 runs USB and sends 1000 reports/s (D6).
 * COM port: status once per second and a line for every touch change.
 * 'b' = reboot to BOOTSEL. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "tusb.h"

#include "app/redboard_hid.h"
#include "touch_raw.h"

#define STATUS_US   1000000u

/* Written by core 1 only. Aligned 32-bit accesses are atomic on the M0+. */
static volatile uint32_t shared_zone_mask;
static volatile uint32_t shared_scans;

static redboard_input_report_t report;
static uint32_t n_sent;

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

static void cdc_printf(const char *fmt, ...)
{
    char s[160];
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
    }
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

/* Light reports: accepted and ignored until step 3 */
void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t type, uint8_t const *buffer,
                           uint16_t len)
{
    (void)instance;
    (void)report_id;
    (void)type;
    (void)buffer;
    (void)len;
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

    tud_init(0);
    multicore_launch_core1(core1_main);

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
            print_touches(mask);
        }

        if (now - t_status >= STATUS_US)
        {
            t_status += STATUS_US;
            uint32_t scans = shared_scans;
            cdc_printf("reports/s %lu  scans/s %lu  I2C errors %lu/%lu/%lu\r\n",
                       (unsigned long)(n_sent - sent_before),
                       (unsigned long)(scans - scans_before),
                       (unsigned long)touch_errors[0],
                       (unsigned long)touch_errors[1],
                       (unsigned long)touch_errors[2]);
            sent_before = n_sent;
            scans_before = scans;
        }

        if (tud_cdc_available() && tud_cdc_read_char() == 'b')
        {
            reset_usb_boot(0, 0);
        }
    }
}
