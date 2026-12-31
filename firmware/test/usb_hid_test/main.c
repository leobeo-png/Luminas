/* Luminas: USB HID test, step 1.
 * Enumerates as a RedBoard-compatible controller and sends one fake touch
 * that walks over the 32 zones. No touch or LED hardware is used.
 * COM port: self-test result, once per second status, 'b' = reboot to BOOTSEL. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/bootrom.h"
#include "pico/stdlib.h"
#include "tusb.h"

#include "app/redboard_hid.h"

#define STEP_US     250000u     /* fake touch moves every 250 ms */
#define STATUS_US   1000000u

static redboard_input_report_t report;
static uint32_t n_sent, n_get_report, n_light_reports;
static uint8_t  last_light_id;

/* Game cell for a pad on the board. chuniio.h numbers the cells from the
 * RIGHT: cell 0 = top right, 1 = bottom right, 30 = top left, 31 = bottom
 * left. Luminas zone 0 = top left, 1 = bottom left. */
static uint32_t zone_to_cell(uint32_t zone)
{
    return 30u - 2u * (zone / 2u) + (zone % 2u);
}

static void cdc_printf(const char *fmt, ...)
{
    char s[128];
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

/* ---- Self-test of redboard_hid.c ---------------------------------------- */

static const struct
{
    const char *name;
    uint32_t slider;
    uint8_t  air;
    uint8_t  expect[9];
} VEC[] =
{
    {"idle",           0u,          0x00, {1, 0x00, 0, 8, 0x80, 0x80, 0x80, 0x80, 0}},
    {"cell 0",         1u << 0,     0x00, {1, 0x00, 0, 8, 0x81, 0x80, 0x80, 0x80, 0}},
    {"cell 31",        1u << 31,    0x00, {1, 0x00, 0, 8, 0x80, 0x80, 0x80, 0x00, 0}},
    {"all cells",      0xFFFFFFFFu, 0x00, {1, 0x00, 0, 8, 0x7F, 0x7F, 0x7F, 0x7F, 0}},
    {"air beam 1",     0u,          0x01, {1, 0x08, 0, 8, 0x80, 0x80, 0x80, 0x80, 0}},
    {"air beam 2",     0u,          0x02, {1, 0x01, 0, 8, 0x80, 0x80, 0x80, 0x80, 0}},
    {"air beam 5",     0u,          0x10, {1, 0x10, 0, 8, 0x80, 0x80, 0x80, 0x80, 0}},
    {"air extra bits", 0u,          0xC0, {1, 0x00, 0, 8, 0x80, 0x80, 0x80, 0x80, 0}},
};

static uint32_t self_test(bool print)
{
    uint32_t failed = 0;
    for (size_t i = 0; i < count_of(VEC); i++)
    {
        redboard_input_report_t r;
        memset(&r, 0xEE, sizeof r);             /* catches fields left unset */
        redboard_hid_build(&r, VEC[i].slider, VEC[i].air);
        bool ok = memcmp(&r, VEC[i].expect, sizeof r) == 0;
        failed += ok ? 0u : 1u;
        if (print)
        {
            const uint8_t *b = (const uint8_t *)&r;
            cdc_printf("%-15s %s ", VEC[i].name, ok ? "PASS" : "FAIL");
            for (size_t k = 0; !ok && k < sizeof r; k++)
            {
                cdc_printf("%02X%s", b[k], b[k] == VEC[i].expect[k] ? " " : "! ");
            }
            cdc_printf("\r\n");
        }
    }
    return failed;
}

/* ---- TinyUSB callbacks --------------------------------------------------- */

/* The RedBoard DLL uses ReadFile (interrupt IN), but Windows tools may ask
 * over the control pipe. TinyUSB has already written the report ID. */
uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t type, uint8_t *buffer,
                               uint16_t reqlen)
{
    const uint16_t len = sizeof report - 1;
    if (instance != REDBOARD_INTERFACE_INPUT || type != HID_REPORT_TYPE_INPUT
        || report_id != REDBOARD_REPORT_ID_INPUT || reqlen < len)
    {
        return 0;                               /* STALL */
    }
    n_get_report++;
    memcpy(buffer, (const uint8_t *)&report + 1, len);
    return len;
}

/* Step 1 only counts light reports; step 3 will parse them. */
void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t type, uint8_t const *buffer,
                           uint16_t len)
{
    (void)type;
    (void)buffer;
    (void)len;
    if (instance == REDBOARD_INTERFACE_LIGHTS)
    {
        n_light_reports++;
        last_light_id = report_id;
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

    tud_init(0);

    uint32_t zone = 0;
    uint32_t t_step = time_us_32();
    uint32_t t_status = t_step;
    uint32_t sent_before = 0;
    bool     was_connected = false;

    while (true)
    {
        tud_task();
        uint32_t now = time_us_32();

        if (now - t_step >= STEP_US)
        {
            t_step += STEP_US;
            zone = (zone + 1u) % 32u;
        }

        /* Free once per 1 ms frame, as soon as the host took the last one */
        if (tud_hid_n_ready(REDBOARD_INTERFACE_INPUT))
        {
            redboard_hid_build(&report, 1u << zone_to_cell(zone), 0);
            if (tud_hid_n_report(REDBOARD_INTERFACE_INPUT,
                                 REDBOARD_REPORT_ID_INPUT,
                                 (const uint8_t *)&report + 1,
                                 sizeof report - 1))
            {
                n_sent++;
            }
        }

        bool connected = tud_cdc_connected();
        if (connected && !was_connected)
        {
            cdc_printf("\r\nLuminas USB HID test\r\n");
            (void)self_test(true);
        }
        was_connected = connected;

        if (now - t_status >= STATUS_US)
        {
            t_status += STATUS_US;
            uint32_t failed = self_test(false);
            cdc_printf("zone %2lu  reports/s %4lu  get %lu  lights %lu (last ID %u)  self-test %s\r\n",
                       (unsigned long)zone, (unsigned long)(n_sent - sent_before),
                       (unsigned long)n_get_report, (unsigned long)n_light_reports,
                       last_light_id, failed ? "FAIL" : "PASS");
            sent_before = n_sent;
        }

        if (tud_cdc_available() && tud_cdc_read_char() == 'b')
        {
            reset_usb_boot(0, 0);
        }
    }
}
