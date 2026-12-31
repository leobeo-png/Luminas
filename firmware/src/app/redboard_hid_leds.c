/**
 * @file    redboard_hid_leds.c
 * @brief   RedBoard light reports -> 93-byte frame. Contract: redboard_hid.h
 *
 * Pure logic, no pico-sdk includes. `buf` never contains the report ID.
 */
#include <string.h>

#include "app/lzfx.h"
#include "app/redboard_hid.h"
#include "svc/leds.h"

/* Last complete host frame, BRG order. It must survive between calls: the
 * DLL only sends the half that changed. */
static uint8_t frame[LEDS_BRG_BYTES];

bool redboard_hid_on_led_report(uint8_t report_id, const uint8_t *buf,
                                size_t len, uint32_t now_us)
{
    switch (report_id)
    {
        case REDBOARD_REPORT_ID_LED_A:
            /* TODO 48 bytes = frame bytes 0..47
             *   1. wrong length (REDBOARD_LED_A_LEN)? return false
             *   2. copy the bytes to the right place in `frame`
             *   3. leds_set_brg(frame, sizeof frame, now_us); return true */

             if(len != REDBOARD_LED_A_LEN) {
                return false;
             }
             memcpy(&frame[0], buf, REDBOARD_LED_A_LEN);
             leds_set_brg(frame, sizeof frame, now_us);
            return true;

        case REDBOARD_REPORT_ID_LED_B:
            /* 48 bytes, but only the first 45 are used
             * (REDBOARD_LED_B_USED). They are frame bytes 48..92. */
            if(len != REDBOARD_LED_B_LEN) {
                return false;
            }
            memcpy(&frame[REDBOARD_LED_A_LEN], buf, REDBOARD_LED_B_USED);
            leds_set_brg(frame, sizeof frame, now_us);
            return true;

        case REDBOARD_REPORT_ID_AIR_LED:
            return len >= REDBOARD_AIR_LED_LEN;     /* no tower LEDs */

        case REDBOARD_REPORT_ID_LED_LZFX:
        {
            /* buf[0] = compressed length, buf[1..] = LZFX data */
            uint8_t tmp[LEDS_BRG_BYTES];
            if (len != REDBOARD_LZFX_REPORT_LEN || buf[0] == 0u
                || buf[0] > REDBOARD_LZFX_MAX_DATA
                || lzfx_unpack(&buf[1], buf[0], tmp, sizeof tmp)
                       != (int)sizeof tmp)
            {
                return false;                       /* keep the old frame */
            }
            memcpy(frame, tmp, sizeof frame);
            leds_set_brg(frame, sizeof frame, now_us);
            return true;
        }

        default:
            return false;
    }
}
