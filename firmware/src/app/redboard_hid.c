/**
 * @file    redboard_hid.c
 * @brief   RedBoard input report. Contract: redboard_hid.h
 *
 * Pure logic, no pico-sdk includes, so it can be unit-tested on the host.
 */
#include "app/redboard_hid.h"

uint16_t redboard_air_to_buttons(uint8_t air_mask)
{
    /* TODO (yours):
     *   air bit 0 (beam 1)    -> button bit 3
     *   air bits 1..3 (2..4)  -> button bits 0..2
     *   air bits 4..5 (5..6)  -> button bits 4..5
     *   air bits 6..7 ignored */
    uint16_t out = 0;
    out |= (uint16_t)((air_mask & 0x01u) << 3); 
    out |= (uint16_t)((air_mask & 0x0Eu) >> 1);
    out |= (uint16_t)((air_mask & 0x30u));
    return out;
}

void redboard_hid_build(redboard_input_report_t *r, uint32_t slider_mask,
                        uint8_t air_mask)
{
    r->report_id = REDBOARD_REPORT_ID_INPUT;
    r->buttons = redboard_air_to_buttons(air_mask);
    r->hat = REDBOARD_HAT_NEUTRAL;
    r->slider = slider_mask ^ REDBOARD_SLIDER_XOR;
    r->vendor = 0;
}
