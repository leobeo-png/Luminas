/* 32 touch zones on three MPR121 chips.
 *
 * Zone = 12 * chip + electrode. Even zone = top row, odd zone = bottom row,
 * column = zone / 2, counted from the left.
 *
 * DEF-01 (rev A footprint error): electrodes 3 and 7 of every chip are dead,
 * so 26 of 32 zones work. The chip's IRQ output is wired to a touch pad, so
 * the chip must never report a touch itself: we poll, and the baseline and
 * thresholds are handled here instead of in the chip. */
#ifndef TOUCH_H
#define TOUCH_H

#include <stdbool.h>
#include <stdint.h>

#define TOUCH_N_CHIPS   3
#define TOUCH_N_ZONES   32

/* Counts below baseline, measured on bare rev A pads (31 Dec 2026):
 *   untouched <= 7, other zones during a touch <= 23,
 *   weakest real touch 221, firm touch 440..500.
 * Must be measured again with the acrylic on. */
#define TH_TOUCH        100
#define TH_RELEASE      60

typedef struct
{
    int32_t base;           /* baseline, 10 fractional bits */
    int16_t delta;          /* baseline - reading           */
    bool    touched;
    bool    valid;          /* baseline initialised         */
} zone_t;

extern zone_t            touch_zones[TOUCH_N_ZONES];
extern volatile uint32_t touch_errors[TOUCH_N_CHIPS];   /* failed inits and reads */

/* Hardware part. Call both from core 1 only. */
void     touch_init(void);
uint32_t touch_scan(void);              /* bit n = zone n touched */

/* Pure logic, also runs on the PC. */
void     zone_update(zone_t *z, int reading);   /* one new reading, 0..1023 */
bool     zone_is_dead(int zone);                /* DEF-01 */
uint32_t zones_to_cells(uint32_t zone_mask);    /* game's slider cells */

#endif
