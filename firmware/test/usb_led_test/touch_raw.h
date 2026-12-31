/* Bring-up touch reader for rev A. Test code: replaced later by
 * hal/i2c_bus + drv/mpr121 + svc/touch. */
#ifndef TOUCH_RAW_H
#define TOUCH_RAW_H

#include <stdbool.h>
#include <stdint.h>

#define N_ZONES     32

/* Counts below baseline, from measurements on bare rev A pads (31 Dec 2026):
 *   untouched <= 7, neighbour of a touched pad <= 12,
 *   zone 2 while the dead pad below it is held <= 23,
 *   weakest real touch 221, firm touch 440..500.
 * Must be measured again with the acrylic on. */
#define TH_TOUCH    100
#define TH_RELEASE  60

typedef struct
{
    int32_t base;           /* baseline, 10 fractional bits */
    int16_t delta;          /* baseline - reading           */
    bool    touched;
    bool    valid;          /* baseline initialised         */
} zone_t;

/* One new reading (0..1023) for one zone. Pure logic, host-testable. */
void zone_update(zone_t *z, int filt);

/* Zones without a working electrode on rev A (DEF-01) */
bool zone_is_dead(int zone);

extern zone_t zones[N_ZONES];
extern volatile uint32_t touch_errors[3];   /* I2C errors per chip */

void     touch_raw_init(void);
uint32_t touch_raw_scan(void);              /* bit n = zone n touched */

#endif
