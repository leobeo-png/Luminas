#ifndef AIR_H
#define AIR_H

#include <stdint.h>

#define AIR_N_BEAMS 6

void air_init(void);
int air_measure(uint32_t beam);
void air_calibrate(void);
void air_update(uint32_t now);
uint32_t air_mask(void);

#endif