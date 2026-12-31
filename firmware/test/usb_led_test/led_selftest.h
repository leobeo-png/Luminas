#ifndef LED_SELFTEST_H
#define LED_SELFTEST_H
#include <stdint.h>
typedef void (*selftest_print_t)(const char *name, int ok);
/* Runs all checks, returns the number of failures. Resets the LED module:
 * call leds_init() afterwards. */
uint32_t led_selftest(selftest_print_t print);
#endif
