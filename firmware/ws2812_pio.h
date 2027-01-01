/* WS2812B output with PIO0 and DMA: no CPU time while a frame is sent.
 * 31 LEDs x 24 bits x 1.3 us = 0.97 ms, then 300 us low to latch. */
#ifndef WS2812_PIO_H
#define WS2812_PIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief  Load the PIO program, claim SM and a DMA channel.
 * @param  pin     data pin (PIN_LED_DATA).
 * @param  n_leds  number of LEDs in the chain (<= 64).
 * @return true on success; false if no SM/DMA channel is free.
 */
bool ws2812_pio_init(uint8_t pin, size_t n_leds);

/**
 * @brief  Start a DMA transfer of one frame.
 * @param  grb  n_leds words, each 0x00GGRRBB << 8 (MSB first on the wire).
 *              Buffer must stay valid until ws2812_pio_busy() is false.
 * @return true if started; false if the previous frame (incl. reset latch)
 *         has not finished.
 * @note   Brightness and current limiting are applied before this call
 *         (leds.c); this module sends what it is given.
 */
bool ws2812_pio_show(const uint32_t *grb, size_t n_leds);

/** @brief true while DMA runs or the reset latch time has not elapsed. */
bool ws2812_pio_busy(void);

#endif /* WS2812_PIO_H */
