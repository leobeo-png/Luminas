/**
 * @file    ws2812_pio.c
 * @brief   WS2812B output via PIO0 + DMA. Contract: ws2812_pio.h
 */
#include "hal/ws2812_pio.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "pico/time.h"

#include "ws2812b.pio.h"

#define PIO_CLK_HZ      10000000.0f /* 100 ns per PIO cycle, 1.3 us per bit */
#define LED_TIME_US     32u         /* 24 x 1.3 us, rounded up              */
#define RESET_US        300u        /* > 280 us, WS2812B-4020-V6            */

static int      dma_ch = -1;
static uint32_t t_start;
static uint32_t frame_us;

bool ws2812_pio_init(uint8_t pin, size_t n_leds)
{
    PIO pio = pio0;
    int sm = pio_claim_unused_sm(pio, false);
    if (n_leds > 64u || sm < 0 || !pio_can_add_program(pio, &ws2812b_program))
    {
        return false;
    }
    dma_ch = dma_claim_unused_channel(false);
    if (dma_ch < 0)
    {
        return false;
    }

    uint offset = (uint)pio_add_program(pio, &ws2812b_program);
    pio_sm_config c = ws2812b_program_get_default_config(offset);
    sm_config_set_sideset_pins(&c, pin);
    sm_config_set_out_shift(&c, false, true, 24);   /* MSB first, autopull */
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / PIO_CLK_HZ);
    pio_gpio_init(pio, pin);
    pio_sm_set_consecutive_pindirs(pio, (uint)sm, pin, 1, true);
    pio_sm_init(pio, (uint)sm, offset, &c);
    pio_sm_set_enabled(pio, (uint)sm, true);

    dma_channel_config d = dma_channel_get_default_config((uint)dma_ch);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_read_increment(&d, true);
    channel_config_set_write_increment(&d, false);
    channel_config_set_dreq(&d, pio_get_dreq(pio, (uint)sm, true));
    dma_channel_configure((uint)dma_ch, &d, &pio->txf[sm], NULL, 0, false);

    t_start = time_us_32();
    frame_us = RESET_US;
    return true;
}

bool ws2812_pio_busy(void)
{
    return dma_ch >= 0
           && (dma_channel_is_busy((uint)dma_ch)
               || (time_us_32() - t_start) < frame_us);
}

bool ws2812_pio_show(const uint32_t *grb, size_t n_leds)
{
    if (dma_ch < 0 || ws2812_pio_busy())
    {
        return false;
    }
    /* The last words still sit in the PIO FIFO when the DMA is done, so the
     * end of the frame is taken from the time it needs on the wire. */
    t_start = time_us_32();
    frame_us = (uint32_t)n_leds * LED_TIME_US + RESET_US;
    dma_channel_transfer_from_buffer_now((uint)dma_ch, grb, (uint32_t)n_leds);
    return true;
}
