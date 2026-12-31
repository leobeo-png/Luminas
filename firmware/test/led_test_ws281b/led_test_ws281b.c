/* Luminas rev A bring-up: 5V_SW soft start + 31x WS2812B-4020.
 * Test code only. Brightness is fixed low; no current limiter yet. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "ws2812b.pio.h"

#define PIN_IR_EN       13
#define PIN_LED_5V_EN   14
#define PIN_LED_DATA    15
#define PIN_V5SW_SENSE  27      /* ADC1, 100k/100k divider */
#define N_LEDS          31
#define LEVEL           13      /* 13/255 = 5 % */
#define MIN_5V_MV       4000

static uint32_t frame[N_LEDS];  /* 0x00GGRRBB */

static uint32_t grb(uint8_t r, uint8_t g, uint8_t b)
{
    return ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
}

static void fill(uint32_t c)
{
    for (int i = 0; i < N_LEDS; i++)
        frame[i] = c;
}

static void show(PIO pio, uint sm)
{
    for (int i = 0; i < N_LEDS; i++)
        pio_sm_put_blocking(pio, sm, frame[i] << 8);
    sleep_ms(2);                /* 1 ms of data, then > 280 us reset */
}

static uint v5sw_mv(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < 64; i++)
        sum += adc_read();
    return (sum * 2u * 3300u) / (64u * 4096u);
}

/* Print 5V_SW; switch everything off and stop if it sags. */
static void check_5v(const char *what)
{
    uint mv = v5sw_mv();
    printf("%-14s 5V_SW = %u mV\n", what, mv);
    if (mv < MIN_5V_MV) {
        gpio_put(PIN_LED_5V_EN, 0);
        while (true) {
            printf("STOP: 5V_SW too low (%u mV), switch is off\n", mv);
            sleep_ms(1000);
        }
    }
}

int main(void)
{
    const uint low[] = {PIN_IR_EN, PIN_LED_5V_EN, PIN_LED_DATA};
    for (size_t i = 0; i < count_of(low); i++) {
        gpio_init(low[i]);
        gpio_put(low[i], 0);
        gpio_set_dir(low[i], GPIO_OUT);
    }
    stdio_init_all();
    adc_init();
    adc_gpio_init(PIN_V5SW_SENSE);
    adc_select_input(1);
    sleep_ms(3000);

    printf("switch off     5V_SW = %u mV\n", v5sw_mv());
    gpio_put(PIN_LED_5V_EN, 1);
    sleep_ms(100);
    check_5v("switch on");

    PIO pio = pio0;
    uint sm = pio_claim_unused_sm(pio, true);
    uint off = pio_add_program(pio, &ws2812b_program);
    pio_sm_config c = ws2812b_program_get_default_config(off);
    sm_config_set_sideset_pins(&c, PIN_LED_DATA);
    sm_config_set_out_shift(&c, false, true, 24);       /* MSB first, autopull */
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 10e6f);
    pio_gpio_init(pio, PIN_LED_DATA);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_LED_DATA, 1, true);
    pio_sm_init(pio, sm, off, &c);
    pio_sm_set_enabled(pio, sm, true);

    const uint32_t col[3] = {grb(LEVEL, 0, 0), grb(0, LEVEL, 0), grb(0, 0, LEVEL)};
    const char *name[3] = {"red", "green", "blue"};

    while (true) {
        for (int k = 0; k < 3; k++) {                   /* 1: first LED only */
            fill(0);
            frame[0] = col[k];
            show(pio, sm);
            printf("LED 1 %s\n", name[k]);
            sleep_ms(1000);
        }
        for (int i = 0; i < N_LEDS; i++) {              /* 2: one LED walks */
            fill(0);
            frame[i] = grb(LEVEL, LEVEL, LEVEL);
            show(pio, sm);
            printf("LED %d\n", i + 1);
            sleep_ms(150);
        }
        for (int k = 0; k < 3; k++) {                   /* 3: all, one colour */
            fill(col[k]);
            show(pio, sm);
            sleep_ms(1000);
            check_5v(name[k]);
        }
        fill(grb(LEVEL, LEVEL, LEVEL));                 /* 4: all white 5 % */
        show(pio, sm);
        sleep_ms(2000);
        check_5v("all white 5%");
    }
}