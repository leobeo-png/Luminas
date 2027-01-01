#include "air.h"

#include "hardware/adc.h"
#include "pico/stdlib.h"

#include "pins.h"

#define MUX_SETTLE_US 5
#define LIGHT_SETTLE_US 70
#define AIR_STEP_US 166
#define MIN_SIGNAL 200

static int clear_level[AIR_N_BEAMS];
static uint32_t blocked_mask;

void air_init(void)
{
    const uint sel[] = {PIN_IR_SEL0, PIN_IR_SEL1, PIN_IR_SEL2};
    for (size_t i = 0; i < count_of(sel); i++)
    {
        gpio_init(sel[i]);
        gpio_set_dir(sel[i], GPIO_OUT);
    }
    adc_gpio_init(PIN_AIR_OUT);
}

int air_measure(uint32_t beam)
{
    // beam number in binary, one pin per bit: 5 = 101
    gpio_put(PIN_IR_SEL0, beam & 1u);
    gpio_put(PIN_IR_SEL1, beam & 2u);
    gpio_put(PIN_IR_SEL2, beam & 4u);
    adc_select_input(ADC_CH_AIR_OUT);
    busy_wait_us(MUX_SETTLE_US);

    int off = adc_read();
    gpio_put(PIN_IR_EN, 1);
    busy_wait_us(LIGHT_SETTLE_US);
    int on = adc_read();
    gpio_put(PIN_IR_EN, 0);

    return on - off;
}

void air_calibrate(void)
{
    for (uint32_t beam = 0; beam < AIR_N_BEAMS; beam++) 
    {
        int sum = 0;
        for (int i = 0; i < 16; i++) 
        {
            sum += air_measure(beam);
        }
        clear_level[beam] = sum / 16; //average of 16
    }
    blocked_mask = 0;
}

void air_update(uint32_t now)
{
    static uint32_t beam, t_last;
    if (now - t_last < AIR_STEP_US)
    {
        return;
    }
    t_last = now;

    uint32_t bit = 1u << beam;
    int clear = clear_level[beam];
    int signal = air_measure(beam);

    // already blocked? then 3/4, else 1/2
    int limit = (blocked_mask & bit) ? (3 * clear) / 4 : clear / 2;

    if (clear >= MIN_SIGNAL && signal < limit) 
    {
        blocked_mask |= bit; // switch this bit on
    }
    else
    {
        blocked_mask &= ~bit; // switch this bit off
    }
    beam = (beam + 1u) % AIR_N_BEAMS; // 0,1,2,3,4,5,0,1,...
}

uint32_t air_mask(void)
{
    return blocked_mask;
}