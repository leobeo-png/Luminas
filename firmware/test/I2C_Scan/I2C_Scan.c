#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

int main(void)
{
    stdio_init_all();
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);   // SDA
    gpio_set_function(5, GPIO_FUNC_I2C);   // SCL
    // no internal pull-ups: the board has 2.2k (R7/R8)

    while (true) {
        printf("scan:");
        for (uint8_t addr = 0x08; addr < 0x78; addr++) {
            uint8_t b;
            if (i2c_read_timeout_us(i2c0, addr, &b, 1, false, 2000) == 1)
                printf(" 0x%02X", addr);
        }
        printf("\n");
        sleep_ms(2000);
    }
}