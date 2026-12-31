/* Luminas rev A bring-up: raw touch readings, 32 zones.
 * Test code only, not the mpr121 driver.
 * Register map: NXP MPR121 datasheet; auto-config limits for 3.3 V: AN3889. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define N_CHIPS     3
#define I2C_TMO_US  5000

static const uint8_t ADDR[N_CHIPS]  = {0x5A, 0x5B, 0x5C};
static const uint8_t N_ELE[N_CHIPS] = {12, 12, 8};

static bool wr(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(i2c0, addr, b, 2, false, I2C_TMO_US) == 2;
}

static bool rd(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, I2C_TMO_US) != 1)
        return false;
    return i2c_read_timeout_us(i2c0, addr, buf, len, false, I2C_TMO_US) == (int)len;
}

static bool chip_init(uint8_t addr, uint8_t n_ele)
{
    uint8_t id = 0;
    bool ok = wr(addr, 0x80, 0x63);             /* soft reset */
    sleep_ms(1);
    ok = ok && rd(addr, 0x5D, &id, 1) && id == 0x24;   /* CONFIG2 reset value */

    static const uint8_t cfg[][2] = {
        {0x5E, 0x00},                           /* stop mode: registers writable */
        {0x2B, 0x01}, {0x2C, 0x01}, {0x2D, 0x0E}, {0x2E, 0x00},  /* baseline rising  */
        {0x2F, 0x01}, {0x30, 0x05}, {0x31, 0x01}, {0x32, 0x00},  /* baseline falling */
        {0x5B, 0x00},                           /* no debounce */
        {0x5C, 0x10}, {0x5D, 0x20},             /* 16 uA, 0.5 us, 1 ms period */
        {0x7B, 0x0B},                           /* auto-config on */
        {0x7D, 201}, {0x7E, 131}, {0x7F, 181},  /* limits for VDD = 3.3 V */
    };
    for (size_t i = 0; i < count_of(cfg); i++)
        ok = ok && wr(addr, cfg[i][0], cfg[i][1]);
    for (uint8_t e = 0; e < 12; e++)
        ok = ok && wr(addr, 0x41 + 2 * e, 12) && wr(addr, 0x42 + 2 * e, 6);

    return ok && wr(addr, 0x5E, 0x80 | n_ele);  /* run */
}

int main(void)
{
    /* IR off, 5V_SW off, LED data low */
    const uint off[] = {13, 14, 15};
    for (size_t i = 0; i < count_of(off); i++) {
        gpio_init(off[i]);
        gpio_put(off[i], 0);
        gpio_set_dir(off[i], GPIO_OUT);
    }

    stdio_init_all();
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    sleep_ms(3000);                             /* time to open the COM port */

    for (int c = 0; c < N_CHIPS; c++)
        printf("init 0x%02X: %s\n", ADDR[c], chip_init(ADDR[c], N_ELE[c]) ? "OK" : "FAIL");
    sleep_ms(200);

    while (true) {
        int  delta[32] = {0}, filt[32] = {0};
        bool touched[32] = {false};

        for (int c = 0; c < N_CHIPS; c++) {
            uint8_t r[0x2A];                    /* 0x00..0x29: status, data, baseline */
            if (!rd(ADDR[c], 0x00, r, sizeof r)) {
                printf("read 0x%02X FAIL\n", ADDR[c]);
                continue;
            }
            uint16_t oor = r[2] | (r[3] << 8);
            if (oor)
                printf("0x%02X out-of-range flags 0x%04X\n", ADDR[c], oor);
            for (int e = 0; e < N_ELE[c]; e++) {
                int z = 12 * c + e;
                filt[z]    = r[4 + 2 * e] | ((r[5 + 2 * e] & 0x03) << 8);
                delta[z]   = (r[0x1E + e] << 2) - filt[z];
                touched[z] = ((r[0] | (r[1] << 8)) >> e) & 1;
            }
        }

        /* Same layout as the board: even zones = top row, odd = bottom row */
        for (int row = 0; row < 2; row++) {
            printf(row ? "bot" : "top");
            for (int z = row; z < 32; z += 2)
                printf(" %4d%c", delta[z], touched[z] ? '*' : ' ');
            printf("\n");
        }
        printf("raw");
        for (int z = 0; z < 32; z++)
            printf(" %d", filt[z]);
        printf("\n\n");
        sleep_ms(300);
    }
}