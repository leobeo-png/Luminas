/* Luminas rev A bring-up: 32 zones with the MPR121 corner-pin workaround.
 * Test code only, not the mpr121 driver.
 *
 * Rev A defect: MPR121 footprint pads 1<->11 and 5<->15 are swapped.
 *   ELE7 -> VREG capacitor, ELE3 -> IRQ net : zones 3,7,15,19,27,31 are dead.
 *   IRQ output -> touch pads 3,15,27        : when IRQ goes low it disturbs
 *                                             the pad above (zones 2,14,26).
 * Workaround: the chip never decides "touched", so IRQ never fires. The
 * firmware reads filtered data and does baseline + threshold itself.
 * Each dead zone copies the zone above it. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define N_CHIPS     3
#define N_ZONES     32
#define I2C_TMO_US  5000
#define TH_TOUCH    15      /* counts below baseline; tune on hardware */
#define TH_RELEASE  8
#define BL_SHIFT    8       /* baseline IIR: 1/256 per 2 ms sample */

static const uint8_t ADDR[N_CHIPS]  = {0x5A, 0x5B, 0x5C};
static const uint8_t N_ELE[N_CHIPS] = {12, 12, 8};

static bool is_dead(int z)
{
    int e = z % 12;
    return e == 3 || e == 7;
}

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
    bool ok = wr(addr, 0x80, 0x63);
    sleep_ms(1);
    ok = ok && rd(addr, 0x5D, &id, 1) && id == 0x24;

    static const uint8_t cfg[][2] = {
        {0x5E, 0x00}, {0x5B, 0x00}, {0x5C, 0x10}, {0x5D, 0x20},
        {0x7B, 0x0B}, {0x7D, 201}, {0x7E, 131}, {0x7F, 181},
    };
    for (size_t i = 0; i < count_of(cfg); i++)
        ok = ok && wr(addr, cfg[i][0], cfg[i][1]);
    for (uint8_t e = 0; e < 12; e++)            /* thresholds out of reach */
        ok = ok && wr(addr, 0x41 + 2 * e, 255) && wr(addr, 0x42 + 2 * e, 255);

    return ok && wr(addr, 0x5E, 0x40 | n_ele);  /* run, chip baseline off */
}

static bool read_all(int filt[N_ZONES])
{
    bool ok = true;
    for (int c = 0; c < N_CHIPS; c++) {
        uint8_t r[0x1C];                        /* status read also clears IRQ */
        if (!rd(ADDR[c], 0x00, r, sizeof r)) {
            ok = false;
            continue;
        }
        for (int e = 0; e < N_ELE[c]; e++)
            filt[12 * c + e] = r[4 + 2 * e] | ((r[5 + 2 * e] & 0x03) << 8);
    }
    return ok;
}

int main(void)
{
    const uint off[] = {13, 14, 15};            /* IR, 5V_SW, LED data low */
    for (size_t i = 0; i < count_of(off); i++) {
        gpio_init(off[i]);
        gpio_put(off[i], 0);
        gpio_set_dir(off[i], GPIO_OUT);
    }

    stdio_init_all();
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    sleep_ms(3000);

    for (int c = 0; c < N_CHIPS; c++)
        printf("init 0x%02X: %s\n", ADDR[c], chip_init(ADDR[c], N_ELE[c]) ? "OK" : "FAIL");
    sleep_ms(500);

    int  filt[N_ZONES] = {0};
    int  base[N_ZONES] = {0};                   /* baseline << BL_SHIFT */
    int  peak[N_ZONES] = {0};                   /* largest delta since last print */
    bool touched[N_ZONES] = {false};

    for (int n = 0; n < 64; n++) {              /* start baseline: mean of 64 */
        read_all(filt);
        for (int z = 0; z < N_ZONES; z++)
            base[z] += filt[z] << (BL_SHIFT - 6);
        sleep_ms(2);
    }

    absolute_time_t next = make_timeout_time_ms(300);
    while (true) {
        if (!read_all(filt))
            printf("I2C read FAIL\n");

        for (int z = 0; z < N_ZONES; z++) {
            if (is_dead(z)) {                   /* z is odd, z-1 is above it */
                touched[z] = touched[z - 1];
                peak[z] = peak[z - 1];
                continue;
            }
            int delta = (base[z] >> BL_SHIFT) - filt[z];
            touched[z] = delta >= (touched[z] ? TH_RELEASE : TH_TOUCH);
            if (!touched[z])
                base[z] += filt[z] - (base[z] >> BL_SHIFT);
            if (delta > peak[z])
                peak[z] = delta;
        }

        if (time_reached(next)) {
            next = make_timeout_time_ms(300);
            for (int row = 0; row < 2; row++) { /* 'c' = copied from above */
                printf(row ? "bot" : "top");
                for (int z = row; z < N_ZONES; z += 2)
                    printf(" %3d%c%c", peak[z], touched[z] ? '*' : ' ', is_dead(z) ? 'c' : ' ');
                printf("\n");
            }
            printf("\n");
            for (int z = 0; z < N_ZONES; z++)
                peak[z] = 0;
        }
        sleep_ms(2);
    }
}