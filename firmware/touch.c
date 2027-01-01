/* MPR121 touch reading, see touch.h.
 * Register map: NXP MPR121 datasheet; auto-config values: NXP AN3889. */
#include "touch.h"

#ifndef HOST_TEST
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include "pins.h"
#endif

#define BASE_BITS   10

zone_t            touch_zones[TOUCH_N_ZONES];
volatile uint32_t touch_errors[TOUCH_N_CHIPS];

/* ---- Pure logic ----------------------------------------------------------- */

bool zone_is_dead(int zone)
{
    int ele = zone % 12;
    return ele == 3 || ele == 7;
}

void zone_update(zone_t *z, int reading)
{
    if (!z->valid)
    {
        z->base = reading << BASE_BITS;
        z->valid = true;
    }
    int delta = (z->base >> BASE_BITS) - reading;
    z->delta = (int16_t)delta;
    z->touched = delta >= (z->touched ? TH_RELEASE : TH_TOUCH);
    if (!z->touched)
    {
        /* Follow slow drift. Upwards is faster: a reading above the baseline
         * can only mean that the baseline is too low (e.g. finger on the pad
         * at power-up). */
        int32_t err = (reading << BASE_BITS) - z->base;
        z->base += err / (err > 0 ? 64 : 1024);
    }
}

/* Cell order in RedBoard's chuniio.h: cell 0 = top right, 1 = bottom right,
 * 30 = top left, 31 = bottom left. Confirmed in game on 31 Dec. */
uint32_t zones_to_cells(uint32_t zone_mask)
{
    uint32_t cells = 0;
    for (uint32_t z = 0; z < TOUCH_N_ZONES; z++)
    {
        if ((zone_mask >> z) & 1u)
        {
            cells |= 1u << (30u - 2u * (z / 2u) + (z % 2u));
        }
    }
    return cells;
}

/* ---- Hardware ------------------------------------------------------------- */

#ifndef HOST_TEST

/* MPR121 registers */
#define REG_TOUCH_STATUS    0x00
#define REG_FILTERED        0x04    /* 2 bytes per electrode, low byte first */
#define REG_TOUCH_TH        0x41    /* touch, release: 2 bytes per electrode */
#define REG_DEBOUNCE        0x5B
#define REG_CONFIG1         0x5C
#define REG_CONFIG2         0x5D
#define REG_ECR             0x5E    /* 0 = stop, else run: electrode count   */
#define REG_AUTOCONFIG0     0x7B
#define REG_AUTO_UPPER      0x7D
#define REG_AUTO_LOWER      0x7E
#define REG_AUTO_TARGET     0x7F
#define REG_SOFT_RESET      0x80

#define CONFIG2_AFTER_RESET 0x24    /* proves that the reset worked          */
#define ECR_NO_BASELINE     0x40    /* the chip doesn't track a baseline     */
#define MAX_READING_BYTES   24

#define I2C_HZ          400000
#define I2C_TMO_US      1000
#define RETRY_SCANS     500     /* re-init a failed chip after this many scans */

static const uint8_t ADDR[TOUCH_N_CHIPS]  = {0x5A, 0x5B, 0x5C};
static const uint8_t N_ELE[TOUCH_N_CHIPS] = {12, 12, 7};    /* chip 2: ELE7 is dead */
static bool     online[TOUCH_N_CHIPS];
static uint32_t offline_scans[TOUCH_N_CHIPS];

static bool reg_write(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(i2c0, addr, b, 2, false, I2C_TMO_US) == 2;
}

static bool reg_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    absolute_time_t deadline = make_timeout_time_us(I2C_TMO_US);
    if (i2c_write_blocking_until(i2c0, addr, &reg, 1, true, deadline) != 1)
    {
        return false;
    }
    return i2c_read_blocking_until(i2c0, addr, buf, len, false, deadline) == (int)len;
}

// I2C lines are never driven high. It has to pull low because it is always pulled up by the resitor (2.2k resistor).
static void line_low(uint pin)      { gpio_set_dir(pin, GPIO_OUT); }
static void line_release(uint pin)  { gpio_set_dir(pin, GPIO_IN); }

// frees a bus that a chip holds low. returns true if both lines are high
static bool bus_recover(void)
{
    i2c_deinit(i2c0);
    gpio_init(PIN_I2C_SDA);
    gpio_init(PIN_I2C_SCL);
    sleep_us(5);

    for (int i = 0; i < 9 && !gpio_get(PIN_I2C_SDA); i++) // At most 9 pulses; stop as soon as the chip lets go of SDA
    {
        line_low(PIN_I2C_SCL);
        sleep_us(5);
        line_release(PIN_I2C_SCL);
        sleep_us(5);
    }

    // STOP = SDA goes high while SCL is high
    line_low(PIN_I2C_SCL);
    sleep_us(5);
    line_low(PIN_I2C_SDA);
    sleep_us(5);
    line_release(PIN_I2C_SCL);
    sleep_us(5);
    line_release(PIN_I2C_SDA);
    sleep_us(5);
    bool ok = gpio_get(PIN_I2C_SDA) && gpio_get(PIN_I2C_SCL);

    i2c_init(i2c0, I2C_HZ);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    return ok;
}

static bool chip_init(int c)
{
    static const uint8_t cfg[][2] =
    {
        {REG_ECR,         0x00},    /* stop: config is only writable here */
        {REG_DEBOUNCE,    0x00},    /* no debounce                        */
        {REG_CONFIG1,     0x10},    /* 6 samples                          */
        {REG_CONFIG2,     0x20},    /* 0.5 us charge time, 1 ms interval  */
        {REG_AUTOCONFIG0, 0x0B},    /* the chip finds its charge currents */
        {REG_AUTO_UPPER,  201},     /* limits for a 3.3 V supply          */
        {REG_AUTO_LOWER,  131},
        {REG_AUTO_TARGET, 181},
    };
    uint8_t a = ADDR[c];
    uint8_t v[2] = {0};

    /* "ok && ..." skips everything after the first failure */
    bool ok = reg_write(a, REG_SOFT_RESET, 0x63);
    sleep_ms(1);
    ok = ok && reg_read(a, REG_CONFIG2, v, 1) && v[0] == CONFIG2_AFTER_RESET;
    for (size_t i = 0; i < count_of(cfg); i++)
    {
        ok = ok && reg_write(a, cfg[i][0], cfg[i][1]);
    }
    /* Thresholds out of reach: the chip never reports a touch (DEF-01) */
    for (uint8_t i = 0; i < 2 * 12; i++)
    {
        ok = ok && reg_write(a, (uint8_t)(REG_TOUCH_TH + i), 255);
    }
    ok = ok && reg_write(a, REG_ECR, ECR_NO_BASELINE | N_ELE[c]);   /* run */
    sleep_ms(30);                               /* first filtered results */
    ok = ok && reg_read(a, REG_TOUCH_STATUS, v, 2);     /* clears the IRQ */

    for (int e = 0; e < N_ELE[c]; e++)
    {
        touch_zones[12 * c + e] = (zone_t){0};
    }
    return ok;
}

void touch_init(void)
{
    bus_recover();
    for (int c = 0; c < TOUCH_N_CHIPS; c++)
    {
        online[c] = chip_init(c);
        touch_errors[c] += online[c] ? 0u : 1u;
    }
}

uint32_t touch_scan(void)
{
    uint32_t mask = 0;
    for (int c = 0; c < TOUCH_N_CHIPS; c++)
    {
        if (!online[c])                         /* its zones read 0 */
        {
            if (++offline_scans[c] >= RETRY_SCANS)
            {
                offline_scans[c] = 0;
                bus_recover();
                online[c] = chip_init(c);
            }
            continue;
        }
        uint8_t r[MAX_READING_BYTES];
        if (!reg_read(ADDR[c], REG_FILTERED, r, 2u * N_ELE[c]))
        {
            touch_errors[c]++;
            online[c] = false;
            bus_recover();
            continue;
        }
        for (int e = 0; e < N_ELE[c]; e++)
        {
            int z = 12 * c + e;
            if (zone_is_dead(z))
            {
                continue;                       /* stays 0, not copied */
            }
            int reading = r[2 * e] | ((r[2 * e + 1] & 0x03) << 8);  /* 10 bits */
            zone_update(&touch_zones[z], reading);
            mask |= touch_zones[z].touched ? (1u << z) : 0u;
        }
    }
    return mask;
}

#endif /* HOST_TEST */
