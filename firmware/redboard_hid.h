/* RedBoard-compatible USB reports (RedBoard commit 597e5a3, chuniio.c).
 * Pure logic: the TinyUSB callbacks are in main.c.
 *
 * Input report, interface 0, 9 bytes: ID, u16 buttons, u8 HAT, u32 slider,
 * u8 vendor. The DLL waits for it with ReadFile (interrupt IN), so it must be
 * sent all the time. It ignores HAT and vendor.
 *   - Slider: bit i = cell i, XOR 0x80808080. Cells run from right to left,
 *     see zones_to_cells() in touch.c.
 *   - Air bits are NOT in order, see redboard_air_to_buttons().
 *   - Operator bits stay 0: Test/Service/Coin are on the PC keyboard (D13).
 *
 * Light reports, interface 1:
 *   4     48 bytes = colours 0..47 (blue, red, green per LED)
 *   5     48 bytes = colours 48..92 + 3 unused bytes
 *   6     18 bytes = tower LEDs; Luminas has none, accepted and ignored
 *   0x0B  63 bytes = length + LZFX data of all 93 colour bytes. The DLL
 *         allows a length of 63 but sends only 62 data bytes: reject > 62. */
#ifndef REDBOARD_HID_H
#define REDBOARD_HID_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define REDBOARD_VID                (0x0F0DU)
#define REDBOARD_PID                (0x0092U)

#define REDBOARD_REPORT_ID_INPUT    (1U)
#define REDBOARD_REPORT_ID_LED_A    (4U)
#define REDBOARD_REPORT_ID_LED_B    (5U)
#define REDBOARD_REPORT_ID_AIR_LED  (6U)
#define REDBOARD_REPORT_ID_LED_LZFX (0x0BU)

#define REDBOARD_INTERFACE_INPUT    (0U)
#define REDBOARD_INTERFACE_LIGHTS   (1U)

#define REDBOARD_LED_A_LEN          (48U)
#define REDBOARD_LED_B_LEN          (48U)   /* 45 used */
#define REDBOARD_LED_B_USED         (45U)
#define REDBOARD_AIR_LED_LEN        (18U)
#define REDBOARD_LZFX_REPORT_LEN    (63U)   /* excl. report ID */
#define REDBOARD_LZFX_MAX_DATA      (62U)

/* Button bits (SR-F-10); air beams occupy bits 0..5 (SR-I-02).
 * Names are RedBoard's; effect in segatools via this DLL in brackets. */
#define REDBOARD_BTN_AIR_MASK       (0x003FU)
#define REDBOARD_BTN_SERVICE        (0x0100U)   /* -> SERVICE */
#define REDBOARD_BTN_START          (0x0200U)   /* -> TEST    */
#define REDBOARD_BTN_TEST           (0x1000U)   /* -> SERVICE */
#define REDBOARD_HAT_NEUTRAL        (0x08U)

#define REDBOARD_SLIDER_XOR         (0x80808080UL)

/** Input report, report ID 1. Packed; little-endian on the wire. */
typedef struct __attribute__((packed))
{
    uint8_t  report_id;     /**< REDBOARD_REPORT_ID_INPUT              */
    uint16_t buttons;       /**< air bits 0..5 + TEST/SERVICE/START    */
    uint8_t  hat;           /**< REDBOARD_HAT_NEUTRAL (ignored by DLL) */
    uint32_t slider;        /**< 32-cell bitmap XOR REDBOARD_SLIDER_XOR*/
    uint8_t  vendor;        /**< 0x00 (ignored by DLL)                 */
} redboard_input_report_t;

_Static_assert(sizeof(redboard_input_report_t) == 9U,
               "RedBoard input report must be 9 bytes");

/**
 * @brief  Reorder the air bits (bit n = beam n+1, bottom first) into
 *         RedBoard button bits: beam1 -> bit3, beams2..4 -> bits0..2,
 *         beams5..6 -> bits4..5. Inverse of the DLL's conversion.
 */
uint16_t redboard_air_to_buttons(uint8_t air_mask);

/**
 * @brief  Build the input report from current state.
 * @param  slider_mask  bit n = game cell n (from zones_to_cells())
 * @param  air_mask     bit n = beam n+1 blocked, 6 bits
 */
void redboard_hid_build(redboard_input_report_t *r, uint32_t slider_mask,
                        uint8_t air_mask);

/**
 * @brief  Handle an output/feature report on interface 1 (lights).
 *         Assembles the 93-byte BRG frame and passes it to leds_set_brg().
 *         Report 6 accepted and ignored. LZFX: decompressed length must be
 *         exactly 93, else rejected.
 * @return true if the report was recognised and well-formed.
 */
bool redboard_hid_on_led_report(uint8_t report_id, const uint8_t *buf,
                                size_t len, uint32_t now_us);

#endif /* REDBOARD_HID_H */
