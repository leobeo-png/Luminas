/**
 * @file    usb_descriptors.c
 * @brief   Composite device: HID game input, HID lights, CDC.
 *
 * Interface compatibility with the RedBoard chuniio DLL (CrazyRedMachine/
 * RedBoard, commit 597e5a3, io_dll/src/chuniio/chuniio.c + utils/hid_impl.c):
 *   - The DLL finds the device by VID 0x0F0D and interface number (mi_00 =
 *     input, mi_01 = lights). VID/PID are HORI's, used for compatibility only.
 *   - Input: ReadFile() of 9 (or 2 x 9) bytes, so interface 0 must have
 *     exactly one input report of ID + 8 bytes, sent continuously.
 *   - Lights: WriteFile() of 49 bytes, so the longest output report must be
 *     ID + 48. No OUT endpoint: Windows then uses SET_REPORT on endpoint 0.
 *   - Compressed lights: HidD_SetFeature() of 64 bytes (ID 0x0B + 63).
 * Report descriptors written from those sizes and the HID 1.11 specification.
 *
 * @traces  SR-I-01, SR-I-02, SR-I-03, SR-I-07, SR-P-03
 */
#include <string.h>

#include "pico/unique_id.h"
#include "tusb.h"

#include "app/redboard_hid.h"

enum
{
    ITF_HID_INPUT = REDBOARD_INTERFACE_INPUT,
    ITF_HID_LIGHTS = REDBOARD_INTERFACE_LIGHTS,
    ITF_CDC,
    ITF_CDC_DATA,
    ITF_COUNT
};

#define EP_HID_INPUT    0x81
#define EP_HID_LIGHTS   0x82
#define EP_CDC_NOTIFY   0x83
#define EP_CDC_OUT      0x04
#define EP_CDC_IN       0x84

enum { STR_LANG, STR_MANUFACTURER, STR_PRODUCT, STR_SERIAL,
       STR_INPUT, STR_LIGHTS, STR_CDC };

/* ---- Device ------------------------------------------------------------ */

static const tusb_desc_device_t desc_device =
{
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    /* IAD device class: required because CDC uses two interfaces */
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = REDBOARD_VID,
    .idProduct          = REDBOARD_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = STR_MANUFACTURER,
    .iProduct           = STR_PRODUCT,
    .iSerialNumber      = STR_SERIAL,
    .bNumConfigurations = 1
};

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&desc_device;
}

/* ---- HID reports ------------------------------------------------------- */

/* Same layout as redboard_input_report_t. The four slider bytes are declared
 * as axes with centre 0x80: that is why the report is XORed with 0x80808080,
 * an untouched slider looks like a centred stick to Windows. */
static const uint8_t desc_report_input[] =
{
    HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP),
    HID_USAGE(HID_USAGE_DESKTOP_GAMEPAD),
    HID_COLLECTION(HID_COLLECTION_APPLICATION),
        HID_REPORT_ID(REDBOARD_REPORT_ID_INPUT)

        /* u16 buttons */
        HID_USAGE_PAGE(HID_USAGE_PAGE_BUTTON),
        HID_USAGE_MIN(1),
        HID_USAGE_MAX(16),
        HID_LOGICAL_MIN(0),
        HID_LOGICAL_MAX(1),
        HID_REPORT_SIZE(1),
        HID_REPORT_COUNT(16),
        HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),

        /* u8 hat: 0..7 = direction, 8 = not pressed (null state) */
        HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP),
        HID_USAGE(HID_USAGE_DESKTOP_HAT_SWITCH),
        HID_LOGICAL_MIN(0),
        HID_LOGICAL_MAX(7),
        HID_REPORT_SIZE(8),
        HID_REPORT_COUNT(1),
        HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE | HID_NULL_STATE),

        /* u32 slider = 4 axes */
        HID_USAGE(HID_USAGE_DESKTOP_X),
        HID_USAGE(HID_USAGE_DESKTOP_Y),
        HID_USAGE(HID_USAGE_DESKTOP_Z),
        HID_USAGE(HID_USAGE_DESKTOP_RZ),
        HID_LOGICAL_MIN(0),
        HID_LOGICAL_MAX_N(255, 2),
        HID_REPORT_SIZE(8),
        HID_REPORT_COUNT(4),
        HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),

        /* u8 vendor byte: constant padding */
        HID_REPORT_SIZE(8),
        HID_REPORT_COUNT(1),
        HID_INPUT(HID_CONSTANT),
    HID_COLLECTION_END
};

/* One vendor-defined array of n bytes, output or feature */
#define LIGHT_REPORT(id, usage, n, kind)                    \
        HID_REPORT_ID(id)                                   \
        HID_USAGE(usage),                                   \
        HID_REPORT_COUNT(n),                                \
        kind(HID_DATA | HID_VARIABLE | HID_ABSOLUTE)

static const uint8_t desc_report_lights[] =
{
    HID_USAGE_PAGE_N(HID_USAGE_PAGE_VENDOR, 2),
    HID_USAGE(0x01),
    HID_COLLECTION(HID_COLLECTION_APPLICATION),
        HID_LOGICAL_MIN(0),
        HID_LOGICAL_MAX_N(255, 2),
        HID_REPORT_SIZE(8),
        LIGHT_REPORT(REDBOARD_REPORT_ID_LED_A,    0x04, REDBOARD_LED_A_LEN,       HID_OUTPUT),
        LIGHT_REPORT(REDBOARD_REPORT_ID_LED_B,    0x05, REDBOARD_LED_B_LEN,       HID_OUTPUT),
        LIGHT_REPORT(REDBOARD_REPORT_ID_AIR_LED,  0x06, REDBOARD_AIR_LED_LEN,     HID_OUTPUT),
        LIGHT_REPORT(REDBOARD_REPORT_ID_LED_LZFX, 0x0B, REDBOARD_LZFX_REPORT_LEN, HID_FEATURE),
    HID_COLLECTION_END
};

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    return (instance == REDBOARD_INTERFACE_INPUT) ? desc_report_input
                                                  : desc_report_lights;
}

/* ---- Configuration ----------------------------------------------------- */

#define CONFIG_LEN  (TUD_CONFIG_DESC_LEN + 2 * TUD_HID_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t desc_config[] =
{
    TUD_CONFIG_DESCRIPTOR(1, ITF_COUNT, 0, CONFIG_LEN, 0, 500),
    TUD_HID_DESCRIPTOR(ITF_HID_INPUT, STR_INPUT, HID_ITF_PROTOCOL_NONE,
                       sizeof(desc_report_input), EP_HID_INPUT,
                       CFG_TUD_HID_EP_BUFSIZE, 1),
    TUD_HID_DESCRIPTOR(ITF_HID_LIGHTS, STR_LIGHTS, HID_ITF_PROTOCOL_NONE,
                       sizeof(desc_report_lights), EP_HID_LIGHTS,
                       CFG_TUD_HID_EP_BUFSIZE, 10),
    TUD_CDC_DESCRIPTOR(ITF_CDC, STR_CDC, EP_CDC_NOTIFY, 8,
                       EP_CDC_OUT, EP_CDC_IN, 64),
};

TU_VERIFY_STATIC(sizeof(desc_config) == CONFIG_LEN, "config descriptor length");

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_config;
}

/* ---- Strings ----------------------------------------------------------- */

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    static const char *const strings[] =
    {
        [STR_MANUFACTURER] = "Luminas",
        [STR_PRODUCT]      = "Luminas Controller",
        [STR_INPUT]        = "Luminas Input",
        [STR_LIGHTS]       = "Luminas Lights",
        [STR_CDC]          = "Luminas CLI",
    };
    static uint16_t buf[1 + 32];
    char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    const char *s;
    size_t n;

    (void)langid;
    if (index == STR_LANG)
    {
        buf[1] = 0x0409;                        /* English (US) */
        n = 1;
    }
    else
    {
        if (index == STR_SERIAL)
        {
            pico_get_unique_board_id_string(serial, sizeof serial);
            s = serial;
        }
        else if (index < TU_ARRAY_SIZE(strings) && strings[index] != NULL)
        {
            s = strings[index];
        }
        else
        {
            return NULL;
        }
        n = strlen(s);
        if (n > 32)
        {
            n = 32;
        }
        for (size_t i = 0; i < n; i++)
        {
            buf[1 + i] = (uint8_t)s[i];         /* ASCII -> UTF-16 */
        }
    }
    buf[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return buf;
}
