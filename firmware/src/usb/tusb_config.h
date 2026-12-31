/**
 * @file    tusb_config.h
 * @brief   TinyUSB configuration: HID game input + HID lights + CDC.
 */
#ifndef TUSB_CONFIG_H
#define TUSB_CONFIG_H

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)

#define CFG_TUD_ENDPOINT0_SIZE  64

#define CFG_TUD_HID             2       /* 0 = game input, 1 = lights       */
#define CFG_TUD_CDC             1       /* debug output / command line      */
#define CFG_TUD_MSC             0
#define CFG_TUD_MIDI            0
#define CFG_TUD_VENDOR          0

/* Must hold the largest report incl. ID: feature 0x0B = 64 bytes */
#define CFG_TUD_HID_EP_BUFSIZE  64

#define CFG_TUD_CDC_RX_BUFSIZE  64
#define CFG_TUD_CDC_TX_BUFSIZE  512

#endif /* TUSB_CONFIG_H */
