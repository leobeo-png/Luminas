# Luminas firmware (rev A)

RP2040, pico-sdk 2.3.1, TinyUSB. Open **this folder** in VS Code and build it with the Raspberry Pi Pico extension.

| File | What it does |
| --- | --- |
| `main.c` | Core 1: touch loop. Core 0: USB, LEDs, COM port |
| `pins.h` | Pin map |
| `touch.c` | MPR121 setup and reading, baseline, thresholds, zone to game cell |
| `redboard_hid.c`, `redboard_hid_leds.c` | Input report and light reports in RedBoard's format |
| `usb_descriptors.c`, `tusb_config.h` | USB device: game input, lights, COM port |
| `leds.c` | LED colours, brightness, current limiter |
| `ws2812_pio.c`, `ws2812b.pio` | LED data output with PIO and DMA |
| `lzfx.c` | Unpacks compressed light reports |
| `test/` | Bring-up projects, each with its own `CMakeLists.txt`. Open the project's folder to build it |

`test/usb_led_test` is the version that was first played in game (31 Dec 2026). The main firmware is based on it. Keep it as a fallback.

COM port keys: `+` / `-` brightness, `t` touch log on/off, `b` reboot to BOOTSEL.

## Not done yet

- I2C: one deadline per transfer, bus recovery, error counters
- Watchdog that also notices a stopped touch loop
- IR air towers
- Touch thresholds with the acrylic on; measured LED current

## Prior work

pico-sdk (BSD-3), TinyUSB (MIT). RedBoard, commit 597e5a3: report formats, VID/PID. LZFX/LZF: stream format. NXP MPR121 datasheet and AN3889.
