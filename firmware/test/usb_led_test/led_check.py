"""Luminas LED check (PC side).   pip install hidapi

Sends colours the way the RedBoard DLL does, using reports 4 and 5
(uncompressed). chunitest.exe / the game mostly use the compressed 0x0B.

  python led_check.py
"""
import sys
import time

import hid

VID, PID, LIGHTS_ITF = 0x0F0D, 0x0092, 1
N = 31


def open_lights():
    for d in hid.enumerate(VID, PID):
        if d["interface_number"] == LIGHTS_ITF:
            dev = hid.device()
            dev.open_path(d["path"])
            return dev
    sys.exit("Lights interface not found")


def show(dev, leds):
    """leds: 31 x (r, g, b), left to right. The host order is right to left."""
    brg = bytearray()
    for r, g, b in reversed(leds):
        brg += bytes((b, r, g))
    for rep in (bytes([4]) + brg[:48], bytes([5]) + brg[48:] + bytes(3)):
        if dev.write(rep) < 0:
            sys.exit("Write failed: %s" % dev.error())


def wheel(x):
    x %= 1.0
    k = int(x * 3)
    f = int((x * 3 - k) * 255)
    return [(255 - f, f, 0), (0, 255 - f, f), (f, 0, 255 - f)][k]


def main():
    dev = open_lights()
    black = [(0, 0, 0)] * N
    print("1. One white LED walks from left to right")
    for i in range(N):
        show(dev, black[:i] + [(255, 255, 255)] + black[i + 1:])
        time.sleep(0.06)
    for name, c in (("red", (255, 0, 0)), ("green", (0, 255, 0)), ("blue", (0, 0, 255))):
        print("2. All", name)
        show(dev, [c] * N)
        time.sleep(0.8)
    print("3. All white at full level: the limiter must hold the current down")
    for _ in range(6):
        show(dev, [(255, 255, 255)] * N)
        time.sleep(0.5)
    print("4. Rainbow, 60 frames/s. Ctrl+C to stop")
    t = 0.0
    while True:
        show(dev, [wheel(i / N - t) for i in range(N)])
        t += 0.005
        time.sleep(1 / 60)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
