"""Luminas USB HID check (PC side).   pip install hidapi

  python hid_check.py            live view of the 32 cells + report rate
  python hid_check.py --reopen   IT-02: open, read 100 reports, close, 20 times
"""
import sys
import time

import hid

VID, PID, INPUT_ITF = 0x0F0D, 0x0092, 0


def open_input():
    devs = hid.enumerate(VID, PID)
    for d in devs:
        if d["interface_number"] == INPUT_ITF:
            dev = hid.device()
            dev.open_path(d["path"])
            return dev
    sys.exit("Input interface not found. Interfaces seen: %s"
             % [d["interface_number"] for d in devs])


def decode(r):
    """Same steps as the RedBoard DLL: 9 bytes, slider XOR 0x80808080."""
    buttons = r[1] | (r[2] << 8)
    cells = int.from_bytes(bytes(r[4:8]), "little") ^ 0x80808080
    # DLL order: report bits 0..2 = beams 2..4, bit 3 = beam 1, 4..5 = 5..6
    air = (buttons & 0x30) | ((buttons & 0x07) << 1) | ((buttons >> 3) & 1)
    return cells, air


def live():
    dev = open_input()
    n, shown, rate, t0 = 0, None, 0, time.perf_counter()
    while True:
        r = dev.read(9, 1000)
        if len(r) != 9 or r[0] != 1:
            print("Bad or missing report:", r)
            continue
        n += 1
        now = time.perf_counter()
        if now - t0 >= 1.0:
            rate, n, t0 = round(n / (now - t0)), 0, now
        state = decode(r)
        if state != shown:
            shown = state
            cells, air = state
            # Board view: left column = cells 30 (top) and 31 (bottom)
            top = "".join("#" if cells >> c & 1 else "." for c in range(30, -1, -2))
            bot = "".join("#" if cells >> c & 1 else "." for c in range(31, 0, -2))
            print(f"top {top}   bot {bot}   air {air:06b}   {rate} reports/s")


def reopen():
    for i in range(1, 21):
        dev = open_input()
        ok = sum(len(dev.read(9, 1000)) == 9 for _ in range(100))
        dev.close()
        print(f"{i:2d}/20: {ok}/100 reports")
        if ok != 100:
            sys.exit("FAIL")
    print("PASS")


if __name__ == "__main__":
    try:
        reopen() if "--reopen" in sys.argv else live()
    except KeyboardInterrupt:
        pass
