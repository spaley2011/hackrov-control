#!/usr/bin/env python3
"""Servo range calibration for the PCA9685 rig.

Feedback sources (--feedback):
  manual   you watch the horn and answer y/n          (no extra hardware)
  current  INA219 on the servo V+ line detects stall   (automatic)

Results are saved per channel to ~/.pca_calibration.json (read by pca_tester.py).
Calibrate with the horn unloaded and free to travel its full range.
"""
import argparse, json, os, sys, time
from pca_tester import Rig, parse_channels

CAL_FILE = os.path.expanduser("~/.pca_calibration.json")
CENTER = 1500
FAR = 1750          # search up to +/-1750 us from center (250..3250 us)
SETTLE = 0.7        # seconds for a move to finish


def release(rig, ch):
    """Stop sending pulses so the servo never sits against a stop."""
    rig.pca.channels[ch].duty_cycle = 0


class Manual:
    gap = 60        # ref->p moves the horn only if the stop is beyond ref

    def moved(self, rig, ch, ref, p):
        while True:
            rig.set_us(ch, ref); time.sleep(SETTLE)
            rig.set_us(ch, p);   time.sleep(SETTLE)
            release(rig, ch)
            r = input(f"  ch{ch}: {ref:.0f} -> {p:.0f} us. Did the horn move? [y/n/r=repeat/q=quit] ").strip().lower()
            if r in ("y", "n"):
                return r == "y"
            if r == "q":
                raise KeyboardInterrupt


class Current:
    gap = 0         # stall current starts right at the stop

    def __init__(self, addr, stall_ma):
        import board, busio, adafruit_ina219
        self.ina = adafruit_ina219.INA219(busio.I2C(board.SCL, board.SDA), addr=addr)
        self.stall_ma = stall_ma
        self.base = 0.0

    def _ma(self, seconds=0.15):
        vals, t0 = [], time.time()
        while time.time() - t0 < seconds:
            vals.append(self.ina.current)
            time.sleep(0.01)
        return sum(vals) / len(vals)

    def baseline(self, rig, ch):
        rig.set_us(ch, CENTER); time.sleep(SETTLE + 0.3)
        self.base = self._ma(0.3)
        release(rig, ch)
        print(f"  holding-center current: {self.base:.0f} mA; stall = more than +{self.stall_ma:.0f} mA")

    def moved(self, rig, ch, ref, p):
        rig.set_us(ch, CENTER); time.sleep(SETTLE)
        rig.set_us(ch, p);      time.sleep(SETTLE)
        ma = self._ma()
        release(rig, ch)
        stalled = ma > self.base + self.stall_ma
        print(f"    {p:.0f} us: {ma:.0f} mA {'STALL' if stalled else 'ok'}")
        return not stalled


def find_edge(rig, ch, fb, sign, margin, tol):
    """Binary-search the real mechanical end; returns a safe pulse width."""
    lo, hi = 0, FAR                  # lo: horn known to move, hi: assumed beyond the stop
    while hi - lo > tol:
        mid = (lo + hi) / 2
        p = CENTER + sign * mid
        ref = p - sign * fb.gap
        if fb.moved(rig, ch, ref, p):
            lo = mid
        else:
            hi = mid
    return CENTER + sign * (hi - fb.gap - margin)


def calibrate(rig, ch, fb, margin, tol):
    print(f"\n=== Channel {ch} ===")
    rig.set_us(ch, CENTER); time.sleep(SETTLE)
    if hasattr(fb, "baseline"):
        fb.baseline(rig, ch)
    print("High end:")
    hi_us = find_edge(rig, ch, fb, +1, margin, tol)
    print("Low end:")
    lo_us = find_edge(rig, ch, fb, -1, margin, tol)
    release(rig, ch)
    lo_us, hi_us = round(lo_us), round(hi_us)
    if hi_us - lo_us < 600:
        print(f"  !! suspiciously small range ({lo_us}-{hi_us} us); not saving. Check wiring/feedback.")
        return None
    return lo_us, hi_us


def load():
    try:
        with open(CAL_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save(ch, lo, hi):
    data = load()
    data[str(ch)] = {"min_us": lo, "max_us": hi}
    with open(CAL_FILE, "w") as f:
        json.dump(data, f, indent=2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ch", type=parse_channels, default=[0], help="0 | 0,1,2 | 0-3 | all")
    p.add_argument("--feedback", choices=["manual", "current"], default="manual")
    p.add_argument("--margin", type=float, default=50, help="us kept inside each real end")
    p.add_argument("--tol", type=float, default=10, help="search resolution, us")
    p.add_argument("--stall-ma", type=float, default=150, help="current: mA over holding level = stall")
    p.add_argument("--ina-addr", type=lambda s: int(s, 0), default=0x41, help="INA219 I2C address")
    p.add_argument("--show", action="store_true", help="print saved calibration and exit")
    p.add_argument("--reset", action="store_true", help="delete all saved calibration and exit")
    a = p.parse_args()

    if a.show:
        print(json.dumps(load(), indent=2)); return
    if a.reset:
        if input("Delete all saved calibration? [y/N] ").strip().lower() == "y":
            try: os.remove(CAL_FILE)
            except OSError: pass
            print("cleared")
        return

    fb = Manual() if a.feedback == "manual" else Current(a.ina_addr, a.stall_ma)
    rig = Rig(250, 3300)
    rig.limits = {}                  # calibrate against raw pulses, ignoring saved limits
    try:
        rig.enable()                 # all duties are 0, nothing moves yet
        for ch in a.ch:
            r = calibrate(rig, ch, fb, a.margin, a.tol)
            if r:
                save(ch, *r)
                print(f"  ch{ch}: {r[0]} - {r[1]} us saved")
    except KeyboardInterrupt:
        print("\nAborted (channels finished so far are saved).")
    finally:
        rig.shutdown()


if __name__ == "__main__":
    main()
