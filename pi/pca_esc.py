#!/usr/bin/env python3
"""Blue Robotics Basic ESC tester (bidirectional: 1100-1900 us, 1500 = stop).

Modes: arm | ramp | interactive
Throttle is -100..+100 %, clamped to --limit and slew-limited (--slew %/s).
Starts at neutral, returns to neutral on exit/Ctrl+C/SIGTERM, then OE goes high.
USE WITH PROPS REMOVED OR THE THRUSTER SECURED.
"""
import argparse, sys, time
from pca_tester import Rig, parse_channels, label

DT = 0.02


class Thrusters:
    def __init__(self, rig, chs, neutral, span, limit, slew):
        self.rig, self.chs = rig, chs
        self.neutral, self.span, self.limit, self.slew = neutral, span, limit, slew
        self.cur = {c: 0.0 for c in chs}

    def _write(self, c):
        self.rig.set_us(c, self.neutral + self.span * self.cur[c] / 100.0)

    def neutral_now(self):
        for c in self.chs:
            self.cur[c] = 0.0
            self._write(c)

    def go(self, targets):
        """Slew all channels toward their targets together."""
        targets = {c: max(-self.limit, min(self.limit, p)) for c, p in targets.items() if c in self.cur}
        step = self.slew * DT
        while any(abs(self.cur[c] - t) > 1e-6 for c, t in targets.items()):
            for c, t in targets.items():
                self.cur[c] += max(-step, min(step, t - self.cur[c]))
                self._write(c)
            time.sleep(DT)


def interactive(esc, chs):
    print(f"Throttle -{esc.limit:.0f}..+{esc.limit:.0f} %.  Commands:\n"
          "  <pct>              all selected channels (e.g. 15, -15, 0)\n"
          "  0:20 1:-20         per-channel targets\n"
          "  us <pulse>         raw pulse in us, still limited and slewed (deadband checks)\n"
          "  x                  instant neutral      q = quit")
    while True:
        try:
            tok = input(f"[ch {label(chs)}] > ").strip().lower().split()
        except EOFError:
            return
        if not tok:
            continue
        try:
            if tok[0] in ("q", "quit"):
                return
            elif tok[0] in ("x", "stop"):
                esc.neutral_now(); print("neutral")
            elif tok[0] == "us" and len(tok) > 1:
                pct = (float(tok[1]) - esc.neutral) / esc.span * 100
                esc.go({c: pct for c in chs})
            elif all(":" in t for t in tok):
                esc.go({int(t.split(":")[0]): float(t.split(":")[1]) for t in tok})
            else:
                esc.go({c: float(tok[0]) for c in chs})
        except ValueError:
            print("?")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["arm", "ramp", "interactive"])
    p.add_argument("--ch", type=parse_channels, default=[0], help="0 | 0,1,2 | 0-3")
    p.add_argument("--limit", type=float, default=25, help="max |throttle| in percent")
    p.add_argument("--slew", type=float, default=50, help="throttle change in percent per second")
    p.add_argument("--neutral-us", type=float, default=1500)
    p.add_argument("--span-us", type=float, default=400, help="us for 100 percent throttle")
    p.add_argument("--arm-s", type=float, default=5, help="seconds to hold neutral at start")
    p.add_argument("--hold", type=float, default=2, help="ramp: seconds per step")
    p.add_argument("--ref-clock", type=float, default=None,
                   help="PCA9685 oscillator in Hz if you measured it")
    p.add_argument("--yes", action="store_true", help="skip the props-removed prompt")
    a = p.parse_args()

    if not a.yes and input("Propeller removed / thruster secured and clear? [y/N] ").strip().lower() != "y":
        print("Aborted."); return

    rig = Rig(1100, 1900)
    rig.limits = {}                      # ignore servo calibration
    if a.ref_clock:
        rig.pca.reference_clock_speed = a.ref_clock
        rig.pca.frequency = 50
    esc = Thrusters(rig, a.ch, a.neutral_us, a.span_us, a.limit, a.slew)
    try:
        esc.neutral_now()                # neutral is written BEFORE outputs are enabled
        rig.enable()
        print(f"Channels {label(a.ch)}: holding neutral {a.neutral_us:.0f} us for {a.arm_s:.0f} s "
              "(power the ESC now; listen for its startup tones).")
        time.sleep(a.arm_s)

        if a.mode == "arm":
            print("Armed, holding neutral. Ctrl+C to stop.")
            while True:
                time.sleep(1)
        elif a.mode == "ramp":
            for pct in (0.4 * a.limit, a.limit, 0, -0.4 * a.limit, -a.limit, 0):
                print(f"throttle {pct:+.0f} %")
                esc.go({c: pct for c in a.ch})
                time.sleep(a.hold)
        elif a.mode == "interactive":
            interactive(esc, a.ch)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            esc.neutral_now()
            time.sleep(0.5)
        except Exception:
            pass
        rig.shutdown()


if __name__ == "__main__":
    main()
