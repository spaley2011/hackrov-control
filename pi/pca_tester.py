#!/usr/bin/env python3
"""PCA9685 multi-channel servo tester with OE (GPIO 17) as a safety stop.

Modes: center | angle | sweep | wave | scan | interactive
Channels: --ch 0 | --ch 0,1,2 | --ch 0-3 | --ch all
Outputs stay disabled (OE high) until startup is safe, channels are brought
up one at a time (staggered) to limit inrush current, and everything is
disabled again on exit, Ctrl+C or SIGTERM.
Per-channel limits from ~/.pca_calibration.json (see pca_cal.py) override
--min-us/--max-us for calibrated channels.
"""
import argparse, json, math, os, signal, subprocess, sys, time
import board, busio
from adafruit_pca9685 import PCA9685
from gpiozero import OutputDevice

OE_PIN = 17
FREQ = 50
PERIOD_US = 1_000_000 / FREQ
STAGGER_S = 0.15
CAL_FILE = os.path.expanduser("~/.pca_calibration.json")


def load_limits():
    """Per-channel (min_us, max_us) limits from the calibration file, or {} if there is none."""
    try:
        with open(CAL_FILE) as f:
            return {int(k): (v["min_us"], v["max_us"]) for k, v in json.load(f).items()}
    except (OSError, ValueError, KeyError):
        return {}


def parse_channels(s):
    s = s.strip().lower()
    if s == "all":
        return list(range(16))
    out = set()
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.update(range(int(a), int(b) + 1))
        else:
            out.add(int(part))
    if not out or min(out) < 0 or max(out) > 15:
        raise ValueError("channels must be 0-15")
    return sorted(out)


def label(chs):
    return "all" if len(chs) == 16 else ",".join(map(str, chs))


class Rig:
    def __init__(self, min_us, max_us):
        self.min_us, self.max_us = min_us, max_us
        self.limits = load_limits()
        # active_high=False: .on() drives OE low (enabled), .off() drives it high (disabled)
        self.oe = OutputDevice(OE_PIN, active_high=False, initial_value=False)
        self.pca = PCA9685(busio.I2C(board.SCL, board.SDA))
        self.pca.frequency = FREQ
        self.pos = {}
        self.all_off()                       # clear any leftover pulses
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    def set_us(self, ch, us):
        lo, hi = self.limits.get(ch, (self.min_us, self.max_us))
        us = max(lo, min(hi, us))
        self.pca.channels[ch].duty_cycle = int(us / PERIOD_US * 0xFFFF)

    def set_angle(self, ch, angle):
        angle = max(0, min(180, angle))
        lo, hi = self.limits.get(ch, (self.min_us, self.max_us))
        self.set_us(ch, lo + (hi - lo) * angle / 180)
        self.pos[ch] = angle

    def bring_up(self, chs):
        """Center channels one at a time so servos don't all draw inrush at once."""
        for ch in chs:
            if ch not in self.pos:
                self.set_angle(ch, 90)
                time.sleep(STAGGER_S)

    def ramp_many(self, targets, speed=90):
        """Move several channels together; all arrive at the same time.
        The farthest-moving channel travels at `speed` deg/s."""
        self.bring_up(targets)
        start = {ch: self.pos[ch] for ch in targets}
        n = int(math.ceil(max(abs(t - start[ch]) for ch, t in targets.items())))
        for i in range(1, n + 1):
            f = i / n
            for ch, t in targets.items():
                self.set_angle(ch, start[ch] + (t - start[ch]) * f)
            time.sleep(1 / speed)
        for ch, t in targets.items():
            self.set_angle(ch, t)

    def enable(self):
        self.oe.on()

    def disable(self):
        self.oe.off()

    def all_off(self):
        for ch in range(16):
            self.pca.channels[ch].duty_cycle = 0
        self.pos.clear()

    def shutdown(self):
        try:
            self.all_off()
            self.disable()
            self.pca.deinit()
            self.oe.close()
        finally:
            # keep OE driven HIGH after exit so outputs stay disabled
            subprocess.run(["pinctrl", "set", str(OE_PIN), "op", "dh"], check=False)
            print("Outputs disabled (OE latched high).")


def interactive(rig, sel, speed):
    print("Commands:\n"
          "  <angle>            move selected channels together\n"
          "  0:45 2:120 5:90    move specific channels together\n"
          "  all <angle>        move all 16 channels\n"
          "  ch <0,1,2|0-3|all> change selection (new channels snap to 90)\n"
          "  us <pulse>         raw pulse (us) on selected channels\n"
          "  on | off | x       enable / disable / e-stop    q = quit")
    rig.enable()
    rig.bring_up(sel)
    while True:
        try:
            tok = input(f"[ch {label(sel)}] > ").strip().lower().split()
        except EOFError:
            return
        if not tok:
            continue
        try:
            if tok[0] in ("q", "quit"):
                return
            elif tok[0] in ("x", "stop"):
                rig.all_off(); rig.disable()
                print("E-STOP: outputs disabled. 'on' to re-enable.")
            elif tok[0] == "on":
                rig.enable(); rig.bring_up(sel); print("enabled")
            elif tok[0] == "off":
                rig.disable(); print("disabled")
            elif tok[0] == "ch" and len(tok) > 1:
                sel = parse_channels(tok[1]); rig.bring_up(sel); print("selected", label(sel))
            elif tok[0] == "all" and len(tok) > 1:
                rig.ramp_many({c: float(tok[1]) for c in range(16)}, speed)
            elif tok[0] == "us" and len(tok) > 1:
                for c in sel:
                    rig.set_us(c, float(tok[1]))
            elif all(":" in t for t in tok):
                targets = {}
                for t in tok:
                    c, ang = t.split(":")
                    c = int(c)
                    if not 0 <= c <= 15:
                        raise ValueError
                    targets[c] = float(ang)
                rig.ramp_many(targets, speed)
            else:
                ang = float(tok[0])
                rig.ramp_many({c: ang for c in sel}, speed)
        except ValueError:
            print("?")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["center", "angle", "sweep", "wave", "scan", "interactive"])
    p.add_argument("--ch", type=parse_channels, default=None,
                   help="channels: 0 | 0,1,2 | 0-3 | all (default 0)")
    p.add_argument("--angle", type=float, default=90, help="target for 'angle' mode")
    p.add_argument("--speed", type=float, default=90, help="deg/s")
    p.add_argument("--cycles", type=int, default=2, help="sweep cycles")
    p.add_argument("--mirror", action="store_true", help="sweep: odd channels move opposite")
    p.add_argument("--amp", type=float, default=40, help="wave amplitude, degrees")
    p.add_argument("--freq", type=float, default=0.5, help="wave frequency, Hz")
    p.add_argument("--phase", type=float, default=0.6, help="wave phase step per channel, radians")
    p.add_argument("--duration", type=float, default=10, help="wave duration, seconds")
    p.add_argument("--channels", type=int, default=16, help="scan: channel count if --ch not given")
    p.add_argument("--hold", type=float, default=3, help="seconds to hold")
    p.add_argument("--min-us", type=float, default=450)
    p.add_argument("--max-us", type=float, default=2750)
    a = p.parse_args()

    chs = a.ch or [0]
    rig = Rig(a.min_us, a.max_us)
    try:
        rig.enable()                          # all duties are 0, so nothing moves yet
        if a.mode != "scan":
            rig.bring_up(chs)
        time.sleep(0.3)
        print("Channels:", label(chs))

        if a.mode == "center":
            print("Holding center; Ctrl+C to stop.")
            while True:
                time.sleep(1)
        elif a.mode == "angle":
            rig.ramp_many({c: a.angle for c in chs}, a.speed)
            time.sleep(a.hold)
        elif a.mode == "sweep":
            for _ in range(a.cycles):
                rig.ramp_many({c: (180 if (a.mirror and i % 2) else 0) for i, c in enumerate(chs)}, a.speed)
                rig.ramp_many({c: (0 if (a.mirror and i % 2) else 180) for i, c in enumerate(chs)}, a.speed)
            rig.ramp_many({c: 90 for c in chs}, a.speed)
        elif a.mode == "wave":
            t0 = time.time()
            while time.time() - t0 < a.duration:
                t = time.time() - t0
                for i, c in enumerate(chs):
                    rig.set_angle(c, 90 + a.amp * math.sin(2 * math.pi * a.freq * t - i * a.phase))
                time.sleep(0.01)
            rig.ramp_many({c: 90 for c in chs}, a.speed)
        elif a.mode == "scan":                # one channel at a time (lowest current draw)
            for ch in (a.ch or list(range(a.channels))):
                print("channel", ch)
                rig.ramp_many({ch: 60}, a.speed)
                rig.ramp_many({ch: 120}, a.speed)
                rig.ramp_many({ch: 90}, a.speed)
                rig.pca.channels[ch].duty_cycle = 0
                rig.pos.pop(ch, None)
        elif a.mode == "interactive":
            interactive(rig, chs, a.speed)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        rig.shutdown()


if __name__ == "__main__":
    main()
