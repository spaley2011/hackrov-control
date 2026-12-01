#!/usr/bin/env python3
"""ROV receiver. Runs on the Pi.

Receives 6 thruster pulse widths from rov_topside.py over UDP and writes them
to the PCA9685. All mixing happens on the laptop.

Packet: "FL,FR,RL,RR,V1,V2" in microseconds, e.g. "1500,1500,1500,1500,1600,1600"
Pulses are capped at 1100-1900 us no matter what arrives.
If no valid packet arrives for FAILSAFE_S, every thruster goes to neutral.

Claw servos are not handled yet.
RUN WITH PROPS REMOVED until every thruster's direction has been checked.
"""
import math, signal, socket, subprocess, sys, time
import board, busio
from adafruit_pca9685 import PCA9685
from gpiozero import OutputDevice

# ------------------------------------------------------------------ config
# PCA9685 channels -- NOT DECIDED YET, set these to match the wiring.
# Order must match the packet order from the laptop.
THRUSTERS = ["FL", "FR", "RL", "RR", "V1", "V2"]
CHANNELS = {"FL": 0, "FR": 1, "RL": 2, "RR": 3, "V1": 4, "V2": 5}

PORT = 5005
NEUTRAL_US = 1500
LIMIT_US = (1100, 1900)   # Blue Robotics Basic ESC range; nothing goes outside this
FAILSAFE_S = 0.3          # no packet for this long -> all thrusters neutral
ARM_S = 3                 # hold neutral this long at startup so the ESCs arm
LOOP_S = 0.02             # 50 Hz, same rate as the PWM itself
PRINT_S = 0.5             # status line every half second
# -------------------------------------------------------------------------

OE_PIN = 17               # PCA9685 output enable: high = all outputs off (e-stop)
PWM_HZ = 50
PERIOD_US = 1_000_000 / PWM_HZ


class Rig:
    """PCA9685 driver. Outputs stay disabled (OE high) until enable()."""

    def __init__(self, min_us, max_us):
        self.min_us, self.max_us = min_us, max_us
        # active_high=False: .on() drives OE low (enabled), .off() drives it high (disabled)
        self.oe = OutputDevice(OE_PIN, active_high=False, initial_value=False)
        self.pca = PCA9685(busio.I2C(board.SCL, board.SDA))
        self.pca.frequency = PWM_HZ
        self.all_off()                       # clear any leftover pulses
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    def set_us(self, ch, us):
        us = max(self.min_us, min(self.max_us, us))
        self.pca.channels[ch].duty_cycle = int(us / PERIOD_US * 0xFFFF)

    def enable(self):
        self.oe.on()

    def all_off(self):
        for ch in range(16):
            self.pca.channels[ch].duty_cycle = 0

    def shutdown(self):
        try:
            self.all_off()
            self.oe.off()
            self.pca.deinit()
            self.oe.close()
        finally:
            # keep OE driven HIGH after exit so outputs stay disabled
            subprocess.run(["pinctrl", "set", str(OE_PIN), "op", "dh"], check=False)
            print("Outputs disabled (OE latched high).")


def parse(data):
    """'1500,1500,...' (6 values) -> list of pulses, or None if the packet is bad."""
    try:
        vals = [float(x) for x in data.decode().strip().split(",")]
    except (UnicodeDecodeError, ValueError):
        return None
    if len(vals) != len(THRUSTERS) or not all(math.isfinite(v) for v in vals):
        return None
    return [max(LIMIT_US[0], min(LIMIT_US[1], round(v))) for v in vals]


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT))
    sock.setblocking(False)

    rig = Rig(*LIMIT_US)
    cur = {n: NEUTRAL_US for n in THRUSTERS}
    written = {}

    def write():
        for n, us in cur.items():
            if written.get(n) != us:         # only talk to the board when something changed
                rig.set_us(CHANNELS[n], us)
                written[n] = us

    try:
        write()                              # neutral is written BEFORE outputs are enabled
        rig.enable()
        print(f"Holding neutral for {ARM_S} s so the ESCs arm...")
        time.sleep(ARM_S)
        while True:                          # throw away anything sent while arming
            try:
                sock.recvfrom(1024)
            except BlockingIOError:
                break
        print(f"Listening on UDP port {PORT}. Ctrl+C to stop.")

        last_rx = 0.0
        failsafe = True
        last_print = time.monotonic()

        while True:
            # Read everything waiting; keep only the newest valid packet.
            while True:
                try:
                    data, _ = sock.recvfrom(1024)
                except BlockingIOError:
                    break
                p = parse(data)
                if p:
                    cur = dict(zip(THRUSTERS, p))
                    last_rx = time.monotonic()

            now = time.monotonic()
            if now - last_rx > FAILSAFE_S:
                if not failsafe:
                    print("FAILSAFE: no packets from topside, thrusters to neutral")
                failsafe = True
                cur = {n: NEUTRAL_US for n in THRUSTERS}
            elif failsafe:
                print("Link OK")
                failsafe = False

            write()

            if now - last_print >= PRINT_S:
                last_print = now
                tag = "FAILSAFE" if failsafe else "ok"
                print(f"[{tag}] " + "  ".join(f"{n}:{cur[n]}" for n in THRUSTERS))

            time.sleep(LOOP_S)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            cur = {n: NEUTRAL_US for n in THRUSTERS}
            written.clear()
            write()
            time.sleep(0.5)
        except Exception:
            pass
        rig.shutdown()                       # all channels off, OE latched high
        sock.close()


if __name__ == "__main__":
    main()
