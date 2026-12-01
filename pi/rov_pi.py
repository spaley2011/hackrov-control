#!/usr/bin/env python3
"""ROV receiver. Runs on the Pi.

Receives 6 thruster pulse widths from rov_topside.py over UDP and writes them
to the PCA9685. All mixing happens on the laptop.

Packet: "FL,FR,RL,RR,V1,V2" as PWM duty cycle in percent of the 20 ms (50 Hz) period,
e.g. "7.500,7.500,7.500,7.500,8.000,8.000". 7.5% = 1500 us = neutral.
Duty is capped at 5.5-9.5% (1100-1900 us) no matter what arrives.
The PCA9685 is 12-bit: each channel's pulse is a count out of 4096 per period,
so count = duty% / 100 * 4096 (1 count = 0.0244% = about 4.9 us).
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
NEUTRAL_PCT = 7.5         # 1500 us
LIMIT_PCT = (5.5, 9.5)    # 1100-1900 us, Blue Robotics Basic ESC range; nothing goes outside this
FAILSAFE_S = 0.3          # no packet for this long -> all thrusters neutral
ARM_S = 3                 # hold neutral this long at startup so the ESCs arm
LOOP_S = 0.02             # 50 Hz, same rate as the PWM itself
PRINT_S = 0.5             # status line every half second
# -------------------------------------------------------------------------

OE_PIN = 17               # PCA9685 output enable: high = all outputs off (e-stop)
PWM_HZ = 50
PCA_STEPS = 4096          # PCA9685 PWM resolution (12-bit)


class Rig:
    """PCA9685 driver. Outputs stay disabled (OE high) until enable()."""

    def __init__(self):
        # active_high=False: .on() drives OE low (enabled), .off() drives it high (disabled)
        self.oe = OutputDevice(OE_PIN, active_high=False, initial_value=False)
        self.pca = PCA9685(busio.I2C(board.SCL, board.SDA))
        self.pca.frequency = PWM_HZ
        self.all_off()                       # clear any leftover pulses
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    def set_count(self, ch, count):
        """Write a 12-bit on-count (0-4095) to a channel.
        The Adafruit library takes a 16-bit duty_cycle and shifts it right by 4
        before writing the LEDn_OFF register over I2C, so shift left by 4 here."""
        self.pca.channels[ch].duty_cycle = count << 4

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
    """'7.5,7.5,...' (6 duty-cycle %) -> list of %, or None if the packet is bad."""
    try:
        vals = [float(x) for x in data.decode().strip().split(",")]
    except (UnicodeDecodeError, ValueError):
        return None
    if len(vals) != len(THRUSTERS) or not all(math.isfinite(v) for v in vals):
        return None
    if not all(0 <= v <= 100 for v in vals):
        return None   # not percentages (e.g. an old script sending 1500 us): ignore, don't cap to full power
    return [max(LIMIT_PCT[0], min(LIMIT_PCT[1], v)) for v in vals]


def pct_to_count(pct):
    """Duty cycle % -> PCA9685 12-bit count, capped to the ESC range."""
    pct = max(LIMIT_PCT[0], min(LIMIT_PCT[1], pct))
    return round(pct / 100 * PCA_STEPS)


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT))
    sock.setblocking(False)

    rig = Rig()
    cur = {n: NEUTRAL_PCT for n in THRUSTERS}
    written = {}

    def write():
        for n, pct in cur.items():
            count = pct_to_count(pct)
            if written.get(n) != count:      # only talk to the board when something changed
                rig.set_count(CHANNELS[n], count)
                written[n] = count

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
                cur = {n: NEUTRAL_PCT for n in THRUSTERS}
            elif failsafe:
                print("Link OK")
                failsafe = False

            write()

            if now - last_print >= PRINT_S:
                last_print = now
                tag = "FAILSAFE" if failsafe else "ok"
                print(f"[{tag}] " + "  ".join(f"{n}:{cur[n]:.2f}%" for n in THRUSTERS))

            time.sleep(LOOP_S)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            cur = {n: NEUTRAL_PCT for n in THRUSTERS}
            written.clear()
            write()
            time.sleep(0.5)
        except Exception:
            pass
        rig.shutdown()                       # all channels off, OE latched high
        sock.close()


if __name__ == "__main__":
    main()
