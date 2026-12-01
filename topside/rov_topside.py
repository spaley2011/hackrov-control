#!/usr/bin/env python3
r"""ROV topside. Runs on the laptop.

Reads the Xbox controller, mixes it for the 6 thrusters and sends the pulse
widths to the Pi (rov_pi.py). The Pi caps pulses at 1100-1900 us and goes to
neutral if packets stop for 0.3 s.

Thruster layout (top view, front is up):

      FL \     / FR     4 horizontal thrusters on the corners, each angled
          V1  V2        25 deg off the front-back axis, pointing outward
      RL /     \ RR     2 vertical thrusters: up/down by reversing spin

Controls:
    Left stick   forward/back, strafe left/right
    Right stick  turn
    RT / LT      up / down
    B            toggle fast/slow

Run with --raw to print raw axis/button numbers (to check the mapping).
Claw controls are not handled yet.
"""
import socket, sys, time
import pygame

PI_IP = "10.0.0.9"   # Replace with your Pi's IP DO NOT COMMIT THIS CHANGE
PI_PORT = 5005
SEND_HZ = 50

# ---- thrusters ----
# Packet order; must match THRUSTERS in rov_pi.py.
THRUSTERS = ["FL", "FR", "RL", "RR", "V1", "V2"]
# Set True for any thruster that pushes the wrong way. Test each one alone on the Pi:
#   ./pca esc interactive --ch <N>     then type 10, watch, type 0
# Corner thrusters should push the ROV forward, vertical ones should push it up.
REVERSED = {"FL": False, "FR": False, "RL": False, "RR": False, "V1": False, "V2": False}
NEUTRAL_US = 1500
LIMIT_US = (1100, 1900)   # Blue Robotics Basic ESC range
FAST_SPAN_US = 200        # pulse offset per full stick, fast mode (last year's 200)
SLOW_SPAN_US = 50         # same, slow mode (last year's 50)
SLEW_US_PER_S = 2000      # max pulse change per second (last year: 20 us per 10 ms)

# ---- controller map: last year's (Xbox over Bluetooth on Mac). Check with --raw. ----
AXIS_STRAFE = 0
AXIS_FORWARD = 1     # inverted: stick up reads -1
AXIS_TURN = 2
AXIS_LT = 4          # down
AXIS_RT = 5          # up
BTN_SPEED = 1        # B
DEADZONE = 0.1


def deadzone(v):
    return 0.0 if abs(v) < DEADZONE else v


def mix(f, s, r, z):
    """Stick values -> thruster commands (1 = one full stick's worth).

    Positive command = corner thruster pushes the ROV forward,
    vertical thruster pushes it up. With the 25 deg outward angle:
      forward: all four corners push forward
      strafe right: FL and RR pull back, FR and RL push forward
                    (their sideways parts add up, forward parts cancel)
      turn right: left side forward, right side back
    Same approach as last year: add them up, then cap each thruster on its own.
    """
    return {
        "FL": f - s + r,
        "FR": f + s - r,
        "RL": f + s + r,
        "RR": f - s - r,
        "V1": z,
        "V2": z,
    }


def to_us(name, cmd, span):
    if REVERSED[name]:
        cmd = -cmd
    return max(LIMIT_US[0], min(LIMIT_US[1], NEUTRAL_US + cmd * span))


def send(sock, pulses):
    msg = ",".join(str(round(pulses[n])) for n in THRUSTERS)
    sock.sendto(msg.encode(), (PI_IP, PI_PORT))


def raw_mode(js):
    print("Raw controller values. Ctrl+C to stop.")
    while True:
        pygame.event.pump()
        axes = " ".join(f"{i}:{js.get_axis(i):+.2f}" for i in range(js.get_numaxes()))
        btns = " ".join(str(i) for i in range(js.get_numbuttons()) if js.get_button(i))
        print(f"axes {axes} | buttons held: {btns or '-'}")
        time.sleep(0.2)


def main():
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        print("No controller found.")
        return
    js = pygame.joystick.Joystick(0)
    js.init()
    print("Controller:", js.get_name())

    if "--raw" in sys.argv:
        try:
            raw_mode(js)
        except KeyboardInterrupt:
            pass
        return

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cur = {n: float(NEUTRAL_US) for n in THRUSTERS}
    fast, b_prev = True, 0
    last_t = last_print = time.monotonic()
    print(__doc__.split("Run with")[0].split("Controls:")[1])

    try:
        while True:
            pygame.event.pump()

            f = deadzone(-js.get_axis(AXIS_FORWARD))
            s = deadzone(js.get_axis(AXIS_STRAFE))
            r = deadzone(js.get_axis(AXIS_TURN))
            # Last year's trigger handling: RT minus LT, clamped to -1..1.
            z = deadzone(max(-1.0, min(1.0, js.get_axis(AXIS_RT) - js.get_axis(AXIS_LT))))

            b = js.get_button(BTN_SPEED)
            if b and not b_prev:
                fast = not fast
                print("Speed:", "FAST" if fast else "slow")
            b_prev = b

            # Mix, then ramp each thruster toward its target.
            now = time.monotonic()
            step = SLEW_US_PER_S * (now - last_t)
            last_t = now
            span = FAST_SPAN_US if fast else SLOW_SPAN_US
            for n, c in mix(f, s, r, z).items():
                target = to_us(n, c, span)
                cur[n] += max(-step, min(step, target - cur[n]))

            send(sock, cur)

            if now - last_print >= 0.5:
                last_print = now
                print(f"[{'FAST' if fast else 'slow'}] "
                      + "  ".join(f"{n}:{cur[n]:.0f}" for n in THRUSTERS))

            time.sleep(1 / SEND_HZ)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        # Stop explicitly; the Pi's failsafe also stops everything if this never arrives.
        for _ in range(3):
            send(sock, {n: NEUTRAL_US for n in THRUSTERS})
            time.sleep(0.02)
        sock.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
