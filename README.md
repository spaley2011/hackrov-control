# HackROV control code

Control code for the 6-thruster ROV: 4 corner thrusters angled 25° outward
(FL, FR, RL, RR) and 2 vertical thrusters (V1, V2), driven by a PCA9685 on the Pi.

```
Top view (front is up)

      FL \     / FR
          V1  V2
      RL /     \ RR
```

| Folder | Runs on | What it is |
|---|---|---|
| `topside/` | Laptop | `rov_topside.py`: reads the Xbox controller, mixes, sends 6 pulse widths over UDP |
| `pi/` | Raspberry Pi | `rov_pi.py`: receives pulses, caps them at 5.5–9.5% duty (1100–1900 µs), writes them to the PCA9685, goes to neutral after 0.3 s without packets |

Packet format: `FL,FR,RL,RR,V1,V2` as PWM duty cycle in %, UDP port 5005,
e.g. `7.500,7.500,7.500,7.500,8.000,8.000`.

Duty cycle is the pulse width as a share of the 20 ms (50 Hz) period. The PCA9685 is
12-bit, so the Pi writes `count = duty% / 100 × 4096` to each channel over I²C
(1 count ≈ 0.024% ≈ 4.9 µs).

| Duty | Pulse | 12-bit count | Meaning |
|---|---|---|---|
| 5.5% | 1100 µs | 225 | full reverse (limit) |
| 7.5% | 1500 µs | 307 | neutral / stop |
| 9.5% | 1900 µs | 389 | full forward (limit) |

Fast mode moves ±1.0% per full stick (200 µs), slow mode ±0.25% (50 µs).

## Controls

| Input | Action |
|---|---|
| Left stick | Forward/back, strafe |
| Right stick | Turn |
| RT / LT | Up / down |
| B | Toggle fast (±1.0%) / slow (±0.25%) |

## Setup

Pi: PCA9685 on I²C (0x40), OE on GPIO 17 (e-stop). Laptop: Xbox controller.

`requirements.txt` lists what each side needs (Pi: `adafruit-circuitpython-pca9685`,
`gpiozero`; laptop: `pygame`).

## Before the first run (props off)

1. Set `CHANNELS` in `pi/rov_pi.py` to the real wiring (currently placeholders 0–5).
2. Check each thruster's direction: corner thrusters should push the ROV forward,
   vertical ones up. Set `REVERSED` in `topside/rov_topside.py` for any that run the
   other way.
3. Check the controller map: `python3 topside/rov_topside.py --raw`. Fix the `AXIS_*` / `BTN_*`
   numbers if they differ.
4. Start `pi/rov_pi.py` first and power the ESCs during its 3 s neutral hold, then start
   `topside/rov_topside.py`.
5. Failsafe check: with thrusters spinning slowly, kill the laptop script or unplug the
   tether. They should stop within about 0.3 s.

## Not done yet

- Claw and claw-rotation servos (continuous rotation).
- Pool test and tuning.

Not tested on the real ROV yet.
