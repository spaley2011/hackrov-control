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
| `pi/` | Raspberry Pi | `rov_pi.py`: receives pulses, caps them at 1100–1900 µs, writes them to the PCA9685, goes to neutral after 0.3 s without packets |
| `pi/` | Raspberry Pi | Bench tools: `pca_tester.py`, `pca_cal.py`, `pca_esc.py` and the `pca` launcher |

Packet format: `FL,FR,RL,RR,V1,V2` in microseconds, UDP port 5005.

## Controls

| Input | Action |
|---|---|
| Left stick | Forward/back, strafe |
| Right stick | Turn |
| RT / LT | Up / down |
| B | Toggle fast (200) / slow (50) |

## Setup

Pi: PCA9685 on I²C (0x40), OE on GPIO 17 (e-stop).

    pip install -r pi/requirements.txt

Laptop:

    pip install -r topside/requirements.txt

## Before the first run (props off)

1. Set `CHANNELS` in `pi/rov_pi.py` to the real wiring (currently placeholders 0–5).
2. Test each thruster alone: `./pca esc interactive --ch N`, throttle 10. Corner thrusters
   should push the ROV forward, vertical ones up. Set `REVERSED` in `topside/rov_topside.py`
   for any that run the other way.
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
