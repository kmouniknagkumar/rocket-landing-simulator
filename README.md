# Rocket Landing Simulator

A Python simulation of a powered vertical landing, built in stages.

## Step 1: 1D, constant mass (`landing_1d.py`)
- Gravity and on/off thrust
- Ignition altitude from an energy balance
- Result: ignite at 490.5 m, touch down at 20.0 s

## Step 2: fuel burn and drag (`landing_fuel_drag.py`)
- Variable mass (Isp 300 s), quadratic drag, constant air density
- RK4 integration; ignition altitude found by bisection
- Result: ignite at 282.4 m, touch down at 20.36 s, 46.9 kg fuel used

## Step 3: PID throttle control (`landing_pid.py`)
PID with feedforward and anti-windup tracks a planned velocity profile.

| Case (touchdown speed) | Open loop | PID |
|---|---|---|
| Nominal | 2.7 m/s | 1.2 m/s |
| 10% weak thrust | 30.1 m/s | 1.3 m/s |
| 50 kg heavier | 25.4 m/s | 1.2 m/s |
| 0.5 s late ignition | 34.4 m/s | 1.2 m/s |

Trade-off: nominal fuel use rises from 45 kg to 59 kg.

## Step 4: 2D landing with tilt control (`landing_2d.py`)
Throttle controls descent; engine gimbal controls tilt to steer to the pad.

| Start offset | Miss | Sideways speed at touchdown |
|---|---|---|
| 50 m | 0.1 m | 0.9 m/s |
| 100 m | 0.7 m | 2.8 m/s (still too fast) |

## Animation (`animate.py`)
![Landing animation](landing.gif)

## Results
![Fuel burn and drag](landing_fuel_drag.png)
![PID vs open loop](landing_pid.png)
![2D landing](landing_2d.png)

## Run
    pip install matplotlib
    python landing_1d.py
    python landing_fuel_drag.py
    python landing_pid.py
    python landing_2d.py
    python animate.py

## Limitations
Constant air density, perfect sensors, instant throttle from 0 to 100%.

## Next
Reduce sideways speed for large offsets; add wind and sensor noise.
