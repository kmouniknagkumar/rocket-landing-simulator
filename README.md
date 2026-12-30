# Rocket Launch & Landing Simulator

A Python simulation of a reusable rocket stage, built in stages: engine and
nozzle first, then ascent, descent and a powered vertical landing. Each stage
states the theory it uses, checks itself against a hand calculation, and
produces a plot.

**Roadmap:** 1. Engine/nozzle ✅ · 2. Atmosphere & aerodynamics · 3. Ascent
(gravity turn) · 4. Staging, coast & re-entry · 5. Landing ✅ · 6. Animated
mission dashboard

## Stage 1: Engine and nozzle (`engine.py`)

Concepts: choked flow, isentropic area–Mach relation, pressure thrust,
over/under-expansion, flow separation.

Chamber: pc = 70 bar, Tc = 3400 K, γ = 1.20, R = 350 J/(kg·K). The throat
(4.8 cm diameter) is sized so the design nozzle (expansion ratio ε = Ae/At
= 12) gives 20 kN at sea level — the same thrust the landing steps assume.

Theory used:

- Area–Mach: A/A* = (1/M) · [ (2/(γ+1)) · (1 + (γ−1)/2 · M²) ]^((γ+1)/(2(γ−1)))
  — solved for the supersonic exit Mach by bisection.
- Exit pressure/temperature: isentropic relations from chamber stagnation
  conditions; exit velocity ve = Me · √(γ·R·Te).
- Choked mass flow: ṁ = pc·At/√Tc · √(γ/R) · (1 + (γ−1)/2)^(−(γ+1)/(2(γ−1)))
- Thrust: F = ṁ·ve + (pe − pa)·Ae · Isp = F/(ṁ·g0) · c* = pc·At/ṁ · Cf = F/(pc·At)

Same chamber and throat, four nozzle sizes:

| ε | Me | pe (bar) | ve (m/s) | F sea (kN) | Isp sea (s) | F vac (kN) | Isp vac (s) | pe/pa sea |
|---|---|---|---|---|---|---|---|---|
| 6 | 2.92 | 1.74 | 2562 | 19.93 | 272 | 21.03 | 287 | 1.72 |
| 12 | 3.41 | 0.69 | 2769 | 20.00 | 273 | 22.18 | 303 | 0.68 |
| 30 | 4.04 | 0.21 | 2975 | 17.92 | 244 | 23.38 | 319 | 0.21 ⚠ separation |
| 60 | 4.52 | 0.09 | 3097 | 13.17 | 180 | 24.09 | 329 | 0.09 ⚠ separation |

What this shows:

- A bigger nozzle always wins in vacuum (Isp 287 → 329 s), because the gas
  expands to a higher velocity.
- At sea level the big nozzles lose: exit pressure far below ambient gives a
  negative pressure-thrust term, and below pe/pa ≈ 0.4 (Summerfield
  criterion) the flow separates from the nozzle wall — unsteady, damaging,
  and the model itself stops being valid there.
- The design nozzle (ε = 12) is slightly over-expanded at sea level
  (pe/pa = 0.68), perfectly expanded at a few km altitude, and its Isp
  rises 273 s → 303 s from sea level to vacuum with nothing changing but
  ambient pressure. That is why real first stages and vacuum upper stages
  use different nozzle sizes.
- Note: the landing steps assumed Isp = 300 s. This engine gives 273 s at
  sea level, so landing fuel use is optimistic; coupling the engine model
  into the landing is a planned fix.

Hand check: c* = pc·At/ṁ = 1682 m/s, matching √(R·Tc)/Γ = 1682 m/s;
Cf = 1.59 at sea level, 1.77 in vacuum; F = ṁ·ve + (pe−pa)·Ae
= 20696 − 696 = 20000 N. ✅

![Engine performance vs altitude](engine.png)

## Landing steps 1–4

### Step 1: 1D, constant mass (`landing_1d.py`)
- Gravity and on/off thrust
- Ignition altitude from an energy balance
- Result: ignite at 490.5 m, touch down at 20.0 s

### Step 2: fuel burn and drag (`landing_fuel_drag.py`)
- Variable mass (Isp 300 s), quadratic drag, constant air density
- RK4 integration; ignition altitude found by bisection
- Result: ignite at 282.4 m, touch down at 20.36 s, 46.9 kg fuel used

### Step 3: PID throttle control (`landing_pid.py`)
PID with feedforward and anti-windup tracks a planned velocity profile.

| Case (touchdown speed) | Open loop | PID |
|---|---|---|
| Nominal | 2.7 m/s | 1.2 m/s |
| 10% weak thrust | 30.1 m/s | 1.3 m/s |
| 50 kg heavier | 25.4 m/s | 1.2 m/s |
| 0.5 s late ignition | 34.4 m/s | 1.2 m/s |

Trade-off: nominal fuel use rises from 45 kg to 59 kg.

### Step 4: 2D landing with tilt control (`landing_2d.py`)
Throttle controls descent; engine gimbal controls tilt to steer to the pad.

| Start offset | Miss | Sideways speed at touchdown |
|---|---|---|
| 50 m | 0.1 m | 0.9 m/s |
| 100 m | 0.7 m | 2.8 m/s (still too fast) |

### Animation (`animate.py`)
![Landing animation](landing.gif)

### Landing results
![Fuel burn and drag](landing_fuel_drag.png)
![PID vs open loop](landing_pid.png)
![2D landing](landing_2d.png)

## Run
    pip install matplotlib
    python engine.py
    python landing_1d.py
    python landing_fuel_drag.py
    python landing_pid.py
    python landing_2d.py
    python animate.py

## Limitations
Ideal-gas isentropic nozzle (no chemistry, no boundary layer, no cooling);
exponential atmosphere in Stage 1 (ISA model is Stage 2); constant air
density in the landing; perfect sensors; instant throttle from 0 to 100%.

## Next
Stage 2: ISA atmosphere, Mach-dependent drag, max-Q. Then ascent with a
gravity turn, staging/coast/re-entry, and an animated mission dashboard.
Also: reduce sideways landing speed for large offsets; add wind and sensor
noise; couple the Stage 1 engine Isp into the landing model.
