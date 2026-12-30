"""Step 3: PID throttle control versus the open-loop burn, with errors added."""
import matplotlib.pyplot as plt

G, M0, THRUST, ISP, H0 = 9.81, 1000.0, 20000.0, 300.0, 1000.0
DRAG_K = 0.5 * 1.225 * 0.75 * 2.0   # 0.5 * rho * Cd * A
DT = 0.01
H_IGN = 282.4                       # open-loop ignition altitude from step 2
A_REF, V_TD = 6.0, 1.0              # planned braking (m/s^2), touchdown speed (m/s)
KP, KI, KD = 0.20, 0.05, 0.01


def v_ref(h):
    """Planned velocity at altitude h (negative = down)."""
    return -(V_TD**2 + 2 * A_REF * max(h, 0.0))**0.5


def simulate(use_pid, thrust_factor=1.0, extra_mass=0.0, delay=0.0):
    t, h, v, m = 0.0, H0, 0.0, M0 + extra_mass
    integral, prev_err, t_trigger = 0.0, None, None
    log = [(t, h, v, 0.0)]
    while h > 0 and t < 120:
        if t_trigger is None:
            if (v <= v_ref(h)) if use_pid else (h <= H_IGN):
                t_trigger = t
        u = 0.0
        if t_trigger is not None and t >= t_trigger + delay:
            if use_pid:
                err = v_ref(h) - v          # > 0 means falling too fast
                deriv = 0.0 if prev_err is None else (err - prev_err) / DT
                prev_err = err
                feedforward = M0 * (G + A_REF) / THRUST
                raw = feedforward + KP * err + KI * integral + KD * deriv
                u = min(max(raw, 0.0), 1.0)
                if raw == u:                # anti-windup
                    integral += err * DT
            else:
                u = 1.0
        thrust = u * THRUST * thrust_factor
        a = (thrust - DRAG_K * v * abs(v)) / m - G
        v_new = v + a * DT
        h += 0.5 * (v + v_new) * DT
        v = v_new
        m -= u * THRUST / (ISP * G) * DT
        t += DT
        log.append((t, h, v, u))
        if not use_pid and u > 0 and v >= 0:  # open loop: engine stops, hovering over
            break
    return log, M0 + extra_mass - m


CASES = {
    "Nominal": {},
    "10% weak thrust": {"thrust_factor": 0.9},
    "50 kg heavier": {"extra_mass": 50.0},
    "0.5 s late ignition": {"delay": 0.5},
}


def main():
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), sharex=True, sharey=True)
    print(f"{'Case':22}{'Open loop':>22}{'PID':>22}")
    for ax, (name, kw) in zip(axes.flat, CASES.items()):
        row = f"{name:22}"
        for use_pid, label in ((False, "Open loop"), (True, "PID")):
            log, fuel = simulate(use_pid, **kw)
            t, h, v, u = zip(*log)
            ax.plot(t, v, label=label)
            if h[-1] > 0.5:
                result = f"stops {h[-1]:.1f} m up"
            else:
                result = f"{abs(v[-1]):.1f} m/s, {fuel:.0f} kg"
            row += f"{result:>22}"
        print(row)
        ax.set_title(name)
        ax.grid(True)
        ax.legend()
    fig.supxlabel("Time (s)")
    fig.supylabel("Velocity (m/s)")
    fig.tight_layout()
    fig.savefig("landing_pid.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    main()
