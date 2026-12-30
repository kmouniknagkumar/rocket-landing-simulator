"""Step 1: 1D rocket landing with constant mass, gravity and on/off thrust."""
import matplotlib.pyplot as plt

G = 9.81          # gravity, m/s^2
MASS = 1000.0     # kg (constant for now)
THRUST = 20000.0  # N
H0 = 1000.0       # start altitude, m
V0 = 0.0          # start velocity, m/s (positive = up)
DT = 0.01         # time step, s


def ignition_altitude():
    """Altitude to light the engine so velocity reaches zero at the ground.
    Energy balance: (THRUST/MASS - G) * h = V0^2 / 2 + G * (H0 - h)
    """
    return (0.5 * V0**2 + G * H0) / (THRUST / MASS)


def step(h, v, a, dt):
    """Exact update for constant acceleration."""
    return h + v * dt + 0.5 * a * dt**2, v + a * dt


def simulate():
    t, h, v, burning = 0.0, H0, V0, False
    h_ign = ignition_altitude()
    log = [(t, h, v, 0.0)]

    while h > 1e-6 and (v < 0 or not burning):
        a = THRUST / MASS - G if burning else -G
        dt = DT
        h_new, v_new = step(h, v, a, dt)

        if not burning and h_new <= h_ign:
            # shorten this step so ignition happens at the right altitude
            dt = (v + (v**2 + 2 * G * (h - h_ign))**0.5) / G
            h_new, v_new = step(h, v, a, dt)
            burning = True
        elif burning and v_new > 0:
            # shorten the last step so it ends at zero velocity
            dt = -v / a
            h_new, v_new = step(h, v, a, dt)

        t, h, v = t + dt, h_new, v_new
        log.append((t, h, v, THRUST if burning else 0.0))

    return log


def main():
    log = simulate()
    t, h, v, thrust = zip(*log)
    print(f"Ignition altitude: {ignition_altitude():.1f} m")
    print(f"Touchdown: t = {t[-1]:.2f} s, h = {h[-1]:.3f} m, v = {v[-1]:.3f} m/s")

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(8, 8))
    for ax, data, label in zip(axes, (h, v, thrust),
                               ("Altitude (m)", "Velocity (m/s)", "Thrust (N)")):
        ax.plot(t, data)
        ax.set_ylabel(label)
        ax.grid(True)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle("1D rocket landing")
    fig.tight_layout()
    fig.savefig("landing_1d.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    main()
