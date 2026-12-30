"""Step 2: 1D rocket landing with fuel burn and drag."""
import matplotlib.pyplot as plt

G = 9.81          # gravity, m/s^2
M0 = 1000.0       # initial mass, kg
THRUST = 20000.0  # N
ISP = 300.0       # specific impulse, s
RHO = 1.225       # air density, kg/m^3 (constant)
CD = 0.75         # drag coefficient
AREA = 2.0        # reference area, m^2
H0 = 1000.0       # start altitude, m
DT = 0.01         # time step, s


def derivatives(state, burning):
    h, v, m = state
    thrust = THRUST if burning else 0.0
    drag = -0.5 * RHO * CD * AREA * v * abs(v)   # opposes motion
    return v, (thrust + drag) / m - G, -thrust / (ISP * G)


def rk4(state, burning, dt):
    """Fourth-order Runge-Kutta step."""
    def shift(k, f):
        return [s + f * dt * d for s, d in zip(state, k)]
    k1 = derivatives(state, burning)
    k2 = derivatives(shift(k1, 0.5), burning)
    k3 = derivatives(shift(k2, 0.5), burning)
    k4 = derivatives(shift(k3, 1.0), burning)
    return [s + dt / 6 * (a + 2 * b + 2 * c + d)
            for s, a, b, c, d in zip(state, k1, k2, k3, k4)]


def simulate(h_ign):
    """Fall, light the engine at h_ign, stop when descent stops."""
    t, state, burning = 0.0, [H0, 0.0, M0], False
    log = [(t, *state)]
    while True:
        dt = DT
        new = rk4(state, burning, dt)
        if not burning and new[0] <= h_ign:
            dt *= (state[0] - h_ign) / (state[0] - new[0])
            new = rk4(state, False, dt)
            burning = True
        elif burning and new[1] >= 0:
            dt *= -state[1] / (new[1] - state[1])
            new = rk4(state, True, dt)
            log.append((t + dt, *new))
            return log
        t, state = t + dt, new
        log.append((t, *state))


def find_ignition_altitude():
    """Bisection: stop height is > 0 if lit too high, < 0 if too low."""
    low, high = 0.0, H0
    for _ in range(40):
        mid = 0.5 * (low + high)
        if simulate(mid)[-1][1] > 0:
            high = mid
        else:
            low = mid
    return 0.5 * (low + high)


def main():
    h_ign = find_ignition_altitude()
    log = simulate(h_ign)
    t, h, v, m = zip(*log)
    print(f"Ignition altitude: {h_ign:.1f} m")
    print(f"Touchdown: t = {t[-1]:.2f} s, h = {h[-1]:.3f} m, v = {v[-1]:.3f} m/s")
    print(f"Fuel used: {M0 - m[-1]:.1f} kg")

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(8, 8))
    for ax, data, label in zip(axes, (h, v, m),
                               ("Altitude (m)", "Velocity (m/s)", "Mass (kg)")):
        ax.plot(t, data)
        ax.set_ylabel(label)
        ax.grid(True)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle("1D landing with fuel burn and drag")
    fig.tight_layout()
    fig.savefig("landing_fuel_drag.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    main()
