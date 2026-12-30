"""Step 4: 2D landing on a target using throttle and engine gimbal."""
import math
import matplotlib.pyplot as plt

G, M0, THRUST, ISP, H0 = 9.81, 1000.0, 20000.0, 300.0, 1000.0
DRAG_K = 0.5 * 1.225 * 0.75 * 2.0       # 0.5 * rho * Cd * A
ARM, INERTIA = 2.0, 2000.0              # engine-to-CG distance (m), kg m^2
DT = 0.01
A_REF, V_TD = 6.0, 1.0                  # planned braking, touchdown speed
MAX_TILT, MAX_GIMBAL = math.radians(15), math.radians(8)


def clip(value, limit):
    return max(-limit, min(limit, value))


def simulate(x0):
    """Start x0 metres to the side of the pad, upright and at rest."""
    t, x, z, vx, vz, th, om, m = 0.0, x0, H0, 0.0, 0.0, 0.0, 0.0, M0
    integral, burning = 0.0, False
    log = [(t, x, z, vx, vz, th)]
    while z > 0 and t < 120:
        v_ref = -math.sqrt(V_TD**2 + 2 * A_REF * z)
        burning = burning or vz <= v_ref
        u, gimbal = 0.0, 0.0
        if burning:
            # Throttle: PI on vertical speed, with feedforward
            err = v_ref - vz
            raw = (M0 * (G + A_REF) / THRUST + 0.2 * err + 0.05 * integral) / math.cos(th)
            u = max(0.0, min(raw, 1.0))
            if raw == u:
                integral += err * DT
            # Outer loop: reach x = 0, vx = 0 by the time-to-go
            t_go = max(2 * z / (abs(vz) + V_TD), 2.0)
            ax_cmd = -(6 * x / t_go**2 + 4 * vx / t_go)
            th_cmd = clip(math.atan2(ax_cmd, G + A_REF), MAX_TILT) if z > 5 else 0.0
            # Inner loop: tilt error -> gimbal angle
            alpha = 16.0 * (th_cmd - th) - 7.0 * om
            torque_max = max(u * THRUST * ARM, 1.0)
            gimbal = -clip(math.asin(clip(alpha * INERTIA / torque_max, 1.0)), MAX_GIMBAL)
        thrust = u * THRUST
        speed = math.hypot(vx, vz)
        ax = (thrust * math.sin(th + gimbal) - DRAG_K * speed * vx) / m
        az = (thrust * math.cos(th + gimbal) - DRAG_K * speed * vz) / m - G
        om += -thrust * math.sin(gimbal) * ARM / INERTIA * DT
        th += om * DT
        vx, vz = vx + ax * DT, vz + az * DT
        x, z = x + vx * DT, z + vz * DT
        m -= thrust / (ISP * G) * DT
        t += DT
        log.append((t, x, z, vx, vz, th))
    return log, M0 - m


def main():
    fig, (path, tilt) = plt.subplots(1, 2, figsize=(11, 5))
    for x0 in (-100.0, -50.0, 50.0, 100.0):
        log, fuel = simulate(x0)
        t, x, z, vx, vz, th = zip(*log)
        print(f"Start {x0:+.0f} m: miss {x[-1]:+.1f} m, vz {vz[-1]:.1f} m/s, "
              f"vx {vx[-1]:+.1f} m/s, tilt {math.degrees(th[-1]):+.1f} deg, fuel {fuel:.0f} kg")
        path.plot(x, z, label=f"start {x0:+.0f} m")
        tilt.plot(t, [math.degrees(a) for a in th])
    path.plot(0, 0, "kx", markersize=10)
    path.set(xlabel="Horizontal position (m)", ylabel="Altitude (m)", title="Flight path")
    tilt.set(xlabel="Time (s)", ylabel="Tilt (deg)", title="Rocket tilt")
    path.legend()
    for ax in (path, tilt):
        ax.grid(True)
    fig.tight_layout()
    fig.savefig("landing_2d.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    main()
