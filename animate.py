"""Step 5: animate the 2D landing and save it as a GIF."""
import math
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from landing_2d import simulate, A_REF, V_TD

FPS, SKIP = 20, 5                    # one frame per 5 steps = real time
XLIM, ZLIM, LENGTH = (-120, 120), (-40, 1100), 60


def main():
    logs = [simulate(x0)[0] for x0 in (-100.0, 50.0)]
    fig, ax = plt.subplots(figsize=(5, 7), dpi=90)
    ax.set(xlim=XLIM, ylim=ZLIM, xlabel="Horizontal position (m)", ylabel="Altitude (m)")
    ax.axhline(0, color="saddlebrown")
    ax.plot([-10, 10], [0, 0], color="black", linewidth=6)    # landing pad
    info = ax.text(0.03, 0.97, "", transform=ax.transAxes, va="top", family="monospace")
    rockets = []
    for log, color in zip(logs, ("tab:blue", "tab:green")):
        trail, = ax.plot([], [], color=color, alpha=0.4)
        body, = ax.plot([], [], color=color, linewidth=7, solid_capstyle="round")
        flame, = ax.plot([], [], color="orange", linewidth=4)
        burn = next(i for i, s in enumerate(log)
                    if s[4] <= -math.sqrt(V_TD**2 + 2 * A_REF * s[2]))
        rockets.append((log, trail, body, flame, burn))
    fig.tight_layout()

    # stretch sideways offsets so the drawn tilt matches the true angle on screen
    box = ax.get_window_extent()
    ratio = ((XLIM[1] - XLIM[0]) / box.width) / ((ZLIM[1] - ZLIM[0]) / box.height)

    def update(i):
        for n, (log, trail, body, flame, burn) in enumerate(rockets):
            k = min(i, len(log) - 1)
            t, x, z, vx, vz, th = log[k]
            z = max(z, 0.0)
            dx, dz = LENGTH * math.sin(th) * ratio, LENGTH * math.cos(th)
            trail.set_data([s[1] for s in log[:k + 1]], [s[2] for s in log[:k + 1]])
            body.set_data([x, x + dx], [z, z + dz])
            on = burn <= k < len(log) - 1
            flame.set_data([x, x - 0.6 * dx] if on else [], [z, z - 0.6 * dz] if on else [])
            if n == 0:
                info.set_text(f"t   {t:5.1f} s\nalt {z:5.0f} m\nvz  {vz:5.1f} m/s")
        return []

    last = max(len(log) for log in logs) - 1
    frames = list(range(0, last, SKIP)) + [last] * FPS      # hold the final frame
    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / FPS)
    anim.save("landing.gif", writer=PillowWriter(fps=FPS))
    print("Saved landing.gif")
    plt.show()


if __name__ == "__main__":
    main()
