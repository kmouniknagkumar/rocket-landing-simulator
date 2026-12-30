"""Stage 1: rocket engine / nozzle model.

Extends the landing simulator towards a full launch-to-landing mission.
Given chamber conditions and a nozzle expansion ratio, this computes:
  - exit Mach number from the isentropic area-Mach relation (bisection)
  - exit pressure, temperature and velocity (isentropic relations)
  - choked mass flow through the throat
  - thrust  F = mdot * ve + (pe - pa) * Ae
  - specific impulse Isp, characteristic velocity c*, thrust coefficient Cf
and sweeps altitude to show why a nozzle that is perfect at sea level is
under-expanded in vacuum, and why a vacuum nozzle separates at sea level.

Concepts: choked flow, area-Mach relation, isentropic flow, pressure thrust,
over/under-expansion, flow separation (Summerfield criterion, pe/pa < ~0.4).
"""
import math
import matplotlib.pyplot as plt

G0 = 9.81            # m/s^2
PC = 7.0e6           # chamber pressure, Pa (70 bar)
TC = 3400.0          # chamber temperature, K
GAMMA = 1.20         # ratio of specific heats of exhaust gas
R_GAS = 350.0        # gas constant of exhaust, J/(kg K)
TARGET_THRUST = 20000.0   # N at sea level, matches landing steps 1-4
DESIGN_EPS = 12.0    # expansion ratio Ae/At the throat is sized for


def ambient_pressure(altitude):
    """Simple exponential atmosphere, Pa. Stage 2 replaces this with ISA."""
    return 101325.0 * math.exp(-altitude / 8500.0)


def area_ratio(mach, gamma=GAMMA):
    """Isentropic area ratio A/A* at a given Mach number."""
    term = (2.0 / (gamma + 1.0)) * (1.0 + (gamma - 1.0) / 2.0 * mach**2)
    return (1.0 / mach) * term ** ((gamma + 1.0) / (2.0 * (gamma - 1.0)))


def exit_mach(eps, gamma=GAMMA):
    """Supersonic root of A/A* = eps, found by bisection (Mach > 1)."""
    lo, hi = 1.0, 20.0
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        if area_ratio(mid, gamma) < eps:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def mass_flow(pc, tc, at, gamma=GAMMA, r=R_GAS):
    """Choked (sonic throat) mass flow, kg/s."""
    factor = math.sqrt(gamma / r) * (1.0 + (gamma - 1.0) / 2.0) ** (
        -(gamma + 1.0) / (2.0 * (gamma - 1.0))
    )
    return pc * at / math.sqrt(tc) * factor


def engine(eps, at, altitude=0.0, pc=PC, tc=TC, gamma=GAMMA, r=R_GAS):
    """Performance of one nozzle (expansion ratio eps, throat area at)."""
    me = exit_mach(eps, gamma)
    # Isentropic relations, chamber (stagnation) -> exit
    pe = pc * (1.0 + (gamma - 1.0) / 2.0 * me**2) ** (-gamma / (gamma - 1.0))
    te = tc / (1.0 + (gamma - 1.0) / 2.0 * me**2)
    ve = me * math.sqrt(gamma * r * te)
    mdot = mass_flow(pc, tc, at, gamma, r)
    ae = eps * at
    pa = ambient_pressure(altitude)
    thrust = mdot * ve + (pe - pa) * ae
    return {
        "eps": eps, "mach_exit": me, "pe": pe, "te": te, "ve": ve,
        "mdot": mdot, "ae": ae, "pa": pa, "thrust": thrust,
        "isp": thrust / (mdot * G0),
        "c_star": pc * at / mdot,
        "cf": thrust / (pc * at),
        "pe_pa": pe / pa if pa > 0 else float("inf"),
    }


def size_throat():
    """Throat area so the design nozzle gives TARGET_THRUST at sea level."""
    trial = engine(DESIGN_EPS, at=1.0, altitude=0.0)
    return TARGET_THRUST / trial["thrust"]  # thrust scales linearly with At


def main():
    at = size_throat()
    dt = 2.0 * math.sqrt(at / math.pi)
    print(f"Chamber: pc = {PC/1e5:.0f} bar, Tc = {TC:.0f} K, gamma = {GAMMA}")
    print(f"Throat diameter sized for {TARGET_THRUST:.0f} N at sea level "
          f"(eps = {DESIGN_EPS:.0f}): {dt*100:.1f} cm")
    print()
    print(f"{'eps':>5} {'Me':>5} {'pe (bar)':>9} {'ve (m/s)':>9} "
          f"{'F sea (kN)':>11} {'Isp sea (s)':>12} {'F vac (kN)':>11} "
          f"{'Isp vac (s)':>12} {'pe/pa sea':>10}")
    results = {}
    for eps in (6.0, 12.0, 30.0, 60.0):
        sea = engine(eps, at, altitude=0.0)
        vac = engine(eps, at, altitude=100_000.0)
        results[eps] = (sea, vac)
        warn = "  <- separation risk" if sea["pe_pa"] < 0.4 else ""
        print(f"{eps:5.0f} {sea['mach_exit']:5.2f} {sea['pe']/1e5:9.2f} "
              f"{sea['ve']:9.0f} {sea['thrust']/1000:11.2f} {sea['isp']:12.1f} "
              f"{vac['thrust']/1000:11.2f} {vac['isp']:12.1f} "
              f"{sea['pe_pa']:10.2f}{warn}")

    sea, vac = results[DESIGN_EPS]
    print()
    print("Hand checks (design nozzle, eps = 12):")
    print(f"  c* = pc*At/mdot = {sea['c_star']:.0f} m/s "
          f"(theory: sqrt(R*Tc)/Gamma = "
          f"{math.sqrt(R_GAS*TC)/(math.sqrt(GAMMA)*(1+(GAMMA-1)/2)**(-(GAMMA+1)/(2*(GAMMA-1)))):.0f} m/s)")
    print(f"  Cf sea level = {sea['cf']:.3f}, Cf vacuum = {vac['cf']:.3f}")
    print(f"  mdot = {sea['mdot']:.2f} kg/s, "
          f"F = mdot*ve + (pe-pa)*Ae = {sea['mdot']*sea['ve']:.0f} + "
          f"{(sea['pe']-sea['pa'])*sea['ae']:.0f} = {sea['thrust']:.0f} N")
    print(f"  Isp rises {sea['isp']:.0f} s (sea) -> {vac['isp']:.0f} s (vacuum) "
          f"for the same engine, only pa changed.")

    # Sweep altitude for each nozzle
    altitudes = [a * 1000.0 for a in range(0, 61, 2)]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))
    for eps in results:
        thrusts = [engine(eps, at, h)["thrust"] / 1000 for h in altitudes]
        isps = [engine(eps, at, h)["isp"] for h in altitudes]
        ratios = [engine(eps, at, h)["pe_pa"] for h in altitudes]
        label = f"eps = {eps:.0f}"
        axes[0].plot([h / 1000 for h in altitudes], thrusts, label=label)
        axes[1].plot([h / 1000 for h in altitudes], isps, label=label)
        axes[2].plot([h / 1000 for h in altitudes], ratios, label=label)
    axes[2].axhline(1.0, color="grey", linestyle="--", linewidth=1)
    axes[2].axhline(0.4, color="red", linestyle="--", linewidth=1)
    axes[2].set_ylim(0, 3)
    axes[2].text(42, 1.08, "pe = pa (perfectly expanded)", fontsize=8)
    axes[2].text(42, 0.48, "separation risk below ~0.4", fontsize=8, color="red")
    for ax, title, ylabel in zip(
        axes,
        ("Thrust vs altitude", "Isp vs altitude", "Exit/ambient pressure"),
        ("Thrust (kN)", "Isp (s)", "pe / pa"),
    ):
        ax.set_title(title)
        ax.set_xlabel("Altitude (km)")
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
        ax.legend()
    fig.suptitle("Stage 1: same chamber and throat, four nozzle sizes")
    fig.tight_layout()
    fig.savefig("engine.png", dpi=150)
    print("\nSaved engine.png")


if __name__ == "__main__":
    main()
