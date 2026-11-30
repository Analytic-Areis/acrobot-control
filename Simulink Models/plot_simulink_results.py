"""Per-case plots of the Simulink runs: joint angles (JT) and elbow torque.

Reads results/*.csv (written by make_simulink_figures.m) and writes PNGs into
plots/<Model>/ next to this script (or into the folder given with --out):

    OpenLoop/OpenLoop_E1_JT.png, OpenLoop_E3_JT.png       nonlinear vs. linear State-Space block
    LQR/LQR_E3_<a>deg_JT.png, LQR_E3_<a>deg_Torque.png    upright LQR from a = 2, 5.5, 7.5 deg
    SwingUp/SwingUp_3deg_JT.png, SwingUp_3deg_Torque.png  swing-up -> LQR from 3 deg

    ../phase2/.venv/bin/python plot_simulink_results.py [--out DIR]
"""
import argparse
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3, "lines.linewidth": 1.6})
C1, C2, CT, CG = "#2563eb", "#f97316", "#7c3aed", "#16a34a"
deg = np.degrees
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


def load(name):
    return np.loadtxt(os.path.join(RES, name), delimiter=",")


def save(fig, out, sub, name):
    os.makedirs(os.path.join(out, sub), exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(out, sub, name), dpi=200)
    plt.close(fig)


def torque(t, tau, title, out, sub, name, on=None):
    fig, ax = plt.subplots(figsize=(7, 3.2))
    if on is not None and np.any(on > 0.5):
        ax.axvspan(t[np.argmax(on > 0.5)], t[-1], color=CG, alpha=0.08, label="LQR active")
    ax.plot(t, tau, color=CT, label=r"$\tau$")
    for s in (-1, 1):
        ax.axhline(20 * s, color="#dc2626", ls=":", lw=1)
    ax.set(title=title, xlabel="time [s]", ylabel="elbow torque [N m]", ylim=(-24, 24))
    ax.legend(loc="upper right", fontsize=8)
    save(fig, out, sub, name)


def main(out):
    # open loop: nonlinear plant vs. linear State-Space block, from the same small offset
    for eq, q0, note in (("E1", (0, 0), "marginally stable: swings forever"),
                         ("E3", (np.pi, 0), "unstable: the tilt grows and it falls")):
        D = load(f"openloop_{eq}.csv"); t, X, L = D[:, 0], D[:, 1:5], D[:, 5:9]
        fig, ax = plt.subplots(figsize=(7, 3.6))
        for j, c in ((0, C1), (1, C2)):
            dev = deg(wrap(X[:, j] - q0[j]))
            dev[1:][np.abs(np.diff(dev)) > 180] = np.nan
            ax.plot(t, dev, color=c, label=f"$\\Delta q_{j + 1}$ nonlinear")
            lin = deg(L[:, j])
            lin[np.abs(lin) > 200] = np.nan
            ax.plot(t, lin, "--", color=c, lw=1.1, label=f"$\\Delta q_{j + 1}$ linear")
        ax.set(title=f"Simulink open loop near {eq}: {note}", xlabel="time [s]", ylabel="deviation [deg]")
        if eq == "E3":
            ax.set_ylim(-200, 200)
        ax.legend(loc="upper left", ncol=2, fontsize=8)
        save(fig, out, "OpenLoop", f"OpenLoop_{eq}_JT.png")

    # LQR at the upright
    for a in (2, 5.5, 7.5):
        D = load(f"lqr_E3_{a:g}.csv"); t, X, tau = D[:, 0], D[:, 1:5], D[:, 5]
        fell = abs(deg(wrap(X[-1, 0] - np.pi))) > 1
        fig, ax = plt.subplots(figsize=(7, 3.6))
        d1 = deg(wrap(X[:, 0] - np.pi))
        cut = int(np.argmax(np.abs(d1) > 90)) if fell else len(t)   # after a fall the arm just spins: stop there
        for j, c, lab in ((0, C1, r"$\Delta q_1 = q_1-\pi$"), (1, C2, r"$\Delta q_2 = q_2$")):
            y = deg(wrap(X[:, j] - (np.pi if j == 0 else 0)))
            y[1:][np.abs(np.diff(y)) > 180] = np.nan
            y[cut:] = np.nan
            ax.plot(t, y, color=c, label=lab)
        if fell:
            ax.axvline(t[cut], color="#dc2626", ls="--", lw=1)
            ax.text(t[cut] + 0.1, -150, f"link 1 past 90°: fallen\n(t = {t[cut]:.2f} s)", color="#dc2626", fontsize=9)
            ax.set_ylim(-190, 190)
            ax.set_xlim(0, t[-1])
        ax.set(title=f"Simulink LQR at E3 from {a:g}°: " + ("falls (beyond the ~6° limit)" if fell else "held"),
               xlabel="time [s]", ylabel="deviation from upright [deg]")
        ax.legend(loc="upper right", fontsize=8)
        save(fig, out, "LQR", f"LQR_E3_{a:g}deg_JT.png")
        torque(t, tau, f"Simulink LQR at E3 from {a:g}°: elbow torque (limit ±20 N m)", out, "LQR",
               f"LQR_E3_{a:g}deg_Torque.png")

    # swing-up -> LQR
    D = load("swingup_3.csv"); t, X, tau, on = D[:, 0], D[:, 1:5], D[:, 5], D[:, 6]
    tc = t[np.argmax(on > 0.5)]
    fig, ax = plt.subplots(figsize=(7, 3.6))
    ax.axvspan(tc, t[-1], color=CG, alpha=0.08, label="LQR active")
    ax.plot(t, deg(np.unwrap(X[:, 0])), color=C1, label="$q_1$")
    q2 = deg(wrap(X[:, 1])); q2[1:][np.abs(np.diff(q2)) > 180] = np.nan
    ax.plot(t, q2, color=C2, label="$q_2$")
    ax.axhline(180, color="k", ls=":", lw=0.8)
    ax.set(title=f"Simulink swing-up from 3°: caught by the LQR at {tc:.2f} s", xlabel="time [s]", ylabel="angle [deg]")
    ax.legend(loc="lower right", fontsize=8)
    save(fig, out, "SwingUp", "SwingUp_3deg_JT.png")
    torque(t, tau, "Simulink swing-up from 3°: elbow torque", out, "SwingUp", "SwingUp_3deg_Torque.png", on)
    print("plots ->", os.path.relpath(out))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "plots"))
    main(ap.parse_args().out)
