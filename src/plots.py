"""
plots.py
Produce the figures in media/ from the roll-axis simulation.
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import roll_axis_sim as S

HERE = os.path.dirname(os.path.abspath(__file__))
MEDIA = os.path.join(HERE, "..", "media")

INK = "#1b2733"
GRID = "#d8dee6"
C = {"a": "#2f6fdb", "b": "#e4572e", "c": "#17a398", "d": "#8e6cc4",
     "e": "#f2a104", "f": "#8c99a6"}


def _style(ax, xlabel, ylabel, title=None):
    ax.grid(True, color=GRID, linewidth=0.7)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=INK, labelsize=9)
    ax.set_xlabel(xlabel, color=INK, fontsize=10)
    ax.set_ylabel(ylabel, color=INK, fontsize=10)
    if title:
        ax.set_title(title, color=INK, fontsize=11, pad=10, loc="left")


def _shade(ax, log):
    """Mark the pitch-rate pulse window on a time axis."""
    ax.axvspan(2.0, 4.0, color="#f0f3f7", zorder=0)


def figure_attitude(log):
    fig, axes = plt.subplots(2, 1, figsize=(8.5, 5.4), sharex=True)
    cmd = np.array([np.degrees(S.roll_command(t)) for t in log["t"]])

    _shade(axes[0], log)
    axes[0].plot(log["t"], cmd, color=C["f"], linestyle="--", linewidth=1.6,
                 label="commanded")
    axes[0].plot(log["t"], np.degrees(log["phi"]), color=C["a"], linewidth=2.0,
                 label="actual")
    _style(axes[0], "", "roll angle  $\\phi$  [deg]",
           "Roll-axis step response")
    axes[0].legend(frameon=False, fontsize=9)

    _shade(axes[1], log)
    axes[1].plot(log["t"], np.degrees(log["p"]), color=C["b"], linewidth=1.8)
    _style(axes[1], "time [s]", "roll rate  $p$  [deg/s]")

    fig.text(0.90, 0.955, "shaded: pitch-rate pulse", color=C["f"],
             fontsize=8, ha="right")
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "01_attitude.png"), dpi=150,
                facecolor="white")
    plt.close(fig)


def figure_moments(log):
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    _shade(ax, log)
    ax.plot(log["t"], log["m_control"], color=C["a"], linewidth=1.9,
            label="control (differential thrust)")
    ax.plot(log["t"], log["m_damp"], color=C["c"], linewidth=1.5,
            label="aerodynamic damping")
    ax.plot(log["t"], log["m_gyro"], color=C["b"], linewidth=1.8,
            label="gyroscopic  $-(\\omega \\times h)_x$")
    ax.plot(log["t"], log["m_cross"], color=C["d"], linewidth=1.5,
            label="inertial cross  $(I_{yy}-I_{zz})qr$")
    ax.axhline(0.0, color=GRID, linewidth=1.0)
    _style(ax, "time [s]", "roll moment  $M_x$  [N m]",
           "Contributions to the roll moment")
    ax.legend(frameon=False, fontsize=9, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "02_moments.png"), dpi=150,
                facecolor="white")
    plt.close(fig)


def figure_rotors(log):
    fig, axes = plt.subplots(2, 1, figsize=(8.5, 5.4), sharex=True)
    labels = ["rotor 1  front right (CCW)", "rotor 2  rear right (CW)",
              "rotor 3  rear left (CCW)", "rotor 4  front left (CW)"]
    cols = [C["a"], C["b"], C["c"], C["d"]]

    for k in range(4):
        axes[0].plot(log["t"], log["omegas"][:, k], color=cols[k],
                     linewidth=1.6, label=labels[k])
        axes[1].plot(log["t"], log["thrusts"][:, k], color=cols[k],
                     linewidth=1.6)
    _style(axes[0], "", "rotor speed  $\\Omega$  [rad/s]",
           "Rotor speeds and thrusts")
    axes[0].legend(frameon=False, fontsize=8, ncol=2)
    _style(axes[1], "time [s]", "thrust  $T$  [N]")
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "03_rotors.png"), dpi=150,
                facecolor="white")
    plt.close(fig)


def figure_points(log, pts):
    fig, axes = plt.subplots(3, 1, figsize=(8.5, 8.0), sharex=True)

    for name, col, lab, lw in (("cg", C["f"], "CG, frame {B}", 2.6),
                               ("rotor1", C["a"], "rotor 1 hub, frame {M1}", 1.7),
                               ("camera", C["b"], "camera pod, frame {C}", 1.4)):
        axes[0].plot(log["t"], np.linalg.norm(pts[name]["a"], axis=1),
                     color=col, linewidth=lw, label=lab)
    _style(axes[0], "", "$|a_P|$  [m/s$^2$]",
           "Total acceleration of the tracked points")
    axes[0].legend(frameon=False, fontsize=9)

    for name, col, lab in (("rotor1", C["a"], "rotor 1 hub"),
                           ("camera", C["b"], "camera pod")):
        rel = pts[name]["a"] - pts["cg"]["a"]
        axes[1].plot(log["t"], np.linalg.norm(rel, axis=1), color=col,
                     linewidth=1.8, label=lab)
    _style(axes[1], "", "$|a_P - a_B|$  [m/s$^2$]",
           "Acceleration each point picks up purely from rotating about the CG")
    axes[1].legend(frameon=False, fontsize=9)

    axes[2].plot(log["t"], np.linalg.norm(pts["rotor1"]["a_tan"], axis=1),
                 color=C["c"], linewidth=1.8,
                 label="tangential  $\\alpha \\times r$")
    axes[2].plot(log["t"], np.linalg.norm(pts["rotor1"]["a_cen"], axis=1),
                 color=C["d"], linewidth=1.8,
                 label="centripetal  $\\omega \\times (\\omega \\times r)$")
    _style(axes[2], "time [s]", "rotor 1 hub  [m/s$^2$]",
           "Split of the relative terms at the rotor 1 hub")
    axes[2].legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "04_point_kinematics.png"), dpi=150,
                facecolor="white")
    plt.close(fig)


def figure_momentum(log, H):
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    _shade(ax, log)
    ax.plot(log["t"], H[:, 0], color=C["a"], linewidth=1.8, label="$H_x$")
    ax.plot(log["t"], H[:, 1], color=C["b"], linewidth=1.8, label="$H_y$")
    ax.plot(log["t"], H[:, 2], color=C["c"], linewidth=1.8, label="$H_z$")
    ax.plot(log["t"], log["h_z"], color=C["f"], linewidth=1.4, linestyle="--",
            label="rotor share of $H_z$")
    ax.axhline(0.0, color=GRID, linewidth=1.0)
    _style(ax, "time [s]", "$H_B$  [kg m$^2$/s]",
           "Angular momentum about the CG, resolved in {B}")
    ax.legend(frameon=False, fontsize=9, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "05_angular_momentum.png"), dpi=150,
                facecolor="white")
    plt.close(fig)


def main():
    os.makedirs(MEDIA, exist_ok=True)
    log = S.simulate()
    pts = S.point_histories(log)
    H = S.angular_momentum_history(log)

    figure_attitude(log)
    figure_moments(log)
    figure_rotors(log)
    figure_points(log, pts)
    figure_momentum(log, H)
    print("wrote 5 figures to media/")


if __name__ == "__main__":
    main()
