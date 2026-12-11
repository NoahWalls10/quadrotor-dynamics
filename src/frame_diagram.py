"""
frame_diagram.py
Draw the frame layout: the body frame {B} at the CG and the two tracked
body-fixed frames {M1} and {C}, with the position vectors between them.

Standard top-down view: x_B (forward) up the page, y_B (right) across the
page, z_B (down) into the page.

Output: media/00_frames.png
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import parameters as P

HERE = os.path.dirname(os.path.abspath(__file__))
MEDIA = os.path.join(HERE, "..", "media")

INK = "#1b2733"
MUTED = "#8c99a6"
BLUE = "#2f6fdb"
RED = "#e4572e"
TEAL = "#17a398"


def pt(r):
    """Body vector -> plot coordinates (y_B across, x_B up)."""
    return (r[1], r[0])


def arrow(ax, start, end, color, lw=2.0):
    ax.annotate("", xy=end, xytext=start,
                arrowprops=dict(arrowstyle="-|>", color=color, linewidth=lw,
                                mutation_scale=13, shrinkA=0, shrinkB=0))


def frame_triad(ax, origin, label, color, size=0.055, label_pos="above"):
    """Draw x_B up and y_B right at the given plot-space origin."""
    ox, oy = origin
    arrow(ax, (ox, oy), (ox, oy + size), color, lw=1.8)      # x_B, up
    arrow(ax, (ox, oy), (ox + size, oy), color, lw=1.8)      # y_B, right
    ax.plot([ox], [oy], "o", color=color, markersize=6, zorder=6)
    ax.text(ox - 0.004, oy + size + 0.008, "$x$", color=color, fontsize=9,
            ha="center")
    ax.text(ox + size + 0.010, oy - 0.006, "$y$", color=color, fontsize=9)

    if label_pos == "left":
        ax.text(ox - 0.018, oy + size + 0.004, label, color=color,
                fontsize=11, ha="right", weight="bold")
        return
    dy = size + 0.030 if label_pos == "above" else -0.034
    ax.text(ox, oy + dy, label, color=color, fontsize=11, ha="center",
            weight="bold")


def main():
    os.makedirs(MEDIA, exist_ok=True)
    fig, ax = plt.subplots(figsize=(7.6, 7.4), facecolor="white")

    hubs = {k: P.R_ROTOR[k] for k in sorted(P.R_ROTOR)}

    for k, r in hubs.items():
        hx, hy = pt(r)
        ax.add_patch(plt.Circle((hx, hy), 0.127, color="#e9eef4", zorder=0))
        ax.plot([0, hx], [0, hy], color="#c2cbd6", linewidth=7,
                solid_capstyle="round", zorder=1)
        spin = "CCW" if P.SPIN_SENSE[k] > 0 else "CW"
        ax.text(hx * 1.42, hy * 1.42, f"rotor {k}\n{spin}", color=MUTED,
                fontsize=9, ha="center", va="center")

    ax.add_patch(plt.Rectangle((-0.055, -0.055), 0.11, 0.11,
                               facecolor="#aab6c3", edgecolor="none", zorder=2))

    # position vectors from the CG to the two tracked points
    arrow(ax, (0, 0), pt(P.R_ROTOR[1]), BLUE, lw=2.2)
    ax.text(0.094, 0.082, "$r_{M1/B}$", color=BLUE, fontsize=12, rotation=45)

    arrow(ax, (0, 0), pt(P.R_CAMERA), RED, lw=2.2)
    ax.text(-0.052, 0.034, "$r_{C/B}$", color=RED, fontsize=12)

    frame_triad(ax, (0.0, 0.0), "{B}  CG", INK, label_pos="below")
    frame_triad(ax, pt(P.R_ROTOR[1]), "{M1}  rotor 1 hub", BLUE)
    frame_triad(ax, pt(P.R_CAMERA), "{C}  camera pod", RED, size=0.040,
                label_pos="left")

    ax.text(-0.315, 0.305, "$x_B$ forward,  $y_B$ right,  $z_B$ down "
                           "(into the page)", color=MUTED, fontsize=9.5)
    ax.text(-0.315, 0.280, "roll $\\phi$ is positive right-wing-down "
                           "about $x_B$", color=MUTED, fontsize=9.5)
    ax.text(-0.315, -0.310, "rotor hubs at $(\\pm l, \\pm l, -0.041)$ m,  "
                            "$l = L/\\sqrt{2} = 0.1591$ m", color=MUTED,
            fontsize=9.5)

    ax.set_xlim(-0.33, 0.33)
    ax.set_ylim(-0.34, 0.34)
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title("Frames assigned on the airframe, seen from above",
                 color=INK, fontsize=12, loc="left", pad=14)

    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "00_frames.png"), dpi=150,
                facecolor="white")
    plt.close(fig)
    print("wrote media/00_frames.png")


if __name__ == "__main__":
    main()
