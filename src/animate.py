"""
animate.py
Animate the simulated roll manoeuvre using the CAD geometry itself.

The triangles of cad/quadrotor.stl are rotated by the simulated roll angle
phi(t) and redrawn each frame, so the picture is the real airframe moving
under the equation of motion rather than a cartoon.  The rotors are also spun
at their simulated speeds, scaled down so the motion is visible at 25 fps.

Output: media/roll_animation.gif
"""

import os
import struct

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

import parameters as P
import roll_axis_sim as S

HERE = os.path.dirname(os.path.abspath(__file__))
MEDIA = os.path.join(HERE, "..", "media")
STL_PATH = os.path.join(HERE, "..", "cad", "quadrotor.stl")

FPS = 25
BODY_COLOR = "#5b6b7d"
ROTOR_COLOR = "#2f6fdb"


def load_mesh():
    """Triangles in metres, in the z-down body frame, split body vs rotors."""
    with open(STL_PATH, "rb") as f:
        f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        raw = np.frombuffer(f.read(n_tri * 50), dtype=np.uint8).reshape(n_tri, 50)
    v = np.frombuffer(raw[:, 12:48].tobytes(), dtype="<f4")
    v = v.reshape(n_tri, 3, 3).astype(np.float64) / 1000.0
    v[:, :, 1] *= -1.0
    v[:, :, 2] *= -1.0

    # A triangle belongs to a rotor if its centroid sits above the motor tops
    # and within a prop radius of one of the four rotor axes.
    centroids = v.mean(axis=1)
    is_rotor = np.zeros(n_tri, dtype=bool)
    for k in sorted(P.R_ROTOR):
        hub = P.R_ROTOR[k]
        radial = np.linalg.norm(centroids[:, :2] - hub[:2], axis=1)
        is_rotor |= (centroids[:, 2] < hub[2] + 0.004) & (radial < 0.14)

    return v[~is_rotor], v[is_rotor], centroids[is_rotor]


def rot_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def main():
    os.makedirs(MEDIA, exist_ok=True)
    log = S.simulate()
    body, rotors, rotor_centroids = load_mesh()

    # assign each rotor triangle to its hub so it can spin about that axis
    hub_ids = np.zeros(len(rotors), dtype=int)
    hubs = np.array([P.R_ROTOR[k] for k in sorted(P.R_ROTOR)])
    for i, c in enumerate(rotor_centroids):
        hub_ids[i] = np.argmin(np.linalg.norm(hubs[:, :2] - c[:2], axis=1))

    step = max(1, int(round(1.0 / (FPS * S.DT))))
    frames = np.arange(0, len(log["t"]), step)

    # One collection so matplotlib depth-sorts the body and the rotors together
    all_tris = np.concatenate([body, rotors])
    colors = np.array([BODY_COLOR] * len(body) + [ROTOR_COLOR] * len(rotors))
    n_body = len(body)

    fig = plt.figure(figsize=(7.2, 6.0), facecolor="white")
    ax = fig.add_subplot(111, projection="3d", facecolor="white")
    ax.set_position([0.0, 0.0, 1.0, 1.0])

    art = Poly3DCollection(all_tris, facecolors=colors, edgecolor="none")
    ax.add_collection3d(art)

    # inertial horizon, so the roll angle is readable against something fixed
    ax.plot([0, 0], [-0.33, 0.33], [0, 0], color="#c7d0da", linewidth=1.2)
    ax.plot([-0.33, 0.33], [0, 0], [0, 0], color="#eef1f5", linewidth=1.0)

    lim = 0.21
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(-lim, lim)
    ax.set_box_aspect([1, 1, 1])
    ax.set_axis_off()
    ax.view_init(elev=12, azim=-74)

    title = ax.text2D(0.04, 0.93, "", transform=ax.transAxes, fontsize=11,
                      color="#1b2733", family="monospace")
    ax.text2D(0.04, 0.06,
              "roll about $x_B$ driven by $I_{xx}\\,\\dot p = M_x$",
              transform=ax.transAxes, fontsize=10, color="#6b7a8c")

    spin_scale = 0.012   # slow the rotors down so the blades read on screen

    def update(idx):
        phi = log["phi"][idx]
        R = rot_x(phi)

        spun = np.empty_like(rotors)
        for k in range(4):
            sel = hub_ids == k
            if not np.any(sel):
                continue
            hub = hubs[k]
            ang = (P.SPIN_SENSE[k + 1] * log["omegas"][idx, k]
                   * log["t"][idx] * spin_scale)
            Rz = rot_z(-ang)
            spun[sel] = ((rotors[sel] - hub) @ Rz.T) + hub

        frame = np.concatenate([body, spun]) @ R.T
        art.set_verts(frame)
        art.set_facecolors(colors)

        title.set_text(f"t = {log['t'][idx]:4.2f} s"
                       f"    phi = {np.degrees(phi):6.2f} deg"
                       f"    p = {np.degrees(log['p'][idx]):7.2f} deg/s")
        return art, title

    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / FPS,
                         blit=False)
    out = os.path.join(MEDIA, "roll_animation.gif")
    anim.save(out, writer=PillowWriter(fps=FPS), dpi=72)
    plt.close(fig)
    print(f"wrote {out}  ({len(frames)} frames)")


if __name__ == "__main__":
    main()
