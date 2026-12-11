"""
mass_properties.py
Extract the mass properties of the vehicle from the CAD model.

The airframe shell inertia is integrated directly over the triangles of
cad/quadrotor.stl using the tetrahedron-covariance method: every triangle is
joined to the origin to form a signed tetrahedron, the second-moment
(covariance) matrix of each tetrahedron is accumulated, and the inertia tensor
follows from

    I = trace(C) * 1  -  C

The shell is assumed to be of uniform density and is then scaled to the
airframe mass in parameters.py.  The dense items that a uniform-density
assumption would get wrong (battery, motors, electronics, camera) are added
afterwards as point masses with the parallel-axis theorem.

Run directly to print the table and write docs/mass_properties.json.
"""

import json
import os
import struct

import numpy as np

import parameters as P

HERE = os.path.dirname(os.path.abspath(__file__))
STL_PATH = os.path.join(HERE, "..", "cad", "quadrotor.stl")

# Canonical covariance of the unit tetrahedron (0, e1, e2, e3)
C_CANONICAL = np.array([[2.0, 1.0, 1.0],
                        [1.0, 2.0, 1.0],
                        [1.0, 1.0, 2.0]]) / 120.0


def read_binary_stl(path):
    """Return an (n, 3, 3) array of triangle vertices, in metres, in {B}.

    The STL is written in millimetres with z up (CadQuery convention).  The
    map (x, y, z)_mesh -> (x, -y, -z)_B / 1000 converts it to the z-down body
    frame used by the dynamics; its determinant is +1, so handedness is kept.
    """
    with open(path, "rb") as f:
        f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        data = np.frombuffer(f.read(n_tri * 50), dtype=np.uint8)

    data = data.reshape(n_tri, 50)
    verts = np.frombuffer(data[:, 12:48].tobytes(), dtype="<f4")
    verts = verts.reshape(n_tri, 3, 3).astype(np.float64) / 1000.0
    verts[:, :, 1] *= -1.0
    verts[:, :, 2] *= -1.0
    return verts


def shell_properties(tris):
    """Volume, centroid and inertia tensor about the centroid, density 1."""
    a, b, c = tris[:, 0, :], tris[:, 1, :], tris[:, 2, :]

    det = np.einsum("ij,ij->i", a, np.cross(b, c))   # 6 * signed tet volume
    volume = det.sum() / 6.0
    centroid = (det[:, None] * (a + b + c) / 4.0).sum(axis=0) / det.sum()

    # Covariance of each tetrahedron: det(A) * A @ C_canonical @ A.T,
    # with A = [a b c] as columns.
    A = np.stack([a, b, c], axis=2)
    C = np.einsum("i,ijk,kl,iml->jm", det, A, C_CANONICAL, A)

    # Shift the covariance to the centroid (parallel-axis on the covariance).
    C -= volume * np.outer(centroid, centroid)

    inertia = np.trace(C) * np.eye(3) - C
    return volume, centroid, inertia


def point_mass_inertia(mass, r):
    """Inertia tensor of a point mass at r about the origin."""
    return mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))


def compute():
    tris = read_binary_stl(STL_PATH)
    volume, shell_cg, shell_I_unit = shell_properties(tris)

    # Scale the uniform-density shell to the real airframe mass.
    density = P.M_AIRFRAME / volume
    shell_I = density * shell_I_unit

    items = [("airframe shell", P.M_AIRFRAME, shell_cg)]
    for k in sorted(P.R_ROTOR):
        items.append((f"motor {k}", P.M_MOTOR, P.R_ROTOR[k]))
    items.append(("battery", P.M_BATTERY, P.R_BATTERY))
    items.append(("electronics", P.M_ELECTRONICS, P.R_ELECTRONICS))
    items.append(("camera pod", P.M_CAMERA, P.R_CAMERA))

    total_mass = sum(m for _, m, _ in items)
    cg = sum(m * r for _, m, r in items) / total_mass

    # Inertia about the origin of {B}, then shifted to the true CG.
    I_origin = shell_I + point_mass_inertia(P.M_AIRFRAME, shell_cg)
    for name, m, r in items[1:]:
        I_origin += point_mass_inertia(m, r)
    I_cg = I_origin - point_mass_inertia(total_mass, cg)

    return {
        "items": items,
        "shell_volume_m3": volume,
        "shell_cg_m": shell_cg,
        "total_mass_kg": total_mass,
        "cg_m": cg,
        "inertia_cg_kgm2": I_cg,
    }


def inertia_tensor():
    """Inertia tensor about the CG, for the simulation to import."""
    return compute()["inertia_cg_kgm2"]


def main():
    r = compute()
    I = r["inertia_cg_kgm2"]

    print("Mass budget")
    print("-" * 58)
    print(f"{'item':<18}{'mass [kg]':>11}{'x [m]':>10}{'y [m]':>9}{'z [m]':>9}")
    for name, m, pos in r["items"]:
        print(f"{name:<18}{m:>11.3f}{pos[0]:>10.4f}{pos[1]:>9.4f}{pos[2]:>9.4f}")
    print("-" * 58)
    print(f"{'total':<18}{r['total_mass_kg']:>11.3f}"
          f"{r['cg_m'][0]:>10.4f}{r['cg_m'][1]:>9.4f}{r['cg_m'][2]:>9.4f}")

    print(f"\nShell volume from CAD mesh : {r['shell_volume_m3']*1e6:.1f} cm^3")
    print("\nInertia tensor about the CG [kg m^2]")
    for row in I:
        print("   " + "  ".join(f"{v:+.5e}" for v in row))
    print(f"\n   Ixx = {I[0,0]:.5f}   Iyy = {I[1,1]:.5f}   Izz = {I[2,2]:.5f}")

    out = {
        "total_mass_kg": float(r["total_mass_kg"]),
        "cg_m": [float(v) for v in r["cg_m"]],
        "shell_volume_cm3": float(r["shell_volume_m3"] * 1e6),
        "inertia_cg_kgm2": [[float(v) for v in row] for row in I],
        "Ixx": float(I[0, 0]), "Iyy": float(I[1, 1]), "Izz": float(I[2, 2]),
    }
    docs = os.path.join(HERE, "..", "docs")
    os.makedirs(docs, exist_ok=True)
    with open(os.path.join(docs, "mass_properties.json"), "w") as f:
        json.dump(out, f, indent=2)
    print("\nwrote docs/mass_properties.json")


if __name__ == "__main__":
    main()
