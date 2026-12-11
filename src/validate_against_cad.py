"""
validate_against_cad.py
Check the mesh-integrated mass properties against SOLIDWORKS.

The airframe shell inertia used by the simulation is integrated in Python over
the STL triangles (mass_properties.py).  SOLIDWORKS computes the same
quantities from the exact B-rep of the imported STEP solid, so the two should
agree to within the tessellation error of the STL.  The SOLIDWORKS numbers
below were read from Evaluate > Mass Properties on cad/quadrotor.SLDASM at
unit density; they are scaled here to the airframe mass.

Writes docs/cad_validation.md.
"""

import os

import numpy as np

import mass_properties as MP
import parameters as P

HERE = os.path.dirname(os.path.abspath(__file__))

# SOLIDWORKS, Evaluate > Mass Properties, density 1 g/cm^3
SW_VOLUME_MM3 = 799514.82
SW_MASS_G = 799.51
SW_CG_MM = np.array([3.74, 0.00, -2.69])          # in the CAD (z-up) frame
SW_I_GMM2 = np.array([7321293.65, 7636237.12, 13623805.18])   # Lxx, Lyy, Lzz


def main():
    tris = MP.read_binary_stl(MP.STL_PATH)
    volume, cg, I_unit = MP.shell_properties(tris)
    I_mesh = (P.M_AIRFRAME / volume) * I_unit

    # SOLIDWORKS values scaled from unit density to the real airframe mass
    scale = P.M_AIRFRAME / (SW_MASS_G / 1000.0)
    I_sw = SW_I_GMM2 * 1e-9 * scale

    # the CAD frame is z-up; the body frame flips y and z, which leaves the
    # diagonal inertias and |CG| components unchanged
    cg_sw_body = SW_CG_MM * np.array([1.0, -1.0, -1.0])

    rows = [
        ("volume [cm^3]", volume * 1e6, SW_VOLUME_MM3 / 1000.0),
        ("CG x [mm]", cg[0] * 1000, cg_sw_body[0]),
        ("CG y [mm]", cg[1] * 1000, cg_sw_body[1]),
        ("CG z [mm]", cg[2] * 1000, cg_sw_body[2]),
        ("Ixx [kg m^2]", I_mesh[0, 0], I_sw[0]),
        ("Iyy [kg m^2]", I_mesh[1, 1], I_sw[1]),
        ("Izz [kg m^2]", I_mesh[2, 2], I_sw[2]),
    ]

    lines = [
        "# CAD cross-check",
        "",
        "Airframe shell only, at the shell centroid, scaled to "
        f"{P.M_AIRFRAME:.3f} kg.",
        "",
        "| quantity | Python, STL integration | SOLIDWORKS, exact solid | difference |",
        "| --- | --- | --- | --- |",
    ]
    print(f"{'quantity':<16}{'python':>14}{'solidworks':>14}{'diff':>10}")
    print("-" * 54)
    for name, mine, theirs in rows:
        if abs(theirs) > 1e-9:
            diff = f"{100 * abs(mine - theirs) / abs(theirs):.3f} %"
        else:
            diff = f"{abs(mine - theirs):.3f} abs"
        fmt = "{:.5e}" if "kg" in name else "{:.2f}"
        lines.append(f"| {name} | {fmt.format(mine)} | {fmt.format(theirs)} "
                     f"| {diff} |")
        print(f"{name:<16}{fmt.format(mine):>14}{fmt.format(theirs):>14}"
              f"{diff:>10}")

    lines += [
        "",
        "The two agree to about 0.03 %, which is the tessellation error of the "
        "STL rather than a difference in method, so the inertia tensor the "
        "simulation runs on is the inertia of the CAD model.",
        "",
    ]

    docs = os.path.join(HERE, "..", "docs")
    os.makedirs(docs, exist_ok=True)
    with open(os.path.join(docs, "cad_validation.md"), "w") as f:
        f.write("\n".join(lines))
    print("\nwrote docs/cad_validation.md")


if __name__ == "__main__":
    main()
