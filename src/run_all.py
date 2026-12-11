"""
run_all.py
Rebuild everything: mass properties, simulation figures and the animation.

    python src/run_all.py

The CAD itself is rebuilt separately with `python cad/build_quadrotor.py`,
which needs CadQuery; the exported STEP and STL are committed to the repo so
the rest of the pipeline runs without it.
"""

import animate
import mass_properties
import plots
import roll_axis_sim as S
import numpy as np


def main():
    print("=" * 62)
    mass_properties.main()

    print("\n" + "=" * 62)
    log = S.simulate()
    print("Roll-axis simulation")
    print("-" * 62)
    print(f"  total mass              {S.MASS:8.3f} kg")
    print(f"  Ixx                     {S.IXX:8.5f} kg m^2")
    print(f"  peak roll rate          {np.degrees(np.abs(log['p']).max()):8.2f} deg/s")
    print(f"  peak roll acceleration  {np.abs(log['p_dot']).max():8.2f} rad/s^2")
    print(f"  peak control moment     {np.abs(log['m_control']).max():8.4f} N m")
    print(f"  peak gyroscopic moment  {np.abs(log['m_gyro']).max():8.4f} N m")
    print(f"  peak cross-coupling     {np.abs(log['m_cross']).max():8.4f} N m")
    print(f"  net rotor momentum h_z  {log['h_z'].mean():8.5f} kg m^2/s")

    pts = S.point_histories(log)
    for name, label in (("rotor1", "rotor 1 hub"), ("camera", "camera pod")):
        rel = np.linalg.norm(pts[name]["a"] - pts["cg"]["a"], axis=1)
        print(f"  peak |a_P - a_B| at {label:<12}{rel.max():8.3f} m/s^2")

    print("\n" + "=" * 62)
    plots.main()
    animate.main()
    print("done")


if __name__ == "__main__":
    main()
