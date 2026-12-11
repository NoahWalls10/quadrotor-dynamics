# CAD cross-check

Airframe shell only, at the shell centroid, scaled to 0.420 kg.

| quantity | Python, STL integration | SOLIDWORKS, exact solid | difference |
| --- | --- | --- | --- |
| volume [cm^3] | 799.19 | 799.51 | 0.041 % |
| CG x [mm] | 3.74 | 3.74 | 0.126 % |
| CG y [mm] | -0.00 | -0.00 | 0.000 abs |
| CG z [mm] | 2.69 | 2.69 | 0.001 % |
| Ixx [kg m^2] | 3.84482e-03 | 3.84603e-03 | 0.032 % |
| Iyy [kg m^2] | 4.01011e-03 | 4.01148e-03 | 0.034 % |
| Izz [kg m^2] | 7.15466e-03 | 7.15688e-03 | 0.031 % |

The two agree to about 0.03 %, which is the tessellation error of the STL rather than a difference in method, so the inertia tensor the simulation runs on is the inertia of the CAD model.
