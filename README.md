# Quadrotor Roll-Axis Dynamics

A 450-class quadrotor, modelled in CAD, reduced to a rigid body, and simulated
about one axis. The mass properties the simulation runs on are integrated
directly from the CAD geometry and cross-checked against SOLIDWORKS, so the
numbers in the plots belong to the model in the picture rather than to a set of
textbook placeholders.

![quadrotor CAD model](media/06_solidworks_model.png)

---

## 1. Why a quadrotor

A quadrotor is the smallest machine I could think of where the whole of a
rigid-body dynamics course shows up at once and nothing can be hand-waved:

- It has **no linkages**, so the vehicle really is a single rigid body and the
  equations are the ones the course derives, not a reduced mechanism.
- Every control input is a **moment produced by a force at a distance** from
  the centre of mass. Differential thrust across a 0.16 m arm is the whole of
  the control authority, which makes the inertia tensor the thing that decides
  how the aircraft handles.
- The four rotors carry their own **angular momentum**, so the vehicle shows
  gyroscopic coupling: a pitch rate turns into a roll moment. That is a term a
  slider-crank or a four-bar never produces.
- The useful payload sits **off the centre of mass**, so the relative-motion
  terms `alpha x r` and `omega x (omega x r)` are not an academic exercise.
  They are the acceleration the camera actually sees.

It is also a system where the answer is checkable. A 1.3 kg airframe with a
0.011 kg m^2 roll inertia should reach roughly 70-90 deg/s during a 15 degree
step, which is what the simulation produces.

---

## 2. Repository layout

```
quadrotor-dynamics/
├── cad/
│   ├── build_quadrotor.py      parametric model, written with CadQuery
│   ├── quadrotor.step          exported solid, imported into SOLIDWORKS
│   ├── quadrotor.stl           tessellated solid, used by the inertia integral
│   └── quadrotor.SLDASM        native SOLIDWORKS file
├── src/
│   ├── parameters.py           geometry, mass budget, rotor coefficients
│   ├── mass_properties.py      inertia tensor integrated from the CAD mesh
│   ├── kinematics.py           frames, rigid-body relations, angular momentum
│   ├── roll_axis_sim.py        Euler equation, mixer, controller, RK4
│   ├── plots.py                figures
│   ├── frame_diagram.py        frame layout figure
│   ├── animate.py              animation driven by the CAD mesh
│   ├── validate_against_cad.py cross-check against SOLIDWORKS
│   └── run_all.py              rebuilds everything
├── media/                      figures and the animation
└── docs/                       mass properties and the CAD cross-check
```

---

## 3. The CAD model

Built parametrically in `cad/build_quadrotor.py`: a filleted central stack, four
booms on the diagonals, four motor cans with hubs, four pitched two-blade
propellers, landing gear, and a camera pod at the nose. Exporting to STEP and
opening that in SOLIDWORKS gives the native `quadrotor.SLDASM`.

| parameter | value |
| --- | --- |
| boom length, CG to rotor axis | 225 mm |
| moment arm about x and y, `l = L/sqrt(2)` | 159.1 mm |
| propeller diameter | 254 mm (10 in) |
| rotor hub height above the CG | 41 mm |
| central stack | 110 x 110 x 34 mm |
| all-up mass | 1.318 kg |

### Body frame

```
x_B   forward, bisecting the two front arms
y_B   right
z_B   down
```

This is the standard aerospace convention, so rotor thrust acts along `-z_B`,
gravity acts along `+z_B`, and a positive roll `phi` puts the right side down.
CadQuery builds the solid z-up; the map `(x, y, z) -> (x, -y, -z)` takes it into
the body frame and has determinant +1, so handedness is preserved.

---

## 4. Frames, and why these points

![frames on the airframe](media/00_frames.png)

Three frames are assigned, all parallel to `{B}` and all body-fixed, which
means their position vectors `r_P/B` are constant in `{B}` and the rigid-body
relations apply directly.

**`{B}` — the centre of mass.** The reference, because it is the one point
whose motion follows `F = m a` with no coupling to the rotation. Every moment
in the problem is taken about it, and the inertia tensor is reported about it.

**`{M1}` — the hub of rotor 1, at `(+0.1591, +0.1591, -0.041)` m.** This is
where the physics enters the body. Thrust and the rotor drag torque are applied
here, so this point sets the moment arm that produces the control authority.
It is also the point farthest from the CG in the plane of rotation, so it
carries the largest `alpha x r` term: whatever the airframe experiences during
an aggressive roll, the motor mount sees the worst of it. That matters for a
real build, since motor mounts are where cheap frames crack.

**`{C}` — the camera pod, at `(+0.072, 0, +0.026)` m.** The point the mission
cares about. It is offset forward and below the CG, so it never shares the CG's
acceleration. Any angular acceleration of the airframe shows up at the lens as
a tangential acceleration, and any steady rotation shows up as a centripetal
one. Tracking it answers the question a gimbal designer asks: how much extra
acceleration does the payload pick up purely because it is not at the CG?

Choosing one point where the forces go in and one point where the performance
comes out means the two relative-motion terms can be compared directly, and
they turn out to differ by about a factor of six.

---

## 5. Mass properties from the CAD

The airframe shell inertia is integrated over the triangles of
`cad/quadrotor.stl`. Each triangle is joined to the origin to form a signed
tetrahedron, the covariance matrix of each tetrahedron is accumulated, and

```
I = trace(C) * 1  -  C
```

The shell is taken as uniform density and scaled to 0.420 kg. The dense items a
uniform-density assumption would get wrong are then added as point masses with
the parallel-axis theorem.

| item | mass [kg] | x [m] | y [m] | z [m] |
| --- | --- | --- | --- | --- |
| airframe shell | 0.420 | 0.0037 | 0.0000 | 0.0027 |
| motors 1-4 | 0.062 each | ±0.1591 | ±0.1591 | -0.0410 |
| battery | 0.400 | 0.0000 | 0.0000 | 0.0120 |
| electronics | 0.160 | 0.0000 | 0.0000 | -0.0100 |
| camera pod | 0.090 | 0.0720 | 0.0000 | 0.0260 |
| **total** | **1.318** | 0.0061 | 0.0000 | -0.0027 |

Inertia tensor about the CG, in `{B}`:

```
          [ 1.0667e-02   6.73e-07  -2.29e-04 ]
I_B  =    [ 6.73e-07     1.1256e-02  5.74e-10 ]   kg m^2
          [-2.29e-04     5.74e-10    2.0133e-02 ]
```

`Izz` is roughly twice `Ixx`, which is what an X-frame should give: all four
rotor masses contribute their full arm to the yaw axis but only `l = L/sqrt(2)`
to roll and pitch.

### Cross-check against SOLIDWORKS

The same shell, measured in SOLIDWORKS with Evaluate > Mass Properties on the
imported solid:

![SOLIDWORKS mass properties](media/07_solidworks_mass_properties.png)

| quantity | Python, STL integration | SOLIDWORKS, exact solid | difference |
| --- | --- | --- | --- |
| volume [cm^3] | 799.19 | 799.51 | 0.041 % |
| CG x [mm] | 3.74 | 3.74 | 0.13 % |
| CG z [mm] | 2.69 | 2.69 | 0.00 % |
| Ixx [kg m^2] | 3.84482e-03 | 3.84603e-03 | 0.032 % |
| Iyy [kg m^2] | 4.01011e-03 | 4.01148e-03 | 0.034 % |
| Izz [kg m^2] | 7.15466e-03 | 7.15688e-03 | 0.031 % |

Agreement to 0.03 %, which is the tessellation error of the STL rather than a
difference in method. Run it with `python src/validate_against_cad.py`.

---

## 6. Extracting the dynamics

### Kinematics of the tracked points

Because `{M1}` and `{C}` are bolted to the airframe, their position vectors are
constant in `{B}` and

```
v_P = v_B + omega x r_P/B
a_P = a_B + alpha x r_P/B + omega x (omega x r_P/B)
```

the three acceleration terms being what the whole vehicle shares, the
tangential term driven by angular acceleration, and the centripetal term driven
by angular velocity.

### Angular momentum

```
H_B = I_B * omega  +  h_rotors ,     h_rotors = -J_r * sum(sigma_i * Omega_i) * z_B
```

with `sigma_i = +1` for a rotor turning counter-clockwise seen from above. A
counter-clockwise rotor has its momentum along `-z_B`, hence the sign. With two
rotors turning each way, `h` cancels in hover and only becomes non-zero when the
controller unbalances the pairs to make yaw.

### Euler's equation, reduced to the roll axis

```
I_B * alpha + omega x (I_B * omega) + omega x h = M_B
```

Taking the `x_B` component and treating the pitch and yaw rates as prescribed
inputs:

```
Ixx * p_dot  =  M_control  +  M_gyro  +  M_damp  +  (Iyy - Izz) * q * r
```

| term | expression | meaning |
| --- | --- | --- |
| `M_control` | `l (T3 + T4 - T1 - T2)` | differential thrust across the left and right pairs |
| `M_gyro` | `-(omega x h)_x = -q h_z` | a pitch rate acting on the net rotor momentum |
| `M_damp` | `-b p` | aerodynamic roll damping |
| cross term | `(Iyy - Izz) q r` | inertial coupling from the other two axes |

### Rotors and the mixer

Each rotor gives `T_i = k_F Omega_i^2` and a drag torque `Q_i = k_M Omega_i^2`,
and responds to a speed command with a first-order lag of 40 ms. The control
allocation

```
T    = k_F (u1 + u2 + u3 + u4)
M_x  = l k_F (u3 + u4 - u1 - u2)
M_y  = l k_F (u1 - u2 - u3 + u4)
M_z  = k_M (u1 - u2 + u3 - u4)          u_i = Omega_i^2
```

inverts in closed form, which is what `mixer()` does. A PD attitude loop on
roll sets `M_x`.

---

## 7. Simulation

Integrated with classic RK4 at 1 kHz over 8 s. The manoeuvre is deliberately
chosen so that every term above is non-zero at some point:

- a **15 degree roll step** at t = 1 s, held, released at t = 5 s
- a **constant yaw moment** throughout, which unbalances the counter-rotating
  pairs and gives the vehicle a net rotor momentum of `h_z = -0.0158 kg m^2/s`
- a **pitch-rate pulse** of 0.50 rad/s between t = 2 s and t = 4 s, which with
  that non-zero `h_z` is what makes the gyroscopic term appear
- a **constant yaw rate** of 0.30 rad/s, which with the pitch pulse activates
  the `(Iyy - Izz) q r` cross term

![attitude response](media/01_attitude.png)

The step is tracked in about 0.4 s with a small overshoot and the roll rate
peaks at 77 deg/s. During the shaded window the controller has to reject the
gyroscopic disturbance while holding the commanded bank, and it does so with a
residual of well under a degree.

![moment contributions](media/02_moments.png)

The control moment dominates at 0.155 N m peak. The gyroscopic moment is
0.0078 N m, about 5 % of it, and appears only while the vehicle is pitching:
pure roll leaves `Omega1 - Omega2` and `Omega3 - Omega4` unchanged, so the
counter-rotating pairs cancel and the term vanishes. The inertial cross term is
smaller still at 0.0013 N m, because `Iyy` and `Izz` differ by less than a
factor of two and `q r` is small. Aerodynamic damping only matters while the
vehicle is actually rotating.

![rotor speeds and thrusts](media/03_rotors.png)

The rotor speeds show the structure of the mixer directly: the yaw command
separates the CCW pair (1 and 3) from the CW pair (2 and 4) for the whole run,
and the roll command splits left from right during the step.

![point kinematics](media/04_point_kinematics.png)

This is the payoff of assigning the two frames. The top panel shows total
acceleration; the middle panel strips out what the vehicle shares and leaves
only what each point picks up from rotating about the CG. The rotor 1 hub peaks
at 2.34 m/s^2 of relative acceleration, the camera pod at 0.37 m/s^2, a factor
of six, set entirely by `|r_P/B|`. The bottom panel splits the rotor hub's share
into its two sources: the tangential term spikes with angular acceleration at
the start and end of the step, while the centripetal term is a smaller,
steadier contribution that persists through the whole turn.

![angular momentum](media/05_angular_momentum.png)

`H_z` is dominated by the rotor contribution, not by the airframe: the four
discs carry more momentum about the yaw axis than the 1.3 kg body does at
0.30 rad/s. That is the reason the gyroscopic term is worth carrying at all.

### Animation

![roll animation](media/roll_animation.gif)

The animation is driven by the CAD mesh itself. The triangles of
`quadrotor.stl` are rotated by the simulated `phi(t)` each frame and the rotor
triangles are additionally spun about their own hubs at their simulated speeds,
slowed for visibility. The grey line is the inertial horizon. What is on screen
is the solution of the equation of motion applied to the actual geometry, not a
scripted animation.

---

## 8. Results

| quantity | value |
| --- | --- |
| all-up mass | 1.318 kg |
| Ixx, Iyy, Izz | 0.01067, 0.01126, 0.02013 kg m^2 |
| peak roll rate | 76.7 deg/s |
| peak roll acceleration | 14.1 rad/s^2 |
| peak control moment | 0.155 N m |
| peak gyroscopic moment | 0.0078 N m |
| peak inertial cross-coupling | 0.0013 N m |
| net rotor angular momentum | -0.0158 kg m^2/s |
| peak relative acceleration, rotor 1 hub | 2.34 m/s^2 |
| peak relative acceleration, camera pod | 0.37 m/s^2 |
| settling time, 15 degree step | about 0.4 s |

Three things came out of this that were not obvious before running it. The
gyroscopic term is not negligible but it is conditional: it is worth 5 % of the
control moment, and only while the vehicle is simultaneously pitching and
carrying unbalanced rotor speeds. The rotor discs hold more yaw-axis angular
momentum than the airframe does at ordinary turn rates. And the relative
acceleration at a point scales so directly with its distance from the CG that
moving a payload 70 mm instead of 160 mm cuts what it feels by a factor of six,
which is an argument for mounting sensitive payloads close in rather than
spending the weight on a heavier gimbal.

---

## 9. Running it

```bash
pip install numpy matplotlib pillow
python src/run_all.py
```

That recomputes the mass properties, runs the simulation, and rebuilds every
figure and the animation into `media/`. The individual scripts also run on
their own.

Rebuilding the CAD from source additionally needs CadQuery:

```bash
pip install cadquery
python cad/build_quadrotor.py
```

The exported STEP and STL are committed, so this is only needed to change the
geometry.

---

## 10. AI tools used

Claude (Opus 5) was used for this project. The system choice, the decision to
reduce it to the roll axis, the choice of which points to track and why, and
the manoeuvre design were mine; the implementation was done with the model.

What it was asked for, in substance:

1. *Build a parametric quadrotor airframe in CadQuery and export STEP and STL:*
   an X-frame with four booms, motor cans, two-blade propellers, landing gear
   and a camera pod at the nose, with the dimensions of a 450-class machine.

2. *Integrate the inertia tensor from the STL rather than assuming a shape:*
   use the tetrahedron-covariance method over the triangles, treat the shell as
   uniform density, then add the battery, motors, electronics and camera as
   point masses with the parallel-axis theorem.

3. *Write the roll-axis equation of motion from Euler's equation,* keeping the
   gyroscopic term `-(omega x h)_x` and the `(Iyy - Izz) q r` cross term rather
   than dropping them, with a closed-form mixer for the X configuration, a
   first-order rotor lag and a PD attitude loop, integrated with RK4.

4. *Design a manoeuvre where every term is non-zero somewhere,* so the relative
   sizes of the control, gyroscopic, damping and cross-coupling moments can
   actually be compared on one plot.

5. *Implement the rigid-body relations for the two tracked points* and plot the
   tangential and centripetal contributions separately.

6. *Animate the manoeuvre using the CAD mesh itself,* rotating the triangles by
   the simulated roll angle and spinning the rotor triangles about their hubs.

7. *Cross-check the computed mass properties against SOLIDWORKS* and report the
   difference.

The SOLIDWORKS import, the mass-properties measurement used in the cross-check,
and the review of the results were done in the application directly.
