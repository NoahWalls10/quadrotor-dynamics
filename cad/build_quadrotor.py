"""
build_quadrotor.py
Parametric X-configuration quadrotor airframe, written with CadQuery.

Exports a STEP file (imported into SolidWorks as the native CAD model) and an
STL for quick viewing.  All dimensions in millimetres.  The origin of the model
is the vehicle centre of mass, which is also the origin of body frame {B}:

    x_B  -> forward (between the two front arms)
    y_B  -> right
    z_B  -> down   (standard aerospace NED body convention)

CadQuery works in a z-up frame, so the model is built z-up and the dynamics
code applies the z-down convention analytically.  Geometry is unaffected.
"""

import math
import cadquery as cq

# ----------------------------------------------------------------------
# Parameters (450-class quadrotor)
# ----------------------------------------------------------------------
ARM_LENGTH = 225.0      # centre of vehicle to motor axis  [mm]
ARM_WIDTH = 20.0        # arm cross-section width          [mm]
ARM_HEIGHT = 12.0       # arm cross-section height         [mm]

BODY_X = 110.0          # central stack footprint          [mm]
BODY_Y = 110.0
BODY_Z = 34.0
BODY_FILLET = 8.0

MOTOR_D = 28.0          # motor can diameter               [mm]
MOTOR_H = 26.0          # motor can height                 [mm]
HUB_D = 12.0            # prop hub diameter                [mm]
HUB_H = 6.0

PROP_D = 254.0          # 10 in propeller diameter         [mm]
PROP_CHORD = 24.0       # blade chord                      [mm]
PROP_T = 3.0            # blade thickness                  [mm]

LEG_D = 10.0            # landing leg diameter             [mm]
LEG_H = 70.0            # landing leg length               [mm]
SKID_L = 220.0          # skid length                      [mm]
SKID_D = 12.0

CAM_X = 72.0            # camera / payload pod position    [mm]
CAM_Z = -26.0
CAM_D = 34.0
CAM_L = 44.0

ARM_ANGLES = [45.0, 135.0, 225.0, 315.0]   # motors 1..4, measured from +x


def central_body():
    """Filleted central stack holding the battery, flight controller, IMU."""
    body = (
        cq.Workplane("XY")
        .box(BODY_X, BODY_Y, BODY_Z)
        .edges("|Z")
        .fillet(BODY_FILLET)
        .edges("|X or |Y")
        .fillet(3.0)
    )
    # lightening pocket in the top deck
    body = (
        body.faces(">Z").workplane()
        .rect(BODY_X - 34, BODY_Y - 34)
        .cutBlind(-5.0)
    )
    return body


def arm(angle_deg):
    """One boom running from the central stack out to a motor mount."""
    a = math.radians(angle_deg)
    bar = (
        cq.Workplane("XY")
        .box(ARM_LENGTH, ARM_WIDTH, ARM_HEIGHT)
        .edges("|X")
        .fillet(3.0)
        .translate((ARM_LENGTH / 2.0, 0, 0))
        .rotate((0, 0, 0), (0, 0, 1), angle_deg)
    )
    # motor mount pad at the outboard end
    pad = (
        cq.Workplane("XY")
        .circle(MOTOR_D / 2.0 + 4.0)
        .extrude(ARM_HEIGHT / 2.0 + 3.0)
        .translate((ARM_LENGTH * math.cos(a), ARM_LENGTH * math.sin(a), -ARM_HEIGHT / 2.0))
    )
    return bar.union(pad)


def motor(angle_deg):
    """Motor can plus prop hub, concentric with the rotor axis."""
    a = math.radians(angle_deg)
    x, y = ARM_LENGTH * math.cos(a), ARM_LENGTH * math.sin(a)
    can = (
        cq.Workplane("XY")
        .circle(MOTOR_D / 2.0)
        .extrude(MOTOR_H)
        .edges(">Z")
        .fillet(2.0)
        .translate((x, y, ARM_HEIGHT / 2.0 + 3.0))
    )
    hub = (
        cq.Workplane("XY")
        .circle(HUB_D / 2.0)
        .extrude(HUB_H)
        .translate((x, y, ARM_HEIGHT / 2.0 + 3.0 + MOTOR_H))
    )
    return can.union(hub)


def propeller(angle_deg, blade_pitch_deg):
    """Two-blade propeller modelled as a slender twisted plank."""
    a = math.radians(angle_deg)
    x, y = ARM_LENGTH * math.cos(a), ARM_LENGTH * math.sin(a)
    z = ARM_HEIGHT / 2.0 + 3.0 + MOTOR_H + HUB_H

    blade = (
        cq.Workplane("XY")
        .rect(PROP_D, PROP_CHORD)
        .extrude(PROP_T)
        .edges("|Z")
        .fillet(PROP_CHORD / 2.2)
    )
    centre = cq.Workplane("XY").circle(HUB_D / 2.0 + 3.0).extrude(PROP_T + 3.0)
    prop = blade.union(centre)
    # a little pitch so the disc reads as a propeller, not a flat bar
    prop = prop.rotate((-PROP_D / 2.0, 0, 0), (PROP_D / 2.0, 0, 0), blade_pitch_deg)
    return prop.translate((x, y, z)).rotate((x, y, 0), (x, y, 1), angle_deg + 20.0)


def landing_gear():
    """Two legs and two skids, offset from the CG along -z (CadQuery z-up)."""
    gear = cq.Workplane("XY")
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = (
                cq.Workplane("XY")
                .circle(LEG_D / 2.0)
                .extrude(-LEG_H)
                .translate((sx * 44.0, sy * 44.0, -BODY_Z / 2.0))
            )
            gear = gear.union(leg)
    for sy in (-1, 1):
        skid = (
            cq.Workplane("XZ")
            .circle(SKID_D / 2.0)
            .extrude(SKID_L)
            .translate((-SKID_L / 2.0, sy * 44.0, -BODY_Z / 2.0 - LEG_H))
            .rotate((0, 0, 0), (0, 0, 1), 90.0)
        )
        # orient the skid along x
        skid = (
            cq.Workplane("YZ")
            .circle(SKID_D / 2.0)
            .extrude(SKID_L)
            .translate((-SKID_L / 2.0, sy * 44.0, -BODY_Z / 2.0 - LEG_H))
        )
        gear = gear.union(skid)
    return gear


def camera_pod():
    """Payload / camera pod at the nose: the second point of interest."""
    pod = (
        cq.Workplane("YZ")
        .circle(CAM_D / 2.0)
        .extrude(CAM_L)
        .translate((CAM_X - CAM_L / 2.0, 0, CAM_Z))
        .edges(">X")
        .fillet(4.0)
    )
    stalk = (
        cq.Workplane("XY")
        .box(30.0, 18.0, 26.0)
        .translate((CAM_X - 24.0, 0, CAM_Z + 16.0))
    )
    return pod.union(stalk)


def build():
    model = central_body()
    for ang in ARM_ANGLES:
        model = model.union(arm(ang))
        model = model.union(motor(ang))
    # rotors 1 and 3 spin CCW, rotors 2 and 4 spin CW -> opposite blade pitch
    for i, ang in enumerate(ARM_ANGLES):
        pitch = 8.0 if i % 2 == 0 else -8.0
        model = model.union(propeller(ang, pitch))
    model = model.union(landing_gear())
    model = model.union(camera_pod())
    return model


if __name__ == "__main__":
    import os

    here = os.path.dirname(os.path.abspath(__file__))
    quad = build()
    cq.exporters.export(quad, os.path.join(here, "quadrotor.step"))
    cq.exporters.export(quad, os.path.join(here, "quadrotor.stl"),
                        tolerance=0.1, angularTolerance=0.2)
    print("exported quadrotor.step and quadrotor.stl")
