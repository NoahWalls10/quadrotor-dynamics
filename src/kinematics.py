"""
kinematics.py
Rigid-body kinematics of the points of interest on the airframe.

Every point P that is bolted to the airframe has a position vector r_P/B that
is constant when expressed in the body frame {B}.  Its motion relative to the
inertial frame therefore follows from the rigid-body relations

    v_P = v_B + omega x r_P/B
    a_P = a_B + alpha x r_P/B + omega x (omega x r_P/B)

where the three terms of the acceleration are, in order, the acceleration the
whole vehicle shares, the tangential (Euler) term driven by angular
acceleration, and the centripetal term driven by angular velocity.  All
quantities here are resolved in {B}.

The two points tracked in this project are

    {M1}  the hub of rotor 1  -- where thrust and rotor angular momentum enter
    {C}   the camera pod      -- what the mission actually cares about

and the attitude of {B} relative to the inertial frame {I} is carried by the
3-2-1 (yaw-pitch-roll) rotation matrix below.
"""

import numpy as np


def skew(v):
    """Skew-symmetric matrix such that skew(v) @ w == cross(v, w)."""
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def rotation_bi(phi, theta, psi):
    """Rotation matrix from the inertial frame {I} to the body frame {B}.

    3-2-1 sequence: yaw psi about z, then pitch theta about y, then roll phi
    about x.  The transpose maps body components back into {I}.
    """
    cph, sph = np.cos(phi), np.sin(phi)
    cth, sth = np.cos(theta), np.sin(theta)
    cps, sps = np.cos(psi), np.sin(psi)

    Rx = np.array([[1, 0, 0], [0, cph, sph], [0, -sph, cph]])
    Ry = np.array([[cth, 0, -sth], [0, 1, 0], [sth, 0, cth]])
    Rz = np.array([[cps, sps, 0], [-sps, cps, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def point_velocity(v_B, omega, r_PB):
    """Velocity of point P, resolved in {B}."""
    return v_B + np.cross(omega, r_PB)


def point_acceleration(a_B, omega, alpha, r_PB):
    """Acceleration of point P, resolved in {B}.

    Returns the total and the three contributions separately so the relative
    size of the tangential and centripetal terms can be plotted.
    """
    tangential = np.cross(alpha, r_PB)
    centripetal = np.cross(omega, np.cross(omega, r_PB))
    return a_B + tangential + centripetal, tangential, centripetal


def angular_momentum(inertia, omega, rotor_momentum_z=0.0):
    """Angular momentum of the vehicle about its CG, resolved in {B}.

        H_B = I_B * omega  +  h_rotors

    The spinning rotors add their own momentum along the rotor axis.  With
    z_B pointing down and a rotor turning counter-clockwise seen from above,
    that rotor's momentum points along -z_B, which the sign convention in
    rotor_axial_momentum() already accounts for.
    """
    return inertia @ omega + np.array([0.0, 0.0, rotor_momentum_z])


def rotor_axial_momentum(j_rotor, omegas, spin_sense):
    """Net rotor angular momentum along z_B.

    omegas is a dict {rotor index: spin rate [rad/s]}, always positive.
    spin_sense is +1 for counter-clockwise seen from above, -1 for clockwise.
    A counter-clockwise rotor has momentum along -z_B, hence the minus sign.
    """
    return -j_rotor * sum(spin_sense[k] * omegas[k] for k in omegas)


def gyroscopic_moment(omega, rotor_momentum_z):
    """Moment the spinning rotors apply to the airframe, resolved in {B}.

    Euler's equation for the whole system carries the term omega x h.  Moving
    it to the moment side of the equation gives the gyroscopic moment felt by
    the airframe:

        M_gyro = - omega x h ,    h = [0, 0, h_z]

    so a pitch rate with a non-zero net rotor momentum produces a roll moment,
    and a roll rate produces a pitch moment.  This is the coupling that makes a
    quadrotor with unmatched rotor speeds wander off axis.
    """
    h = np.array([0.0, 0.0, rotor_momentum_z])
    return -np.cross(omega, h)
