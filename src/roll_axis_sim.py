"""
roll_axis_sim.py
Single-axis (roll) rigid-body simulation of the quadrotor.

Euler's equation for a rigid body about its centre of mass, resolved in the
body frame, is

    I_B * alpha  +  omega x (I_B * omega)  +  omega x h_rotors  =  M_B

Taking the x_B component and keeping the pitch and yaw rates as prescribed
inputs (the standard single-axis reduction) gives the roll equation used here:

    Ixx * p_dot = M_control + M_gyro + M_damp + (Iyy - Izz) * q * r

with

    M_control = l * (T3 + T4 - T1 - T2)      differential thrust, l = L/sqrt2
    M_gyro    = -(omega x h)_x = -q * h_z    spinning rotors fighting the turn
    M_damp    = -b * p                       aerodynamic roll damping
    (Iyy-Izz) q r                            inertial cross-coupling

Each rotor is given a first-order speed response, so the commanded rotor
speeds from the mixer do not appear instantly:

    Omega_dot = (Omega_cmd - Omega) / tau

State vector:  [phi, p, Omega1, Omega2, Omega3, Omega4]
"""

import numpy as np

import kinematics as K
import mass_properties as MP
import parameters as P

# ----------------------------------------------------------------------
# Vehicle properties, taken straight from the CAD-derived mass model
# ----------------------------------------------------------------------
_props = MP.compute()
MASS = _props["total_mass_kg"]
INERTIA = _props["inertia_cg_kgm2"]
IXX, IYY, IZZ = INERTIA[0, 0], INERTIA[1, 1], INERTIA[2, 2]

TAU_ROTOR = 0.040          # rotor first-order time constant [s]
KP = 90.0                  # roll attitude proportional gain [1/s^2]
KD = 14.0                  # roll rate damping gain          [1/s]

# ----------------------------------------------------------------------
# Prescribed manoeuvre
# ----------------------------------------------------------------------
T_END = 8.0
DT = 0.001


def roll_command(t):
    """Commanded roll angle [rad]: step to 15 deg, held, then back to level."""
    if 1.0 <= t < 5.0:
        return np.radians(15.0)
    return 0.0


def pitch_rate(t):
    """Prescribed pitch rate [rad/s]: a nose-down pulse to translate forward."""
    return 0.50 if 2.0 <= t < 4.0 else 0.0


def yaw_rate(t):
    """Prescribed yaw rate [rad/s]: a slow constant turn throughout."""
    return 0.30


def yaw_moment_command(t):
    """Yaw moment the controller holds to sustain the turn [N m].

    This is what unbalances the rotor speeds, which is what gives the vehicle a
    non-zero net rotor angular momentum h_z and makes the gyroscopic term live.
    """
    return 0.035


# ----------------------------------------------------------------------
# Mixer: desired wrench -> commanded rotor speeds
# ----------------------------------------------------------------------
def mixer(thrust, m_roll, m_pitch, m_yaw):
    """Invert the control allocation for the X configuration.

    Writing u_i = Omega_i^2,

        T     = K_F (u1 + u2 + u3 + u4)
        M_x   = l K_F (u3 + u4 - u1 - u2)
        M_y   = l K_F (u1 - u2 - u3 + u4)
        M_z   = K_M (u1 - u2 + u3 - u4)

    which inverts in closed form.
    """
    l = P.L_ARM
    a = thrust / P.K_F
    b = m_roll / (l * P.K_F)
    c = m_pitch / (l * P.K_F)
    d = m_yaw / P.K_M

    u = np.array([(a - b + c + d) / 4.0,
                  (a - b - c - d) / 4.0,
                  (a + b - c + d) / 4.0,
                  (a + b + c - d) / 4.0])
    omega_cmd = np.sqrt(np.clip(u, 0.0, None))
    return np.clip(omega_cmd, P.OMEGA_MIN, P.OMEGA_MAX)


def rotor_forces(omegas):
    """Thrust of each rotor [N] from its spin rate."""
    return P.K_F * omegas ** 2


def moments(t, phi, p, omegas):
    """Roll moments acting on the airframe, broken into their sources [N m]."""
    q, r = pitch_rate(t), yaw_rate(t)
    T = rotor_forces(omegas)

    m_control = P.L_ARM * (T[2] + T[3] - T[0] - T[1])

    omega_dict = {k + 1: omegas[k] for k in range(4)}
    h_z = K.rotor_axial_momentum(P.J_ROTOR, omega_dict, P.SPIN_SENSE)
    m_gyro = K.gyroscopic_moment(np.array([p, q, r]), h_z)[0]

    m_damp = -P.B_ROLL * p
    m_cross = (IYY - IZZ) * q * r

    return m_control, m_gyro, m_damp, m_cross, h_z


def derivatives(t, state):
    """State derivative for the RK4 integrator."""
    phi, p = state[0], state[1]
    omegas = state[2:6]

    # attitude controller -> desired roll moment
    m_roll_cmd = IXX * (KP * (roll_command(t) - phi) - KD * p)

    # thrust held so the vertical component balances weight
    thrust_cmd = MASS * P.G / max(np.cos(phi), 0.5)
    omega_cmd = mixer(thrust_cmd, m_roll_cmd, 0.0, yaw_moment_command(t))

    m_control, m_gyro, m_damp, m_cross, _ = moments(t, phi, p, omegas)
    p_dot = (m_control + m_gyro + m_damp + m_cross) / IXX

    return np.concatenate(([p, p_dot], (omega_cmd - omegas) / TAU_ROTOR))


def simulate():
    """Integrate the roll axis and return a dict of time histories."""
    n = int(T_END / DT) + 1
    t = np.linspace(0.0, T_END, n)

    omega_hover = np.sqrt(MASS * P.G / (4.0 * P.K_F))
    state = np.concatenate(([0.0, 0.0], np.full(4, omega_hover)))

    log = {key: np.zeros(n) for key in
           ("phi", "p", "p_dot", "m_control", "m_gyro", "m_damp", "m_cross",
            "h_z", "theta", "q", "r", "thrust")}
    log["omegas"] = np.zeros((n, 4))
    log["thrusts"] = np.zeros((n, 4))

    theta = 0.0
    for i, ti in enumerate(t):
        phi, p, omegas = state[0], state[1], state[2:6]
        m_c, m_g, m_d, m_x, h_z = moments(ti, phi, p, omegas)

        log["phi"][i], log["p"][i] = phi, p
        log["p_dot"][i] = (m_c + m_g + m_d + m_x) / IXX
        log["m_control"][i], log["m_gyro"][i] = m_c, m_g
        log["m_damp"][i], log["m_cross"][i] = m_d, m_x
        log["h_z"][i], log["theta"][i] = h_z, theta
        log["q"][i], log["r"][i] = pitch_rate(ti), yaw_rate(ti)
        log["omegas"][i] = omegas
        log["thrusts"][i] = rotor_forces(omegas)
        log["thrust"][i] = rotor_forces(omegas).sum()

        # classic RK4 step
        k1 = derivatives(ti, state)
        k2 = derivatives(ti + DT / 2, state + DT / 2 * k1)
        k3 = derivatives(ti + DT / 2, state + DT / 2 * k2)
        k4 = derivatives(ti + DT, state + DT * k3)
        state = state + DT / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        theta += pitch_rate(ti) * DT

    log["t"] = t
    return log


def point_histories(log):
    """Velocity and acceleration of the CG, rotor 1 hub and camera pod.

    The CG acceleration in body axes comes from the resultant of thrust and
    gravity; the two body-fixed points then follow from the rigid-body
    relations in kinematics.py.
    """
    n = len(log["t"])
    out = {name: {"v": np.zeros((n, 3)), "a": np.zeros((n, 3)),
                  "a_tan": np.zeros((n, 3)), "a_cen": np.zeros((n, 3))}
           for name in ("cg", "rotor1", "camera")}

    r_m1 = P.R_ROTOR[1]
    r_cam = P.R_CAMERA

    for i in range(n):
        phi, theta = log["phi"][i], log["theta"][i]
        omega = np.array([log["p"][i], log["q"][i], log["r"][i]])
        alpha = np.array([log["p_dot"][i], 0.0, 0.0])

        # gravity resolved in body axes, plus the rotor thrust along -z_B
        g_body = P.G * np.array([-np.sin(theta),
                                 np.cos(theta) * np.sin(phi),
                                 np.cos(theta) * np.cos(phi)])
        a_cg = g_body + np.array([0.0, 0.0, -log["thrust"][i] / MASS])

        # the CG velocity itself is not integrated in this single-axis study;
        # only the relative terms, which is what the comparison needs
        v_cg = np.zeros(3)

        out["cg"]["a"][i] = a_cg
        out["cg"]["v"][i] = v_cg
        for name, r in (("rotor1", r_m1), ("camera", r_cam)):
            out[name]["v"][i] = K.point_velocity(v_cg, omega, r)
            tot, tan, cen = K.point_acceleration(a_cg, omega, alpha, r)
            out[name]["a"][i] = tot
            out[name]["a_tan"][i] = tan
            out[name]["a_cen"][i] = cen

    return out


def angular_momentum_history(log):
    """Angular momentum of the vehicle about its CG, resolved in {B}."""
    n = len(log["t"])
    H = np.zeros((n, 3))
    for i in range(n):
        omega = np.array([log["p"][i], log["q"][i], log["r"][i]])
        H[i] = K.angular_momentum(INERTIA, omega, log["h_z"][i])
    return H


if __name__ == "__main__":
    log = simulate()
    print(f"mass {MASS:.3f} kg,  Ixx {IXX:.5f} kg m^2")
    print(f"peak roll rate      {np.degrees(np.abs(log['p']).max()):7.2f} deg/s")
    print(f"peak control moment {np.abs(log['m_control']).max():7.4f} N m")
    print(f"peak gyro moment    {np.abs(log['m_gyro']).max():7.4f} N m")
    print(f"net rotor momentum  {log['h_z'].mean():7.5f} kg m^2/s")
