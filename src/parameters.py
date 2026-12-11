r"""
parameters.py
Physical parameters of the 450-class quadrotor.

Body frame {B} is fixed to the airframe with its origin at the centre of mass:

    x_B  forward   (bisects the two front arms)
    y_B  right
    z_B  down

This is the standard aerospace / NED body convention, so rotor thrust acts
along -z_B and gravity acts along +z_B.

Rotor numbering and spin direction (viewed from above, X configuration):

              x_B (forward)
                  ^
        4 (CW)    |    1 (CCW)
            \     |     /
             \    |    /
              +---o---+------> y_B (right)
             /    |    \
            /     |     \
        3 (CCW)   |    2 (CW)
"""

import numpy as np

# ----------------------------------------------------------------------
# Geometry (metres) -- matches cad/build_quadrotor.py
# ----------------------------------------------------------------------
ARM_LENGTH = 0.225                       # CG to rotor axis along the boom
L_ARM = ARM_LENGTH / np.sqrt(2.0)        # moment arm about x_B and y_B

# Rotor hub positions in {B}.  z is negative because the rotor discs sit
# above the CG and z_B points down.
ROTOR_Z = -0.041
R_ROTOR = {
    1: np.array([+L_ARM, +L_ARM, ROTOR_Z]),   # front right, CCW
    2: np.array([-L_ARM, +L_ARM, ROTOR_Z]),   # rear  right, CW
    3: np.array([-L_ARM, -L_ARM, ROTOR_Z]),   # rear  left,  CCW
    4: np.array([+L_ARM, -L_ARM, ROTOR_Z]),   # front left,  CW
}

# +1 for counter-clockwise seen from above, -1 for clockwise.
SPIN_SENSE = {1: +1, 2: -1, 3: +1, 4: -1}

# Camera / payload pod at the nose, slung below the CG.
R_CAMERA = np.array([0.072, 0.0, 0.026])

# ----------------------------------------------------------------------
# Mass budget (kg).  Lumped items are added to the airframe shell inertia
# that mass_properties.py integrates directly from the CAD mesh.
# ----------------------------------------------------------------------
M_AIRFRAME = 0.420        # booms, central stack, landing gear (CAD shell)
M_MOTOR = 0.062           # one motor can, at each rotor hub
M_BATTERY = 0.400         # 4S LiPo, in the central stack
M_ELECTRONICS = 0.160     # flight controller, ESCs, PDB, receiver
M_CAMERA = 0.090          # camera pod

# Positions of the lumped items in {B}
R_BATTERY = np.array([0.0, 0.0, 0.012])
R_ELECTRONICS = np.array([0.0, 0.0, -0.010])

# ----------------------------------------------------------------------
# Rotor and aerodynamic coefficients
# ----------------------------------------------------------------------
J_ROTOR = 8.0e-5          # spin inertia of one prop + bell   [kg m^2]
K_F = 8.20e-6             # thrust coefficient   T = K_F * Omega^2   [N s^2]
K_M = 1.40e-7             # drag torque coeff.   Q = K_M * Omega^2   [N m s^2]
B_ROLL = 0.0090           # aerodynamic roll damping          [N m s/rad]

OMEGA_MIN = 150.0         # rotor speed limits [rad/s]
OMEGA_MAX = 1100.0

G = 9.81                  # [m/s^2]
