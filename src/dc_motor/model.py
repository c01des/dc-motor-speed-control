"""DC motor model from TP1 and the second-order plant from TP2.

All parameter values come from the original MATLAB script
matlab/tp1_motor_params.m and from the TP reports.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class MotorParams:
    """Separately excited DC motor (values from matlab/tp1_motor_params.m)."""

    R: float = 0.2      # armature resistance [ohm]
    L: float = 1e-3     # armature inductance [H]
    J: float = 0.021    # rotor inertia [kg m^2]
    K: float = 1.52     # torque / back-EMF constant [N m/A] = [V s/rad]
    Kf: float = 0.01    # viscous friction [N m s/rad]


def motor_state_space(p: MotorParams = MotorParams()):
    """State x = [i, omega], inputs u = [U, Cr], output y = omega.

    L di/dt = U - R i - K omega
    J dw/dt = K i - Kf omega - Cr
    This is the block diagram of Tp1.slx: 1/(Ls+R), gain K, 1/(Js+Kf), gain K.
    """
    A = np.array([[-p.R / p.L, -p.K / p.L],
                  [p.K / p.J, -p.Kf / p.J]])
    B = np.array([[1 / p.L, 0.0],
                  [0.0, -1 / p.J]])
    C = np.array([[0.0, 1.0]])
    D = np.zeros((1, 2))
    return A, B, C, D


def motor_speed_tf(p: MotorParams = MotorParams()):
    """Omega/U as (num, den) polynomials in s (highest power first)."""
    num = np.array([p.K])
    den = np.polymul([p.L, p.R], [p.J, p.Kf]) + np.array([0, 0, p.K ** 2])
    return num, den


def motor_second_order_terms(p: MotorParams = MotorParams()):
    """Exact static gain, natural frequency and damping of Omega/U."""
    num, den = motor_speed_tf(p)
    k = num[0] / den[2]
    wn = np.sqrt(den[2] / den[0])
    zeta = den[1] / (2 * wn * den[0])
    return float(k), float(wn), float(zeta)


def second_order_tf(k: float, wn: float, zeta: float):
    """H(s) = k wn^2 / (s^2 + 2 zeta wn s + wn^2), the TP1 behaviour model."""
    return np.array([k * wn ** 2]), np.array([1.0, 2 * zeta * wn, wn ** 2])


# TP1 behaviour model as identified in the report (Question 2 and 3).
TP1_REPORT_MODEL = {"k": 0.657, "D": 1.368, "wn": 329.75, "zeta": 0.305}

# TP2 plant: G(p) = 2.3 / ((1 + p)(1 + 0.1 p)), from matlab/tp2_plant.m.
TP2_PLANT = (np.array([2.3]), np.array([0.1, 1.1, 1.0]))
