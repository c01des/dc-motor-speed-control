"""TP2: digital (sampled) control of a continuous plant.

Plant G(p) = 2.3 / ((1 + p)(1 + 0.1 p)), proportional controller K,
zero-order hold with period Te, measurement noise and a Butterworth filter.
"""
import numpy as np
from scipy.optimize import brentq
from scipy.signal import cont2discrete, tf2ss

from .model import TP2_PLANT

# 2nd order Butterworth from the TP2 report: Y(s)/U(s) = 1.579e4 / (s^2 + 177.7 s + 1.579e4)
BUTTERWORTH_REPORT = (np.array([1.579e4]), np.array([1.0, 177.7, 1.579e4]))


def p_gain_for_damping(two_zeta=1.4, plant=TP2_PLANT):
    """K so that the closed loop K G / (1 + K G) has damping two_zeta / 2.

    For G = b / (a2 s^2 + a1 s + a0): 1 + b K = a1^2 / (a2 (2 zeta)^2).
    The report uses 2 zeta = 1.4 (zeta = 0.707 rounded) and gets K = 2.24.
    """
    (b,), (a2, a1, a0) = plant
    return (a1 ** 2 / (a2 * two_zeta ** 2) - a0) / b


def discrete_closed_loop_poles(k, te, plant=TP2_PLANT):
    """Poles of K G(z) / (1 + K G(z)), G(z) = ZOH equivalent of G(s) at Te."""
    numd, dend, _ = cont2discrete((plant[0], plant[1]), te, method="zoh")
    numd = np.trim_zeros(np.atleast_1d(np.squeeze(numd)), "f")
    char = np.polyadd(dend, k * numd)
    return np.roots(char)


def critical_sampling_period(k, plant=TP2_PLANT, lo=1e-3, hi=2.0):
    """Smallest Te where the sampled loop reaches the stability limit |z| = 1."""
    def f(te):
        return np.max(np.abs(discrete_closed_loop_poles(k, te, plant))) - 1.0
    grid = np.linspace(lo, hi, 2000)
    vals = [f(x) for x in grid]
    i = next(j for j in range(len(vals) - 1) if vals[j] < 0 <= vals[j + 1])
    return float(brentq(f, grid[i], grid[i + 1]))


def alias_frequency(f_signal, f_sample):
    """Apparent frequency of a sine at f_signal after sampling at f_sample."""
    return abs(f_signal - round(f_signal / f_sample) * f_sample)


class _Block:
    """Strictly proper SISO LTI block, discretized exactly at dt (ZOH)."""

    def __init__(self, num, den, dt):
        A, B, C, D = tf2ss(num, den)
        Ad, Bd, Cd, _, _ = cont2discrete((A, B, C, D), dt, method="zoh")
        self.Ad, self.Bd, self.Cd = Ad, Bd[:, 0], Cd[0]
        self.x = np.zeros(Ad.shape[0])

    def output(self):
        return float(self.Cd @ self.x)

    def update(self, u):
        self.x = self.Ad @ self.x + self.Bd * u


def simulate_loop(k, t_end, te=None, dt=1e-4, ref=1.0, noise_hz=None,
                  noise_amp=1.0, filt=None, offset=0.0, plant=TP2_PLANT):
    """Unit-step response of the TP2 loops (same structure as the report's models).

    te=None: analog loop. Otherwise the controller output goes through a
    zero-order hold with period te. Noise is a sine added to the measured
    output (feedback path only). filt is an optional (num, den) filter in
    the feedback path. offset is a constant added to the plant input.
    """
    g = _Block(*plant, dt)
    f = _Block(*filt, dt) if filt is not None else None
    n_hold = None if te is None else int(round(te / dt))
    t = np.arange(0.0, t_end + dt / 2, dt)
    y = np.empty_like(t)
    u = 0.0
    for i, ti in enumerate(t):
        yi = g.output()
        y[i] = yi
        meas = yi + (noise_amp * np.sin(2 * np.pi * noise_hz * ti) if noise_hz else 0.0)
        if f is not None:
            fb = f.output()
            f.update(meas)
        else:
            fb = meas
        if n_hold is None or i % n_hold == 0:
            u = k * (ref - fb)
        g.update(u + offset)
    return t, y
