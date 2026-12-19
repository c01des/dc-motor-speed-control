"""TP1: DC motor behaviour model, P speed control, PI speed control."""
import numpy as np
from scipy.optimize import brentq

from .analysis import freq_response, simulate_ss
from .model import MotorParams, motor_state_space


def identify_second_order(t, y, amplitude):
    """Identify k, D, zeta, wn from an underdamped step response.

    Same method as the TP1 report (Question 2): read the final value b,
    the first overshoot a, and the oscillation period Tosc.
    """
    t = np.asarray(t)
    y = np.asarray(y)
    b = float(np.mean(y[-max(5, len(y) // 100):]))
    peaks = [i for i in range(1, len(y) - 1) if y[i] >= y[i - 1] and y[i] > y[i + 1]]
    i1, i2 = peaks[0], peaks[1]
    a = float(y[i1] - b)
    t_osc = float(t[i2] - t[i1])
    w_osc = 2 * np.pi / t_osc
    ln_ov = np.log(a / b)
    zeta = float(-ln_ov / np.sqrt(np.pi ** 2 + ln_ov ** 2))
    wn = float(w_osc / np.sqrt(1 - zeta ** 2))
    return {"b": b, "a": a, "Tosc": t_osc, "Wosc": float(w_osc),
            "k": b / amplitude, "D": (a + b) / b, "zeta": zeta, "wn": wn}


def p_gain_for_accuracy(k_static, rel_error=0.02):
    """Kp so that 1 / (1 + k Kp) = rel_error (report: Kp = 49 / K)."""
    return (1.0 / rel_error - 1.0) / k_static


def pi_design_report_method(num, den, pm_deg=45.0, pi_lag_deg=45.0):
    """PI design used in the TP1 report (Question 6), completed.

    C(s) = Kp (1 + 1 / (Ti s)). The report fixes the PI phase lag at the
    crossover to 45 deg, so wc Ti = 1 and Ki = Kp wc. The plant phase at wc
    must then be -180 + pm + lag (-90 deg for pm = 45 deg). Kp sets |C H| = 1.
    """
    target = np.radians(-180.0 + pm_deg + pi_lag_deg)

    def phase_err(w):
        return np.angle(freq_response(num, den, w)) - target

    w = np.logspace(-2, 6, 20000)
    ph = np.unwrap(np.angle(freq_response(num, den, w)))
    i = int(np.where(np.diff(np.sign(ph - target)) != 0)[0][0])
    wc = brentq(phase_err, w[i], w[i + 1])
    ti = 1.0 / (wc * np.tan(np.radians(pi_lag_deg)))
    pi_mag = np.sqrt(1 + 1 / (wc * ti) ** 2)
    kp = 1.0 / (pi_mag * abs(freq_response(num, den, wc)))
    return {"wc": float(wc), "Ti": float(ti), "Kp": float(kp), "Ki": float(kp / ti)}


def simulate_motor(t_end, dt, u_ref, cr_step=0.0, t_load=None, kp=None, ti=None,
                   p: MotorParams = MotorParams()):
    """Simulate the physical motor model (the Tp1.slx structure).

    Open loop if kp is None (u_ref is the voltage U). Otherwise u_ref is the
    speed set point and U = Kp e (+ Kp/Ti integral of e if ti is given).
    A load torque step cr_step starts at t_load. No voltage limit, as in
    the original Simulink models.
    """
    A, B, C, _ = motor_state_space(p)
    bu, bc = B[:, [0]], B[:, [1]]
    if kp is None:
        Acl, Bcl, Ccl = A, np.hstack([bu, bc]), C
    elif ti is None:
        Acl = A - kp * bu @ C
        Bcl = np.hstack([kp * bu, bc])
        Ccl = C
    else:
        # extra state xi = integral of e; U = Kp e + (Kp / Ti) xi
        Acl = np.block([[A - kp * bu @ C, (kp / ti) * bu],
                        [-C, np.zeros((1, 1))]])
        Bcl = np.block([[kp * bu, bc], [np.ones((1, 1)), np.zeros((1, 1))]])
        Ccl = np.hstack([C, np.zeros((1, 1))])
    t = np.arange(0.0, t_end + dt / 2, dt)
    u = np.zeros((len(t), 2))
    u[:, 0] = u_ref
    if t_load is not None:
        u[t >= t_load - dt / 2, 1] = cr_step
    y = simulate_ss(Acl, Bcl, Ccl, np.zeros((1, 2)), u, dt)[:, 0]
    return t, y
