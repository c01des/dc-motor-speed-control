"""Frequency and time domain tools (NumPy and SciPy only)."""
import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq
from scipy.signal import tf2ss


def freq_response(num, den, w):
    s = 1j * np.asarray(w, dtype=float)
    return np.polyval(num, s) / np.polyval(den, s)


def margins(num, den, w_min=1e-3, w_max=1e6):
    """Phase margin [deg] and gain crossover [rad/s] of an open loop L(s).

    Also returns the gain margin [dB] (inf if the phase never reaches -180 deg).
    """
    w = np.logspace(np.log10(w_min), np.log10(w_max), 200_000)
    L = freq_response(num, den, w)
    mag = np.abs(L)
    phase = np.unwrap(np.angle(L))
    out = {"pm_deg": None, "wc": None, "gm_db": np.inf, "w180": None}
    idx = np.where(np.diff(np.sign(mag - 1.0)) != 0)[0]
    if idx.size:
        i = idx[0]
        wc = brentq(lambda x: abs(freq_response(num, den, x)) - 1.0, w[i], w[i + 1])
        ph = np.interp(np.log(wc), np.log(w), phase)
        out["wc"] = float(wc)
        out["pm_deg"] = float(180.0 + np.degrees(ph))
    idx = np.where(np.diff(np.sign(phase + np.pi)) != 0)[0]
    if idx.size:
        i = idx[0]
        w180 = float(np.exp(np.interp(-np.pi, phase[i:i + 2][::-1], np.log(w[i:i + 2])[::-1])))
        out["w180"] = w180
        out["gm_db"] = float(-20 * np.log10(abs(freq_response(num, den, w180))))
    return out


def series(*tfs):
    num, den = np.array([1.0]), np.array([1.0])
    for n, d in tfs:
        num, den = np.polymul(num, n), np.polymul(den, d)
    return num, den


def feedback_unity(num, den):
    """Closed loop L / (1 + L) for L = num/den."""
    n = np.asarray(num, float)
    d = np.asarray(den, float)
    n_pad = np.concatenate([np.zeros(len(d) - len(n)), n])
    return n, d + n_pad


def simulate_ss(A, B, C, D, u, dt):
    """Exact zero-order-hold simulation: u has shape (N, n_inputs)."""
    A, B, C, D = (np.atleast_2d(np.asarray(m, float)) for m in (A, B, C, D))
    n, m = A.shape[0], B.shape[1]
    M = expm(np.block([[A, B], [np.zeros((m, n + m))]]) * dt)
    Ad, Bd = M[:n, :n], M[:n, n:]
    x = np.zeros(n)
    y = np.empty((len(u), C.shape[0]))
    for k, uk in enumerate(u):
        y[k] = C @ x + D @ uk
        x = Ad @ x + Bd @ uk
    return y


def simulate_tf_step(num, den, t_end, dt, amplitude=1.0):
    A, B, C, D = tf2ss(num, den)
    t = np.arange(0.0, t_end + dt / 2, dt)
    u = np.full((len(t), 1), amplitude)
    return t, simulate_ss(A, B, C, D, u, dt)[:, 0]


def step_metrics(t, y, settle_band=0.05):
    """Final value, peak, overshoot and settling time (band relative to final)."""
    y = np.asarray(y)
    yf = float(np.mean(y[-max(5, len(y) // 100):]))
    i_pk = int(np.argmax(y))
    outside = np.where(np.abs(y - yf) > settle_band * abs(yf))[0]
    ts = float(t[outside[-1] + 1]) if outside.size and outside[-1] + 1 < len(t) else float(t[0])
    return {
        "final": yf,
        "peak": float(y[i_pk]),
        "t_peak": float(t[i_pk]),
        "overshoot": float((y[i_pk] - yf) / yf) if yf else float("nan"),
        "t_settle": ts,
    }
