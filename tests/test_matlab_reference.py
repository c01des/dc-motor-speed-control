"""Compare the Python models with data exported from the original Simulink models.

The reference files are produced by matlab/export_reference.m and committed in
results/matlab_reference/, so these tests run without MATLAB.
"""
from pathlib import Path

import numpy as np
import pytest

from dc_motor.analysis import feedback_unity, margins, simulate_tf_step, step_metrics
from dc_motor.model import TP2_PLANT, second_order_tf
from dc_motor.tp1 import simulate_motor
from dc_motor.tp2 import BUTTERWORTH_REPORT, discrete_closed_loop_poles, simulate_loop

REF = Path(__file__).resolve().parent.parent / "results" / "matlab_reference"


def summary():
    lines = (REF / "summary.txt").read_text().splitlines()[1:]
    return {k: float(v) for k, v in (line.split() for line in lines)}


def test_tp1_open_loop_matches_simulink():
    d = np.loadtxt(REF / "tp1_open_loop.csv", delimiter=",", skiprows=1)
    t, y = simulate_motor(0.1, 1e-5, 100.0)
    assert np.max(np.abs(np.interp(d[:, 0], t, y) - d[:, 1])) < 0.05
    tm, ym = simulate_tf_step(*second_order_tf(0.657, 329.73, 0.303), 0.1, 1e-5, 100.0)
    assert np.max(np.abs(np.interp(d[:, 0], tm, ym) - d[:, 2])) < 0.05


def test_tp1_p_loop_matches_simulink():
    d = np.loadtxt(REF / "tp1_p_loop_kp49.csv", delimiter=",", skiprows=1)
    t, y = simulate_motor(0.5, 1e-5, 100.0, cr_step=100.0, t_load=0.1, kp=49.0)
    err = np.interp(d[:, 0], t, y) - d[:, 1]
    assert np.sqrt(np.mean(err ** 2)) < 0.1   # rad/s
    assert np.max(np.abs(err)) < 1.0           # fast 300 Hz transient, variable-step solver


def test_tp2_values_match_control_toolbox():
    ref = summary()
    num, den = feedback_unity(2.24 * TP2_PLANT[0], TP2_PLANT[1])
    t, y = simulate_tf_step(num, den, 6.0, 1e-4)
    m = step_metrics(t, y)
    assert m["final"] == pytest.approx(ref["tp2_final"], abs=1e-4)
    assert 100 * m["overshoot"] == pytest.approx(ref["tp2_overshoot_pct"], abs=0.01)
    assert m["t_settle"] == pytest.approx(ref["tp2_settling_5pct_s"], abs=1e-3)
    mg = margins(2.24 * TP2_PLANT[0], TP2_PLANT[1])
    assert mg["pm_deg"] == pytest.approx(ref["tp2_pm_deg"], abs=1e-3)
    assert mg["wc"] == pytest.approx(ref["tp2_wc_rad_s"], abs=1e-3)
    for te in (0.01, 0.025, 0.05, 0.1, 0.25, 0.5, 1.0):
        mag = np.max(np.abs(discrete_closed_loop_poles(2.24, te)))
        assert mag == pytest.approx(ref[f"tp2_max_pole_mag_Te_{te:g}"], abs=1e-5)


def test_tp2_offset_case_matches_saved_model():
    t, y = simulate_loop(2.24, 4.0, te=0.025, noise_hz=150, filt=BUTTERWORTH_REPORT, offset=0.2)
    assert y[t >= 3].mean() == pytest.approx(summary()["tp2_offset_case_mean_output"], abs=2e-3)
