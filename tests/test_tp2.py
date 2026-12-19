"""TP2 checks: analog P control, sampling, noise and offset."""
import numpy as np
import pytest

from dc_motor.analysis import feedback_unity, margins, simulate_tf_step, step_metrics
from dc_motor.model import TP2_PLANT
from dc_motor.tp2 import (BUTTERWORTH_REPORT, alias_frequency, critical_sampling_period,
                          discrete_closed_loop_poles, p_gain_for_damping, simulate_loop)

K = 2.24


def test_gain_for_damping_matches_report():
    assert p_gain_for_damping(1.4) == pytest.approx(2.24, abs=0.01)  # report: K = 2.24


def test_analog_p_loop_matches_report():
    num, den = feedback_unity(K * TP2_PLANT[0], TP2_PLANT[1])
    t, y = simulate_tf_step(num, den, 6.0, 1e-4)
    m = step_metrics(t, y)
    assert m["final"] == pytest.approx(0.8375, abs=1e-3)              # report: 0.8375
    assert 100 * m["overshoot"] == pytest.approx(4.54, abs=0.05)      # report: 4.54 %
    assert m["t_settle"] == pytest.approx(0.4, abs=0.05)              # report: about 0.4 s
    mg = margins(K * TP2_PLANT[0], TP2_PLANT[1])
    assert mg["pm_deg"] == pytest.approx(77.7, abs=0.05)              # report: 77.7 deg
    assert mg["wc"] == pytest.approx(4.58, abs=0.01)                  # report: 4.58 rad/s


def test_loop_simulator_matches_exact_analog_response():
    num, den = feedback_unity(K * TP2_PLANT[0], TP2_PLANT[1])
    t, y = simulate_tf_step(num, den, 3.0, 1e-4)
    t2, y2 = simulate_loop(K, 3.0, te=None, dt=1e-4)
    assert np.max(np.abs(y - y2)) < 1e-3


def test_sampled_loop_is_stable_until_about_562_ms():
    for te in (0.01, 0.025, 0.05, 0.1, 0.25, 0.5):
        assert np.max(np.abs(discrete_closed_loop_poles(K, te))) < 1
    assert np.max(np.abs(discrete_closed_loop_poles(K, 0.6))) > 1
    assert critical_sampling_period(K) == pytest.approx(0.562, abs=0.002)


def test_peaks_match_report_scope_plots():
    # Report figures for Te = 250 ms and 500 ms peak at about 1.14 and 1.76.
    for te, peak in ((0.25, 1.14), (0.5, 1.76)):
        t, y = simulate_loop(K, 5.0, te=te, dt=1e-3)
        assert y.max() == pytest.approx(peak, abs=0.02)


def test_alias_frequencies():
    assert alias_frequency(122, 40) == pytest.approx(2)
    assert alias_frequency(150, 40) == pytest.approx(10)


def test_butterworth_from_report_is_20_hz():
    wc = np.sqrt(BUTTERWORTH_REPORT[1][2])
    assert wc / (2 * np.pi) == pytest.approx(20.0, abs=0.05)
    assert BUTTERWORTH_REPORT[1][1] == pytest.approx(np.sqrt(2) * wc, rel=1e-3)


def test_filter_reduces_aliased_noise():
    def ripple(**kw):
        t, y = simulate_loop(K, 6.0, te=0.025, noise_hz=122, **kw)
        tail = y[t > 3]
        return tail.max() - tail.min()
    assert ripple(filt=BUTTERWORTH_REPORT) < 0.1 * ripple()


def test_offset_shifts_output():
    t, y = simulate_loop(K, 4.0, te=0.025, offset=0.2)
    assert y[t > 3].mean() == pytest.approx(0.8375 + 2.3 * 0.2 / (1 + 2.3 * K), abs=1e-3)
