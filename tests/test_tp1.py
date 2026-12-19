"""TP1 checks: motor model, identification, P and PI speed control."""
import numpy as np
import pytest

from dc_motor.analysis import margins, series
from dc_motor.model import motor_second_order_terms, motor_speed_tf, second_order_tf
from dc_motor.tp1 import (identify_second_order, p_gain_for_accuracy,
                          pi_design_report_method, simulate_motor)

SCRIPT_MODEL = second_order_tf(0.657, 329.73, 0.303)  # last values in tp1_motor_params.m


def test_physical_model_matches_identified_static_gain():
    k, wn, zeta = motor_second_order_terms()
    assert k == pytest.approx(0.657, abs=1e-3)      # report: k = 0.657
    assert wn == pytest.approx(329.75, rel=0.01)    # report: wn = 329.75
    assert zeta == pytest.approx(0.305, abs=0.005)  # report: z = 0.305


def test_identification_from_step_reproduces_report_values():
    t, y = simulate_motor(0.1, 1e-5, 100.0)
    ident = identify_second_order(t, y, 100.0)
    assert ident["b"] == pytest.approx(65.72, abs=0.05)      # report: b = 65.72
    assert ident["a"] == pytest.approx(24.41, rel=0.01)      # report: a = 24.41
    assert ident["Tosc"] == pytest.approx(0.02001, rel=0.01)  # report: Tosc = 0.02001
    assert ident["D"] == pytest.approx(1.368, abs=0.005)     # report: D = 1.368


def test_identified_model_fits_physical_model():
    t, y = simulate_motor(0.1, 1e-5, 100.0)
    ident = identify_second_order(t, y, 100.0)
    from dc_motor.analysis import simulate_tf_step
    _, ym = simulate_tf_step(*second_order_tf(ident["k"], ident["wn"], ident["zeta"]), 0.1, 1e-5, 100.0)
    assert np.max(np.abs(ym - y)) < 0.5  # rad/s, on a 90 rad/s peak


def test_open_loop_speed_drops_under_load():
    t, y = simulate_motor(0.2, 1e-5, 100.0, cr_step=100.0, t_load=0.1)
    # static drop = Cr R / (R Kf + K^2)
    assert y[-1] == pytest.approx(65.73 - 100 * 0.2 / (0.2 * 0.01 + 1.52 ** 2), abs=0.02)


def test_p_gain_formula():
    assert p_gain_for_accuracy(1.0) == pytest.approx(49.0)  # report: Kp = 49 / K
    assert p_gain_for_accuracy(0.657) == pytest.approx(74.58, abs=0.01)


def test_p_control_phase_margin_matches_report_bode():
    m = margins(49 * SCRIPT_MODEL[0], SCRIPT_MODEL[1])
    assert m["pm_deg"] == pytest.approx(6.21, abs=0.01)  # report: Pm = 6.21 deg
    assert m["wc"] == pytest.approx(1890, rel=0.01)      # report: at 1.89e3 rad/s


def test_pi_design_gives_45_degrees_on_both_models():
    pi = pi_design_report_method(*SCRIPT_MODEL)
    assert pi["wc"] * pi["Ti"] == pytest.approx(1.0)  # report: wc Ti = 1
    C = (np.array([pi["Kp"] * pi["Ti"], pi["Kp"]]), np.array([pi["Ti"], 0.0]))
    assert margins(*series(C, SCRIPT_MODEL))["pm_deg"] == pytest.approx(45.0, abs=0.01)
    assert margins(*series(C, motor_speed_tf()))["pm_deg"] == pytest.approx(45.0, abs=0.5)


def test_pi_removes_static_error_after_load_step():
    pi = pi_design_report_method(*SCRIPT_MODEL)
    t, y = simulate_motor(0.3, 1e-5, 100.0, cr_step=100.0, t_load=0.1, kp=pi["Kp"], ti=pi["Ti"])
    assert y[-1] == pytest.approx(100.0, abs=0.05)
