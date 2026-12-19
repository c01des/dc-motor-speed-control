"""Compute every number used in the README and draw the figures.

    python scripts/make_results.py

Writes results/results.json, results/summary.md and docs/images/*.png.
Uses only the models in src/dc_motor; the MATLAB reference values in
results/matlab_reference/ are read and shown next to them.
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from dc_motor.analysis import (feedback_unity, margins, series,  # noqa: E402
                               simulate_tf_step, step_metrics)
from dc_motor.model import (TP1_REPORT_MODEL, TP2_PLANT, motor_second_order_terms,  # noqa: E402
                            motor_speed_tf, second_order_tf)
from dc_motor.tp1 import (identify_second_order, p_gain_for_accuracy,  # noqa: E402
                          pi_design_report_method, simulate_motor)
from dc_motor.tp2 import (BUTTERWORTH_REPORT, alias_frequency,  # noqa: E402
                          critical_sampling_period, discrete_closed_loop_poles,
                          p_gain_for_damping, simulate_loop)

RESULTS = ROOT / "results"
IMAGES = ROOT / "docs" / "images"
REF = RESULTS / "matlab_reference"

BLUE, ORANGE, AQUA, MAGENTA = "#257de0", "#f47230", "#00b894", "#ee7fac"
TEXT, MUTED, GRID = "#191919", "#666666", "#e6e6e6"

# Model used in the original script for Bode plots (last values in tp1_motor_params.m)
SCRIPT_MODEL = {"k": 0.657, "wn": 329.73, "zeta": 0.303}
K_TP2 = 2.24  # proportional gain used in the TP2 report and in OudieTp2.slx
TE_NOISE = 0.025  # Zero-Order Hold sample time saved in OudieTp2.slx


def rnd(x, n=4):
    return float(f"{x:.{n}g}")


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelcolor=TEXT, labelsize=9)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def read_summary():
    out = {}
    for line in (REF / "summary.txt").read_text().splitlines()[1:]:
        key, val = line.split()
        out[key] = float(val)
    ol = np.loadtxt(REF / "tp1_open_loop.csv", delimiter=",", skiprows=1)
    pl = np.loadtxt(REF / "tp1_p_loop_kp49.csv", delimiter=",", skiprows=1)
    out["tp1_final_open_loop"] = float(f"{ol[-1, 1]:.4g}")
    out["tp1_p_before_load"] = float(np.interp(0.0999, pl[:, 0], pl[:, 1]))
    out["tp1_p_after_load"] = float(pl[-1, 1])
    return out


def tp1():
    r = {}
    k, wn, zeta = motor_second_order_terms()
    r["physical_model"] = {"k": rnd(k), "wn": rnd(wn), "zeta": rnd(zeta)}

    t, y = simulate_motor(0.1, 1e-5, 100.0)
    ident = identify_second_order(t, y, 100.0)
    r["identified_from_step"] = {key: rnd(v) for key, v in ident.items()}
    r["report_model"] = TP1_REPORT_MODEL

    t2, y2 = simulate_motor(0.2, 1e-5, 100.0, cr_step=100.0, t_load=0.1)
    r["open_loop_load"] = {"speed_before": rnd(y2[t2 < 0.1][-1]), "speed_after": rnd(y2[-1])}

    H = second_order_tf(**SCRIPT_MODEL)
    num, den = motor_speed_tf()
    p_ctrl = {}
    for name, kp in (("kp_49_used_in_files", 49.0),
                     ("kp_for_2pct_formula", p_gain_for_accuracy(SCRIPT_MODEL["k"]))):
        m_model = margins(kp * H[0], H[1])
        m_phys = margins(kp * num, den)
        tt, yy = simulate_motor(0.2, 1e-5, 100.0, cr_step=100.0, t_load=0.1, kp=kp)
        p_ctrl[name] = {
            "Kp": rnd(kp),
            "static_error_pct": rnd(100 / (1 + SCRIPT_MODEL["k"] * kp)),
            "pm_deg_model": rnd(m_model["pm_deg"], 3), "wc_model": rnd(m_model["wc"]),
            "pm_deg_physical": rnd(m_phys["pm_deg"], 3), "wc_physical": rnd(m_phys["wc"]),
            "peak": rnd(yy.max()), "speed_before_load": rnd(yy[tt < 0.1][-1]),
            "speed_after_load": rnd(yy[-1]),
        }
    r["p_control"] = p_ctrl

    pi = pi_design_report_method(*H)
    C = (np.array([pi["Kp"] * pi["Ti"], pi["Kp"]]), np.array([pi["Ti"], 0.0]))
    m_model = margins(*series(C, H))
    m_phys = margins(*series(C, (num, den)))
    tt, yy = simulate_motor(0.2, 1e-5, 100.0, cr_step=100.0, t_load=0.1, kp=pi["Kp"], ti=pi["Ti"])
    step = step_metrics(tt[tt < 0.1], yy[tt < 0.1])
    r["pi_control_added"] = {
        **{key: rnd(v) for key, v in pi.items()},
        "pm_deg_model": rnd(m_model["pm_deg"], 3), "pm_deg_physical": rnd(m_phys["pm_deg"], 3),
        "gm_db_physical": rnd(m_phys["gm_db"], 3),
        "overshoot_pct": rnd(100 * step["overshoot"]), "settling_5pct_s": rnd(step["t_settle"]),
        "min_speed_after_load": rnd(yy[tt > 0.1].min()), "speed_end": rnd(yy[-1]),
    }
    return r, (t, y, H), (tt, yy)


def tp2():
    r = {}
    r["K_formula_2zeta_1.4"] = rnd(p_gain_for_damping(1.4))
    r["K_formula_zeta_0.7071"] = rnd(p_gain_for_damping(2 / np.sqrt(2)))
    G = TP2_PLANT
    m = margins(K_TP2 * G[0], G[1])
    t, y = simulate_tf_step(*feedback_unity(K_TP2 * G[0], G[1]), 6.0, 1e-4)
    s = step_metrics(t, y)
    r["analog_p"] = {"K": K_TP2, "final": rnd(s["final"]), "overshoot_pct": rnd(100 * s["overshoot"]),
                     "settling_5pct_s": rnd(s["t_settle"]), "static_error_pct": rnd(100 * (1 - s["final"])),
                     "pm_deg": rnd(m["pm_deg"], 3), "wc_rad_s": rnd(m["wc"])}
    sweep = {}
    for te in (0.01, 0.025, 0.05, 0.1, 0.25, 0.5, 1.0):
        pm = float(np.max(np.abs(discrete_closed_loop_poles(K_TP2, te))))
        entry = {"max_pole_mag": rnd(pm)}
        if pm < 1:
            tt, yy = simulate_loop(K_TP2, 8.0, te=te, dt=1e-3)
            sm = step_metrics(tt, yy)
            entry.update(peak=rnd(sm["peak"]), settling_5pct_s=rnd(sm["t_settle"]))
        sweep[f"{te:g}"] = entry
    r["digital_te_sweep"] = sweep
    r["stability_limit_te_s"] = rnd(critical_sampling_period(K_TP2))

    fs = 1 / TE_NOISE
    noise = {}
    for hz in (122, 150):
        row = {"alias_hz": rnd(alias_frequency(hz, fs))}
        for label, te, filt in (("analog", None, None), ("digital", TE_NOISE, None),
                                ("digital_butterworth", TE_NOISE, BUTTERWORTH_REPORT)):
            tt, yy = simulate_loop(K_TP2, 10.0, te=te, noise_hz=hz, filt=filt)
            tail = yy[tt > 5]
            row[f"{label}_ripple_pp"] = rnd(tail.max() - tail.min(), 3)
        noise[str(hz)] = row
    r["noise"] = {"Te_s": TE_NOISE, "amplitude": 1.0, "by_frequency_hz": noise}
    r["butterworth_cutoff_hz"] = rnd(np.sqrt(BUTTERWORTH_REPORT[1][2]) / (2 * np.pi))

    tt, yy = simulate_loop(K_TP2, 4.0, te=TE_NOISE, noise_hz=150, filt=BUTTERWORTH_REPORT, offset=0.2)
    r["offset_0.2V"] = {"mean_output_3_to_4s": rnd(yy[tt >= 3].mean()),
                        "shift_vs_no_offset": rnd(yy[tt >= 3].mean() - s["final"], 3)}
    return r


def fig_tp1_open_loop(t, y, H):
    ref = np.loadtxt(REF / "tp1_open_loop.csv", delimiter=",", skiprows=1)
    tm, ym = simulate_tf_step(*H, 0.1, 1e-5, 100.0)
    fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=150)
    style(ax)
    ax.plot(t * 1e3, y, color=BLUE, lw=2, label="Physical model (R, L, J, K, Kf), Python")
    ax.plot(tm * 1e3, ym, color=ORANGE, lw=2, ls="--", label="Identified 2nd order model, Python")
    ax.plot(ref[::25, 0] * 1e3, ref[::25, 1], "o", ms=4, mfc="white", mec=TEXT, mew=1,
            label="Original Tp1.slx in Simulink")
    ax.set_xlabel("Time [ms]", color=TEXT)
    ax.set_ylabel("Speed [rad/s]", color=TEXT)
    ax.set_title("TP1: motor speed for a 100 V step, no load", color=TEXT, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8.5, loc="lower right")
    fig.tight_layout()
    fig.savefig(IMAGES / "tp1_open_loop.png")
    plt.close(fig)


def fig_tp1_control(p_res, pi_curve):
    ref = np.loadtxt(REF / "tp1_p_loop_kp49.csv", delimiter=",", skiprows=1)
    t_pi, y_pi = pi_curve
    t_p, y_p = simulate_motor(0.2, 1e-5, 100.0, cr_step=100.0, t_load=0.1, kp=49.0)
    fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=150)
    style(ax)
    ax.axhline(100, color=MUTED, lw=1, ls=":")
    ax.axvline(100, color=MUTED, lw=1, ls=":")
    ax.text(102, 140, "load torque step\n100 N m", color=MUTED, fontsize=8)
    ax.plot(t_p * 1e3, y_p, color=BLUE, lw=1.6, label="P, Kp = 49, Python")
    keep = ref[:, 0] <= 0.2
    ax.plot(ref[keep, 0][::20] * 1e3, ref[keep, 1][::20], "o", ms=2.5, mfc="white", mec=TEXT, mew=0.8,
            label="P, Kp = 49, original tppart2.slx")
    ax.plot(t_pi * 1e3, y_pi, color=ORANGE, lw=2, label="PI, 45 deg margin (completed in this repo)")
    ax.set_xlabel("Time [ms]", color=TEXT)
    ax.set_ylabel("Speed [rad/s]", color=TEXT)
    ax.set_title("TP1: speed loop, set point 100 rad/s", color=TEXT, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8.5, loc="lower right", bbox_to_anchor=(1.0, 0.02))
    ax.set_ylim(-60, 190)
    fig.tight_layout()
    fig.savefig(IMAGES / "tp1_speed_control.png")
    plt.close(fig)


def fig_tp2_sampling(limit):
    G = TP2_PLANT
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.5, 3.6), dpi=150, gridspec_kw={"width_ratios": [1.5, 1]})
    style(a1)
    style(a2)
    t, y = simulate_tf_step(*feedback_unity(K_TP2 * G[0], G[1]), 5.0, 1e-3)
    a1.plot(t, y, color=MUTED, lw=1.6, ls="--", label="analog")
    for te, col in ((0.025, BLUE), (0.25, ORANGE), (0.5, AQUA)):
        tt, yy = simulate_loop(K_TP2, 5.0, te=te, dt=1e-3)
        a1.plot(tt, yy, color=col, lw=1.8, label=f"Te = {te * 1e3:g} ms")
    a1.set_xlabel("Time [s]", color=TEXT)
    a1.set_ylabel("Output y", color=TEXT)
    a1.set_title("Step response, K = 2.24", color=TEXT, fontsize=11, loc="left")
    a1.legend(frameon=False, fontsize=8.5)
    te = np.linspace(0.005, 0.8, 400)
    mags = [np.max(np.abs(discrete_closed_loop_poles(K_TP2, x))) for x in te]
    a2.plot(te * 1e3, mags, color=BLUE, lw=2)
    a2.axhline(1.0, color=MUTED, lw=1, ls=":")
    a2.axvline(limit * 1e3, color=MUTED, lw=1, ls=":")
    a2.text(limit * 1e3 - 10, 1.6, f"limit\n{limit * 1e3:.0f} ms", color=TEXT, fontsize=8.5, ha="right")
    a2.set_xlabel("Sampling period Te [ms]", color=TEXT)
    a2.set_ylabel("Largest closed-loop |z|", color=TEXT)
    a2.set_title("Stability vs Te", color=TEXT, fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(IMAGES / "tp2_sampling.png")
    plt.close(fig)


def fig_tp2_noise():
    fig, axes = plt.subplots(1, 2, figsize=(9.5, 3.6), dpi=150, sharey=True)
    for ax, hz in zip(axes, (122, 150)):
        style(ax)
        for label, te, filt, col, lw in (("digital, no filter", TE_NOISE, None, BLUE, 1.2),
                                         ("digital + Butterworth", TE_NOISE, BUTTERWORTH_REPORT, ORANGE, 1.8),
                                         ("analog", None, None, MUTED, 1.4)):
            tt, yy = simulate_loop(K_TP2, 4.0, te=te, noise_hz=hz, filt=filt)
            ax.plot(tt, yy, color=col, lw=lw, label=label)
        alias = alias_frequency(hz, 1 / TE_NOISE)
        ax.set_title(f"{hz} Hz noise, seen as {alias:g} Hz after sampling", color=TEXT, fontsize=10.5, loc="left")
        ax.set_xlabel("Time [s]", color=TEXT)
    axes[0].set_ylabel("Output y", color=TEXT)
    axes[0].legend(frameon=False, fontsize=8.5, loc="lower right")
    fig.tight_layout()
    fig.savefig(IMAGES / "tp2_noise_aliasing.png")
    plt.close(fig)


def summary_md(res, ref):
    t1, t2 = res["tp1"], res["tp2"]
    p49 = t1["p_control"]["kp_49_used_in_files"]
    p2 = t1["p_control"]["kp_for_2pct_formula"]
    pi = t1["pi_control_added"]
    a = t2["analog_p"]
    rows = [
        ("TP1", "Static gain k", "0.657", t1["identified_from_step"]["k"], "-"),
        ("TP1", "Final speed for U = 100 V [rad/s]", "65.72", t1["identified_from_step"]["b"], ref["tp1_final_open_loop"]),
        ("TP1", "First overshoot a [rad/s]", "24.41", t1["identified_from_step"]["a"], "-"),
        ("TP1", "Oscillation period Tosc [s]", "0.02001", t1["identified_from_step"]["Tosc"], "-"),
        ("TP1", "Damping zeta", "0.305", t1["identified_from_step"]["zeta"], "-"),
        ("TP1", "Natural frequency wn [rad/s]", "329.75", t1["identified_from_step"]["wn"], "-"),
        ("TP1", "Speed with 100 N m load, open loop [rad/s]", "below 60 (plot)", t1["open_loop_load"]["speed_after"], "-"),
        ("TP1", "P: phase margin, Kp = 49 [deg]", "6.21", p49["pm_deg_model"], "-"),
        ("TP1", "P: crossover, Kp = 49 [rad/s]", "1.89e3", p49["wc_model"], "-"),
        ("TP1", "P: static error, Kp = 49 [%]", "2 (target)", p49["static_error_pct"], "-"),
        ("TP1", "P, Kp = 49: speed before / after load [rad/s]", "plot only", f"{p49['speed_before_load']} / {p49['speed_after_load']}", f"{ref['tp1_p_before_load']:.4g} / {ref['tp1_p_after_load']:.4g}"),
        ("TP1", "P: Kp for 2 % error (49 / k)", "49 / K", p2["Kp"], "-"),
        ("TP1", "PI (added): Kp / Ti [s]", "not given", f"{pi['Kp']} / {pi['Ti']}", "-"),
        ("TP1", "PI (added): phase margin [deg]", "45 (target)", pi["pm_deg_physical"], "-"),
        ("TP2", "K for zeta = 0.707", "2.24", t2["K_formula_2zeta_1.4"], "-"),
        ("TP2", "Analog P: final value", "0.8375", a["final"], ref["tp2_final"]),
        ("TP2", "Analog P: overshoot [%]", "4.54", a["overshoot_pct"], ref["tp2_overshoot_pct"]),
        ("TP2", "Analog P: 5 % settling time [s]", "about 0.4", a["settling_5pct_s"], ref["tp2_settling_5pct_s"]),
        ("TP2", "Analog P: static error [%]", "16.3", a["static_error_pct"], "-"),
        ("TP2", "Analog P: crossover (report: bandwidth) [rad/s]", "4.58", a["wc_rad_s"], ref["tp2_wc_rad_s"]),
        ("TP2", "Analog P: phase margin [deg]", "77.7", a["pm_deg"], ref["tp2_pm_deg"]),
        ("TP2", "Digital P: largest pole magnitude, Te = 250 ms", "unstable (text)", t2["digital_te_sweep"]["0.25"]["max_pole_mag"], ref["tp2_max_pole_mag_Te_0.25"]),
        ("TP2", "Digital P: largest pole magnitude, Te = 500 ms", "-", t2["digital_te_sweep"]["0.5"]["max_pole_mag"], ref["tp2_max_pole_mag_Te_0.5"]),
        ("TP2", "Digital P: stability limit Te [s]", "-", t2["stability_limit_te_s"], "-"),
        ("TP2", "Offset 0.2 V case: mean output", "shifted (text)", t2["offset_0.2V"]["mean_output_3_to_4s"], ref["tp2_offset_case_mean_output"]),
    ]
    lines = ["# Results summary", "",
             "Generated by `python scripts/make_results.py`. Report values are copied from the",
             "original TP reports. MATLAB values come from `matlab/export_reference.m`, which runs the",
             "original Simulink models (`results/matlab_reference/`).", "",
             "| TP | Quantity | Report | This repo (Python) | MATLAB / Simulink |",
             "|---|---|---|---|---|"]
    lines += [f"| {a_} | {b} | {c} | {d} | {e} |" for a_, b, c, d, e in rows]
    lines += ["", "All values: `results/results.json`.", ""]
    (RESULTS / "summary.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    IMAGES.mkdir(parents=True, exist_ok=True)
    r1, open_loop, pi_curve = tp1()
    r2 = tp2()
    res = {"tp1": r1, "tp2": r2}
    (RESULTS / "results.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    ref = read_summary()
    summary_md(res, ref)
    fig_tp1_open_loop(*open_loop)
    fig_tp1_control(r1["p_control"], pi_curve)
    fig_tp2_sampling(r2["stability_limit_te_s"])
    fig_tp2_noise()
    print((RESULTS / "summary.md").read_text(encoding="utf-8"))
    print("saved results/results.json, results/summary.md and 4 figures in docs/images/")


if __name__ == "__main__":
    main()
