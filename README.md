# DC Motor Speed Control and Digital Control

> Two control labs in MATLAB/Simulink: a DC motor model with P and PI speed control, and the effects of sampling, noise and filtering on a digital control loop. The original Simulink models are rebuilt in Python and checked against MATLAB.

![MATLAB/Simulink](https://img.shields.io/badge/original-MATLAB%20%2F%20Simulink-orange)
![Python](https://img.shields.io/badge/rebuild-Python%20%7C%20NumPy%20%7C%20SciPy-blue)
![Tests](https://img.shields.io/badge/tests-21%20passing-brightgreen)
![License](https://img.shields.io/badge/license-MIT-green)
![Status](https://img.shields.io/badge/status-academic%20labs%202024%2F2025-lightgrey)

**Project status.** Two lab assignments (TP) at ENSAM Rabat, 2024/2025, in the Electrical Energy and Digital Industries engineering program, done as a team of two (Raja Elhassan and Safae El Barge). TP1: "Control of a continuous system" (DC motor). TP2: "Digital control of a continuous system". The Simulink models and MATLAB scripts in `matlab/` are the **original lab files**. The only edit: the author name field inside the `.slx` file metadata was cleared. The Python package, the tests, the MATLAB export script, the figures and this README were added later, for this repository.

---

## 2. Overview

### Short Explanation

A DC motor turns a voltage into speed. Its speed changes when the load changes, so it needs a controller. TP1 builds a motor model, finds a simpler model from its step response, and designs a speed controller. TP2 moves a controller to a computer: the controller now only sees the output every Te seconds. TP2 shows what this does to stability and to noise.

![TP1 motor model in Simulink (original file Tp1.slx)](docs/images/simulink_tp1_motor.png)

| | |
|---|---|
| **Problem** | Keep a motor at a set speed under load, and understand what changes when the controller becomes digital. |
| **Solution** | TP1: a physical motor model, a second order model identified from its step response, a P controller and a PI controller. TP2: a P controller with a zero-order hold, a sampling period sweep, noise at 122 Hz and 150 Hz, a 2nd order Butterworth filter and an input offset. |
| **Validation** | The Python rebuild reproduces the numbers of the reports. It also matches data exported from the original Simulink models (21 automated tests). |

### Key results

| Result | Value | Source |
|---|---|---|
| Identified motor model | k = 0.657, wn = 329.75 rad/s, zeta = 0.305 (report). Python, same method: 0.6573, 331.9 rad/s, 0.302 | TP1 report, [summary](results/summary.md) |
| P speed control, Kp = 49 | Phase margin 6.21 deg at 1.89e3 rad/s, the same in the report and in Python | TP1 report, [summary](results/summary.md) |
| PI speed control (completed here) | Kp = 0.652, Ti = 3.03 ms, phase margin 45.1 deg on the physical model, no static error after a 100 N m load step | [results.json](results/results.json) |
| Analog P control of the TP2 plant, K = 2.24 | Final value 0.8375, overshoot 4.55 %, phase margin 77.7 deg (report: 0.8375, 4.54 %, 77.7 deg) | TP2 report, [summary](results/summary.md) |
| Sampling period limit | The sampled loop with K = 2.24 is stable up to Te = 0.562 s | [summary](results/summary.md) |
| Noise and sampling | At Te = 25 ms, 122 Hz noise shows up as a 2 Hz oscillation (aliasing). The 20 Hz Butterworth filter removes most of it | [summary](results/summary.md) |
| Python vs original Simulink | Same open-loop motor response within 0.05 rad/s; same TP2 margins and pole magnitudes | `python -m pytest` |

---

## 3. Table of contents

1. [DC Motor Speed Control and Digital Control](#dc-motor-speed-control-and-digital-control)
2. [Overview](#2-overview)
3. [Table of contents](#3-table-of-contents)
4. [Key concepts](#4-key-concepts)
5. [Architecture](#5-architecture)
6. [How it works](#6-how-it-works)
7. [Project structure](#7-project-structure)
8. [How to run](#8-how-to-run)
9. [Results](#9-results)
10. [Configuration reference](#10-configuration-reference)
11. [Design decisions and limitations](#11-design-decisions-and-limitations)
12. [Possible extensions and FAQ](#12-possible-extensions-and-faq)
13. [Author and license](#13-author-and-license)

---

## 4. Key concepts

### Short Explanation

Control design starts from a model. A step response gives a simple model in a few numbers. The phase margin tells how close a loop is to oscillating. A digital controller adds a delay and can fold high-frequency noise down to low frequencies.

| Concept | Meaning in this project |
|---|---|
| DC motor model | Electrical part: `L di/dt = U - R i - K w`. Mechanical part: `J dw/dt = K i - Kf w - Cr`. U is the voltage, w the speed, Cr the load torque. |
| Second order model | `H(s) = k wn^2 / (s^2 + 2 zeta wn s + wn^2)`. k is the static gain, wn the natural frequency, zeta the damping. |
| Identification | Read the final value, the first overshoot and the oscillation period on the step response. Compute zeta from the overshoot, then wn. |
| Phase margin | Extra phase lag the loop can take before it becomes unstable. Small margin: strong oscillations. |
| P and PI control | P: `U = Kp e`. It always leaves a static error. PI: `U = Kp (e + (1/Ti) integral of e)`. The integral removes the static error. |
| Zero-order hold (ZOH) | The digital controller computes a new value every Te and holds it until the next sample. |
| Aliasing | A sine sampled too slowly looks like a slower sine. At 40 Hz sampling, 122 Hz looks like 2 Hz. |
| Butterworth filter | A low-pass filter with a flat pass band. Here: 2nd order, cut-off 20 Hz, placed before the sampler. |

---

## 5. Architecture

### Short Explanation

The original work is in Simulink. This repository keeps those files and adds a Python copy of each model. A MATLAB script runs the original models once and saves their outputs. The Python tests compare against those saved outputs, so MATLAB is not needed to run them.

### Visual Diagram: motor model (Tp1.slx)

```mermaid
flowchart LR
    U["U voltage"] --> S1(("+ / -"))
    S1 --> E["1 / (L s + R)<br/>electrical"]
    E -->|"current i"| K1["K"]
    K1 -->|"torque Cm"| S2(("+ / -"))
    Cr["Cr load torque"] --> S2
    S2 --> M["1 / (J s + Kf)<br/>mechanical"]
    M --> W["w speed"]
    M --> K2["K"]
    K2 -->|"back EMF"| S1
```

### Visual Diagram: repository pipeline

```mermaid
flowchart LR
    subgraph Original["Original lab files"]
        SLX["matlab/models/*.slx"]
        M["matlab/tp1_motor_params.m"]
    end
    subgraph Added["Added for this repository"]
        EXP["matlab/export_reference.m"]
        REF["results/matlab_reference/"]
        PY["src/dc_motor/"]
        T["tests/"]
        MK["scripts/make_results.py"]
        OUT["results/summary.md<br/>docs/images/*.png"]
    end
    M --> EXP
    SLX --> EXP
    EXP --> REF
    REF --> T
    PY --> T
    PY --> MK
    REF --> MK
    MK --> OUT
```

| Part | Role |
|---|---|
| `src/dc_motor/model.py` | Motor parameters and transfer functions |
| `src/dc_motor/tp1.py` | Identification, P gain, PI design, motor simulation |
| `src/dc_motor/tp2.py` | ZOH discretization, sampled loop simulation, aliasing, stability limit |
| `src/dc_motor/analysis.py` | Phase margin, step metrics, exact state-space simulation |
| `matlab/export_reference.m` | Runs the original models and writes reference data |

---

## 6. How it works

### Short Explanation

TP1 goes from a physical model to a speed controller in four steps. TP2 takes a fixed plant and a P controller and changes only the digital parts: sampling period, noise, filter, offset.

### TP1 steps

1. **Model.** Build the motor from its equations (figure above). Parameters: R = 0.2 ohm, L = 1 mH, J = 0.021 kg m^2, K = 1.52, Kf = 0.01.
2. **Identify.** Apply U = 100 V with no load. The speed rises to 65.72 rad/s with an overshoot of 24.41 rad/s and an oscillation period of 20 ms (report values). These give k = 0.657, zeta = 0.305, wn = 329.75 rad/s.
3. **Load test.** Add Cr = 100 N m. The speed falls and stays low (57.08 rad/s in the Python model). A loop is needed.
4. **P control.** For 2 % static error, `1 / (1 + k Kp) = 0.02`, so `Kp = 49 / k`. The original files use Kp = 49. The Bode plot gives a phase margin of only 6.21 deg: the speed oscillates strongly.
5. **PI control.** The report sets the PI phase lag to 45 deg at the crossover frequency wc, so `wc Ti = 1`. This repository completes the design (see [Limitations](#11-design-decisions-and-limitations)): wc is where the plant phase is -90 deg, which is wn. Then Kp gives a loop gain of 1 at wc.

### TP2 loop with noise and filter

```mermaid
flowchart LR
    R["set point 1"] --> S(("+ / -"))
    S --> K["K = 2.24"]
    K --> Z["ZOH, period Te"]
    Z --> O(("+"))
    OFF["offset 0.2 V<br/>(last test)"] --> O
    O --> G["G(s) = 2.3 / ((1 + s)(1 + 0.1 s))"]
    G --> Y["output y"]
    G --> N(("+"))
    NS["noise sine<br/>122 or 150 Hz"] --> N
    N --> F["Butterworth 20 Hz<br/>(filter test)"]
    F --> S
```

![TP2 model with noise and Butterworth filter (original report figure)](docs/images/simulink_tp2_filter_loop.png)

1. **Analog P.** Choose K for zeta = 0.707 in closed loop: K = 2.24.
2. **Sampling sweep.** Insert a ZOH and try Te = 10, 25, 50, 100, 250 and 500 ms.
3. **Noise.** Add a sine of amplitude 1 at 122 Hz or 150 Hz to the measured output, with Te = 25 ms.
4. **Filter.** Add the Butterworth filter `1.579e4 / (s^2 + 177.7 s + 1.579e4)` in the feedback path.
5. **Offset.** Add 0.2 V at the plant input and look at the output shift.

---

## 7. Project structure

### Short Explanation

Original lab files are in `matlab/`. Everything else was added for this repository.

```text
dc-motor-speed-control/
├── matlab/
│   ├── models/
│   │   ├── Tp1.slx              original: motor model and identified model
│   │   ├── tppart2.slx          original: P speed loop with load step
│   │   └── OudieTp2.slx         original: TP2 model, last saved state
│   ├── tp1_motor_params.m       original: parameters and Bode plots (was untitled.m)
│   ├── tp2_plant.m              original: TP2 transfer function (was "Tp 2 oudie.m")
│   └── export_reference.m       added: runs the original models, saves reference data
├── src/dc_motor/
│   ├── model.py                 parameters and transfer functions
│   ├── analysis.py              margins, step metrics, simulation
│   ├── tp1.py                   identification, P and PI design
│   └── tp2.py                   sampled loop, aliasing, stability limit
├── scripts/make_results.py      computes all README numbers and figures
├── tests/                       21 pytest tests
├── results/
│   ├── summary.md               report vs Python vs MATLAB
│   ├── results.json             all computed values
│   └── matlab_reference/        data exported from the original models
├── docs/images/                 figures
├── REVIEW.md                    source mapping, findings, assumptions
├── requirements.txt
└── LICENSE
```

---

## 8. How to run

### Short Explanation

You need Python 3.11 or newer. MATLAB is optional: the reference data from the original models is already in the repository.

### Install and test

```bash
git clone https://github.com/c01des/dc-motor-speed-control.git
cd dc-motor-speed-control
python -m venv .venv
# Windows: .venv\Scripts\activate    Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python -m pytest
```

Expected output: `21 passed`.

### Recompute the results and figures

```bash
python scripts/make_results.py
```

This writes `results/results.json`, `results/summary.md` and the four plots in `docs/images/`. It takes about 15 seconds.

### Optional: regenerate the MATLAB reference data

Needs MATLAB with Simulink and the Control System Toolbox (tested with R2023a).

```bash
cd matlab
matlab -batch "export_reference"
```

The script loads the original models, switches on signal logging in memory only, and never saves the model files.

---

## 9. Results

### Short Explanation

The Python models give the same values as the reports and as the original Simulink models. The full comparison table is in [results/summary.md](results/summary.md).

### TP1: motor model and identification

![Motor speed for a 100 V step: physical model, identified model and the original Simulink model](docs/images/tp1_open_loop.png)

| Quantity | Report | Python |
|---|---|---|
| Final speed for U = 100 V | 65.72 rad/s | 65.73 rad/s |
| First overshoot | 24.41 rad/s | 24.29 rad/s |
| Oscillation period | 20.01 ms | 19.86 ms |
| Damping zeta | 0.305 | 0.302 |
| Natural frequency wn | 329.75 rad/s | 331.9 rad/s |

The small gaps come from reading values on a scope plot. The exact values from the motor equations are k = 0.6573, wn = 331.8 rad/s and zeta = 0.302.

### TP1: speed control

![Speed loop with P (Kp = 49) and PI control, load step at 100 ms](docs/images/tp1_speed_control.png)

| Controller | Phase margin | Static error | Speed after 100 N m load | Source |
|---|---|---|---|---|
| P, Kp = 49 | 6.21 deg at 1894 rad/s | 3.0 % | 96.73 rad/s | Report Bode plot, Python, Simulink |
| P, Kp = 74.6 (49 / k) | 5.0 deg | 2.0 % | 97.83 rad/s | Python |
| PI, Kp = 0.652, Ti = 3.03 ms | 45.1 deg | 0 | back to 100 rad/s | Python (completed design) |

With Kp = 49 the speed peaks at 179 rad/s. The PI loop overshoots by 7.6 % and settles within 5 % in 37 ms. It drops to 87.3 rad/s when the load arrives, then returns to 100 rad/s.

### TP2: sampling period

![Step responses for several sampling periods and largest closed-loop pole magnitude vs Te](docs/images/tp2_sampling.png)

| Te | Largest pole magnitude | Peak of the step response |
|---|---|---|
| 10 ms | 0.948 | 0.881 |
| 25 ms | 0.879 | 0.891 |
| 100 ms | 0.678 | 0.961 |
| 250 ms | 0.608 | 1.140 |
| 500 ms | 0.578 | 1.761 |
| 1 s | 2.597 | unstable |

A longer Te gives more overshoot and slower settling. The loop stays stable up to Te = 0.562 s. The peaks for 250 ms and 500 ms match the report's scope plots (about 1.14 and 1.76).

### TP2: noise, aliasing and filtering

![Digital loop with 122 Hz and 150 Hz noise, with and without the Butterworth filter](docs/images/tp2_noise_aliasing.png)

| Noise | Seen after sampling at 40 Hz | Ripple, analog | Ripple, digital | Ripple, digital + filter |
|---|---|---|---|---|
| 122 Hz | 2 Hz | 0.0002 | 0.631 | 0.0175 |
| 150 Hz | 10 Hz | 0.0001 | 0.0241 | 0.0004 |

Ripple is peak to peak on the output, for a noise sine of amplitude 1. The analog plant filters both noises on its own. The digital loop does not, because the sampler moves the noise down to 2 Hz or 10 Hz, where the plant passes it. A filter before the sampler fixes this.

### TP2: offset

A constant 0.2 V at the plant input moves the output from 0.8375 to 0.9122. The original Simulink model gives 0.9122 too. A P controller cannot remove this error; an integral term would.

---

## 10. Configuration reference

### Short Explanation

All parameters come from the original MATLAB scripts, Simulink models and reports. They are set in `src/dc_motor/model.py`, `src/dc_motor/tp2.py` and at the top of `scripts/make_results.py`.

| Parameter | Value | Source |
|---|---|---|
| R | 0.2 ohm | `matlab/tp1_motor_params.m` |
| L | 1e-3 H | `matlab/tp1_motor_params.m` |
| J | 0.021 kg m^2 | `matlab/tp1_motor_params.m` |
| K | 1.52 N m/A | `matlab/tp1_motor_params.m` |
| Kf | 0.01 N m s/rad | `matlab/tp1_motor_params.m` |
| Identified model used for Bode plots | k = 0.657, wn = 329.73, zeta = 0.303 | `matlab/tp1_motor_params.m` |
| TP1 step and load | U = 100 V, Cr = 100 N m at 0.1 s | `Tp1.slx`, `tppart2.slx` |
| TP2 plant | 2.3 / (0.1 s^2 + 1.1 s + 1) | `matlab/tp2_plant.m` |
| TP2 gain K | 2.24 | TP2 report, `OudieTp2.slx` |
| TP2 sampling period in the noise tests | 25 ms | `OudieTp2.slx` |
| Noise amplitude | 1 | `OudieTp2.slx` (Simulink default) |
| Butterworth filter | 1.579e4 / (s^2 + 177.7 s + 1.579e4) | TP2 report |
| Simulation step | 1e-5 s (TP1), 1e-4 s (TP2) | This repository |

---

## 11. Design decisions and limitations

### Short Explanation

The rebuild copies the structure of the Simulink models and uses exact discretization, so the comparison with Simulink is direct. Some parts of the original work were unfinished or did not match each other. They are listed here and in [REVIEW.md](REVIEW.md).

### Design decisions

- **Python next to Simulink, not instead of it.** The `.slx` files stay as they are. Python makes the results reproducible without a MATLAB license.
- **Exact zero-order-hold simulation.** Each linear block is discretized with a matrix exponential. The result does not depend on a solver tolerance.
- **Reference data in the repository.** `results/matlab_reference/` holds the outputs of the original models, so the tests run anywhere.
- **No new controllers beyond the lab.** The only addition is the completion of the PI design that the TP1 report starts.

### Limitations

- **The PI design is not in the original files.** The TP1 report gives the method (`wc Ti = 1`, `Ki = Kp wc`) but no final values. The original script multiplies Kp = 49 by `Ki = Kp wn` instead of building a PI. The PI values here are my completion of that method.
- **Kp = 49 vs Kp = 49 / k.** The report derives `Kp = 49 / K` for 2 % error, but the script and the plotted response use Kp = 49, which gives 3.0 % error.
- **Te = 250 ms.** The TP2 report text says the loop becomes unstable at Te = 250 ms. Its own plots for 250 ms and 500 ms settle, and the pole analysis gives a limit of 0.562 s.
- **No current loop.** The TP1 objective mentions an inner current loop. The original files only contain the speed loop, so this repository does not add one.
- **No voltage limit.** With Kp = 49, a 100 rad/s step asks for 4900 V at t = 0. The original models have no saturation, and neither does the rebuild.
- **Noise amplitude.** The saved model uses amplitude 1. The 2 Hz oscillation in the report's 122 Hz plot is about half the size of the one computed here, so that plot may have used another amplitude.

---

## 12. Possible extensions and FAQ

### Short Explanation

The models are small and fast, so they are easy to extend. Natural next steps are the parts the lab did not finish.

```mermaid
flowchart LR
    A["Current loop inside<br/>the speed loop"] --> B["Voltage saturation<br/>and anti-windup"]
    B --> C["Digital PI with<br/>Tustin discretization"]
    C --> D["Run on a real motor<br/>with a microcontroller"]
```

- Add an inner current loop and compare it with the single speed loop.
- Add voltage saturation and anti-windup to the PI.
- Discretize the PI and repeat the TP2 sampling study on the motor.

### FAQ

**Do I need MATLAB?** No. MATLAB is only needed to regenerate `results/matlab_reference/`.

**Why is the identified wn (329.75) different from the exact one (331.8)?** The report read the period and overshoot on a scope plot. Small reading errors move wn by less than 1 %.

**Why does the digital loop oscillate at 2 Hz with 122 Hz noise?** 122 Hz is 3 x 40 Hz + 2 Hz. Sampled at 40 Hz, the noise looks like a 2 Hz sine, which the loop does not filter.

**Is the PI from the report?** The method is from the report. The values are computed in this repository, see [Limitations](#11-design-decisions-and-limitations).

---

## 13. Author and license

**Raja Elhassan** ([c01des](https://github.com/c01des))

Original lab work: Raja Elhassan and Safae El Barge. The Python rebuild, tests and documentation in this repository: Raja Elhassan.

Released under the [MIT License](LICENSE).
