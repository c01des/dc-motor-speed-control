# Review notes

This file lists where each part of the repository comes from, what was changed, what was found, and what is still open.

## 1. Sources

| Source | Location in your folders | Used for |
|---|---|---|
| TP1 report "Contrôle d'un système continu" (PDF, 8 pages, also .docx) | `Projects/TP/Ouadie/TP1-EL Barge&Raja.pdf`, `Tp Ouadia/TP1-Ouadia.docx` | Method, identified values (k, D, wn, z), Kp formula, Bode result (6.21 deg at 1.89e3 rad/s), PI method |
| TP2 report "Asservissement numérique d'un système continu" (.docx) | `Projects/TP/Ouadie/Tp 2 oudie.docx` | Plant G(p), K = 2.24 derivation, analog results (4.54 %, 0.8375, 16.3 %, 4.58 rad/s, 77.7 deg), Te sweep plots, noise tests, Butterworth coefficients, offset test |
| MATLAB scripts and Simulink models | `Projects/TP/Ouadie/Tp Ouadia/` | Copied unchanged into `matlab/` |

Both reports name Raja Elhassan and Safae El Barge as authors. The supervisor names are not copied into the repository.

## 2. Original files and their SHA-256

The `.m` files are byte-identical to the originals. Two files were renamed so the names are clear and have no spaces.

In the three `.slx` files, one field was edited: `metadata/coreProperties.xml` stored your Windows user name as `creator` and `lastModifiedBy`. Both fields are now empty. All other entries of each `.slx` archive are byte-identical to the original. MATLAB R2023a loads the edited models and `export_reference.m` gives exactly the same data as with the originals.

| Repository path | Original name | SHA-256 of the original | SHA-256 in this repository |
|---|---|---|---|
| `matlab/models/Tp1.slx` | `Tp1.slx` | `14ba366da1f7430194b5f6cff275435170a6fa178013f2c1bc3cba95c9d310f1` | `0c30eff1cd39633e64d8319e82e4856eaa81c3fc5f9d6a2e6307912f7f8ee973` |
| `matlab/models/tppart2.slx` | `tppart2.slx` | `6ee8bc506df0b43e44f68b3eeb90909b4bf6026e83c854af4aecc2364aee1d0e` | `9b253fc030d78275125dff3110b2ad4c7c25dc4d38b4d9a736a27ed40c6f48b7` |
| `matlab/models/OudieTp2.slx` | `OudieTp2.slx` | `f730432509117f676197a7c85fe1f4a851e08cb4f577186e121350bdbe62503b` | `8e9a9a00752098b965f6aae14f9394b556581b0655b4b5f467a802af3611417a` |
| `matlab/tp1_motor_params.m` | `untitled.m` | `3298f43406fd6b969a2da381c1020868c5d10ef1bbdca40035c2b45902a6c471` | same |
| `matlab/tp2_plant.m` | `Tp 2 oudie.m` | `9c2df5bc7f2adb6c519066c17b5e771772a12186f7295fa750315260a743829e` | same |

The two images from the reports are your own Simulink screenshots: `docs/images/simulink_tp1_motor.png` (from `Tp Ouadia/Mcc.jpg`, white border cropped) and `docs/images/simulink_tp2_filter_loop.png` (TP2 report, image 20).

### Not included

| File | Reason |
|---|---|
| `OudieTp2_1.slx`, `OudieTp2 - Copy.slx` | Earlier saves of `OudieTp2.slx` with fewer blocks |
| `untitled.asv`, `slprj/`, `*.slxc` | MATLAB autosave and build cache |
| Both reports (.docx, .pdf) | Contain supervisor names and school logos; the facts used are cited by section in the README |
| Scope screenshots (`qst*.jpg`, `Q2.jpg`, ...) | Replaced by figures generated from code |
| `Block-diagram-of-the-ECU-system.jpg`, `RJ.ap13` | Not part of these labs |
| Other students' reports in `TP/Ouadie/` | Not your work |

## 3. What was added

| Added | Purpose |
|---|---|
| `src/dc_motor/` | Python rebuild of the models in the `.slx` files and of the report calculations |
| `tests/` | 21 pytest tests: report values, internal consistency, comparison with Simulink data |
| `matlab/export_reference.m` | Runs the original models without changing them and saves reference data |
| `results/matlab_reference/` | Output of `export_reference.m` (MATLAB R2023a, run on this machine) |
| `scripts/make_results.py`, `results/results.json`, `results/summary.md`, 4 figures | Every number in the README |
| `README.md`, `REVIEW.md`, `requirements.txt`, `LICENSE`, `.gitignore`, `.gitattributes` | Repository files |

## 4. Findings (not fixed in the original files)

| # | Finding | Evidence | Effect in this repository |
|---|---|---|---|
| F1 | The TP1 report derives `Kp = 49 / K` for 2 % static error, but `untitled.m` and `tppart2.slx` use Kp = 49. With k = 0.657 this gives 3.0 % error. | `tp1_motor_params.m` line `Kp=49;`; the report's Bode plot (30 dB at low frequency) and the tppart2 run with Ki = 49 match Kp = 49 | README shows both gains |
| F2 | The PI part of `untitled.m` is not a PI: it sets `Ki = Kp*Wn` and plots `margin(Kp*Ki*H)`. `WC=45` mixes the 45 deg target with a frequency. The report stops before giving PI values. | `tp1_motor_params.m`, end of TP1 report | The PI design is completed in `tp1.py` with the report's method and marked as added |
| F3 | The gain block in `tppart2.slx` is named `Ki` but is used as a proportional gain. With the full `untitled.m`, Ki = 16157. | Simulink run | `export_reference.m` sets Ki = 49, which reproduces the report's Question 5 plot |
| F4 | The TP2 report says the sampled loop becomes unstable at Te = 250 ms. Its own plots for 250 ms and 500 ms settle at 0.837. The pole analysis gives a limit of 0.562 s. | Pole magnitudes from Python and from MATLAB `c2d` (`results/matlab_reference/summary.txt`) | README states the computed limit and notes the difference |
| F5 | The TP2 report uses 2 zeta = 1.4 instead of 1.414. The exact formula gives K = 2.196; the report's K = 2.24 was kept because all its results use it. | TP2 report derivation | None |
| F6 | `OudieTp2.slx` has an unfinished second loop: a block named `PI` that is `1/(s+1)` and a one-sample `Delay`. The report's offset test does not use them. | Simulink block list | Not rebuilt; the offset mean value still matches (0.9122) |
| F7 | The `.slx` files stored your Windows user name as creator in their metadata. | `metadata/coreProperties.xml` inside each `.slx` | Field cleared (your decision), see section 2 |

## 5. Assumptions

| # | Assumption | Why | Check |
|---|---|---|---|
| A1 | Noise amplitude 1 and Te = 25 ms in the TP2 noise tests | Values saved in `OudieTp2.slx` (amplitude is the Simulink default) | The 150 Hz result looks like the report's plot; the 122 Hz plot in the report has about half the computed ripple, so that run may have used another amplitude |
| A2 | Noise enters the feedback path only, as in the report's model figure | TP2 report figures 16 and 20 | - |
| A3 | PI design: wc where the identified model has -90 deg phase, Ti = 1 / wc | The report's PI method (`wc Ti = 1`, phase lag 45 deg) and `Ki = Kp*Wn` in the script, which points to wc = wn | Phase margin 45.0 deg on the identified model, 45.1 deg on the physical model |
| A4 | Second order model in TP1 plots: k = 0.657, wn = 329.73, zeta = 0.303 | Last values assigned in `tp1_motor_params.m`, used by `Tp1.slx` | Matches the Simulink output within 0.05 rad/s |
| A5 | MIT license, copyright line with your name only | Your decision | Done |

## 6. Tests

| Check | Result |
|---|---|
| `python -m pytest` (Python 3.14, Windows 10) | 21 passed |
| Same in a fresh clone and fresh virtual environment | 21 passed; `make_results.py` output identical to the committed files |
| `matlab -batch "export_reference"` (R2023a) | Runs on the original and on the edited `.slx` files with identical output; the run does not modify the files |
| Mermaid diagrams | 4 diagrams render with mermaid-cli 11 |

Not tested: Linux and macOS, other MATLAB versions. The clone URL works only after the repository is published.

## 7. Open questions

None.
