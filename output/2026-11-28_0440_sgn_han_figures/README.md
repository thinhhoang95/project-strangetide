# Batch 2026-11-28 04:40 — SGN-HAN 4D trajectory figures

Visual verification of the SGN-HAN (`VVTS TSH Q2 BIVIM` → `VVNB` STAR `BISO1A(BIV1A)` → ILS 11R IF `NB361`, Boeing 737-800 public-data prior) optimized 4D trajectory, regenerated through the Python `strangetide` nanobind binding and plotted with `strangetide.plot` (matplotlib, 150 dpi).

Command:

```powershell
$env:PYTHONPATH = "$PWD\build\windows-release\python"
$env:STRANGETIDE_AIRAC_DIR = "D:/project-strangetide/airac/airac"
$env:STRANGETIDE_FIGURES_DIR = "$PWD\output\2026-11-28_0440_sgn_han_figures"
.\.venv\Scripts\python.exe -m pytest python\tests\test_sgn_han_figures.py -v -s
```

- **Build:** Windows clang-cl Release (`windows-release`), Python 3.13.14, nanobind 3.1.0, numpy 2.5.5, matplotlib 3.11.2.
- **Scenario:** [data/scenarios/sgn_han_b738.json](../../data/scenarios/sgn_han_b738.json), optimized with `bounds.sequences = [0, 1]` matching `tests/test_sgn_han.cpp`.

| # | Artifact | Summary |
|---|---|---|
| 1 | [RESULTS.md](RESULTS.md) | Key numerical checks vs C++ `test_sgn_han`, figure-by-figure notes, and visual inspection findings |
| 2 | [01_lateral_map.png](01_lateral_map.png) | Full route + 75 NM terminal arrival zoom with ±1 NM corridor, fixes, altitude colour scale, TOC/TOD/Decel |
| 3 | [02_vertical_profile.png](02_vertical_profile.png) | Pressure altitude (STD) vs distance with all altitude restrictions converted to STD, QNH datum note, TOC/TOD/Decel |
| 4 | [03_speeds.png](03_speeds.png) | CAS, TAS, ground speed, and Mach vs distance with speed restrictions, 250 kt / 10,000 ft QNH limit, VMO/MMO |
| 5 | [04_time_distance.png](04_time_distance.png) | Elapsed time vs distance with all 32 route crossings and UTC start/end timestamps |
| 6 | [05_mass_thrust_config.png](05_mass_thrust_config.png) | Mass/fuel burned, thrust/fuel flow, and flap/gear/speedbrake schedule vs time |
| 7 | [06_4d_view.png](06_4d_view.png) | 3D (longitude, latitude, pressure altitude) trajectory coloured by elapsed time with ground-track shadow |
| 8 | [07_summary.png](07_summary.png) | One-page engineering summary combining lateral, vertical, and speed panels with replay metrics |
