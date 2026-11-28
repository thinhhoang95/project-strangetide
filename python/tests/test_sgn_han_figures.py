"""SGN-HAN B737-800 4D trajectory verification and matplotlib diagnostic figures."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

import strangetide as st
from strangetide import plot as st_plot

REPO_ROOT = Path(os.environ.get("STRANGETIDE_SOURCE_DIR", Path(__file__).resolve().parents[2]))
SGN_HAN_SCENARIO = REPO_ROOT / "data" / "scenarios" / "sgn_han_b738.json"


def _airac_present() -> bool:
    env_dir = os.environ.get("STRANGETIDE_AIRAC_DIR")
    if env_dir and (Path(env_dir) / "Waypoints.txt").is_file():
        return True
    default_dir = REPO_ROOT / "airac" / "airac"
    return (default_dir / "Waypoints.txt").is_file()


def test_sgn_han_b738_figures_and_verification(tmp_path: Path):
    if not _airac_present():
        pytest.skip(
            "AIRAC navdata not present (set STRANGETIDE_AIRAC_DIR to the AIRAC directory containing Waypoints.txt)"
        )

    sc = st.load_scenario(SGN_HAN_SCENARIO)
    prob = sc.problem
    assert prob.aircraft.id == "B738-PRIOR"
    assert len(prob.route.crossings) == 32

    opt_settings = sc.optimizer.copy()
    opt_settings.bounds.sequences = [0, 1]  # match tests/test_sgn_han.cpp

    res = st.optimize(prob, sc.baseline, opt_settings)
    assert res.outcome == st.OptimizationOutcome.VerifiedFeasible, res.reason
    assert res.replay is not None
    assert res.replay.accepted, res.replay.reason

    traj = res.trajectory
    assert traj.feasible
    assert res.replay.max_crossing_time_error <= 1.0
    assert res.replay.fuel_error <= 0.001 * traj.fuel_used
    assert res.wall_time < opt_settings.time_budget

    # Same operational checks as tests/test_sgn_han.cpp
    gate_leg = len(prob.route.legs) - 1
    gate_route_crossing = prob.route.crossing_for_leg(gate_leg)
    assert gate_route_crossing is not None
    s_gate = gate_route_crossing.station

    alt_ft = traj.pressure_altitude / st.units.ft
    max_alt_ft = float(np.max(alt_ft))
    max_bank = float(np.max(np.abs(traj.bank_deg)))

    toc_t = -1.0
    cruise_ff = []
    modes = traj.mode
    t_arr = traj.t
    ff_arr = traj.fuel_flow
    for i, m in enumerate(modes):
        if toc_t < 0.0 and m == st.VerticalMode.Cruise:
            toc_t = float(t_arr[i])
        if m == st.VerticalMode.Cruise and toc_t >= 0.0 and float(t_arr[i]) > toc_t + 300.0:
            cruise_ff.append(float(ff_arr[i]))
    cruise_ff_kgh = (sum(cruise_ff) / len(cruise_ff) * 3600.0) if cruise_ff else 0.0
    tod_nm = (s_gate - res.best.tod_station) / st.units.nm

    gate = traj.crossings[-1]
    corridor = traj.margin("route.corridor")
    vmin = traj.margin("envelope.min_speed")
    reserve = traj.margin("fuel.reserve")
    assert corridor is not None
    assert vmin is not None
    assert reserve is not None

    assert max_alt_ft == pytest.approx(35000.0, abs=150.0)
    assert 12.0 * 60.0 < toc_t < 30.0 * 60.0
    assert 105.0 * 60.0 < traj.t_end < 130.0 * 60.0
    assert 3500.0 < traj.fuel_used < 5200.0
    assert 1800.0 < cruise_ff_kgh < 2800.0
    assert 120.0 < tod_nm < 220.0
    assert max_bank <= 25.0 + 0.05
    assert corridor.margin > 0.0
    assert vmin.margin > 0.0
    assert reserve.margin > 0.0
    assert gate.flap >= prob.aircraft.detent_index("15")
    assert gate.gear == 1.0
    assert 150.0 <= gate.ias / st.units.kt <= 185.0

    # Extra assertions from item 7:
    # 1. Sample time is non-decreasing and strictly increasing after the t=0 pre/post-settle pair
    #    (Engine::start() records both pre-settle and post-settle samples at t = 0.0).
    dt = np.diff(t_arr)
    assert np.all(dt >= 0.0), "Sample time moved backwards"
    first_step_idx = 1 if (len(t_arr) > 1 and t_arr[0] == 0.0 and t_arr[1] == 0.0) else 0
    assert np.all(np.diff(t_arr[first_step_idx:]) > 0.0), (
        f"Non-increasing timestamps after start settle at indices {np.where(np.diff(t_arr[first_step_idx:]) <= 0.0)[0].tolist()}"
    )

    # Print summary matching tests/test_sgn_han.cpp for direct C++ vs Python comparison
    gate_flap_name = prob.aircraft.flaps[int(round(gate.flap))].name
    print(
        f"\n[SGN-HAN B738 Python] solve {res.wall_time:.1f} s wall, {res.rollouts} rollouts; "
        f"{st.describe_profile(res.best, prob)}\n"
        f"  air time {traj.t_end / 60.0:.1f} min, trip fuel {traj.fuel_used:.1f} kg, "
        f"top of climb at {toc_t / 60.0:.1f} min, max altitude {max_alt_ft:.1f} ft, "
        f"cruise fuel flow {cruise_ff_kgh:.1f} kg/h\n"
        f"  TOD {tod_nm:.1f} NM before NB361, gate {gate.qnh_altitude / st.units.ft:.1f} ft QNH "
        f"{gate.ias / st.units.kt:.1f} kt IAS flap {gate_flap_name} gear {gate.gear:.1f}, "
        f"max bank {max_bank:.1f} deg, min corridor margin {corridor.margin:.1f} NM, "
        f"min speed margin {vmin.margin:.1f} kt, reserve margin {reserve.margin:.1f} kg\n"
        f"  replay: max crossing-time error {res.replay.max_crossing_time_error:.3f} s, "
        f"fuel error {res.replay.fuel_error:.3f} kg"
    )

    # 2. Track stays inside corridor
    segs = prob.route.segments
    for s_val, xtk in zip(traj.station, traj.cross_track):
        seg_idx = prob.route.segment_at(float(s_val))
        assert abs(float(xtk)) <= segs[seg_idx].corridor_half_width + 1e-6

    # 3. Every altitude and speed restriction is met at its crossing within its tolerance
    for m in traj.margins:
        if m.evaluated and (
            m.id.startswith("alt.")
            or m.id.startswith("speed.")
            or m.id in ("gate.altitude", "gate.speed")
        ):
            assert m.met, f"Restriction {m.id} not met: margin={m.margin} {m.unit} (tol={m.tolerance})"

    # Generate all 7 figures
    out_override = os.environ.get("STRANGETIDE_FIGURES_DIR")
    fig_dir = Path(out_override) if out_override else (tmp_path / "sgn_han_figures")
    figs = st_plot.plot_trajectory_suite(
        prob,
        traj,
        fig_dir,
        profile=res.best,
        opt_result=res,
        title_prefix="SGN-HAN (VVTS→VVNB) B737-800",
        dpi=150,
    )
    assert len(figs) == 7
    for name, path in figs.items():
        assert path.is_file(), f"Missing figure {name}: {path}"
        assert path.stat().st_size > 10_000, f"Figure {name} unexpectedly small ({path.stat().st_size} bytes)"
