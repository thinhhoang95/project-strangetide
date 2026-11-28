"""Core Python API, diagnostics/error paths, and C++ CLI parity tests."""

from __future__ import annotations

import json
import math
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

import strangetide as st

REPO_ROOT = Path(os.environ.get("STRANGETIDE_SOURCE_DIR", Path(__file__).resolve().parents[2]))
SCENARIOS_DIR = REPO_ROOT / "data" / "scenarios"


def _find_cli() -> Path | None:
    env_cli = os.environ.get("STRANGETIDE_CLI")
    if env_cli and Path(env_cli).is_file():
        return Path(env_cli)
    for rel in (
        "build/windows-release/strangetide.exe",
        "build/windows-debug/strangetide.exe",
        "build/macos-release/strangetide",
        "build/macos-debug/strangetide",
    ):
        cand = REPO_ROOT / rel
        if cand.is_file():
            return cand
    return None


def test_load_scenario_from_file_json_and_dict():
    path = SCENARIOS_DIR / "partial_descent.json"
    raw_text = path.read_text(encoding="utf-8")
    raw_dict = json.loads(raw_text)

    sc_file = st.load_scenario(path)
    sc_str = st.load_scenario(raw_text, base_dir=path.parent)
    sc_dict = st.load_scenario(raw_dict, base_dir=path.parent)

    for sc in (sc_file, sc_str, sc_dict):
        assert isinstance(sc, st.Scenario)
        assert isinstance(sc.diagnostics, st.Diagnostics)
        assert not sc.diagnostics.has_errors
        assert sc.problem.aircraft_name == "Synthetic A320-class twinjet"
        assert sc.problem.aircraft.id == "SYN-TWIN-1"
        assert len(sc.problem.route.legs) == 3
        assert [leg.fix_ident for leg in sc.problem.route.legs] == ["SYNA", "SYNB", "SYNG"]
        assert sc.problem.initial.altitude_datum == st.AltitudeDatum.PressureAltitude
        assert sc.problem.initial.speed_basis == st.SpeedBasis.IAS

    # Compare rollouts across all three loading paths: must be identical.
    t_file = st.simulate(sc_file)
    t_str = st.simulate(sc_str)
    t_dict = st.simulate(sc_dict)
    assert t_file.fuel_used == pytest.approx(t_str.fuel_used, rel=0, abs=1e-12)
    assert t_file.fuel_used == pytest.approx(t_dict.fuel_used, rel=0, abs=1e-12)
    assert t_file.t_end == pytest.approx(t_str.t_end, rel=0, abs=1e-12)
    assert t_file.t_end == pytest.approx(t_dict.t_end, rel=0, abs=1e-12)


def test_problem_inspection_restrictions_and_defaults():
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_forms.json")
    prob = sc.problem
    assert prob.aircraft_name
    assert prob.route.length > 0
    assert prob.weather_version

    by_fix = {leg.fix_ident: leg for leg in prob.route.legs}
    assert by_fix["SYNB"].rta is not None
    assert by_fix["SYNB"].rta.form == st.ConstraintForm.At
    assert by_fix["SYNB"].speed is not None
    assert by_fix["MIKE"].altitude is not None
    assert by_fix["MIKE"].altitude.form == st.ConstraintForm.At
    assert by_fix["MIKE"].speed is not None
    assert by_fix["NOVA"].clears_speed_limits is True

    # Default C++ structs
    prof = st.ProfileParams()
    assert prof.cruise_mach == pytest.approx(0.78)
    assert prof.cruise_pressure_altitude == pytest.approx(35000.0 * st.units.ft)
    assert prof.tod_station > 1e100

    sim_s = st.SimSettings()
    assert sim_s.integrator == st.IntegratorKind.RK4
    assert sim_s.step_enroute == pytest.approx(4.0)
    assert sim_s.step_terminal == pytest.approx(1.0)
    assert sim_s.record_samples is True

    opt_s = st.OptimizerSettings()
    assert opt_s.bounds.mach_min == pytest.approx(0.74)
    assert opt_s.bounds.mach_max == pytest.approx(0.80)
    assert opt_s.time_budget == pytest.approx(120.0)


def test_simulate_arrays_margins_and_replay():
    sc = st.make_first_build_scenario(40.0)
    sim_settings = sc.optimizer.rollout.copy()
    sim_settings.record_samples = True
    traj = st.simulate(sc.problem, sc.baseline, sim_settings)
    assert traj.status == st.RunStatus.ReachedGate
    assert traj.reached_gate
    assert traj.sample_count > 10

    array_names = [
        "t",
        "lat_deg",
        "lon_deg",
        "h_ell",
        "h_msl",
        "pressure_altitude",
        "qnh_altitude",
        "cas",
        "tas",
        "ias",
        "mach",
        "ground_speed",
        "mass",
        "fuel",
        "thrust",
        "fuel_flow",
        "flap",
        "speedbrake",
        "gear",
        "station",
        "cross_track",
    ]
    for name in array_names:
        arr = getattr(traj, name)
        assert isinstance(arr, np.ndarray), name
        assert arr.dtype == np.float64, name
        assert arr.ndim == 1, name
        assert len(arr) == traj.sample_count, name
        assert np.all(np.isfinite(arr)), name

    assert len(traj.crossings) >= 2
    assert len(traj.events) > 0
    assert len(traj.margins) > 0
    m0 = traj.margins[0]
    assert isinstance(m0.unit, str) and m0.unit
    assert isinstance(m0.tolerance, float)
    assert m0.hard == (not m0.soft)

    rep = st.replay(sc.problem, sc.baseline, traj, rollout=sc.optimizer.rollout)
    assert isinstance(rep, st.ReplayReport)
    assert rep.replay.sample_count > 0
    assert rep.max_crossing_time_error < 1.0


def test_optimize_two_arg_and_full_result():
    sc = st.load_scenario(SCENARIOS_DIR / "partial_descent.json")
    res = st.optimize(sc)
    assert res.outcome == st.OptimizationOutcome.VerifiedFeasible
    assert res.replay is not None
    assert res.replay.accepted
    assert res.replay_accepted
    assert res.replay_status == "accepted"
    assert res.trajectory.feasible
    assert res.wall_time > 0
    assert res.rollouts >= 1
    assert res.replays >= 1

    oc = res.objective_components
    assert oc["fuel"] == pytest.approx(res.trajectory.fuel_used)
    assert oc["total"] == pytest.approx(res.trajectory.objective)
    assert oc["penalty"] == pytest.approx(res.trajectory.penalty)
    assert oc["replay_objective"] == pytest.approx(res.replay_objective)
    assert res.decisions.tod_station == pytest.approx(res.best.tod_station)

    # Also verify 2-argument shorthand optimize(problem, settings) works.
    res2 = st.optimize(sc.problem, sc.optimizer)
    assert res2.outcome in (st.OptimizationOutcome.VerifiedFeasible, st.OptimizationOutcome.SearchExhausted)


@pytest.mark.parametrize(
    "scenario_name",
    ["partial_descent.json", "constraints_forms.json"],
)
def test_parity_with_cpp_cli(scenario_name: str, tmp_path: Path):
    cli = _find_cli()
    if cli is None:
        pytest.skip("strangetide CLI binary not found")

    scenario_path = SCENARIOS_DIR / scenario_name
    out_dir = tmp_path / scenario_path.stem
    proc = subprocess.run(
        [str(cli), "fly", str(scenario_path), "--optimize", "--out", str(out_dir)],
        capture_output=True,
        text=True,
        cwd=str(REPO_ROOT),
        check=False,
    )
    assert proc.returncode in (0, 4), f"CLI failed ({proc.returncode}): {proc.stderr}\n{proc.stdout}"

    cli_base = json.loads((out_dir / "baseline.json").read_text(encoding="utf-8"))
    cli_opt = json.loads((out_dir / "optimized.json").read_text(encoding="utf-8"))

    sc = st.load_scenario(scenario_path)
    py_base = st.simulate(sc)
    py_opt = st.optimize(sc)

    # Baseline parity
    assert py_base.fuel_used == pytest.approx(cli_base["fuel_used_kg"], rel=1e-9, abs=1e-6)
    assert py_base.t_end == pytest.approx(cli_base["elapsed_s"], rel=1e-9, abs=1e-6)
    assert len(py_base.crossings) == len(cli_base["crossings"])
    for pc, cc in zip(py_base.crossings, cli_base["crossings"]):
        assert pc.fix == cc["fix"]
        assert pc.t == pytest.approx(cc["t_s"], rel=1e-9, abs=1e-6)
        assert pc.pressure_altitude / st.units.ft == pytest.approx(cc["pressure_altitude_ft"], rel=1e-7, abs=1e-4)
        assert pc.cas / st.units.kt == pytest.approx(cc["cas_kt"], rel=1e-7, abs=1e-4)

    # Optimized parity
    assert py_opt.outcome == st.OptimizationOutcome.VerifiedFeasible
    assert py_opt.trajectory.fuel_used == pytest.approx(cli_opt["fuel_used_kg"], rel=1e-9, abs=1e-6)
    assert py_opt.trajectory.t_end == pytest.approx(cli_opt["elapsed_s"], rel=1e-9, abs=1e-6)
    assert len(py_opt.trajectory.crossings) == len(cli_opt["crossings"])
    for pc, cc in zip(py_opt.trajectory.crossings, cli_opt["crossings"]):
        assert pc.fix == cc["fix"]
        assert pc.t == pytest.approx(cc["t_s"], rel=1e-9, abs=1e-6)
        assert pc.pressure_altitude / st.units.ft == pytest.approx(cc["pressure_altitude_ft"], rel=1e-7, abs=1e-4)
        assert pc.cas / st.units.kt == pytest.approx(cc["cas_kt"], rel=1e-7, abs=1e-4)
        assert pc.mass == pytest.approx(cc["mass_kg"], rel=1e-9, abs=1e-6)


def test_error_paths_raise_with_diagnostics(tmp_path: Path):
    # 1. Malformed JSON syntax
    with pytest.raises(st.ScenarioError) as exc_info:
        st.load_scenario("{not valid json")
    assert exc_info.value.diagnostics is not None
    assert exc_info.value.diagnostics.has_errors
    assert len(exc_info.value.diagnostics) >= 1
    assert str(exc_info.value)

    # 2. Missing file
    missing = tmp_path / "does_not_exist.json"
    with pytest.raises(st.ScenarioError) as exc_info2:
        st.load_scenario_file(missing)
    assert exc_info2.value.diagnostics is not None
    assert exc_info2.value.diagnostics.contains("io.open")

    # 3. Semantically invalid scenario (missing route / bad schema)
    bad_dict = {"schema": "strangetide.scenario/1", "aircraft": "synthetic"}
    with pytest.raises(st.ScenarioError) as exc_info3:
        st.load_scenario(bad_dict)
    assert exc_info3.value.diagnostics is not None
    assert exc_info3.value.diagnostics.has_errors
    first = exc_info3.value.diagnostics.first_error
    assert first is not None
    assert first.severity == st.Severity.Error
    assert first.code
    assert first.message

    # 4. Non-raising diagnostics mode
    sc_none, diags = st.load_scenario(bad_dict, raise_on_error=False)
    assert sc_none is None
    assert isinstance(diags, st.Diagnostics)
    assert diags.has_errors
    assert any(d.severity == st.Severity.Error for d in diags)
