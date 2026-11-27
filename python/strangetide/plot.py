"""Reusable matplotlib plotting utilities for strangetide 4D trajectories.

Uses the non-interactive Agg backend safely when imported headless and renders
engineering figures with explicit units and consistent vertical datums.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.gridspec import GridSpec
from mpl_toolkits.mplot3d.art3d import Line3DCollection

from . import (
    AltitudeDatum,
    AltitudeWindow,
    OptimizationResult,
    Problem,
    ProfileParams,
    SpeedBasis,
    Trajectory,
    VerticalMode,
    describe_profile,
    format_utc,
    pressure_altitude_of,
    units,
)

# Colorblind-friendly palette
_C_BLUE = "#1f77b4"
_C_ORANGE = "#d95f02"
_C_GREEN = "#1b9e77"
_C_PURPLE = "#7570b3"
_C_RED = "#d62728"
_C_GRAY = "#555555"
_C_GOLD = "#e6ab02"


def _interp_at_station(traj: Trajectory, station_m: float) -> dict[str, float] | None:
    s = traj.station
    if len(s) == 0 or not math.isfinite(station_m) or station_m > 1e100:
        return None
    if station_m < float(s[0]) - 100.0 or station_m > float(s[-1]) + 100.0:
        return None
    idx = int(np.searchsorted(s, station_m))
    idx = max(0, min(idx, len(s) - 1))
    if 0 < idx < len(s) and s[idx] > s[idx - 1]:
        w = (station_m - s[idx - 1]) / (s[idx] - s[idx - 1])

        def _lerp(arr: np.ndarray) -> float:
            return float(arr[idx - 1] + w * (arr[idx] - arr[idx - 1]))

        return {
            "station": station_m,
            "t": _lerp(traj.t),
            "lat_deg": _lerp(traj.lat_deg),
            "lon_deg": _lerp(traj.lon_deg),
            "pressure_altitude": _lerp(traj.pressure_altitude),
            "qnh_altitude": _lerp(traj.qnh_altitude),
        }
    return {
        "station": float(s[idx]),
        "t": float(traj.t[idx]),
        "lat_deg": float(traj.lat_deg[idx]),
        "lon_deg": float(traj.lon_deg[idx]),
        "pressure_altitude": float(traj.pressure_altitude[idx]),
        "qnh_altitude": float(traj.qnh_altitude[idx]),
    }


def extract_key_points(
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None = None,
) -> dict[str, dict[str, float] | None]:
    """Locate TOC, TOD, and deceleration onset along a trajectory."""
    toc: dict[str, float] | None = None
    for i, m in enumerate(traj.mode):
        if m == VerticalMode.Cruise:
            toc = {
                "station": float(traj.station[i]),
                "t": float(traj.t[i]),
                "lat_deg": float(traj.lat_deg[i]),
                "lon_deg": float(traj.lon_deg[i]),
                "pressure_altitude": float(traj.pressure_altitude[i]),
                "qnh_altitude": float(traj.qnh_altitude[i]),
            }
            break

    tod: dict[str, float] | None = None
    decel: dict[str, float] | None = None
    if profile is not None:
        tod = _interp_at_station(traj, profile.tod_station)
        decel = _interp_at_station(traj, profile.decel_station)

    for ev in traj.events:
        if tod is None and ev.kind == "phase" and ev.detail.startswith("top of descent"):
            tod = _interp_at_station(traj, ev.station)
        if decel is None and ev.kind == "phase" and ev.detail.startswith("deceleration onset"):
            decel = _interp_at_station(traj, ev.station)

    return {"toc": toc, "tod": tod, "decel": decel}


def _collect_fix_stations(problem: Problem) -> list[dict[str, Any]]:
    """Return compiled crossings paired with their plan leg restrictions."""
    legs = problem.route.legs
    gate_leg = problem.gate.leg_index if problem.gate.leg_index >= 0 else len(legs) - 1
    rows: list[dict[str, Any]] = []
    seen_leg: set[int] = set()
    for c in problem.route.crossings:
        if c.leg_index < 0 or c.leg_index >= len(legs) or c.leg_index in seen_leg:
            continue
        seen_leg.add(c.leg_index)
        leg = legs[c.leg_index]
        alt_wins = list(leg.altitude_windows())
        spd_wins = list(leg.speed_windows())
        if c.leg_index == gate_leg:
            if problem.gate.altitude is not None:
                alt_wins.append(problem.gate.altitude)
            if problem.gate.speed is not None:
                spd_wins.append(problem.gate.speed)
        rows.append(
            {
                "leg_index": c.leg_index,
                "fix": c.fix_ident,
                "lat_deg": leg.fix.lat_deg,
                "lon_deg": leg.fix.lon_deg,
                "station_nm": c.station / units.nm,
                "altitude_windows": alt_wins,
                "speed_windows": spd_wins,
                "rta": leg.rta,
                "is_gate": c.leg_index == gate_leg,
                "is_start": c.leg_index == 0,
            }
        )
    return rows


def _window_pa_ft(problem: Problem, win: AltitudeWindow) -> tuple[float | None, float | None]:
    lo = (
        pressure_altitude_of(problem, win.lower, win.datum, win.altimeter_setting) / units.ft
        if win.has_lower
        else None
    )
    hi = (
        pressure_altitude_of(problem, win.upper, win.datum, win.altimeter_setting) / units.ft
        if win.has_upper
        else None
    )
    return lo, hi


def _datum_short(win: AltitudeWindow) -> str:
    if win.datum == AltitudeDatum.Qnh:
        return "QNH"
    if win.datum == AltitudeDatum.PressureAltitude:
        return "STD"
    if win.datum == AltitudeDatum.Msl:
        return "MSL"
    return "ELL"


def _build_track_lc(traj: Trajectory, vmax: float, linewidth: float = 2.4) -> LineCollection:
    lon = traj.lon_deg
    lat = traj.lat_deg
    alt_ft = traj.pressure_altitude / units.ft
    pts = np.column_stack([lon, lat]).reshape(-1, 1, 2)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, cmap="viridis", norm=plt.Normalize(vmin=0.0, vmax=vmax))
    lc.set_array(0.5 * (alt_ft[:-1] + alt_ft[1:]))
    lc.set_linewidth(linewidth)
    lc.set_zorder(4)
    return lc


def _draw_lateral_overview(
    ax: plt.Axes,
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None,
    *,
    add_colorbar: bool = True,
    fig: plt.Figure | None = None,
) -> LineCollection:
    route_pts = problem.route.sample_path(1500.0)
    corr_lon = np.concatenate([route_pts["left_lon_deg"], route_pts["right_lon_deg"][::-1]])
    corr_lat = np.concatenate([route_pts["left_lat_deg"], route_pts["right_lat_deg"][::-1]])
    ax.fill(
        corr_lon,
        corr_lat,
        color="#cbd5e1",
        alpha=0.55,
        edgecolor="#94a3b8",
        linewidth=0.5,
        label="Route corridor",
        zorder=1,
    )
    ax.plot(
        route_pts["lon_deg"],
        route_pts["lat_deg"],
        "--",
        color=_C_GRAY,
        linewidth=1.0,
        label="Compiled route",
        zorder=2,
    )

    lon = traj.lon_deg
    lat = traj.lat_deg
    vmax = max(36000.0, float(np.max(traj.pressure_altitude / units.ft)))
    lc = _build_track_lc(traj, vmax=vmax, linewidth=2.5)
    ax.add_collection(lc)

    fixes = _collect_fix_stations(problem)
    ax.scatter(
        [f["lon_deg"] for f in fixes],
        [f["lat_deg"] for f in fixes],
        s=15,
        facecolors="white",
        edgecolors="#222222",
        linewidths=0.75,
        zorder=5,
        label="Route fixes",
    )

    # Generous padding so labels never clip against spines or overlap the legend
    lon_min, lon_max = float(np.min(lon)), float(np.max(lon))
    lat_min, lat_max = float(np.min(lat)), float(np.max(lat))
    lon_pad = max(0.95, 0.25 * (lon_max - lon_min))
    lat_pad = max(0.55, 0.06 * (lat_max - lat_min))
    ax.set_xlim(lon_min - lon_pad, lon_max + lon_pad)
    ax.set_ylim(lat_min - lat_pad, lat_max + lat_pad)

    # Space fix labels cleanly (always label start, gate, and major fixes)
    labelled: list[tuple[float, float]] = []
    min_lat_sep = max(0.55, 0.065 * (lat_max - lat_min))
    # Ensure start & gate always get first priority
    ordered = [f for f in fixes if f["is_start"] or f["is_gate"]] + [
        f for f in fixes if not (f["is_start"] or f["is_gate"])
    ]
    for f in ordered:
        x, y = f["lon_deg"], f["lat_deg"]
        is_end = f["is_start"] or f["is_gate"]
        if not is_end and any(math.hypot(x - lx, y - ly) < min_lat_sep for lx, ly in labelled):
            continue
        # Place labels on the open side away from the eastern edge
        put_left = (x > 0.5 * (lon_min + lon_max)) or f["is_gate"]
        dx = -7 if put_left else 7
        ha = "right" if put_left else "left"
        dy = -9 if f["is_start"] else (6 if f["is_gate"] else 0)
        ax.annotate(
            f["fix"],
            (x, y),
            xytext=(dx, dy),
            textcoords="offset points",
            fontsize=7.2 if not is_end else 8.2,
            fontweight="bold" if is_end else "normal",
            ha=ha,
            va="center",
            color="#111111",
            zorder=7,
        )
        labelled.append((x, y))

    kp = extract_key_points(problem, traj, profile)
    for key, label, marker, color in [
        ("toc", "TOC", "^", _C_GREEN),
        ("tod", "TOD", "v", _C_ORANGE),
        ("decel", "Decel", "s", _C_RED),
    ]:
        pt = kp[key]
        if pt is not None:
            ax.scatter(
                [pt["lon_deg"]],
                [pt["lat_deg"]],
                marker=marker,
                s=58,
                color=color,
                edgecolors="black",
                linewidths=0.7,
                zorder=8,
                label=label,
            )

    mean_lat = float(np.mean(lat)) if len(lat) else 0.0
    ax.set_aspect(1.0 / max(0.15, math.cos(math.radians(mean_lat))))
    ax.set_xlabel("Longitude (°E)")
    ax.set_ylabel("Latitude (°N)")
    ax.grid(True, linestyle=":", alpha=0.45)
    ax.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    if add_colorbar and fig is not None:
        cb = fig.colorbar(lc, ax=ax, pad=0.025, shrink=0.86)
        cb.set_label("Pressure altitude (ft, std 1013.25 hPa)")
    return lc


def _draw_terminal_zoom(
    ax: plt.Axes,
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None,
    *,
    vmax: float,
    tail_nm: float = 75.0,
) -> None:
    route_pts = problem.route.sample_path(500.0)
    corr_lon = np.concatenate([route_pts["left_lon_deg"], route_pts["right_lon_deg"][::-1]])
    corr_lat = np.concatenate([route_pts["left_lat_deg"], route_pts["right_lat_deg"][::-1]])
    ax.fill(
        corr_lon,
        corr_lat,
        color="#cbd5e1",
        alpha=0.65,
        edgecolor="#64748b",
        linewidth=0.8,
        label="±1 NM corridor",
        zorder=1,
    )
    ax.plot(route_pts["lon_deg"], route_pts["lat_deg"], "--", color=_C_GRAY, linewidth=1.0, zorder=2)

    lc = _build_track_lc(traj, vmax=vmax, linewidth=2.4)
    ax.add_collection(lc)

    fixes = _collect_fix_stations(problem)
    tail_mask = traj.station >= max(0.0, float(traj.station[-1]) - tail_nm * units.nm)
    t_lon = traj.lon_deg[tail_mask]
    t_lat = traj.lat_deg[tail_mask]
    pad = max(0.10, 0.14 * max(float(np.ptp(t_lon)), float(np.ptp(t_lat))))
    x0, x1 = float(np.min(t_lon)) - pad, float(np.max(t_lon)) + pad
    y0, y1 = float(np.min(t_lat)) - pad, float(np.max(t_lat)) + pad
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)

    in_fixes = [f for f in fixes if x0 <= f["lon_deg"] <= x1 and y0 <= f["lat_deg"] <= y1]
    ax.scatter(
        [f["lon_deg"] for f in in_fixes],
        [f["lat_deg"] for f in in_fixes],
        s=20,
        facecolors="white",
        edgecolors="#111111",
        linewidths=0.8,
        zorder=5,
    )

    labelled: list[tuple[float, float]] = []
    min_sep = max(0.055, 0.10 * max(x1 - x0, y1 - y0))
    prioritized = [f for f in in_fixes if f["is_gate"] or f["altitude_windows"] or f["speed_windows"]] + [
        f for f in in_fixes if not (f["is_gate"] or f["altitude_windows"] or f["speed_windows"])
    ]
    for idx, f in enumerate(prioritized):
        x, y = f["lon_deg"], f["lat_deg"]
        if not f["is_gate"] and any(math.hypot(x - lx, y - ly) < min_sep for lx, ly in labelled):
            continue
        dx = 6 if (idx % 2 == 0) else -6
        dy = 7 if f["is_gate"] else (4 if idx % 3 == 0 else -7)
        ax.annotate(
            f["fix"],
            (x, y),
            xytext=(dx, dy),
            textcoords="offset points",
            fontsize=7.2 if not f["is_gate"] else 8.2,
            fontweight="bold" if f["is_gate"] else "normal",
            ha="left" if dx > 0 else "right",
            color="#111111",
            zorder=7,
        )
        labelled.append((x, y))

    kp = extract_key_points(problem, traj, profile)
    for key, label, marker, color in [
        ("tod", "TOD", "v", _C_ORANGE),
        ("decel", "Decel", "s", _C_RED),
    ]:
        pt = kp[key]
        if pt is not None and x0 <= pt["lon_deg"] <= x1 and y0 <= pt["lat_deg"] <= y1:
            ax.scatter(
                [pt["lon_deg"]],
                [pt["lat_deg"]],
                marker=marker,
                s=54,
                color=color,
                edgecolors="black",
                linewidths=0.7,
                zorder=8,
                label=label,
            )

    mean_lat = 0.5 * (y0 + y1)
    ax.set_aspect(1.0 / max(0.15, math.cos(math.radians(mean_lat))))
    ax.set_xlabel("Longitude (°E)")
    ax.set_ylabel("Latitude (°N)")
    ax.grid(True, linestyle=":", alpha=0.45)
    ax.legend(loc="lower left", fontsize=7.5, framealpha=0.92)


def _draw_vertical_panel(
    ax: plt.Axes,
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None,
) -> None:
    dist_nm = traj.station / units.nm
    pa_ft = traj.pressure_altitude / units.ft
    qnh_ft = traj.qnh_altitude / units.ft
    qnh_hpa = problem.qnh / units.hpa

    ax.plot(dist_nm, pa_ft, color=_C_BLUE, linewidth=2.1, label="Pressure altitude (STD 1013.25 hPa)", zorder=4)

    if profile is not None:
        cruise_ft = profile.cruise_pressure_altitude / units.ft
        ax.axhline(
            cruise_ft,
            color=_C_GRAY,
            linestyle="--",
            linewidth=1.0,
            alpha=0.8,
            label=f"Cruise level (FL{round(cruise_ft / 100):03d})",
        )

    fixes = _collect_fix_stations(problem)
    drew_window_legend = False
    drew_floor_legend = False
    drew_ceil_legend = False
    annotated_boxes: list[tuple[float, float]] = []

    for f in fixes:
        x = f["station_nm"]
        if not f["altitude_windows"]:
            continue
        fix_anchor_y: float | None = None
        datums_seen: list[str] = []
        for win in f["altitude_windows"]:
            lo_ft, hi_ft = _window_pa_ft(problem, win)
            tag = _datum_short(win)
            if tag not in datums_seen:
                datums_seen.append(tag)
            if lo_ft is not None and hi_ft is not None:
                lbl = "Alt window (converted to STD)" if not drew_window_legend else None
                drew_window_legend = True
                if abs(hi_ft - lo_ft) < 1.0:
                    tol_ft = win.tolerance / units.ft
                    ax.errorbar(
                        [x],
                        [lo_ft],
                        yerr=[max(tol_ft, 100.0)],
                        fmt="D",
                        color=_C_PURPLE,
                        markersize=5,
                        capsize=4,
                        zorder=6,
                        label=lbl,
                    )
                else:
                    ax.plot(
                        [x, x],
                        [lo_ft, hi_ft],
                        color=_C_PURPLE,
                        linewidth=3.6,
                        solid_capstyle="butt",
                        zorder=6,
                        label=lbl,
                    )
                    ax.scatter([x, x], [lo_ft, hi_ft], marker="_", s=68, color=_C_PURPLE, linewidths=1.8, zorder=6)
                fix_anchor_y = hi_ft if fix_anchor_y is None else max(fix_anchor_y, hi_ft)
            elif lo_ft is not None:
                lbl = "Alt at-or-above (STD)" if not drew_floor_legend else None
                drew_floor_legend = True
                ax.scatter(
                    [x],
                    [lo_ft],
                    marker="^",
                    s=44,
                    color=_C_GREEN,
                    edgecolors="black",
                    linewidths=0.5,
                    zorder=6,
                    label=lbl,
                )
                fix_anchor_y = lo_ft if fix_anchor_y is None else max(fix_anchor_y, lo_ft)
            elif hi_ft is not None:
                lbl = "Alt at-or-below (STD)" if not drew_ceil_legend else None
                drew_ceil_legend = True
                ax.scatter(
                    [x],
                    [hi_ft],
                    marker="v",
                    s=44,
                    color=_C_RED,
                    edgecolors="black",
                    linewidths=0.5,
                    zorder=6,
                    label=lbl,
                )
                fix_anchor_y = hi_ft if fix_anchor_y is None else max(fix_anchor_y, hi_ft)

        if fix_anchor_y is not None:
            # Stagger labels cleanly to avoid vertical overlap on close STAR fixes
            y_label = fix_anchor_y
            x_offset = -8
            ha = "right"
            for ax_x, ax_y in annotated_boxes:
                if abs(x - ax_x) < 40.0 and abs(y_label - ax_y) < 2600.0:
                    y_label = ax_y - 2600.0 if y_label <= ax_y else ax_y + 2600.0
            y_label = max(1400.0, y_label)
            datum_str = "/".join(datums_seen)
            ax.annotate(
                f"{f['fix']} ({datum_str})",
                xy=(x, fix_anchor_y),
                xytext=(x - 18.0 if x > 120.0 else x + 15.0, y_label + 1400.0),
                fontsize=6.8,
                fontweight="bold" if f["is_gate"] else "normal",
                ha=ha if x > 120.0 else "left",
                va="center",
                color="#222222",
                arrowprops={"arrowstyle": "-", "color": "#888888", "lw": 0.65, "shrinkA": 1, "shrinkB": 3},
                zorder=7,
            )
            annotated_boxes.append((x, y_label))

    kp = extract_key_points(problem, traj, profile)
    for key, label, marker, color in [
        ("toc", "TOC", "^", _C_GREEN),
        ("tod", "TOD", "v", _C_ORANGE),
        ("decel", "Decel", "s", _C_RED),
    ]:
        pt = kp[key]
        if pt is not None:
            px = pt["station"] / units.nm
            py = pt["pressure_altitude"] / units.ft
            ax.scatter(
                [px],
                [py],
                marker=marker,
                s=55,
                color=color,
                edgecolors="black",
                linewidths=0.7,
                zorder=8,
                label=f"{label} ({px:.1f} NM)",
            )
            ax.axvline(px, color=color, linestyle=":", linewidth=0.85, alpha=0.65)

    offset_ft = float(np.median(qnh_ft - pa_ft)) if len(pa_ft) else 0.0
    ax.text(
        0.015,
        0.03,
        f"Datum note: curve & limits shown in Pressure Altitude (STD 1013.25 hPa); scenario QNH = {qnh_hpa:.1f} hPa (QNH − STD ≈ {offset_ft:+.0f} ft).",
        transform=ax.transAxes,
        fontsize=7.2,
        color="#333333",
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white", "alpha": 0.88, "edgecolor": "#cccccc"},
    )
    ax.set_xlabel("Along-track distance (NM)")
    ax.set_ylabel("Pressure altitude (ft)")
    ax.set_ylim(bottom=0.0, top=max(float(np.max(pa_ft)) * 1.12, 10000.0))
    ax.grid(True, linestyle=":", alpha=0.45)
    ax.legend(loc="center", bbox_to_anchor=(0.36, 0.44), ncol=2, fontsize=7.3, framealpha=0.92)


def _draw_speeds_panel(
    ax: plt.Axes,
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None,
) -> plt.Axes:
    dist_nm = traj.station / units.nm
    cas_kt = traj.cas / units.kt
    tas_kt = traj.tas / units.kt
    gs_kt = traj.ground_speed / units.kt
    mach = traj.mach

    l1 = ax.plot(dist_nm, cas_kt, color=_C_BLUE, linewidth=1.8, label="CAS (kt)")
    l2 = ax.plot(dist_nm, tas_kt, color=_C_GREEN, linewidth=1.6, label="TAS (kt)")
    l3 = ax.plot(dist_nm, gs_kt, color=_C_ORANGE, linewidth=1.6, label="Ground speed (kt)")

    ac = problem.aircraft
    lines = l1 + l2 + l3
    if ac.vmo.active:
        vmo_cas_kt = (
            ac.cas_from_ias(ac.vmo.value, 0.0) / units.kt
            if ac.vmo.basis == SpeedBasis.IAS
            else ac.vmo.value / units.kt
        )
        lines += ax.plot(
            [float(dist_nm[0]), float(dist_nm[-1])],
            [vmo_cas_kt, vmo_cas_kt],
            linestyle="--",
            color=_C_RED,
            linewidth=1.1,
            label=f"VMO ({vmo_cas_kt:.0f} kt CAS)",
        )

    if profile is not None and profile.speed_limit_ias > 0:
        below_mask = traj.qnh_altitude < profile.speed_limit_altitude
        if np.any(below_mask):
            lim_kt = ac.cas_from_ias(profile.speed_limit_ias, 0.0) / units.kt
            lim_alt_ft = profile.speed_limit_altitude / units.ft
            y_lim = np.where(below_mask, lim_kt, np.nan)
            lines += ax.plot(
                dist_nm,
                y_lim,
                color="#b91c1c",
                linestyle="-.",
                linewidth=1.7,
                label=f"{lim_kt:.0f} kt limit (< {lim_alt_ft:.0f} ft QNH)",
            )

    fixes = _collect_fix_stations(problem)
    drew_spd_res = False
    for f in fixes:
        x = f["station_nm"]
        for sw in f["speed_windows"]:
            if sw.basis == SpeedBasis.Mach:
                continue
            lo = sw.lower / units.kt if sw.has_lower else None
            hi = sw.upper / units.kt if sw.has_upper else None
            lbl = "Speed restriction (kt)" if not drew_spd_res else None
            if lo is not None and hi is not None:
                drew_spd_res = True
                ax.plot([x, x], [lo, hi], color=_C_PURPLE, linewidth=3.4, label=lbl, zorder=6)
                ax.scatter([x, x], [lo, hi], marker="_", s=58, color=_C_PURPLE, linewidths=1.5, zorder=6)
                ax.annotate(f["fix"], (x, lo), xytext=(-6, -8), textcoords="offset points", fontsize=6.5, ha="right", color=_C_PURPLE)
            elif hi is not None:
                drew_spd_res = True
                ax.scatter([x], [hi], marker="v", s=40, color=_C_PURPLE, edgecolors="black", linewidths=0.5, label=lbl, zorder=6)
                ax.annotate(f["fix"], (x, hi), xytext=(-4, 7), textcoords="offset points", fontsize=6.5, ha="right", color=_C_PURPLE)
            elif lo is not None:
                drew_spd_res = True
                ax.scatter([x], [lo], marker="^", s=40, color=_C_PURPLE, edgecolors="black", linewidths=0.5, label=lbl, zorder=6)

    ax.set_xlabel("Along-track distance (NM)")
    ax.set_ylabel("Speed (kt)")
    ax.grid(True, linestyle=":", alpha=0.45)

    ax2 = ax.twinx()
    l_m = ax2.plot(dist_nm, mach, color=_C_PURPLE, linestyle="--", linewidth=1.5, alpha=0.9, label="Mach")
    lines += l_m
    if ac.mmo.active and ac.mmo.basis == SpeedBasis.Mach:
        lines += ax2.plot(
            [float(dist_nm[0]), float(dist_nm[-1])],
            [ac.mmo.value, ac.mmo.value],
            linestyle=":",
            color=_C_PURPLE,
            linewidth=1.2,
            label=f"MMO (M{ac.mmo.value:.2f})",
        )
    ax2.set_ylabel("Mach", color=_C_PURPLE)
    ax2.tick_params(axis="y", colors=_C_PURPLE)
    ax2.set_ylim(0.0, max(0.92, float(np.max(mach)) * 1.15))

    labels = [l.get_label() for l in lines]
    ax.legend(lines, labels, loc="lower left", fontsize=7.0, ncol=2, framealpha=0.92)
    return ax2


def _draw_time_distance_panel(
    ax: plt.Axes,
    problem: Problem,
    traj: Trajectory,
    profile: ProfileParams | None,
) -> None:
    dist_nm = traj.station / units.nm
    t_min = traj.t / 60.0
    ax.plot(dist_nm, t_min, color=_C_BLUE, linewidth=2.0, label="Flown trajectory", zorder=3)

    xs = [c.station / units.nm for c in traj.crossings]
    ts = [c.t / 60.0 for c in traj.crossings]
    ax.scatter(
        xs,
        ts,
        s=18,
        color=_C_ORANGE,
        edgecolors="black",
        linewidths=0.5,
        zorder=5,
        label=f"Crossings ({len(traj.crossings)})",
    )

    # Space labels cleanly, avoiding crowding near the final gate fix
    end_x = xs[-1] if xs else 0.0
    min_gap = max(65.0, float(dist_nm[-1]) / 8.5) if len(dist_nm) else 65.0
    last_x = -1e9
    for i, c in enumerate(traj.crossings):
        cx = c.station / units.nm
        ct = c.t / 60.0
        is_first = i == 0
        is_last = i == len(traj.crossings) - 1
        if not is_first and not is_last:
            if (cx - last_x) < min_gap or (end_x - cx) < 0.85 * min_gap:
                continue
        if is_first:
            xytext, ha = (7, 3), "left"
        elif is_last:
            xytext, ha = (-8, 6), "right"
        else:
            xytext, ha = (-6, 8), "right"
        ax.annotate(
            f"{c.fix} ({ct:.1f}m)",
            (cx, ct),
            xytext=xytext,
            textcoords="offset points",
            fontsize=7.0 if not (is_first or is_last) else 7.6,
            fontweight="bold" if (is_first or is_last) else "normal",
            ha=ha,
            color="#222222",
        )
        last_x = cx

    fixes = _collect_fix_stations(problem)
    drew_rta = False
    for f in fixes:
        rta = f["rta"]
        if rta is None:
            continue
        x = f["station_nm"]
        lbl = "RTA window" if not drew_rta else None
        drew_rta = True
        if rta.has_earliest and rta.has_latest:
            ax.plot([x, x], [rta.earliest / 60.0, rta.latest / 60.0], color=_C_RED, linewidth=3.5, label=lbl, zorder=6)
        elif rta.has_earliest:
            ax.scatter([x], [rta.earliest / 60.0], marker="^", s=45, color=_C_RED, label=lbl, zorder=6)
        elif rta.has_latest:
            ax.scatter([x], [rta.latest / 60.0], marker="v", s=45, color=_C_RED, label=lbl, zorder=6)

    kp = extract_key_points(problem, traj, profile)
    for key, label, marker, color in [
        ("toc", "TOC", "^", _C_GREEN),
        ("tod", "TOD", "v", _C_ORANGE),
        ("decel", "Decel", "s", _C_RED),
    ]:
        pt = kp[key]
        if pt is not None:
            ax.scatter(
                [pt["station"] / units.nm],
                [pt["t"] / 60.0],
                marker=marker,
                s=48,
                color=color,
                edgecolors="black",
                linewidths=0.6,
                zorder=7,
                label=label,
            )

    t0_utc = format_utc(traj.epoch_unix)[:19] + "Z"
    t1_utc = format_utc(traj.epoch_unix + traj.t_end)[:19] + "Z"
    ax.text(
        0.02,
        0.92,
        f"Start: {t0_utc}  |  End: {t1_utc}  |  Air time: {traj.t_end / 60.0:.1f} min",
        transform=ax.transAxes,
        fontsize=7.5,
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white", "alpha": 0.88, "edgecolor": "#cccccc"},
    )
    ax.set_xlabel("Along-track distance (NM)")
    ax.set_ylabel("Elapsed time (min)")
    ax.set_ylim(bottom=-4.0, top=max(float(np.max(t_min)) * 1.09, 10.0))
    ax.grid(True, linestyle=":", alpha=0.45)
    ax.legend(loc="lower right", fontsize=7.5, framealpha=0.92)


def _draw_mass_thrust_config_panels(
    ax_mass: plt.Axes,
    ax_thrust: plt.Axes,
    ax_cfg: plt.Axes,
    problem: Problem,
    traj: Trajectory,
) -> None:
    t_min = traj.t / 60.0
    t_max = float(t_min[-1]) if len(t_min) else 1.0
    mass_t = traj.mass / 1000.0
    fuel_kg = traj.fuel
    thrust_kn = traj.thrust / 1000.0
    flap = traj.flap
    gear = traj.gear
    sb = traj.speedbrake

    l1 = ax_mass.plot(t_min, mass_t, color=_C_BLUE, linewidth=1.8, label="Aircraft mass (t)")
    ax_mass.set_ylabel("Mass (t)", color=_C_BLUE)
    ax_mass.tick_params(axis="y", colors=_C_BLUE)
    ax_mass.grid(True, linestyle=":", alpha=0.45)
    ax_fuel = ax_mass.twinx()
    l2 = ax_fuel.plot(t_min, fuel_kg, color=_C_ORANGE, linestyle="--", linewidth=1.7, label="Fuel burned (kg)")
    ax_fuel.set_ylabel("Fuel burned (kg)", color=_C_ORANGE)
    ax_fuel.tick_params(axis="y", colors=_C_ORANGE)
    ax_mass.legend(l1 + l2, [l.get_label() for l in (l1 + l2)], loc="center left", fontsize=7.5, framealpha=0.92)

    l3 = ax_thrust.plot(t_min, thrust_kn, color=_C_GREEN, linewidth=1.8, label="Total thrust (kN)")
    ax_thrust.set_ylabel("Thrust (kN)", color=_C_GREEN)
    ax_thrust.tick_params(axis="y", colors=_C_GREEN)
    ax_thrust.grid(True, linestyle=":", alpha=0.45)
    ax_ff = ax_thrust.twinx()
    ff_kgh = traj.fuel_flow * 3600.0
    l4 = ax_ff.plot(t_min, ff_kgh, color=_C_PURPLE, linestyle=":", linewidth=1.4, label="Fuel flow (kg/h)")
    ax_ff.set_ylabel("Fuel flow (kg/h)", color=_C_PURPLE)
    ax_ff.tick_params(axis="y", colors=_C_PURPLE)
    ax_thrust.legend(l3 + l4, [l.get_label() for l in (l3 + l4)], loc="upper right", fontsize=7.5, framealpha=0.92)

    l5 = ax_cfg.plot(t_min, flap, color=_C_BLUE, linewidth=1.9, label="Flap detent")
    ac = problem.aircraft
    if ac.detent_count > 0:
        max_det = max(1, int(math.ceil(float(np.max(flap)))) + 1)
        max_det = min(max_det, ac.detent_count - 1)
        ticks = list(range(0, max_det + 1))
        ax_cfg.set_yticks(ticks)
        ax_cfg.set_yticklabels([ac.flaps[i].name for i in ticks], fontsize=7.5)
    ax_cfg.set_ylabel("Flap detent", color=_C_BLUE)
    ax_cfg.tick_params(axis="y", colors=_C_BLUE)
    ax_cfg.set_xlabel("Elapsed time (min)")
    ax_cfg.set_xlim(-2.0, t_max + 3.5)
    ax_cfg.grid(True, linestyle=":", alpha=0.45)

    ax_gsb = ax_cfg.twinx()
    l6 = ax_gsb.plot(t_min, gear, color=_C_RED, linestyle="--", linewidth=1.6, label="Gear (0=UP, 1=DOWN)")
    l7 = ax_gsb.plot(t_min, sb, color=_C_GOLD, linestyle="-.", linewidth=1.6, label="Speedbrake (0–1)")
    ax_gsb.set_ylabel("Gear / Speedbrake", color=_C_GRAY)
    ax_gsb.set_ylim(-0.05, 1.15)
    ax_cfg.legend(l5 + l6 + l7, [l.get_label() for l in (l5 + l6 + l7)], loc="upper left", fontsize=7.5, framealpha=0.92)


def plot_lateral_map(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    title: str = "Lateral track, route corridor, and altitude",
    dpi: int = 150,
) -> Path:
    vmax = max(36000.0, float(np.max(traj.pressure_altitude / units.ft)))
    has_long_route = problem.route.length / units.nm > 120.0
    if has_long_route:
        fig, (ax_full, ax_zoom) = plt.subplots(
            1, 2, figsize=(12.2, 8.2), gridspec_kw={"width_ratios": [1.05, 1.0]}
        )
        _draw_lateral_overview(ax_full, problem, traj, profile, add_colorbar=True, fig=fig)
        ax_full.set_title("Full route (coloured by pressure altitude)", fontsize=10.5, fontweight="bold")
        _draw_terminal_zoom(ax_zoom, problem, traj, profile, vmax=vmax)
        ax_zoom.set_title("Terminal arrival & corridor zoom (final 75 NM)", fontsize=10.5, fontweight="bold")
        fig.suptitle(title, fontsize=12.5, fontweight="bold")
        fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    else:
        fig, ax = plt.subplots(figsize=(8.6, 7.6))
        _draw_lateral_overview(ax, problem, traj, profile, add_colorbar=True, fig=fig)
        ax.set_title(title, fontsize=11.5, fontweight="bold")
        fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_vertical_profile(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    title: str = "Vertical profile and altitude restrictions",
    dpi: int = 150,
) -> Path:
    fig, ax = plt.subplots(figsize=(10.5, 5.5))
    _draw_vertical_panel(ax, problem, traj, profile)
    ax.set_title(title, fontsize=11.5, fontweight="bold")
    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_speeds(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    title: str = "Speed profile (CAS, TAS, ground speed, Mach) and limits",
    dpi: int = 150,
) -> Path:
    fig, ax = plt.subplots(figsize=(10.5, 5.5))
    _draw_speeds_panel(ax, problem, traj, profile)
    ax.set_title(title, fontsize=11.5, fontweight="bold")
    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_time_distance(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    title: str = "Elapsed time vs along-track distance and crossings",
    dpi: int = 150,
) -> Path:
    fig, ax = plt.subplots(figsize=(10.0, 5.3))
    _draw_time_distance_panel(ax, problem, traj, profile)
    ax.set_title(title, fontsize=11.5, fontweight="bold")
    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_mass_thrust_config(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    title: str = "Mass, fuel burn, thrust, and configuration vs time",
    dpi: int = 150,
) -> Path:
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.2), sharex=True)
    _draw_mass_thrust_config_panels(axes[0], axes[1], axes[2], problem, traj)
    fig.suptitle(title, fontsize=12.0, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_4d_view(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    title: str = "4D trajectory view (lon, lat, pressure altitude coloured by elapsed time)",
    dpi: int = 150,
) -> Path:
    fig = plt.figure(figsize=(10.6, 7.6))
    ax = fig.add_subplot(111, projection="3d")

    lon = traj.lon_deg
    lat = traj.lat_deg
    alt_ft = traj.pressure_altitude / units.ft
    t_min = traj.t / 60.0

    ax.plot(lon, lat, np.zeros_like(alt_ft), color="#94a3b8", linestyle="--", linewidth=1.0, alpha=0.8)

    pts = np.column_stack([lon, lat, alt_ft]).reshape(-1, 1, 3)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc3d = Line3DCollection(segs, cmap="plasma", norm=plt.Normalize(vmin=0.0, vmax=max(1.0, float(t_min[-1]))))
    lc3d.set_array(0.5 * (t_min[:-1] + t_min[1:]))
    lc3d.set_linewidth(2.6)
    ax.add_collection3d(lc3d)

    kp = extract_key_points(problem, traj, profile)
    gate_fix = problem.route.legs[problem.gate.leg_index if problem.gate.leg_index >= 0 else -1].fix_ident
    pins: list[tuple[str, float, float, float, str, tuple[float, float, float]]] = [
        (problem.route.legs[0].fix_ident, float(lon[0]), float(lat[0]), float(alt_ft[0]), _C_BLUE, (0.0, -0.35, 1400.0)),
    ]
    if kp["toc"] is not None:
        pt = kp["toc"]
        pins.append(("TOC", pt["lon_deg"], pt["lat_deg"], pt["pressure_altitude"] / units.ft, _C_GREEN, (0.12, 0.0, 1400.0)))
    if kp["tod"] is not None:
        pt = kp["tod"]
        pins.append(("TOD", pt["lon_deg"], pt["lat_deg"], pt["pressure_altitude"] / units.ft, _C_ORANGE, (0.0, 0.15, 1600.0)))
    if kp["decel"] is not None:
        pt = kp["decel"]
        pins.append(("Decel", pt["lon_deg"], pt["lat_deg"], pt["pressure_altitude"] / units.ft, _C_RED, (-0.35, -0.35, 4200.0)))
    pins.append((gate_fix, float(lon[-1]), float(lat[-1]), float(alt_ft[-1]), "#111111", (0.18, 0.25, 1200.0)))

    for lbl, x, y, z, col, (dx, dy, dz) in pins:
        ax.plot([x, x], [y, y], [0.0, z], color=col, linestyle=":", linewidth=1.0, alpha=0.7)
        ax.scatter([x], [y], [z], color=col, s=36, edgecolors="black", linewidths=0.5)
        ax.text(x + dx, y + dy, z + dz, lbl, fontsize=8.2, fontweight="bold", color=col)

    ax.set_xlim(float(np.min(lon)) - 0.35, float(np.max(lon)) + 0.35)
    ax.set_ylim(float(np.min(lat)) - 0.45, float(np.max(lat)) + 0.45)
    ax.set_zlim(0.0, max(38500.0, float(np.max(alt_ft)) * 1.12))
    ax.set_xlabel("Longitude (°E)", labelpad=8)
    ax.set_ylabel("Latitude (°N)", labelpad=8)
    ax.set_zlabel("Pressure altitude (ft)", labelpad=8)
    ax.view_init(elev=22, azim=-62)
    ax.set_title(title, fontsize=11.5, fontweight="bold", pad=12)

    cb = fig.colorbar(lc3d, ax=ax, pad=0.08, shrink=0.72)
    cb.set_label("Elapsed time (min)")

    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_summary_sheet(
    problem: Problem,
    traj: Trajectory,
    out_path: str | Path,
    *,
    profile: ProfileParams | None = None,
    opt_result: OptimizationResult | None = None,
    title: str | None = None,
    dpi: int = 150,
) -> Path:
    fig = plt.figure(figsize=(16.0, 10.8))
    gs = GridSpec(2, 2, figure=fig, width_ratios=[0.95, 1.40], height_ratios=[1.0, 1.0], wspace=0.26, hspace=0.30)

    ax_lat = fig.add_subplot(gs[:, 0])
    ax_vert = fig.add_subplot(gs[0, 1])
    ax_spd = fig.add_subplot(gs[1, 1])

    _draw_lateral_overview(ax_lat, problem, traj, profile, add_colorbar=True, fig=fig)
    ax_lat.set_title("Lateral route, corridor & altitude", fontsize=10.5, fontweight="bold")

    _draw_vertical_panel(ax_vert, problem, traj, profile)
    ax_vert.set_title("Vertical profile & altitude restrictions (STD)", fontsize=10.5, fontweight="bold")

    _draw_speeds_panel(ax_spd, problem, traj, profile)
    ax_spd.set_title("Speeds (CAS, TAS, GS, Mach) & limits", fontsize=10.5, fontweight="bold")

    hdr = title or f"{problem.aircraft.name} — {problem.route.length / units.nm:.1f} NM"
    parts = [
        f"Air time: {traj.t_end / 60.0:.1f} min",
        f"Trip fuel: {traj.fuel_used:.1f} kg",
        f"Max alt: {float(np.max(traj.pressure_altitude)) / units.ft:.0f} ft STD",
    ]
    if profile is not None:
        parts.append(describe_profile(profile, problem))
    if opt_result is not None and opt_result.replay is not None:
        parts.append(
            f"Replay: {opt_result.replay.reason} "
            f"(Δt={opt_result.replay.max_crossing_time_error:.3f} s, Δfuel={opt_result.replay.fuel_error:.2f} kg)"
        )
    fig.suptitle(hdr, fontsize=13.5, fontweight="bold", y=0.985)
    fig.text(0.5, 0.945, "  |  ".join(parts), ha="center", va="top", fontsize=8.8, color="#222222")

    fig.subplots_adjust(left=0.06, right=0.94, top=0.90, bottom=0.06)
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=dpi)
    plt.close(fig)
    return p


def plot_trajectory_suite(
    problem: Problem,
    traj: Trajectory,
    out_dir: str | Path,
    *,
    profile: ProfileParams | None = None,
    opt_result: OptimizationResult | None = None,
    title_prefix: str = "",
    dpi: int = 150,
) -> dict[str, Path]:
    """Generate the complete 7-figure diagnostic suite in ``out_dir``."""
    root = Path(out_dir)
    root.mkdir(parents=True, exist_ok=True)
    pfx = f"{title_prefix}: " if title_prefix else ""

    return {
        "lateral_map": plot_lateral_map(
            problem, traj, root / "01_lateral_map.png", profile=profile, title=f"{pfx}Lateral map & corridor", dpi=dpi
        ),
        "vertical_profile": plot_vertical_profile(
            problem, traj, root / "02_vertical_profile.png", profile=profile, title=f"{pfx}Vertical profile & restrictions", dpi=dpi
        ),
        "speeds": plot_speeds(
            problem, traj, root / "03_speeds.png", profile=profile, title=f"{pfx}Speeds vs distance & placards", dpi=dpi
        ),
        "time_distance": plot_time_distance(
            problem, traj, root / "04_time_distance.png", profile=profile, title=f"{pfx}Time vs distance & crossings", dpi=dpi
        ),
        "mass_thrust_config": plot_mass_thrust_config(
            problem, traj, root / "05_mass_thrust_config.png", title=f"{pfx}Mass, fuel, thrust & configuration", dpi=dpi
        ),
        "view_4d": plot_4d_view(
            problem, traj, root / "06_4d_view.png", profile=profile, title=f"{pfx}4D trajectory (lon, lat, alt, time)", dpi=dpi
        ),
        "summary": plot_summary_sheet(
            problem, traj, root / "07_summary.png", profile=profile, opt_result=opt_result, title=title_prefix or None, dpi=dpi
        ),
    }


__all__ = [
    "extract_key_points",
    "plot_4d_view",
    "plot_lateral_map",
    "plot_mass_thrust_config",
    "plot_speeds",
    "plot_summary_sheet",
    "plot_time_distance",
    "plot_trajectory_suite",
    "plot_vertical_profile",
]
