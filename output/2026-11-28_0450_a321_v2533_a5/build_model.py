"""Generate the A321-231 package and compare it with published references."""

import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator, RegularGridInterpolator


BATCH = Path(__file__).resolve().parent
DATA = BATCH.parents[1] / "data" / "aircraft"
G, R, P0, T0 = 9.80665, 287.05287, 101325, 288.15
KT = 1852 / 3600
AREA, CD0, K = 122.6, .020, .041
WAVE = (.809, .134, 20)
ICAO_THRUST = 140560  # ICAO EEDB 3IA008, static emissions test rating
STATIC_CLIMB = 119880  # Use the certified max-continuous rating as a static proxy
LTO_THRUST = ICAO_THRUST * np.array([0, .07, .30, .85, 1])
LTO_FLOW = [.08, .1363, .3901, 1.1447, 1.426]
LTO = PchipInterpolator(LTO_THRUST, LTO_FLOW)
END_SLOPE = LTO.derivative()(ICAO_THRUST)


def isa(feet):
    height = feet * .3048
    temperature = T0 - .0065 * min(height, 11000)
    pressure = P0 * (temperature / T0)**(G / (R * .0065))
    return pressure * math.exp(-G * max(0, height - 11000) / (R * temperature)), temperature


def climb_thrust(feet, mach):
    return STATIC_CLIMB * (isa(feet)[0] / P0)**.86 * (1 - .47 * mach + .14 * mach**2)


def idle_thrust(feet, mach):
    return ICAO_THRUST * (isa(feet)[0] / P0) * (.07 - .055 * mach)


def inlet_pressure_ratio(feet, mach):
    return isa(feet)[0] / P0 * (1 + .2 * mach**2)**3.5


def static_corrected_flow(feet, mach, thrust):
    pressure_ratio = inlet_pressure_ratio(feet, mach)
    corrected = thrust / pressure_ratio
    fuel = LTO(min(ICAO_THRUST, corrected)) + END_SLOPE * max(0, corrected - ICAO_THRUST)
    return pressure_ratio * math.sqrt(isa(feet)[1] / T0 * (1 + .2 * mach**2)) * fuel


def condition(feet, tonnes, mach):
    pressure, temperature = isa(feet)
    qs = .7 * pressure * mach**2 * AREA
    cl = tonnes * 1000 * G / qs
    critical, slope, factor = WAVE
    drag = qs * (CD0 + K * cl**2 + factor * max(0, mach - critical + slope * cl)**4)
    return drag / 2, mach * math.sqrt(1.4 * R * temperature) / KT


def published_cruise(feet, tonnes, tas_kt):
    # Turgut et al. (2014), Table 2, A321 row. Total kg/h, altitude in ft.
    return -1067.277 - .024 * feet + 21.251 * tonnes + 7.706 * tas_kt


def flow_features(feet, mach, thrust):
    altitude = min(38000, max(26000, feet))
    corrected = min(ICAO_THRUST, max(20000, thrust / inlet_pressure_ratio(feet, mach)))
    return mach * np.array([1, (altitude - 32000) / 10000, math.log(corrected / 60000)])


def fit_flight_correction():
    features, targets = [], []
    for h in (26000, 32000, 38000):
        for mass in (60, 70, 78):
            # Keep the calibration within the published regression's TAS range.
            for mach in (.68, .70, .73):
                thrust, tas = condition(h, mass, mach)
                features.append(flow_features(h, mach, thrust))
                targets.append(math.log(published_cruise(h, mass, tas) /
                                        (7200 * static_corrected_flow(h, mach, thrust))))
    return np.linalg.lstsq(features, targets, rcond=None)[0]


def quantity(value, unit):
    return {"value": value, "unit": unit}


def axis(name, unit, values):
    return {"name": name, "unit": unit, "values": values}


def compact_json(model):
    content = json.dumps(model, indent=2, allow_nan=False)
    for key in ("max_climb_thrust", "idle_thrust", "fuel_flow"):
        table = model["engines"][key]
        values = table["values"]
        width = len(table["axes"][-1]["values"])
        expanded = json.dumps(values, indent=2).replace("\n", "\n      ")
        rows = [", ".join(map(str, values[i:i + width])) for i in range(0, len(values), width)]
        content = content.replace(expanded, "[\n        " + ",\n        ".join(rows) + "\n      ]")
    return content + "\n"


def main():
    # Share the A320 family's approximate actuator responses and configuration names.
    model = json.loads((DATA / "a320_cfm56_5b4p.json").read_text(encoding="utf-8"))
    model.update(id="A321-231-V2533-A5", name="Airbus A321-231 IAE V2533-A5", version="1.0.0",
                 airframe="A321-231 ceo, wingtip fences, basic 89 t weight variant, three fuel tanks",
                 engine_variant="2x IAE V2533-A5 (140.55 kN static takeoff each)",
                 provenance="Airbus geometry and approach reference, UK CAA A321 basic weights and limits, "
                            "and Hi Fly dry operating weight proxy. ICAO 3IA008 static fuel anchors with a "
                            "correction fitted to Turgut et al. A321 flight-data regression. OpenAP clean and "
                            "gear drag are estimates. Climb lapse, flight idle, other aerodynamics, buffet "
                            "and actuator dynamics are estimates. See docs/src/a321_v2533_a5.md.")
    model["geometry"] = {"wing_area": quantity(AREA, "m2"), "wing_span": quantity(34.10, "m")}
    model["mass"] = {key: quantity(value, "kg") for key, value in
                     dict(oew=50543, mzfw=71500, mlw=75500, mtow=89000, max_fuel=18960).items()}
    model["limits"]["max_operating_pressure_altitude"] = quantity(39100, "ft")
    aero = model["aerodynamics"]
    aero["cd_gear"] = .019
    aero["wave_drag"] = dict(zip(("mcrit_0", "mcrit_cl_slope", "factor"), WAVE))
    aero["flaps"][0].update(cd_min=CD0, k_induced=K)
    for detent, limit in zip(aero["flaps"][1:], (230, 215, 205, 195, 190)):
        detent["vfe"]["value"] = limit
    density = P0 / (R * T0)
    ratio = 1.23
    aero["flaps"][-1]["cl_max"] = round(2 * 75500 * G / (density * AREA * (140 * KT / ratio)**2), 4)

    coeff = fit_flight_correction()
    heights = [-2000, 0, 1500, 3000, *range(5000, 43001, 2000)]
    machs = [0, .05, .10, .15, .20, .25, .30, .35, .40, .45, .50, .55, .60,
             .64, .68, .72, .74, .76, .78, .80, .82, .85, .90]
    thrusts = sorted([0, 2000, 4000, 6000, 10000, 12000, 15000, 18000, 20000, 22000, 24000,
                      26000, 28000, 32000, 40000, 50000, 60000, 70000, 80000, 90000, 110000,
                      130000, 150000, *[round(t, 4) for t in LTO_THRUST[1:]]])
    axes = [axis("pressure_altitude", "ft", heights), axis("mach", "1", machs)]
    grid = [(h, m) for h in heights for m in machs]
    engines = model["engines"]
    engines["max_climb_thrust"] = {"axes": axes, "unit": "N",
                                    "values": [round(climb_thrust(h, m), 1) for h, m in grid]}
    engines["idle_thrust"] = {"axes": axes, "unit": "N", "values": [round(idle_thrust(h, m), 1) for h, m in grid]}
    fuel = [round(static_corrected_flow(h, m, t) * math.exp(flow_features(h, m, t) @ coeff), 6)
            for h, m in grid for t in thrusts]
    engines["fuel_flow"] = {"axes": axes + [axis("thrust_per_engine", "N", thrusts)], "unit": "kg/s", "values": fuel}

    flow = np.array(fuel).reshape(len(heights), len(machs), len(thrusts))
    assert np.all(np.diff(flow, axis=2) > 0)
    assert np.all(np.isfinite(flow))
    assert np.all(np.array(engines["max_climb_thrust"]["values"]) > engines["idle_thrust"]["values"])
    lookup = RegularGridInterpolator((heights, machs, thrusts), flow)
    lto = lookup([(0, 0, thrust) for thrust in LTO_THRUST[1:]])
    assert np.allclose(lto, LTO_FLOW[1:], atol=1e-6, rtol=0)
    print("ICAO static checks (kg/s per engine):", lto)
    speed = ratio * math.sqrt(2 * 75500 * G / (density * AREA * aero["flaps"][-1]["cl_max"])) / KT
    print(f"CONF FULL reference proxy at 75.5 t: {speed:.2f} kt")
    print(f"Estimated max-climb thrust at FL350/M.78: {climb_thrust(35000, .78) / 1000:.2f} kN/engine")
    print("Held-out checks against the flight-data regression (FL, mass t, Mach, reference kg/h, model kg/h):")
    errors = []
    for mass, mach in ((62, .70), (70, .74), (77, .76)):
        thrust, tas = condition(35000, mass, mach)
        reference = published_cruise(35000, mass, tas)
        computed = float(7200 * lookup([[35000, mach, thrust]])[0])
        errors.append(abs(computed / reference - 1))
        print(f"  350 {mass} {mach:.2f} {reference:.0f} {computed:.0f}")
    print(f"Mean absolute difference: {np.mean(errors):.2%}")
    (DATA / "a321_v2533_a5.json").write_text(compact_json(model), encoding="utf-8")


if __name__ == "__main__":
    main()
