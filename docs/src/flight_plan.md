# flight_plan

- `PlanLeg`: source id, ARINC path terminator, fix, fly-over flag, turn direction, RF centre, altitude/speed/RTA windows, corridor half-width.
- `AltitudeWindow` carries its datum (FL, QNH with setting, MSL, ellipsoidal) and the published text. `SpeedWindow` carries its basis.
- `TimeWindow`: seconds elapsed from the declared epoch.
