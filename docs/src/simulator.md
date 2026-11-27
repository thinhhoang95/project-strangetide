# simulator

- `simulate(problem, profile, settings)`: RK4 (event-aligned) or adaptive Dormand-Prince 5(4).
- Events:
  - scheduled: actuator detent and stop arrivals at exact times
  - state: route crossings, TOD, deceleration onset, climb and descent captures, configuration speed gates, fuel exhaustion, placard guards
  - localized by Illinois root finding on re-integrated sub-steps and fired in a fixed priority
- Configuration sequencing: speed permissions, spoiler-before-flap delay, gear.
- Speed persistence: crossing a procedure maximum speed keeps it active, with a `procedure.speed_persistence` margin.
- Drag management ("DRAG REQUIRED"):
  - `DragRequired` / `DragReleased` events compare two gradients. The first is the gradient needed to meet the next "at or below" restriction, including clean-configuration deceleration energy. The second is the clean idle gradient.
  - The band is 1.10x on, 0.95x off. The speedbrake also releases at level-off and for a conflicting flap selection.
- `InitialState::vertical_speed` defines the initial flight-path angle.
- Signed margins, each in its own unit and basis:
  - envelope: VMO/MMO/VFE/VLE/VLO, minimum speed, lift, buffet, buffet reserve, bank, load, ceiling, speed limit
  - corridor and speedbrake/flap overlap
  - leg altitude, speed and RTA; gate
  - fuel reserve and landing mass
- `replay`: independent integrator plus interior extremum search, with acceptance tolerances.
- `make_initial_state`: explicit diagnostics for impossible initial states. `format_utc` / `parse_utc`.
