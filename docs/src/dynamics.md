# dynamics

- State (`StateIndex`): lat, lon, h_ell, TAS, gamma, psi, mass, bank, thrust, flap, speedbrake, gear.
- `prepare_stage` runs once per stage. It computes weather, air data in every basis, ground velocity, the `A_W` projections, Earth-frame transport terms, available thrust, `n_stall` and `n_buffet`.
- `finish_stage`:
  - Computes `n_req` from the commanded gamma-dot and clips it to the command authority and C_Lmax.
  - The realized n drives C_L, drag, gamma-dot and psi-dot.
  - Spool lag, bank lag with a rate limit, fuel flow, actuator rates.
- `ModelOptions`: `earth_frame_terms` and `gravity_varies_with_height`. Turning both off gives the plan's flat fixtures.
