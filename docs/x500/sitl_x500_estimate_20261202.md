# X500 estimate in PX4 SITL: E1 and E2 (2026-12-02/03)

**What this is:** the first SITL runs with an X500-like airframe instead of the sniff-drone mockup (which had ~50× the X500's inertia). SITL only: PX4 v1.17.0 + Gazebo Harmonic, the 7 × 8 m arena with nets. No hardware was commanded. Code and logs are uncommitted, in worktree `agent-a7f53c7be12d59b73`.

## The vehicle (`app/x500/params/x500_est.yaml`)

| Quantity | Value | Source |
|---|---|---|
| Mass | 2.1 kg | user (whole quadrotor, approx.) |
| Ixx, Iyy, Izz | 0.02654, 0.02469, 0.03694 kg·m² | MDPI *Aerospace* 2021, 8(11), 355, Holybro X500 at 1.585 kg: roll 0.020027, pitch 0.018636 (Table 4, physical pendulum), yaw 0.02788 (Table 5, bifilar), each × 2.1/1.585 |
| Motor, prop | Holybro 2216 KV880, 1045 | user |
| kf, km/kf, ω_max | 8.549e-6 N/(rad/s)², 0.016 m, 1000 rad/s | PX4's gz `x500` model (no published thrust table found for this motor) |
| Max thrust per motor, T/W, hover | 8.55 N, 1.66, 0.60 | derived |
| Motor lag up/down, rotor drag | 12.5/25 ms, 8.06e-5 | PX4's gz `x500` model |
| Rotor layout | Quad X, ±0.174 m (0.49 m diagonal) | PX4's `x500_base` |
| PX4 gains | stock; rate gains ×1.60/1.49/1.21 (roll/pitch/yaw) for the inertia | generator |

- **The inertia is an upper estimate.** Scaling by mass assumes the extra 0.515 kg is spread like the MDPI vehicle's mass; the KV260 sits near the centre. The lower bound is the unscaled MDPI values (`x500_estlo.yaml`).
- **The paper's numbers check out:** they recompute from its Table 3/5 inputs to within 0.1 %. The paper has no motor, propeller or arm data.
- **The propulsion is the weakest entry.** A thrust-stand test of the 2216 KV880 + 1045 on 4S would replace kf, ω_max and km.

**Code changes:**
- `gen_drone_model.py` reads per-vehicle airframe IDs and rotor drag from the YAML; the mockup's generated files are byte-identical.
- The arena scripts take `MODEL`.
- `flight_tests.py` takes the hover thrust from PX4. It had the mockup's 0.24 hard-coded, which made the first E1 attempt fall in body-rate mode.

## E1: flight tests (hover, rate doublets, 0.5 m steps, velocity step, 2 m circle)

| | `x500_est` | `x500_estlo` | PX4 stock `x500` |
|---|---|---|---|
| Outcome | complete | complete | complete |
| Hover RMS (3-D) | 3.1 cm | 2.9 cm | 4.2 cm |
| Step overshoot, max | 10.8 % | 8.4 % | 8.3 % |
| Step rise 10–90 % (x/y) | 1.08–1.23 s | 1.12–1.22 s | 1.16–1.30 s |
| Circle RMS | 9.3 cm | 9.3 cm | 9.9 cm |
| Rate doublet rise to 90 % | 80 ms | 80 ms | 110–150 ms |
| Max body rate after the doublet | ~1.0 rad/s | ~1.0 rad/s | 0.2–0.3 rad/s |

- **The estimate flies like PX4's stock X500.** The inertia bracket makes almost no difference.
- **The rate gains are somewhat hot:** they give larger post-doublet rate excursions than stock. Retune once thrust data exists.
- **The S1 step rule** ("no oscillation") **fails for all three,** stock included: it counts 1 cm crossings. It was set for the mockup and is not applied here.
- **The open-loop plant check fails** by design: its reference model has no rotor drag.

## E2: arena, B0 and B1, R1 and R2, seeds 1–5 (`app/x500/analyze_e2.py`)

20 of 20 runs valid, 0 net contacts, 0 Offboard losses. Seeds agree within 2 mm.

| Arm, ref | 3-D RMSE | RMSE t ≥ 5 s | Cross / along RMS | Along mean | Max tilt | Min fence margin | Mockup S6 RMSE (t ≥ 5 s) |
|---|---|---|---|---|---|---|---|
| B0 R1 | 133 mm | 119 mm | 120 / 57 mm | −21 mm | 5.9° | 0.38 m | 424 (427) mm |
| B0 R2 | 133 mm | 119 mm | 120 / 57 mm | −21 mm | 5.9° | 0.38 m | 423 (427) mm |
| B1 R1 | **75 mm** | **48 mm** | 39 / 64 mm | −44 mm | 5.9° | 0.47 m | 176 (144) mm |
| B1 R2 | **75 mm** | **48 mm** | 39 / 64 mm | −44 mm | 5.9° | 0.47 m | 175 (143) mm |

- **B1 − B0, paired by seed:** −58 mm on both references, all in cross-track (−81 mm). On the mockup it was −248 mm.
- **The peak error, ~325 mm, comes at 0.9 s in every run:** the start transient, with the reference starting at 0.63 m/s from rest.
- **Meaning:** on an X500-like airframe PX4's own loops track the arena circle 3× (B0) to 2.3× (B1) better than on the mockup. B1 is still the baseline to beat; the margin an NMPC can gain shrinks accordingly.

## Travelled path vs reference (figures, 2026-12-03)

Made offline from the logs by `app/x500/plot_paths_est.py` (no new Gazebo runs). Each figure has a CSV of every plotted path beside the PNG in `~/nmpc_sim/logs/x500_sitl/figures/`; the PNGs are copied into `docs/x500/figures/`.

**E1 circle** ([x500_est_e1_circle.png](figures/x500_est_e1_circle.png)): one lap of the 2 m circle at 0.5 m/s, then a hold at the end point.
- **The signal is PX4's position estimate (EKF2) against the setpoints**, the same signal the E1 table used. Gazebo truth was not used: the stock run logged none (0 samples). In the est/estlo runs, the estimate and the time-aligned truth differ by about 3 cm RMS over the whole flight.
- **The three vehicles' paths overlap.** RMS is 93 / 93 / 99 mm (est / estlo / stock), the same as the table.
- **The error peaks at about 220–250 mm twice:** at 0.8 s, when the setpoint starts moving from rest, and at the end of the lap, when it stops. In between it stays at 40–110 mm.
- **The path runs slightly outside the setpoint circle** for all three.

**E2 arena, R1 and R2** ([R1](figures/x500_est_e2_paths_R1.png), [R2](figures/x500_est_e2_paths_R2.png)):
- **What the figures show:**
  - the top view with the nets and the geofence, and a zoom on the start;
  - the height error;
  - the 3-D, cross-track and along-track error over time for all five seeds (seed 1 bold);
  - the paths are Gazebo ground truth of `x500_est_mocap` (the model was checked in each run's `px4.log`);
  - the mockup's S6 seed-1 runs are drawn for context.
- **Steady state, after 10 s (seed 1; R1 and R2 agree within 3 mm):**

  | | Mean cross-track (+ = outside) | Mean along-track (− = behind) |
  |---|---|---|
  | B0, X500 estimate | +119 mm | −11 mm |
  | B1, X500 estimate | +28 mm | −36 mm |
  | B0, mockup S6 | +417 mm | −15 mm |
  | B1, mockup S6 | +117 mm | +7 mm |

- **B0 flies a circle about 12 cm wider than the reference.** B1's feed-forward pulls it in to about 3 cm outside, but it lags about 3.5 cm further behind.
- **The start transient:** the drone first lags about 320 mm behind the reference, which starts at 0.63 m/s from rest. The peak comes at 0.9 s in every run, and the error settles in about 5 s (B1) to 7 s (B0).
- **Height:**
  - It starts 15–19 mm low; after 10 s it stays within 1.5 mm.
  - R2's helix (0.98 → 2.50 m) is tracked as closely as R1's constant 1.5 m.
- **Run metadata:** the `label` string inside `arena.json` and `flight.json` is the mockup's hard-coded text (in `sitl/arena_node.py` and `sitl/flight_tests.py`). It is wrong for these runs; the folder name and `px4.log` identify the vehicle.

## Open

1. **NMPC on this airframe:** needs PX4's closed loop re-identified (S5a protocol: the 0.53 s τ_xy was the mockup's). The PX4CL model constants are compiled into `hw/hls/source` (`models/hls_px4cl.hpp`), so a new model point needs a decision on HLS edits.
2. **Propulsion:** a thrust-stand table for the 2216 KV880 + 1045.
3. **Rate gains:** retune against the thrust data.
4. **The supervisor's braking constant** (0.92 s) is the mockup's. It is conservative here, and nothing tripped.
