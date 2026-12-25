# Holybro X500: measurement procedure for the KV260 PSO-NMPC

**Purpose.** The values measured here replace the generic quadrotor constants that the solver currently uses (`hw/hls/source/include/models/hls_sniffbot.hpp`: m 2 kg, Ixx = Iyy 1.2 kg·m², Izz 2.3 kg·m², arm 0.25 m, kf 1, kM 0.2, a "+" motor layout). The NMPC-PSO overlay is then rebuilt for the X500. The same values set up the PX4 + Gazebo simulation.

**Control interface (decided 2026-11-23).** The NMPC runs on the KV260. It sends **position and velocity setpoints** to PX4 in Offboard mode. PX4's own position, velocity, attitude and rate loops fly the drone. So two things matter:
- the rigid body and propulsion (sections 2–5), which set up the simulation and the drone's limits;
- PX4's closed-loop response to setpoints (section 8), which is what the NMPC actually commands.

**Updated 2026-11-25 with the PX4 SITL study** (S0–S6, record in [`sitl_study_record.md`](sitl_study_record.md); mockup constants, not a measured X500). What changed here:
- **The NMPC's prediction model is now PX4's closed loop.** Since S5a/S5b, the controller's model is PX4's position cascade with its gains, plus a first-order acceleration lag (τ_xy, τ_z), with the **velocity setpoint** as the decision variable and the position setpoint as its integral. Section 8 is therefore the **identification and validation of that model** on the real drone, not only a step-response check.
- **The model is only good where it was identified.** In S5b, the NMPC tracked better only by sending 68–77 % of its setpoints above the speeds the model had been validated at (0.63 m/s), with twice the model error. The real X500 must be identified over the speeds the controller will use, up to about 1.2 m/s horizontally (section 8.3).
- **The baseline is B1, not B0** (S6). B0 is PX4 tracking the reference's position and velocity; B1 adds the reference's analytic acceleration as feed-forward. In SITL, B1 brought the 3-D RMSE from 0.42 to 0.18 m with no tuning. Any lab NMPC claim is made against B1 (section 8.5).
- **Braking distance** sets the fence and the speed limits. The SITL rule and constants are in section 11, to be replaced by the values measured in section 8.4.

**Where the results go.** Record every value in `app/x500/params/x500_measured.yaml` (template in section 12). Give each value a `source` tag: `measured`, `spec` (from a datasheet) or `placeholder`. Keep the raw data (photos, videos, logs, spreadsheets) in a dated folder, for example `data/x500/2026-11-xx/`, and name the files after the section numbers below.

---

## 0. Safety rules and the "as-flown" configuration

- **Props off** for every test except section 5, which uses a thrust stand, and the flights in sections 7–9. **Exception, section 4 (inertia):** the drone hangs unpowered with its props on, so the measured inertia is the as-flown one. The battery stays strapped in for its mass, with its connector unplugged and taped.
- **Flights** (sections 7–9): only in the netted arena, by a pilot with the RC kill switch in hand, and with a second person present. Agents never command the drone, the Pixhawk or the KV260.
- **LiPo handling:** charge in a LiPo bag, never below the storage voltage on the bench, and stop flights at the landing voltage you set in section 7.
- **The as-flown configuration.** Do sections 1–4 only after the final mounting of the KV260, its DC-DC regulator, the cables, the OptiTrack markers and the flight battery in its flight position. Photograph the drone from the top, front and side, with a ruler in the picture.
  - **If anything moves or is added later** (battery position, a different battery, the mount, the markers), repeat sections 1–4.
- **Body frame used in this document:** PX4's FRD (x forward, y right, z down), with the origin at the geometric centre of the frame (the centre of the four motor shafts, at the height of the motor mounting plane). Mark "forward" on the frame with tape. Motor numbering follows PX4's quad-X airframe (check it in QGroundControl → Actuators).

**Equipment**

| Item | Used in |
|---|---|
| Kitchen or postal scale, 1 g resolution, ≥ 5 kg | 1, 3 |
| Steel ruler, calipers, tape measure (1 mm) | 2, 3, 4 |
| Thin, non-stretch string (braided fishing line, 0.3–0.5 mm), two hooks, a rigid beam or door frame ≥ 1.5 m high | 4 |
| Phone that records slow-motion video (120 or 240 fps), or a stopwatch | 4 |
| A reference object with a known inertia (e.g. a uniform aluminium or wooden plate of about 0.4 × 0.3 m and 1–2 kg) | 4 |
| Thrust stand with thrust, torque and rpm (e.g. Tyto/RCbenchmark Series 1580/1585), a spare motor + prop + ESC of the same types, and a bench supply or the flight battery | 5 |
| Multimeter or a USB-C/DC power meter | 6 |
| QGroundControl, a microSD card in the Pixhawk with logging enabled | 7–9 |

---

## 1. Mass

1. Weigh the complete drone, as flown, with the battery: **`mass_takeoff`**. Weigh three times, lifting it off the scale in between, and record the mean.
2. Weigh each part separately: the flight battery, the KV260 with its heatsink and fan, the DC-DC regulator, the mount, and the marker set. Record each, for the payload budget.
3. Repeat for each battery you will fly with, and record the difference.

**Check:** the sum of the parts plus the bare drone is within 10 g of `mass_takeoff`.

## 2. Geometry

1. **Motor positions.** Measure each motor shaft's position from the frame centre in x and y. Measure the diagonals between opposite motor shafts, and the distance between neighbouring shafts. Record **`rotor_positions`** (x, y; m, FRD) and the spin direction of each motor (CW or CCW, from PX4's motor diagram).
   - **Check:** both diagonals agree within 3 mm; the nominal value is 500 mm, which puts each motor about 0.177 m from the frame centre along x and along y.
   - **The drone's radius, `r_drone`:** from the frame centre to the farthest prop tip (half the motor diagonal plus the prop radius). Used by the net rule in section 11; SITL used 0.38 m.
2. **Propeller plane height:** the vertical distance from the motor mounting plane to the propeller hub (z, m).
3. **Positions of the main payload items:** the KV260, the battery and the regulator, each as the centre of its box (x, y, z from the frame centre). These are used to check the CoM and inertia (sections 3–4) by estimate.
4. **Record the propeller type and size** (e.g. 1045), the motor type and kV (e.g. 2216 KV880), the ESC type and protocol (PWM, OneShot or DShot), and the battery's cell count and capacity.

## 3. Centre of mass (CoM)

**Horizontal position, x and y (balance method):**
1. Lay a round rod or the edge of a ruler on the table, parallel to the y axis.
2. Place the drone on it, landing gear removed or hanging free, and move it until it balances. Mark the balance line on the frame.
3. Measure the line's distance from the frame centre: **`com_x`**.
4. Repeat with the rod parallel to the x axis: **`com_y`**.
5. Do each three times.

**Vertical position, z (suspension method):**
1. Hang the drone from a string tied to one motor arm, near the motor.
2. Take a photo straight from the side, with a plumb line from the same hook in the picture. The CoM lies on the plumb line.
3. Repeat, hanging it from the opposite side or from the battery strap.
4. The two plumb lines cross at the CoM. Read its height from the photos, using a ruler in the picture as the scale: **`com_z`** (FRD, so a CoM below the motor plane is positive).

**Check:** the horizontal offset should be under 1 cm. If it is larger, move the battery to rebalance the drone and repeat sections 1–3. A large offset costs thrust margin and shows up as a steady tilt in hover.

## 4. Moments of inertia: bifilar pendulum

The drone hangs from two parallel strings of length L, a distance d apart, placed symmetrically about the CoM. Twist it by a small angle (under 10°) about the vertical axis through the CoM, release it, and time the oscillation period T. Then

  **I = m · g · d² · T² / (16 · π² · L)**

where m is the total suspended mass, g = 9.81 m/s², d is the distance between the strings, and L is the string length.

The formula assumes the CoM is midway between the strings. If it is offset along the line between them, use the general form I = m·g·a·b·T² / (4·π²·L), where a and b are the horizontal distances from the CoM to each string. For an offset under 1 cm (the section 3 check) and d ≥ 0.15 m, the difference is under 2 %.

**Set-up:**
- **Safety:**
  - no power: battery connector unplugged and taped;
  - the beam and hooks rated well above the hanging mass;
  - a slack safety tether that doesn't touch the drone while it oscillates;
  - nobody under the drone;
  - hold the drone before re-tying a string.
- **String length:** L ≈ 1.0–1.5 m; longer is better, because the roll and pitch periods are short (about 0.7 s at L = 0.93 m). Measure it from the hook to the attachment point on the drone. The upper spacing must equal the lower spacing, so that both strings hang vertical.
- **String spacing:** d ≈ 0.3–0.4 m. Place the strings symmetrically about the CoM, so the rotation axis passes through it (this is why section 3 comes first).
- Both strings exactly vertical and the same length. The drone should hang level; check it with a phone level app.
- **Timing:** start the oscillation gently, with no swinging, then time 20 full periods and divide by 20. Do three trials per axis. Slow-motion video, counting from a mark on the frame, is more accurate than a stopwatch.

**Validate the method first.** Hang the reference plate and compare its measured inertia with the computed value, I = m(a² + b²)/12 about the axis normal to the plate.
- **Pass:** within 5 %. If it isn't, check that the strings are vertical, L, and the timing before measuring the drone.

**The three axes:**
- **Izz (yaw):** hang the drone level, with the strings attached at two points on a line through the CoM (e.g. on the arms, or on a light bar fixed under the frame). Record whether the time is for 20 *full* periods, and whether the props were on. A result where either is unknown is repeated.
- **Ixx (roll) and Iyy (pitch): method A, hanging from a pair of arms** (added 2026-11-27; the default).
  - **The hangs:**
    - **Ixx:** two hangs, first from the two **rear** arms (nose down), then from the two **front** arms (nose up).
    - **Iyy:** two hangs, from the two **left** arms, then from the two **right** arms.
  - **Tie points:**
    - Mirror-image points on the arm tubes, the same distance inboard of the motor mounts. Never on the motor bells, the props or the wires.
    - Measure their spacing d with calipers. It is about 0.30–0.35 m on the 500 mm frame; don't assume 0.354 m. Set the upper points to the same spacing.
    - The strings must clear the props, the landing gear and the wires.
  - **Why it works:**
    - The drone pivots about the line through the two tie points until its CoM hangs straight below that line. So the twist axis, the vertical through the CoM, passes through the CoM by itself.
    - That axis lies in the body's x–z plane (y–z for Iyy). Because the CoM sits below the height of the tie points, it is tilted from the body axis by a small angle θ.
  - **Measure θ in every hang:** the angle between the marked body axis and the vertical, using a straightedge along the axis with a digital inclinometer, or a side photo with a plumb line and a ruler.
    - Check from a second view that the drone doesn't also lean sideways. If it leans more than 2°, the tie points aren't mirror images; re-tie them.
  - **Time it** as for Izz: twist under 10°, three trials of 20 periods, and compute I_hang with the formula above.
  - **Solve for Ixx and the product of inertia J_xz:**
    - Switching from the rear pair to the front pair reverses the sign of the J_xz term, so the two hangs give two equations, with Izz from the yaw test:
      - I_rear = Ixx·cos²θ_r + Izz·sin²θ_r + 2·J_xz·sinθ_r·cosθ_r
      - I_front = Ixx·cos²θ_f + Izz·sin²θ_f − 2·J_xz·sinθ_f·cosθ_f
    - **Solve the two equations exactly** (two linear equations in Ixx and J_xz).
    - **A hand check for Ixx, if θ_r and θ_f agree within 2°:** Ixx ≈ ((I_rear + I_front)/2 − Izz·sin²θ) / cos²θ with their mean θ. It was within 0.2 % in a test with a made-up drone.
    - **J_xz always comes from the exact solve.** The shortcut (I_rear − I_front)/(4·sinθ·cosθ) was 20 % off in the same test when the two angles differed by 1.4°.
    - **Iyy and J_yz** come from the left and right hangs in the same way.
    - **Why not a single hang:** one hang can't separate Ixx from J_xz. A payload hanging below the frame and off-centre in x makes J_xz non-zero, and at θ = 10° it can change one hang by a few percent.
  - **Practical points (added 2026-11-27, from the first hangs):**
    - **The top must not twist.** Hang the strings from a rigid bar fixed to a beam (lashed tight or clamped), never from a single strap or hook that can turn. Mark the bar at the spacing d.
    - **Strings, not webbing.** A 25 mm lashing strap is fine for fixing the bar or as a slack safety loop, not as the pendulum strings: its width makes d uncertain by about ±1 cm, and flat webbing resists twisting.
    - **Knots slide.** In a nose-down hang the arms rise at 45°, so a loop slides up the arm. Tie a clove hitch and push it out until it stops against the motor-mount clamp, the same on both arms, then add a wrap of tape. Measure d between the string centres at the knots.
    - **Sign of θ:** + when the landing-gear side faces slightly down (CoM below the tie points), − when the top side faces slightly down. Use the same rule in all four hangs.
    - **θ from a side photo:** camera at least 2 m away, level with the drone, looking along the tie line, with a plumb line from the bar in view. θ is the angle between the plumb line and the motor-mount plane, which appears as a line. Cross-check: tan θ = (height of the tie points above the CoM) / (horizontal distance from the tie line to the CoM), from section 3.
    - **The rocking mode:** the drone can rock about the tie line with a period near 0.9 s. Hold two opposite lower motor mounts, turn about the vertical, release both at once, and start counting after 2–3 periods. If it rocks or swings by more than about 1 cm, stop it and start again.
    - **Calculator:** `app/x500/tools/bifilar.py` reads one CSV row per trial and gives Izz, Ixx, J_xz, Iyy and J_yz with 1σ from the trial scatter and ±1° in θ (`--template` prints the CSV header).
  - **Uncertainty from θ:** ±1° in θ moves Ixx by about 0.7 % at θ = 10°, and by about 1.3 % at θ = 20° (taking Izz ≈ 2·Ixx).
  - **Switch to method B if:**
    - θ is over 20°;
    - the drone swings or rolls instead of twisting;
    - a sideways lean over 2° remains after re-tying;
    - or the three trials of a hang disagree by more than the reference-plate repeatability.
- **Ixx and Iyy: method B, the jig** (the fallback): fix the drone in a light rigid jig (e.g. a wooden or aluminium frame) so that its x axis (and then its y axis) is vertical, then hang the jig the same way.
  - **Jig correction:** measure the jig alone in the same way and subtract it: I_drone = I_total − I_jig. The m in the formula is the mass of whatever hangs: drone + jig for I_total, jig alone for I_jig.
  - Use the same d and L for both, and keep the jig light (under about 0.3 kg) and stiff. A heavy jig makes the subtraction magnify timing errors.
  - **CoM:** the drone's CoM must lie on the rotation axis. Adjust the jig until the drone hangs level in the jig.
- **Props:** measure with the props on (section 0 exception).
  - If they had to come off, say so in the record. Add their contribution from their measured masses and positions plus each prop's own inertia, and label the result "props-off + computed props". Four point masses alone, 4·m_prop·r², understate it.
  - About 12 g per prop at 0.25 m gives roughly 0.003 kg·m², a large share of Izz.
  - For Izz, check that the props don't turn on their bearings during the twist. The motors' magnetic detent normally holds them.

**Record:**
- **`inertia_diag`** [Ixx, Iyy, Izz] in kg·m², about the CoM, plus **J_xz** and **J_yz** from method A;
- one row per trial: axis, hang (rear, front, left, right or level), m, L, d, the 20-period time, T, θ, I_hang;
- props on or off, and the method (A or B) per axis;
- the mean, standard deviation and coefficient of variation of the three trials per hang;
- photos of each hang, with the marked axis, the strings and a plumb line visible.

**Plausibility:** a drone of this size and mass should give values of the order of 10⁻² kg·m², with Izz the largest. The current solver uses 1.2 kg·m², a generic value that is far too large for this frame. If your result is within a factor of 3 of the generic value, recheck the set-up.

**Optional cross-check:** estimate the inertia from the component masses and positions (section 2.3), treating motors and the battery as point masses and the KV260 as a box. The estimate and the measurement should agree within about 20 %.

**Used by:** the Gazebo model of the X500, and the offline held-tilt table (the solver's 12-state rotational model against the exact rigid body at 10°, 15° and 20° of held tilt). The table sets the tilt limit for the 12-state interface; 15° is provisional until it is repeated with these values.

## 5. Propulsion: thrust stand

Use a spare motor, prop and ESC of exactly the types on the drone. Run the ESC protocol the drone uses, with the prop in its flying orientation. Supply 16.8 V (a full 4S battery) and repeat at about 14.8 V (a half-empty 4S battery).

1. **Steady-state curve.** Step the throttle command from 0 to 100 % in 5 % steps, using 2.5 % steps between 30 and 60 %, where hover will be. Hold each step for 3 s and record the means over the last second of:
   - thrust (N);
   - torque (N·m);
   - rotor speed (rpm);
   - current (A);
   - voltage at the ESC input, under load (V).

   How current and voltage are measured on our stand, and up to which level, is in **5.5** below.
2. **Fits** (raw table in a spreadsheet):
   - **`kf`:** thrust = kf · ω², with ω in rad/s (rad/s = rpm · 2π/60);
   - **`km_over_kf`** (m): yaw torque = km_over_kf · thrust;
   - **`thrust_max_per_motor`** at 16.8 V and at 14.8 V;
   - **`omega_max`**;
   - the command → thrust curve, for PX4's `THR_MDL_FAC`, with the thrust normalized to its maximum.
3. **Motor time constant.** Command throttle steps 30 → 60 % and 60 → 30 %, five each, with the stand logging at its highest rate (≥ 100 Hz; rpm is best). Fit a first-order response to each, giving **`motor_tau_up`** and **`motor_tau_down`** (s).
4. **The hover operating point.** Hover thrust per motor = mass_takeoff · g / 4. Read the throttle and current needed for it from the curve. Record the thrust-to-weight ratio, 4 · thrust_max_per_motor / (mass_takeoff · g), at 14.8 V.
   - **Pass:** the ratio is at least 2.0. If it's lower, the KV260 payload is too heavy for safe control tests. Lighten the payload, or move to larger props or a 5S setup, before flying.
5. **Current and voltage on our stand: set-ups A and B.** The stand is an Arduino Uno with firmware `thrust_stand.ino` v3.4, an Adafruit INA228 board (on-board 15 mΩ shunt) and a Fluke 175. Wiring: `docs/x500/figures/thrust_stand_circuit.pdf`; grounds: `thrust_stand_grounding.pdf`.
   - **What is needed (agreed with the NMPC session, 2026-12-21):**
     - the current at every level up to 1800 µs, including hover, logged;
     - above 1800 µs, one current reading per level, only for the ESC margin (CHAOS 20A against about 16.4 A at 100 %, spec);
     - the ESC-input voltage under load at every level, and the resting voltage before each sweep.

     Nothing downstream needs a continuous current log above 10 A. No second INA228 or external shunt.
   - **ESC-input voltage, in both set-ups:**
     - solder jumper SJ1 on the INA228 board stays **open**, as shipped;
     - a thin sense wire runs from the board's VBUS screw (the middle one) to the ESC's + input, at the ESC end of its power lead, through 1 kΩ (≥ 0.5 W) at that end;
     - VBUS then reads the voltage the ESC actually gets, after the shunt, the Fluke and the leads. The 1 kΩ makes it 0.1 % low; `analyse_sweep.py --vbus-series-ohm 1000` corrects that.
     - The INA228 reads voltage to ±0.05 %, better than the Fluke. Compare the two once at rest, as a plausibility check only.
   - **Set-up A, sweeps up to 1800 µs (about 8 A):**
     - wiring: battery + → INA228 Vin+, then Vin− → Fluke 10 A jack, then Fluke COM → ESC +; battery − → ESC − directly;
     - limit `L1800`; log with `stand_log.py --shunt-mohm 15`;
     - analyse with `analyse_sweep.py --shunt-mohm 15 --vbus-series-ohm 1000`.
   - **Fluke check of the INA228 current:** manual holds at 1200–1800 µs. At each hold, enter the Fluke reading as a marker (key `m`, e.g. `fluke 5.31 A`).
     - Not during a sweep: any key stops the sweep.
     - The two should agree within the Fluke's ±(1.0 % + 3 counts) and the shunt's 1 %.
   - **Set-up B, single holds above 1800 µs:**
     - **Wiring:** battery + → Fluke 10 A jack, then COM → ESC +. Take the INA228's screw-terminal leads out of the current path: its shunt is rated 2 W and the terminal about 10 A. Its header and the VBUS sense wire stay connected, so the voltage is still logged.
     - **Each level:**
       1. raise the limit in stages (1850, 1900, 1950, 2000 µs);
       2. manual hold for 3 s;
       3. freeze the Fluke display with its HOLD button;
       4. ramped stop (SPACE);
       5. enter the marker, e.g. `fluke 14.2 A @1900`; the `@` names the level.
     - **The Fluke's rule above 10 A:** at most 30 s at up to 20 A, then at least 10 min off. Rest ≥ 10 min after each such reading.
     - **Leads:** short 14 AWG pigtails from XT60 to 4 mm banana plugs, not the probe leads held by hand. The meter stays outside the prop plane.
     - **A clamp meter that measures DC (Hall type),** if available, replaces the series meter above 10 A.
     - **Tags:** the current is `measured (Fluke, 1 trial)`, or `spec` if skipped. These holds also give thrust and rpm near full throttle (`thrust_max_per_motor`, `omega_max`), one trial each.
     - Log with `stand_log.py` without `--shunt-mohm`.
   - **"16.8 V" and "about 14.8 V":** a sweep is labelled by its **resting** ESC-input voltage before the run, which `analyse_sweep.py` prints with the resting voltage after it. The table gives the under-load voltage per level, so that is recorded too. Say this in each NOTES.md.
   - **Grounds:**
     - exactly one wire joins the battery/supply − to the logic ground: the ESC servo lead's ground;
     - no second wire from the battery − to the breadboard or the Uno;
     - leave the bench supply's earth terminal unconnected;
     - **bench check without the ESC:** one wire from the supply − to the Uno GND instead, removed before the ESC is connected.

**If no thrust stand is available:** take the hover throttle from the flight log (section 7) and the motor data from the manufacturer's published thrust table for the same motor, prop and voltage. Tag all of these values `spec`. The NMPC model then has larger uncertainty in kf and km_over_kf, so state that in any result.

## 6. KV260 power (bench, before flight)

Power the KV260 through the same DC-DC regulator from the flight battery (or a bench supply at 16.8 V). Measure the input current and voltage on the battery side:
1. booted, idle;
2. while the solver runs continuously (the board notebook's closed loop);
3. at peak, during boot.

**Record:** **`kv260_power_idle_W`**, **`kv260_power_solve_W`** and the peak, plus the regulator's own loss (compare its input and output). This also gives the energy figure that is missing from the paper.

## 7. Hover flight (Position mode, flown by the pilot)

**Prerequisite:** the OptiTrack stream fused by the EKF (section 10, items 1–7). Check in QGroundControl that the vehicle has a local position, and that Position mode is accepted, before arming.

**Before the flight, in QGroundControl:**
- Set `SDLOG_PROFILE` to include high-rate logging (the "high rate" and "estimator replay" bits).
- Set `SDLOG_MODE` to log from boot.
- Set the battery parameters (`BAT1_N_CELLS`, voltage empty and full) and choose the landing voltage.

**The flight:**
1. Take off.
2. Hover at 1.5 m for 60 s, hands off the sticks as far as possible.
3. Make one slow lap of the arena at about 0.5 m/s.
4. Land.

**Record from the log** (PX4 Flight Review, or `pyulog`):
- **hover thrust:** the `hover_thrust_estimate` topic, or the mean collective thrust in steady hover. This checks section 5.4.
- **vibration:** the accelerometer vibration metric and the raw accelerometer spectrum. Compare them with PX4's vibration-isolation guidance; the KV260 fan and mount are the new suspects. If the vibration is high, add damping before any NMPC flight.
- **voltage sag and current at hover**, and the hover time to the landing voltage. Plan runs to use at most 60 % of that time.

## 8. PX4's closed loop: steps, braking, identification and baselines (Offboard mode)

These are the dynamics the NMPC actually drives, so they matter most. You need the companion link (section 9) and an offboard setpoint script. The tests are run by you, never by an agent.
- The offboard script is written and tested in the PX4 SITL simulation first, with the same harness as the study (`app/x500/sitl/arena_node.py`: its `excite`, `b0` and `b1` modes).
- Use the same PX4 firmware and parameters as for the real flights.

### 8.1 Freeze the gains first

The identified model contains PX4's position and velocity gains, so it is valid only for the gains it was flown with.
1. Finish any PX4 tuning (rate, attitude, position) **before** sections 8.2–8.5.
2. Save a full parameter dump (QGroundControl → Parameters → Tools → Save to file). Record at least:
   - `MPC_XY_P`, `MPC_XY_VEL_P_ACC`, `MPC_XY_VEL_I_ACC`, `MPC_XY_VEL_D_ACC`;
   - `MPC_Z_P`, `MPC_Z_VEL_P_ACC`, `MPC_Z_VEL_I_ACC`, `MPC_Z_VEL_D_ACC`;
   - `MPC_TILTMAX_AIR`, `MPC_ACC_HOR_MAX`, `MPC_ACC_UP_MAX`, `MPC_ACC_DOWN_MAX`, `MPC_JERK_MAX`;
   - `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN`;
   - the `EKF2_*` values.
3. **If any of these changes later,** repeat sections 8.3–8.5.

### 8.2 Steps

1. **Position step:** 0.5 m in x, then y, then z. Three of each, from hover at 1.5 m, with 5 s between steps.
2. **Velocity step:** 0 → 0.5 m/s in x for 2 s, then back to 0 (position setpoint NaN, velocity only).

**Record:** rise time, overshoot and settling time for each step.

### 8.3 Identification and validation of the closed-loop model

**The model** (S5a; PX4 v1.17 `PositionControl.cpp`, per axis; check that the version on the Pixhawk has the same position and velocity loops):
- position loop v_tot = v_sp + K_p·(p_sp − p);
- velocity loop a_cmd = K_v·(v_tot − v) − K_d·a;
- lag ȧ = (sat(a_cmd) − a)/τ, with τ_xy for x and y and τ_z for z.

**It has 12 states** (p, v, a, p_sp) **and 3 inputs** (the velocity setpoint). The gains come from the parameter dump (8.1); **τ_xy and τ_z are the identified parameters.** For reference, SITL with the mockup gave τ_xy = 0.53 s, and τ_z hit its lower bound (0.02 s), so PX4's z cascade alone described the vertical response.

**The excitation** (as in SITL; the position setpoint is always the integral of the velocity setpoint):
- **Velocity steps:** in x and y, then in z, 2 s each with 3 s of rest.
- **Multi-sine:** 30 s, five frequencies per axis between 0.1 and 0.8 Hz, with a 2 s fade in and out.
- **Speeds, in stages:** first ±0.4 m/s horizontally and ±0.2 m/s vertically, as in SITL; then 0.8 m/s; then up to about 1.2 m/s horizontally and 0.3 m/s vertically.
  - **Why 1.2 m/s:** that's about the largest speed the NMPC asked for in SITL (1.13 m/s).
  - **Go to the next stage only** when the previous one stayed inside the safety envelope and the braking distance (8.4) allows it.
- **Envelope:** horizontal acceleration ≤ 1.73 m/s² (the 10° tilt used in SITL).
  - **Keep the fast legs in the middle of the arena,** heading along its long axis.
  - **Near the fence,** the outward speed must stay below the limit from section 11.

**Data split, decided before fitting:**
- **Identification flights:** the excitation above (at least three, with different multi-sine phases).
- **Held-out validation flights:** B0 flights of section 8.5, never used in the fit.

**Validation rule (proposed, as in S5a):** over the 1.25 s horizon (25 steps of 50 ms), the predicted position at the horizon end is within **5 cm median and 10 cm at the 90th percentile** of the measured one, on every validation reference.
- **The S5a model passed with only 3–5 mm to spare,** because of a systematic 4.4 cm along-track lag from the velocity integrator it leaves out. If the real drone fails on that lag, adding the integrator is a model change: validate it on **new** held-out flights.

**Record:**
- τ_xy and τ_z;
- the validation median and p90 per reference;
- **the validated speed range:** the largest horizontal and vertical speeds in the identification data. The NMPC's setpoint bounds must stay inside it, as a **magnitude** bound on the horizontal velocity, not a per-axis box. The per-axis box of ±0.8 m/s in S5b allowed 1.13 m/s.
- the logs and the fit script's version.

### 8.4 Stopping distance

Fly straight through the middle of the arena, away from the nets, at a steady 0.25, 0.5 and 1.0 m/s, then 1.2 m/s if the earlier results allow it. Command a hold at a marked point, and record the overshoot past it and the time to the peak.
- **Do the same vertically:** a steady climb and descent at 0.2 and 0.3 m/s, then a hold.

**Record:** the overshoot per unit speed, **k_b = overshoot / speed**, horizontally and vertically.
- **SITL mockup values, for comparison only:** horizontal 0.92 s (linear in speed, peak after about 1.7 s); vertical 0.21 s. The real X500 is more agile than the mockup, so expect less.
- These set the fence and speed limits in section 11.

### 8.5 Baselines B0 and B1

**The references:** the ones the NMPC will fly, with a **ramped start from rest**.
- In SITL, the references jumped to 0.63 m/s at t = 0. That start set every controller's peak error (0.51–0.55 m at 1.3–1.5 s for B1 and the NMPC).
- **Start with** a 1.5 m circle at 0.3 m/s at 1.5 m height (the first NMPC flights of section 11), then the full reference.

**Flights:**
- **B0:** position and velocity setpoints from the analytic reference, acceleration NaN.
- **B1:** the same, plus the reference's analytic acceleration in the acceleration field. **Check in the log** that `vehicle_local_position_setpoint` shows the feed-forward.
- **At least five runs of each** per reference, interleaved (B0, B1, B0, …) in one session, for the run-to-run spread.

**Record:**
- 3-D RMSE per run, and its range per baseline;
- the cross-track and along-track error;
- the peak error and when it occurs.

**B1 is the baseline** for any NMPC claim. The B0 runs are also the held-out validation set of section 8.3.

## 9. Companion link: KV260 ↔ Pixhawk 6C

**The flight controller is a Holybro Pixhawk 6C** (FMUv6C, PX4 target `px4_fmu-v6c`; it replaced the Pixhawk 4, user, 2026-11-26). It has no Ethernet, so the link is serial on **TELEM2**, using the uXRCE-DDS client in PX4 1.14 or newer.
- **The cable:** a 3.3 V USB-UART adapter on the KV260, wired TX↔RX crossed and GND. Never connect the 5 V pin. TELEM2 on the 6C has RTS/CTS; wire them too if the adapter has them. Check the pin order against Holybro's 6C TELEM2 pinout.
- **Not the USB-C port.** PX4 does not offer USB as a uXRCE-DDS port (`UXRCE_DDS_CFG`). A KV260 on USB also makes PX4 see "USB connected", which blocks or warns at arming, and the port re-enumerates whenever the Pixhawk reboots. The USB-C port stays for QGroundControl on the bench.
- **Not the debug port** (10-pin JST, Pixhawk Debug Full). It carries the PX4 system console and SWD, which are needed for bench debugging.
- **Parameters:** `UXRCE_DDS_CFG` = TELEM2, `SER_TEL2_BAUD` = 921600, `UXRCE_DDS_DOM_ID` = 0 (equal to `ROS_DOMAIN_ID` on the KV260), time sync on. No MAVLink instance on TELEM2 (`MAV_1_CONFIG` ≠ TELEM2).

1. **Firmware.** Record the PX4 version on the Pixhawk (QGroundControl → Vehicle Setup → Summary). Use the same version as the SITL simulation; the `px4_msgs` definitions must match. Upgrade if it is older than 1.14 (the link only exists in 1.14 and newer). PX4 1.12 used a different link (microRTPS), which the simulation will not use.
2. **Link settings.** Record:
   - the port and `UXRCE_DDS_CFG`;
   - the baud rate (`SER_TEL2_BAUD`, e.g. 921600);
   - the cable;
   - which UART on the KV260.
3. **Link quality.** Measure the message rates received on the KV260 (`ros2 topic hz` on `/fmu/out/vehicle_odometry`) and the time-sync offset and round-trip time the agent reports. Run 5 min on the bench with the props off.

## 10. OptiTrack

**The arena:** 7 m × 8 m, with protective nets on the sides and a ceiling net at 5 m.

1. **Calibration.** Record the Motive version, the wanding result (mean 3D error) and the date. Set the ground plane with the calibration square at the arena centre, which becomes the origin.
2. **Tracked volume at flying heights.** Carry the drone by hand around the planned path at 0.5, 1.5 and 2.5 m. Record lost frames per height, and mark any zones with dropouts.
3. **Rigid body:**
   - **marker set:** at least 4 markers in an asymmetric layout, mounted where the props, the KV260 and the battery can't hide them, and rigid with the frame;
   - **reference point:** set it to the CoM if Motive allows; otherwise measure its offset to the CoM (section 3);
   - **yaw zero:** place the drone with its forward axis along the arena's x axis (a taped line on the floor) and record the yaw Motive reports.
4. **Axes and frames.** Record Motive's up axis (Y-up by default, Z-up selectable) and the streaming frame. Write down the mapping to PX4's local NED frame (x north/forward, y east/right, z down) and to the NMPC's frame.
   - **Check:** move the drone by hand 1 m along each arena axis, and rotate it +90° in yaw, while watching PX4's `vehicle_visual_odometry` and `vehicle_local_position`. The signs and directions must match. A wrong sign here is the most common cause of crashes in a first mocap flight.
5. **Rate and noise.** Record the frame rate (e.g. 120 Hz). Leave the drone still on the floor for 60 s and record the standard deviation of x, y, z and yaw.
6. **Latency and dropouts.**
   - Motive's reported system latency.
   - The end-to-end latency to the Pixhawk: tune PX4's `EKF2_EV_DELAY` from a log with fast hand-held motion (the delay that minimises the vision innovations; PX4's EV documentation describes how).
   - Over 5 min, the dropout rate and the longest gap.
7. **Fusion settings.** Record `EKF2_EV_CTRL`, `EKF2_HGT_REF` (vision), `EKF2_GPS_CTRL` (off indoors), `EKF2_EV_NOISE_MD` and the EV noise values. Record the ROS 2 bridge used, for example mocap4r2, VRPN or NatNet → `/fmu/in/vehicle_visual_odometry`.

## 11. Safety envelope (agree it with your supervisor)

Proposals; your decision:
- **Geofence:** 1.0 m inside the side nets, giving a usable 5 × 6 m. Height 0.5–3.0 m; the ceiling net is at 5 m. In PX4, set the geofence parameters with the "Land" action, and set the maximum altitude.
- **Kill switch** on the RC, tested before each session. The RC can override Offboard at any time.
- **Loss of the offboard link** (`COM_OBL_RC_ACT`) and **loss of mocap** (the EKF falls back): hold position, then land.
- **Ground-station link** (found in SITL on 2026-11-23): the stock X500 airframe sets `NAV_DLL_ACT` = 2. With that setting the drone refuses to arm without a ground-station link, and on link loss it switches to Return mode.
  - Indoors, Return mode climbs to `RTL_RETURN_ALT` (tens of metres by default) above the 5 m net.
  - **Proposal:** keep QGroundControl connected during flights, and set `NAV_DLL_ACT` = 3 (Land).
  - If Return mode can be triggered any other way, also set `RTL_RETURN_ALT` and `RTL_DESCEND_ALT` below the net. Check every failsafe action parameter for Return mode.
- **Settings from the simulation are not lab settings.** On the real Pixhawk, check each of these failsafe actions for the PX4 version actually flashed: Offboard loss, RC loss, data-link loss, estimator or mocap loss, and battery. Every action must be safe below the ceiling net, and none may depend on a working KV260.
- **Braking distance against the nets** (learned in SITL on 2026-11-24): five runs crossed the geofence at 1.1–2.2 m/s. They hit the nets, bounced, tumbled and did not land. A hold or Land from a hover works; a hold from speed needs room.
  - **The rule used in SITL, per face:** trip when x + k_b·max(v_out, 0) + m ≥ x_net − r_drone.
    - v_out is the outward speed;
    - k_b is the stopping distance per unit speed (section 8.4);
    - m = 0.10 m is a margin;
    - r_drone is the drone's radius including the props. It was 0.38 m in SITL; measure it on the X500 (section 2).
  - **What it means for the fence:** with the fence 1.0 m inside the nets, the room is 1.0 − 0.38 − 0.10 = 0.52 m. The largest outward speed at the fence is then 0.52 m / k_b: **0.57 m/s with the SITL mockup's 0.92 s.** Recompute it with the measured k_b.
  - **Then either** cap the speed (`MPC_XY_VEL_MAX`, and the offboard setpoints) so the stopping distance fits, **or** move the fence inward.
  - **Also check** whether the PX4 version on the drone can trigger the geofence predictively (a `GF_PREDICT`-type parameter), and how it predicts.
  - **The floor counts too.** In SITL, a reference starting at 1.0 m left a floor margin of 0.52 m. The NMPC, which had no cost on vertical speed, dipped at 0.10 m/s at the start and came within 0.40 m of the trip. Keep the lowest reference point well above the fence floor. **The lab NMPC needs a cost on the vertical velocity or its increments** (S5b, S6).
- **Stale or lost mocap:** the drone lands or disarms and does **not** re-arm by itself. Test this props-off, by stopping the OptiTrack stream.
- **People and procedures** (from the GPT-6 review, 2026-11-23):
  - a dedicated safety pilot on the RC, and a separate spotter;
  - an independent way to disarm the motors, tested before each session (RC kill switch, plus a second method you agree on);
  - a written checklist for arming, take-off and landing;
  - props-off checks before the first offboard flight of each session: motor order and direction, then setpoint direction (+x, +y, +yaw move the way expected);
  - a written safety plan for this drone, agreed with your supervisor, before any offboard flight.
- **The first NMPC flights:** at 0.3 m/s, with a 1.5 m circle at 1.5 m height, before the full reference. **Only after:**
  - the closed-loop model has passed validation on held-out flights (section 8.3);
  - the NMPC's horizontal velocity setpoint is bounded in magnitude inside the validated speed range;
  - it has a cost on vertical velocity;
  - the reference ramps up from rest;
  - and B1 has been flown on the same reference (section 8.5).

## 12. Results file: `app/x500/params/x500_measured.yaml`

```yaml
# Holybro X500 + KV260, as flown. Each entry: value, unit, source (measured|spec|placeholder), date, note.
meta:
  configuration_photos: data/x500/2026-11-xx/0_config/
  px4_version: {value: null, source: placeholder}          # section 9
  px4_params_file: {value: null}                            # section 8
airframe:
  mass_takeoff: {value: null, unit: kg, source: placeholder}            # 1
  battery: {cells: 4, capacity_mAh: null, mass: null}                   # 1, 2
  payload_items: []      # [{name, mass, position_xyz}]                 # 1, 2
  com_offset: {value: [null, null, null], unit: m, frame: FRD_from_frame_centre}   # 3
  inertia_diag: {value: [null, null, null], unit: kg m^2, about: CoM}   # 4
  rotor_positions: {value: [[null, null, null], [null, null, null], [null, null, null], [null, null, null]], unit: m, frame: FRD_from_CoM, order: PX4_quad_x}  # 2
  rotor_directions: {value: [null, null, null, null], note: "+1 = CCW from above"}  # 2
propulsion:
  motor: null      # type, kV
  prop: null       # size, pitch
  esc_protocol: null
  kf: {value: null, unit: N/(rad/s)^2}                  # 5.2
  km_over_kf: {value: null, unit: m}                    # 5.2
  omega_max: {value: null, unit: rad/s}                 # 5.2
  thrust_max_per_motor: {value_16v8: null, value_14v8: null, unit: N}   # 5.2
  motor_tau_up: {value: null, unit: s}                  # 5.3
  motor_tau_down: {value: null, unit: s}                # 5.3
  thrust_curve_file: null                               # 5.1 raw table
  thrust_to_weight_14v8: {value: null}                  # 5.4
flight:
  hover_thrust_normalized: {value: null}                # 7
  hover_time_to_landing_voltage: {value: null, unit: s} # 7
  vibration_ok: {value: null, note: ""}                 # 7
  setpoint_response:                                     # 8.2
    pos_step_rise_time: {x: null, y: null, z: null, unit: s}
    pos_step_overshoot: {x: null, y: null, z: null, unit: m}
    vel_step_rise_time: {value: null, unit: s}
px4_closed_loop:                                         # 8.1, 8.3 (SITL mockup values in notes only)
  gains_params_file: null                                # 8.1, the frozen dump
  tau_xy: {value: null, unit: s, note: "SITL mockup 0.53"}
  tau_z: {value: null, unit: s, note: "SITL mockup at lower bound 0.02"}
  validated_speed_xy: {value: null, unit: m/s, note: "SITL 0.63; target about 1.2"}
  validated_speed_z: {value: null, unit: m/s, note: "SITL 0.2"}
  validation_horizon_error: {median: null, p90: null, unit: m, horizon_s: 1.25, rule: "<= 0.05 / <= 0.10"}
  identification_logs: []
  validation_logs: []
braking:                                                 # 8.4
  k_b_xy: {value: null, unit: s, note: "SITL mockup 0.92"}
  k_b_z: {value: null, unit: s, note: "SITL mockup 0.21"}
  r_drone: {value: null, unit: m, note: "incl. props; SITL 0.38"}
  max_outward_speed_at_fence: {value: null, unit: m/s, note: "(geofence_margin - r_drone - 0.10) / k_b_xy"}
baselines:                                               # 8.5, per reference
  - reference: null      # e.g. "circle r 1.5 m, 0.3 m/s, z 1.5 m, ramped start"
    b0_rmse: {runs: [], unit: m}
    b1_rmse: {runs: [], unit: m}
    b1_feedforward_in_log: null
link:
  port: TELEM2
  baud: null
  odometry_rate_hz: null
  rtt_ms: null
kv260_power: {idle_W: null, solve_W: null, peak_W: null, regulator_efficiency: null}   # 6
mocap:
  motive_version: null
  calibration_error_mm: null
  rate_hz: null
  noise_std: {x: null, y: null, z: null, yaw: null, unit: [m, m, m, rad]}
  latency_motive_ms: null
  ekf2_ev_delay_ms: null
  dropout_rate: null
  longest_gap_ms: null
  rigid_body_ref_to_com: {value: [null, null, null], unit: m}
  yaw_offset: {value: null, unit: rad}
  axis_mapping: null      # e.g. "Motive Y-up -> ENU: x=X, y=-Z, z=Y"
arena:
  size: {value: [7.0, 8.0], unit: m, source: measured}
  net_height: {value: 5.0, unit: m, source: measured}
  geofence_margin: {value: 1.0, unit: m, source: placeholder}
  max_altitude: {value: 3.0, unit: m, source: placeholder}
```

## Order of work

1. **Bench, no flight:** sections 1–4 and 6, then 5 (thrust stand). These alone let the NMPC model be rebuilt and the simulation switched from the generic constants to the X500.
2. **Mocap set-up, before any flight:** section 10, items 1–7 (hand-held, props off), with the mocap stream fused by PX4's EKF. Indoors there is no GPS, so without this PX4 has no position and refuses Position mode (corrected 2026-11-26). For 10.6, tune `EKF2_EV_DELAY` from fast hand-held motion now, and re-check it in the first flight log.
3. **Flights:** sections 7 → 9 → 8, in that order. Section 8 needs the offboard script that has been tested in SITL.
   - **Within section 8:** 8.1 (freeze the gains) → 8.2 → 8.4 at low speeds → 8.3 stage by stage, extending 8.4 to each new speed before flying it → 8.5.
4. **Offline, after the flights:** fit and validate the closed-loop model (8.3), recompute the fence speed limit (section 11), and rebuild the held-tilt table with the measured inertia (section 4).
