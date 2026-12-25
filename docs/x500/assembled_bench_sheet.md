# X500 V2 + KV260 + Cube Orange+: bench sheet for the assembled drone (procedure §1–§4, §6)

Written 2026-12-24 by the plant-physics session, for the user. The procedure, `measurement_procedure.md`, has the full method; this sheet is the order of work, the checks stated in advance, and the tables to fill. All work is by the user. Props are **off** except in §4 (on, unpowered). The battery connector is unplugged and taped in §3–§4.

**Data folders:** `data/x500/<date>/00_config/`, `01_mass/`, `02_geometry/`, `03_com/`, `04_inertia/`, `06_kv260_power/`, each with a `NOTES.md`. Give photos and videos the section number in their name, e.g. `04_rear_t2.mp4`.

---

## Step 0. Finish the as-flown configuration (before §1, §3 and §4)

§1, §3 and §4 are valid only for the configuration they were measured in. **Anything added or moved later means repeating them.**

**Weigh each item on the 1 g scale before it goes on (§1.2)**, and write it in table 1b. This is easier than taking the drone apart afterwards.

| # | Item | On the drone? | Mass (g) |
|---|---|---|---|
| 1 | KV260 with heatsink and fan | yes (photo 12-24) | |
| 2 | XL4016 regulator, with its leads | ? | |
| 3 | Cube Orange+ with its carrier | yes (photo 12-24) | |
| 4 | Casing: tray (ABS), deck, 4 red 35 mm standoffs, brass standoffs, screws | yes | |
| 5 | Marker posts (5), with their 15 mm markers | posts yes, markers ? | |
| 6 | USB-UART adapter and the TELEM2 cable | ? | |
| 7 | KV260 power lead (regulator → barrel jack) | ? | |
| 8 | Flight battery: **the stand's 4S LiPo** (user, 12-24), with its strap | no | |
| 9 | 4 props, with nuts | no | |
| 10 | Cable ties and tape for the final routing | no | |
| 11 | GPS mast | **not flown** (user, 12-24): leave it off | — |

**Checks while finishing:**
- **XL4016 output, before the KV260 is plugged in:** the XL4016 is adjustable (1.25–36 V; datasheet in this folder). Set it to the KV260's 12 V with the battery or a 16.8 V supply on its input. Check the output with the multimeter, first with no load, then with a dummy load if you have one. **A wrong setting can destroy the KV260.**
- **The Cube's arrow points forward,** along the frame's forward axis. Otherwise set `SENS_BOARD_ROT` in QGC and note it.
- **Mark "forward" with tape** on the frame.
- **Markers:** at least 4, in an **asymmetric** layout, so Motive can't confuse the rigid body's orientation. They must be rigid with the frame and not hidden by props, KV260 or battery. Five posts on the deck is fine if their pattern has no mirror symmetry.
- **Cables:** nothing within reach of the props, including the loose ESC signal leads (the one labelled M4). Strain relief on TELEM2 and the power leads. The TELEM2 5 V pin stays open.
- **Battery:** the stand's 4S LiPo (the flight pack; user, 12-24), in its running position on the bottom rails, strapped. Write its capacity (label) and mass in table 1a. It is at storage voltage (15.25 V rest after 12-21), which is fine for §1–§4: the mass doesn't depend on the charge.

**Photos (`00_config/`):** top, front and side, with a ruler in view, once everything above is on.

---

## §2. Geometry. This can be done before step 0 is finished.

**Checks stated in advance:**
- **The two motor-to-motor diagonals agree within 3 mm.** The nominal value is 500 mm; PX4's Gazebo x500 uses 492 mm.
- So each motor is about 0.174–0.177 m from the centre along x and along y.

| | Value (mm) | Note |
|---|---|---|
| Diagonal M1–M2 (front-right to rear-left) | | |
| Diagonal M3–M4 (front-left to rear-right) | | |
| Neighbours, front pair / rear pair / left pair / right pair | / / / | |
| Each shaft's x, y from the frame centre: M1 / M2 / M3 / M4 | | FRD, PX4 quad-X numbering |
| Prop plane above the motor mounting plane (hub) | | |
| Prop radius (1045: 127 mm nominal), measured | | |
| `r_drone` = half the diagonal + the prop radius | | SITL used 380 mm |
| Box centres (x, y, z from the frame centre): KV260, XL4016, Cube, battery | | z positive downwards |

**The hardware record:** props 1045; motors 2216 KV920; ESCs CHAOS 20A BLHeli_S; ESC protocol (from QGC); battery cells and capacity.

---

## §1. Mass (after step 0)

**Checks stated in advance:**
- **The estimate is 2.1 kg** (the user's figure, 12-02).
- **Hover thrust per motor is m·g/4,** i.e. 525 g at 2.1 kg. On the stand that is about 1620 µs on the LiPo.
- **The heavier the drone, the harder T/W ≥ 2.0 gets:** it needs ≥ m/2 per motor at full throttle, i.e. 1 050 g at 2.1 kg or 1 150 g at 2.3 kg. The stand gives 732–737 g at 1800 µs; 1850–2000 µs is still to measure.
- **The parts plus the bare drone are within 10 g of `mass_takeoff`.**

**Table 1a, `mass_takeoff`** (complete, as flown, battery in; lift off the scale between readings):

| Reading 1 (g) | Reading 2 (g) | Reading 3 (g) | Mean (g) |
|---|---|---|---|
| | | | |

Battery used: cells ___, capacity ___ mAh, mass ___ g. **Repeat 1a for each pack that will fly.**

**Table 1b, the parts:** from the step 0 table, plus the bare drone (frame, motors, ESCs, power board, landing gear).
- **If the bare drone can't be weighed on its own,** compute it as `mass_takeoff` minus the parts, and say so in the NOTES.
- The 10 g check then doesn't apply, so weigh at least two assembly stages to cross-check.

---

## §3. Centre of mass (after §1)

**Checks stated in advance:**
- **Horizontal offset under 1 cm.** If it is larger, move the battery, then repeat §1 (1a only), §3 and the photos.
- **`com_z`:** the KV260, deck and Cube sit high, and the battery hangs below. Expect the CoM within a few cm of the motor plane. Record the sign as FRD: below the motor plane is positive.

| | Trial 1 | Trial 2 | Trial 3 | Mean |
|---|---|---|---|---|
| `com_x` (mm; rod parallel to y) | | | | |
| `com_y` (mm; rod parallel to x) | | | | |

**`com_z`:** two hangs, from one arm and from the opposite arm. Each needs a photo straight from the side with the plumb line and a ruler in view.

| | Hang 1 | Hang 2 | Value |
|---|---|---|---|
| `com_z` (mm, + below the motor plane) | | | |

---

## §4. Inertia, bifilar pendulum (after §3; props ON, unpowered, battery in and taped)

**Set-up:**
- the same rigid bar as on 11-27 (L was 1.29 m), if it is still available;
- d about 0.3–0.4 m, measured with calipers between the string centres;
- upper spacing = lower spacing;
- a slack safety tether, and nobody under the drone.

**Checks stated in advance:**
- **The reference plate first:** within 5 % of m(a² + b²)/12, or fix the set-up before hanging the drone.
- **The range to expect:**

| | Lower estimate (another X500, MDPI 2021, unscaled) | Upper estimate (the same, ×2.1/1.585) |
|---|---|---|
| Ixx | 0.0200 kg·m² | 0.0265 kg·m² |
| Iyy | 0.0186 kg·m² | 0.0247 kg·m² |
| Izz | 0.0279 kg·m² | 0.0369 kg·m² |

  - These are another drone's values: a sanity range, not a target. A result outside it is not wrong by itself, but check the set-up.
  - **Izz is the largest.** A value within ×3 of the old generic 1.2 kg·m² means the set-up is wrong.
  - Our tall stack puts mass above the frame, so Ixx and Iyy may come out nearer the upper estimate.
- **Three trials of 20 full periods per hang.** Start counting after 2–3 periods; use slow-motion video against a mark on the frame.
- **θ in every hang,** with its sign: + when the landing-gear side faces down. Lean under 2°; θ under 20°, otherwise use method B.

**The hangs, in this order:**
1. plate;
2. level (Izz);
3. rear, then front (Ixx, J_xz);
4. left, then right (Iyy, J_yz).

Fill in the CSV that `python3 app/x500/tools/bifilar.py --template` prints, one row per trial, into `04_inertia/bifilar.csv`. Columns: hang, m_kg, L_m, d_m, t20_s, theta_deg, props, plate_a_m, plate_b_m, note. The script gives Ixx, Iyy, Izz, J_xz and J_yz with 1σ.

**Photos:** each hang, with the axis mark, the strings and the plumb line visible.

---

## §6. KV260 power. Any time before the first flight, after the XL4016 check in step 0.

Power it through the flight XL4016 from the battery or a 16.8 V bench supply. Measure on the battery side, V and A; the INA228 stand electronics or the Fluke will do.

| State | V in | A in | P in (W) | V out (regulator) | A out | Note |
|---|---|---|---|---|---|---|
| Peak during boot | | | | | | |
| Booted, idle | | | | | | |
| Solver running continuously | | | | | | |

The regulator's efficiency = P out / P in, at idle and with the solver running.

---

## Also before flight (props off, user in QGC)
- **Actuators:** motor numbering and spin directions against PX4's quad-X diagram, using the motor test with props off.
- **The ESC protocol on the outputs in use.** The NMPC session's unverified belief: on the Cube Orange+, MAIN = PWM/OneShot via the IO co-processor, and DShot only on AUX.
- **ESC calibration, 1000–2000 µs.**
- **`SENS_BOARD_ROT`,** if the Cube isn't arrow-forward.

## After this sheet
- **The plant session** fills the `airframe` section of `app/x500/params/x500_measured.yaml`, every entry tagged, and checks:
  - the T/W verdict, from `mass_takeoff` and the stand's thrust_max;
  - the inertia, against a point-mass estimate from the §2 box positions (within about 20 %).
- **Then** the handoff to the X500 simulation agent, copying NMPC.
