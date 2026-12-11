# X500: real-link and lab plan, from HIL in SITL to a first NMPC flight

**Status:** plan (2026-12-06). Desk work and offline analysis of existing SITL logs only. **Nothing in it is approved.** Each lab step needs its own go from the user.

**Who does what:** the user runs every lab step. Agents never command the drone, the Pixhawk 6C, the TELEM2 link or the KV260.

**Brief:** `.copilot/chats/2026-12-06-claude-to-claude-x500-go-rule-v2-real-link.md`, section 3.

**Builds on:**
- `docs/x500/measurement_procedure.md` (main checkout): mass and inertia, OptiTrack set-up, the identification flights (§8), the companion link (§9), OptiTrack (§10) and the safety envelope (§11). This plan refers to it and does not repeat it.
- The HIL W8 + C3N block (`.copilot/chats/2026-12-06-claude-x500-reply-hil-w8-c3n.md`).

**Label:** plan. The numbers below come from SITL, HIL in SITL, or the 2026-11-26/27 bench link tests (props off). None of them is a flight result.

---

## 1. Where the node runs

**In HIL** (2026-12-05/06):
- the node (`arena_node.py`: N2b starting state, reference, plan sequencing, supervisor, 50 Hz setpoint stream) ran on the PC, inside the SITL container;
- the solver ran in the KV260's PL behind `px4cl_server.py`, over a wired TCP link: 0 missed ticks in 16 000, RTT p99 23.2 ms.

**In flight** the KV260 is the drone's payload. The uXRCE-DDS agent runs on it, connected to the 6C on TELEM2.

### 1.1 The two options
| | **(P) Node on the PC** | **(K) Node on the KV260** |
|---|---|---|
| **What runs where** | PC: node, supervisor, reference, OptiTrack bridge. KV260: uXRCE-DDS agent, `px4cl_server.py` (PL). Wi-Fi between them carries DDS topics (state down, setpoints up) and the solve requests | KV260: agent, node, supervisor, `px4cl_server.py` (node → server over 127.0.0.1). PC: OptiTrack (Motive) and its bridge, QGroundControl, logging. Wi-Fi carries only mocap → PX4 (`vehicle_visual_odometry`) and monitoring |
| **Clocks** | Two maps: PX4 → KV260 (agent timesync) and KV260 → PC (chrony or PTP over Wi-Fi). Both errors enter t_apply − t_meas | One map: PX4 → KV260 (agent timesync). The node uses the KV260 clock |
| **Wireless in the loop** | Yes, twice per tick (state down, setpoint up), plus the solve request if the server stays on the KV260 | No. Only mocap → EKF2 crosses Wi-Fi, and EKF2 tolerates delay (`EKF2_EV_DELAY`) and short dropouts |
| **Compute** | PC: N2b propagation 0.86 ms median, 1.2 ms max (N2) | A53 (4 × 1.33 GHz): unmeasured. Estimate 5–10 × the PC for this Python, so about 4–12 ms per tick. **Must be measured (HIL-K, §1.3)** |
| **Failure modes and supervisor action** | Wi-Fi delay spike or loss → stale state or a late setpoint: plan held, then 3 consecutive misses → hold and land (as HIL). **A Wi-Fi outage also cuts the supervisor off from the vehicle,** so the safety net is PX4's offboard-loss action (`COM_OBL_RC_ACT`) and the pilot | Node or server crash, or overload on the A53 → stream stops → PX4's offboard-loss action, the pilot. Late solve → plan held, 3 misses → hold and land. **Mocap Wi-Fi loss → EKF2 vision timeout → PX4 failsafe** (§11 of the procedure), independent of the node |
| **What has to be built** | Clock sync KV260 ↔ PC with logging; Wi-Fi latency and loss measurement; DDS over Wi-Fi tuning (discovery, QoS) | The node on ROS 2 Humble (the KV260 image has Humble, the agent v2.4.3 and `px4_msgs` release/1.17 at 86d8239, from the 2026-11-26 link test); a node launcher outside the SITL container; the node ↔ server path on localhost; per-tick timing logs |

### 1.2 Recommendation: (K)
1. **One clock map instead of two,** and no wireless hop inside the 50 ms loop. The delay budget (§2) has little room even without Wi-Fi.
2. **The supervisor sits on the vehicle,** so its stale-state checks see what the controller sees.
3. **The solver stays local:** the server's compute time on the board was 20.5 / 20.8 / 21.4 ms (median / p99 / max) in HIL. In (K) it is not stacked on a network RTT.
4. **The risk is the A53's Python time,** which is unmeasured. HIL-K (§1.3) measures it before anything else is built on (K).
   - If the node does not fit, the fallback is (K) with the N2b propagation in C (it is a 12-state RK4, about 20 steps). That is a small rewrite, not a different architecture.

**The user decides.**

### 1.3 HIL-K (outline; not run, not approved)
- **Set-up:**
  - **PC:** Gazebo SITL with `x500_est`, PX4 SITL, the uXRCE-DDS agent, the Gazebo clock bridge, the truth and mocap nodes, as in HIL.
  - **KV260:** `arena_node.py` (C3N: `--weights 8 --ref-start --state-est n2b`, `--remote 127.0.0.1:5760 --remote-model px4cl_x500_est_h0_W8_axis`) and `px4cl_server.py` on overlay-px4cl-w8.
  - **Between them:** DDS over the wired Ethernet (same `ROS_DOMAIN_ID`; `/clock` from the PC, so sim time stays one clock).
- **Measure:**
  - the node's per-tick CPU time on the A53, N2b propagation included, from `time.thread_time()` per tick, logged;
  - its RAM (RSS);
  - missed and held ticks;
  - the PL time.
- **What it must show:**
  - C3N **"matches"** this block's HIL C3N (|median paired difference| ≤ 1 cm per reference, the same seeds, n = 10 per reference);
  - zero missed deadlines;
  - p99 node CPU time small against the margin of §2.
- **Board image check** (desk, then the user):
  - `ros2` Humble, `rclpy`, `px4_msgs` (present for the link test) and `numpy` (present: PYNQ);
  - the node's own modules (`state_est.py`, `px4cl_model.py`, `planner_cl.py`, `plan_sequencer`, `hil_link.py`, `supervisor.py`, `references.py`) are pure Python plus numpy;
  - SciPy is not needed by the node at run time (to be confirmed by an import scan).
  - Anything missing is installed by the user (sudo).
  - The node runs outside the PYNQ virtual environment. The server keeps running in it, under sudo, as now.
- **Effort:** a launcher script for the board, a timing log in the node, a stage script. About a day of desk work plus one HIL session (~1 h of Gazebo).

---

## 2. Clock map and delay budget

**The chain:**
- **In SITL,** t_apply = t_meas + charged delay. The charge is drawn from the board's measured solve times (median 26.35 ms) plus a 4 ms host → PX4 placeholder, about 30.4 ms in total.
- **On the vehicle,** t_apply − t_meas must cover:
  - the state's way down (PX4 → agent → node);
  - the node's work (N2b, sequencing);
  - the solve;
  - the setpoint's way up (node → agent → PX4).
- **The deadline:** the plan must be in force at PX4 by t_apply, and at the latest before the next tick (Ts = 50 ms).

| Interval | Measured value, source | How to measure on the vehicle | Enters t_apply − t_meas |
|---|---|---|---|
| PX4 `timestamp_sample` → agent receive (TELEM2, 921 600 baud) | Median 5.0 ms (CP2102 adapter, 2026-11-27); 7.7 ms median, 11.3 ms p99 (FT232R, 2026-11-26); 300 s props-off bench tests; ± a few ms of timesync bias | Node log per message: receive time (KV260 clock) − `timestamp_sample` (mapped by timesync), over a 5 min hover | Yes (down) |
| Timesync error and drift (PX4 ↔ KV260) | RTT median 4.2 ms, p99 8.7 ms; drift −19 ppm; the sync error grew 1.8 ms over 300 s (2026-11-26) | Agent's timesync log; the node logs the agent-reported offset per tick | Yes: its error adds to every mapped stamp |
| Agent → node (K: same host) | Unmeasured; expected < 1 ms (local DDS) | Node log: DDS receive − agent forward time (agent debug log) | Yes (down) |
| Agent → node (P: Wi-Fi) | Unmeasured. Wi-Fi typically several ms median with tens of ms tails; to be measured | As above, plus the KV260 ↔ PC clock offset (chrony log) | Yes (down) |
| KV260 ↔ PC clock (P only) | Unmeasured | chrony or PTP statistics, logged | Yes (P) |
| Node work (N2b propagation, sequencing) | PC: 0.86 ms median, 1.2 ms max (N2b only); A53 unmeasured | HIL-K per-tick `thread_time` | Yes |
| Solve (K: node → server on localhost → PL → back) | Server compute 20.5 / 20.8 / 21.4 ms, PL 18.7 / 18.8 / 19.0 ms (HIL, 16 000 ticks); plus localhost TCP < 1 ms (expected) | Node log per tick: send → reply (monotonic) | Yes |
| Solve (P: over Wi-Fi to the KV260) | Wired: RTT 22.1 / 23.2 / 23.9 ms. Wi-Fi: unmeasured | As above, over Wi-Fi | Yes |
| Node send → PX4 effect (setpoint up) | Unmeasured | **Node send → PX4 receive (step 4, without arming; 2026-12-10):** PX4 v1.17's client replaces an incoming timestamp of 0 with its receive time (`hrt_absolute_time()`). The C++ node's `--dry` mode sends 0 and carries a sequence number in `offboard_control_mode` (modulo 16, in flags PX4 ignores while `position` is set), so each ULog sample of that topic (10 Hz, default profile; only the DDS input publishes it) is matched to its send. `trajectory_setpoint` is not usable outside Offboard, because PX4's flight-mode manager publishes it too. Tool: `analyze_step4.py`; procedure: `step4_procedure.md`. **In flight** (a non-zero timestamp from the node, translated by timesync): the first ULog `vehicle_local_position_setpoint` whose content matches each new setpoint, against the node's send time mapped through timesync | Yes (up) |
| The setpoint in force on [t_e, t_apply] | Exact in SITL (the node's send log is what PX4 used, sim time) | Compare the node's send log with the ULog `trajectory_setpoint` sequence (gaps, reordering, the time each took effect) | Yes: N2b propagates with these setpoints; a wrong one biases the state |

**Deadline margin at p99** (Ts = 50 ms; lower bounds where an item is unmeasured):
- **(K):** 11.3 (down) + ~1 (agent → node) + node work (unmeasured; 4–12 estimated) + 20.8 (solve) + up (unmeasured; take the down-link's 11.3 as a guess).
  - That is about **48–56 ms at p99.** It exceeds SITL's charged 30.4 ms, and it is at or above the 50 ms tick.
  - **So:**
    - (i) the charged delay must be re-derived from the measured chain, not kept at 30.4 ms;
    - (ii) the A53 node time decides whether the p99 chain fits inside Ts at all;
    - (iii) the TELEM2 one-way times at p99 matter as much as the solve.
- **(P):** the same plus two Wi-Fi traversals and the KV260 ↔ PC clock error, which is **above 50 ms at p99** with any realistic Wi-Fi tail. One more reason for (K).

**Correction (2026-12-06, from the delay-stress block's chain breakdown, `analyze_dstress.py predict`):** the (K) sum above undercounts the chain.
- **What it left out: the age of the newest odometry sample when a tick starts.**
  - At 100 Hz the newest sample is up to one period (10 ms) old before it is even sent, and the tick falls at an arbitrary phase.
  - Measured in SITL: 8 ms median, 16 ms p99 nominally. With the link's downlink delay added: **16 ms median, 24 ms p99**, where the sum above counted 11.3 + 1 = 12.3 ms at p99.
- **What it underestimated: the solve.** The sum used the server's compute time (20.8 ms p99). A node that calls the server pays the round trip: HIL W8 measured 23.2 ms p99 over the cable. In (K) on localhost it should lie between the two.
- **Replayed chain** (age + 12 ms node + HIL round trip + an uplink equal to the downlink): **54 ms median, 66 ms p99, 72 ms max.**
- **Consequence for (K):** at p99 the chain is longer than the 50 ms tick. Its components still fit in a tick: node + solve + uplink ≤ 50 ms from the tick's start, because the sample age is spent before the tick begins. So the plan reaches PX4 before the next tick starts. The SITL charge must still be re-derived from the measured chain (§6.2).
- **Labels:** the downlink is measured (bench, props off); the node time is HIL-K's to measure; the uplink is a guess.

**What the node logs per tick, so that offsets and drift show in the analysis:**
- **Every PX4 message received:** t_receive (node clock), `timestamp`, `timestamp_sample`, and the agent's timesync offset at that time.
- **Every solve:** t_meas, t_apply, the send and reply times, the server's compute and PL times, held or missed.
- **Every setpoint sent:** the send time and its content. The ULog's `vehicle_local_position_setpoint` shows when PX4's controller used it, which closes the loop offline.
- **Per second:** the timesync offset and RTT reported by the agent. In (P), also chrony's offset and its estimated error.
- **The supervisor's staleness timers** (§4).

---

## 3. Offline now: N2b under the real link's sampling (done; `app/x500/rl_sampling.py` → `rl_sampling.json`)

**Set-up:**
- **Estimator:** N2b as fixed for N1 (`state_est.py`, L_px4 = 10 ms), evaluated with N2's measure: the 0.5 s prediction error with the sent setpoints, steady ticks (t ≥ 5 s).
- **Buffers:** **causal**, i.e. only samples stamped at or before t_meas, as a live node has them.
- **Variants:**
  - SITL's sampling: ax/ay logged at 125 Hz, odometry at 100 Hz;
  - the link pattern: ax/ay thinned to alternating gaps, odometry thinned to 99.6 Hz;
  - the link pattern plus 1 % and 5 % random ax/ay drops (RNG seed 2026).
- **SITL's 8 ms logging grid makes the 10/30 ms pattern 16/32 ms (≈ 42 Hz),** slightly coarser than the real 50 Hz. So the test is conservative.
- `vehicle_local_position` was extracted from the 40 C3N ULogs with the PX4 image's `ulog2csv` (offline, existing image).

### 3.1 Results (`rl_sampling.json`)
| Ticks | Variant | 0.5 s prediction RMS | Starting-a RMS |
|---|---|---|---|
| N2's T1 ticks (10 runs, 3 370 steady ticks) | N2 offline / SITL causal | **20.5 mm** / 20.5 | 33.0 / 33.0 mm/s² |
| | link pattern | 22.0 (+7.7 %) | 49.6 |
| | + 1 % drops | 22.1 (+7.9 %) | 50.2 |
| | + 5 % drops | **22.3 (+8.8 %)** | 52.5 |
| N1 SIL C3N (20 runs, 6 740 ticks) | SITL causal → link + 5 % drops | 12.4 → 13.8 mm (+11.6 %) | 27.2 → 41.2 |
| HIL W8 C3N (20 runs, 6 740 ticks) | SITL causal → link + 5 % drops | 11.3 → 12.6 mm (+11.8 %) | 25.4 → 38.2 |

**Reading:** the real sampling does **not** erase a meaningful part of N2b's gain.
- **On N2's ticks:** N2b recovered 17.6 mm of S0's 38.1 mm. With the link pattern and 5 % drops it recovers 15.8 mm, which is **90 % of the gain.**
- **The starting-a error:** it grows by about 50 % (33 → 50 mm/s²), but stays far below the node estimate's 179–266 mm/s².
- **Drops cost little next to the pattern:** 5 % drops add about 0.3 mm. The spacing of the ax/ay samples matters more than occasional losses.
- **For the staleness limit of §4:** ax/ay age at the ticks of the 20 HIL C3N runs, under the thinned pattern:
  - without drops: median 8 ms, max 24 ms;
  - with 5 % drops: median 8 ms, p99 40 ms, max 72 ms; above 60 ms on 0.09 % of ticks.
  - So **a 60 ms limit would trigger now and then; 80 ms is the proposal.** The fallback to the node estimate on those ticks is cheap.

**Not covered here:**
- the timesync error between PX4 and the node clock (§2), which shifts every stamp;
- delays beyond SITL's.
- Both need the real-link logs (step 4 of §7).

---

## 4. Topic plan and bandwidth on TELEM2

**The link:** 921 600 baud, 8N1, about 92 kB/s per direction (full duplex).

**Message sizes:** the `px4_msgs` 1.17 field sizes, plus about 20 B of XRCE and serial framing per message (header, stream id, CRC). These are estimates; verify them with the agent's statistics or a byte count on the UART during the HIL-K or bench session.

| Direction | Topic | Rate | Bytes / msg (est.) | kB/s (est.) | QoS (PX4 default) |
|---|---|---|---|---|---|
| Down | `/fmu/out/vehicle_odometry` (p, q, v, ω, variances) | 100 Hz (measured 99.6 Hz) | ~130 | ~13 | best effort |
| Down | `/fmu/out/vehicle_local_position` (ax/ay for N2b; x, y, z, vx, vy, vz, …) | 50 Hz (measured, 10/30 ms gaps) | ~190 | ~9.5 | best effort |
| Down | `/fmu/out/vehicle_status`, `failsafe_flags`, timesync | ~1–5 Hz | ~100–300 | ~1 | best effort |
| **Down total** | | | | **~24 (≈ 26 % of the link)** | |
| Up | `/fmu/in/trajectory_setpoint` (p, v, a, yaw) | 50 Hz | ~85 | ~4.3 | best effort |
| Up | `/fmu/in/offboard_control_mode` | 50 Hz (≥ 2 Hz required) | ~35 | ~1.8 | best effort |
| Up | `/fmu/in/vehicle_visual_odometry` (OptiTrack → EKF2), if it rides the same link | 50–100 Hz | ~130 | ~6.5–13 | best effort |
| **Up total** | | | | **~13–19 (≈ 14–21 %)** | |

**The node's tolerance to gaps** (best effort: losses are silent):
- **Buffers:**
  - the odometry history holds the last 100 samples (1 s at 100 Hz);
  - the ax/ay buffer holds the last second of `vehicle_local_position`;
  - N2b interpolates p, v at t_meas − 10 ms and uses the last ax/ay at or before t_meas.
- **Staleness limits** (proposed, not yet in the node):
  - odometry older than 30 ms at a tick: hold the previous plan and count a miss;
  - ax/ay older than 80 ms: N2b falls back to the node estimate for that tick (counted, as `n2b_fallback` already is). §3.1 shows ages up to 72 ms (0.09 % of ticks above 60 ms) under the link pattern with 5 % drops;
  - either stale for more than 3 ticks: the supervisor holds and lands, as for 3 missed ticks.
- **Mocap:** EKF2 handles vision dropouts by its own timeout (procedure §10, §11). The node does not use mocap directly.
- **What §3 says about gaps:** the 50 Hz pattern costs about 8–12 % of the 0.5 s prediction RMS, and 5 % drops add little (§3.1).

---

## 5. The real vehicle's model point

**Why:** everything so far runs against `x500_est`, an estimate:
- mass 2.1 kg (user);
- inertia from MDPI Aerospace 2021 8(11) 355, scaled;
- PX4's gz x500 propulsion.

**The real X500 needs its own PX4CL point before any NMPC flight,** identified as `x500_est_h0` was: τ_xy, v_valid_xy and the other constants in `app/x500/params/px4cl_points/`.

### 5.1 The flights (procedure §8; the user flies, Offboard, inside the 7 × 8 m arena)
- **Gains frozen first** (§8.1), parameter dump saved.
- **Excitation:** the H0 profile `excite_hi` from `arena_node.py`, ramped velocity pulses through the centre then a 30 s multi-sine. It reaches 0.8 m/s in x, 1.0 m/s in y, 1.2 m/s diagonally and 0.3 m/s in z, with 0.6 m/s² ramps. It is checked offline for a fence margin ≥ 0.5 m and a predicted tilt ≤ 8° by `check_excite_hi.py`.
  - **Staged:** first scaled to ±0.4 m/s horizontally and ±0.2 m/s vertically, then 0.8 m/s, then the full profile (§8.3).
  - Go to the next stage only inside the envelope, with the measured stopping distance (§8.4) allowing it.
- **Repeats:** 3 identification flights with different multi-sine phases (seeds 201–203, as H0), 1 held-out excitation flight (seed 204) for the validated-speed check, plus at least 5 B0 flights per reference for validation (§8.5). Each flight is about 1.5–2 min.
- **Also:** position and velocity steps (§8.2) and the stopping distance (§8.4). They are needed for the fence rule, and the steps also serve L_px4 (§6).
- **Safety envelope** (procedure §11, the user's and the supervisor's decision):
  - PX4 geofence 1.0 m inside the nets (Land action), height 0.5–3.0 m;
  - the NMPC supervisor's tilt stop at 10°; `MPC_TILTMAX_AIR` set to match or tighter;
  - RC override of Offboard at any time; the RC kill switch, tested before each session;
  - offboard-loss and mocap-loss actions: hold, then land;
  - `NAV_DLL_ACT` = 3 (Land), `RTL_*` below the net.

### 5.2 What the fitting tools need
`ident_px4cl.py` (S5a/H0) reads SITL logs:
- `odom.npz`: PX4's estimate, with `timestamp_sample`;
- `stream.npz`: the setpoints the node sent;
- Gazebo truth: for validation only, through `analyze_*`.

**For the vehicle, add loaders for:**
- **The ULog:**
  - `vehicle_local_position` and `vehicle_odometry` (p, v, a with `timestamp_sample`);
  - `trajectory_setpoint` (the setpoints PX4 received; its stamp is the sender's, translated by timesync);
  - `vehicle_local_position_setpoint` (what the position controller used).
  - The same `ulog2csv` extraction as S.
- **OptiTrack** (the Motive CSV or the bridge's ROS 2 bag), as the "truth" for validation. It is not used in the fit, as Gazebo truth was not.
  - Mapping into the arena frame (procedure §10.4).
  - Time-aligned to PX4 through the visual-odometry stream, if PX4's logger records it: `vehicle_visual_odometry` carries the mocap samples with stamps translated to PX4's clock. Check the logger profile (`SDLOG_PROFILE`) and add the topic if needed. That avoids a separate PC ↔ PX4 clock map for the analysis.

**The fit itself is unchanged:**
- τ_xy, τ_z, a_xy_max over 1.25 s windows;
- the validation rule (median ≤ 5 cm, p90 ≤ 10 cm on R1 and R2, held-out B0 flights);
- the validated-speed bins and the per-axis box = v_valid_xy / √2.

### 5.3 How the user's inertia measurements enter
1. **The results file:** `app/x500/params/x500_measured.yaml` (procedure §12), holding mass, geometry, CoM, bifilar inertia and the thrust stand.
2. **A measured Gazebo X500:** `gen_drone_model.py` from that file, as `x500_est.yaml` was built (airframe IDs as for 4094–4097).
   - Re-run E1 (hover), E2 (B0/B1) and the H0 identification in SITL on it. That gives a SITL τ_xy and v_valid_xy for the measured airframe.
3. **The flight identification (§5.1) should then confirm:**
   - τ_xy within the SITL-measured airframe's value ± its window spread;
   - the validated speed ≥ the references' needs (0.63 m/s, with the NMPC's peaks up to about 1.1 m/s in SITL);
   - no systematic along-track bias beyond the S5a/H0 level (4.4 cm).
   - A mismatch means the propulsion or the gains differ from SITL's. The flight values win, and the SITL model is corrected.

### 5.4 Then, before anything flies with the NMPC
1. **SIL:** C3N against B1 on the new point (the N1 design, fresh seeds).
   - **A rebuild** if the constants change the engine headers. They do: the point's τ_xy, boxes and v_valid enter `hls_px4cl.hpp` and `config.hpp` (isolated copies, the W8 flow).
2. **The bench, by consistency rule v2** (`app/x500/bench_flags.py`, k = 2): the H2 steps, the rank diagnostic, 10⁴-solve timing.
3. **HIL:** if (K), HIL-K on the new point; otherwise HIL as in the W8 block.

---

## 6. L_px4 and the charged delay on the vehicle

### 6.1 L_px4 (PX4's ax/ay lag; 10 ms in SITL)
- **Truth acceleration:** OptiTrack position twice differentiated.
  - **Filter (stated before the data):** zero-phase 4th-order Butterworth low-pass at 8 Hz (`filtfilt`) on position, then central differences.
  - Cross-check with a Savitzky–Golay derivative (window 0.2 s, order 3). If the two give lags more than 5 ms apart, the filter is the limit, and that is reported.
- **OptiTrack's own latency, measured separately:**
  - Motive's reported system latency;
  - plus the end-to-end check via `EKF2_EV_DELAY` (procedure §10.6), which gives mocap → PX4.
  - The lag of interest is PX4's ax/ay against the truth at the *same physical time*. The mocap stamps are shifted by the measured mocap latency before the cross-correlation.
- **Clock:** in the ULog (if logged, §5.2), the mocap samples appear as `vehicle_visual_odometry` with stamps translated to PX4's clock. Use those, corrected by the mocap latency, so that both signals are on PX4's clock.
- **Data:** the §5.1 flights.
  - The ramped pulses (0.6 m/s² ramps, holds) and the multi-sine give acceleration content on both axes.
  - The pulses' start and stop phases act as hover-to-step manoeuvres, so **the identification flights can serve both.**
  - A separate set of 0.5 m position steps from hover (§8.2) is a cross-check.
- **Method:** as N2: cross-correlation of PX4's ax/ay against the truth a, steady windows, 5 ms grid, −50…+200 ms.
- **Fixed once, before any closed-loop test.** It replaces `state_est.L_PX4` for the vehicle by a new constant, never refitted on closed-loop data.

### 6.2 The charged delay
- **What changes:** in SITL it is a draw from the board's solve times plus a 4 ms placeholder. On the vehicle it must be the measured chain of §2: down + node + solve + up.
- **Derivation:** from the HIL-K logs (node and solve) and a props-off bench session on the real link (down and up, from the per-message logs and the ULog `vehicle_local_position_setpoint` timing of §2).
- **Result:** the per-tick distribution, and the p99 used for the deadline check.
- **The SITL charge model then takes these as its distribution,** so that SIL and HIL runs of the new point use the vehicle's timing.

---

**The vehicle's charge policy (fixed 2026-12-06, go-fixed-charge-hilk section 2):**
- **A fixed charge, not a drawn one.** In SIL a drawn delay is the delay, so a draw is right there. On hardware the
  solve takes as long as it takes: a charge drawn from the same distribution as the real ready time is often shorter
  than it, and those plans arrive after t_apply (at RTF 1; HIL at RTF 0.5 hides this).
- **The value:** the measured chain's p99 plus a margin for what a bench doesn't see. For HIL-K: the board replay's
  ready p99 34.7 ms + about 1.5 ms of DDS and executor work, rounded up to a 37 ms solve part; + T_HOST_PX4 (4 ms)
  = **41 ms** on every tick (`arena_node --charge-fixed 0.037`). On the vehicle it is re-derived from the real
  link's chain (step 10).
- **The late fraction** (plans ready after their t_apply) is monitored in the flight logs (the node's stages log).
- **d_down stays with N2b's timestamps,** not with the charge.

**Re-derived from the vehicle-rate bench** (2026-12-08, go-charge46-hilk section 2; `docs/x500/vehicle_rate_bench_spec.md`):
- **Why:** the 37 ms solve part came from a replay without DDS traffic, plus a 1.5 ms allowance. At the vehicle's message
  rates (the bench: the node on system time, live against the W8 server, inputs at 100/50 Hz) that allowance proved too
  small. Option 2's three runs had ready p99 36.84, 36.85 and 38.40 ms, and 4, 5 and 14 ticks late against 37 ms.
- **The value:** solve part = ⌈max over those three runs of the ready p99 (38.40 ms) + 3 ms⌉ = **42 ms**;
  + `T_HOST_PX4` 4 ms = **46 ms** on every tick (`--charge-fixed 0.042`).
- **The label:** set after seeing bench data. It is therefore validated on three bench runs whose inputs were not used to
  set it (R2 seed 7, R1 seed 8, R2 seed 8; each must pass ready p99 ≤ 42 ms, at most 8 of 800 late, fewer than 3
  consecutive, d_node p99 ≤ 12 ms).
- **Descriptive only:** the five session-2 bench runs had 0 late ticks at 42 ms (ready max 40.27 ms). They set the value,
  so they don't validate it.
- **Outcome (2026-12-08/09):**
  - **Validation bench:** all three passed. Ready p99 was 37.11–37.54 ms, with 0 late ticks; d_node p99 was at most
    8.99 ms.
  - **SIL C3N-F2:** 20 of 20 runs.
  - **HIL-K at RTF 0.5:** the plumbing run and the 3 acceptance runs passed. In the 20-run block, the ready p99 was
    40.06 ms and the max 43.37 ms. There were 5 late ticks of 16 000, never 2 in a row. The block matches SIL C3N-F2.
  - **Margin:** HIL in SITL runs about 2–3 ms closer to 42 ms than the bench. Two of its three late runs show a slow
    return leg (server → node, about 11 ms against a median of 2.8 ms).
- **On the real link** the charge is re-derived the same way, from the same bench on the real chain (step 10).

## 7. The order, from now to a first NMPC flight

**Nothing in this list is approved.** Each step needs a go. Kinds: **D** desk; **PC** offline or SITL on the PC; **B** board bench; **L** lab (the user present, flying or props-off).

| # | Step | Kind | Needs from the user | Stop criterion | New go |
|---|---|---|---|---|---|
| 1 | Decide (K) or (P) (§1.2) | D | The decision | — | yes |
| 2 | Node changes for the vehicle: per-tick timing log, the staleness limits (§4), the logging list of §2, a board launcher | D/PC | — | Unit tests pass; SITL C3N unchanged (one SIL run per reference within 1 cm of N1) | yes |
| 3 | HIL-K (if K): node on the KV260, SITL on the PC (§1.3) | B + PC | Board session (stage, prep, serve; packages via sudo if missing) | C3N "matches" HIL C3N; 0 missed ticks; node CPU p99 measured | yes |
| 4 | Real-link bench, props off: the agent on the KV260, the 6C on TELEM2, the node in a dry mode (no arming; setpoints streamed but Offboard never engaged) to log down/up delays and rates | B + L (props off) | The 6C powered, props off; agent running | Delay table of §2 filled at p99; bandwidth within the estimates | yes |
| 5 | Mass and inertia measurements (procedure §1–§5), then the results file | L | The measurements | The results file complete | yes |
| 6 | Measured Gazebo X500, SITL E1/E2/H0 on it (§5.3) | PC | — | H0 identification passes its rule on the measured model | yes |
| 7 | OptiTrack set-up and checks (procedure §10) | L | Motive, rigid body, frames | Frames and signs checked; latency and dropouts recorded | yes |
| 8 | Hover and PX4-only flights: Position mode, steps, stopping distance (procedure §7, §8.2, §8.4) | L | Flights | Envelope set from the measured k_b | yes |
| 9 | Identification flights (§5.1, staged), B0/B1 baselines (§8.5) | L | Flights | τ fit passes the validation rule on held-out B0; validated speed recorded | yes |
| 10 | L_px4 and the charged delay on the vehicle (§6) | PC (offline on step 9's logs) | — | L_px4 fixed (5 ms grid); charge distribution derived | yes |
| 11 | New PX4CL point; SIL C3N vs B1 on it (N1 design); rebuild if the engine headers change (W8 flow, isolated copies) | PC + server build | `fpga-submit` | "acceptable" or "better" vs B1 in SIL, no tilt stops | yes |
| 12 | Bench by rule v2; HIL (or HIL-K) on the new point | B + PC | Board session | Rule v2 passes; HIL matches SIL | yes |
| 13 | First NMPC flight: 1.5 m circle at 0.3 m/s at 1.5 m height (procedure §11 conditions) | L | The flight, safety pilot, spotter, written plan | Complete inside the envelope; no supervisor stop; B1 flown on the same reference | yes |

**Open items for step 4 (recorded 2026-12-06, go-node-speed-hilk section 1):**
- **One ROS distro for every DDS participant on the vehicle's side,** including whatever forwards the mocap pose to the
  board. The board's Humble is the reference unless the user decides otherwise.
  - **Why:** in HIL-K (Humble on the board, Jazzy on the PC) the data topics match (identical md5 for all 9 types,
    0 decode errors over 5 835 messages), but the board logs one "sequence size exceeds remaining buffer" per Jazzy
    participant at node start. That is `ros_discovery_info`: `rmw_dds_common/Gid` is `char[24]` in Humble (checked on the
    board) and `char[16]` in Jazzy. Recorded as an exception for HIL-K, not fixed there.
- **The node's own time on the A53** (d_node in §2's budget), measured 2026-12-06 by the board's live replay of the
  sped-up node (bench, board, replayed HIL W8 inputs, RTF 1; `node_speed_eval.json`): **d_node 7.7 ms median,
  10.6 ms p99** (max 41.6 ms, one N2b spike), within the assumed 12 ms, so the delay-stress block stands. Ready
  (d_node + RTT) 31.9 / 34.7 ms; the RTT's overhead over the server's compute 3.0 / 4.0 ms (target 3 ms, not met;
  mostly outside the node). The node before the speed-up: d_node 50 / 91 ms.
- **Memory growth with the GC paused** (recorded 2026-12-06, go-gc-freeze-hilk-rerun section 2). The node pauses
  Python's cyclic collector for the active phase (`--gc-pause-active`: `gc.freeze()` + `disable` on entry, `freeze` +
  `enable` on exit, no full collection at either change), so cycles created while active are never freed.
  - **To check before flight:** the node's RSS over the longest planned mission. The node reports RSS entering and
    leaving active and at the end, and how many objects one full collection frees after the run (`arena.json`
    `rss`). In the PC replay of an 800-tick HIL run: 50.6 → 75.5 MB over the active phase (mostly retained log rows),
    and 0 objects freed after the run.
  - **On the board** (session-4 replay, bench, 40 s of active phase): +24.4 / +24.7 MB (R1 / R2), and 0 objects
    freed after the run.
    - **So the growth is the node's in-memory logs, not uncollected cycles,** and it would be there with the GC
      running too. The rate is about **0.6 MB/s while active**.
    - **Estimate:**
      - the longest planned run in this plan, the 5 min hover of §2's delay measurement: about 0.18 GB;
      - an identification flight of 1.5–2 min (§5.1): about 0.05–0.07 GB;
      - 15 min: about 0.55 GB.
    - **Against:** the board's 3.9 GB, with 3.1–3.2 GB available in the HIL-K sessions (`hilk_check.sh`).
    - **Not a constraint for these missions.** For longer runs the logs would be flushed to disk in chunks.
  - **If growth matters:** generation-0 collections can stay enabled while active, but only with their pause measured
    on the A53.
- **A stall of the node's process starves PX4's offboard stream** (recorded 2026-12-06, go-gc-freeze-hilk-rerun
  section 2).
  - **What happened:** in HIL-K plumbing run 3, one full collection held the GIL for about 200 ms on the A53. During
    that time the executor ran no callbacks: the supervisor was blind, and no setpoint was published. The
    supervisor's 0.1 s mocap-staleness check stopped the run.
  - **On the vehicle** the same stall would also stop the `OffboardControlMode` / `TrajectorySetpoint` stream.
    - **PX4's limit:** offboard loss after `COM_OF_LOSS_T` = 1.0 s (the SITL runs' value, read from the ULog), with
      `COM_OBL_RC_ACT` = 0.
    - **The margin:** a 200 ms stall leaves 0.8 s to that limit. The node's 0.1 s staleness check acts first.
  - **What the node reports per run:** the largest wall-time gap between executor callbacks and between stream
    publications, overall and per phase, with time and phase (`arena.json` `stalls`).
  - **What to check on the vehicle:** that gap, with the vehicle's parameter values.

- **The planned vehicle node: C++ (rclcpp)** (recorded 2026-12-08, go-charge46-hilk section 1; after HIL-K, around the
  FCCM deadline 2027-01-17, before step 4).
  - **Why:**
    - At the vehicle's rates the Python node's main thread is 23 % busy even with the lean callbacks: the tick
      6.9 ms (13.7 %), the stream 0.93 ms, odometry 0.42 ms. Its ready time sits at a median of about 34 ms, which is what
      the 46 ms charge pays for.
    - Every stall of the one Python process blinds the supervisor and stops the stream (the stall margin item above).
    - The expected ready time in C++ is about 24–25 ms (d_node ≤ 1 ms, RTT about 21 + 1–2 ms, post-processing
      ≤ 0.3 ms): about 12 ms under today's charge, and room to lower it.
  - **Scope (moves):**
    - the callbacks (odometry conversion, local position, mocap, status, failsafe, land);
    - N2b and its buffers; the staleness limits;
    - the tick (xref, charge, request); the HIL link client (the text protocol);
    - the rollout (`px4cl_fast`'s scalar model); plan sequencing and setpoint interpolation;
    - the 50 Hz stream; the supervisor and the phase state machine;
    - binary logs in the same columns.
  - **Scope (stays in Python):** the analysis, the bench and replay tooling, the SITL-only test modes, the PC-side session.
  - **Acceptance:**
    - identity against the Python node: requests, x_pred, setpoints and published messages, through a C++ replay
      harness on the recorded inputs (`-ffp-contract=off`, the same libm, numpy's evaluation order and signed-zero
      rule as `lean_check.py` found);
    - then the vehicle-rate bench.
  - **Estimate:** about 2 500–3 500 lines of C++ and 6–10 working days to identity, plus the board build and a bench
    session.
- **Odometry drops at 100 Hz** (recorded 2026-12-08, go-charge46-hilk section 1).
  - **What was measured:** on the vehicle-rate bench the node's `vehicle_odometry` subscription (best effort,
    KEEP_LAST 1) received 86–88 % of the messages with the plain node and 90–98 % with the lean callbacks. Messages are
    overwritten while the main thread is busy, mostly in the 7 ms tick.
  - **Not only for C++:** a deeper queue (KEEP_LAST 5–10) would remove most of the drops even in Python, at the cost of
    handling the queued messages after the tick.
  - **N2b's sensitivity** (descriptive; the lockstep replay of R1 and R2 seed 6 with odometry thinned, against the
    identity reference):
    - drops while the node is in its tick (those arriving within 7 ms of a tick's start; 800 of 4 211): the start
      state changes by at most 0.06 mm, no tick held;
    - random drops of 2 %: start-state position p99 0.10–0.20 mm, max 0.37 mm; no tick held;
    - random drops of 8 % and 14 %: position p99 0.18–0.35 mm, max 0.62 mm; but 5–14 ticks are held by the 30 ms
      odometry staleness limit, which moves the setpoints at those ticks by up to 2.3–6.0 mm.
- **The agent's participant is restricted by PX4, not by the Fast DDS profile** (recorded 2026-12-11, go-cube-ptcfg).
  - **Why:** PX4 creates the agent's participant from its own XML, which does not take `fastdds_localhost.xml`'s default
    profile. The Cube Orange+ session's first smoke run stopped on it: the agent on every interface, 0 PX4 topics at the
    node.
  - **The setting:** `UXRCE_DDS_PTCFG = 1` (Localhost-only) on the flight controller, the 6C included; the profile and
    `ROS_LOCALHOST_ONLY=1` restrict the node. Board facts: the agent links Fast DDS 2.14.7 (`/usr/local`), the node
    Humble's 2.6.10.
- **The supervisor with the real PX4 is not tested by step 4** (recorded 2026-12-10, go-step4-lab-session §2).
  - **Why:** step 4 runs the node in dry mode. It has no `vehicle_command` publisher, and its supervisor is logged, not
    enforced, so step 4 exercises neither the supervisor's hold or `NAV_LAND` nor PX4's response to them.
  - **Open before the first flight with the NMPC (step 13):** the supervisor test with the real PX4, props off: the
    commands sent, and PX4's reaction verified. It needs its own go.
  - **Rehearsal first (go-cube-supervisor-desk, 2026-12-11):** the same tests T0–T4 on the Cube Orange+ on the desk (no
    motors or ESCs), the node unchanged, a fixed EV pose from the board (`desk_mocap.py`); `step4_procedure.md`,
    "Supervisor and failsafe desk test". The test that counts for step 13 stays the 6C in the X500, props off.

**Labels throughout:**
- Steps 1–12 are SIL, HIL in SITL, bench or lab identification.
- Step 13 is the first flight result, and only if it happens.
- Nothing goes into a paper unless the user decides so.
