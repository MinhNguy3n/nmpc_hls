# Real-link step 4: props-off bench on TELEM2 (the user's procedure)

**What step 4 is** (`real_link_plan.md` §7): the uXRCE-DDS agent on the KV260 and the Pixhawk 6C on TELEM2, props off. The C++ node runs in **dry mode**:
- it streams setpoints at 50 Hz and runs the real solve chain;
- it never arms, never requests Offboard, and has no command publisher at all.

**What is measured:** the delay table of `real_link_plan.md` §2 (down, up, timesync, the solve chain) and the bandwidth of §4.

**Stop criterion:**
- the §2 table filled at p99;
- the bandwidth within the §4 estimates.

**Labels:** bench, props off. No flight claim. Prepared 2026-12-10 (go-step4-readiness); not yet run.

**References** to your `measurement_procedure.md` (this document does not change it):
- §0: safety;
- §9: the companion link, TELEM2, the parameters;
- §10: OptiTrack.

---

## Before the session (once)
1. **The node is built on the board** (`cpp_session_a.sh` passed, 2026-12-09), and the files are staged: `stage_hilk.sh`, run from the worktree.
2. **The agent on the KV260:** `MicroXRCEAgent`, as used for the 2026-11-26/27 link tests. Check `command -v MicroXRCEAgent`.
3. **The serial device:** the user `ubuntu` must be able to open the USB-UART adapter (`/dev/ttyUSB0`). Check with `groups` that `dialout` is listed. If not, one `sudo` step (once; it takes effect at the next login):
   ```
   sudo usermod -aG dialout ubuntu                                                       # (sudo)
   ```

## The session
### Safety (procedure §0)
4. **Props off,** checked by eye on all four motors. The battery is connected only to power the 6C (or the 6C runs on USB power from QGroundControl, see step 7).
5. **Test the RC kill switch:** PX4 reports it in QGroundControl.
   - **Nothing in this session sends a command:** the node in dry mode has no `vehicle_command` publisher, and the PX4 shell steps below are read-only.
   - **Do not arm** from QGroundControl or the RC during the runs.

### Wiring (procedure §9)
6. **The cable:** TELEM2 of the 6C to the USB-UART adapter on the KV260, as procedure §9 describes:
   - 3.3 V;
   - TX↔RX crossed, GND connected, RTS/CTS if available;
   - **never the 5 V pin**.

   Keep the KV260's Ethernet cable to the PC for SSH. ROS 2 stays on the board (step 10's localhost-only setting).

### Read-only checks on the 6C (QGroundControl, MAVLink Console; or the parameter list)
7. **Read these out and note them,** without changing anything:

   | Parameter | Expected | Why |
   |---|---|---|
   | `MAV_SYS_ID` | 2, as found on 2026-11-26 | Since the go-step4-readiness fix, the node addresses its commands to the vehicle's own ID (from `vehicle_status`); dry mode sends none |
   | `UXRCE_DDS_CFG` | TELEM2 | The agent's port |
   | `SER_TEL2_BAUD` | 921600 | The link rate §4 assumes |
   | `UXRCE_DDS_DOM_ID` | 0 | Must equal the `ROS_DOMAIN_ID` on the board (`step4_board.sh` uses 0; set `STEP4_DOMAIN` if not) |
   | `UXRCE_DDS_SYNCT` | 1 | The time sync: the analysis needs it |
   | `SDLOG_MODE` | **see below** | Whether PX4 logs while disarmed |
   | `SDLOG_PROFILE` | the default bit set | `offboard_control_mode` (10 Hz), `trajectory_setpoint` (5 Hz) and `timesync_status` (1 Hz) are in the default profile |

   **About `SDLOG_MODE`:**
   - **0 (the PX4 default, "when armed until disarm"):** a props-off session that never arms writes **no ULog**, so the up-link cannot be measured from it.
   - **1 (from boot) or 2:** the ULog covers the session.

   Procedure §7 already asks for "log from boot" for the hover flights, so it may be set already. **If it is 0, the decision is yours (a PX4 parameter change):**
   - set it to 1 for this session;
   - or accept the up-link as an *estimate*: the timesync RTT minus the measured down-link, labelled as such by the analysis.

### Start-up on the KV260 (the board commands, one block)
8. **On the KV260:**
   ```
   # terminal 1: the W8 solve server (as for HIL-K; prep only after a reboot)
   sudo bash ~/x500_hil/prep_px4cl.sh overlay-px4cl-w8                                   # (sudo; after a reboot only)
   sudo bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8                                  # (sudo)
   # terminal 2: the agent on TELEM2, restricted to this board (the same Fast DDS profile as the node)
   source /opt/ros/humble/setup.bash
   FASTRTPS_DEFAULT_PROFILES_FILE=~/x500_hil/hilk/app/kria-pynq/board_px4cl/fastdds_localhost.xml \
     MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600 2>&1 | tee ~/x500_hil/step4_agent_$(date +%H%M%S).log
   #   wait until PX4 has connected: the agent prints the session and its topics; QGroundControl's MAVLink console
   #   shows "uxrce_dds_client status: Running, connected"
   # terminal 3: the three dry runs of 300 s (no sudo; about 16 min)
   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh 3 300
   ```
   **The only `sudo` lines:**
   - the server (as always);
   - the `dialout` group (step 3), if needed;
   - `rmem` is not needed here: the node and the agent are on the same board.

9. **During each run, in QGroundControl's MAVLink console:** type `uxrce_dds_client status` once in the middle of the run, and note the two lines `Payload tx: … B/s` and `Payload rx: … B/s`. tx is PX4 → agent (down); rx is agent → PX4 (up). These are the measured bandwidth, payload only. (The UART's own byte counters, `/proc/tty/driver/usbserial`, are root-only on Linux: checked on the PC, not on the board. So without `sudo`, PX4's figures plus the analysis's estimate from the message counts are what this session has.)

### After the runs
10. **What `step4_board.sh` prints per run:** "node exit 0 (done: complete dry run: 300.0 s)" and "vehicle_commands 0". Anything else: stop and send the output.
11. **Copy to the PC:**
    ```
    scp ubuntu@10.42.0.29:'~/x500_hil/step4_runs/*.tar.gz' ~/nmpc_sim/logs/x500_sitl/step4/
    ```
12. **Download the ULog** of the session from the 6C (QGroundControl: Analyze Tools → Log Download, the newest log) into `~/nmpc_sim/logs/x500_sitl/step4/`. Only if `SDLOG_MODE` ≠ 0; see step 7.
13. **On the PC (the agent can run these):**
    ```
    docker run --rm -v ~/nmpc_sim/logs/x500_sitl/step4:/d nmpc-jazzy-px4:2026-11 \
      ulog2csv -m offboard_control_mode,trajectory_setpoint,timesync_status -o /d/ulog_csv /d/<log>.ulg
    python3 app/x500/analyze_step4.py <run folder> --ulog-csv ~/nmpc_sim/logs/x500_sitl/step4/ulog_csv \
      --synct 1 --payload-tx <B/s> --payload-rx <B/s>
    ```

## What to read out to the agent afterwards
- **The parameter values** of step 7, `SDLOG_MODE` included.
- **The six payload figures** of step 9 (tx and rx, per run).
- **Where the files are:** the board archive (step 11), the ULog (step 12), and the agent's log from terminal 2.
- **Anything unusual:**
  - a refusal by `step4_board.sh`;
  - a node exit other than 0;
  - a "vehicle_commands" count other than 0;
  - PX4 warnings in QGroundControl;
  - the 6C arming or changing mode (it must not).

---

## How the up-link is measured without arming (the method; from the PX4 v1.17.0 source)
**The client's timestamp rule:** the uXRCE-DDS client stamps every incoming message by one rule (`Tools/msg/templates/ucdr/msg.h.em`):
- a `timestamp` of 0 is replaced by `hrt_absolute_time()` at reception;
- any other value becomes `timestamp − time_offset`, clamped to now.

**How dry mode uses it:** the node sends `offboard_control_mode` and `trajectory_setpoint` with timestamp 0, so PX4 stamps each with its receive time.
- **`offboard_control_mode` carries the sequence number modulo 16** in its flags `velocity`, `acceleration`, `attitude` and `body_rate`; `position` stays set. PX4 reads the other flags only when `position` is clear (`control_mode.cpp`; `offboardCheck.cpp` needs any one flag), so they change nothing. Only the DDS input publishes this topic, and the default profile logs it at 10 Hz.
- **Matching:** each ULog sample goes to the latest send with the same residue, up to 50 ms after the receive time. That is unambiguous for an up-link between −50 and +270 ms.
- **`trajectory_setpoint`** also carries the full sequence number in `yawspeed`, but PX4's flight-mode manager publishes that topic too outside Offboard. In the SITL dry runs of 2026-12-10, 0 of 614 (`s4dry2`) and 13 of 616 (`s4dry3`) ULog samples were the node's; in `s4dry3` the `offboard_control_mode` match covered 1201 of 1201, and agreed with those 13. It is kept as an exact, secondary match where a sample happens to be the node's.
- **Mapped to the node's clock** with `timesync_status.estimated_offset`, this gives one one-way up-link time per sample: about 3000 per 300 s run.

**This corrects `real_link_plan.md` §2's up-link row:** that row assumed the node's stamp, translated, and proposed `vehicle_local_position_setpoint`, which needs Offboard. That row is in your document; the correction is noted there.

**Without a ULog** (`SDLOG_MODE` 0): `analyze_step4.py` prints an up-link *estimate*, the timesync RTT minus the median odometry down-link, labelled as such. It does not satisfy the stop criterion.

**A proposal for you to decide (not in this go):**
- **What:** a no-effect command round trip (`vehicle_command` → `vehicle_command_ack`) would time the up-link directly.
- **The cost:** it needs the command publisher, which dry mode excludes by design.

## Without a valid position (indoors, no mocap)
**What happens:** EKF2 has no horizontal position, so the odometry is invalid and the node builds each request from a fixed hover state at the reference start. Those ticks are labelled in the dry log (`dry.npz`, column 2).

**Why the timing stays valid:**
- the PL solve runs a fixed number of iterations whatever its input (`hls_pso.cpp`: no early exit);
- on the PC, the C model's median solve time differs by at most 0.05 ms between real states, this fixed hover state and extreme states; the board's PL run time over 16 000 HIL-K solves spans 18.55 to 18.82 ms (p1 to p99). See `sitl/solve_time_input.py` and `cpp_node_plan.md` §4.7;
- the measured server compute and PL times are what the chain needs.

**Option for later** (`real_link_plan.md` §7 step 7): repeat a 15 min dry run with OptiTrack. With Motive and the bridge running, and `EKF2_EV_*` set as procedure §10 describes, EKF2 has a position and the vision stream also loads the up-link as in flight. Recommended once step 7 is done.

## One ROS distro on the vehicle's side
**The only DDS participants on the vehicle's domain** are the agent and the board's Humble node. A Jazzy participant from the PC would bring the `Gid` size mismatch.

**Enforced in two layers:**
- **The node:** `ROS_LOCALHOST_ONLY=1`, set by `step4_board.sh`.
- **The agent** (a plain Fast DDS application, which does not read `ROS_LOCALHOST_ONLY`): the Fast DDS profile `fastdds_localhost.xml`, loopback interface and shared memory only. It is given to both the agent and the node through `FASTRTPS_DEFAULT_PROFILES_FILE`.

**Why this one:**
- a separate `ROS_DOMAIN_ID` alone would not stop a PC tool that happens to use the same ID;
- a Humble container on the PC would also be safe, but is only needed for live monitoring, which step 4 does not need.

**The check:** the node's summary counts Fast DDS decode errors from its log (`arena.json` → `dds_decode_errors`). A stray participant shows there.

**The mocap forwarder (step 7, later):** OptiTrack's pose must reach PX4 as `vehicle_visual_odometry` through the same agent. A forwarder on the board would have to be a Humble process too, inside the same localhost-only profile, fed from the PC by a non-DDS channel (UDP or TCP) so that no PC participant joins. Not built yet.
