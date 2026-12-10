# Real-link step 4: props-off bench on TELEM2 (the user's procedure)

**What step 4 is** (`real_link_plan.md` §7): the uXRCE-DDS agent on the KV260 and the Pixhawk 6C on TELEM2, props off. The C++ node runs in **dry mode**:
- it streams setpoints at 50 Hz and runs the real solve chain;
- it never arms, never requests Offboard, and has no command publisher at all.

**What is measured:** the delay table of `real_link_plan.md` §2 (down, up, timesync, the solve chain) and the bandwidth of §4.

**Stop criterion:**
- the §2 table filled at p99;
- the bandwidth within the §4 estimates.

**Labels:** bench, props off. No flight claim. Prepared 2026-12-10 (go-step4-readiness, go-step4-lab); not yet run.

**References** to your `measurement_procedure.md` (this document does not change it):
- §0: safety;
- §9: the companion link, TELEM2, the parameters;
- §10: OptiTrack.

**Each read-out you send back is numbered R1–R8;** the list is at the end.

---

## Before the session
### A. Once, on the board
1. **The agent on the KV260:** `MicroXRCEAgent`, as used for the 2026-11-26/27 link tests. Check `command -v MicroXRCEAgent`.
2. **The serial device:** the user `ubuntu` must be able to open the USB-UART adapter (`/dev/ttyUSB0`). Check with `groups` that `dialout` is listed. If not, one `sudo` step (once; it takes effect at the next login):
   ```
   sudo usermod -aG dialout ubuntu                                                       # (sudo)
   ```

### B. Session 0: the rehearsal on the board, without the Pixhawk (go-step4-lab 2.2; go-session0-fixes 3)
**Why:** the board's node must be rebuilt from the staged sources (`step4_board.sh` refuses a binary whose source stamp differs). The first session 0 (2026-12-10) found two defects, fixed since:
- the solve server lost queued requests after a stall (Python 3.10 text-mode socket I/O);
- an SD-card write stall blocked the node's callbacks.

This rehearsal proves on the board, before the lab:
- the build and identity (19 cases, `pert_sysid2` included);
- the source stamp;
- the localhost-only DDS setup for the node;
- dry mode;
- the solve chain at step 4's flags (run A);
- **run B:** the same under a 1 GiB write to the SD card.

**The 6C stays unplugged; no agent runs.**

3. **Stop the W8 server if it runs** (Ctrl-C in its terminal). Then, **on the PC, from the worktree** (each asks for the board's password):
   ```
   cd ~/Documents/UTU-Doctorate/nmpc_hls/.claude/worktrees/agent-a7f53c7be12d59b73
   bash app/kria-pynq/board_px4cl/stage_hilk.sh
   bash app/kria-pynq/board_px4cl/stage_px4cl.sh
   ```
   `stage_px4cl.sh` brings the fixed server (`px4cl_server.py`) and its launcher (`serve_px4cl.sh`: the per-solve CSV in `/dev/shm`). It also copies the overlays again, identical; it prints their sha256.
4. **On the KV260:**
   ```
   # terminal 1: the W8 solve server, restarted with the staged files (prep only after a reboot)
   sudo bash ~/x500_hil/prep_px4cl.sh overlay-px4cl-w8                                   # (sudo; after a reboot only)
   sudo bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8                                  # (sudo)
   # terminal 2: the rehearsal (no sudo; about 35 min: the build and identity, then two 120 s dry runs)
   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_rehearsal.sh
   ```
   **What it does, stopping at the first failure:**
   - `cpp_session_a.sh`, the stamp check, then `sync` and a 10 s wait;
   - **run A:** a 120 s dry run against `bench_pub.py` (a recorded flight replayed, `vehicle_status` with system ID 2, a synthetic `timesync_status`, all on this board only). The node's console and a 1 Hz I/O sampler are kept in `/dev/shm`;
   - **run B:** the same, with `dd` writing 1 GiB to `~/x500_hil` from 10 s into the run. It needs 3 GiB free on the card, and the file is deleted after the run;
   - **the checks of each run:**
     - complete, 0 commands, no solver-thread error, missed ticks ≤ 1 %;
     - every topic received, ID 2, 50 Hz;
     - no fixed-hover ticks;
     - the gates over all ticks;
     - no callback above 20 ms;
     - the I/O maxima;
   - **run B's validity:** its dirty and writeback pages must peak at ≥ 10 × run A's and ≥ 100 MiB.

   Its last lines read "REHEARSAL PASSED", or say what failed or was invalid.
5. **Copy the archive to the PC** (R1):
   ```
   scp ubuntu@10.42.0.29:'~/x500_hil/step4_rehearsal_*.tar.gz' ~/nmpc_sim/logs/x500_sitl/step4/
   ```
   The agent checks it. The lab session starts only after that check passes (STOP C2).

## The lab session
### Safety (procedure §0)
6. **Props off,** checked by eye on all four motors. The battery is connected only to power the 6C (or the 6C runs on USB power from QGroundControl).
7. **Test the RC kill switch:** PX4 reports it in QGroundControl.
   - **Nothing in this session sends a command:** the node in dry mode has no `vehicle_command` publisher, and the PX4 shell steps below are read-only.
   - **Do not arm** from QGroundControl or the RC during the runs, and do not change the flight mode.

### Wiring (procedure §9)
8. **The cable:** TELEM2 of the 6C to the USB-UART adapter on the KV260, as procedure §9 describes:
   - 3.3 V;
   - TX↔RX crossed, GND connected, RTS/CTS if available;
   - **never the 5 V pin**.

   Keep the KV260's Ethernet cable to the PC for SSH. ROS 2 stays on the board (the localhost-only setting).

### The parameters (QGroundControl, MAVLink Console; or the parameter list)
9. **Read these out and note them** (R2), without changing anything except `SDLOG_MODE` (step 10):

   | Parameter | Expected | Why |
   |---|---|---|
   | `MAV_SYS_ID` | 2, as found on 2026-11-26 | The node logs the vehicle's ID from `vehicle_status`; the smoke run checks for 2 (dry mode sends no command) |
   | `UXRCE_DDS_CFG` | TELEM2 | The agent's port |
   | `SER_TEL2_BAUD` | 921600 | The link rate §4 assumes |
   | `UXRCE_DDS_DOM_ID` | 0 | Must equal the `ROS_DOMAIN_ID` on the board (`step4_board.sh` uses 0; set `STEP4_DOMAIN` if not) |
   | `UXRCE_DDS_SYNCT` | 1 | The time sync: the analysis needs it, and the smoke run stops on 0 `timesync_status` messages |
   | `SDLOG_MODE` | 1 (step 10) | Whether PX4 logs while disarmed |
   | `SDLOG_PROFILE` | the default bit set | `offboard_control_mode` (10 Hz), `trajectory_setpoint` (5 Hz) and `timesync_status` (1 Hz) are in the default profile |

10. **`SDLOG_MODE` (the plan: option (a)):**
    - **0 (the PX4 default, "when armed until disarm")** writes **no ULog** in a session that never arms, so the up-link cannot be measured.
    - **If it reads 0, set it to 1** ("from boot until disarm") in QGroundControl, as your own step. **Then reboot the 6C** from QGroundControl (Vehicle Setup → Parameters → Tools → Reboot Vehicle): at d6f12ad, `src/modules/logger/module.yaml` marks `SDLOG_MODE` `reboot_required: true`. Do this **before starting the agent**.
    - **Confirm the log runs:** type `logger status` in the MAVLink console. It is read-only and prints the running log file (R3).
    - **Mode 1 and the later hover flights:** mode 1 ends a log at each disarm. Whether to keep 1 for procedure §7's flights is your choice later, not now.
    - **If you decline:** keep 0. The analysis then prints a labelled RTT-based estimate of the up-link, and step 4's stop criterion is reported as not met for the up-link.

### Start-up on the KV260 (the board commands, one block)
11. **On the KV260, in this order** (the server refuses to start while an agent runs):
    ```
    # terminal 1: the W8 solve server FIRST (prep only after a reboot)
    sudo bash ~/x500_hil/prep_px4cl.sh overlay-px4cl-w8                                   # (sudo; after a reboot only)
    sudo bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8                                  # (sudo)
    #   optional for step 4: the server on loopback only (the node is on the same board; SSH over the cable is unaffected)
    #   sudo env BIND=127.0.0.1 bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8           # (sudo; instead of the line above)
    # terminal 2: the agent on TELEM2, restricted to this board (the same Fast DDS profile as the node)
    source /opt/ros/humble/setup.bash
    FASTRTPS_DEFAULT_PROFILES_FILE=~/x500_hil/hilk/app/kria-pynq/board_px4cl/fastdds_localhost.xml \
      MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600 2>&1 | tee /dev/shm/step4_agent_$(date +%H%M%S).log
    #   (the agent's console goes to /dev/shm, not to the SD card: a tee that blocks on the card would block the agent,
    #   the live link to the 6C; step4_board.sh copies it into each archive, and step 15 copies it at the end)
    #   wait until PX4 has connected: the agent prints "session established" and "participant created"; the MAVLink
    #   console's `uxrce_dds_client status` shows it running and connected
    # terminal 3: the smoke run, 60 s (no sudo)
    bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh smoke
    # terminal 3, only after "SMOKE RUN PASSED": the three dry runs of 300 s (no sudo; about 16 min)
    bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh runs 3 300
    ```
    **The only `sudo` lines:**
    - the server (as always);
    - the `dialout` group (step 2), if needed;
    - `rmem` is not needed here: the node and the agent are on the same board.

    **Off the SD card during the runs** (go-session0-fixes 2.4): before each run, `step4_board.sh` runs `sync`. It keeps the node's console and a 1 Hz I/O sampler in `/dev/shm`, and copies them, with the server's per-solve CSV (`/dev/shm/x500_serve_*.csv`), into the run folder after the run.

    **The server's address:** `step4_board.sh` reads it from the socket the server listens on, so it follows the server's `BIND` (10.42.0.29 by default, 127.0.0.1 with the optional line). There is no address to keep in step with it. If nothing listens on port 5760, the refusal says so.

12. **The smoke run (R4).** Every line is a verdict:
    - received counts for odometry, local position, `vehicle_status`, `timesync_status` and failsafe flags;
    - the vehicle's ID from `vehicle_status`, expected 2;
    - `dds_decode_errors` 0; vehicle_commands 0; PX4 never armed, never Offboard;
    - **the agent's UDP sockets:** the agent's log does not show its DDS interfaces (v2.4.3 prints "participant created" only), so the script reads the sockets the agent's process holds (`ss -uanp`, no sudo). PASS means loopback and the discovery multicast group only.

    **If it prints "STOPPED":** stop the session and send the output (R4) as it stands. No retries with changed settings. For example, 0 `timesync_status` means `UXRCE_DDS_SYNCT` isn't 1, or the export is missing.

13. **During each 300 s run, in the MAVLink console:** type `uxrce_dds_client status` once in the middle of the run. Note the two lines `Payload tx: … B/s` and `Payload rx: … B/s` (R5). tx is PX4 → agent (down); rx is agent → PX4 (up). These are the measured bandwidth, payload only. (The UART's own byte counters, `/proc/tty/driver/usbserial`, are root-only on Linux: checked on the PC, not on the board. So without `sudo`, PX4's figures plus the analysis's estimate from the message counts are what this session has.)

### After the runs
14. **What `step4_board.sh runs` prints:**
    - each run's verdict lines, then "ALL 3 RUNS PASSED their checks";
    - or "STOPPED at once" after a failed check, with no further run. Then stop and send the output (R6).

    It stops at once on:
    - a node exit other than 0;
    - a vehicle_command count other than 0;
    - a DDS decode error;
    - PX4 armed or in Offboard;
    - a wrong vehicle ID;
    - a PX4 topic received 0 times.
15. **Copy to the PC** (R7):
    ```
    scp ubuntu@10.42.0.29:'~/x500_hil/step4_runs/*.tar.gz' ~/nmpc_sim/logs/x500_sitl/step4/
    # first, on the KV260 after stopping the agent (Ctrl-C in terminal 2):  cp /dev/shm/step4_agent_*.log ~/x500_hil/
    scp ubuntu@10.42.0.29:'~/x500_hil/step4_agent_*.log' ~/nmpc_sim/logs/x500_sitl/step4/
    ```
16. **Download the ULog** of the session from the 6C (QGroundControl: Analyze Tools → Log Download, the newest log) into `~/nmpc_sim/logs/x500_sitl/step4/` (R8). Only if `SDLOG_MODE` was 1; see step 10.
17. **On the PC (the agent runs these):**
    ```
    docker run --rm -v ~/nmpc_sim/logs/x500_sitl/step4:/d nmpc-jazzy-px4:2026-11 \
      ulog2csv -m offboard_control_mode,trajectory_setpoint,timesync_status -o /d/ulog_csv /d/<log>.ulg
    python3 app/x500/analyze_step4.py <run folder> --ulog-csv ~/nmpc_sim/logs/x500_sitl/step4/ulog_csv \
      --synct 1 --payload-tx <B/s> --payload-rx <B/s>
    ```

## The read-outs to send back
- **R1:** session 0's archive `step4_rehearsal_*.tar.gz` (step 5), and its last lines.
- **R2:** the parameter values of step 9.
- **R3:** whether `SDLOG_MODE` was changed and the 6C rebooted, and the `logger status` output (step 10).
- **R4:** the smoke run's output (step 12).
- **R5:** the six payload figures (tx and rx, per run; step 13).
- **R6:** the output of `step4_board.sh runs` (step 14).
- **R7:** the archives and the agent's log, copied (step 15).
- **R8:** the ULog (step 16).
- **Anything unusual:**
  - a refusal by a script;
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
