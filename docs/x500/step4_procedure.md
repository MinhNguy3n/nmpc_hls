# Real-link step 4: props-off bench on TELEM2 (the user's procedure)

**What step 4 is** (`real_link_plan.md` §7): the uXRCE-DDS agent on the KV260 and the Pixhawk 6C on TELEM2, props off. The C++ node runs in **dry mode**:
- it streams setpoints at 50 Hz and runs the real solve chain;
- it never arms, never requests Offboard, and has no command publisher at all.

**What is measured:** the delay table of `real_link_plan.md` §2 (down, up, timesync, the solve chain) and the bandwidth of §4.

**Stop criterion:**
- the §2 table filled at p99;
- the bandwidth within the §4 estimates.

**Labels:** bench, props off. No flight claim. Prepared 2026-12-10 (go-step4-readiness, go-step4-lab); the lab session not yet run.
- **Session 0 passed 2026-12-10** (`step4_rehearsal_20261210_175509`, source stamp `087493decc2f`, committed in `c7cf38d`).
- **Updated for the lab session** by go-step4-lab-session (2026-12-10): the stop list (step 14), the fixed-hover ticks, two read-only parameters, the board snapshots, and what this session does not test.

**What this session does not test** (go-step4-lab-session §2):
- **The supervisor and PX4's response to it.** In dry mode the node has no `vehicle_command` publisher, and its supervisor is logged, not enforced. So no hold, no `NAV_LAND` and no PX4 reaction to them is exercised here. That test (commands sent, PX4's reaction verified, props off) is an open item before the first flight with the NMPC (`real_link_plan.md` §7), with its own go.
- **The abort in this session is physical and yours:**
  - props off;
  - the RC kill switch tested before the runs (step 7);
  - nothing armed;
  - power off the 6C if anything unexpected happens.

**References** to your `measurement_procedure.md` (this document does not change it):
- §0: safety;
- §9: the companion link, TELEM2, the parameters;
- §10: OptiTrack.

**Each read-out you send back is numbered R1–R8;** the list is at the end.

---

## Before the session
### A. Once, on the board
1. **The agent on the KV260:** `MicroXRCEAgent`, as used for the 2026-11-26/27 link tests. Check `command -v MicroXRCEAgent`.
   - **Board facts (2026-12-11, go-cube-ptcfg):** `/usr/local/bin/MicroXRCEAgent` (v2.4), linked against its own Fast DDS **2.14.7** in `/usr/local/lib`; the node uses Humble's Fast DDS **2.6.10**.
2. **The serial device:** the user `ubuntu` must be able to open the USB-UART adapter (`/dev/ttyUSB0`). Check with `groups` that `dialout` is listed. If not, one `sudo` step (once; it takes effect at the next login):
   ```
   sudo usermod -aG dialout ubuntu                                                       # (sudo)
   ```

### B. Session 0: the rehearsal on the board, without the Pixhawk (go-step4-lab 2.2; go-session0-fixes 3) — DONE
**Passed 2026-12-10** (the fourth attempt): `step4_rehearsal_20261210_175509`, stamp `087493decc2f`, the same build as commit `c7cf38d`. The steps below are kept for a rerun; the lab session does not need one unless the node's sources change (`step4_board.sh` refuses a binary whose stamp differs).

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
   - **the checks of each run:** `step4_check.py --mode rehearsal`. These are the lab checks of step 14, plus two: every bench topic is received, and there are no fixed-hover ticks while the bench odometry is valid;
   - **run B's validity:** its dirty and writeback pages must peak at ≥ 10 × run A's and ≥ 100 MiB.

   Its last lines read "REHEARSAL PASSED", or say what failed or was invalid.
5. **Copy the archive to the PC** (R1):
   ```
   scp ubuntu@10.42.0.29:'~/x500_hil/step4_rehearsal_*.tar.gz' ~/nmpc_sim/logs/x500_sitl/step4/
   ```
   The agent checks it. The lab session starts only after that check passes (STOP C2).

## The Cube Orange+ link rehearsal (go-cube-orange-rehearsal, go-cube-orange-plus, 2026-12-11)
**What it is:** a props-off rehearsal of this lab session, with a CubePilot Cube Orange+ (board ID 1063) in place of the 6C, which is not available yet.
- **Why the Orange+:** the user's Cube is an Orange+. G1's Cube Orange file (board ID 140) was refused by the bootloader at C1 (140 ≠ 1063), and nothing was written.
- **The label:** "bench, props off, CubePilot Cube Orange+ under PX4 v1.17.0: a link rehearsal".
- **Its figures:** used only as an expectation for the 6C. They are never the X500's step 4, never put in a paper as X500 results, and never pooled with the 6C's runs.
- **Step 4's stop criterion:** reported for it as "rehearsal: not applicable to the X500". The 6C session later repeats the whole lab session as step 4 proper.
- **The Cube is on the desk,** not on the X500: no frame, no motors, no ESCs.

**What it does not test:**
- everything in "What this session does not test" above;
- the 6C's own link figures.

**How to run it:** the lab session below, with these differences (C1–C4 replace the 6C's steps 6–10; steps 11–17 apply as written, with "the 6C" read as "the Cube"):

C1. **Firmware (R0).**
- **What to flash:** the Cube currently runs PX4 v1.18.0. Flash the PX4 v1.17.0 build made on the PC from the pinned tree (`make cubepilot_cubeorangeplus_default`), in QGroundControl: Vehicle Setup → Firmware → Advanced settings → Custom firmware file.
  - **The file:** `~/nmpc_sim/px4/firmware/cubepilot_cubeorangeplus_px4_v1.17.0_d6f12ad.px4`, sha256 `531279d7f99d7dbeb4b6a74cf12a70d8b74e018a392bbee8c2e163241a4387bb` (checked with `sha256sum -c` on the `.sha256` beside it; board_id 1063 in its header).
  - **Check the board ID first:** QGroundControl's log at C1 prints the bootloader's "Board ID"; it must match the file's (1063 here).
- **Why v1.17.0 and not QGroundControl's release:** the node's messages were matched against v1.17.0, and a later release can change message definitions.
- **Going from v1.18.0 down to v1.17.0:** reset the parameters to their defaults afterwards (Parameters → Tools → Reset all to firmware's defaults), so that no v1.18 parameter is carried over, then reboot.
- **Confirm in the MAVLink console:** `ver all`. Note the output (R0). It must show the git hash `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` (v1.17.0) and the hardware `CUBEPILOT_CUBEORANGEPLUS`. If not: stop.

C2. **Safety, on the desk alone:**
- No motors, so no props step.
- If no RC receiver is connected, the kill-switch step (step 7) is replaced by: the abort is unplugging the Cube's power (USB or the power module).
- Do not arm and do not change the flight mode, as for the 6C.

C3. **Wiring:** TELEM2 on the Cube's carrier board to the USB-UART adapter on the KV260.

   | Cube TELEM2 pin | Signal | Connect to the adapter |
   |---|---|---|
   | 1 | +5 V | **never connected** |
   | 2 | TX (out) | the adapter's RX |
   | 3 | RX (in) | the adapter's TX |
   | 4 | CTS (in) | the adapter's RTS, if it has one |
   | 5 | RTS (out) | the adapter's CTS, if it has one |
   | 6 | GND | GND |

   The signals are 3.3 V. The connector type depends on the carrier board. PX4 maps TELEM2 to `/dev/ttyS1` (USART3, with flow control) on this board.

C4. **The parameter setup, set (not only read) on this board, in QGroundControl:**
1. **The airframe:** a generic quadrotor X (Vehicle Setup → Airframe), then reboot.
2. **The sensor calibrations:** accelerometer, gyroscope, magnetometer (Vehicle Setup → Sensors), so that EKF2 runs as on a vehicle.
3. **The parameters:**

   | Parameter | Set to |
   |---|---|
   | `UXRCE_DDS_CFG` | TELEM2 |
   | `SER_TEL2_BAUD` | 921600 |
   | `UXRCE_DDS_DOM_ID` | 0 |
   | `UXRCE_DDS_SYNCT` | 1 |
   | `UXRCE_DDS_PTCFG` | 1, Localhost-only (restricts the agent's participant to 127.0.0.1; reboot required; see "One ROS distro on the vehicle's side") |
   | `MAV_SYS_ID` | 2 (so the scripts' ID check stays as it is) |
   | `SDLOG_MODE` | 1 |

4. **Then reboot** (Parameters → Tools → Reboot Vehicle) and wait until QGroundControl has reconnected.
5. **Then steps 9 and 10 as written:** read every parameter of the table (R2), including the two read-only ones, and `logger status` (R3).

**The analysis:** `analyze_step4.py … --fc cube-orange-plus --ulog <the .ulg>`. The tool reads the ULog's `ver_hw` and `ver_sw`, and refuses if they are not `CUBEPILOT_CUBEORANGEPLUS` and the v1.17.0 hash. An Orange and an Orange+ log are not confused either way. A Cube archive cannot be mistaken for a 6C one. For the 6C session later: `--fc 6c`.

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
9. **Read these out and note them** (R2), without changing anything except `SDLOG_MODE` (step 10) and `UXRCE_DDS_PTCFG`:

   | Parameter | Expected | Why |
   |---|---|---|
   | `MAV_SYS_ID` | 2, as found on 2026-11-26 | The node logs the vehicle's ID from `vehicle_status`; the smoke run checks for 2 (dry mode sends no command) |
   | `UXRCE_DDS_CFG` | TELEM2 | The agent's port |
   | `SER_TEL2_BAUD` | 921600 | The link rate §4 assumes |
   | `UXRCE_DDS_DOM_ID` | 0 | Must equal the `ROS_DOMAIN_ID` on the board (`step4_board.sh` uses 0; set `STEP4_DOMAIN` if not) |
   | `UXRCE_DDS_SYNCT` | 1 | The time sync: the analysis needs it, and the smoke run stops on 0 `timesync_status` messages |
   | `UXRCE_DDS_PTCFG` | 1, Localhost-only (**set it** if not, then reboot: `reboot_required`) | PX4 creates the agent's DDS participant from its own XML; only this parameter restricts that participant to loopback, so the node (loopback only) can discover it. With 0 the smoke run stops (Cube session attempt 1, 2026-12-11) |
   | `SDLOG_MODE` | 1 (step 10) | Whether PX4 logs while disarmed |
   | `SDLOG_PROFILE` | the default bit set | `offboard_control_mode` (10 Hz), `trajectory_setpoint` (5 Hz) and `timesync_status` (1 Hz) are in the default profile |
   | `COM_OF_LOSS_T` | read only (SITL: 1.0 s) | Offboard-loss timeout: not used in this session (nothing enters Offboard), needed for the later flights (`real_link_plan.md` §7's open items) |
   | `COM_OBL_RC_ACT` | read only (SITL: 0) | The action on Offboard loss: as above, recorded now for the later flights |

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
    # terminal 2: the agent on TELEM2. What restricts its participant to this board is UXRCE_DDS_PTCFG = 1 (step 9);
    #   FASTRTPS_DEFAULT_PROFILES_FILE stays on the line as tested, but has no effect on PX4's participant
    source /opt/ros/humble/setup.bash
    FASTRTPS_DEFAULT_PROFILES_FILE=~/x500_hil/hilk/app/kria-pynq/board_px4cl/fastdds_localhost.xml \
      MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600 2>&1 | tee /dev/shm/step4_agent_$(date +%H%M%S).log
    #   (the agent's console goes to /dev/shm, not to the SD card: a tee that blocks on the card would block the agent,
    #   the live link to the 6C; step4_board.sh copies it into each archive, and step 15 copies it at the end)
    #   wait until PX4 has connected: the agent prints "session established" and "participant created"; the MAVLink
    #   console's `uxrce_dds_client status` shows it running and connected. (Its "Localhost only" line is printed only
    #   for the UDP transport, not over serial: uxrce_dds_client.cpp:929-941 at d6f12ad. Over TELEM2 the evidence is
    #   UXRCE_DDS_PTCFG = 1 in R2, read after the reboot, and the smoke run's agent-socket check.)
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

12. **The smoke run (R4):** 60 s, with the same checks as the runs (the list in step 14), plus one:
    - **the agent's UDP sockets:** the agent's log does not show its DDS interfaces (v2.4.3 prints "participant created" only), so the script reads the sockets the agent's process holds (`ss -uanp`, no sudo). PASS means loopback and the discovery multicast group only.

    **If it prints "STOPPED":** stop the session and send the output (R4) as it stands. No retries with changed settings. For example, 0 `timesync_status` means `UXRCE_DDS_SYNCT` isn't 1, or the export is missing.

13. **During each 300 s run, in the MAVLink console:** type `uxrce_dds_client status` once in the middle of the run. Note the two lines `Payload tx: … B/s` and `Payload rx: … B/s` (R5). tx is PX4 → agent (down); rx is agent → PX4 (up). These are the measured bandwidth, payload only. (The UART's own byte counters, `/proc/tty/driver/usbserial`, are root-only on Linux: checked on the PC, not on the board. So without `sudo`, PX4's figures plus the analysis's estimate from the message counts are what this session has.)

### After the runs
14. **What `step4_board.sh runs` prints:**
    - each run's verdict lines, then "ALL 3 RUNS PASSED their checks";
    - or "STOPPED at once" after a failed check, with no further run. Then stop and send the output (R6).

    **It stops at once on any failed check** of `step4_check.py` (the same in `smoke` and `runs`; go-session0-logging 3.3, go-session0-tickcount 3):
    - **the run:**
      - a node exit other than 0;
      - not completed as a dry run;
      - a vehicle_command count other than 0;
      - a DDS decode error;
      - a wrong vehicle ID;
      - a solver-thread error;
    - **PX4 and the topics:**
      - PX4 armed or in Offboard;
      - odometry, local position, `vehicle_status`, `timesync_status` or failsafe flags received 0 times;
    - **the ticks:**
      - missed ticks above 1 %;
      - the tick accounting: the `counts.csv` tick-timer count must equal the ticks plus the firings outside the dry phase, at most 1 before and 1 after;
      - the server's rows not matching the requests sent;
      - the stages log against the counters;
    - **the timing gates:**
      - ready p99 above 42 ms;
      - late above 1 %;
      - 3 or more consecutive late;
      - d_node p99 above 12 ms;
      - a callback above 20 ms;
    - **the timers:**
      - a stream-timer gap above 60 ms;
      - a tick-timer gap above 100 ms;
      - the stream rate outside 50 Hz ± 1 %;
      - setpoints, offboard modes and stream rows not agreeing;
    - **completeness:**
      - log rows dropped;
      - writer errors;
      - dropped events or console lines;
      - a raw log not whole;
      - the stages log not sane;
      - a required input missing or unreadable.

    **A failed check in any run, run 1 included, ends the session. No retries, and no rerun with changed settings without a go.** Send the output as it stands (R6).

    **Reported, never gated** (INFO lines):
    - the fixed-hover ticks (see "Without a valid position" below);
    - the writer's step times;
    - the chunk margins;
    - the console queue;
    - memory and page faults;
    - mid-run open files;
    - the I/O maxima.

    **Each run folder also holds `proc_before.txt` and `proc_after.txt`:** read-only snapshots of the board's CPU and memory and of the agent's process (CPU and RSS; it runs as `ubuntu`, so no root is needed). The analysis reports them.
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
    python3 app/x500/analyze_step4.py <run1> <run2> <run3> --ulog-csv ~/nmpc_sim/logs/x500_sitl/step4/ulog_csv \
      --ulog ~/nmpc_sim/logs/x500_sitl/step4/<log>.ulg --fc 6c \
      --synct 1 --payload-tx <tx1>,<tx2>,<tx3> --payload-rx <rx1>,<rx2>,<rx3>
    #   (the Cube rehearsal: --fc cube-orange-plus; the tool refuses if the ULog's ver_hw / ver_sw disagree)
    #   per run and pooled; one ULog for the session (each run uses the samples in its own window); a run whose
    #   up-link match is below 95 % is reported and left out of the pooled p99
    ```

## The read-outs to send back
- **R0 (the Cube rehearsal only):** the `ver all` output after flashing (C1).
- **R1:** session 0's archive `step4_rehearsal_*.tar.gz` (step 5), and its last lines.
- **R2:** the parameter values of step 9, including `UXRCE_DDS_PTCFG`.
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
**Two possible states, and which one occurs is seen in the session:**
- **The odometry is invalid** (a non-finite field, an unsupported frame, or stale): the node builds each request from a fixed hover state at the reference start. Those ticks are labelled in the dry log (`dry.npz`, column 2).
- **The odometry is finite but meaningless.** This is the likely case. In PX4 v1.17.0, EKF2 publishes `vehicle_odometry` with the filter's own position after every filter update, with no validity gate (`src/modules/ekf2/EKF2.cpp:1680-1688`, checked 2026-12-11; the earlier text here assumed otherwise). Without horizontal aiding, that position is a stationary value near the EKF origin. The node then takes the state as valid and solves from it; those ticks are not fixed-hover ticks.

**What to expect in the lab runs** (either case):
- any number of fixed-hover ticks, from none to all;
- the supervisor's dry-mode event, logged once, and nothing further per tick: "stale: invalid bridge state" in the first case, a geofence or stale reason in the second;
- `step4_check.py` prints their count as an INFO line in `smoke` and `runs`, and no lab-mode check gates them;
- the check "no fixed-hover ticks while the bench odometry is valid" is rehearsal-only (the bench replays a valid flight);
- the timing gates include these ticks (below).

**Shown on the PC** (go-step4-lab-session §3.1): a 300 s dry run with no PX4 input at all, against a fake solve server.
- **The ticks:** 6000 of 6000 were fixed-hover ticks.
- **The events:** 5 in total, none dropped.
- **Passed:** every timing gate, the tick accounting, the timer and completeness checks.
- **Failed, and only these:**
  - the checks that need PX4's topics (received counts, vehicle ID, armed/Offboard);
  - the records only the board produces (the server's CSV, the DDS decode count).
- **A limit:** the fake server answers at once, so this run's timing says nothing about the PL chain. That was measured in session 0.

**Why the timing stays valid in both cases:**
- the PL solve runs a fixed number of iterations whatever its input (`hls_pso.cpp`: no early exit);
- on the PC, the C model's median solve time differs by at most 0.05 ms between real states, this fixed hover state and extreme states; the board's PL run time over 16 000 HIL-K solves spans 18.55 to 18.82 ms (p1 to p99). See `sitl/solve_time_input.py` and `cpp_node_plan.md` §4.7;
- the measured server compute and PL times are what the chain needs.

**Option for later** (`real_link_plan.md` §7 step 7): repeat a 15 min dry run with OptiTrack. With Motive and the bridge running, and `EKF2_EV_*` set as procedure §10 describes, EKF2 has a position and the vision stream also loads the up-link as in flight. Recommended once step 7 is done.

## One ROS distro on the vehicle's side
**The only DDS participants on the vehicle's domain** are the agent and the board's Humble node. A Jazzy participant from the PC would bring the `Gid` size mismatch.

**Enforced in two layers:**
- **The node:** `ROS_LOCALHOST_ONLY=1`, set by `step4_board.sh`.
- **The node:** also the Fast DDS profile `fastdds_localhost.xml` (UDP on the loopback interface plus shared memory), through `FASTRTPS_DEFAULT_PROFILES_FILE`.
- **The agent's participant:** PX4's `UXRCE_DDS_PTCFG = 1` (Localhost-only). PX4 creates that participant itself, by sending the agent an XML definition (`uxr_buffer_create_participant_xml`, `src/modules/uxrce_dds_client/uxrce_dds_client.cpp:259-307` at d6f12ad); with `PTCFG = 1` the XML carries a UDPv4 transport whitelisted to 127.0.0.1 and no builtin transports (so no shared memory between the agent and the node).
- **The profile does not reach the agent's participant:** a participant created from PX4's XML does not take the default profile. In the Cube session's first attempt (2026-12-11, `PTCFG = 0`, the profile given to the agent) the agent's sockets were on `0.0.0.0` and every interface, and the node received nothing. The profile stays on the agent's start line, as tested; it has no effect there.
- **Why this was missed earlier:** the profile was validated with Humble demo nodes (and session 0's `bench_pub.py`), which create their participants from the default profile.

**Why this one:**
- a separate `ROS_DOMAIN_ID` alone would not stop a PC tool that happens to use the same ID;
- a Humble container on the PC would also be safe, but is only needed for live monitoring, which step 4 does not need.

**The check:** the node's summary counts Fast DDS decode errors from its log (`arena.json` → `dds_decode_errors`). A stray participant shows there.

**The mocap forwarder (step 7, later):** OptiTrack's pose must reach PX4 as `vehicle_visual_odometry` through the same agent. A forwarder on the board would have to be a Humble process too, inside the same localhost-only profile, fed from the PC by a non-DDS channel (UDP or TCP) so that no PC participant joins. Not built yet.
