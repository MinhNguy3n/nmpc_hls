# X500: the vehicle-rate bench (spec, fixed before any run; 2026-12-07, go-callbacks-vehicle-bench section 3)

**Label:** bench (board, replayed inputs at vehicle rates, no plant). It is a timing test only: no tracking claim and no flight claim.

## Purpose
HIL in SITL at RTF 0.5 gives the board's node half the vehicle's messages per wall second. That understates the main thread's load, about 19 % against about 35 % estimated at RTF 1.

This bench runs the node in real time at the vehicle's message rates and judges the node's timing there.

## What runs
**On the board:**
- **The node:** `arena_node.py` under real rclpy (Humble), with:
  - `--system-time`: no `/clock`, `use_sim_time` off, as on the vehicle;
  - live against the W8 server (`serve_px4cl.sh overlay-px4cl-w8`);
  - the HIL-K arguments (C3N W8, `--ref-start`, `--state-est n2b`, `--charge-fixed 0.037`, `--gc-pause-active`, `--gt-off`);
  - the default switch interval;
  - `cpu-sleep-0` enabled.
- **The input side, `bench_pub.py`:** it stands in for the uXRCE-DDS agent. It plays a recorded HIL W8 flight (`params/bench/bench_hilw8_c3n_<ref>_seed<s>.npz`, from `bench_inputs.py`) at RTF 1, re-stamped to the board's system clock:

  | Topic | Rate | Source |
  |---|---|---|
  | `/fmu/out/vehicle_odometry` | 100 Hz | the node's recorded arrivals |
  | `vehicle_local_position` | 50 Hz | the PX4 log's `ax`/`ay`/`az` on a 20 ms grid |
  | `vehicle_status`, `failsafe_flags` | 2 Hz | the recorded values, held |
  | `vehicle_land_detected` | 1 Hz | reconstructed from the arm and disarm times |

  Its sink counts what the node publishes on `/fmu/in/*`. Nothing else consumes it: no PX4, no plant, no closed loop.

**On the PC, `bench_mocap.py`** (the Jazzy image, ROS_DOMAIN_ID 42) publishes the recorded mocap pose (ground truth, 100 Hz) over the cable, aligned to the board's playback through `/bench/sync`. Its capture stamps are in the board's clock: the offset is estimated as min(PC receive − board send) over the sync messages.

**The node's own sequence:** it enters the active phase as in HIL, through preflight, takeoff, hover and active. That gives at least 800 active ticks (40 s). The whole flight takes about 63 s.

## Safety
- The 6C is off or TELEM2 unplugged.
- `bench_board.sh` refuses if any of these runs on the board:
  - a uXRCE-DDS agent;
  - Gazebo;
  - an `arena_node`;
  - `hilk_runner`.
- It also refuses if the server is not the W8 one.
- `bench_pub.py` refuses if any `/fmu/in/*` subscriber is visible before its own sink exists, which would mean a PX4 or an agent on the network.
- The node's commands (arm, mode, land) reach no vehicle.

## Measured, per run
**Gates** (unchanged from HIL-K):
- the run completes, with at least 800 active ticks;
- ready p99 ≤ 37 ms;
- at most 8 of 800 ticks late (ready > 37 ms);
- fewer than 3 consecutive late ticks;
- d_node p99 ≤ 12 ms.

**Also reported:**
- the stage table;
- the split: out, server text, back (the server's stamps);
- the callbacks inside the solve window;
- the main thread's load by callback kind (wall and CPU time);
- the stall report;
- RSS (the node's points);
- board CPU and node RSS (`bench_pub.py`'s sampler);
- the achieved rates: sent by the publisher, received by the node, published by the node.

## Runs
1. **Baseline:** the current node (no `--lean-callbacks`), R1 seed 6 and R2 seed 6. The gates are reported, not used to stop.
2. **Option 2:** `--lean-callbacks`, three runs: R1 seed 6, R2 seed 6 and R1 seed 7. **Each must pass every gate.** Before them, `replay_board.sh identity "--lean-callbacks"` must pass on the board: the slice identity replay plus `lean_check.py` on the board's numpy.

## Tools
| Where | Tool |
|---|---|
| board | `bench_board.sh` (`baseline`, `opt2`, `one REF SEED [ARGS]`) |
| PC | `app/x500/sitl/bench_mocap.sh` (the mocap side), `app/x500/analyze_bench.py` (the evaluation) |

**The PC dry run** (2026-12-07): the same tools on the PC, with the W3 C model as the server and DDS domain 77, localhost only. Both nodes completed with 800 active ticks; the inputs went out at 100 / 50 / 2 / 2 / 1 Hz; mocap arrived at 100 Hz.
