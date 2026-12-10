# X500 vehicle node in C++ (rclcpp): plan, design and identity record

**Label:** plan and desk/PC work. Every result comes from the replay harness (recorded inputs), or later from SIL. None of it is a flight claim.

**Go:** `.copilot/chats/2026-12-09-claude-to-claude-x500-go-cpp-node.md`.

**Scope:**
- one configuration, the one that flies: C3N-F2;
- built and checked on the PC up to identity with the Python node (`app/x500/sitl/arena_node.py`) and a SIL smoke run;
- the board build, the vehicle-rate bench and HIL-K with this node come in the next go.

## 1. What is ported, what is not
**The configuration:**
- `--mode px4cl`, W8 at the server (`--remote HOST:PORT --remote-model px4cl_x500_est_h0_W8_axis`);
- the model point `x500_est_h0`;
- `--ref R1|R2 --yaw-mode tangent --ref-start --state-est n2b`;
- staleness limits 30 ms (odometry), 80 ms (ax/ay), 3 ticks;
- `--charge-fixed 0.042` (a parameter);
- HIL miss limits as now (3 consecutive, 1 %);
- `--remote-deadline 0.05`;
- `--stream-lead 0`.

**The lean callbacks** are the semantics ported: the Python lean path is identical in output to the original (`lean_check.py`, `test_node_replay.py`).

**Two clocks, chosen by a parameter:**
- `--system-time`: the vehicle and the bench;
- `/clock` sim time: SITL and HIL-K.

**Ported unchanged in behaviour:**
- the callbacks;
- the 20 Hz tick;
- the solve hand-off;
- the HIL miss and hold logic (`hil_setpoint`);
- the 50 Hz stream with the whole phase machine (preflight with its mode and arm commands, takeoff and settle, hover_start, active, hold_end, land, done);
- the supervisor (`check_lean`), including the mocap staleness stop and the stale guard;
- N2b;
- the link client's text protocol, with its timeouts and owed replies;
- the logs.

**Not ported** (they stay in the Python node, the SITL research tool):
- the modes b0, b1, axis, stale, nmpc, excite, excite_hi, nmpc_hover and stall;
- the stress options and `--stream-lead`;
- the drawn charge (`board_distribution`, `--charge-times`);
- the in-process solvers;
- the GC options;
- `--stall-at`;
- `--switch-interval`;
- `--clock-topic` (a ROS remap does the same).

**The drawn charge in the harness only:** the committed slice reference was recorded with the drawn charge. The harness can feed the node core a recorded sequence of charges, taken from the Python node's own draws. The node itself has only the fixed charge.

## 2. Design
### 2.1 Layers
```
app/x500/cpp/                         ament_cmake package x500_cpp_node (also builds with plain CMake, no ROS)
  include/x500/*.hpp                  the core library x500_core: no ROS, no I/O of its own, no threads
  src/core/*.cpp
  src/harness/replay_main.cpp         x500_replay: the lockstep harness (no ROS)
  src/ros/node_main.cpp               x500_node: the rclcpp shell (built only when ament_cmake, rclcpp, px4_msgs are found)
  include/x500/tcp_link.hpp           the shell's link client (POSIX TCP; ROS-free, tested on its own)
  tests/core_tests.cpp                C++ unit tests + the Python/numpy vector file (own CHECK macros; no framework)
  tests/link_tests.cpp                x500_link_test: the link client against a scripted local server
  (tests/, not test/: the repository's .gitignore excludes every directory named test)
```

**The core library holds:**
- the callbacks' state handling;
- N2b and its buffers;
- the tick (xref, charge, request text);
- the rollout (`px4cl_fast`'s scalar model);
- plan sequencing and setpoint interpolation;
- the supervisor, the stale guard and the phases;
- the link's request and reply text;
- the log buffers.

Every function takes its times as arguments, through an `Env` interface with four reads:
- `now()`: the node's time;
- `mono()`: the monotonic wall time;
- `thread_cpu()`;
- `perf()`.

Messages go out through an `Out` interface with three calls: `setpoint`, `offboard_mode` and `vehicle_command`.

**The shell** contains:
- the rclcpp node, its subscriptions and publishers;
- the 50 ms tick and 20 ms stream timers, on the node's clock;
- the TCP socket to the server;
- the solver thread;
- the log writer at exit.

### 2.2 Threads and the hand-off
1. **The executor thread** (a `SingleThreadedExecutor`, as rclpy's single thread) runs every subscription and both timers, so the core's state is touched by one thread only. The tick builds and sends the request itself (as the Python HIL path does since 2026-12-06), then posts the job to the solver thread.
2. **The solver thread** waits on a condition variable. It then:
   - reads the reply (blocking, with the deadline counted from the send);
   - parses it;
   - updates the sequencer;
   - rolls the plan out (25 RK4 steps, microseconds);
   - builds the setpoint tables;
   - stores the plan and clears the in-flight mark under the **plan-store mutex**.

   The plan-store mutex guards the plans, the expected `t_apply`, the in-flight set and the sequencer. Every critical section is a few map operations: the stream and the supervisor never wait on a solve. There is no GIL, so a reply no longer waits for the executor thread to release one.
3. **The harness** runs the same core with no threads: it calls the tick, then the same completion function with the recorded reply (lockstep), with times injected from the tape.
4. **Stalls:** the Python stall report is ported (the largest gap between callback entries and between stream publications, per phase). Each callback's span and thread CPU time go to `cbspans`, as now.

### 2.3 Clocks
- **Sim time:** `use_sim_time` is on. `now()` is the node clock's nanoseconds × 1e-9 (as rclpy). The timers are made with `rclcpp::create_timer(node, node->get_clock(), …)`, which exists in both Humble and Jazzy.
- **System time:** `use_sim_time` is off, and `now()` reads `CLOCK_REALTIME` directly as nanoseconds × 1e-9 (as the Python lean path's `time.time_ns()`). The timers are on the node's ROS clock (= system time).
- **The monotonic, thread-CPU and perf stamps** are `CLOCK_MONOTONIC`, `CLOCK_THREAD_CPUTIME_ID` and `CLOCK_MONOTONIC` in double seconds, so the stage columns are directly comparable with the server's stamps.

### 2.4 QoS
As the Python node, so that identity is about arithmetic and logic, not queueing:
- **PX4 topics:** best effort, transient local, KEEP_LAST 1;
- **mocap:** reliable, depth 50;
- **ground truth:** sensor-data QoS.

A deeper odometry queue is a separate, later change, measured on the bench.

### 2.5 Logs
- **During the run (since go-cpp-board 2.1):** every log is a bounded chunk. Its memory is reserved once, for 10 s of rows at the highest expected rate, and an add never reallocates: past the reserve it drops the row and counts it, which `node_summary.json` reports.
  - **The writer thread** (`x500_writer`) swaps each chunk with an empty spare every 1 s (a pointer swap under the log's lock).
  - **What it writes:** it appends the rows to `raw/<log>.f64` (columns in `raw/logs.json`), the events to `raw/events.jsonl` and every thread's CPU time to `raw/threads.csv`, then calls `fdatasync`.
  - **A kill or power cut** loses at most the last second.
  - **N2b** reads its last 40 stream rows from its own ring, not from the log.
- **At exit**, the shell writes `raw/<log>.npy` (float64, the Python node's columns) and `node_summary.json`: result, events, supervisor, counts, the HIL summary inputs, stalls, RSS points, and cpuidle at start and end.
- **The adapter** `app/x500/sitl/cpp_arena.py` (Python, tested) turns that directory into the Python node's layout:
  - `<log>.npz` as `np.savez_compressed` writes it;
  - `odom.npz` from the raw odometry fields, by `state_bridge.odometry_to_state` (exactly as the Python lean node does after its run);
  - `cbspans.npz` with its kinds;
  - `arena.json`, with the same fields and the same summary functions (`link_stress.chain_summary`, `hil_summary`).

  `analyze_hilk.py` and `analyze_bench.py` then run unchanged.
- **Python-only fields:** `rss.*.gc_freeze_count` is 0 and `stalls.gc_full` has `n` = 0, labelled "C++ node: no garbage collector".

### 2.6 Arithmetic rules (identity)
**Compile flags:** `-O2 -ffp-contract=off -fno-fast-math -fno-builtin-sin -fno-builtin-cos -fno-builtin-sincos` (`-fexcess-precision=standard` is implied on x86-64 SSE2). Doubles where Python uses float64; float32 only where a message field is float32.

**Why the three `-fno-builtin` flags:** without them, GCC merges `cos(a)` and `sin(a)` of one argument (`references.ref_p`) into one `sincos()` call. glibc's `sincos` differs from its `cos` by one ulp on some arguments. Python calls `cos` and `sin` separately. This was found on the slice: one `xref` value of 33 000 in the `solves` log. With the flags, the node calls the same two functions Python calls, so this is not a libm exception (§4.2).

**Each Python or numpy operation on the identity path is reproduced:**

| Python or numpy | C++ |
|---|---|
| `float % float` (`wrap_pi`) | CPython's `float_rem` (`fmod`, then the sign rule) |
| `min`/`max` of two floats | Python's rule: the first argument unless the second compares strictly smaller or larger, which also fixes NaN |
| `math.hypot(a, b)` (`px4cl_fast._deriv`) | CPython 3.10's own algorithm (`vector_norm`), not libm. Checked bit for bit against `math.hypot` on random and recorded inputs |
| `np.hypot` (diagnostics only) | libm `hypot`, as numpy calls it |
| `np.interp` (N2b) | numpy 1.21's `arr_interp`, with `binary_search_with_guess` and the exact-hit and NaN branches |
| `np.nan_to_num`, `bisect_right` | ported |
| `math.degrees` | `x * (180/π)` (CPython; checked: `x / (π/180)` differs on 11 % of inputs) |
| `math.radians` | `x * (π/180)` |
| `int(math.floor)`, `math.ceil` | as Python |
| `%.9g` request text, `%.Nf` in event strings | `snprintf`, correctly rounded like Python's formatting; NaN written as `nan`, never `-nan` |
| reply parsing | `strtod`, correctly rounded like Python's `float()` |
| `np.linalg.norm` (takeoff settle only) | `sqrt(x0² + x1² + x2²)`: equal to numpy's (OpenBLAS `ddot`) on 22 000 vectors on the PC. Not on the request path |
| `T @ v` (lpos acceleration, NED → ENU) | the `0.0 + …` sum, as `_mv3`: equal to numpy's matmul on every signed-zero case |

- **The sums in `_mv3`/`_mm3`** start from `+0.0`, so signed zeros match the numpy path.
- **Euler-angle rates** (`np.linalg.solve`) are not used by any output of the node. Only the odometry log has them, and the adapter computes it in Python.
- **The board (aarch64):** GCC's default `-ffp-contract=fast` may fuse multiply-adds in numpy's C code (`np.interp`), in OpenBLAS, or in CPython's `math.hypot`. The C++ node keeps `-ffp-contract=off`. Identity on the board (next go) is therefore an open check, not assumed: where the board's Python or numpy fuses, the difference is listed and resolved there. The vector file (`cpp_vectors.py` → `x500_core_tests`) localizes such a difference to one function before any replay.
- **The checks of these rules:** `cpp_vectors.py` writes, from this machine's Python and numpy, bit-for-bit cases for:
  - `math.hypot`;
  - `np.interp`, with duplicate times, exact hits and the ends;
  - `wrap_pi`, `%.9g` and `repr`;
  - `odometry_lean`, on the bench inputs' recorded odometry and edge cases;
  - `tilt_deg`;
  - the rollout;
  - `T @ v` and the norm.

  `x500_core_tests` checks them: about 170 000 cases, all equal on the PC (Python 3.10.12, numpy 1.21.5, glibc 2.35) and in the Jazzy image (Python 3.12.3, numpy 1.26.4, glibc 2.39).

### 2.7 Identity procedure
**The tape:**
- `app/x500/sitl/cpp_tape.py` runs the Python node in lockstep: `node_replay.py`'s driver for replay-format inputs, and a lockstep bench driver for the bench inputs, which replays the whole flight from preflight.
- A tap records every delivery to the node in order: the time, the event kind and the message fields as the node sees them (float32 message fields as their float32 values).
- It also records every reply text the stub server returned and the charges drawn.

**The Python reference:**
- the requests (text);
- the x sent;
- the stream rows;
- every published message (setpoints, offboard modes, vehicle commands; fields and order);
- the per-tick logs (`ticks`, `solves`, `tickx`, `hil`) without their wall-time columns.

**The C++ side and the comparison:**
- `x500_replay TAPE OUT` runs the core on the tape and writes the same quantities.
- `cpp_identity.py` compares them **bit for bit**: float64 bytes, float32 bytes, and text.
- **Determinism:** the bench driver serves the node's wall-clock reads (`time.monotonic`) from the replay clock, because the preflight's command throttle reads it. The harness uses the tape's times for both clocks.

**Inputs, in the go's order:**
1. the slice `slice_R1_seed6_60` against its committed reference (drawn charge, from the tape) and with the flying configuration;
2. `hilw8_R1_seed6`, `hilw8_R2_seed6`;
3. the six bench inputs, with the stub's replies taken from each input's recorded HIL W8 run, by k.

**Off-nominal paths:** `cpp_tape.py` also perturbs the inputs, identically on both sides:
- `--drop-odom`;
- `--gap odom|lpos|mocap:A:B`;
- `--timeout-ks`: the stub withholds a reply, so the read times out, and sends it late before the next one.

**The link client's socket side** (owed replies, the deadline, error lines) is tested separately: `x500_link_test` runs it against a scripted local server.

**The libm exception list** is in §4.2 (empty, ideally).

## 3. Files
**C++** (`app/x500/cpp/`):
- the package files: `CMakeLists.txt`, `package.xml`;
- the headers, `include/x500/`: `pyarith.hpp`, `model.hpp`, `vehicle.hpp`, `plan.hpp`, `logbuf.hpp`, `node_core.hpp`, `tcp_link.hpp`;
- the core, `src/core/`: `pyarith.cpp`, `model.cpp`, `vehicle.cpp`, `plan.cpp`, `logbuf.cpp`, `node_core.cpp`;
- the harness `src/harness/replay_main.cpp` and the shell `src/ros/node_main.cpp`;
- the tests, `tests/`: `core_tests.cpp`, `link_tests.cpp`.

**Python and scripts** (`app/x500/sitl/`):

| File | Purpose |
|---|---|
| `cpp_tape.py` | the lockstep tape and the Python reference, with the perturbations |
| `cpp_identity.py` | the comparison |
| `cpp_identity_all.py` | every input of the go |
| `cpp_vectors.py` | the bit-for-bit vectors |
| `cpp_arena.py` | the adapter to the Python node's layout |
| `cmodel_server_check.py` | the SIL link server against the in-process solver |
| `cpp_bench_dry.sh` | the PC dry run at vehicle rates |
| `specs/cppsil.txt` | the SIL smoke spec |

**Changed:**
- `sitl/arena_session.sh`, `sitl/batch.sh` and `docker/run_px4.sh`: `NODE_IMPL=cpp` with `CPP_SOLVER`, and the build mounted read-only;
- `app/kria-pynq/board_px4cl/stage_hilk.sh`: the C++ sources, the identity tools and the check script are staged; still nothing starts.

**Also new:**
- `app/x500/test_cpp_node.py`;
- `app/kria-pynq/board_px4cl/cpp_board_check.sh`;
- this file.

**Builds** (outside the repo, `~/nmpc_sim/x500_cpp/`):
- `build_native`: GCC 11, no ROS;
- `build_jazzy`: in the image;
- `build_humble`: the PC's Humble, with `humble_ws`, a `px4_msgs` 2.0.1 build.

## 4. Results
### 4.1 Identity (PC, 2026-12-09)
**Setup:**
- the C++ core and harness built natively (GCC 11.4, glibc 2.35);
- the Python reference: `arena_node.py` in lockstep under the PC's Python 3.10.12 and numpy 1.21.5;
- the flying configuration: `--charge-fixed 0.042 --gc-pause-active --lean-callbacks`;
- the default configuration: `node_replay`'s, with the drawn charge taken from the tape.

**Compared bit for bit, every item on every case:**
- the request texts;
- the x sent;
- every published message;
- the stream, ticks, solves, tickx, hil, stages (k), lpos, mocap, status, fs and odom logs, without their wall-time columns;
- the events, the supervisor, the result and the counters.

**`cpp_identity_all.py`:**

| Input | Configuration | Ticks | Messages (setpoints / offboard / commands) | Result |
|---|---|---|---|---|
| slice_R1_seed6_60 | default, **also vs the committed reference** | 60 | 155 / 155 / 0 | identical; reference pass |
| slice_R1_seed6_60 | flying | 60 | 155 / 155 / 0 | identical |
| hilw8_R1_seed6 | default, flying | 800 each | 2005 / 2005 / 0 | identical |
| hilw8_R2_seed6 | default, flying | 800 each | 2006 / 2006 / 0 | identical |
| bench R1 s6, R1 s7, R1 s8 | flying; the whole flight (preflight to landing) | 800 each | 2835 / 2835 / 2, 2837 / 2837 / 2, 2837 / 2837 / 2 | identical |
| bench R2 s6, R2 s7, R2 s8 | flying; the whole flight | 800 each | 2827 / 2827 / 2, 2829 / 2829 / 2, 2829 / 2829 / 2 | identical |

The same 12 cases are also identical inside the Jazzy image (Python 3.12.3, numpy 1.26.4, glibc 2.39, GCC 13.3 build).

**Off-nominal paths** (perturbed tapes, flying configuration, all identical):

| Perturbation | Path exercised |
|---|---|
| bench R2 s7, `--gap mocap:12:12.25` | mocap staleness stop → hold → land (NAV_LAND) |
| bench R1 s6, `--timeout-ks 200,201,202` | 3 HIL timeouts ("holding plan 199") → deadline stop → land |
| bench R1 s8, `--timeout-ks 40,41,100,300,301,500` | 6 isolated or paired misses; the flight completes |
| bench R2 s6, `--gap odom:20:20.2` | stale-odometry ticks (no solve, plan held), then the odometry-age stop |
| hilw8 R1, `--gap lpos:10:10.4 --gap lpos:25:25.12` | ax/ay stale → 3 N2b fallbacks → the stale-guard trip (its reason text with `repr` limits) |
| bench R1 s6, `--drop-odom rand:0.3` | 28 stale ticks, the flight completes |

**Tests:**
- `x500_core_tests`: 47 checks plus about 170 000 vector cases;
- `x500_link_test`: 6 checks;
- `app/x500/test_cpp_node.py`: 6 tests (the slice against Python and the reference, two perturbed slices, a negative check, the adapter).

### 4.2 libm exceptions
**None.** Every transcendental call on the identity path uses the same libm function as Python, or CPython's own algorithm (`math.hypot`). The one difference found, `sincos`, was a compiler transformation, removed by the flags of §2.6.

### 4.3 Notes
- **Body-frame odometry velocity (`velocity_frame` 3): refused (go-cpp-board 2.2).** The Python node computes `T @ (R @ v)` with numpy matmul, i.e. OpenBLAS `dgemv`. On 6000 vectors (`cpp_vectors.py` kind 11) it matched neither plain sums (30 % equal) nor an FMA chain (45 %): it depends on the CPU's BLAS kernel. So the C++ node refuses that frame. The state is invalid with that reason, and an event is logged once, which gives the supervisor's "invalid bridge state" stop in flight. PX4 v1.17 publishes NED. The vectors check the refusal.
- **The SIL path differs from SIL C3N-F2's Python path** (in-process solver, not `hil_link`):
  - the C++ node always uses the HIL logic: a reply late by wall time or past `t_apply` is held, at most 3 in a row;
  - the Python SIL node fails the trial on its first miss.

  With 0 missed ticks the two produce the same requests.

### 4.4 Builds, PC dry run, SIL smoke
**Builds:**
- `x500_node` builds against Jazzy (GCC 13.3, in the image) and against Humble (GCC 11.4, PC native, with `px4_msgs` 2.0.1 built by colcon), with 0 warnings. No API differs between the two distros.
- `cpp_board_check.sh` against that Humble workspace reports every item OK.

**PC dry run at vehicle rates** (`cpp_bench_dry.sh`; bench on the PC, no plant): bench_pub, bench_mocap, the `cmodel` server and `x500_node` on system time in one container.
- **The flight:** R1 seed 6 completes preflight to landing: 800 ticks, 0 missed, 0 timeouts.
- **Received:** odometry 6243 of 6243 sent (100 Hz, none lost), mocap 6242, lpos 3121.
- **`analyze_bench.py`** runs unchanged. Ready p99 8.5 ms and d_node p99 0.25 ms are PC timings: they say nothing about the A53.
- **Node RSS:** 35 → 40 MB.

**The SIL link server:** `cmodel_server_check.py` gives the same replies (useq, J bit for bit) as the in-process solver on all 60 slice requests.

**SIL smoke** (2026-12-09, `specs/cppsil.txt`, `NODE_IMPL=cpp CPP_SOLVER=8`; Gazebo SITL, x500_est_mocap, RTF 0.5). Each run is checked against SIL C3N-F2's run of the same seed:

| Run | Outcome | Ticks | Missed / timeouts | N2b / fallback | 3D RMSE C++ / Python C3N-F2 | Paired difference | Smallest tilt margin C++ / Python |
|---|---|---|---|---|---|---|---|
| R1 s6 | complete | 800 | 0 / 0 | 800 / 0 | 52.8 / 52.6 mm | +0.17 mm | 2.24° / 2.38° |
| R2 s6 | complete | 800 | 0 / 0 | 800 / 0 | 51.6 / 58.2 mm | −6.58 mm | 3.15° / 2.18° |

- **Net contacts:** 0 in both runs. The analysis tools (`analyze_hilk` stages, `rtt_split`, `rss_stalls`, `analyze_c`) ran on the adapter's output.
- **Stage table** (wall ms, median / p99 / max, R1; R2 within 0.4 ms of it):

  | Stage | Median | p99 | Max |
  |---|---|---|---|
  | ready | 7.04 | 8.53 | 10.47 |
  | d_node | 0.13 | 0.20 | 0.21 |
  | RTT | 6.90 | 8.41 | 10.37 |
  | server compute (C model on the PC) | 6.59 | 8.07 | 10.12 |
  | RTT overhead | 0.30 | 0.98 | 1.93 |
  | N2b | 0.020 | 0.036 | 0.049 |
  | post-processing | 0.016 | 0.028 | 0.040 |

- **Tick thread CPU:** median 0.15 ms, against about 7 ms for the Python node on the A53.
- **Stall report:**
  - the largest callback gap per phase is 9–12.6 ms, except R1's preflight (24 ms);
  - the stream gaps are about 41–43 ms wall (= 20 ms of sim time at RTF 0.5), except R1's preflight (121 ms, the wait for fresh mocap; Python C3N-F2 R1 has 118 ms at the same point);
  - there is no garbage collector.
- **RSS:** 36.6 MB entering active, 43.0 MB leaving it, 44.5 MB at the end.
- **The paired differences are descriptive:** one seed each, Gazebo is not deterministic, and the two runs differ in solver path (the link against in-process).

### 4.5 go-cpp-board, the offline gaps (PC)
**The crash path** (`cpp_bench_dry.sh` with `KILL_AT`, `TERM_AT` or `NODE_EXTRA`):

| Run | Result | What survives |
|---|---|---|
| SIGKILL at 40 s, mid active phase | exit 137 | 490 ticks loaded; `cpp_arena.py` rebuilds the summary (outcome incomplete, "node killed"); `analyze_bench.py` runs |
| test-only exception at tick 300 (`--test-throw-at-tick`) | exit 1 | `node_summary.json` with the exception text; outcome incomplete |
| SIGTERM at 40 s | exit 2 | rclcpp's handler ends the loop: the normal path, "stopped by a signal (SIGINT/SIGTERM)" (rclcpp handles SIGINT and SIGTERM in Humble and Jazzy) |

**Timing with the writer:** A/B against `d2450b8`, alternated back to back, two runs each. The four runs overlap on every measure, so there is no visible effect:
- odometry callback CPU median 15–16 µs;
- tick CPU p99 0.41–0.46 ms;
- stream CPU p99 0.17–0.34 ms;
- ready p99 10.9–11.0 ms;
- d_node p99 0.34–0.39 ms.

The writer itself used 0.1 s of CPU over the run; its longest flush took 26 ms, on its own thread.

**Capacity:** each log's chunk holds 10 s at its highest expected rate, and the writer empties it every 1 s, so the run length no longer matters. A row is dropped (and counted) only if the writer stalls for more than 10 s. Node RSS over a run: 35 → 44 MB.

**Identity after the changes:** the 12 cases and the 6 perturbed tapes are still bit-identical. `cpp_identity_all.py --perturbed` now runs all 18, and the bench tapes take their replies from the staged `params/bench/bench_replies_*.npz`, the board's path.

### 4.6 go-cpp-board, the board sessions (2026-12-09/10)
**Session A, the build and identity on the KV260** (`cpp_session_a.sh`):

| Step | Result |
|---|---|
| check | every item OK |
| build | 4:40 with `-j2`, peak 1.96 GB, 0 warnings |
| vectors | all 11 kinds equal against the node's Python (see below) |
| link test | 6 of 6 |
| identity | 12 cases and 6 perturbed tapes bit-identical, with the board's own Python as the reference |

**First attempt and its two findings:**
- **The reference Python:** the node's Python on the board is the PATH `python3`, the PYNQ venv with numpy 1.26.4. The system `/usr/bin/python3` has numpy 1.21.5. The build needs the system Python (ament), and the reference has to be the node's.
- **aarch64 arithmetic:** `np.linalg.norm` goes through OpenBLAS's ARMv8 `ddot`, which fuses, giving `sqrt(fma(z,z, fma(y,y, x·x)))`. That is identical in both of the board's Pythons, so it is reproduced as `np_norm3` with `X500_NORM_FMA` (AUTO: on for aarch64). The system numpy 1.21.5 also fuses `np.interp`; the venv's does not, and the C++ follows the venv. Both are traced, deterministic and covered by the vectors; there is no libm exception.

**Session A, the vehicle-rate bench** (`bench_board.sh cpp`; all six inputs; system time; 42 ms solve charge): all valid, all pass.
- ready p99 23.55–23.74 ms (Python, same inputs: 36.8–38.4);
- 0 late;
- d_node p99 0.90–1.01 ms (Python 8.7–9.0);
- odometry received 100 % (Python 92.6–98.7 %);
- RSS about 24 MB (Python about 105);
- CPU in the active phase, % of one core: executor 9.7–10.1, DDS threads about 1.2 + 1.0, solver 0.7, writer 0.45, total about 13.4;
- 0 log rows dropped; the slowest writer flush took 0.5 s (SD card), on its own thread.
- **Descriptive only:** the §6.2 rule would give ⌈23.74 + 3⌉ + 4 = 31 ms of charge. It is not applied.

**Session B, HIL-K with the C++ node** (46 ms; the runner run with `--node-impl cpp`; the client checks it):
- **Plumbing (stage `hilkCpl`):** ready p99 23.81 ms, 0 late, d_node p99 1.01 ms.
- **Acceptance (`hilkaccC`):** 3 of 3; ready p99 23.77–23.95 ms, 0 late.
- **The 20-run block (`hilkC`):**
  - **primary, against SIL C3N-F2:** **matches**, R1 +1.04 mm, R2 +0.52 mm;
  - **against the Python HIL-K block `hilk2`** (same charge): R1 +0.04 mm, R2 −1.01 mm;
  - **0 late of 16 000**;
  - ready p99 23.9 ms, max 25.6 ms;
  - smallest tilt margin 1.99° (R1) and 2.62° (R2);
  - largest stream gap 43.6 ms wall (= 20 ms of sim time at RTF 0.5);
  - mocap lost 0;
  - RSS at most 25.4 MB.
- **The block's stage-name collision:** the 12-07 diagnostic session had already used the stage name `hilkC`. `batch.sh` skipped R1 seed 6 as done, so that run was made separately under the same name (the evaluation takes the newest run). The old folder is untouched.

**Recordings** (the user's request; `record_cams.py`, `render_run_video.py`):
- HIL-K with the C++ node, R1 and R2 seed 6, four GPU-rendered views;
- the reference drawn as beads before the run, the flown path projected onto each frame;
- folders `rec_hilk_c3n_R{1,2}_seed6_*/video/`.

These are demo runs, not part of the evaluation.

**The first recording attempt was refused.** Without the decode check (`HILK_CHECK=0`), the run command reached the board right after the camera spawn, and the board's runner refused all six attempts with "sim time is not advancing on /clock", although the PC received `/clock` throughout. The same run without cameras was accepted; with `HILK_CHECK=15` both recorded runs were accepted and completed. The cause was not chased (the vehicle has no `/clock`). `specs/rec_hilk.txt` says that `HILK_CHECK=15` is required with cameras.

### 4.7 go-step4-readiness (2026-12-10; desk and PC only)
**The command target (§3.1).**
- **The change:** both nodes take `target_system` and `target_component` from `vehicle_status` (`system_id`, `component_id`). They send no command before a status arrives, and they log the target once, plus on every change.
- **Why:** the 6C has `MAV_SYS_ID` = 2. PX4's Commander rejects a command whose target is neither its `system_id` nor 0, so a node hard-coded to system 1 could never arm it.
- **Identity:** unchanged on all 19 cases (PC native and the Jazzy image), plus a new perturbed case, `pert_sysid2` (a tape whose status carries system 2).
- **SITL check, PX4 with `MAV_SYS_ID` = 2:**
  - `s4sysid2_old`, the 4a76e9d build: refused ("not armed in Offboard within 60 s"; status stayed nav 4, disarmed);
  - `s4sysid2_new`, the new build: logged "target system 2 component 1 (from vehicle_status)", armed, and completed.
- **A pitfall of the check itself:** Commander reads `MAV_SYS_ID` only in its constructor. The first attempt set the parameter after boot, so the old build still armed, and that attempt is invalid. `arena_session.sh` (`PX4_SYSID`) now restarts Commander after `param set` and records `vehicle_status.system_id` in `px4_sysid.txt`.

**Dry mode (§3.2), `x500_node --dry [--dry-duration S]`:**
- no `vehicle_command` publisher is created, and `cmd()` throws if reached;
- setpoints stream at 50 Hz;
- the real tick runs, with no phase machine (phase "dry");
- the supervisor is logged, not enforced;
- with no valid or fresh state, the request is built from a fixed hover state at the reference start, and each such tick is labelled (`dry` log, column 2).

**The up-link markers in dry mode (§3.4).** Every send has timestamp 0, so PX4 stamps it with its receive time. A sequence number goes in two places:
- **`trajectory_setpoint.yawspeed`:** the full number. PX4's flight-mode manager also publishes that topic outside Offboard, though, so the ULog rarely holds the node's samples (SITL: 13 of 616).
- **`offboard_control_mode` flags** `velocity`, `acceleration`, `attitude` and `body_rate`: the number modulo 16, with `position` always set. PX4 reads the other flags only when `position` is clear, so they change nothing. Only the DDS input publishes this topic, so this is the primary match.

**SITL dry checks:**
- **`s4dry2`** (before the `offboard_control_mode` markers):
  - PX4 stayed disarmed and never in Offboard;
  - the up-link could not be matched, which is what found the flight-mode-manager issue.
- **`s4dry3`:**
  - complete ("dry run: 120.0 s"); status only nav 4, disarmed;
  - 0 vehicle_commands; 0 DDS decode errors;
  - the up-link matched in 1201 of 1201 ULog samples, 8 ms (SITL's 4 ms sim-time steps), the same as the 13 exact matches;
  - `analyze_step4.py` ran.
- **The stop criterion is not met in SITL, by construction:**
  - no PL (the cmodel server);
  - no `timesync_status` (`UXRCE_DDS_SYNCT` = 0 in SITL).

**Solve time against the input** (`sitl/solve_time_input.py`, `~/nmpc_sim/logs/x500_sitl/solve_time_input_20261210.json`):
- **Structure:** the PSO loop runs `_pso_maxiter` iterations with no early exit (`hls_pso.cpp`), and the other loops have fixed trip counts.
- **The C model on the PC,** 600 solves per set, interleaved:

  | Set | Median | p99 |
  |---|---|---|
  | real states | 6.238 ms | 6.85 ms |
  | the dry node's fixed hover state | 6.259 ms | 6.78 ms |
  | extreme states | 6.286 ms | 6.81 ms |

  The medians differ by at most 0.048 ms (0.8 %). The extreme set was the slowest by about 0.05 ms in both runs of the tool, which points to software branches in the C model (the PL's schedule is fixed). The fixed hover state is within 0.02 ms of the real states.
- **The board's PL in the 20 `hilkC` HIL-K runs of 2026-12-10** (16 000 solves over whole flights; the 12-07 diagnostic folder of the same name is excluded): p1 18.55, median 18.66, p99 18.82 ms, max 20.29 ms.

**Step-4 logs (§3.3):**
- `rx` (status, land, failsafe and `timesync_status`: receive time, monotonic time, topic, PX4 timestamp);
- `dry`;
- `raw/counts.csv` (messages per topic and direction, one row per writer flush);
- `cpp_arena.py` counts Fast DDS decode errors in `arena.log` (`arena.json` `dds_decode_errors`).

**Tools:**
- `app/x500/analyze_step4.py`: the §2 delay table, the up-link (above; an RTT-based estimate when there is no ULog, labelled, not counted), the bandwidth against §4, and the stop criterion. It is tested in `test_analyze_step4.py`.
- `app/kria-pynq/board_px4cl/step4_board.sh` and `fastdds_localhost.xml` (staged by `stage_hilk.sh`).
- The procedure: `docs/x500/step4_procedure.md`.

**`batch.sh`** refuses a stage name whose folder already holds an `arena.json` (exit 5), unless `RESUME=1`. This is the `hilkC` collision above.

### 4.8 go-step4-lab, prep (2026-12-10; desk and PC)
**The board's node must be rebuilt.** The board's binary was built from 4a76e9d, so it has neither `--dry` nor the target fix. It fails safe (`--dry` throws in `parse_args`).
- **The source stamp:** `cpp_session_a.sh` writes `x500_node.src_sha256` next to the binary after a good build: the hash of the staged C++ sources (`step4_lib.sh`, `step4_src_hash`). `step4_board.sh` and `step4_rehearsal.sh` refuse a binary without it, or with another one.
- **The dry-mode start check:** each step-4 node must print "DRY MODE (step 4): no vehicle_command publisher is created" within 5 s, or it is stopped. This is defence in depth.
- **The vehicle's ID in dry mode:** `cmd()` never runs in dry mode, so the node logs "vehicle_status: system S component C" from `vehicle_status` (first value and every change). The smoke run checks it. Identity is unchanged (dry mode only).

**The server's address** is read from the socket the W8 server listens on (`/proc/net/tcp`, no sudo). It follows `serve_px4cl.sh`'s `BIND`, and the refusal names the port and the source. The server's code is unchanged.

**Tools:**
- `sitl/step4_check.py`: the verdicts for `smoke`, `run` and `rehearsal`, with the at-once STOP conditions.
- `step4_board.sh smoke | runs N S`, which stops at once on a failed check.
- `step4_rehearsal.sh` (session 0).
- `bench_pub.py` gains `--sysid`, `--no-mocap`, `--timesync HZ` and `--loop N`.

**The agent's interface:** the agent (v2.4.3) logs "participant created" but not its DDS interfaces, so the smoke run reads the agent's UDP sockets (`ss -uanp`). PC test, Humble's Fast DDS 2.6.10: with `fastdds_localhost.xml` (alone or with `ROS_LOCALHOST_ONLY=1`), the participants bind 127.0.0.1 and the multicast group only. Without it, they bind every interface.

**PC tests of the board path** (a fake `ssh` stages into a scratch "board home" with the real `stage_hilk.sh`; the C-model server stands in for the W8 server; Humble):
- **`step4_rehearsal.sh`: REHEARSAL PASSED.**
  - 78 files staged and verified;
  - build, vectors and link test;
  - 19 identity cases;
  - the stamp;
  - a 120 s localhost-only dry run: system 2 logged, timesync received, 50.00 Hz, 0 fixed-hover ticks in the window, ready p99 11.05 ms.
- **`step4_board.sh smoke`:** every check passed except "PX4 never armed, never Offboard", which failed because `bench_pub.py` replays a recorded flight that armed. The script stopped at once (exit 7), as it must.

### 4.9 go-session0-fixes (2026-12-10; desk and PC)
**What session 0 found** (2026-12-10, STOP B): an SD-card write stall about 2 s into the dry run blocked the node's callbacks for up to 290 ms, and the server missed a deadline. The node then sent requests while replies were owed, so requests queued at the server. The server lost them, a known Python 3.10 behaviour: `TextIOWrapper.write()` discards the decoded read-ahead of `makefile("rw")`. It answered `error expected 391 values, got 378`, the solver thread died, and the node still exited 0.

**The fixes:**
- **`px4cl_server.py`:** a binary reader and a separate binary writer; the protocol is unchanged.
  - With 3, 5 and 12 queued requests, each is read whole and answered in order (Python 3.10.12).
  - The old server fails the same test.
  - A control test shows the 3.10 behaviour itself.
- **Dry mode:**
  - `NodeCore::solver_died()`: in dry mode a dead solver thread ends the run as failed, and the node exits 2.
  - The shell's solver thread sets a flag, which the executor thread hands to the core.
  - Harness: `--solver-dead-at K`. A ROS-level test (Humble) runs `x500_node` against a server that answers `error` at its 20th request: exit 2, 19 solves.
- **Flight (a test only):** with the flight limit (`--hil-max-consecutive 3`), a solver thread that dies at tick K trips the supervisor's deadline rule at tick K+2 (0.16 s). The node holds, then commands `NAV_LAND` 2.16 s after tick K, and the run ends failed (K = 200, 400, 600). The offline tapes disable that stop (`--hil-max-consecutive 100000`) to measure slow nodes to the end. The launchers on the board keep 3.
- **The console off the real-time paths:** `info()` queues the line, and the writer thread prints the queue at each 1 s flush. No executor callback and no solver-thread path writes to the console, or to rcl's log file, while the writer runs. This covers every launcher (`step4_*.sh`, `bench_board.sh`, `hilk_runner.py`, `arena_session.sh`, `cpp_bench_dry.sh`) and any future flight launcher. The Python node still prints in its callbacks; it is not the flight node.
- **`step4_check.py`, every mode:** FAIL on a solver-thread error, and on missed ticks above 1 %. The gates are computed over all ticks (unsolved = late); they are checks in the rehearsal and INFO in the lab runs. It also reports the largest callback wall time (≤ 20 ms in the rehearsal) and the I/O maxima.
- **SD stalls:**
  - `sync` (with a 10 s wait after session A);
  - the node's console, bench_pub's log and a 1 Hz I/O sampler (PSI io avg10 when the kernel has PSI; `nr_dirty`, `nr_writeback`) in `/dev/shm`, copied into the run folder after the run;
  - the server's per-solve CSV in `/dev/shm/x500_serve_<time>.csv` (mode 0644, copied to `~/x500_hil/logs` when the server stops).
- **Session 0, again:** run A, then run B under a 1 GiB `dd ... conv=fsync` on the card. Run B is valid only if its dirty and writeback pages peak at ≥ 10 × run A's and ≥ 25 600 pages.

**PC tests** (the real staging into a scratch board home; Humble; the C-model server):
- **The fixed server, no injection:** REHEARSAL PASSED.
  - Runs A and B: 0 missed ticks; largest callback 0.9 and 1.0 ms.
  - Run B's dirty and writeback peak was 30 931 pages, against 242 in run A. The PC's NVMe wrote the 1 GiB in 1 s, so the stress is far shorter than on the SD card.
- **`--inject-delay 40:0.5`, 30 s:**
  - **The old server:** "got 25" at the first stall; the run failed at once (exit 2) and the checker FAILs it.
  - **The fixed server:** no error, the run completes, and solving resumes after every stall. The checker still FAILs it, by construction: a 0.5 s stall every 40 solves leaves 24 % of the ticks unsolved and 11 in a row.
- **Recovery after each injected 0.5 s stall:**
  - 11 missed ticks: the 10 of the delay plus 1;
  - the first fresh reply 1 tick after the delay ends;
  - 5 stale replies drained per stall with timeouts (65 in total).

**The record check:** 270 runs with a remote solver, on the PC and in the board archives. No error reply anywhere before 2026-12-10's session 0. Timeouts, which are the only way requests queue, occurred only in:
- two PC plumbing and dry runs, with no error;
- the offline stub tapes.

No evaluated result (HIL W8, the HIL-K blocks, the board benches) had a timeout or an error.

### 4.10 go-session0-logging (2026-12-10, revision 2; desk and PC)
**Why:** session 0's run B (STOP C2) lost 12.9 s of log rows. The writer stalled for 32.6 s behind an SD-card write stress, and the chunks held only 10 s at the sizing rates.

**The writer:**
- **Chunk capacity:** 120 s at the sizing rates, `rows(hz) = hz·120 + 16`, for every bounded log and `cbspans`. That's 75.9 MiB of active and spare buffers, of which `solves` is 40.1 MiB; plus 20 000 reserved events and 2 × 4096 console lines.
- **Pre-faulted:** both buffers, at start (`Log::prefault`: a valid write over the capacity, then `clear`).
- **Checked:** every `fopen`, `fwrite` (the count), `fflush` and `fdatasync`; failed calls, short writes and the last errno per file.
- **Reported:** the time of each flush step (maxima) and each log's high-water mark, in `node_summary.json`.
- **Bounded, dropped and counted:** the events (`events_dropped`) and the console queue (4096 lines; `console_lines_dropped`, `console_queue_peak`).
- **Memory:** VmRSS after the pre-fault and at the end, MemAvailable at start and end, and VmSwap.
- **`threads.csv`:** gains `minflt` and `majflt`.
- **Test hooks** (environment variables): `X500_TEST_WRITER_STALL=START,DUR` and `X500_TEST_WRITER_FAULT=short|error:N`.

**At actual rates the capacity is longer:** the sizing rates are each log's highest expected rate. In a dry run the stream runs at 50 of 100 Hz and the ticks at 20 of 40 Hz, so the shortest chunk lasts about 240 s.

**Tests** (`test_cpp_node_writer.py`, the Humble node):

| Stall | Dropped rows | Fullest chunk |
|---|---|---|
| 60 s | 0 | 25 % |
| 130 s | 0 | 54 % |
| 250 s | counted: stream 535, ticks 205 (about 10 s) | full |

An injected short write and an injected write error are counted with their errno, and `step4_check.py` FAILs the run.

**No SD writes by a live process:** these consoles go to `/dev/shm` and are copied after:
- the rehearsal script's console;
- ROS 2's log files (`ROS_LOG_DIR`);
- the server's console and CSV (`serve_px4cl.sh`);
- the agent's console (procedure step 11).

The scripts also record:
- `/dev/shm` free space (refused below 64 MiB);
- the node's open files at mid-run, by mount;
- swap before and after each run.

**The `dd`** records its exit status, bytes, monotonic start and end, device and free space. Run B is INVALID unless it succeeded, wrote 1 GiB and overlapped the run's ticks.

**`step4_check.py`, the same rules in every mode** (the gates are no longer INFO in smoke and run):
- **Missed ticks** come from the node's counters, cross-checked against the final `counts.csv` row (the tick-timer count) and against the server's CSV (its last connection, where its per-connection sequence restarts at 1).
- **The timers** are taken from `cbspans`: stream gap ≤ 60 ms, tick gap ≤ 100 ms. The stream rate comes from the stream timer's starts.
- **The gates** run over the logged ticks, plus the ticks the counters report unsolved, which count as late.
- **Completeness**, each a FAIL: rows dropped, writer errors, dropped events or console lines, raw files not whole, the stages log not sane.
- **A broken input** gives FAIL, never PASS.
- **The 14:04 archive under it:**
  - run A FAILs only on the three records the old node didn't write (writer errors, dropped events, dropped console lines: a missing record is a FAIL);
  - run B adds "log rows dropped".

**The PC rehearsal through the real staging:** REHEARSAL PASSED.
- every check passes;
- the smallest chunk margin is about 239 s;
- the main thread took 34 minor page faults and 0 major;
- no open file on the disk other than `raw/`;
- the `dd` record is valid.

### 4.11 go-session0-tickcount (2026-12-10; desk and PC)
**The cause (session 0, the third run, run B):** both timers were due at the first spin, and the executor ran the tick first, 34 µs before the first stream call started the dry phase. `tick_dry()` returned without a tick, while the shell's wrapper had already counted the firing in `counts.csv` (2401 against 2400 ticks).

**The node:**
- counts each tick-timer firing that `tick()` or `tick_dry()` returns from without a tick, by where it fell;
- reports the counts in `node_summary.json` as `nmpc.ticks_outside_phase: {"before", "after", "in_phase"}`:
  - **before:** dry mode, before the first stream call; flight mode, in preflight, takeoff or hover_start;
  - **after:** dry mode, after "done"; flight mode, in hold_end, land or done;
  - **in_phase:** flight mode only, the active phase with the supervisor failed or no valid state;
- changes no state, no callback order and no tape.

**The flight mode has the same early returns, more of them:**
- **Before:** about 280 per bench flight.
- **After:** 170–727.
- **In phase:** 40 in four perturbed tapes.

In all 19 identity cases, ticks + before + after + in_phase equals the Python reference node's tick-timer firings (its `cbspans`).

**The identity check** compares `nmpc` on the Python node's keys and reports `ticks_outside_phase` beside the verdict: 19/19, native and Jazzy.

**`step4_check.py`, every mode:**
- the `counts.csv` tick-timer count must equal ticks + before + after (+ in_phase, which must be 0 in a dry run), with before ≤ 1 and after ≤ 1;
- a missing or malformed field is a FAIL.

**The test hook** `X500_TEST_TICK_EXTRA="BEFORE,AFTER"` fires the tick timer's own wrapped callback BEFORE times before the first spin and AFTER times once the core is done. With 1,0 and 1,1 the checker passes; with 2,0 and 0,2 it fails.

**The 16:16 archive under it (report only):** runs A and B FAIL on the missing field alone.

## 5. Board build (expected; the next go)
**Run `cpp_board_check.sh` first** (read-only; staged by `stage_hilk.sh`). It reports the Humble rclcpp, ament_cmake, `px4_msgs` C++ type support in `~/px4_ws`, geometry_msgs, nav_msgs, the compiler, cmake, glibc, Python and numpy, the disk and the memory.

**PC dry runs of the same build:**
- **Humble:** `px4_msgs` 2.0.1 (the Jazzy image's source) built with colcon on the PC's native Humble, then `x500_node` against it (§4.4).
- **Jazzy:** `x500_node` built in the image.

**Expected steps on the board** (the user runs them):
```
# 0. only if the check reports MISSING for the compiler or cmake:
sudo apt install build-essential cmake                                            # (sudo)
# 1. build (no sudo; about 1 GB per compile job on the A53, so -j2)
source /opt/ros/humble/setup.bash && source ~/px4_ws/install/setup.bash
cmake -S ~/x500_hil/hilk/app/x500/cpp -B ~/x500_hil/cpp_build -DCMAKE_BUILD_TYPE=Release \
      -DX500_POINTS_DIR=$HOME/x500_hil/hilk/app/x500/params/px4cl_points
make -C ~/x500_hil/cpp_build -j2
# 2. the board's own checks, before any run (no sudo; nothing talks to PX4)
python3 ~/x500_hil/hilk/app/x500/sitl/cpp_vectors.py /tmp/v.bin && ~/x500_hil/cpp_build/x500_core_tests /tmp/v.bin
~/x500_hil/cpp_build/x500_link_test
python3 ~/x500_hil/hilk/app/x500/sitl/cpp_identity_all.py ~/x500_hil/cpp_identity --replay ~/x500_hil/cpp_build/x500_replay
```
- **If `px4_msgs` lacks C++ type support** (the HIL-K Python node needs only the Python one), rebuild `~/px4_ws` with colcon, as it was built (no sudo).
- **The bench inputs' recorded replies:** `cpp_tape.py bench` reads them from the recorded HIL W8 runs in `~/nmpc_sim/logs`, which the board does not have. For the board, the next go adds a small replies file per bench input (about 0.5 MB), staged with the inputs, so that the Python reference also runs on the board. A tape made on the PC would compare the board's C++ with the PC's Python, which is not the same-machine rule.
- **The vector file localizes an aarch64 difference to one function** (§2.6). Such a difference is reported before any bench.

## 6. The next go (not run in this one)
1. **The board build** (§5) and identity on the board: the vectors, the link test, the replay inputs, and the bench tapes made on the PC. A difference outside the libm exception stops the work.
2. **The vehicle-rate bench with the C++ node:**
   - `bench_board.sh` with a `NODE_IMPL=cpp` mode (to be added: `x500_node` with the same flags, then `cpp_arena.py`; `analyze_bench.py` as now);
   - the gates of `real_link_plan.md` §6.2 at the 42 ms solve charge;
   - the validation rule as before (inputs on time).
3. **HIL-K with the C++ node against SIL C3N-F2:**
   - `hilk_runner.py` launches `x500_node`, then `cpp_arena.py`;
   - the plumbing run, 3 acceptance runs, then the 20-run block.
4. **The charge re-derived from the C++ bench by the same rule:** ⌈max of the validation runs' ready p99 + 3 ms⌉ + `T_HOST_PX4`. It is validated on fresh inputs before it is used.
5. **Later, separately:** the deeper odometry queue (measured on the bench); thread priorities (`SCHED_FIFO` for the solver thread), if the bench shows the need.
