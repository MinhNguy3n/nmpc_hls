---
title: "SQP-RTI setpoint-level NMPC over PX4 on the KV260's A53 cores (IFAC NMPC 2027)"
type: plan
created: 2026-12-25
updated: 2026-12-25 (revised after the prototype-session review)
status: draft
methodology: quantitative
author: mixed
design: "[[nmpc2027-sqp-rti-px4cl-design]]"
---

# SQP-RTI setpoint-level NMPC over PX4 on the KV260's A53 cores — Research Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use `research-superpowers:executing-research-plan` to run this plan task by task. Tasks use checkbox (`- [ ]`) syntax for TodoWrite integration.

**Research Question:**
1. Can an SQP-RTI NMPC on the PX4CL model close the setpoint-level loop over PX4 in real time on the KV260's Cortex-A53 cores, within the 46 ms charge?
2. Should PX4's inner-loop saturations be smoothed into the dynamics (A) or lifted into path constraints (B)?

**Hypotheses (pre-registered, immutable once `status: pre-registered`):**

| | Statement | Paired comparison (diff = first − second, 3-D RMSE) | Confirmed if |
|---|---|---|---|
| H1 | The A53 SQP-RTI (B) meets real time and beats PX4 + feed-forward | HIL SQP-B − B1, on R1 and R2 | `decide` = "better" on R1 **and** R2, **and** 0 late ticks over the HIL block, **and** p99 result-ready ≤ 46 ms |
| H2 | Constraints beat smoothed saturations where the limit binds | SIL SQP-B − SIL SQP-A, on R3 | `decide` = "better" or "no worse"; the claim each outcome supports is fixed below |
| H3 | The latency-compensated start state matters | SIL SQP-B − SIL SQP-B-noN2b, on R1 and R2 | `decide` = "better" on R1 **and** R2 |
| H4 | One RTI per tick is enough | SIL SQP-B − SIL SQP-B-conv, on R1, R2 and R3 | `decide` = "no worse" on all three |

- **H2's claims, fixed in advance** (review item 4; `decide` itself is unchanged):
  - **"better"** → "constraints beat smoothed saturation where the limit binds";
  - **"no worse"** → "the constraint form costs nothing; the saturation treatment is immaterial at this operating point". Not reported as "B is better";
  - **"worse or inconclusive"** → H2 refuted.
- **H2's named secondary metric (descriptive, no test):** the R3 RMSE over t < 5 s, i.e. the entry transient from hover, where the saturation binds hardest.
- **H1's timing half:** "0 late ticks" already means max result-ready ≤ 46 ms. The paper reports the median, the p99, the **maximum** and the margin to 46 ms, since the timing half is expected to pass easily; H1's information is in "better than B1".
- **Reference row, not a test:** PSO-NMPC HIL C3N against B1: −19.9 / −19.3 mm (record `.copilot/chats/2026-12-06-claude-x500-reply-hil-w8-c3n.md`). It ran at a 45° tilt limit and against N1's B1, so it is shown as context only.

**Decision rule (unchanged):** `decide(diffs, fails, dl)` in `app/x500/analyze_s5b.py:142` (branch `x500-hil`), with dl = δ = 0.01 m:
- **"better":** median < −δ, all diffs < 0, and no failed run;
- **"no worse":** median ≤ δ and no failed run;
- **otherwise:** "worse or inconclusive";
- **"incomplete":** fewer than 5 pairs.

Pairs are matched by seed. A failed run (any supervisor stop, net contact, or an incomplete log) counts as a failure for the arm it belongs to.

**Falsification Criteria:**
- **H1 is refuted** by any of:
  - "no worse" or "worse or inconclusive" on R1 or R2;
  - any late tick in the HIL block;
  - p99 result-ready > 46 ms (smoke or block).
- **H2 is refuted** if SQP-B − SQP-A on R3 is "worse or inconclusive".
- **H3 is refuted** if it is not "better" on both R1 and R2.
- **H4 is refuted** if it is not "no worse" on any of R1, R2 or R3.
- **Unresolved cases:**
  - if an R3 smoke stop exhausts the one pre-declared fallback (Task 5), H2 is reported as "untestable at this tilt limit";
  - if H1 fails on timing in the smoke, the HIL block is not run, and H1 is reported refuted with the A53 timing distribution.

**Stop Criterion:** data collection ends when every cell has 10 seeds, or at 2027-01-11 23:59, whichever comes first. A cell with fewer than 5 pairs is reported "incomplete". No extra seeds are added after a cell's verdict is seen.

**Method:**
- **Shared setup:** the 12-state, 3-input PX4CL solver form at model point `x500_est_h0` (τ_xy 0.2848 s, PX4 v1.17.0 stock gains), with one change: a_xy_max = a_sat = g·tan 9° = 1.554 m/s², matching PX4 `MPC_TILTMAX_AIR` = 9°. It is set in SITL for every new run, B1 included.
- **PX4's documented range:** `MPC_TILTMAX_AIR`'s documented range is 20–89°. The firmware clamps only the high side (`MulticopterPositionControl.cpp:174`). The 9° setting is off-label on purpose, to make the saturation bind at arena speeds below the 10° supervisor stop. The paper says so in its setup section, and Task 4 checks that PX4 really holds it.
- **OCP:** acados SQP-RTI with HPIPM; 25 stages × 50 ms (a 1.25 s horizon), 4 RK4 substeps per stage. A and B differ only in the saturation treatment: both carry the same soft ‖v_xy‖ ≤ v_valid_xy. Weights are shared by all SQP arms.
- **Why the charge stays at 46 ms:** RTI's usual latency answer is to prepare before the state arrives, so the feedback delay is one QP solve. The plan keeps the fixed charge for comparability with B1's tick and the PSO work. The node logs the preparation and feedback times separately, and n2b is the delay compensation.
- **Runs:** in the existing Gazebo SITL arena, under the existing timing:
  - the 46 ms charge;
  - `--ref-start`;
  - `--state-est n2b`, except in the noN2b arm.
- **HIL:** the C++ node with the SQP backend runs on the KV260's A53 cores against PX4 SITL on the PC, over the existing wired link.

**Output target:** conference paper: IFAC NMPC 2027, regular, 6 pp, due 2027-01-15.
**Language:** en

---

## Frozen parameters (part of the pre-registration)

| Item | Value |
|---|---|
| Model point | `x500_est_h0` with a_xy_max replaced by a_sat = 1.554 m/s². τ_z → 0 (solver form). a_z_up 4.0, a_z_dn 3.0 m/s² |
| PX4 parameters (all new runs) | `MPC_TILTMAX_AIR` = 9° (documented range 20–89°; off-label on purpose). `MPC_TILTMAX_LND` is forced to ≤ the air value by PX4 (`:185`). `SYS_VEHICLE_RESP` must be < 0 (disabled), otherwise PX4 rewrites the tilt limit to ≥ 45° (`:137-142`). Everything else as in the HIL C3N runs |
| Integration | 4 RK4 substeps per 50 ms stage (h = 12.5 ms), both variants and every SQP arm |
| Decision box | v_sp,x and v_sp,y ∈ [−0.7778, 0.7778] m/s; v_sp,z ∈ [−0.3, 0.3] m/s (both variants) |
| Variant A saturation | a_xy ← a_cmd,xy · a_sat / smax(a_sat, ‖a_cmd,xy‖_εn), with ‖a‖_εn = √(a·a + ε_n²), ε_n = 1e-3 m/s² (smooth at a_cmd = 0, i.e. hover), and smax(x, y) = ½(x + y + √((x − y)² + ε²)), ε = 0.05 m/s². Vertical: a smooth clamp of a_cmd,z to [−a_z_dn, a_z_up] with the same ε |
| Variant A constraints | ‖v_xy‖² ≤ 1.1² on stages 1..25, with the same slack penalties as B |
| Variant B constraints | ‖a_cmd,xy‖² ≤ a_sat²; −a_z_dn ≤ a_cmd,z ≤ a_z_up; ‖v_xy‖² ≤ 1.1². All on stages 1..25, softened with slack penalties: linear 1e3, quadratic 1e2 (normalised units) |
| Note on the envelope | At R3's 0.75 m/s the ‖v_xy‖ ≤ 1.1 envelope should stay inactive in both variants; slack activity is logged to show it |
| RTI | 1 SQP iteration per tick; warm start by shifting the previous solution; full Gauss–Newton Hessian; HPIPM partial condensing (horizon 5) |
| Converged arm (SQP-B-conv) | SQP with merit line search until the stationarity residual is ≤ 1e-6 or 100 iterations. Non-converged ticks are logged and counted; the arm still runs |
| Real time (H1) | Per tick, from state sample to setpoint sent: "result ready", from the node's tick log. Late tick = result ready > 46 ms |
| R1 | Circle, radius 2 m, height 1.5 m, 20 s per lap (existing) |
| R2 | The R1 circle as a helix from 1.0 to 2.5 m (existing) |
| R3 criterion (lag-corrected) | Under PX4CL the saturation acts before the attitude lag, so holding \|a\| = v²/r on a circle at ω = v/r needs \|a_cmd\| = \|a\|·√(1 + (ωτ_xy)²). R3 must have a steady \|a_cmd\| in [0.90, 0.95]·a_sat. (The first criterion, a_ref ≥ 0.9·a_sat, ignored the lag: r 0.40 m needs 102.6 % and cannot be tracked) |
| R3 | Circle, radius 0.43 m, height 1.5 m, at 0.75 m/s (ω 1.744 rad/s, lap 3.60 s). a_ref = 1.308 m/s² (84.2 % of a_sat); steady a_cmd 94.0 % of a_sat. Same centre and run length as R1. The entry transient from hover saturates |
| R3 fallback (used once, only if the Task 5 smoke stops B1) | Radius 0.45 m, 0.75 m/s: a_ref 80.5 %, steady a_cmd 89.1 % of a_sat |
| Seeds | Evaluation 1–10; tuning 101–103 (R1 only) |
| Weight sets (declared before tuning) | W8m: the PSO W8 cost terms mapped one-to-one onto the OCP (Task 3 writes the mapping); W8m-r½ (input weights × 0.5); W8m-r2 (input weights × 2) |
| Weight selection | SQP-B on R1, tuning seeds 101–103. Pick the lowest median RMSE with no stop; ties within 1 cm go to W8m. The chosen set is used by every SQP arm and reference |
| Run order | Per reference and seed: B1 → SQP-B → SQP-A → SQP-B-noN2b, at RTF 1. SQP-B-conv in a separate block at RTF r_c (Task 6) |

## Data Sources

- **Code, on branch `x500-hil` (on disk):**
  - `app/x500/px4cl_model.py` (the solver form);
  - `app/x500/params/px4cl_points/x500_est_h0.json`;
  - `app/x500/cpp/` (the C++ node, `NodeCore`);
  - `app/x500/sitl/arena_session.sh`;
  - `app/x500/docker/run_px4.sh`;
  - `app/x500/analyze_s5b.py` (`decide`);
  - `app/x500/analyze_hil_w8.py` (the RMSE, tilt and fence metrics).
- **PSO reference record (on disk):** `.copilot/chats/2026-12-06-claude-x500-reply-hil-w8-c3n.md`.
- **Software to install (a download: ask the user first):**
  - acados (with HPIPM and BLASFEO) on the PC (x86-64) and on the KV260 (aarch64; the user builds it);
  - the IFAC paper template (`ifacconf.cls`).
- **Literature scan (done by the prototype session, 2026-12-25):**
  - `input/bibliography/literaturguide.md`;
  - `input/bibliography/nmpc2027-references.bib` (71 entries, DOIs checked against Crossref);
  - `input/bibliography/scout/` (embedded RTI, saturation handling, setpoint-level MPC).
- **Core keys for positioning** (from the review):
  - Gros et al., *Int. J. Control* 93(1), **2020** (`gros2020linear`);
  - Kamel, Burri & Siegwart 2017;
  - Saccani & Fagiano, ECC 2021 (`saccani2021mtmpc`), and Saccani, Cecchin & Fagiano, TCST 2023 (`saccani2023mtmpc`);
  - Pham & Vu 2026 (PX4 velocity loop identified as lag + dead time ≈ 0.67 s; to reconcile with τ_xy 0.285 s in one sentence);
  - Hespanhol & Quirynen 2021, Kayacan 2018, Li, Sugihara & Zhao 2024 (RTI/acados on A53-class cores);
  - Hosseini Moghaddam & Arslan 2026 ("why keep PX4's cascade?");
  - Nurkanović, Albrecht & Diehl 2020 and Stewart & Anitescu 2010 (sensitivities across switches);
  - Diehl 2005, Findeisen & Allgöwer 2004, Nurkanović 2019 (delay compensation, next to n2b);
  - Ventrilho dos Santos 2026 (worst-case vs. p95 timing).
- **Context only:** Falanga 2018 (PAMPC).
- **On disk in `paper/literature_review/`:** Gros et al. (as above), Nocedal & Wright 2006, the Handbook of Model Predictive Control.
- **The user's nonlinear-control lecture notes and textbooks:** to be placed in `paper/literature_review/`.

## Tasks

Dates are targets. Gazebo tasks run one at a time, with no other heavy job on the PC (check `pgrep -af '[v]ivado|[v]itis|[x]sim|[a]iesim|[g]z sim'` first). Agents never command the KV260; the user stages, builds and starts everything on the board.

### Task 0: Freeze and set up (2026-12-26)
**Files:** `input/ideas/nmpc2027-sqp-rti-px4cl-plan.md`, `input/ideas/nmpc2027-sqp-rti-px4cl-log.md`
- [ ] Set `status: pre-registered` after the user's sign-off; create the deviations log with its first line
- [ ] Create branch `nmpc2027-sqp` from `x500-hil` in a new worktree; all code below lives there. `x500-hil` and the frozen node (`087493decc2f`) are untouched
- [ ] Ask the user to approve the acados and IFAC-template downloads; record the versions and commit hashes in the log

### Task 1: Literature follow-up (2026-12-26 – 12-28, parallel with Tasks 2–3)
**Files:** `input/bibliography/literaturguide.md`, `input/bibliography/nmpc2027-references.bib`
- [ ] The scan exists (71 entries). Re-run only the 5 rate-limited queries in guide §9, and check Coates et al., ICUAS 2022, before fixing the novelty sentence
- [ ] Novelty sentence, fixed after the follow-up: the combination (NMPC at PX4's velocity-setpoint interface + a grey-box closed-loop model including the tilt saturation + SQP-RTI on the KV260 A53). Safe claim: "first closed-loop acados SQP-RTI on the Zynq UltraScale+ APU (KV260) commanding a stock PX4", unless §9 finds a prior one
- [ ] Run `acquire-sources` for the A and B set; the user fetches paywalled PDFs into `paper/literature_review/`
- [ ] Select 18–22 cited references from the 71, all with verified keys

### Task 2: Install acados on the PC and run a smoke test (2026-12-26)
**Files:** `app/x500/nmpc27/README.md`, `app/x500/nmpc27/env.sh`
- [ ] Build acados into `~/opt/acados` (a capped user unit: `MemoryMax`) and pin the version in `env.sh`
- [ ] Run acados' own minimal example; record pass or fail in the log

### Task 3: OCP definition, variants A and B, and tests (2026-12-27 – 12-29)
**Files:** `app/x500/nmpc27/ocp_px4cl.py`, `app/x500/nmpc27/weights.json`, `app/x500/nmpc27/test_ocp_px4cl.py`
- [ ] `ocp_px4cl.py`:
  - CasADi model of the PX4CL solver form with a_sat;
  - a `variant ∈ {A, B}` switch exactly as in the frozen table;
  - acados code generation into `app/x500/nmpc27/c_generated/` (gitignored)
- [ ] `weights.json`:
  - write the W8 → W8m term mapping, with a source line per term (from the W8 cost in `hw/hls/source`, read only);
  - add the two scaled sets
- [ ] Tests:
  - (a) with saturation inactive, the CasADi dynamics equal `px4cl_model.derivative_solver` to 1e-9 for both variants;
  - (b) the variant A smax at ‖a‖ = 0 and at 3·a_sat matches the formula;
  - (c) variant B's constraint residuals are ≤ 0 on a feasible rollout;
  - (d) an RTI warm-started on a converged solution changes it by < 1e-6;
  - (e) with the PX4CL rollout as the plant, 200 open-loop ticks run with no QP failure;
  - (f) the Jacobian of variant A's dynamics is finite at a_cmd = 0 (hover);
  - (g) at a state on the saturation boundary, the stage's forward sensitivity (4 RK4 substeps) matches central finite differences to 1e-4, for both variants;
  - (h) variant A carries the same v_xy constraint as B (the variants differ only in the saturation term)

### Task 4: SQP backend in the C++ node, and SIL wiring (2026-12-29 – 12-31)
**Files:** `app/x500/cpp/src/core/sqp_backend.cpp`, `app/x500/cpp/include/x500/sqp_backend.hpp`, `app/x500/cpp/CMakeLists.txt`, `app/x500/nmpc27/test_sqp_backend.py`, `app/x500/sitl/specs/nmpc27_*.txt`, `app/x500/docker/run_px4.sh`
- [ ] Add a solver backend behind `--mode sqp --variant {A,B} [--conv]` that calls the generated acados solver. It plugs in where the remote PL call returns a plan; the charge, n2b and ref-start paths are reused unchanged
- [ ] Log per tick:
  - result ready;
  - the RTI preparation time and the feedback time, separately;
  - the SQP iterations;
  - the QP status;
  - the stationarity residual;
  - the slack maxima;
  - ‖a_cmd,xy‖ / a_sat on stage 1
- [ ] Replay test: on 19 replay cases (the C++ node's existing set), the C++ backend's first-stage v_sp matches `ocp_px4cl.py` (Python acados) to ≤ 1e-6 m/s
- [ ] Add a `nmpc27` parameter profile to `run_px4.sh` that sets `MPC_TILTMAX_AIR` = 9° and checks `SYS_VEHICLE_RESP` < 0
- [ ] Tilt check on one smoke run (R3, SQP-B), beyond the ULog parameter dump:
  - `MPC_TILTMAX_AIR` reads 9 and `MPC_TILTMAX_LND` ≤ 9 in the ULog;
  - from `vehicle_attitude_setpoint`, the realised tilt setpoint stays ≤ 9° (+0.1° tolerance) over the whole run, takeoff and land included;
  - if PX4 refused the value or the tilt exceeds it, stop and report to the user (no other value is tried without a deviation entry)
- [ ] Write the specs:
  - `nmpc27_tune.txt` (9 tuning runs);
  - `nmpc27_smoke.txt`;
  - `nmpc27_r{1,2,3}.txt` (the interleaved blocks);
  - `nmpc27_conv.txt`

### Task 5: Tune and smoke-test (2027-01-01 – 01-02; Gazebo, one at a time)
**Files:** `~/nmpc_sim/logs/x500_sitl/nmpc27/`, `app/x500/nmpc27/results/tune.json`, `app/x500/nmpc27/results/smoke.json`
- [ ] Run the 9 tuning runs (3 sets × seeds 101–103, R1, SQP-B); apply the selection rule; write `tune.json`; record the choice in the log *before* Task 6
- [ ] Run the R3 smoke on seed 6, B1 and SQP-B:
  - if B1 trips a supervisor stop, switch to the R3 fallback once, record it, and repeat the smoke;
  - if the fallback also stops, H2 is "untestable" and the R3 cells are dropped
- [ ] Check before the RTF runs: the charge and the tick timer read the ROS clock (`use_sim_time`; `node_main.cpp:240` creates the timers on `get_clock()`); confirm the 46 ms charge uses the same clock, not `steady_clock`
- [ ] Set r_c only through the world file or the launch argument; never through a runtime `set_physics` call (it broke the RC-car plant before)
- [ ] Run the RTF check, SQP-B-conv on R1 seed 6:
  - set r_c to the largest RTF in {1, 0.5, 0.25, 0.1} at which the conv arm has 0 late ticks;
  - then run SQP-B on R1 seed 6 at both RTF 1 and r_c; require |ΔRMSE| ≤ 1 mm, else stop and report to the user

### Task 6: SIL evaluation blocks (2027-01-02 – 01-05)
**Files:** `~/nmpc_sim/logs/x500_sitl/nmpc27/`, `app/x500/nmpc27/analyze_nmpc27.py`, `app/x500/nmpc27/test_analyze_nmpc27.py`, `app/x500/nmpc27/results/sil_eval.json`
- [ ] Write `analyze_nmpc27.py` before any evaluation run:
  - it imports `decide` from `analyze_s5b.py` and the per-run metrics from `analyze_hil_w8.py`, unchanged;
  - it adds the timing, slack and saturation-use columns;
  - unit test on synthetic diffs
- [ ] Block R1: 40 runs (4 arms × 10 seeds) at RTF 1
- [ ] Block R2: 40 runs
- [ ] Block R3: 40 runs
- [ ] Block conv: 30 runs (SQP-B-conv on R1, R2 and R3 × 10 seeds) at r_c
- [ ] Analyse: H2, H3 and H4, plus the per-arm table (RMSE, t < 5 s, t ≥ 5 s, cross / along, max tilt, setpoints beyond v_valid, slack activity, iterations) → `sil_eval.json`

### Task 7: HIL on the KV260's A53 cores (2027-01-05 – 01-08; the user runs the board)
**Files:** `app/kria-pynq/board_px4cl/stage_nmpc27.sh`, `app/kria-pynq/board_px4cl/nmpc27_board.sh`, `app/x500/nmpc27/results/hil_eval.json`
- [ ] Staging script: it copies the branch's `app/x500/cpp` and the generated solver; the user builds acados and the node on the board (aarch64, `-O3 -mcpu=cortex-a53`). Hand over one command block, with the sudo lines marked
- [ ] Board check: the 19-case replay on the board's binary matches the PC's to ≤ 1e-6 m/s
- [ ] Scheduling: hand the user the commands for thread pinning and scheduling (CPU affinity for the node and solver thread, the scheduling policy, the CPU governor); record the settings actually used, for the paper's setup section
- [ ] HIL smoke, SQP-B, R1 seed 6:
  - if p99 result-ready > 46 ms, rebuild once with HPIPM's `SPEED` mode and repeat;
  - if it is still > 46 ms, H1 is refuted on timing: skip the block, record the timing distribution
- [ ] HIL block: SQP-B on R1, R2 and R3 × 10 seeds (30 runs), paired with the Task 6 B1 runs
- [ ] Analyse H1 (`decide` against B1, the late ticks, the p99, the maximum, the margin, and the preparation/feedback split) → `hil_eval.json`. The secondary row HIL SQP-B − SIL SQP-B is labelled "matches" or not, with no test

### Task 8: Results synthesis and figures (2027-01-08 – 01-10)
**Files:** `app/x500/nmpc27/results/verdicts.md`, `paper/NMPC2027/figs/*.pdf`, `app/x500/nmpc27/make_figs.py`
- [ ] `verdicts.md`: H1–H4 each "confirmed", "refuted" or "untestable/incomplete", with the numbers and run labels (SITL / HIL; no flight claim)
- [ ] Figures (3; the architecture goes into the setup text, review item 10):
  - (1) R3 trajectories, A vs. B, with ‖a_cmd‖ / a_sat over time (entry transient marked);
  - (2) the A53 result-ready distribution against the 46 ms charge (median, p99, max, preparation/feedback split);
  - (3) a paired-difference strip plot for H1–H4
- [ ] Table: per-arm metrics, plus the PSO reference row marked "different tilt limit, context only"
- [ ] Freeze: 2027-01-11 23:59. After it, nothing in `results/` changes

### Task 9: Draft the paper (2027-01-09 – 01-13)
**Files:** `paper/NMPC2027/main.tex`, `paper/NMPC2027/references.bib`
- [ ] Set up the IFAC template (after the download is approved); 6 pages including references
- [ ] Draft via `drafting-manuscript`, section by section. IFAC-PapersOnLine at 6 pp with 3 figures, 1 table and about 20 references leaves roughly 3000–3300 words; the targets below total 2950–3450 and are floors for development, trimmed at the end:
  - Introduction and related work (the premise: a stock autopilot at its setpoint interface; answers "why keep PX4's cascade?"): 600–700;
  - The setpoint-level problem and the PX4CL model (including the lag-corrected saturation and the Pham & Vu reconciliation): 450–550;
  - The OCP variants and SQP-RTI on the A53 (why the charge stays fixed; n2b next to the advanced-step literature): 550–650;
  - Experimental setup (SITL, HIL, the 9° off-label parameter, scheduling, protocol, pre-registration, architecture): 400–450;
  - Results (H1–H4 with the claims fixed in advance, PSO context): 750–850;
  - Conclusion and limitations: 200–250
- [ ] Cite only `references.bib` keys verified in Task 1
- [ ] Self-citation of the ARC and FCCM work is decided with the user (both are under review)

### Task 10: Review and submit (2027-01-13 – 01-15)
**Files:** `paper/NMPC2027/review/*.md`, `paper/NMPC2027/main.pdf`
- [ ] Run `requesting-peer-review` (constructive and adversarial); apply the fixes by 01-14
- [ ] Check page count, IFAC format, and that every number matches `results/*.json`
- [ ] The user submits to PaperCept by 2027-01-15

## Verification

The project is complete when:
- [ ] `test_ocp_px4cl.py`, `test_sqp_backend.py` and `test_analyze_nmpc27.py` pass
- [ ] Every planned cell has ≥ 5 pairs, or is reported "incomplete" or "untestable" with its reason in the log
- [ ] `results/verdicts.md` gives an explicit verdict for each of H1–H4: "confirmed", "refuted", or "inconclusive — exploratory"
- [ ] Every number in `main.tex` traces to `results/sil_eval.json`, `hil_eval.json` or `tune.json`
- [ ] `main.pdf` builds from the IFAC template with no errors, at ≤ 6 pages
- [ ] A peer-review round has been completed and its findings addressed or answered
- [ ] The deviations log lists every change after pre-registration (or says "none")

## Deviations Log

Append to `input/ideas/nmpc2027-sqp-rti-px4cl-log.md` (this repository has no `knowledge/_meta/`) whenever scope, method, parameters or data sources change after pre-registration, with the date and the plan slug. Results after a deviation are labelled exploratory.
