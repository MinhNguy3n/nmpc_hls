---
title: "Can an SQP-RTI NMPC on the KV260's A53 cores close a setpoint-level loop over PX4 within a 46 ms charge, and should PX4's inner-loop saturations sit in the dynamics or in the constraints?"
type: design
created: 2026-12-25
updated: 2026-12-25 (revised after the prototype-session review)
tags: [nmpc, sqp-rti, quadrotor, px4, embedded, hil, ifac-nmpc-2027]
status: approved
author: mixed
---

# SQP-RTI setpoint-level NMPC over PX4 on the KV260's A53 cores

## Research Question
1. Can a gradient-based NMPC close the loop in real time on the KV260's ARM Cortex-A53 cores (no FPGA, no PSO), inside the fixed 46 ms computation charge of the 50 ms tick? The solver is SQP with one real-time iteration (RTI) per tick, and it acts on the PX4CL grey-box model of PX4's closed position loop, with velocity setpoints as decision variables.
2. Should PX4's inner-loop saturations enter the optimal control problem as:
   - **(A)** smoothed saturations in the prediction model; or
   - **(B)** nonlinear path constraints that keep the plan inside the unsaturated, validated region?

   Under (B), the horizontal acceleration command must stay inside the tilt disc, and the speed must stay inside the identification's validated envelope v_valid_xy.

Both questions can come out negative:
- the RTI may miss the charge;
- it may fail to beat PX4's own feed-forward controller;
- the saturation treatment may make no difference.

## Relevance / state of the field (brief)
- **MPC over a low-level loop exists** (revised after the 12-25 review):
  - Kamel, Burri & Siegwart 2017 run over the stock attitude loop with an identified first-order model;
  - Saccani & Fagiano (ECC 2021) and Saccani, Cecchin & Fagiano (TCST 2023, in flight) do position-setpoint MPC;
  - Pham & Vu 2026 identify PX4's velocity loop from SITL as a lag plus dead time (about 0.67 s).

  So the claim is the **combination**, not "setpoint-level is under-studied": NMPC at PX4's velocity-setpoint interface, plus a grey-box closed-loop model including the tilt saturation, plus SQP-RTI on the KV260 A53.
- **Its saturations are a modelling choice.** Its "nonlinearity" is mostly the autopilot's own saturations, so where those enter the problem has to be decided.
- **Why RTI.** The real-time iteration (Gros et al., *Int. J. Control* 2020, online 2016) is the standard route for embedded NMPC. RTI and acados on A53-class cores exist (Hespanhol & Quirynen 2021; Kayacan 2018; Li, Sugihara & Zhao 2024), so the timing alone is not new. The safe claim is "first closed-loop acados SQP-RTI on the Zynq UltraScale+ APU (KV260) commanding a stock PX4", pending the follow-up searches.
- **The open question:** whether lifting saturations into constraints beats modelling them, under RTI with a fixed charge and a delay-compensated start state.
- **The expected reviewer question, "why keep PX4's cascade?"** (Hosseini Moghaddam & Arslan 2026 move MPC inside the firmware). The answer is the premise: a stock, certified-by-use autopilot, used at its setpoint interface.
- **Literature:** the scan is in `input/bibliography/` (71 entries).
- **This repository's prior work** solves the same formulation with an FPGA PSO (HIL, −19.9 / −19.3 mm against PX4 + feed-forward). This paper asks whether a conventional gradient solver on the CPU alone gets there.

## Method
- **The problem:**
  - the 12-state, 3-input PX4CL solver form at model point `x500_est_h0`;
  - 25 stages × 50 ms (a 1.25 s horizon);
  - the v_sp box ±0.778 m/s (xy) and ±0.3 m/s (z);
  - a quadratic tracking cost.
- **A real saturation in the plant (amendment, 2026-12-25):**
  - *The problem:* at `x500_est_h0`, PX4's own tilt limit is 45° (a_xy_max 9.81 m/s²), so it never binds below the supervisor's 10° stop. A saturation term in the dynamics would then be inert.
  - *The change:* all new SITL and HIL runs set `MPC_TILTMAX_AIR` = 9°. PX4 then clamps the horizontal acceleration at a_sat = g·tan 9° = 1.554 m/s², and both OCP variants use that a_sat.
  - *B1:* it runs under the same parameter, so its R1 and R2 rows are re-run, not taken from N1.
  - *Off-label:* 9° is below the parameter's documented minimum of 20°. The firmware clamps only the high side; a smoke check verifies the realised tilt setpoint, and the paper states the reason.
- **Two OCP variants**, differing only in the saturation term:
  - **(A)** smoothed saturation of a_cmd in the dynamics (the horizontal norm at a_sat, with a smoothed norm so the Jacobian is finite at hover; the vertical box at a_z_up / a_z_dn);
  - **(B)** no saturation in the dynamics. Instead, path constraints ‖a_cmd,xy‖ ≤ a_sat and a_z_dn ≤ a_cmd,z ≤ a_z_up;
  - **both:** the same soft ‖v_xy‖ ≤ v_valid_xy = 1.1 m/s, and 4 RK4 substeps per 50 ms stage, so sensitivities across the saturation switch stay accurate.
- **Solver:**
  - acados (SQP-RTI, HPIPM QP solver, generated C code), or CasADi + HPIPM if acados cannot be built;
  - one iteration per tick, warm-started by shifting.
  - **The converged comparison arm** iterates SQP to a KKT tolerance each tick.
- **Integration:** a new node mode `--mode sqp` on a separate branch. The frozen X500 node (stamp `087493decc2f`) and the PSO path stay untouched.
- **Timing and state:** kept from the PSO work:
  - the 46 ms fixed charge;
  - the latency-compensated start state (`--state-est n2b`);
  - `--ref-start`.
- **Protocol:** the existing H0 rule, unchanged:
  - pairing by seed;
  - δ = 1 cm on the 3-D RMSE;
  - categories "better" / "no worse" / "worse or inconclusive";
  - the tilt, fence and net stops.
- **Why not the alternatives:**
  - *a contouring (MPCC) formulation*: a new controller, and an unclean comparison with B1;
  - *non-convex keep-out zones*: B1 cannot avoid obstacles;
  - *a theory-only paper*: too risky by 15 Jan.

## Hypotheses (fixed before any run; the plan freezes them)
- **H1:** HIL SQP-RTI (B) has 0 missed ticks and p99 (solve + I/O) ≤ 46 ms, and it is "better" than B1 on R1 and R2.
- **H2:** on R3, where the limits bind, B is "better" than or "no worse" than A. "Better" supports "constraints beat smoothed saturation"; "no worse" supports only "the treatment is immaterial here".
- **H3:** SQP-RTI (B) without n2b is "worse" than with n2b, on R1 and R2.
- **H4:** SQP-RTI (B) is "no worse" than converged SQP (B), on R1, R2 and R3 (SIL).
- **Reference row (not a test):** the PSO-NMPC HIL C3N result against B1 (−19.9 / −19.3 mm, record `2026-12-06-claude-x500-reply-hil-w8-c3n.md`).

## Data Sources / Material Basis
- **Plant:** PX4 v1.17.0 SITL + Gazebo, with the `x500_est` model, on the PC.
- **References:**
  - R1: a 2 m circle, 1.5 m high, 20 s per lap;
  - R2: the same circle as a helix from 1.0 to 2.5 m;
  - R3: new. Its criterion, lag-corrected: the steady command |a_cmd| = a_ref·√(1 + (ωτ_xy)²) in [0.90, 0.95]·a_sat, at a speed ≤ the per-axis v_sp box (0.778 m/s), inside the arena's fence margins. The plan sets r 0.43 m at 0.75 m/s (94 %).
- **Existing records:** the PSO HIL C3N record (reference row only; it ran at a 45° tilt limit).
- **New runs:**
  - SIL: B1, SQP-B, SQP-A, SQP-B without n2b and converged SQP-B on R1, R2 and R3 × seeds 1–10;
  - HIL: SQP-B on the KV260 A53 for R1, R2 and R3 × seeds 1–10.
- **Literature on disk:**
  - Gros et al., Int. J. Control 2020 (RTI; online 2016);
  - Nocedal & Wright 2006;
  - the Handbook of MPC;
  - Rawlings/Mayne-style stability material, if the user adds it;
  - the user's nonlinear-control lecture notes, to be added to `paper/literature_review/`.

## Output Target
☐ Book chapter   ☐ Journal article   ☐ Grant proposal   ☐ Talk   ☒ Other: IFAC NMPC 2027 regular paper (6 pp, IFAC-PapersOnLine), due 2027-01-15; results frozen 2027-01-11.

## Expected Results
- **Positive:**
  - H1 holds: the A53 meets the charge with margin and beats B1 by more than 1 cm;
  - B beats A on R3 with fewer setpoints outside v_valid;
  - RTI is "no worse" than converged SQP.

  Together these show that a CPU-only SQP-RTI does the job the FPGA PSO did, and that the constraint formulation of PX4's saturations is the right one.
- **Null or negative results, all reportable:**
  - the A53 misses the charge (then report the timing distribution, and the horizon or discretisation at which it fits);
  - SQP-RTI fails to beat B1;
  - A and B are indistinguishable (the saturations do not matter at these speeds);
  - the RTI loses to converged SQP (suboptimality matters).

## Ethical / Methodological Risks
- **Prior results:**
  - The PSO HIL numbers are planned for the TRETS extension, and ARC 2027 is under review. Using them as one cited reference row is a mild overlap.
  - Cite them carefully; no new PSO runs.
- **Tuning bias:**
  - Weights are fixed before any evaluation run, on tuning seeds 101–103 only.
  - No rules change after seeing data.
- **Labels:** SITL and HIL only; no flight claim.
- **Downloads:** installing acados or HPIPM needs the user's OK first.
- **The weak point:** R1 and R2 may never activate the limits. H2 then rests on R3 alone, and A and B may coincide on R1 and R2.

## Feasibility
- **Window:** 2026-12-25 to 2027-01-15, alongside FCCM (due 2027-01-17).
- **PC load:** Gazebo runs go one at a time, with no offline jobs during them; about 150 SIL runs plus 30 HIL runs.
- **The board:** the user stages, builds on the board (aarch64) and starts it. Agents never SSH to the board.

## Scope Boundaries (what is NOT investigated)
Not investigated:
- real flights or the real X500;
- new system identification or a new model point;
- the PSO solver or the FPGA engine (except as the cited reference row);
- stability or recursive-feasibility proofs;
- contouring control or obstacle avoidance;
- the 6C, the Cube or the safety supervisor.

## Next Step
Hand off to writing-research-plan to produce `input/ideas/nmpc2027-sqp-rti-px4cl-plan.md`.
