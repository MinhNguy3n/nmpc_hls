# nmpc27 — SQP-RTI over PX4 (IFAC NMPC 2027)

Code for the NMPC 2027 study on branch `nmpc2027-sqp` (from `x500-hil` @ 923199c).
The research record (pre-registered plan, deviations log, literature, paper) lives in
`/home/minh/Documents/UTU-Doctorate/nmpc_sqp_rti`.

## Toolchain (plan Task 2)

```bash
. app/x500/nmpc27/env.sh      # sets ACADOS_SOURCE_DIR, LD_LIBRARY_PATH, ACADOS_PY
$ACADOS_PY <script>.py         # venv ~/opt/acados-venv: acados_template + casadi 3.8.1
```

- acados v0.6.2 (87c18f1) in `~/opt/acados`, built with HPIPM + BLASFEO (X64_INTEL_HASWELL), Release,
  qpOASES off, in a MemoryMax=4G user scope. `t_renderer` v0.2.1 in `~/opt/acados/bin/`.
- Smoke test 2026-12-25: acados' `examples/acados_python/getting_started/minimal_example_ocp.py` → status 0,
  SQP converged in 10 iterations (res_stat 3.9e-7).
- The KV260 (aarch64) build is done by the user on the board (`-O3 -mcpu=cortex-a53`), Task 7.

Run Python and builds in capped user units (`systemd-run --user --scope -p MemoryMax=…`), never during a Gazebo run.

## OCP (plan Task 3)

- `ocp_px4cl.py`: the acados OCP, `variant` A (smoothed saturation in the dynamics) or B (soft path constraints),
  `mode` rti (SQP_RTI) or conv (SQP + merit line search, KKT 1e-6, 100 iterations), weight set from `weights.json`.
  15 states = 12 PX4CL solver-form states + u_prev (the hard setpoint-rate bound). One stage = 4 RK4 substeps (DISCRETE).
  `$ACADOS_PY app/x500/nmpc27/ocp_px4cl.py --variant B --mode rti --weights W8m` generates and builds into `c_generated/`.
- `weights.json`: the W8 → W8m mapping, one entry per PSO cost term with its source lines, and the three sets.
- `test_ocp_px4cl.py`: tests (a)–(h); `systemd-run --user --scope -p MemoryMax=3G $ACADOS_PY -m pytest -q app/x500/nmpc27/test_ocp_px4cl.py`
  (builds 7 solvers, ~30 s; offline only). 15/15 pass (2026-12-25).
- PC timing at a glance (variant B RTI, R3 from hover): about 1 ms per tick.
