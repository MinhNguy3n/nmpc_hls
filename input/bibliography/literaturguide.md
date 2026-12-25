# Literature guide: SQP-RTI setpoint-level NMPC over PX4 on the KV260 A53 (IFAC NMPC 2027)

Built 2026-12-25 by the NMPC prototype session, as the review of `input/ideas/nmpc2027-sqp-rti-px4cl-{design,plan}.md`. It covers plan Task 1's three queries. Search only; nothing was downloaded.

- **Scout notes** (full tables, queries, C-grade items): `scout/embedded_rti.md`, `scout/setpoint_level_mpc.md`, `scout/saturation_handling.md`.
- **BibTeX:** `nmpc2027-references.bib`, with 71 A/B/C entries, deduplicated by DOI.

## 1. Quellentabelle (gewichtet)

| Grade | Autor Jahr | Kurztitel | OA/Zugang | DOI/Link |
|-------|------------|-----------|-----------|----------|
| A | Scokaert & Rawlings 1999 | feasibility | ◐ UB | [10.1002/aic.690450805](https://doi.org/10.1002/aic.690450805) |
| A | Kerrigan & Maciejowski 2000 | soft | ✓ OA | [hdl 10044/1/10241](http://hdl.handle.net/10044/1/10241) |
| A | De Dona et al. 2000 | antiwindup | ◐ UB | [10.1016/S0947-3580(00)71108-3](https://doi.org/10.1016/S0947-3580(00)71108-3) |
| A | Diehl et al. 2002 | rti | ◐ UB | [10.1016/S0959-1524(01)00023-3](https://doi.org/10.1016/S0959-1524(01)00023-3) |
| A | Diehl et al. 2005 | rti | ◐ UB | [10.1137/S0363012902400713](https://doi.org/10.1137/S0363012902400713) |
| A | Tassa et al. 2014 | controllimited | ◐ UB | [10.1109/ICRA.2014.6907001](https://doi.org/10.1109/ICRA.2014.6907001) |
| A | Kamel et al. 2017 | linear | ◐ UB | [10.1016/j.ifacol.2017.08.849](https://doi.org/10.1016/j.ifacol.2017.08.849) |
| A | Kamel et al. 2017 | ros | ◐ UB | [10.1007/978-3-319-54927-9_1](https://doi.org/10.1007/978-3-319-54927-9_1) |
| A | Zanelli et al. 2018 | human | ◐ UB | [10.23919/ECC.2018.8550530](https://doi.org/10.23919/ECC.2018.8550530) |
| A | Stastny & Siegwart 2018 | nmpcfw | ✓ OA | [10.1109/ICUAS.2018.8453377](https://doi.org/10.1109/ICUAS.2018.8453377) |
| A | Sa et al. 2018 | dji | ✓ OA | [10.1007/978-3-319-67361-5_39](https://doi.org/10.1007/978-3-319-67361-5_39) |
| A | Frison & Diehl 2020 | hpipm | ◐ UB | [10.1016/j.ifacol.2020.12.073](https://doi.org/10.1016/j.ifacol.2020.12.073) |
| A | Gros et al. 2020 | linear | ● Bibliothek | [10.1080/00207179.2016.1222553](https://doi.org/10.1080/00207179.2016.1222553) |
| A | Barros Carlos et al. 2020 | efficient | ◐ UB | [10.1109/ICARCV50220.2020.9305513](https://doi.org/10.1109/ICARCV50220.2020.9305513) |
| A | Marti-Saumell et al. 2020 | squashbox | ◐ UB | [10.1109/IROS45743.2020.9340883](https://doi.org/10.1109/IROS45743.2020.9340883) |
| A | Nurkanovic et al. 2020 | limits | ◐ UB | [10.23919/ECC51009.2020.9143593](https://doi.org/10.23919/ECC51009.2020.9143593) |
| A | Hespanhol & Quirynen 2021 | adjoint | ◐ UB | [10.1080/10556788.2019.1653869](https://doi.org/10.1080/10556788.2019.1653869) |
| A | Saccani & Fagiano 2021 | mtmpc | ✓ OA | [10.23919/ECC54610.2021.9655166](https://doi.org/10.23919/ECC54610.2021.9655166) |
| A | Nguyen et al. 2021 | mpcsurvey | ✓ OA | [10.23919/ECC54610.2021.9654841](https://doi.org/10.23919/ECC54610.2021.9654841) |
| A | Verschueren et al. 2022 | acados | ◐ UB | [10.1007/s12532-021-00208-8](https://doi.org/10.1007/s12532-021-00208-8) |
| A | Sun et al. 2022 | comparative | ◐ UB | [10.1109/TRO.2022.3177279](https://doi.org/10.1109/TRO.2022.3177279) |
| A | Saccani et al. 2023 | mtmpc | ◐ UB | [10.1109/TCST.2022.3216989](https://doi.org/10.1109/TCST.2022.3216989) |
| A | Li et al. 2024 | servo | ◐ UB | [10.1109/LRA.2024.3451391](https://doi.org/10.1109/LRA.2024.3451391) |
| A | Amiri & Hosseinzadeh 2024 | closedloop | ✓ OA | [10.1016/j.ifacol.2025.01.016](https://doi.org/10.1016/j.ifacol.2025.01.016) |
| A | Pham & Vu 2026 | velocityloop | ✓ OA | [10.3390/act15120654](https://doi.org/10.3390/act15120654) |
| A | Hosseini Moghaddam & Arslan 2026 | px4mpc | ◐ UB | [10.1109/ACCESS.2026.3766754](https://doi.org/10.1109/ACCESS.2026.3766754) |
| B | Findeisen & Allg{\"o}wer 2004 | delay | ◐ UB | [10.1016/S1474-6670(17)38769-4](https://doi.org/10.1016/S1474-6670(17)38769-4) |
| B | Baumrucker et al. 2008 | mpec | ◐ UB | [10.1016/j.compchemeng.2008.02.010](https://doi.org/10.1016/j.compchemeng.2008.02.010) |
| B | Diehl et al. 2009 | efficient | ◐ UB | [10.1007/978-3-642-01094-1_32](https://doi.org/10.1007/978-3-642-01094-1_32) |
| B | Zavala & Biegler 2009 | advanced | ◐ UB | [10.1016/j.automatica.2008.06.011](https://doi.org/10.1016/j.automatica.2008.06.011) |
| B | Stewart & Anitescu 2010 | optimal | ◐ UB | [10.1007/s00211-009-0262-2](https://doi.org/10.1007/s00211-009-0262-2) |
| B | Houska et al. 2011 | acado | ◐ UB | [10.1002/oca.939](https://doi.org/10.1002/oca.939) |
| B | Houska et al. 2011 | autogen | ◐ UB | [10.1016/j.automatica.2011.08.020](https://doi.org/10.1016/j.automatica.2011.08.020) |
| B | Ferreau et al. 2014 | qpoases | ◐ UB | [10.1007/s12532-014-0071-1](https://doi.org/10.1007/s12532-014-0071-1) |
| B | Zeilinger et al. 2014 | soft | ◐ UB | [10.1109/TAC.2014.2304371](https://doi.org/10.1109/TAC.2014.2304371) |
| B | Frison et al. 2016 | partial | ◐ UB | [10.1109/CDC.2016.7798946](https://doi.org/10.1109/CDC.2016.7798946) |
| B | Dentler et al. 2016 | mpc | ◐ UB | [10.1109/CCA.2016.7587882](https://doi.org/10.1109/CCA.2016.7587882) |
| B | Stella et al. 2017 | panoc | ◐ UB | [10.1109/CDC.2017.8263933](https://doi.org/10.1109/CDC.2017.8263933) |
| B | Ferreau et al. 2017 | embedded | ◐ UB | [10.1016/j.ifacol.2017.08.1946](https://doi.org/10.1016/j.ifacol.2017.08.1946) |
| B | Garone et al. 2017 | reference | ◐ UB | [10.1016/j.automatica.2016.08.013](https://doi.org/10.1016/j.automatica.2016.08.013) |
| B | Frison et al. 2018 | blasfeo | ◐ UB | [10.1145/3210754](https://doi.org/10.1145/3210754) |
| B | Kayacan et al. 2018 | tracked | ◐ UB | [10.1002/rob.21794](https://doi.org/10.1002/rob.21794) |
| B | Khusainov et al. 2018 | heterogeneous | ◐ UB | [10.1016/j.conengprac.2018.06.016](https://doi.org/10.1016/j.conengprac.2018.06.016) |
| B | Ba\vca et al. 2018 | mpctracker | ◐ UB | [10.1109/IROS.2018.8594266](https://doi.org/10.1109/IROS.2018.8594266) |
| B | Castillo-Lopez et al. 2018 | evasive | ◐ UB | [10.1007/978-3-319-70833-1_67](https://doi.org/10.1007/978-3-319-70833-1_67) |
| B | Nurkanovic et al. 2019 | asrti | ◐ UB | [10.1109/CDC40024.2019.9029543](https://doi.org/10.1109/CDC40024.2019.9029543) |
| B | Adhau et al. 2019 | implementation | ◐ UB | [10.23919/ECC.2019.8796118](https://doi.org/10.23919/ECC.2019.8796118) |
| B | Sopasakis et al. 2020 | open | ◐ UB | [10.1016/j.ifacol.2020.12.071](https://doi.org/10.1016/j.ifacol.2020.12.071) |
| B | Zanelli et al. 2020 | forcesnlp | ◐ UB | [10.1080/00207179.2017.1316017](https://doi.org/10.1080/00207179.2017.1316017) |
| B | Pinto et al. 2020 | bebop | ◐ UB | [10.1109/ICUAS48674.2020.9213941](https://doi.org/10.1109/ICUAS48674.2020.9213941) |
| B | Bicego et al. 2020 | nmpc | ◐ UB | [10.1007/s10846-020-01250-9](https://doi.org/10.1007/s10846-020-01250-9) |
| B | Convens et al. 2021 | erg | ◐ UB | [10.3389/frobt.2021.663809](https://doi.org/10.3389/frobt.2021.663809) |
| B | Hofmann et al. 2021 | saturation | ✓ OA | [10.48550/arXiv.2107.02719](https://doi.org/10.48550/arXiv.2107.02719) |
| B | Jiang et al. 2022 | nnmpc | ◐ UB | [10.3390/aerospace9080460](https://doi.org/10.3390/aerospace9080460) |
| B | Ayyad et al. 2022 | relay | ◐ UB | [10.1109/TCST.2021.3114265](https://doi.org/10.1109/TCST.2021.3114265) |
| B | Mastalli et al. 2022 | boxfddp | ◐ UB | [10.1007/s10514-022-10061-w](https://doi.org/10.1007/s10514-022-10061-w) |
| B | Salzmann et al. 2023 | rtnmpc | ◐ UB | [10.1109/LRA.2023.3246839](https://doi.org/10.1109/LRA.2023.3246839) |
| B | Sankaranarayanan et al. 2023 | paced5g | ◐ UB | [10.1109/ICUAS57906.2023.10156241](https://doi.org/10.1109/ICUAS57906.2023.10156241) |
| B | Tartaglione et al. 2024 | erg | ◐ UB | [10.1016/j.automatica.2024.111696](https://doi.org/10.1016/j.automatica.2024.111696) |
| B | Goldschmid & Ahmad 2025 | anafi | ✓ OA | [10.1109/ECMR65884.2025.11163100](https://doi.org/10.1109/ECMR65884.2025.11163100) |
| B | Jafari Ozoumchelooei & Hosseinzadeh 2025 | ssampc | ✓ OA | [10.23919/ACC63710.2025.11107611](https://doi.org/10.23919/ACC63710.2025.11107611) |
| B | Ventrilho dos Santos et al. 2026 | latency | ◐ UB | [10.1109/ICIT64854.2026.11491157](https://doi.org/10.1109/ICIT64854.2026.11491157) |
| B | Meere et al. 2026 | windpreview | ✓ OA | [10.48550/arXiv.2609.31185](https://doi.org/10.48550/arXiv.2609.31185) |
| C | Kouzoupis et al. 2018 | recent | ◐ UB | [10.1007/s10013-018-0311-1](https://doi.org/10.1007/s10013-018-0311-1) |
| C | Falanga et al. 2018 | pampc | ✓ OA | [10.1109/IROS.2018.8593739](https://doi.org/10.1109/IROS.2018.8593739) |
| C | Caspari et al. 2020 | smoothing | ◐ UB | [10.1016/j.compchemeng.2020.106891](https://doi.org/10.1016/j.compchemeng.2020.106891) |
| C | Torrente et al. 2021 | gpmpc | ✓ OA | [10.1109/LRA.2021.3061307](https://doi.org/10.1109/LRA.2021.3061307) |
| C | Foehn et al. 2022 | agilicious | ◐ UB | [10.1126/scirobotics.abl6259](https://doi.org/10.1126/scirobotics.abl6259) |
| C | Romero et al. 2022 | mpcc | ✓ OA | [10.1109/TRO.2022.3173711](https://doi.org/10.1109/TRO.2022.3173711) |
| C | Gordon et al. 2024 | dnn | ◐ UB | [10.23919/ACC60939.2024.10644830](https://doi.org/10.23919/ACC60939.2024.10644830) |
| C | Hanover et al. 2024 | racing | ◐ UB | [10.1109/TRO.2024.3400838](https://doi.org/10.1109/TRO.2024.3400838) |
| B | Nocedal & Wright 2006 | numerical-optimization | ● Bibliothek | `paper/literature_review/` |
| B | Raković & Levine 2019 | handbook-mpc | ● Bibliothek | `paper/literature_review/` |
| B | Mayne et al. 2000 | constrained-mpc | ● Bibliothek | in `paper/ARC/references.bib` |

**Legend.**
- **Grade:** A = core or must-cite; B = supporting; C = context only.
- **OA/Zugang:** ● already on disk · ✓ OA copy located (see the BibTeX `note`) · ◐ university licence or paywalled.
- **Verification:** the scouts checked every DOI against Crossref. I re-checked Pham & Vu 2026, Saccani 2021 and 2023, Amiri 2024 and Hosseini Moghaddam 2026 myself.

## 2. Research questions this guide serves
1. **RQ1:** Can SQP-RTI (acados with HPIPM) close a 50 ms setpoint-level loop over PX4 on the KV260's Cortex-A53, within the 46 ms charge?
2. **RQ2:** Should PX4's inner-loop saturations be modelled in the dynamics (variant A) or imposed as path constraints (variant B)?

## 3. Primary sources (must cite)
- **The solver stack:**
  - acados (Verschueren 2022);
  - HPIPM (Frison & Diehl 2020);
  - BLASFEO (Frison 2018), optional.
- **RTI:**
  - Diehl 2002 and 2005;
  - Gros 2020. The design calls it "Gros et al. 2016". It is *Int. J. Control* 93(1):62–80, **2020**, published online in 2016. The PDF on disk is misnamed "2015".
- **Setpoint-level prior art:**
  - Saccani & Fagiano 2021 and Saccani, Cecchin & Fagiano 2023: linear MPC sends **position setpoints** to a low-level controller, using an identified closed-loop model, in real flight. This is the strongest prior art.
  - Pham & Vu 2026 (Actuators 15(12):654, published 2026-12-08): identifies **PX4's velocity loop** from SITL logs as a lag plus dead time of about 0.67 s, drives a tracker through velocity setpoints, and pre-registered its campaigns. It is the closest neighbour to PX4CL. Its 0.67 s against our τ_xy = 0.285 s needs one sentence of reconciliation: lag plus dead time, a different input, or different gains.
  - Kamel, Burri & Siegwart 2017 (IFAC): MPC over a stock attitude loop modelled as a first-order lag. It is the most-cited quadrotor MPC and the template for "MPC over an identified closed loop".
- **Embedded ARM RTI prior art:**
  - Hespanhol & Quirynen 2021: RTI timings on a Raspberry Pi 3 (Cortex-A53);
  - Kayacan 2018: ACADO NMPC and MHE on a Pi 3, onboard;
  - Zanelli 2018: RTI on a Cortex-A9 for a quadrotor;
  - Li, Sugihara & Zhao 2024: acados with partial-condensing HPIPM on a Khadas VIM4 (A73 + A53) at 100 Hz on a quadrotor;
  - Barros Carlos 2020: acados RTI with delay compensation, sending setpoints to stock PID loops, but on an offboard laptop.
- **Saturation as constraints, soft-constraint theory:**
  - Kerrigan & Maciejowski 2000 (exact penalty; no DOI exists);
  - Scokaert & Rawlings 1999.
- **Saturation in the model vs. as constraints:**
  - Tassa, Mansard & Todorov 2014 (DDP): clamping in the dynamics is worse than box constraints;
  - Martí-Saumell 2020 (Squash-Box): a smooth sigmoid in the dynamics hurts convergence unless it is driven back towards the box;
  - De Doná, Goodwin & Seron 2000: anti-windup vs. input-constrained MPC, linear case.
- **Smoothing caveat:** Nurkanović, Albrecht & Diehl 2020 (and Stewart & Anitescu 2010). A smoothed switch inside a fixed-step integrator gives wrong sensitivities unless h ≪ σ. This applies to variant A, because the clamp acts on PX4's velocity-loop output inside the RK4 interval, not on the piecewise-constant input.
- **Survey anchor:** Nguyen, Kamel, Alexis & Siegwart 2021 (ECC), MPC for MAVs.

## 4. Debates and positions
- **What level the MPC commands.**
  - The agile and racing line commands body rates plus thrust and replaces PX4's position and velocity loops: Sun 2022, Falanga 2018, Torrente 2021, Romero 2022, Foehn 2022, Meere 2026 (acados RTI on a Pi 4, rates to PX4).
  - The Kamel, Sa and Jiang line commands attitude plus thrust over the stock attitude loop.
  - Setpoint-level (velocity or position) MPC is thin: Saccani (position), the Bebop/Anafi line (vertical velocity only), and Pham & Vu (velocity, PX4, no MPC).
  - **Risk:** Hosseini Moghaddam & Arslan 2026 (IEEE Access) report a 150–380 ms lag in PX4's cascade, and an MPC inside the PX4 firmware on a Cortex-M7 that tracks 1.7–3.3× better. Expect the reviewer question "why keep the cascade?".
- **Model vs. constraint for saturations.** No direct NMPC comparison was found, so RQ2 is open.
  - For A: Hofmann 2021 (an arXiv preprint; check for a peer-reviewed version) shows that modelling the saturation exactly enlarges the feasible action set, so B is conservative.
  - For B: Tassa 2014, Martí-Saumell 2020, and quadrotor practice (tilt and thrust constraints: Kamel 2017, Sun 2022).
  - The reference-governor view (Garone 2017; Tartaglione 2024 on a cascaded UAV) is a third framing of "keep the plan inside the unsaturated set".

## 5. Methods relevant to the plan
- **RTI scheme:** preparation and feedback split, plus delay compensation (Diehl 2005; Findeisen & Allgöwer 2004; Zavala & Biegler 2009; Nurkanović 2019, advanced-step RTI). The plan's n2b start-state prediction belongs with this line and should be cited there.
- **Partial condensing:** Frison 2016; HPIPM 2020.
- **Tail-latency reporting:** Ventrilho dos Santos 2026 (ICIT) report p95 26.9 ms but a worst case of 195 ms for acados on a Pi 4B, with core pinning and SCHED_FIFO. This supports reporting the max, not only p99, and pinning the solver thread on the A53.
- **Soft constraints:** the L1 weight must exceed the multiplier bound (Kerrigan & Maciejowski 2000). acados' slack interface: Verschueren 2022.

## 6. Open access
- ✓ OA copies located: the arXiv versions of Sun 2022, Torrente 2021, Romero 2022, Báča 2018 and others; Kerrigan & Maciejowski (Spiral); Martí-Saumell (UPC); Pham & Vu (MDPI).
- Paywalled, with no OA copy: Scokaert & Rawlings, De Doná et al., Tassa et al., Nurkanović 2020, Baumrucker et al., and most of the classic RTI papers. Use the UTU licence.

## 7. Gaps (what the paper can claim)
- **Safe:** "to our knowledge, the first closed-loop acados SQP-RTI on the Cortex-A53 APU of a Zynq UltraScale+ MPSoC (KV260) commanding a stock PX4 at its velocity-setpoint interface, with a grey-box model of PX4's closed position loop including its tilt saturation."
  - Claim the *combination*, not "setpoint-level NMPC is under-studied".
  - Do not claim the first RTI on an A53, or the first acados on embedded ARM.
- **Safe:** "We found no NMPC study that compares modelling an inner-loop saturation in the prediction model against imposing it as path constraints."
- **Not safe:** "Most quadrotor NMPC replaces the autopilot's inner loops." Replace with: "most quadrotor NMPC replaces the autopilot's position and velocity loops and commands attitude, body rates or thrust."

## 8. Recommended reading order (for drafting)
1. Gros 2020 (on disk).
2. Verschueren 2022.
3. Kamel, Burri & Siegwart 2017.
4. Saccani & Fagiano 2021.
5. Pham & Vu 2026.
6. Nguyen 2021 (survey).
7. Hespanhol & Quirynen 2021.
8. Li 2024.
9. Kerrigan & Maciejowski 2000.
10. Tassa 2014.
11. Martí-Saumell 2020.
12. Nurkanović 2020.
13. Hosseini Moghaddam & Arslan 2026.

## 9. Follow-up searches and open flags
- **Queries that hit OpenAlex rate limits and never ran:**
  - `"Zynq UltraScale+" "nonlinear model predictive"`
  - `"KV260" "model predictive control"`
  - `"Ultra96" "model predictive control"`
  - `"real-time iteration" "Raspberry Pi"`
  - `"acados" "Khadas"`

  Re-run them before the novelty sentence is frozen. Google Scholar and IEEE Xplore were not searched.
- **Check:**
  - Coates et al., ICUAS 2022 (10.1109/ICUAS54217.2022.9836064): may be acados on an A53-class board alongside a stock autopilot;
  - which core cluster Li 2024 used: if it was the A53, that paper is the nearest prior work;
  - the venue of Hofmann 2021;
  - the scope of Baumrucker 2008;
  - the LNCIS volume of Diehl 2009 and the volume numbers marked "from memory" in the BibTeX notes.
- **Not verified by me:** Meere et al. 2026 (arXiv 2609.31185); the arXiv API returned nothing.
- **Grade C context** (in the scout notes): NOSNOC; explicit reference governors; TinyMPC; Dao, Nguyen & Le 2026 (arXiv preprint: modelling motor lag and saturation in the predictor changes controller rankings).
