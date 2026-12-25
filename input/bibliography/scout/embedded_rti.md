# Scout notes: embedded gradient-based NMPC solvers and their timing on low-power ARM CPUs

- Paper target: IFAC NMPC 2027. acados SQP-RTI + HPIPM on the KV260 Cortex-A53 APU, sending velocity setpoints to stock PX4. 12 states, N = 25, Ts = 50 ms, 46 ms budget.
- Date of search: 2026-12-25. Search only; nothing was added to the library and no PDF was kept.
- Databases: Crossref (metadata and DOIs), OpenAlex (title, abstract and **full-text** search, OA locations), arXiv API and arXiv HTML full text (to check which hardware each paper used), Semantic Scholar (heavily rate-limited, few usable results), and web search as a backstop for Kria / Zynq UltraScale+.
- No paper-search MCP was available, so the `inline_citation` / `source_class` fields come from the manual path. Every DOI below resolved in Crossref. `source_class` = primary_publisher unless marked otherwise.

## 1. Novelty finding (read this first)

**No prior work was found that runs acados / SQP-RTI on a Kria KV260 or on any Zynq UltraScale+ MPSoC APU and reports solve times.** Searches that came back empty or irrelevant:
- OpenAlex full text `acados Kria`: no relevant hit.
- OpenAlex full text `acados "Zynq UltraScale+"`: 2 hits.
  - Sanchez et al., SmallSat 2026 poster (Glasgow / Craft Prospect). It names Zynq UltraScale+ only as "representative flight hardware", cites acados (zoRO), and reports **no timing on the device**.
  - Dini & Saponara, IEEE Access 2022 (gradient-descent MPC, not RTI). The PIL board could **not be verified** because the PDF was bot-blocked.
- arXiv `all:KV260`, `all:Kria AND all:control`: deep-learning accelerators only.
- An extended web search found no acados benchmark on KV260 or Zynq UltraScale+.
- Gap: the OpenAlex full-text queries `"Zynq UltraScale+" "nonlinear model predictive"`, `"KV260" "model predictive control"` and `"Ultra96" "model predictive control"` were rate-limited (HTTP 429) and **did not run**. Re-run them before freezing the claim.

**However, "RTI / acados on a Cortex-A53" is NOT new.** These were all verified from the full text:
| Prior work | Solver | Hardware (verified) | What it shows |
|---|---|---|---|
| Hespanhol & Quirynen, OMS 2021 (online 2019) | Adjoint / block-TR1 SQP-RTI (in-house, ACADO-style) | **Raspberry Pi 3, ARM Cortex-A53** | Preparation and feedback RTI timings on A53 (e.g. total RTI step 111.8 ms → 57.4 ms for a vehicle model) |
| Kayacan et al., JFR 2018 | ACADO code-gen NMPC + MHE (RTI) | **Raspberry Pi 3 Model B, 1.2 GHz Cortex-A53**, onboard a field robot | Onboard nonlinear RHC/RHE at ms rates on an A53 |
| Li, Sugihara & Zhao, RA-L 2024 (and Li et al., T-RO 2026) | **acados + partial-condensing HPIPM**, ERK | **Khadas VIM4: 2.2 GHz Cortex-A73 + 2.0 GHz Cortex-A53** (big.LITTLE), onboard a tiltable quadrotor at 100 Hz | acados+HPIPM on a SoC that contains A53 cores. Which cluster ran the solver is not stated in the text I checked, probably the A73 cluster. The T-RO 2026 paper reports a 3.74–4.98 ms mean NMPC solve. |
| Zanelli et al., ECC 2018 | Partially tightened RTI, HPIPM-like Riccati IPM | **Cortex-A9 @ 800 MHz** embedded board, human-sized quadrotor attitude NMPC | RTI on a low-power ARM for a multirotor, about 3× speed-up over standard RTI |
| Adhau et al., ECC 2019 | ACADO + qpOASES / qpDUNES / HPMPC | ARM Cortex-M3, **PYNQ (Zynq-7000)** and Raspberry Pi; HIL (from the abstract; the Pi model was not verified because HAL blocked the fetch) | ACADO RTI solvers on Zynq-7000 ARM and Pi, HIL timing and memory |
| Khusainov et al., CEP 2018 | NMPC (SQP / interior point), HW/SW split | **Zynq-7000 XC7Z020, Cortex-A9** software baseline + FPGA | Heterogeneous ARM+FPGA NMPC, the closest SoC-FPGA precedent |
| Gordon et al., ACC 2024 | acados NMPC (DNN model) | **Raspberry Pi 400, Cortex-A72 @ 2.2 GHz** | acados on a Cortex-A, 1.18 ms mean, < 1.4 ms worst over 650 cycles |
| Sun et al., T-RO 2022 | acados NMPC (RTI) | **Jetson TX2** onboard, NMPC at 100 Hz | acados NMPC onboard an ARM SoC on a quadrotor |
| Salzmann et al., RA-L 2023 | acados RTI + learned model | **Jetson Xavier NX** (ARM CPU and GPU), 50 Hz | acados RTI timing on ARM for a quadrotor |

**Recommended claim wording.** Something like: "to our knowledge, the first closed-loop acados SQP-RTI controller on the Cortex-A53 APU of a Zynq UltraScale+ MPSoC (Kria KV260) commanding a stock PX4 autopilot, with ... timing distribution". Do **not** claim the first NMPC/RTI on a Cortex-A53, or the first acados on an embedded ARM. Hespanhol & Quirynen, Kayacan et al. and Li et al. would refute that.

An architectural precedent for "NMPC outer loop → setpoints → stock inner-loop PID/autopilot" with RTI delay compensation is **Barros Carlos et al., ICARCV 2020** (acados RTI + HPIPM partial condensing; offboard laptop → Crazyflie PIDs). Cite it as the closest design, and point out that our NMPC runs on an embedded A53, not on an offboard laptop.

## 2. Candidate table

| # | Grade | Authors (year) | Title | Venue, vol(no), pages | DOI | OA PDF | Why it matters | Found by |
|---|---|---|---|---|---|---|---|---|
| 1 | A | Verschueren, Frison, Kouzoupis, Frey, van Duijkeren, Zanelli, Novoselnik, Albin, Quirynen, Diehl (2022; online 2021) | acados—a modular open-source framework for fast embedded optimal control | Math. Prog. Comp. 14(1), 147–183 | 10.1007/s12532-021-00208-8 | https://arxiv.org/pdf/1910.13753 | The software we deploy; it lists ARMv8A as a supported target | Crossref "acados" |
| 2 | A | Frison, Diehl (2020) | HPIPM: a high-performance quadratic programming framework for model predictive control | IFAC-PapersOnLine 53(2), 6563–6569 | 10.1016/j.ifacol.2020.12.073 | https://arxiv.org/pdf/2003.02547 | The QP solver, including partial condensing | Crossref "HPIPM" |
| 3 | A | Frison, Kouzoupis, Sartor, Zanelli, Diehl (2018) | BLASFEO: Basic Linear Algebra Subroutines for Embedded Optimization | ACM TOMS 44(4), 1–30 (art. 42) | 10.1145/3210754 | https://arxiv.org/pdf/1704.02457 | Linear algebra backend; hand-tuned ARMv8-A kernels (the A53 target is in BLASFEO) | Crossref "BLASFEO" |
| 4 | A | Diehl, Bock, Schlöder (2005) | A real-time iteration scheme for nonlinear optimization in optimal feedback control | SIAM J. Control Optim. 43(5), 1714–1736 | 10.1137/S0363012902400713 | https://lirias.kuleuven.be/retrieve/21380d1b-30f1-4f66-8f3f-f9c6f5b7f01c | RTI contraction theory; preparation/feedback split | Crossref "real-time iteration" |
| 5 | A | Diehl, Bock, Schlöder, Findeisen, Nagy, Allgöwer (2002) | Real-time optimization and nonlinear model predictive control of processes governed by differential-algebraic equations | J. Process Control 12(4), 577–585 | 10.1016/S0959-1524(01)00023-3 | https://lirias.kuleuven.be/retrieve/6ba2ca02-de35-4941-add1-b128aec71aff | Original RTI for NMPC | Crossref |
| 6 | A* | Gros, Zanon, Quirynen, Bemporad, Diehl (2020; online 28 Sep 2016) | From linear to nonlinear MPC: bridging the gap via the real-time iteration | Int. J. Control 93(1), 62–80 | 10.1080/00207179.2016.1222553 | http://eprints.imtlucca.it/3637/1/ijc_rtiltv.pdf | RTI tutorial. *Probably already in the library as "Gros et al. RTI tutorial": cite as **2020, vol. 93, no. 1** (the issue year), not 2016.* | Crossref |
| 7 | A | Barros Carlos, Sartor, Zanelli, Frison, Burgard, Diehl, Oriolo (2020) | An efficient real-time NMPC for quadrotor position control under communication time-delay | ICARCV 2020, 982–989 | 10.1109/ICARCV50220.2020.9305513 | https://arxiv.org/pdf/2010.11264 | Closest design: acados SQP-RTI (GN) + HPIPM partial condensing, delay compensation, NMPC sends setpoints to onboard PIDs (offboard laptop, Crazyflie) | arXiv `acados AND quadrotor` |
| 8 | A | Zanelli, Horn, Frison, Diehl (2018) | Nonlinear model predictive control of a human-sized quadrotor | ECC 2018, 1542–1547 | 10.23919/ECC.2018.8550530 | — (none found) | RTI on a Cortex-A9 @ 800 MHz for a multirotor; low-power-ARM precedent | Crossref (via Kouzoupis query) |
| 9 | A | Hespanhol, Quirynen (2021; online 2019) | Adjoint-based SQP method with block-wise quasi-Newton Jacobian updates for nonlinear optimal control | Optim. Methods Softw. 36(5), 1030–1058 | 10.1080/10556788.2019.1653869 | https://arxiv.org/pdf/1903.08720 | **RTI timings on a Cortex-A53 (RPi 3)**; limits the novelty claim | OpenAlex full text `acados "Cortex-A53"` |
| 10 | A | Li, Sugihara, Zhao (2024) | Servo integrated nonlinear model predictive control for overactuated tiltable-quadrotors | IEEE RA-L 9(10), 8770–8777 | 10.1109/LRA.2024.3451391 | https://arxiv.org/pdf/2405.09871 | **acados + partial-condensing HPIPM onboard a Khadas VIM4 (A73 + A53)**, quadrotor, 100 Hz | OpenAlex full text `HPIPM "Cortex-A53"` |
| 11 | B | Frison, Kouzoupis, Jørgensen, Diehl (2016) | An efficient implementation of partial condensing for nonlinear model predictive control | IEEE CDC 2016, 4457–4462 | 10.1109/CDC.2016.7798946 | — | Justifies the choice of partial-condensing block size | Crossref |
| 12 | B | Diehl, Ferreau, Haverbeke (2009) | Efficient numerical methods for nonlinear MPC and moving horizon estimation | In: Nonlinear Model Predictive Control (LNCIS, vol. 384†), 391–417, Springer | 10.1007/978-3-642-01094-1_32 | — | Survey of RTI and code generation | Crossref |
| 13 | B | Houska, Ferreau, Diehl (2011) | ACADO toolkit—An open-source framework for automatic control and dynamic optimization | Optim. Control Appl. Methods 32(3), 298–312 | 10.1002/oca.939 | — | Predecessor of acados and RTI code generation | Crossref |
| 14 | B | Houska, Ferreau, Diehl (2011) | An auto-generated real-time iteration algorithm for nonlinear MPC in the **microsecond** range | Automatica 47(10), 2279–2285 | 10.1016/j.automatica.2011.08.020 | — | Code-generated RTI. **The title says "microsecond", not "nanosecond".** | Crossref |
| 15 | B | Nurkanović, Zanelli, Albrecht, Diehl (2019) | The advanced step real time iteration for NMPC | IEEE CDC 2019, 5298–5305 | 10.1109/CDC40024.2019.9029543 | — | AS-RTI; latency compensation within RTI | Crossref "advanced step RTI" |
| 16 | B | Zavala, Biegler (2009) | The advanced-step NMPC controller: optimality, stability and robustness | Automatica 45(1), 86–93 | 10.1016/j.automatica.2008.06.011 | — | Advanced-step NMPC (delay-free feedback) | Crossref |
| 17 | B | Findeisen, Allgöwer (2004) | Computational delay in nonlinear model predictive control | IFAC Proc. Vol. 37(1), 427–432 | 10.1016/S1474-6670(17)38769-4 | — | Formal treatment of the compute delay, relevant to the 46 ms of 50 ms budget | Crossref "computational delay" |
| 18 | B | Stella, Themelis, Sopasakis, Patrinos (2017) | A simple and efficient algorithm for nonlinear model predictive control | IEEE CDC 2017, 1939–1944 | 10.1109/CDC.2017.8263933 | https://arxiv.org/pdf/1709.06487 | PANOC, the alternative first-order embedded NMPC solver | Crossref "PANOC" |
| 19 | B | Sopasakis, Fresk, Patrinos (2020) | OpEn: Code generation for embedded nonconvex optimization | IFAC-PapersOnLine 53(2), 6548–6554 | 10.1016/j.ifacol.2020.12.071 | https://arxiv.org/pdf/2003.00292 | OpEn / PANOC tool, used on UAVs at 50 ms | Crossref "OpEn" |
| 20 | B | Zanelli, Domahidi, Jerez, Morari (2020; online 2017) | FORCES NLP: an efficient implementation of interior-point methods for multistage nonlinear nonconvex programs | Int. J. Control 93(1), 13–29 | 10.1080/00207179.2017.1316017 | — | Commercial alternative (FORCESPRO) | Crossref |
| 21 | B | Ferreau, Kirches, Potschka, Bock, Diehl (2014) | qpOASES: a parametric active-set algorithm for quadratic programming | Math. Prog. Comp. 6(4), 327–363 | 10.1007/s12532-014-0071-1 | — | Dense QP alternative to HPIPM | Crossref |
| 22 | B | Kouzoupis, Frison, Zanelli, Diehl (2018) | Recent advances in quadratic programming algorithms for nonlinear model predictive control | Vietnam J. Math. 46(4), 863–882 | 10.1007/s10013-018-0311-1 | — | Comparison of QP solvers and condensing inside RTI | Crossref |
| 23 | B | Ferreau, Almér, Verschueren, Diehl, Frick, Domahidi, Jerez, Stathopoulos, Jones (2017) | Embedded optimization methods for industrial automatic control | IFAC-PapersOnLine 50(1), 13194–13209 | 10.1016/j.ifacol.2017.08.1946 | — | Survey of embedded optimization hardware and solvers | OpenAlex title |
| 24 | B | Sun, Romero, Foehn, Kaufmann, Scaramuzza (2022) | A comparative study of nonlinear MPC and differential-flatness-based control for quadrotor agile flight | IEEE T-RO 38(6), 3357–3373 | 10.1109/TRO.2022.3177279 | https://arxiv.org/pdf/2109.01365 | acados NMPC onboard a **Jetson TX2** at 100 Hz (ARM) | OpenAlex `acados quadrotor onboard Jetson` |
| 25 | B | Salzmann, Kaufmann, Arrizabalaga, Pavone, Scaramuzza, Ryll (2023) | Real-time neural MPC: deep learning model predictive control for quadrotors and agile robotic platforms | IEEE RA-L 8(4), 2397–2404 | 10.1109/LRA.2023.3246839 | https://arxiv.org/pdf/2203.07747 | acados RTI timing on a **Jetson Xavier NX** ARM CPU | arXiv `real-time iteration AND quadrotor` |
| 26 | B | Kayacan, Young, Peschel, Chowdhary (2018) | High-precision control of tracked field robots in the presence of unknown traction coefficients | J. Field Robotics 35(7), 1050–1062 | 10.1002/rob.21794 | https://arxiv.org/pdf/2103.11294 | ACADO NMPC+MHE onboard a **RPi 3 Cortex-A53** (verified) | OpenAlex full text `acados "Cortex-A53"` |
| 27 | B | Adhau, Patil, Ingole, Sonawane (2019) | Implementation and analysis of nonlinear model predictive controller on embedded systems for real-time applications | ECC 2019, 3359–3364 | 10.23919/ECC.2019.8796118 | https://hal.science/hal-03586196v1/file/tex00005864.pdf | ACADO + qpOASES/qpDUNES/HPMPC HIL on Cortex-M3, PYNQ (Zynq-7000), Raspberry Pi | OpenAlex `acados Raspberry Pi` |
| 28 | B | Khusainov, Kerrigan, Suardi, Constantinides (2018) | Nonlinear predictive control on a heterogeneous computing platform | Control Eng. Pract. 78, 105–115 | 10.1016/j.conengprac.2018.06.016 | https://arxiv.org/pdf/1710.08737 | NMPC on a Zynq-7000 (Cortex-A9 software vs FPGA); SoC-FPGA precedent | OpenAlex full text `"real-time iteration" "Zynq"` |
| 29 | B | Gordon, Winkler, Bedei, Schaber, Pischinger, Andert, Koch (2024) | Introducing a deep neural network-based model predictive control framework for rapid controller implementation | ACC 2024, 5232–5237 | 10.23919/ACC60939.2024.10644830 | https://arxiv.org/pdf/2310.08392 | acados on a **Cortex-A72** (RPi 400) talking to the main controller over UDP; mirrors our "external ARM computer + main controller" split | OpenAlex `acados Raspberry Pi` |
| 30 | B | Ventrilho dos Santos, Zanata, Oliveira (2026) | Latency-aware industrial CPS for connected mobility: real-time benchmarks from NMPC to edge lookup policies | IEEE ICIT 2026, 1–6 | 10.1109/ICIT64854.2026.11491157 | — | acados on an **RPi 4B** HIL with SCHED_FIFO/SCHED_DEADLINE, core pinning, p95/WCET: p95 26.9 ms but WCET 195 ms. A model for reporting tail latency. *Author list from OpenAlex, may be incomplete.* | OpenAlex abstract |

† LNCIS volume 384 is from memory; the Crossref record does not carry the volume number. Check it before citing.

### C-grade (context, top picks)
| Authors (year) | Title | Venue | DOI | Note |
|---|---|---|---|---|
| Quirynen, Di Cairano (2020) | PRESAS: block-structured preconditioning ... primal active-set ... fast MPC | OCAM 41(6), 2282–2307 | 10.1002/oca.2652 | RTI/QP timings on RPi 2 Cortex-A7; testbench with RPi 3 (A53) |
| Lindqvist, Mansouri, Agha-mohammadi, Nikolakopoulos (2020) | Nonlinear MPC for collision avoidance and control of UAVs with dynamic obstacles | RA-L 5(4), 6001–6008 | 10.1109/LRA.2020.3010730 | OpEn/PANOC at Ts = 50 ms (same as ours), but on a laptop |
| Small, Sopasakis, Fresk, Patrinos, Nikolakopoulos (2019) | Aerial navigation in obstructed environments with embedded NMPC | ECC 2019, 3556–3563 | 10.23919/ECC.2019.8796236 | c89 PANOC at 20 Hz onboard a MAV |
| Sathya et al. (2018) | Embedded NMPC for obstacle avoidance using PANOC | ECC 2018, 1523–1528 | 10.23919/ECC.2018.8550253 | PANOC embedded |
| Englert, Völz, Mesmer, Rhein, Graichen (2019) | GRAMPC software framework | Optim. Eng. 20(3), 769–809 | 10.1007/s11081-018-9417-2 | Gradient-based embedded NMPC on ECU hardware |
| Axehill (2015) | Controlling the level of sparsity in MPC | Syst. Control Lett. 76, 1–7 | 10.1016/j.sysconle.2014.12.002 | Theory of partial condensing |
| Quirynen, Vukov, Zanon, Diehl (2015) | Autogenerating microsecond solvers for nonlinear MPC: a tutorial using ACADO integrators | OCAM 36(5), 685–704 | 10.1002/oca.2152 | Integrators and sensitivities in RTI |
| Domahidi, Zgraggen, Zeilinger, Morari, Jones (2012) | Efficient interior point methods for multistage problems arising in receding horizon control | CDC 2012, 668–674 | 10.1109/CDC.2012.6426855 | Origin of FORCES |
| Stellato et al. (2020) | OSQP: an operator splitting solver for quadratic programs | Math. Prog. Comp. 12(4), 637–672 | 10.1007/s12532-020-00179-2 | Embedded QP alternative; OA arXiv 1711.08013 |
| Enrico, Mancini, Capello (2025) | Comparison of NMPC and GPU-parallelized MPPI for real-time UAV control on embedded hardware | Appl. Sci. 15(16), 9114 | 10.3390/app15169114 | acados PIL on a Jetson Orin Nano with PX4. *MDPI; grade C* |
| Pozzan, Elaamery, Cenedese (2022) | NMPC for autonomous landing of a UAV on a moving platform | CCTA 2022, 1240–1245 | 10.1109/CCTA49430.2022.9966054 | ACADO NMPC onboard an RPi 4 on a quadrotor |
| Silvestre, Becker (2020) | Performance analysis of embedded control algorithms used in UAVs | SBESC Estendido 2020, 180–185 | 10.5753/sbesc_estendido.2020.13110 | UAV control timing on RPi 3 (A53); cache effects. Grey-ish venue |
| Nguyen, Schoedel, Alavilli, Plancher, Manchester (2024) | TinyMPC: model-predictive control on resource-constrained microcontrollers | ICRA 2024 | 10.1109/ICRA57147.2024.10610987 | Linear ADMM MPC on an MCU; contrast case |
| Kazim et al. (2024) | Aggressive trajectory tracking for nano quadrotors using embedded NMPC | LNNS (Springer), 317–332 | 10.1007/978-3-031-44851-5_24 | acados-related NMPC with a Crazyflie STM32 in the loop |
| Diehl, Findeisen, Allgöwer, Bock, Schlöder (2005) | Nominal stability of real-time iteration scheme for NMPC | IEE Proc. Control Theory Appl. 152(3), 296–308 | 10.1049/ip-cta:20040008 | RTI stability |

Excluded: Sanikal 2025 (IJCSMC) has A53 + RTI keywords in the abstract, but the venue looks like a predatory journal (suspect). Lv et al. arXiv 2611.01628 (2026) is an unrefereed preprint; it reports an acados SQP comparison onboard, hardware not checked. Keep it only if a 2026 preprint baseline is wanted.

## 3. Search queries executed
- Crossref `query.bibliographic`: each must-verify item, plus FORCES NLP, qpOASES, OSQP, PANOC, OpEn, AS-RTI, advanced-step NMPC, partial condensing (Frison 2016; Axehill), Kouzoupis 2018, Quirynen 2015, computational delay, Salzmann, Torrente, Sun, Domahidi 2012, Silvestre.
- OpenAlex search: `acados Cortex-A53`; `acados Raspberry Pi nonlinear model predictive control`; `real-time iteration nonlinear MPC Raspberry Pi`; `nonlinear model predictive control ARM Cortex-A53 embedded`; `nonlinear model predictive control Zynq UltraScale+ ARM processor`; `acados quadrotor onboard Jetson`; `nonlinear MPC PX4 acados`; `embedded nonlinear MPC quadrotor onboard single-board computer real-time iteration`; `acados embedded microcontroller nonlinear MPC`.
- OpenAlex full text: `acados "Cortex-A53"` (9), `acados "Zynq UltraScale+"` (2), `acados Kria` (0 relevant), `"real-time iteration" "Cortex-A53"` (8), `acados "Raspberry Pi"` (73), `HPIPM "Cortex-A53"` (2), `acados "Cortex-A72"` (11), `acados PX4 offboard` (9), `"real-time iteration" "Zynq"` (12), `acados "Jetson"` (110). Rate-limited, did not run: `"Zynq UltraScale+" "nonlinear model predictive"`, `"KV260" "model predictive control"`, `"Ultra96" "model predictive control"`, `"real-time iteration" "Raspberry Pi"`, `"acados" "Khadas"`.
- arXiv: `abs:acados AND abs:ARM`; `abs:"real-time iteration" AND abs:embedded AND abs:quadrotor`; `abs:"model predictive control" AND abs:"Cortex-A53"` (0); `... AND abs:Kria` (0); `... AND abs:"Zynq UltraScale"` (0); `abs:acados AND abs:PX4`; `all:Kria AND all:control`; `all:KV260`; `abs:acados AND abs:embedded`; `abs:acados AND abs:quadrotor`.
- Semantic Scholar: `acados Zynq`, `HPIPM embedded ARM timing`, `embedded nonlinear MPC quadrotor Raspberry Pi onboard` (no new relevant hits). The other 4 queries got HTTP 429.
- Web search: acados + Kria / Zynq UltraScale+ / A53 solve time (none found); Dini & Saponara hardware (not confirmed).
- Hardware checks: arXiv HTML full text for 2405.09871, 2608.17819, 1710.08737, 1903.08720, 1912.02122, 2010.11264, 2312.01015, 2203.07747, 2310.08392, 2008.00792, 2109.01365, 2102.05773, 2103.11294.

## 4. Notes for reviewer
- **Already in the library:** "Gros et al. RTI tutorial" is very likely the same paper as row 6 (Int. J. Control 93(1):62–80, 2020; online 2016). Use the issue year, 2020.
- **Correction:** Houska et al., Automatica 2011 is the "microsecond range" paper, not "nanosecond".
- **Could not verify:**
  - Dini & Saponara 2022 PIL hardware (IEEE PDF blocked; a full-text index hit mentions Zynq UltraScale+ / A53).
  - Adhau 2019 Raspberry Pi model (HAL blocked).
  - Coates et al., ICUAS 2022 (10.1109/ICUAS54217.2022.9836064), fixed-wing NMPC flight platform. The full text matches acados + Cortex-A53, no OA copy exists, so the board is unverified. **Worth checking**: it may be acados on an A53-class board flying alongside a stock autopilot, which is a close architectural analogue.
  - LNCIS vol. 384 for Diehl et al. 2009.
  - The OA PDF for the HPIPM preprint (arXiv 2003.02547) comes from OpenAlex. I did not open it.
- **Paywalled, no OA found:** FORCES NLP, qpOASES, Kouzoupis 2018, ACADO OCAM/Automatica 2011, AS-RTI, partial condensing 2016, Zanelli ECC 2018, Findeisen 2004, Zavala 2009, Ferreau 2017.
- **Li et al. 2024 / 2026 (VIM4):** check which cluster the acados thread ran on. If it ran on the A53 cluster, it is the nearest prior to an "acados on A53 for a quadrotor" claim.
- **Out of bucket, but the FPGA-side reviewer should know:** Khusainov 2018 and Adhau 2019 both use Zynq-7000.
- **Download incident:** while I was checking the SmallSat poster, WebFetch automatically saved the PDF in the session tool-results folder (harness cache, not the project or library). No PDFs were saved in the project.

## 5. BibTeX (A and B)

```bibtex
@article{verschueren2022acados,
  author  = {Verschueren, Robin and Frison, Gianluca and Kouzoupis, Dimitris and Frey, Jonathan and van Duijkeren, Niels and Zanelli, Andrea and Novoselnik, Branimir and Albin, Thivaharan and Quirynen, Rien and Diehl, Moritz},
  title   = {acados---a modular open-source framework for fast embedded optimal control},
  journal = {Mathematical Programming Computation},
  volume  = {14}, number = {1}, pages = {147--183}, year = {2022},
  doi     = {10.1007/s12532-021-00208-8}
}
@article{frison2020hpipm,
  author  = {Frison, Gianluca and Diehl, Moritz},
  title   = {{HPIPM}: a high-performance quadratic programming framework for model predictive control},
  journal = {IFAC-PapersOnLine},
  volume  = {53}, number = {2}, pages = {6563--6569}, year = {2020},
  doi     = {10.1016/j.ifacol.2020.12.073}
}
@article{frison2018blasfeo,
  author  = {Frison, Gianluca and Kouzoupis, Dimitris and Sartor, Tommaso and Zanelli, Andrea and Diehl, Moritz},
  title   = {{BLASFEO}: Basic Linear Algebra Subroutines for Embedded Optimization},
  journal = {ACM Transactions on Mathematical Software},
  volume  = {44}, number = {4}, pages = {1--30}, year = {2018},
  doi     = {10.1145/3210754}
}
@article{diehl2005rti,
  author  = {Diehl, Moritz and Bock, Hans Georg and Schl{\"o}der, Johannes P.},
  title   = {A Real-Time Iteration Scheme for Nonlinear Optimization in Optimal Feedback Control},
  journal = {SIAM Journal on Control and Optimization},
  volume  = {43}, number = {5}, pages = {1714--1736}, year = {2005},
  doi     = {10.1137/S0363012902400713}
}
@article{diehl2002rti,
  author  = {Diehl, Moritz and Bock, Hans Georg and Schl{\"o}der, Johannes P. and Findeisen, Rolf and Nagy, Zoltan and Allg{\"o}wer, Frank},
  title   = {Real-time optimization and nonlinear model predictive control of processes governed by differential-algebraic equations},
  journal = {Journal of Process Control},
  volume  = {12}, number = {4}, pages = {577--585}, year = {2002},
  doi     = {10.1016/S0959-1524(01)00023-3}
}
@article{gros2020linear,
  author  = {Gros, S{\'e}bastien and Zanon, Mario and Quirynen, Rien and Bemporad, Alberto and Diehl, Moritz},
  title   = {From linear to nonlinear {MPC}: bridging the gap via the real-time iteration},
  journal = {International Journal of Control},
  volume  = {93}, number = {1}, pages = {62--80}, year = {2020},
  doi     = {10.1080/00207179.2016.1222553},
  note    = {Published online 2016. Probably already in the library}
}
@inproceedings{barroscarlos2020efficient,
  author    = {Barros Carlos, B{\'a}rbara and Sartor, Tommaso and Zanelli, Andrea and Frison, Gianluca and Burgard, Wolfram and Diehl, Moritz and Oriolo, Giuseppe},
  title     = {An Efficient Real-Time {NMPC} for Quadrotor Position Control under Communication Time-Delay},
  booktitle = {16th International Conference on Control, Automation, Robotics and Vision (ICARCV)},
  pages     = {982--989}, year = {2020},
  doi       = {10.1109/ICARCV50220.2020.9305513}
}
@inproceedings{zanelli2018human,
  author    = {Zanelli, Andrea and Horn, Greg and Frison, Gianluca and Diehl, Moritz},
  title     = {Nonlinear Model Predictive Control of a Human-sized Quadrotor},
  booktitle = {European Control Conference (ECC)},
  pages     = {1542--1547}, year = {2018},
  doi       = {10.23919/ECC.2018.8550530}
}
@article{hespanhol2021adjoint,
  author  = {Hespanhol, Pedro and Quirynen, Rien},
  title   = {Adjoint-based {SQP} method with block-wise quasi-{Newton} {Jacobian} updates for nonlinear optimal control},
  journal = {Optimization Methods and Software},
  volume  = {36}, number = {5}, pages = {1030--1058}, year = {2021},
  doi     = {10.1080/10556788.2019.1653869},
  note    = {Published online 2019}
}
@article{li2024servo,
  author  = {Li, Jinjie and Sugihara, Junichiro and Zhao, Moju},
  title   = {Servo Integrated Nonlinear Model Predictive Control for Overactuated Tiltable-Quadrotors},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {9}, number = {10}, pages = {8770--8777}, year = {2024},
  doi     = {10.1109/LRA.2024.3451391}
}
@inproceedings{frison2016partial,
  author    = {Frison, Gianluca and Kouzoupis, Dimitris and J{\o}rgensen, John Bagterp and Diehl, Moritz},
  title     = {An efficient implementation of partial condensing for Nonlinear Model Predictive Control},
  booktitle = {55th IEEE Conference on Decision and Control (CDC)},
  pages     = {4457--4462}, year = {2016},
  doi       = {10.1109/CDC.2016.7798946}
}
@incollection{diehl2009efficient,
  author    = {Diehl, Moritz and Ferreau, Hans Joachim and Haverbeke, Niels},
  title     = {Efficient Numerical Methods for Nonlinear {MPC} and Moving Horizon Estimation},
  booktitle = {Nonlinear Model Predictive Control},
  series    = {Lecture Notes in Control and Information Sciences},
  volume    = {384}, pages = {391--417}, publisher = {Springer}, year = {2009},
  doi       = {10.1007/978-3-642-01094-1_32},
  note      = {Volume number not verified via API}
}
@article{houska2011acado,
  author  = {Houska, Boris and Ferreau, Hans Joachim and Diehl, Moritz},
  title   = {{ACADO} toolkit---An open-source framework for automatic control and dynamic optimization},
  journal = {Optimal Control Applications and Methods},
  volume  = {32}, number = {3}, pages = {298--312}, year = {2011},
  doi     = {10.1002/oca.939}
}
@article{houska2011autogen,
  author  = {Houska, Boris and Ferreau, Hans Joachim and Diehl, Moritz},
  title   = {An auto-generated real-time iteration algorithm for nonlinear {MPC} in the microsecond range},
  journal = {Automatica},
  volume  = {47}, number = {10}, pages = {2279--2285}, year = {2011},
  doi     = {10.1016/j.automatica.2011.08.020}
}
@inproceedings{nurkanovic2019asrti,
  author    = {Nurkanovi{\'c}, Armin and Zanelli, Andrea and Albrecht, Sebastian and Diehl, Moritz},
  title     = {The Advanced Step Real Time Iteration for {NMPC}},
  booktitle = {58th IEEE Conference on Decision and Control (CDC)},
  pages     = {5298--5305}, year = {2019},
  doi       = {10.1109/CDC40024.2019.9029543}
}
@article{zavala2009advanced,
  author  = {Zavala, Victor M. and Biegler, Lorenz T.},
  title   = {The advanced-step {NMPC} controller: Optimality, stability and robustness},
  journal = {Automatica},
  volume  = {45}, number = {1}, pages = {86--93}, year = {2009},
  doi     = {10.1016/j.automatica.2008.06.011}
}
@article{findeisen2004delay,
  author  = {Findeisen, Rolf and Allg{\"o}wer, Frank},
  title   = {Computational Delay in Nonlinear Model Predictive Control},
  journal = {IFAC Proceedings Volumes},
  volume  = {37}, number = {1}, pages = {427--432}, year = {2004},
  doi     = {10.1016/S1474-6670(17)38769-4}
}
@inproceedings{stella2017panoc,
  author    = {Stella, Lorenzo and Themelis, Andreas and Sopasakis, Pantelis and Patrinos, Panagiotis},
  title     = {A simple and efficient algorithm for nonlinear model predictive control},
  booktitle = {56th IEEE Conference on Decision and Control (CDC)},
  pages     = {1939--1944}, year = {2017},
  doi       = {10.1109/CDC.2017.8263933}
}
@article{sopasakis2020open,
  author  = {Sopasakis, Pantelis and Fresk, Emil and Patrinos, Panagiotis},
  title   = {{OpEn}: Code Generation for Embedded Nonconvex Optimization},
  journal = {IFAC-PapersOnLine},
  volume  = {53}, number = {2}, pages = {6548--6554}, year = {2020},
  doi     = {10.1016/j.ifacol.2020.12.071}
}
@article{zanelli2020forcesnlp,
  author  = {Zanelli, Andrea and Domahidi, Alexander and Jerez, Juan and Morari, Manfred},
  title   = {{FORCES NLP}: an efficient implementation of interior-point methods for multistage nonlinear nonconvex programs},
  journal = {International Journal of Control},
  volume  = {93}, number = {1}, pages = {13--29}, year = {2020},
  doi     = {10.1080/00207179.2017.1316017}
}
@article{ferreau2014qpoases,
  author  = {Ferreau, Hans Joachim and Kirches, Christian and Potschka, Andreas and Bock, Hans Georg and Diehl, Moritz},
  title   = {{qpOASES}: a parametric active-set algorithm for quadratic programming},
  journal = {Mathematical Programming Computation},
  volume  = {6}, number = {4}, pages = {327--363}, year = {2014},
  doi     = {10.1007/s12532-014-0071-1}
}
@article{kouzoupis2018recent,
  author  = {Kouzoupis, Dimitris and Frison, Gianluca and Zanelli, Andrea and Diehl, Moritz},
  title   = {Recent Advances in Quadratic Programming Algorithms for Nonlinear Model Predictive Control},
  journal = {Vietnam Journal of Mathematics},
  volume  = {46}, number = {4}, pages = {863--882}, year = {2018},
  doi     = {10.1007/s10013-018-0311-1}
}
@article{ferreau2017embedded,
  author  = {Ferreau, Hans Joachim and Alm{\'e}r, Stefan and Verschueren, Robin and Diehl, Moritz and Frick, Damian and Domahidi, Alexander and Jerez, Juan Luis and Stathopoulos, Giorgos and Jones, Colin N.},
  title   = {Embedded Optimization Methods for Industrial Automatic Control},
  journal = {IFAC-PapersOnLine},
  volume  = {50}, number = {1}, pages = {13194--13209}, year = {2017},
  doi     = {10.1016/j.ifacol.2017.08.1946}
}
@article{sun2022comparative,
  author  = {Sun, Sihao and Romero, Angel and Foehn, Philipp and Kaufmann, Elia and Scaramuzza, Davide},
  title   = {A Comparative Study of Nonlinear {MPC} and Differential-Flatness-Based Control for Quadrotor Agile Flight},
  journal = {IEEE Transactions on Robotics},
  volume  = {38}, number = {6}, pages = {3357--3373}, year = {2022},
  doi     = {10.1109/TRO.2022.3177279}
}
@article{salzmann2023rtnmpc,
  author  = {Salzmann, Tim and Kaufmann, Elia and Arrizabalaga, Jon and Pavone, Marco and Scaramuzza, Davide and Ryll, Markus},
  title   = {Real-Time Neural {MPC}: Deep Learning Model Predictive Control for Quadrotors and Agile Robotic Platforms},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {8}, number = {4}, pages = {2397--2404}, year = {2023},
  doi     = {10.1109/LRA.2023.3246839}
}
@article{kayacan2018tracked,
  author  = {Kayacan, Erkan and Young, Sierra N. and Peschel, Joshua M. and Chowdhary, Girish},
  title   = {High-precision control of tracked field robots in the presence of unknown traction coefficients},
  journal = {Journal of Field Robotics},
  volume  = {35}, number = {7}, pages = {1050--1062}, year = {2018},
  doi     = {10.1002/rob.21794}
}
@inproceedings{adhau2019implementation,
  author    = {Adhau, Saket and Patil, Sayli and Ingole, Deepak D. and Sonawane, Dayaram},
  title     = {Implementation and Analysis of Nonlinear Model Predictive Controller on Embedded Systems for Real-Time Applications},
  booktitle = {18th European Control Conference (ECC)},
  pages     = {3359--3364}, year = {2019},
  doi       = {10.23919/ECC.2019.8796118}
}
@article{khusainov2018heterogeneous,
  author  = {Khusainov, Bulat and Kerrigan, Eric C. and Suardi, Andrea and Constantinides, George A.},
  title   = {Nonlinear predictive control on a heterogeneous computing platform},
  journal = {Control Engineering Practice},
  volume  = {78}, pages = {105--115}, year = {2018},
  doi     = {10.1016/j.conengprac.2018.06.016}
}
@inproceedings{gordon2024dnn,
  author    = {Gordon, David C. and Winkler, Alexander and Bedei, Julian and Schaber, Patrick and Pischinger, Stefan and Andert, Jakob and Koch, Charles Robert},
  title     = {Introducing a Deep Neural Network-Based Model Predictive Control Framework for Rapid Controller Implementation},
  booktitle = {American Control Conference (ACC)},
  pages     = {5232--5237}, year = {2024},
  doi       = {10.23919/ACC60939.2024.10644830}
}
@inproceedings{dossantos2026latency,
  author    = {Ventrilho dos Santos, Arnon Bruno and Zanata, Marco and Oliveira, Luiz S.},
  title     = {Latency-Aware Industrial {CPS} for Connected Mobility: Real-Time Benchmarks from {NMPC} to Edge Lookup Policies},
  booktitle = {IEEE International Conference on Industrial Technology (ICIT)},
  pages     = {1--6}, year = {2026},
  doi       = {10.1109/ICIT64854.2026.11491157},
  note      = {Author list from OpenAlex; check against the publisher page}
}
```
