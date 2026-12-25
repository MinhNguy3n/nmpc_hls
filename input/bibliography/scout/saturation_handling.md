# Scout notes: saturation in the prediction model vs. saturation as constraints

Search date: 2026-12-25. Search only; nothing downloaded.
Paper: IFAC NMPC 2027, RQ2. Option (A) puts PX4's tilt-disc clamp ‖a_xy‖ ≤ a_sat and the vertical clamp into the prediction model as an ε-smoothed saturation. Option (B) leaves the clamps out of the dynamics and adds them as slack-softened path constraints with an L1+L2 exact penalty.

Databases: OpenAlex (main source), Crossref (DOI and metadata checks), Unpaywall (OA status), Semantic Scholar (a few abstracts, then rate-limited, HTTP 429), arXiv API (a few queries, then rate-limited, HTTP 429).
Not searched: Google Scholar, IEEE Xplore full text, Scopus.

## Verdict

**I found no NMPC paper that directly compares the two options for a saturating inner loop or actuator under SQP or RTI.** That is: (A) a smoothed saturation inside the prediction model, against (B) a saturation-free model plus soft path constraints. So the plan's claim that "it is less clear whether lifting saturations into constraints beats modelling them" holds up against this search. The gap appears real for SQP-RTI NMPC.

Closest works, by how direct the comparison is:

1. **Tassa, Mansard & Todorov 2014 (ICRA)**, trajectory optimisation with DDP. They compare clamping the controls inside the dynamics (the saturation is in the model) and penalising them against explicit box constraints, and show that clamping and penalising are "not efficient in general". The mechanism is that the gradient is zero in the saturated region. This is the nearest head-to-head comparison, but it uses DDP, not SQP, and hard clamps, not smoothed ones.
2. **Martí-Saumell et al. 2020 (IROS), Squash-Box FDDP.** A smooth sigmoid ("squashing") in the dynamics is the ε-smoothed option (A). They report that naive squashing "damages the convergence rate" because of the plateau. Their fix is a quadratic barrier plus an outer loop that drives the squashed problem to the box-constrained one. In effect, option A only works once it is pushed towards option B.
3. **De Doná, Goodwin & Seron 2000 (Eur. J. Control).** Linear systems. They compare anti-windup, where the saturation sits in the loop, against MPC with the input constraints in the optimiser. They are identical in some single-input cases and close in others. This is the classical-control version of the A-vs-B question.
4. **Hofmann et al. 2021 (arXiv).** The outer MPC models the low-level droop controllers *with* their saturation, which is option A done exactly with mixed integers. They show that a saturating inner loop *enlarges* the set of feasible actions compared with one that must stay unsaturated. This is the main argument *for* A: B is conservative because it forbids the plan from using the saturated region.
5. **Nurkanović, Albrecht & Diehl 2020 (ECC); Stewart & Anitescu 2010 (Numer. Math.).** With a fixed-step integrator, smoothing or relaxation gives correct numerical sensitivities only if h = o(σ). Otherwise spurious local minima can appear. This is a direct caution for ε-smoothing inside an acados ERK integrator.
   - *Caveat for the paper:* this applies only if the argument of the clamp changes *within* a shooting interval, for example a = sat(K(v_ref − v(t))) in PX4's velocity loop. If the clamp acts only on a piecewise-constant input u_k (a Hammerstein input nonlinearity), nothing switches inside an interval. The smoothing then only adds bias, and the gradient plateau from items 1 and 2 is the main concern.
6. **Kerrigan & Maciejowski 2000; Scokaert & Rawlings 1999.** Theory for option B: an L1 (exact) penalty weight above a computable bound reproduces the hard-constrained solution whenever that solution is feasible.

Quadrotor practice tends towards B: constraints on roll/pitch or thrust commands, as in Kamel et al. 2017 and Sun et al. 2022. These works do not test A against B.

## Table (A and B grades; selected C)

| # | Grade | Key | Authors (year) | Venue | DOI | OA PDF | Approach | Relevance | Found by |
|---|---|---|---|---|---|---|---|---|---|
| 1 | A | tassa2014controllimited | Tassa, Mansard, Todorov (2014) | ICRA 2014, pp. 1168–1175 | 10.1109/ICRA.2014.6907001 | none found by Unpaywall | Both compared: clamp in dynamics and penalty vs box constraints (DDP) | Nearest direct comparison; constraints win; zero gradient when saturated | OpenAlex "control-limited differential dynamic programming squashing box" |
| 2 | A | martisaumell2020squashbox | Martí-Saumell, Solà, Mastalli, Santamaria-Navarro (2020) | IROS 2020, pp. 7637–7644 | 10.1109/IROS45743.2020.9340883 | http://hdl.handle.net/2117/345837 (UPCommons) | Smoothed (sigmoid) in dynamics, driven by homotopy towards box constraints; multirotor example | Naive smooth saturation in the model slows convergence; fixed with barrier and continuation | same |
| 3 | A | nurkanovic2020limits | Nurkanović, Albrecht, Diehl (2020) | ECC 2020, pp. 2015–2020 | 10.23919/ECC51009.2020.9143593 | none found | Smoothing / MPCC in dynamics | Need h = o(σ) for correct sensitivities, or spurious local minima appear | OpenAlex "smoothing nonsmooth dynamics …" / Crossref |
| 4 | A | kerrigan2000soft | Kerrigan, Maciejowski (2000) | UKACC Int. Conf. Control 2000 (Cambridge) | **no DOI** (Spiral hdl 10044/1/10241) | https://spiral.imperial.ac.uk:8443/bitstream/10044/1/10241/6/cued_control_53.pdf | Constraints (soft, exact penalty) | Lower bound on the L1 weight so the soft solution equals the hard one | OpenAlex title search; Crossref has no record |
| 5 | A | scokaert1999feasibility | Scokaert, Rawlings (1999) | AIChE J. 45(8):1649–1659 | 10.1002/aic.690450805 | none (closed) | Constraints (soft; L1/L2 trade-off) | Classic on infeasibility handling; why L1 is needed | Crossref |
| 6 | A | dedona2000antiwindup | De Doná, Goodwin, Seron (2000) | Eur. J. Control 6(5):467–477 | 10.1016/S0947-3580(00)71108-3 | none (closed) | Both compared (anti-windup saturation vs constrained MPC), linear | Classical-control analogue of the A-vs-B question | OpenAlex "anti-windup model predictive control" |
| 7 | A | hofmann2021saturation | Hofmann, Sampathirao, Hans, Raisch, Heidt, Bosch (2021) | arXiv:2107.02719 (journal version not found) | 10.48550/arXiv.2107.02719 | https://arxiv.org/pdf/2107.02719 | Model: inner-loop (droop) saturation modelled exactly in outer MPC (MIQP) | Modelling the inner-loop saturation enlarges the feasible set; the argument for A | OpenAlex "saturation-aware model predictive control" |
| 8 | B | stewart2010optimal | Stewart, Anitescu (2010) | Numer. Math. 114(4):653–695 | 10.1007/s00211-009-0262-2 | none | Smoothing of discontinuous ODEs | Origin of the h = o(σ) sensitivity result | Crossref |
| 9 | B | caspari2020smoothing | Caspari, Lüken, Schäfer, Vaupel, Mhamdi, Biegler, Mitsos (2020) | Comput. Chem. Eng. 139:106891 | 10.1016/j.compchemeng.2020.106891 | https://www.sciencedirect.com/science/article/am/pii/S0098135420302076 (accepted manuscript) | Smoothed NCP in DAE for direct shooting | Convergence as σ→0; the direct-shooting analogue of ε-smoothing | OpenAlex "sensitivity smoothing nonsmooth … direct transcription" |
| 10 | B | baumrucker2008mpec | Baumrucker, Renfro, Biegler (2008) | Comput. Chem. Eng. 32(12):2903–2913 | 10.1016/j.compchemeng.2008.02.010 | none | Lifting nonsmooth max/min into complementarity constraints | The exact "lift into constraints" route (MPCC); a third option beyond A and B | Crossref (abstract not retrieved; scope from TLDR and prior knowledge, **check**) |
| 11 | B | mastalli2022boxfddp | Mastalli, Merkt, Martí-Saumell, Ferrolho, Solà, Mansard, Vijayakumar (2022) | Auton. Robots 46(8):985–1005 | 10.1007/s10514-022-10061-w | https://link.springer.com/content/pdf/10.1007/s10514-022-10061-w.pdf | Constraints (box) | Constrained handling of control limits; benchmarked against Knitro | OpenAlex "feasibility-driven control-limited DDP" |
| 12 | B | garone2017reference | Garone, Di Cairano, Kolmanovsky (2017) | Automatica 75:306–328 | 10.1016/j.automatica.2016.08.013 | https://www.sciencedirect.com/science/article/am/pii/S0005109816303715 | Constraints (governor keeps the loop unsaturated) | Context for "keep the plan in the unsaturated region" | Crossref |
| 13 | B | tartaglione2024erg | Tartaglione, Nicotra, Naldi, Garone (2024) | Automatica 166:111696 | 10.1016/j.automatica.2024.111696 | https://doi.org/10.1016/j.automatica.2024.111696 (OA) | Constraints on a cascaded UAV loop (ERG) | Keeps a cascaded multirotor inside its constraint set; separates stabilisation from constraint enforcement | OpenAlex "explicit reference governor …" |
| 14 | B | kamel2017linear | Kamel, Burri, Siegwart (2017) | IFAC-PapersOnLine 50(1):3463–3469 | 10.1016/j.ifacol.2017.08.849 | https://doi.org/10.1016/j.ifacol.2017.08.849 (OA) | Constraints on roll/pitch commands over an attitude inner loop | Standard cascaded MAV NMPC: inner loop modelled, limits as constraints | OpenAlex "linear vs nonlinear MPC rotary wing MAV" |
| 15 | B | sun2022comparative | Sun, Romero, Foehn, Kaufmann, Scaramuzza (2022) | IEEE T-RO 38(6):3357–3373 | 10.1109/TRO.2022.3177279 | https://arxiv.org/pdf/2109.01365 | Constraints (thrust limits) in NMPC vs clipping in DFBC | NMPC beats DFBC on infeasible references; INDI inner loop added | OpenAlex "comparative study NMPC differential flatness" |
| 16 | B | bicego2020nmpc | Bicego, Mazzetto, Carli, Farina, Franchi (2020) | J. Intell. Robot. Syst. 100(3–4):1213–1247 | 10.1007/s10846-020-01250-9 | https://link.springer.com/content/pdf/10.1007/s10846-020-01250-9.pdf | Actuator limits as constraints; no cascade | Argues against the cascaded, low-level-tracker paradigm | OpenAlex "smooth approximation saturation NMPC" |
| 17 | B | zeilinger2014soft | Zeilinger, Morari, Jones (2014) | IEEE TAC 59(5):1190–1202 | 10.1109/TAC.2014.2304371 | https://infoscience.epfl.ch/bitstreams/c93a9ad8-1b19-4bad-b488-8a3245bdd670/download | Constraints (soft) | Soft constraints with stability guarantees | Crossref |
| 18 | B | verschueren2022acados | Verschueren et al. (2022) | Math. Program. Comput. 14(1):147–183 | 10.1007/s12532-021-00208-8 | https://arxiv.org/pdf/1910.13753 | Tooling: slack L1/L2 soft constraints in acados/HPIPM | Implementation reference for option B | Crossref |
| C | C | nurkanovic2022nosnoc | Nurkanović, Diehl (2022) | IEEE L-CSS 6:3110–3115 | 10.1109/LCSYS.2022.3181800 | https://arxiv.org/pdf/2203.11516 | Nonsmooth OCP tooling (FESD) | Mention as the exact alternative to ε-smoothing | OpenAlex |
| C | C | nicotra2018erg | Nicotra, Garone (2018) | IEEE Control Syst. Mag. 38(4):89–107 | 10.1109/MCS.2018.2830081 | http://hdl.handle.net/2013/ULB-DIPOT:oai:dipot.ulb.ac.be:2013/279782 | Governor | ERG framework | OpenAlex |
| C | C | gros2020rti | Gros, Zanon, Quirynen, Bemporad, Diehl (2020; online 2016) | Int. J. Control 93(1):62–80 | 10.1080/00207179.2016.1222553 | none | RTI context | RTI background | OpenAlex |
| C | C | bemporad1999mld | Bemporad, Morari (1999) | Automatica 35(3):407–427 | 10.1016/S0005-1098(98)00178-2 | — | Exact (mixed-integer) saturation modelling | The third route, not real-time on an A53 | Crossref |
| C | C | metzler2020fidelity | Metzler, Tavernini, Gruber, Sorniotti (2020/21) | IEEE TCST 29(5):1964–1980 | 10.1109/TCST.2020.3012683 | IEEE OA | Smooth saturation in model (tyre) | Automotive analogue: a simple saturating tyre model is enough in the predictor | OpenAlex |

Other C items: de Oliveira and Biegler 1994, AIChE J. 40:1138, DOI 10.1002/aic.690400706. It is the origin of exact penalties for soft MPC constraints but falls before the 1995 window. Also Kamel et al. 2017, ROS chapter, DOI 10.1007/978-3-319-54927-9_1, and Nguyen et al. 2021, MAV MPC survey (ECC), DOI 10.23919/ECC54610.2021.9654841.

## Search queries executed

- OpenAlex: "nonlinear model predictive control saturation prediction model versus constraints"; "smooth approximation saturation nonlinear model predictive control"; "model predictive control saturated inner loop cascade"; "input saturation model predictive control prediction model actuator saturation included"; "smoothing nonsmooth dynamics optimal control max function gradient"; "finite elements with switch detection …"; "NOSNOC …"; "optimal control … discontinuous differential equations Stewart Anitescu"; "smoothing complementarity nonlinear model predictive control"; "sensitivity smoothing nonsmooth dynamics direct transcription convergence"; "control-limited differential dynamic programming squashing function box constraints"; "feasibility-driven approach control-limited DDP"; "anti-windup model predictive control reflections connections"; "linear vs nonlinear MPC … rotary wing MAV"; "quadrotor model predictive control tilt angle constraint thrust cone"; "smooth saturation function hyperbolic tangent MPC …"; "MPC of systems with saturating low-level controllers hierarchical"; "nonlinear MPC quadrotor PX4 acceleration setpoint offboard"; "Hammerstein MPC input saturation"; "saturated control input reformulation constraints NMPC comparison"; "nested saturation MPC quadrotor"; "comparative study NMPC differential flatness"; "explicit reference governor …"; "powered descent thrust pointing constraint"; "multirotor MPC thrust vector constraint attitude controller cascaded"; "soft constraints slack variables NMPC exact penalty L1"; "max function smoothing log-sum-exp optimal control"; "friction circle constraint MPC tire saturation"; "real-time iteration NMPC smooth approximation saturation"; "sigmoid squashing control bounds MPC quadrotor"; "saturation-aware model predictive control"; "MPC prediction closed loop saturated PID inner controller"; "nonsmooth model NMPC smoothing vs complementarity case study".
- Crossref: verification lookups for every DOI above.
- Semantic Scholar: 3 queries; 2 rate-limited. Used afterwards only for abstract and TLDR lookups.
- arXiv API: about 8 queries, few hits, then rate-limited.

## Notes for reviewer

- **Kerrigan & Maciejowski 2000 has no DOI** (UKACC Control 2000 proceedings). Cite it with the Spiral handle and CUED report URL. OpenAlex lists IET Digital Library as a location but gives no DOI.
- **Stewart & Anitescu.** Crossref gives an issue year of 2009 (online first). The printed volume, 114(4), is from 2010.
- **Gros et al., RTI.** Online 2016; printed in IJC 93(1), 2020.
- **Hofmann et al. 2021.** I could confirm only the arXiv version. A journal or conference version may exist; check before citing. A related 2026 CoDIT paper by Pratap, Hofmann and Hans (DOI 10.1109/CoDIT70676.2026.11630950) continues the line.
- **Baumrucker et al. 2008.** The abstract was not retrievable because the publisher withheld it. Its description here (max/min reformulated as complementarity) comes from the Semantic Scholar TLDR and general knowledge. Verify against the paper.
- **Tassa et al. 2014.** The "clamping vs penalizing vs box-QP" comparison is in the abstract. That the clamping variant is a saturation in the dynamics, giving zero gradients, is my reading. Confirm in Sec. III of the paper.
- **Dao, Nguyen & Le 2026** (arXiv:2610.35165) is a quadrotor controller-comparison preprint. It finds that whether the predictor models the motors (lag plus saturation) changes controller rankings. It is not peer-reviewed; grade C.
- **Paywalled key works:** Scokaert & Rawlings, De Doná et al., Tassa et al., Nurkanović et al. 2020, Baumrucker et al.
- **Suggested framing for RQ2.** Option A can exploit saturation (Hofmann) but suffers gradient plateaus (Tassa; Martí-Saumell). Option B has exact-penalty guarantees (Kerrigan & Maciejowski) but is conservative. The h = o(σ) caveat (Nurkanović 2020) applies only if the clamp argument is state-dependent within a shooting interval.

## BibTeX (A and B)

```bibtex
@inproceedings{tassa2014controllimited,
  author    = {Tassa, Yuval and Mansard, Nicolas and Todorov, Emo},
  title     = {Control-limited differential dynamic programming},
  booktitle = {2014 IEEE International Conference on Robotics and Automation (ICRA)},
  pages     = {1168--1175},
  year      = {2014},
  doi       = {10.1109/ICRA.2014.6907001}
}

@inproceedings{martisaumell2020squashbox,
  author    = {Mart{\'i}-Saumell, Josep and Sol{\`a}, Joan and Mastalli, Carlos and Santamaria-Navarro, {\`A}ngel},
  title     = {Squash-Box Feasibility Driven Differential Dynamic Programming},
  booktitle = {2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages     = {7637--7644},
  year      = {2020},
  doi       = {10.1109/IROS45743.2020.9340883}
}

@inproceedings{nurkanovic2020limits,
  author    = {Nurkanovi{\'c}, Armin and Albrecht, Sebastian and Diehl, Moritz},
  title     = {Limits of {MPCC} Formulations in Direct Optimal Control with Nonsmooth Differential Equations},
  booktitle = {2020 European Control Conference (ECC)},
  pages     = {2015--2020},
  year      = {2020},
  doi       = {10.23919/ECC51009.2020.9143593}
}

@inproceedings{kerrigan2000soft,
  author    = {Kerrigan, Eric C. and Maciejowski, Jan M.},
  title     = {Soft constraints and exact penalty functions in model predictive control},
  booktitle = {Proceedings of the UKACC International Conference (Control 2000)},
  address   = {Cambridge, UK},
  year      = {2000},
  note      = {No DOI. Imperial College Spiral hdl:10044/1/10241},
  url       = {http://hdl.handle.net/10044/1/10241}
}

@article{scokaert1999feasibility,
  author  = {Scokaert, Pierre O. M. and Rawlings, James B.},
  title   = {Feasibility issues in linear model predictive control},
  journal = {AIChE Journal},
  volume  = {45},
  number  = {8},
  pages   = {1649--1659},
  year    = {1999},
  doi     = {10.1002/aic.690450805}
}

@article{dedona2000antiwindup,
  author  = {De Don{\'a}, Jos{\'e} A. and Goodwin, Graham C. and Seron, Mar{\'i}a M.},
  title   = {Anti-windup and Model Predictive Control: Reflections and Connections},
  journal = {European Journal of Control},
  volume  = {6},
  number  = {5},
  pages   = {467--477},
  year    = {2000},
  doi     = {10.1016/S0947-3580(00)71108-3}
}

@misc{hofmann2021saturation,
  author        = {Hofmann, Steffen and Sampathirao, Ajay Kumar and Hans, Christian A. and Raisch, J{\"o}rg and Heidt, Alexander and Bosch, E.},
  title         = {Saturation-Aware Model Predictive Energy Management for Droop-Controlled Islanded Microgrids},
  year          = {2021},
  eprint        = {2107.02719},
  archiveprefix = {arXiv},
  doi           = {10.48550/arXiv.2107.02719},
  note          = {Check for a peer-reviewed version}
}

@article{stewart2010optimal,
  author  = {Stewart, David E. and Anitescu, Mihai},
  title   = {Optimal control of systems with discontinuous differential equations},
  journal = {Numerische Mathematik},
  volume  = {114},
  number  = {4},
  pages   = {653--695},
  year    = {2010},
  doi     = {10.1007/s00211-009-0262-2}
}

@article{caspari2020smoothing,
  author  = {Caspari, Adrian and L{\"u}ken, Lukas and Sch{\"a}fer, Pascal and Vaupel, Yannic and Mhamdi, Adel and Biegler, Lorenz T. and Mitsos, Alexander},
  title   = {Dynamic optimization with complementarity constraints: Smoothing for direct shooting},
  journal = {Computers \& Chemical Engineering},
  volume  = {139},
  pages   = {106891},
  year    = {2020},
  doi     = {10.1016/j.compchemeng.2020.106891}
}

@article{baumrucker2008mpec,
  author  = {Baumrucker, B. T. and Renfro, J. G. and Biegler, L. T.},
  title   = {{MPEC} problem formulations and solution strategies with chemical engineering applications},
  journal = {Computers \& Chemical Engineering},
  volume  = {32},
  number  = {12},
  pages   = {2903--2913},
  year    = {2008},
  doi     = {10.1016/j.compchemeng.2008.02.010}
}

@article{mastalli2022boxfddp,
  author  = {Mastalli, Carlos and Merkt, Wolfgang and Mart{\'i}-Saumell, Josep and Ferrolho, Henrique and Sol{\`a}, Joan and Mansard, Nicolas and Vijayakumar, Sethu},
  title   = {A feasibility-driven approach to control-limited {DDP}},
  journal = {Autonomous Robots},
  volume  = {46},
  number  = {8},
  pages   = {985--1005},
  year    = {2022},
  doi     = {10.1007/s10514-022-10061-w}
}

@article{garone2017reference,
  author  = {Garone, Emanuele and Di Cairano, Stefano and Kolmanovsky, Ilya},
  title   = {Reference and command governors for systems with constraints: A survey on theory and applications},
  journal = {Automatica},
  volume  = {75},
  pages   = {306--328},
  year    = {2017},
  doi     = {10.1016/j.automatica.2016.08.013}
}

@article{tartaglione2024erg,
  author  = {Tartaglione, Gaetano and Nicotra, Marco M. and Naldi, Roberto and Garone, Emanuele},
  title   = {A constrained control framework for unmanned aerial vehicles based on Explicit Reference Governor},
  journal = {Automatica},
  volume  = {166},
  pages   = {111696},
  year    = {2024},
  doi     = {10.1016/j.automatica.2024.111696}
}

@article{kamel2017linear,
  author  = {Kamel, Mina and Burri, Michael and Siegwart, Roland},
  title   = {Linear vs Nonlinear {MPC} for Trajectory Tracking Applied to Rotary Wing Micro Aerial Vehicles},
  journal = {IFAC-PapersOnLine},
  volume  = {50},
  number  = {1},
  pages   = {3463--3469},
  year    = {2017},
  doi     = {10.1016/j.ifacol.2017.08.849}
}

@article{sun2022comparative,
  author  = {Sun, Sihao and Romero, Angel and Foehn, Philipp and Kaufmann, Elia and Scaramuzza, Davide},
  title   = {A Comparative Study of Nonlinear {MPC} and Differential-Flatness-Based Control for Quadrotor Agile Flight},
  journal = {IEEE Transactions on Robotics},
  volume  = {38},
  number  = {6},
  pages   = {3357--3373},
  year    = {2022},
  doi     = {10.1109/TRO.2022.3177279}
}

@article{bicego2020nmpc,
  author  = {Bicego, Davide and Mazzetto, Jacopo and Carli, Ruggero and Farina, Marcello and Franchi, Antonio},
  title   = {Nonlinear Model Predictive Control with Enhanced Actuator Model for Multi-Rotor Aerial Vehicles with Generic Designs},
  journal = {Journal of Intelligent \& Robotic Systems},
  volume  = {100},
  number  = {3--4},
  pages   = {1213--1247},
  year    = {2020},
  doi     = {10.1007/s10846-020-01250-9}
}

@article{zeilinger2014soft,
  author  = {Zeilinger, Melanie N. and Morari, Manfred and Jones, Colin N.},
  title   = {Soft Constrained Model Predictive Control With Robust Stability Guarantees},
  journal = {IEEE Transactions on Automatic Control},
  volume  = {59},
  number  = {5},
  pages   = {1190--1202},
  year    = {2014},
  doi     = {10.1109/TAC.2014.2304371}
}

@article{verschueren2022acados,
  author  = {Verschueren, Robin and Frison, Gianluca and Kouzoupis, Dimitris and Frey, Jonathan and van Duijkeren, Niels and Zanelli, Andrea and Novoselnik, Branimir and Albin, Thivaharan and Quirynen, Rien and Diehl, Moritz},
  title   = {acados---a modular open-source framework for fast embedded optimal control},
  journal = {Mathematical Programming Computation},
  volume  = {14},
  number  = {1},
  pages   = {147--183},
  year    = {2022},
  doi     = {10.1007/s12532-021-00208-8}
}
```
