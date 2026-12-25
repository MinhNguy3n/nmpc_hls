# Scout: setpoint-level MPC over a stock autopilot, and closed-loop / grey-box identification of autopilot dynamics

Scouted 2026-12-25 for the IFAC NMPC 2027 paper (acados SQP-RTI sends velocity setpoints to the stock PX4 position/velocity controller; grey-box model of PX4's closed loop with a first-order velocity response, τ ≈ 0.28 s, plus tilt and acceleration saturations, identified in SITL).

Nothing was downloaded. Metadata was checked against Crossref (all DOIs below resolve) and OpenAlex. Control levels were read from abstracts or the arXiv/MDPI HTML full text where marked **[txt]**. Where marked **[mem]**, they come from memory and have not been checked against the paper.

Coverage limits: the OpenAlex free daily budget ran out partway through. Semantic Scholar returned HTTP 429 for every query. The arXiv API throttled after about 10 calls. The last third of the search ran through Crossref and web search, so recall for 2024–2026 conference papers is weaker than for journals.

## Verdict on the novelty claim

> Claim under test: *"Most quadrotor NMPC replaces the autopilot's inner loops; NMPC that sends setpoints to a stock autopilot is under-studied."*

1. **"Replaces the inner loops" is too strong.** Most quadrotor (N)MPC replaces the autopilot's **position and velocity loops** and commands body rates and collective thrust: Sun 2022, Falanga 2018, Torrente 2021, Romero 2022, Foehn 2022, Enrico 2025, Meere 2026. A large and canonical line instead commands **attitude and thrust** to the stock attitude loop and models that loop as an identified first-order lag: Kamel 2017a/b, Sa 2017, Jiang 2022, Sankaranarayanan 2023, the Bebop/Anafi works, and the ETH fixed-wing work of Stastny 2018. Kamel et al. is the most-cited quadrotor MPC reference, and it is an "MPC over a stock inner loop with an identified closed-loop model". Reviewers will know this. Suggested wording: *"most quadrotor NMPC replaces the autopilot's position and velocity loops and commands attitude, body rates or thrust; it keeps at most the attitude or rate loop."*
2. **MPC that commands velocity or position setpoints to a stock loop exists, but it is thin and scattered.** Found so far:
   - **Position setpoints:** Saccani & Fagiano 2021 (ECC) and Saccani, Cecchin & Fagiano 2023 (TCST). Linear MPC sends position set-points to a low-level position controller, and the prediction model is an LTI model of the *closed loop*, tuned by identification. This is the strongest prior art. It is linear MPC with a set-membership uncertainty treatment, not NMPC over PX4's saturations. **[txt for ECC]**
   - **Vertical velocity only (with tilt angles horizontally):** Amiri & Hosseinzadeh 2024 (IFAC-PapersOnLine), Jafari Ozoumchelooei & Hosseinzadeh 2025 (ACC), Goldschmid & Ahmad 2025 (ECMR), Sa 2017, Castillo-López 2017, Dentler 2016. These command roll and pitch angles plus a climb rate to a closed commercial autopilot (Bebop, Anafi, AR.Drone, DJI N1). Horizontally they are attitude-level.
   - **Velocity setpoints to PX4, closed loop identified from SITL, but no MPC:** Pham & Vu 2026 (*Actuators* 15(12):654, published 2026-12-08). They identify PX4's velocity loop from SITL logs as a first- or second-order lag with dead time (about 0.67 s in total). This is the **closest neighbour** of the grey-box-model contribution. It must be cited and contrasted, and the gap between their 0.67 s and our τ ≈ 0.28 s must be explained (dead time plus lag vs a pure time constant, the vehicle model, PX4 version, and the MPC_ACC/JERK trajectory generator in the loop).
   - **Reference-governor work:** the ERG literature (Nicotra, Garone, Convens, Tartaglione 2024 Automatica) adds constraint handling on top of a pre-stabilised UAV. It is setpoint-level by construction, but it is not receding-horizon NMPC.
   - I found **no peer-reviewed paper** in which an *NMPC* sends *horizontal velocity setpoints* to a *stock PX4 or ArduPilot* position/velocity controller using a model that includes PX4's tilt and acceleration saturations. Web searches turned up hobby and GitHub projects that do exactly this (OSQP linear MPC with a first-order PX4 velocity-loop model). Treat the idea as known in practice even if it is unpublished.
3. **Recommended wording:** *"NMPC at the velocity-setpoint interface of a stock autopilot, with an identified model of the autopilot's closed velocity loop **including its saturations**, has received little attention. Closest are linear MPC on an identified closed position loop [Saccani 2021/2023], MPC over identified closed attitude loops [Kamel 2017; Sa 2017; Amiri 2024], and identification of PX4's velocity loop for a non-predictive tracker [Pham 2026]."* Make the novelty the **combination** (NMPC + PX4 velocity interface + saturation-aware grey-box closed-loop model + embedded A53), not the setpoint level alone.
4. Risk to check: Hosseini Moghaddam & Arslan 2026 (IEEE Access) report that PX4's own PID cascade **trails the reference by 150–380 ms** and that MPC inside PX4 firmware beats it 1.7–3.3× in flight. A reviewer may ask why we keep that cascade. Answer with the deployment and certification argument (stock firmware, failsafes, no reflashing) and with the SITL lag numbers.

## Candidate table

Level = what the MPC commands. CPU = where it runs. Q = the query family that found it (OA = OpenAlex, CR = Crossref, AX = arXiv, WS = web search).

| # | Grade | Ref | Venue | Level commanded | Onboard / CPU | Relevance (one line) | Q |
|---|---|---|---|---|---|---|---|
| 1 | A | Saccani & Fagiano 2021 | ECC 2021, 1577–1582 | **position set-points** to low-level position loop; LTI closed-loop model identified **[txt]** | sim (ECC) | Strongest prior art: setpoint-level MPC with an identified closed-loop model | OA "multitrajectory" / CR |
| 2 | A | Saccani, Cecchin & Fagiano 2023 | IEEE TCST 31(5) 1982–1997 | **position set-points** to lower loops **[abstract]** | real flight on an off-the-shelf prototype; CPU not checked | Journal version with experiments; set-membership model uncertainty | OA "commercial drone closed-loop model" |
| 3 | A | Amiri & Hosseinzadeh 2024 | IFAC-PapersOnLine 58(28) 330–335 | pitch and roll angle + **vertical velocity** to Bebop 2 stock autopilot; closed-loop linear 2nd-order model identified **[txt]** | MATLAB on host PC **[txt: MATLAB Parrot package]** | IFAC-venue precedent for "closed-loop identification + MPC on a stock autopilot" | OA "MPC Parrot Bebop velocity" |
| 4 | A | Pham & Vu 2026 | Actuators 15(12) 654 | **velocity setpoints to PX4** (non-MPC tracker); PX4 velocity loop identified from SITL as lag + dead time ≈0.67 s **[txt]** | PX4 SITL | Closest neighbour for the grey-box PX4 velocity-loop model; cites Kamel 2017 for "first-order closed-loop attitude for MPC" | OA "PX4 velocity setpoint" |
| 5 | A | Kamel, Burri & Siegwart 2017 | IFAC-PapersOnLine 50(1) 3463–3469 | attitude + thrust to the stock attitude loop; first-order closed-loop attitude model **[mem]** | onboard (Intel NUC / AscTec class) **[mem]** | Canonical: MPC kept above the autopilot's attitude loop; its own LMPC vs NMPC comparison | CR (must-verify) |
| 6 | A | Kamel, Stastny, Alexis & Siegwart 2017 | ROS: The Complete Reference (Vol. 2), SCI 707, 3–39 | attitude + thrust (mav_control_rw) to the autopilot (incl. PX4 / MAVROS interface) **[mem]** | onboard | Tutorial reference for "identify the closed-loop attitude, then MPC" | CR (must-verify) |
| 7 | A | Stastny & Siegwart 2018 | ICUAS 2018, 432–442 | NMPC over **off-the-shelf** fixed-wing attitude loops; "identified control-augmented dynamics" **[abstract]** | onboard, PX4 fixed-wing **[mem]** | Methodological twin (grey-box ID of autopilot closed loop for NMPC), but fixed-wing and attitude-level | OA |
| 8 | A | Sa et al. 2017 | FSR 2017 (SPAR 5), 605–620 | roll/pitch angle, yaw rate, **vertical velocity** to DJI N1; first-order closed-loop models identified **[abstract + WS]** | onboard / companion **[mem]** | Grey-box closed-loop ID of a stock autopilot for MPC | OA "MPC DJI SDK" |
| 9 | A | Nguyen, Kamel, Alexis & Siegwart 2021 | ECC 2021, 1556–1563 | survey | – | Anchor for "what MPC levels are used on MAVs" | CR (must-verify) |
| 10 | A | Sun, Romero, Foehn, Kaufmann & Scaramuzza 2022 | IEEE T-RO 38(6) 3357–3373 | collective thrust + body rates (+INDI) **[abstract]** | offboard + onboard (Agilicious) | Anchor: agile NMPC replaces outer **and** adds inner loops | CR (must-verify) |
| 11 | B | Hosseini Moghaddam & Arslan 2026 | IEEE Access (early access) | MPC/DFBC inside PX4 firmware (replaces position/attitude loops) **[abstract]** | Cortex-M7 480 MHz, about 70 % load | Contrast: PX4 cascade lags 150–380 ms; MPC embedded in the FC | CR |
| 12 | B | Meere et al. 2026 | arXiv 2609.31185 | body rates + collective thrust to PX4 **[txt]** | **Raspberry Pi 4, acados SQP-RTI** (Python) | Same tooling and class of CPU as ours, but replaces PX4's velocity loop | AX "PX4 predictive" |
| 13 | B | Goldschmid & Ahmad 2025 | ECMR 2025, 1–8 | roll/pitch, yaw rate, **vertical velocity** to Anafi firmware **[txt]** | laptop (i7-6600U) | MPC over a closed commercial autopilot; beats Parrot PID | OA |
| 14 | B | Jafari Ozoumchelooei & Hosseinzadeh 2025 | ACC 2025, 3379–3384 | same interface as #3 (Bebop 2) **[abstract]** | host PC | Robust (tube) version of #3 | OA |
| 15 | B | Jiang et al. 2022 | Aerospace 9(8) 460 | roll/pitch commands to the PX4 attitude loop; first-order inner-loop lags τφ, τθ **[txt]** | PX4 SITL + indoor flight | PX4 + first-order closed-loop attitude + ACADO NN-MPC | OA "outer-loop PX4" |
| 16 | B | Sankaranarayanan et al. 2023 | ICUAS 2023, 1155–1161 | thrust + roll/pitch refs to the onboard low-level controller; first-order inner-loop model **[txt]** | edge server over 5G (PANOC) | Outer-loop NMPC over a stock inner loop | OA |
| 17 | B | Báča et al. 2018 | IROS 2018, 6753–6760 | MPC tracker → reference for nonlinear feedback → PX4 attitude rate **[abstract + mem]** | onboard i7 (MRS) | Hierarchical; MPC is a reference generator above the user's own controller | CR |
| 18 | B | Castillo-López, Olivares-Méndez & Voos 2017 | ROBOT 2017 (AISC 693), 829–840 | AR.Drone commands; per-channel first-order-plus-delay model identified **[WS]** | ground PC **[mem]** | Closed-loop FOPDT of a commercial autopilot for MPC | WS |
| 19 | B | Dentler, Kannan, Olivares-Méndez & Voos 2016 | CCA 2016, 519–525 | AR.Drone 2 commands (described as velocity commands over WiFi; check whether they are tilt-normalised) **[WS]** | ground PC, <2 ms | Early "MPC on commercial quadrotor" with a semilinear closed-loop model | CR |
| 20 | B | Pinto et al. 2020 | ICUAS 2020, 939–947 | high-level (closed-loop) model of Bebop 2 identified; non-MPC controllers **[abstract]** | ground PC | Grey-box high-level model of a stock autopilot | OA |
| 21 | B | Ayyad et al. 2022 | IEEE TCST 30(4) 1561–1577 | n/a (identification) | – | Relay-feedback identification of multirotor loops with delay | CR |
| 22 | B | Tartaglione, Nicotra, Naldi & Garone 2024 | Automatica 166, 111696 | ERG on the reference of a pre-stabilised UAV **[abstract title]** | – | Reference-governor family: setpoint-level constraint handling | OA "explicit reference governor UAV" |
| 23 | B | Convens, Merckaert, Vanderborght & Nicotra 2021 | Front. Robot. AI 8, 663809 | ERG on Crazyflie position references, onboard **[title]** | Crazyflie STM32 onboard | Setpoint-level, onboard, provable safety | OA "reference governor quadrotor" |
| 24 | B | Falanga, Foehn, Lu & Scaramuzza 2018 | IROS 2018, 1–8 | body rates + thrust **[mem]** | onboard (Odroid/TX2 class) **[mem]** | Context: NMPC replaces position/attitude loops | CR (must-verify) |
| 25 | B | Torrente, Kaufmann, Föhn & Scaramuzza 2021 | IEEE RA-L 6(2) 3769–3776 | body rates + thrust **[mem]** | offboard + onboard | Context: data-driven augmentation of the full model | CR (must-verify) |
| 26 | B | Foehn et al. 2022 | Sci. Robot. 7(67) eabl6259 | body rates / thrust or rotor thrusts | Jetson TX2 onboard | Context: agile stack bypasses the stock autopilot | CR (must-verify) |
| 27 | B | Romero, Sun, Foehn & Scaramuzza 2022 | IEEE T-RO 38(6) 3340–3356 | body rates + thrust **[mem]** | offboard | Context (MPCC) | CR (must-verify) |
| 28 | B | Hanover et al. 2024 | IEEE T-RO 40, 3044–3067 | survey | – | Context anchor (racing control stacks) | CR (must-verify) |
| 29 | C | Enrico, Mancini & Capello 2025 | Appl. Sci. 15(16) 9114 | body rates + thrust to PX4 **[txt]** | Jetson Orin Nano (PITL), acados | Embedded acados NMPC over PX4 | OA |
| 30 | C | Erünsal, Zheng, Ventura & Martinoli 2022 | IROS 2022, 12106–12113 | not checked (likely attitude + thrust) | onboard | LMPC vs NMPC on a constrained onboard budget | CR |
| 31 | C | Rohr et al. 2021 | IEEE RA-L 6(3) 5776–5783 | throttle, tilt rate, pitch-angle setpoints (tiltwing, PX4) | onboard | High-level NMPC over PX4 inner loops (VTOL) | OA |
| 32 | C | Amadi 2018 (MEng thesis, Stellenbosch) | thesis | MPC on Pixhawk | Pixhawk | Grey literature only | OA |
| 33 | C | Byun et al. 2019 | arXiv 1905.09396 | high-level planner; **level not verified** (PDF unreadable) | ? | Possible MPC → setpoint chaser | WS |

Also seen but not graded (peripheral or unverified level): Lunni et al. 2017 ICUAS (10.1109/icuas.2017.7991347); Feng et al. 2018 Drones 2(4):34; Persson & Wahlberg 2019 AIAA (10.2514/6.2019-1169); Nägeli et al. 2017 RA-L 2(3):1696; Tallamraju et al. 2018 SSRR; Bouffard et al. 2012 ICRA (attitude to AscTec); Luis et al. 2020 RA-L (Crazyflie DMPC); Mehndiratta & Kayacan 2019 Auton. Robots 43:2209 (Bebop NMPC, attitude-level); Hentzen et al. 2019 IROS; Báča et al. 2021 JINT 102:26 (MRS system); Andrade et al. 2019 Sensors 19:4067 (ArduPilot SITL, fixed-wing MPC path planning).

## BibTeX (A and B)

```bibtex
@inproceedings{saccani2021mtmpc,
  author    = {Saccani, Danilo and Fagiano, Lorenzo},
  title     = {Autonomous {UAV} Navigation in an Unknown Environment via Multi-Trajectory Model Predictive Control},
  booktitle = {2021 European Control Conference (ECC)},
  year      = {2021},
  pages     = {1577--1582},
  doi       = {10.23919/ECC54610.2021.9655166},
  note      = {OA: https://arxiv.org/abs/2611.30463}
}
@article{saccani2023mtmpc,
  author  = {Saccani, Danilo and Cecchin, Leonardo and Fagiano, Lorenzo},
  title   = {Multitrajectory Model Predictive Control for Safe {UAV} Navigation in an Unknown Environment},
  journal = {IEEE Transactions on Control Systems Technology},
  year    = {2023},
  volume  = {31},
  number  = {5},
  pages   = {1982--1997},
  doi     = {10.1109/TCST.2022.3216989}
}
@article{amiri2024closedloop,
  author  = {Amiri, Mohsen and Hosseinzadeh, Mehdi},
  title   = {Closed-Loop Model Identification and {MPC}-based Navigation of Quadcopters: A Case Study of {Parrot Bebop 2}},
  journal = {IFAC-PapersOnLine},
  year    = {2024},
  volume  = {58},
  number  = {28},
  pages   = {330--335},
  doi     = {10.1016/j.ifacol.2025.01.016},
  note    = {OA: https://arxiv.org/abs/2404.07267}
}
@article{pham2026velocityloop,
  author  = {Pham, Xuan Tung and Vu, Dinh Quy},
  title   = {The Autopilot's Velocity Loop as the Actuator: Sizing the Reference Lead for Multirotor Tracking of a Moving Ground Platform in {PX4} Simulation},
  journal = {Actuators},
  year    = {2026},
  volume  = {15},
  number  = {12},
  pages   = {654},
  doi     = {10.3390/act15120654},
  note    = {OA: https://www.mdpi.com/2076-0825/15/12/654. Crossref stores the name order as family=Tung; the MDPI page gives Pham Xuan Tung (family name Pham)}
}
@article{kamel2017linear,
  author  = {Kamel, Mina and Burri, Michael and Siegwart, Roland},
  title   = {Linear vs Nonlinear {MPC} for Trajectory Tracking Applied to Rotary Wing Micro Aerial Vehicles},
  journal = {IFAC-PapersOnLine},
  year    = {2017},
  volume  = {50},
  number  = {1},
  pages   = {3463--3469},
  doi     = {10.1016/j.ifacol.2017.08.849}
}
@incollection{kamel2017ros,
  author    = {Kamel, Mina and Stastny, Thomas and Alexis, Kostas and Siegwart, Roland},
  title     = {Model Predictive Control for Trajectory Tracking of Unmanned Aerial Vehicles Using {Robot Operating System}},
  booktitle = {Robot Operating System ({ROS}): The Complete Reference (Volume 2)},
  editor    = {Koubaa, Anis},
  series    = {Studies in Computational Intelligence},
  volume    = {707},
  publisher = {Springer},
  year      = {2017},
  pages     = {3--39},
  doi       = {10.1007/978-3-319-54927-9_1},
  note      = {editor and volume from memory; DOI and pages Crossref-verified}
}
@inproceedings{stastny2018nmpcfw,
  author    = {Stastny, Thomas J. and Siegwart, Roland},
  title     = {Nonlinear Model Predictive Guidance for Fixed-wing {UAVs} Using Identified Control Augmented Dynamics},
  booktitle = {2018 International Conference on Unmanned Aircraft Systems (ICUAS)},
  year      = {2018},
  pages     = {432--442},
  doi       = {10.1109/ICUAS.2018.8453377},
  note      = {OA: https://arxiv.org/abs/1802.02624}
}
@inproceedings{sa2017dji,
  author    = {Sa, Inkyu and Kamel, Mina and Khanna, Raghav and Popovi{\'c}, Marija and Nieto, Juan and Siegwart, Roland},
  title     = {Dynamic System Identification, and Control for a Cost-Effective and Open-Source Multi-rotor {MAV}},
  booktitle = {Field and Service Robotics},
  series    = {Springer Proceedings in Advanced Robotics},
  volume    = {5},
  publisher = {Springer},
  year      = {2018},
  pages     = {605--620},
  doi       = {10.1007/978-3-319-67361-5_39},
  note      = {online 2017-11; SPAR volume 5 from memory; OA: https://arxiv.org/abs/1701.08623}
}
@inproceedings{nguyen2021mpcsurvey,
  author    = {Nguyen, Huan and Kamel, Mina and Alexis, Kostas and Siegwart, Roland},
  title     = {Model Predictive Control for Micro Aerial Vehicles: A Survey},
  booktitle = {2021 European Control Conference (ECC)},
  year      = {2021},
  pages     = {1556--1563},
  doi       = {10.23919/ECC54610.2021.9654841},
  note      = {OA: https://arxiv.org/abs/2011.11104}
}
@article{sun2022nmpcdfbc,
  author  = {Sun, Sihao and Romero, Angel and Foehn, Philipp and Kaufmann, Elia and Scaramuzza, Davide},
  title   = {A Comparative Study of Nonlinear {MPC} and Differential-Flatness-Based Control for Quadrotor Agile Flight},
  journal = {IEEE Transactions on Robotics},
  year    = {2022},
  volume  = {38},
  number  = {6},
  pages   = {3357--3373},
  doi     = {10.1109/TRO.2022.3177279},
  note    = {OA: https://arxiv.org/abs/2109.01365}
}
@article{hosseinimoghaddam2026px4mpc,
  author  = {Hosseini Moghaddam, Seyed Tofigh and Arslan, Erdem},
  title   = {Real-Time Onboard Deployment of Model Predictive Control and Differential-Flatness-Based Control for Quadrotor Tracking on Resource-Constrained {PX4}-Compatible Flight Controllers},
  journal = {IEEE Access},
  year    = {2026},
  doi     = {10.1109/ACCESS.2026.3766754},
  note    = {early access; volume/pages not yet assigned}
}
@misc{meere2026windpreview,
  author        = {Meere, Bas and Wisse, Eline and Vousten, Laurens and Doodeman, Sander and Torta, Elena and Chanfreut, Paula and Antunes, Duarte},
  title         = {Onboard Wind-Preview Model Predictive Control Using Pitot-Static Sensing for Multirotor {UAVs}},
  year          = {2026},
  eprint        = {2609.31185},
  archivePrefix = {arXiv},
  doi           = {10.48550/arXiv.2609.31185}
}
@inproceedings{goldschmid2025anafi,
  author    = {Goldschmid, Pascal and Ahmad, Aamir},
  title     = {A Multi-Simulation Approach with Model Predictive Control for {Anafi} Drones},
  booktitle = {2025 European Conference on Mobile Robots (ECMR)},
  year      = {2025},
  pages     = {1--8},
  doi       = {10.1109/ECMR65884.2025.11163100},
  note      = {OA: https://arxiv.org/abs/2502.10218}
}
@inproceedings{jafari2025ssampc,
  author    = {Jafari Ozoumchelooei, Hassan and Hosseinzadeh, Mehdi},
  title     = {Robust Steady-State-Aware Model Predictive Control for Systems with Limited Computational Resources and External Disturbances},
  booktitle = {2025 American Control Conference (ACC)},
  year      = {2025},
  pages     = {3379--3384},
  doi       = {10.23919/ACC63710.2025.11107611},
  note      = {OA: https://arxiv.org/abs/2502.12348}
}
@article{jiang2022nnmpc,
  author  = {Jiang, Bailun and Li, Boyang and Zhou, Weifeng and Lo, Li-Yu and Chen, Chih-Keng and Wen, Chih-Yung},
  title   = {Neural Network Based Model Predictive Control for a Quadrotor {UAV}},
  journal = {Aerospace},
  year    = {2022},
  volume  = {9},
  number  = {8},
  pages   = {460},
  doi     = {10.3390/aerospace9080460}
}
@inproceedings{sankaranarayanan2023paced5g,
  author    = {Sankaranarayanan, Viswa Narayanan and Damigos, Gerasimos and Seisa, Achilleas Santi and Satpute, Sumeet Gajanan and Lindgren, Tore and Nikolakopoulos, George},
  title     = {{PACED-5G}: Predictive Autonomous Control using Edge for Drones over {5G}},
  booktitle = {2023 International Conference on Unmanned Aircraft Systems (ICUAS)},
  year      = {2023},
  pages     = {1155--1161},
  doi       = {10.1109/ICUAS57906.2023.10156241}
}
@inproceedings{baca2018mpctracker,
  author    = {B{\'a}{\v{c}}a, Tom{\'a}{\v{s}} and He{\v{r}}t, Daniel and Loianno, Giuseppe and Saska, Martin and Kumar, Vijay},
  title     = {Model Predictive Trajectory Tracking and Collision Avoidance for Reliable Outdoor Deployment of Unmanned Aerial Vehicles},
  booktitle = {2018 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  year      = {2018},
  pages     = {6753--6760},
  doi       = {10.1109/IROS.2018.8594266}
}
@inproceedings{castillolopez2017evasive,
  author    = {Castillo-Lopez, Manuel and Olivares-Mendez, Miguel A. and Voos, Holger},
  title     = {Evasive Maneuvering for {UAVs}: An {MPC} Approach},
  booktitle = {ROBOT 2017: Third Iberian Robotics Conference},
  series    = {Advances in Intelligent Systems and Computing},
  volume    = {693},
  publisher = {Springer},
  year      = {2018},
  pages     = {829--840},
  doi       = {10.1007/978-3-319-70833-1_67},
  note      = {AISC volume number from memory}
}
@inproceedings{dentler2016mpc,
  author    = {Dentler, Jan and Kannan, Somasundar and Olivares-Mendez, Miguel A. and Voos, Holger},
  title     = {A Real-Time Model Predictive Position Control with Collision Avoidance for Commercial Low-Cost Quadrotors},
  booktitle = {2016 IEEE Conference on Control Applications (CCA)},
  year      = {2016},
  pages     = {519--525},
  doi       = {10.1109/CCA.2016.7587882}
}
@inproceedings{pinto2020bebop,
  author    = {Pinto, Anthony Oliveira and Marciano, Harrison Neves and Bacheti, Vin{\'i}cius Pacheco and Moreira, Mauro S{\'e}rgio Mafra and Brand{\~a}o, Alexandre Santos and Sarcinelli-Filho, M{\'a}rio},
  title     = {High-Level Modeling and Control of the {Bebop 2} Micro Aerial Vehicle},
  booktitle = {2020 International Conference on Unmanned Aircraft Systems (ICUAS)},
  year      = {2020},
  pages     = {939--947},
  doi       = {10.1109/ICUAS48674.2020.9213941}
}
@article{ayyad2022relay,
  author  = {Ayyad, Abdulla and Chehadeh, Mohamad and Silva, Pedro Henrique and Wahbah, Mohamad and Hay, Oussama Abdul and Boiko, Igor and Zweiri, Yahya},
  title   = {Multirotors From Takeoff to Real-Time Full Identification Using the Modified Relay Feedback Test and Deep Neural Networks},
  journal = {IEEE Transactions on Control Systems Technology},
  year    = {2022},
  volume  = {30},
  number  = {4},
  pages   = {1561--1577},
  doi     = {10.1109/TCST.2021.3114265}
}
@article{tartaglione2024erg,
  author  = {Tartaglione, Gaetano and Nicotra, Marco M. and Naldi, Roberto and Garone, Emanuele},
  title   = {A Constrained Control Framework for Unmanned Aerial Vehicles Based on Explicit Reference Governor},
  journal = {Automatica},
  year    = {2024},
  volume  = {166},
  pages   = {111696},
  doi     = {10.1016/j.automatica.2024.111696}
}
@article{convens2021erg,
  author  = {Convens, Bryan and Merckaert, Kelly and Vanderborght, Bram and Nicotra, Marco M.},
  title   = {Invariant Set Distributed Explicit Reference Governors for Provably Safe On-Board Control of Nano-Quadrotor Swarms},
  journal = {Frontiers in Robotics and AI},
  year    = {2021},
  volume  = {8},
  pages   = {663809},
  doi     = {10.3389/frobt.2021.663809}
}
@inproceedings{falanga2018pampc,
  author    = {Falanga, Davide and Foehn, Philipp and Lu, Peng and Scaramuzza, Davide},
  title     = {{PAMPC}: Perception-Aware Model Predictive Control for Quadrotors},
  booktitle = {2018 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  year      = {2018},
  pages     = {1--8},
  doi       = {10.1109/IROS.2018.8593739},
  note      = {OA: https://arxiv.org/abs/1804.04811}
}
@article{torrente2021gpmpc,
  author  = {Torrente, Guillem and Kaufmann, Elia and F{\"o}hn, Philipp and Scaramuzza, Davide},
  title   = {Data-Driven {MPC} for Quadrotors},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2021},
  volume  = {6},
  number  = {2},
  pages   = {3769--3776},
  doi     = {10.1109/LRA.2021.3061307},
  note    = {OA: https://arxiv.org/abs/2102.05773}
}
@article{foehn2022agilicious,
  author  = {Foehn, Philipp and Kaufmann, Elia and Romero, Angel and Penicka, Robert and Sun, Sihao and Bauersfeld, Leonard and Laengle, Thomas and Cioffi, Giovanni and Song, Yunlong and Loquercio, Antonio and Scaramuzza, Davide},
  title   = {Agilicious: Open-Source and Open-Hardware Agile Quadrotor for Vision-Based Flight},
  journal = {Science Robotics},
  year    = {2022},
  volume  = {7},
  number  = {67},
  pages   = {eabl6259},
  doi     = {10.1126/scirobotics.abl6259}
}
@article{romero2022mpcc,
  author  = {Romero, Angel and Sun, Sihao and Foehn, Philipp and Scaramuzza, Davide},
  title   = {Model Predictive Contouring Control for Time-Optimal Quadrotor Flight},
  journal = {IEEE Transactions on Robotics},
  year    = {2022},
  volume  = {38},
  number  = {6},
  pages   = {3340--3356},
  doi     = {10.1109/TRO.2022.3173711},
  note    = {OA: https://arxiv.org/abs/2108.13205}
}
@article{hanover2024racing,
  author  = {Hanover, Drew and Loquercio, Antonio and Bauersfeld, Leonard and Romero, Angel and Penicka, Robert and Song, Yunlong and Cioffi, Giovanni and Kaufmann, Elia and Scaramuzza, Davide},
  title   = {Autonomous Drone Racing: A Survey},
  journal = {IEEE Transactions on Robotics},
  year    = {2024},
  volume  = {40},
  pages   = {3044--3067},
  doi     = {10.1109/TRO.2024.3400838}
}
```

## Queries executed

- Crossref (bibliographic): every must-verify title, plus Dentler, Castillo-López, Saccani, Persson, Lunni, Feng, Tallamraju, Mehndiratta, Nägeli, Bouffard, Ayyad, Báča, Mendez, Hentzen, Santana, Byun (Byun has no Crossref record).
- OpenAlex search: "model predictive control PX4 velocity setpoint"; "nonlinear model predictive control PX4 offboard"; "model predictive control ArduPilot quadrotor"; "MPC Pixhawk velocity commands quadrotor"; "model predictive control commercial drone velocity commands closed-loop model"; "MPC Parrot Bebop velocity"; "MPC DJI SDK velocity commands"; "reference governor quadrotor"; "explicit reference governor UAV constrained control"; "closed-loop identification quadrotor autopilot model predictive control"; "MPC velocity commands low-level autopilot quadrotor identified first-order model"; "nonlinear MPC MAVROS PX4 Gazebo SITL quadrotor"; "model predictive control Crazyflie high-level setpoints"; "MPC offboard mode MAVROS velocity setpoints UAV"; "outer-loop model predictive control PX4 position controller"; "model predictive control velocity reference multirotor stock flight controller"; "high-level modeling control Bebop 2"; filter `title_and_abstract.search: PX4 "model predictive"` (40 hits, all screened) and `ArduPilot "model predictive"` (6 hits). The budget then ran out.
- arXiv API: `abs:PX4 AND abs:predictive`; `abs:"model predictive" AND abs:ArduPilot` (0); `abs:"reference governor" AND abs:quadrotor`; `abs:MPC AND abs:Bebop`; `abs:"model predictive" AND abs:Gazebo AND abs:PX4`.
- Semantic Scholar: four queries, all HTTP 429 (no results).
- Web search: "MPC PX4 offboard velocity setpoints identified closed-loop velocity dynamics"; "MPC velocity commands DJI Matrice first-order"; "NMPC velocity setpoints PX4 grey-box"; "MPC Bebop / AR.Drone / Tello velocity commands first-order"; "ArduPilot guided velocity MPC" (no academic hit).

## Notes for reviewer

- **Pham & Vu 2026** (published 2026-12-08) is very close to the grey-box half of the contribution: PX4 velocity loop, SITL identification, pre-registered campaigns. It is not MPC. Read it before freezing the related-work paragraph and reconcile the 0.67 s (lag plus dead time) with our τ ≈ 0.28 s.
- **Saccani & Fagiano** (ECC 2021, TCST 2023) is the strongest published MPC-at-the-setpoint-level precedent. It uses linear MPC with position set-points and a closed-loop LTI model. Our differentiators: NMPC, the velocity interface, saturation-aware grey-box model, PX4, embedded A53.
- Kamel 2017 and Sa 2017 contradict a literal reading of "NMPC replaces the autopilot's inner loops", since they keep the attitude loop. Reword as recommended in the verdict.
- Rows marked [mem] need a full-text check before citing a specific control level, in particular Kamel 2017a/b, Báča 2018, Erünsal 2022, Dentler 2016 (whether the AR.Drone "velocity" commands are really tilt-normalised) and Byun 2019.
- Paywalled with no OA copy seen: Saccani TCST 2023 (IEEE; the ECC version is on arXiv), Kamel ROS chapter, Báča IROS 2018, Pinto ICUAS 2020, Persson AIAA 2019, Hosseini Moghaddam Access 2026 (IEEE Access is OA).
- No ArduPilot plus MPC multicopter paper turned up; the only ArduPilot hit is fixed-wing path planning (Andrade 2019).
