| Parameter | Stock (gz x500, SITL) | Ours | Reason |
|---|---|---|---|
| `CA_ROTOR0_PX` | 0.13 | 0.174 | rotor 1: position FRD |
| `CA_ROTOR0_PY` | 0.22 | 0.174 | rotor 1: position FRD |
| `CA_ROTOR0_KM` | 0.05 | 0.016 | rotor 1: kM, sign = CCW |
| `CA_ROTOR0_CT` | 6.5 | 8.54858 | rotor 1: thrust at full output (f_max) |
| `CA_ROTOR1_PX` | -0.13 | -0.174 | rotor 2: position FRD |
| `CA_ROTOR1_PY` | -0.2 | -0.174 | rotor 2: position FRD |
| `CA_ROTOR1_KM` | 0.05 | 0.016 | rotor 2: kM, sign = CCW |
| `CA_ROTOR1_CT` | 6.5 | 8.54858 | rotor 2: thrust at full output (f_max) |
| `CA_ROTOR2_PX` | 0.13 | 0.174 | rotor 3: position FRD |
| `CA_ROTOR2_PY` | -0.22 | -0.174 | rotor 3: position FRD |
| `CA_ROTOR2_KM` | -0.05 | -0.016 | rotor 3: kM, sign = CW |
| `CA_ROTOR2_CT` | 6.5 | 8.54858 | rotor 3: thrust at full output (f_max) |
| `CA_ROTOR3_PX` | -0.13 | -0.174 | rotor 4: position FRD |
| `CA_ROTOR3_PY` | 0.2 | 0.174 | rotor 4: position FRD |
| `CA_ROTOR3_KM` | -0.05 | -0.016 | rotor 4: kM, sign = CW |
| `CA_ROTOR3_CT` | 6.5 | 8.54858 | rotor 4: thrust at full output (f_max) |
| `SIM_GZ_EC_MIN1` | 150 | 1 | 1 rad/s, not 0: the gz bridge reports an ESC as armed only when its speed > 0, and PX4 disarms after 300 ms otherwise (fd_esc_arming_failure; 2 of 7 S1 runs with 0). Thrust = k (1 + 999 u)^2: +0.1 % at hover against PX4's model f_max u^2 |
| `SIM_GZ_EC_MIN2` | 150 | 1 | 1 rad/s, not 0: the gz bridge reports an ESC as armed only when its speed > 0, and PX4 disarms after 300 ms otherwise (fd_esc_arming_failure; 2 of 7 S1 runs with 0). Thrust = k (1 + 999 u)^2: +0.1 % at hover against PX4's model f_max u^2 |
| `SIM_GZ_EC_MIN3` | 150 | 1 | 1 rad/s, not 0: the gz bridge reports an ESC as armed only when its speed > 0, and PX4 disarms after 300 ms otherwise (fd_esc_arming_failure; 2 of 7 S1 runs with 0). Thrust = k (1 + 999 u)^2: +0.1 % at hover against PX4's model f_max u^2 |
| `SIM_GZ_EC_MIN4` | 150 | 1 | 1 rad/s, not 0: the gz bridge reports an ESC as armed only when its speed > 0, and PX4 disarms after 300 ms otherwise (fd_esc_arming_failure; 2 of 7 S1 runs with 0). Thrust = k (1 + 999 u)^2: +0.1 % at hover against PX4's model f_max u^2 |
| `THR_MDL_FAC` | 0 | 1 | thrust ~ output^2 (EC_MIN 1 rad/s: within 0.1 % at hover) |
| `MPC_THR_HOVER` | 0.6 | 0.6025 | m g / (4 f_max) |
| `MC_ROLLRATE_K` | 1 | 1.20864 | rate/attitude gain for the inertia (initial: stock scaled by authority) |
| `MC_PITCHRATE_K` | 1 | 1.12469 | rate/attitude gain for the inertia (initial: stock scaled by authority) |
| `MC_YAWRATE_K` | 1 | 0.911391 | rate/attitude gain for the inertia (initial: stock scaled by authority) |
| `NAV_DLL_ACT` | 2 | 0 | SITL: no GCS in the loop (a value > 0 blocks arming). Lab: 3 (Land), to confirm |
| `NAV_RCL_ACT` | 2 | 3 | RC loss: Land, not Return. Lab: to confirm |
| `COM_LOW_BAT_ACT` | 3 | 2 | low battery: Land, not Return. Lab: to confirm |
| `COM_POS_LOW_ACT` | 3 | 5 | low position accuracy: Land, not Return. Lab: to confirm |
| `COM_QC_ACT` | 0 | 1 | quad-chute (VTOL only): Land, not Return. Lab: to confirm |
| `RTL_RETURN_ALT` | 30 | 3 | if Return is ever entered: stay below the 5 m net. Lab: to confirm |
| `RTL_DESCEND_ALT` | 10 | 2 | as RTL_RETURN_ALT. Lab: to confirm |
| `EKF2_EV_CTRL` | 0 | 11 | S2 arena (sitl_choice): horizontal + vertical position + yaw (no EV velocity: mocap gives pose) |
| `EKF2_HGT_REF` | 1 | 3 | S2 arena (sitl_choice): height reference = vision |
| `EKF2_GPS_CTRL` | 7 | 0 | S2 arena (sitl_choice): GPS off (indoor arena) |
| `EKF2_MAG_TYPE` | 0 | 5 | S2 arena (sitl_choice): magnetometer not fused (yaw from mocap) |
| `SYS_HAS_GPS` | 1 | 0 | S2 arena (sitl_choice): no GPS arming checks |
| `SYS_HAS_MAG` | 1 | 0 | S2 arena (sitl_choice): no magnetometer arming checks |
| `EKF2_EV_DELAY` | 0 | 10 | S2 arena (placeholder): PLACEHOLDER_ T_mocap 5 + Wi-Fi base 3 + mean jitter 2 ms (car chain realistic_guess); timestamp_sample = arrival at the companion |
| `EKF2_EVP_NOISE` | 0.1 | 0.01 | S2 arena (sitl_choice): lower bound on the reported position noise (PX4 minimum) |
| `EKF2_EVA_NOISE` | 0.1 | 0.05 | S2 arena (sitl_choice): lower bound on the reported angle noise (PX4 minimum) |
| `UXRCE_DDS_SYNCT` | 1 | 0 | S2 arena (sitl_choice): no agent-clock offset: DDS timestamps are PX4 lockstep time = Gazebo sim time (checked in the S2 clock check) |
