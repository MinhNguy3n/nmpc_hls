#ifndef HLS_PX4CL_HPP
#define HLS_PX4CL_HPP

// PX4 closed-loop model for the PSO-NMPC evaluator (PX4CL_CONFIG; S5b of the X500 SITL study). SITL; mockup
// sniff-drone constants and PX4 tuning. The S5a model (app/x500/px4cl_model.py, validated on the held-out S2 B0
// logs: 4.69 / 4.54 cm median at the 1.25 s horizon end) in its solver form:
//   state  x = [p (3), v (3), a (3), p_sp (3)] (arena ENU), control u = the velocity setpoint, normalized +-100:
//          v_sp = 0.008 u (x, y: +-0.8 m/s), 0.003 u (z: +-0.3 m/s)  (the validated envelope, STOP S5a review)
//   PX4 v1.17 PositionControl, per axis:
//          v_tot = v_sp + Kp (p_sp - p);  a_cmd = Kv (v_tot - v) - Kd a
//          horizontal |a_cmd| saturated at 9.81 m/s^2 (the physical 45 deg tilt limit; never binding in the
//          validated range; the 10 deg envelope is a cost penalty on a_x, a_y in config.hpp)
//          a_xy' = (a_cmd - a) / tau_xy  (tau_xy = 0.530 s, identified)
//          z: tau_z was identified at its 0.02 s lower bound, so the vertical acceleration is algebraic here
//          (a_z state held at 0, v_z' = a_cmd_z, clamped to [-3, 4] m/s^2): one RK4 step per 50 ms stage would
//          be at the edge of stability with a 0.02 s lag (checked against the validated model in
//          app/x500/test_px4cl.py)
//          p' = v, v_xy' = a_xy, p_sp' = v_sp
// Gains (source: airframe 4099/4098, S1 tuning; PX4 defaults for z): Kp_xy 0.5, Kv_xy 1.2, Kd_xy 0.4, Kp_z 1.0,
// Kv_z 4.0, Kd_z 0. The velocity integrator is not modelled (validated without it).
// Same interface as __model in hls_sniffbot.hpp, so System::one_step_prediction (RK4) uses it unchanged.
// Every #pragma HLS sits on its own line (the engine's pipelined copy deletes pragma lines).

#include "hls_arith_aux_functions.hpp"
#ifdef __SYNTHESIS__
#include "hls_math.h"
#include "ap_fixed.h"
using namespace hls;
#else
#include "math.h"
#endif

template <
    typename _model_real
>void __model(
    volatile _model_real *state_dot, // [12]
    volatile _model_real *state,     // [12]
    volatile _model_real *control    // [3]
){

#pragma HLS interface mode=ap_fifo port=state_dot   depth=12
#pragma HLS interface mode=ap_fifo port=state       depth=12
#pragma HLS interface mode=ap_fifo port=control     depth=3

    const _model_real vxy_per_unit = 0.008;     // m/s per normalized unit (0.8 / 100)
    const _model_real vz_per_unit = 0.003;      // m/s per normalized unit (0.3 / 100)
    const _model_real kp_xy = 0.5;
    const _model_real kv_xy = 1.2;
    const _model_real kd_xy = 0.4;
    const _model_real kp_z = 1.0;
    const _model_real kv_z = 4.0;
    const _model_real inv_tau_xy = 1.8867925;   // 1 / 0.530 s
    const _model_real a_xy_max = 9.81;          // m/s^2, 45 deg tilt
    const _model_real a_xy_max_sq = 96.2361;    // 9.81^2
    const _model_real a_z_up = 4.0;
    const _model_real a_z_dn = -3.0;

#pragma HLS allocation operation instances=hmul limit=4
#pragma HLS allocation operation instances=hadd limit=2
#pragma HLS allocation operation instances=hsub limit=2

    _model_real px, py, pz, vx, vy, vz, ax, ay, sx, sy, sz;
    _model_real ux, uy, uz, ex, ey, ez, cx, cy, cz, n2, scale;

    px = state[0];
    py = state[1];
    pz = state[2];
    vx = state[3];
    vy = state[4];
    vz = state[5];
    ax = state[6];
    ay = state[7];
    sx = state[9];
    sy = state[10];
    sz = state[11];

    ux = vxy_per_unit * control[0];
    uy = vxy_per_unit * control[1];
    uz = vz_per_unit * control[2];

    ex = ux + kp_xy * (sx - px) - vx;
    ey = uy + kp_xy * (sy - py) - vy;
    ez = uz + kp_z * (sz - pz) - vz;
    cx = kv_xy * ex - kd_xy * ax;
    cy = kv_xy * ey - kd_xy * ay;
    cz = kv_z * ez;

    n2 = cx * cx + cy * cy;
    if (n2 > a_xy_max_sq) {
        scale = a_xy_max / sqrt((float)n2);
        cx = cx * scale;
        cy = cy * scale;
    }
    if (cz > a_z_up)
        cz = a_z_up;
    if (cz < a_z_dn)
        cz = a_z_dn;

    state_dot[0] = vx;
    state_dot[1] = vy;
    state_dot[2] = vz;
    state_dot[3] = ax;
    state_dot[4] = ay;
    state_dot[5] = cz;
    state_dot[6] = inv_tau_xy * (cx - ax);
    state_dot[7] = inv_tau_xy * (cy - ay);
    state_dot[8] = (_model_real)0.0;
    state_dot[9] = ux;
    state_dot[10] = uy;
    state_dot[11] = uz;
}

#endif
