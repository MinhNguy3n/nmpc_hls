// G3a (X500 HIL, 2026-12-05): testbench for C/RTL cosim of the PX4CL engine's particle IPs against their own C, with a
// fixed recorded PL random stream (app/x500/g3a_data.py -> g3a/data.txt). One top per build, chosen by G3A_IP:
//   1 initializeParticles_set (needs -DG3A_PORTS on the C side: the synthesized signature, port included)
//   2 updateParticlesWithDuConstrains (stream port present under HW_ARITH_CSIM)
//   3 detectGlobalMinimum
// Every call's inputs come from the data file only (no call depends on another call's outputs), so C and RTL see the
// same inputs on every call. After each call the raw bits of the outputs are dumped; the caller compares the csim and
// cosim dumps with cmp: bit-exact per IP is the pass.
//   tb_g3a DATA DUMP
#include <cstdio>
#include <cstdlib>
#include "hls_pso.hpp"

typedef _pso_hw_real top_t;
#define S _pso_n_S
#define PART (_pso_Nu * _pso_n_U)
#define NUI _pso_n_U
#define KMAX _pso_maxiter

static FILE *in;
static int rd(top_t *dst, int n) {               // raw 32-bit words, hex
    for (int i = 0; i < n; i++) {
        unsigned v;
        if (std::fscanf(in, "%x", &v) != 1) return 0;
        dst[i].range(31, 0) = v;
    }
    return 1;
}
static void dump(FILE *f, const char *tag, int r, int c, const top_t *a, int n) {
    for (int i = 0; i < n; i++) std::fprintf(f, "r%d c%d %s %d %08x\n", r, c, tag, i, (unsigned)a[i].range(31, 0).to_uint());
}

int main(int argc, char **argv) {
    if (argc < 3) { std::printf("usage: tb_g3a DATA DUMP\n"); return 2; }
    in = std::fopen(argv[1], "r");
    FILE *out = std::fopen(argv[2], "w");
    if (!in || !out) return 2;
    int nrec;
    if (std::fscanf(in, "%d", &nrec) != 1) return 2;
    static top_t u_curr[NUI], last_best[PART], x[S * PART], y[S * PART], v[S * PART], gmin[PART], find[S];
    static top_t du_max[NUI], du_min[NUI], u_max[NUI], u_min[NUI], uss[NUI], bestfit[KMAX];
    static top_t x_curr[_pso_Nx], xref[_pso_Nx * _pso_Nh], stream_vals[2 * S * PART];
    for (int k = 0; k < NUI; k++) {
        du_max[k] = _du_max[k]; du_min[k] = -_du_max[k]; u_max[k] = _u_max[k]; u_min[k] = _u_min[k]; uss[k] = _uss[k];
    }
    for (int r = 0; r < nrec; r++) {
        if (!rd(u_curr, NUI) || !rd(last_best, PART) || !rd(x, S * PART) || !rd(y, S * PART) || !rd(v, S * PART) ||
            !rd(gmin, PART) || !rd(find, S) || !rd(stream_vals, 2 * S * PART)) { std::printf("record %d: short read\n", r); return 1; }
#if G3A_IP == 1
        _rand_real_stream port;
        for (int i = 0; i < S * PART; i++) port.write(stream_vals[i]);
        static top_t lx[S * PART], ly[S * PART], lv[S * PART], f[S];
        initializeParticles_set(last_best, u_curr, x_curr, xref, lx, ly, lv, f, du_min, du_max, u_min, u_max, uss, port);
        dump(out, "x", r, 0, lx, S * PART); dump(out, "y", r, 0, ly, S * PART); dump(out, "v", r, 0, lv, S * PART);
        dump(out, "find", r, 0, f, S);
        std::fprintf(out, "r%d left %d\n", r, (int)port.size());
#elif G3A_IP == 2
        for (int c = 0; c < 2; c++) {
            const int iteration = c == 0 ? 0 : KMAX - 1;
            static top_t lx[S * PART], lv[S * PART];
            for (int i = 0; i < S * PART; i++) { lx[i] = x[i]; lv[i] = v[i]; }
            _rand_real_stream port;
            for (int i = 0; i < 2 * S * PART; i++) port.write(stream_vals[i]);
            updateParticlesWithDuConstrains(u_curr, lx, y, lv, gmin, du_max, du_min, u_max, u_min, iteration, port);
            dump(out, "x", r, c, lx, S * PART); dump(out, "v", r, c, lv, S * PART);
            std::fprintf(out, "r%d c%d left %d\n", r, c, (int)port.size());
        }
#elif G3A_IP == 3
        for (int c = 0; c < 2; c++) {
            const int k = c == 0 ? 0 : KMAX - 1;
            for (int i = 0; i < KMAX; i++) bestfit[i] = 0;
            static top_t g[PART];
            for (int i = 0; i < PART; i++) g[i] = 0;
            detectGlobalMinimum(find, bestfit, g, k, y);
            dump(out, "bestfit", r, c, bestfit, KMAX); dump(out, "gmin", r, c, g, PART);
        }
#endif
    }
    std::fclose(out);
    std::printf("tb_g3a: %d records done\n", nrec);
    return 0;
}
