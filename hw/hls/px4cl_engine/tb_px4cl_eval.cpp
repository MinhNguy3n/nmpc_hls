// Testbench of the PX4CL engine's evaluator (X500 HIL, H1, 2026-12-04), in the style of proto_arc/tb_eval.cpp,
// with inputs from recorded H0 SIL solves instead of random states:
//   tb_px4cl_eval RECORDS DUMPFILE NREC
// RECORDS (make_cosim_records.py): one line per record: x_curr[Nx], xref[Nx*Nh], then two calls of S particles'
// control sequences (S * Nu * n_U values each). Per record: local_y = 0; call 0 with every stored best at the
// largest ap_fixed<32,17> value (every particle updates, local_find[p] == J); call 1 keeps the stored bests and
// evaluates new controls (rotated, so some particles update and some retain). After each call the raw bits of
// local_find and local_y are dumped; the dumps of C and RTL runs are compared with cmp.
#include <cstdio>
#include <cstdlib>
#include "hls_pso.hpp"

typedef _pso_hw_real top_t;
#define TB_S _pso_n_S
#define TB_NX _pso_Nx
#define TB_NH _pso_Nh
#define TB_PART (_pso_Nu * _pso_n_U)

static int read_values(FILE *in, top_t *dst, int n) {
    for (int i = 0; i < n; i++) {
        double v;
        if (std::fscanf(in, "%lf", &v) != 1) return 0;
        dst[i] = v;
    }
    return 1;
}

int main(int argc, char **argv) {
    if (argc < 4) { std::printf("usage: tb_px4cl_eval RECORDS DUMPFILE NREC\n"); return 2; }
    FILE *in = std::fopen(argv[1], "r");
    FILE *dump = std::fopen(argv[2], "w");
    const int nrec = std::atoi(argv[3]);
    if (!in || !dump) { std::printf("cannot open %s or %s\n", argv[1], argv[2]); return 2; }

    static top_t local_x[TB_S * TB_PART], local_y[TB_S * TB_PART];
    static top_t x_curr[TB_NX], xref[TB_NX * TB_NH], local_find[TB_S];
    top_t big;
    big.range() = 0x7FFFFFFF;  // largest ap_fixed<32,17> value

    long updates = 0, evaluated = 0;
    for (int r = 0; r < nrec; r++) {
        if (!read_values(in, x_curr, TB_NX) || !read_values(in, xref, TB_NX * TB_NH)) {
            std::printf("record %d: short read\n", r);
            return 1;
        }
        for (int k = 0; k < TB_S * TB_PART; k++) local_y[k] = 0;
        for (int call = 0; call < 2; call++) {
            if (!read_values(in, local_x, TB_S * TB_PART)) { std::printf("record %d call %d: short read\n", r, call); return 1; }
            if (call == 0)
                for (int p = 0; p < TB_S; p++) local_find[p] = big;
            top_t before[TB_S];
            for (int p = 0; p < TB_S; p++) before[p] = local_find[p];

            evaluateFitnessAndDetectLocalBest(local_x, local_y, x_curr, xref, local_find);

            for (int p = 0; p < TB_S; p++) {
                evaluated++;
                if (local_find[p] != before[p]) updates++;
                std::fprintf(dump, "r%d c%d find %d %08x\n", r, call, p, (unsigned)local_find[p].range(31, 0).to_uint());
            }
            for (int k = 0; k < TB_S * TB_PART; k++)
                std::fprintf(dump, "r%d c%d y %d %08x\n", r, call, k, (unsigned)local_y[k].range(31, 0).to_uint());
        }
    }
    std::fclose(in);
    std::fclose(dump);
    std::printf("tb_px4cl_eval S=%d n_U=%d: %d records x 2 calls, %ld particle evaluations, %ld local-best updates\n",
                TB_S, _pso_n_U, nrec, evaluated, updates);
    return 0;
}
