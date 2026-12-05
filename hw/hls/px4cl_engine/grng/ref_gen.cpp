// G1 reference (X500 HIL, 2026-12-05): rand_wrapper's arithmetic from the ORIGINAL header
// (hw/hls/source/include/hls_pseudorand.hpp, read-only): pseudoRand_gen<_rand_real> with the rand_wrapper output type
// ap_fixed<32,17,AP_RND_INF,AP_SAT_SYM> (main_hls_pseudorand.cpp). Prints N raw 32-bit words (one per line, hex).
//   g++ -std=c++11 -O2 -D__VITIS__ -I<source/include> -I<Vitis/include> ref_gen.cpp -o ref_gen && ./ref_gen N
#include <cstdio>
#include <cstdlib>
#include "hls_pseudorand.hpp"
typedef ap_fixed<32, 17, AP_RND_INF, AP_SAT_SYM> _rand_real;
static pseudoRand_gen<_rand_real> gen;
int main(int argc, char **argv) {
    long n = argc > 1 ? atol(argv[1]) : 1000;
    for (long i = 0; i < n; i++) {
        _rand_real v;
        gen.rand_num(v);
        printf("%08x\n", (unsigned)v.range(31, 0).to_uint());
    }
    return 0;
}
