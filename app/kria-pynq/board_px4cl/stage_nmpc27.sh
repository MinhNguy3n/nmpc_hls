#!/bin/bash
# NMPC 2027 (plan Task 7), ON THE PC, run by the user (asks for the board's password once):
#   bash app/kria-pynq/board_px4cl/stage_nmpc27.sh [user@host]      (default ubuntu@192.168.50.140)
# Copies to ~/x500_hil/nmpc27 on the KV260 everything the board build and the 19-case replay need; builds and starts
# nothing there (nmpc27_board.sh does, run by the user on the board):
#   acados-src/   acados v0.6.2 (87c18f1) with BLASFEO 0a3df86 and HPIPM 802bbac, as `git archive` of the pinned PC tree
#                 (~/opt/acados, checked clean and at the pinned commits); the board compiles it for the A53
#   app/x500/cpp  the C++ node's sources (CMakeLists with X500_SQP_OPT) and params/px4cl_points
#   app/x500/nmpc27/c_generated  the three node solvers (px4cl_A_rti, px4cl_B_rti, px4cl_B_conv; .c/.h/.json only,
#                 generated on the PC, so the board needs no Python, casadi or t_renderer) and nmpc27_gen.hpp
#   cases/<case>/requests.txt   the 19 replay cases (11,543 requests; the node's own request sequences)
#   ref_pc/<case>.txt           the PC reference, SQP-B RTI W8m with the cost column, from the PC build of the same
#                               sources at default flags (~/nmpc_sim/x500_cpp/nmpc27_board_ref_build), per case:
#                               taskset -c 2 x500_sqp_replay IDENT/<case>/cpp/requests.txt REF/<case>.txt --variant B
#                               --weights W8m; its non-timing columns are text-identical to the evaluation build's own
#                               binary (~/nmpc_sim/x500_cpp/build_jazzy_sqp; output kept in nmpc27_board_ref_evalbin)
#   tools/        nmpc27_board.sh, nmpc27_replay_cmp.py, nmpc27_sched.py (the HIL scheduling helper, run with sudo),
#                 r3_replay.py (exploratory R3 replay, deviations log 2026-12-27)
#   app/x500/nmpc27/c_generated_speed  the same three solvers with px4cl_B_rti generated with HPIPM SPEED
#                 (export_speed.py; exploratory), for NMPC27_GEN=speed
#   cases_r3/seedN/{requests.txt,hil_ref.txt}, cases_r3/cases.json  the HIL block's R3 request sequences and their
#                 logged results (r3_replay.py make-cases; NMPC27_R3_CASES, default ~/nmpc_sim/x500_cpp/nmpc27_r3_cases)
#   app/kria-pynq/board_px4cl/hilk_runner.py and app/x500/{sitl/cpp_arena.py,sitl/px4_iface.py,link_stress.py,
#                 state_bridge.py}: the HIL runner (nmpc27_board.sh hil-runner) and what it runs after a C++ run
#   STAGE_INFO.txt, MANIFEST.sha256 (checked on the board after the copy)
# The other board folders (~/x500_hil/hilk, the overlays, ~/nmpc_fsmfix) are not touched.
# STAGE_LOCAL=DIR extracts into DIR on this machine instead of copying to the board (a dry run of the staging).
set -euo pipefail
K=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
X=$(cd "$K/../x500" && pwd)
HOST=${1:-ubuntu@192.168.50.140}
ACADOS=${ACADOS_SOURCE_DIR:-$HOME/opt/acados}
IDENT=${NMPC27_IDENT:-$HOME/nmpc_sim/x500_cpp/idall_jazzy_tickcount}
REF=${NMPC27_BOARD_REF:-$HOME/nmpc_sim/x500_cpp/nmpc27_board_ref}
BUILD=${NMPC27_PC_BUILD:-$HOME/nmpc_sim/x500_cpp/build_jazzy_sqp}
GEN=$X/nmpc27/c_generated
GENS=$X/nmpc27/c_generated_speed
R3C=${NMPC27_R3_CASES:-$HOME/nmpc_sim/x500_cpp/nmpc27_r3_cases}
SOLVERS="px4cl_A_rti px4cl_B_rti px4cl_B_conv"

# pinned sources only (env.sh); a dirty tree would not be what the PC built
[ "$(git -C "$ACADOS" rev-parse HEAD)" = 87c18f18fbcbf86527eb264de4898fb735f7929b ] || { echo "acados not at v0.6.2"; exit 1; }
[ "$(git -C "$ACADOS/external/blasfeo" rev-parse HEAD)" = 0a3df8683c6bf9d98168d616e0c5d05938c9d51c ] || { echo "blasfeo not pinned"; exit 1; }
[ "$(git -C "$ACADOS/external/hpipm" rev-parse HEAD)" = 802bbac257037ca890f42107b24de12ba3b21808 ] || { echo "hpipm not pinned"; exit 1; }
for r in "$ACADOS" "$ACADOS/external/blasfeo" "$ACADOS/external/hpipm"; do
  [ -z "$(git -C "$r" status --short --untracked-files=no)" ] || { echo "$r has local changes"; exit 1; }
done
[ -f "$GEN/nmpc27_gen.hpp" ] || { echo "missing $GEN/nmpc27_gen.hpp"; exit 1; }
for s in $SOLVERS; do [ -f "$GEN/$s/acados_solver_$s.c" ] || { echo "missing solver $s"; exit 1; }; done
for s in $SOLVERS; do [ -f "$GENS/$s/acados_solver_$s.c" ] || { echo "missing SPEED solver folder $GENS/$s (export_speed.py)"; exit 1; }; done
grep -q '"qp_hpipm_mode", "SPEED"' "$GENS/px4cl_B_rti/acados_solver_px4cl_B_rti.c" || { echo "$GENS: B rti is not SPEED"; exit 1; }
n=$(ls "$R3C"/seed*/requests.txt 2>/dev/null | wc -l); [ "$n" = 10 ] || { echo "$R3C: $n R3 cases, expected 10 (r3_replay.py make-cases)"; exit 1; }
n=$(ls "$IDENT"/*/cpp/requests.txt 2>/dev/null | wc -l); [ "$n" = 19 ] || { echo "$IDENT: $n cases, expected 19"; exit 1; }
n=$(ls "$REF"/*.txt 2>/dev/null | wc -l); [ "$n" = 19 ] || { echo "$REF: $n reference files, expected 19"; exit 1; }

T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
mkdir -p "$T/acados-src/external/blasfeo" "$T/acados-src/external/hpipm" "$T/app/x500/nmpc27/c_generated" \
  "$T/app/x500/params/px4cl_points" "$T/app/x500/sitl" "$T/app/kria-pynq/board_px4cl" "$T/cases" "$T/ref_pc" "$T/tools"
git -C "$ACADOS" archive HEAD | tar -C "$T/acados-src" -xf -
git -C "$ACADOS/external/blasfeo" archive HEAD | tar -C "$T/acados-src/external/blasfeo" -xf -
git -C "$ACADOS/external/hpipm" archive HEAD | tar -C "$T/acados-src/external/hpipm" -xf -
(cd "$X" && find cpp -type f \( -name '*.hpp' -o -name '*.cpp' -o -name '*.h' -o -name CMakeLists.txt -o -name package.xml \)) |
  while read -r f; do mkdir -p "$T/app/x500/$(dirname "$f")"; cp "$X/$f" "$T/app/x500/$f"; done
cp "$X"/params/px4cl_points/*.json "$T/app/x500/params/px4cl_points/"
cp "$GEN/nmpc27_gen.hpp" "$T/app/x500/nmpc27/c_generated/"
mkdir -p "$T/app/x500/nmpc27/c_generated_speed" "$T/cases_r3"
cp "$GENS/nmpc27_gen.hpp" "$T/app/x500/nmpc27/c_generated_speed/"
for s in $SOLVERS; do
  (cd "$GENS" && find "$s" -type f \( -name '*.c' -o -name '*.h' -o -name '*.json' \)) |
    while read -r f; do mkdir -p "$T/app/x500/nmpc27/c_generated_speed/$(dirname "$f")"; cp "$GENS/$f" "$T/app/x500/nmpc27/c_generated_speed/$f"; done
done
cp "$R3C/cases.json" "$T/cases_r3/"
for d in "$R3C"/seed*/; do c=$(basename "$d"); mkdir -p "$T/cases_r3/$c"; cp "$d/requests.txt" "$d/hil_ref.txt" "$T/cases_r3/$c/"; done
for s in $SOLVERS; do
  (cd "$GEN" && find "$s" -type f \( -name '*.c' -o -name '*.h' -o -name '*.json' \)) |
    while read -r f; do mkdir -p "$T/app/x500/nmpc27/c_generated/$(dirname "$f")"; cp "$GEN/$f" "$T/app/x500/nmpc27/c_generated/$f"; done
done
for d in "$IDENT"/*/; do c=$(basename "$d"); [ -f "$d/cpp/requests.txt" ] && mkdir -p "$T/cases/$c" && cp "$d/cpp/requests.txt" "$T/cases/$c/"; done
cp "$REF"/*.txt "$T/ref_pc/"
cp "$K/board_px4cl/nmpc27_board.sh" "$K/board_px4cl/nmpc27_replay_cmp.py" "$K/board_px4cl/nmpc27_sched.py" "$T/tools/"
cp "$X/nmpc27/r3_replay.py" "$T/tools/"
# HIL (Task 7): the runner (hilk_runner.py with the NMPC 2027 options) and what it runs after a C++ run on the board:
# cpp_arena.py (the Python node's layout) with its imports, and px4_iface.py for the optional decode check
cp "$K/board_px4cl/hilk_runner.py" "$T/app/kria-pynq/board_px4cl/"
for f in sitl/cpp_arena.py sitl/px4_iface.py link_stress.py state_bridge.py; do cp "$X/$f" "$T/app/x500/$f"; done
REPO=$(cd "$X/../.." && pwd)
{
  echo "staged $(date -Is) from $(hostname)"
  echo "repo $(git -C "$REPO" rev-parse HEAD) branch $(git -C "$REPO" rev-parse --abbrev-ref HEAD)"
  echo "uncommitted in app/x500/cpp, app/x500/nmpc27/c_generated*, app/kria-pynq/board_px4cl, r3_replay.py:"
  git -C "$REPO" status --short app/x500/cpp app/x500/nmpc27/c_generated app/x500/nmpc27/c_generated_speed app/kria-pynq/board_px4cl app/x500/nmpc27/r3_replay.py | sed 's/^/  /'
  echo "acados 87c18f18fbcb (v0.6.2), blasfeo 0a3df8683c6b, hpipm 802bbac25703"
  echo "PC reference binary: $(sha256sum "$HOME/nmpc_sim/x500_cpp/nmpc27_board_ref_build/x500_sqp_replay" | cut -c1-64) (acados libs as below)"
  echo "evaluation build: $(cd "$BUILD" && sha256sum x500_sqp_replay libacados.so libhpipm.so libblasfeo.so | tr '\n' ';')"
  echo "PC reference build source commit: $(cat "$BUILD/source_commit.txt" 2>/dev/null || echo n/a)"
  echo "cases: $(ls "$T/cases" | tr '\n' ' ')"
  echo "R3 cases (exploratory): $(ls "$T/cases_r3" | tr '\n' ' ') from $R3C"
} > "$T/STAGE_INFO.txt"
(cd "$T" && find . -type f ! -name MANIFEST.sha256 | sed 's|^\./||' | sort | xargs sha256sum) > "$T/MANIFEST.sha256"
echo "staging $(wc -l < "$T/MANIFEST.sha256") files ($(du -sh "$T" | cut -f1)) to $HOST:~/x500_hil/nmpc27"
if [ -n "${STAGE_LOCAL:-}" ]; then
  mkdir -p "$STAGE_LOCAL" && tar -C "$T" -cf - . | tar -C "$STAGE_LOCAL" -xf - && (cd "$STAGE_LOCAL" && sha256sum -c --quiet MANIFEST.sha256) &&
    echo "dry run: staged and verified in $STAGE_LOCAL"; exit 0
fi
tar -C "$T" -cf - . | ssh "$HOST" 'set -e; mkdir -p ~/x500_hil/nmpc27 && tar -C ~/x500_hil/nmpc27 -xf - &&
  cd ~/x500_hil/nmpc27 && sha256sum -c --quiet MANIFEST.sha256 && echo "staged and verified: $(wc -l < MANIFEST.sha256) files in ~/x500_hil/nmpc27"'
