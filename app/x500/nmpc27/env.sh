# Source this file: `. app/x500/nmpc27/env.sh`
# acados pinned for the NMPC 2027 study (plan Task 2). Do not change without a deviation entry.
#   acados  v0.6.2  87c18f18fbcbf86527eb264de4898fb735f7929b
#   hpipm   802bbac257037ca890f42107b24de12ba3b21808 (0.1.4-31)
#   blasfeo 0a3df8683c6bf9d98168d616e0c5d05938c9d51c (0.1.2-1027), target X64_INTEL_HASWELL on the PC
#   t_renderer v0.2.1, casadi 3.8.1 (venv ~/opt/acados-venv, built on miniconda base python 3.12)
export ACADOS_SOURCE_DIR="$HOME/opt/acados"
export ACADOS_ROOT="$ACADOS_SOURCE_DIR"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ACADOS_PY="$HOME/opt/acados-venv/bin/python"
export MPLBACKEND="${MPLBACKEND:-Agg}"
_v="$(git -C "$ACADOS_SOURCE_DIR" rev-parse HEAD 2>/dev/null)"
[ "$_v" = "87c18f18fbcbf86527eb264de4898fb735f7929b" ] || echo "env.sh: WARNING: acados at '$_v', expected v0.6.2 (87c18f1)" >&2
unset _v
