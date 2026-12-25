#!/bin/bash
#SBATCH --job-name=vivado
#SBATCH --partition=fpga
#SBATCH --cpus-per-task=4
#SBATCH --mem=12G
#SBATCH --time=24:00:00
#SBATCH --licenses=vivado:1
#SBATCH --output=slurm-%x-%j.out
# Run a Vivado Tcl script in batch mode, from the folder you submit in.
#   sbatch [sbatch options] /opt/fpga-slurm/vivado_job.sbatch [script.tcl] [tcl args...]
# Vivado 2026.1 needs a license even to start, so every job holds one Slurm seat
# (counter "vivado" in slurm.conf) and waits when all seats are in use.
# Another Vivado release: export XVER=2025.2 before sbatch (needs --export=ALL, the default).
set -euo pipefail

# Make the kernel kill this job, not the LLM services, if the machine runs out of RAM.
{ echo 1000 > /proc/self/oom_score_adj; } 2>/dev/null || true

set -a; source /etc/vivado-slurm.env; set +a
[[ -n ${XVER:-} ]] && VIVADO_SETTINGS=/tools/Xilinx/$XVER/Vivado/settings64.sh
set +u; source "$VIVADO_SETTINGS" >/dev/null; set -u
export XILINXD_LICENSE_FILE

export TMPDIR=${FPGA_SCRATCH:-/tmp}/$USER/$SLURM_JOB_ID
mkdir -p "$TMPDIR"; trap 'rm -rf "$TMPDIR"' EXIT

cd "$SLURM_SUBMIT_DIR"
TCL=${1:-build.tcl}; [[ $# -gt 0 ]] && shift
[[ -f $TCL ]] || { echo "Tcl script not found: $SLURM_SUBMIT_DIR/$TCL" >&2; exit 1; }
TCL=$(readlink -f "$TCL")

# When the job holds a Slurm seat, the license server must answer before Vivado starts.
if [[ -n ${SLURM_JOB_LICENSES:-} ]]; then
  ok=0
  IFS=':' read -ra srv <<<"$XILINXD_LICENSE_FILE"
  for s in "${srv[@]}"; do
    [[ $s == *@* ]] || continue
    timeout 5 bash -c "</dev/tcp/${s#*@}/${s%@*}" 2>/dev/null && { ok=1; break; }
  done
  (( ok )) || { echo "License server $XILINXD_LICENSE_FILE does not answer" >&2; exit 2; }
fi

THREADS=$(( ${SLURM_CPUS_PER_TASK:-8} > 32 ? 32 : ${SLURM_CPUS_PER_TASK:-8} ))
cat > "$TMPDIR/job_wrapper.tcl" <<TCL
set_param general.maxThreads $THREADS
source -notrace {$TCL}
TCL

echo "job=$SLURM_JOB_ID host=$(hostname -s) cpus=${SLURM_CPUS_PER_TASK:-?} mem=${SLURM_MEM_PER_NODE:-?}MB threads=$THREADS"
echo "script=$TCL args=$* license=$XILINXD_LICENSE_FILE seats=${SLURM_JOB_LICENSES:-none}"
vivado -version | head -1

args=(-mode batch -nojournal -log "vivado_${SLURM_JOB_ID}.log" -tempDir "$TMPDIR" -source "$TMPDIR/job_wrapper.tcl")
[[ $# -gt 0 ]] && args+=(-tclargs "$@")
vivado "${args[@]}"
