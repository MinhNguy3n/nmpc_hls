#!/usr/bin/env bash
# Configure this machine as a single-node Slurm station for Vivado batch jobs.
# Run ON THE SERVER from the kit folder:
#   sudo bash setup_slurm.sh [--job-mem-gb 80] [--spec-cores 4] [--seats 5] \
#                            [--license 2100@localhost] [--xver 2026.1]
# Safe to re-run: it rewrites the Slurm config (old copies kept as *.bak-<date>)
# and restarts the daemons.
set -euo pipefail

JOB_MEM_GB=80          # RAM Slurm may hand out to jobs in total
SPEC_CORES=4           # physical cores kept away from jobs (OS + LLM serving)
SEATS=5                # Slurm license counter "vivado" (floating seats)
LICENSE=2100@localhost # XILINXD_LICENSE_FILE given to every job
XVER=2026.1
XROOT=/tools/Xilinx
PARTITION=fpga
SCRATCH=/scratch

while [[ $# -gt 0 ]]; do
  case $1 in
    --job-mem-gb) JOB_MEM_GB=$2; shift 2;;
    --spec-cores) SPEC_CORES=$2; shift 2;;
    --seats)      SEATS=$2; shift 2;;
    --license)    LICENSE=$2; shift 2;;
    --xver)       XVER=$2; shift 2;;
    -h|--help)    sed -n '2,8p' "$0"; exit 0;;
    *) echo "unknown option $1" >&2; exit 1;;
  esac
done

[[ $EUID -eq 0 ]] || { echo "Run with sudo." >&2; exit 1; }
KIT=$(cd "$(dirname "$0")" && pwd)
NODE=$(hostname -s)
RUNUSER=${SUDO_USER:-root}
SETTINGS=$XROOT/$XVER/Vivado/settings64.sh
STAMP=$(date +%Y%m%d-%H%M%S)
say() { printf '\n== %s\n' "$*"; }

say "Checks"
[[ -f $SETTINGS ]] || { echo "Vivado settings not found: $SETTINGS" >&2; exit 1; }
getent hosts "$NODE" >/dev/null || { echo "Hostname $NODE does not resolve; add it to /etc/hosts" >&2; exit 1; }
echo "node=$NODE user=$RUNUSER vivado=$SETTINGS license=$LICENSE"

say "Packages (slurm-wlm, munge)"
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
apt-get install -y -qq slurm-wlm munge || dpkg --configure -a || true
for c in slurmctld slurmd sbatch munge; do command -v $c >/dev/null || { echo "missing $c after install" >&2; exit 1; }; done
slurmctld -V

say "Munge"
if [[ ! -s /etc/munge/munge.key ]]; then
  if command -v mungekey >/dev/null; then mungekey --create --keyfile=/etc/munge/munge.key
  else dd if=/dev/urandom bs=1 count=1024 of=/etc/munge/munge.key status=none; fi
  chown munge:munge /etc/munge/munge.key; chmod 400 /etc/munge/munge.key
fi
systemctl enable --now munge
munge -n | unmunge | grep -q 'STATUS: *Success' && echo "munge OK"

say "Node hardware"
HW=$(slurmd -C | head -1)
echo "$HW"
CPUS=$(sed -n 's/.*CPUs=\([0-9]*\).*/\1/p' <<<"$HW")
BOARDS=$(sed -n 's/.*Boards=\([0-9]*\).*/\1/p' <<<"$HW")
SOCK=$(sed -n 's/.*SocketsPerBoard=\([0-9]*\).*/\1/p' <<<"$HW")
CORES=$(sed -n 's/.*CoresPerSocket=\([0-9]*\).*/\1/p' <<<"$HW")
TPC=$(sed -n 's/.*ThreadsPerCore=\([0-9]*\).*/\1/p' <<<"$HW")
REALMEM=$(sed -n 's/.*RealMemory=\([0-9]*\).*/\1/p' <<<"$HW")
JOB_MEM_MB=$((JOB_MEM_GB * 1024))
MEMSPEC=$((REALMEM - JOB_MEM_MB))
(( MEMSPEC >= 4096 )) || { echo "--job-mem-gb $JOB_MEM_GB leaves under 4 GB for the OS (RealMemory=${REALMEM} MB)" >&2; exit 1; }
(( SPEC_CORES < CORES * SOCK )) || { echo "--spec-cores too large" >&2; exit 1; }
echo "jobs get $(( (CORES*SOCK - SPEC_CORES) * TPC )) CPUs and ${JOB_MEM_GB} GB; reserved ${SPEC_CORES} cores and $((MEMSPEC/1024)) GB"

say "Slurm config"
mkdir -p /etc/slurm /var/lib/slurm/slurmctld /var/lib/slurm/slurmd /var/log/slurm
chown -R slurm:slurm /var/lib/slurm /var/log/slurm
for f in slurm.conf cgroup.conf; do [[ -f /etc/slurm/$f ]] && cp -a /etc/slurm/$f /etc/slurm/$f.bak-$STAMP; done
cat > /etc/slurm/slurm.conf <<CONF
# Written by setup_slurm.sh on $STAMP
ClusterName=fpga-station
SlurmctldHost=$NODE
AuthType=auth/munge
MpiDefault=none
ProctrackType=proctrack/cgroup
TaskPlugin=task/cgroup,task/affinity
JobAcctGatherType=jobacct_gather/cgroup
ReturnToService=2
SlurmctldPidFile=/run/slurmctld.pid
SlurmdPidFile=/run/slurmd.pid
SlurmdSpoolDir=/var/lib/slurm/slurmd
StateSaveLocation=/var/lib/slurm/slurmctld
SlurmUser=slurm
SlurmctldLogFile=/var/log/slurm/slurmctld.log
SlurmdLogFile=/var/log/slurm/slurmd.log
SchedulerType=sched/backfill
SelectType=select/cons_tres
SelectTypeParameters=CR_Core_Memory
AccountingStorageType=accounting_storage/none
JobCompType=jobcomp/filetxt
JobCompLoc=/var/log/slurm/jobcomp.log
Licenses=vivado:$SEATS
NodeName=$NODE CPUs=$CPUS Boards=$BOARDS SocketsPerBoard=$SOCK CoresPerSocket=$CORES ThreadsPerCore=$TPC RealMemory=$REALMEM CoreSpecCount=$SPEC_CORES MemSpecLimit=$MEMSPEC State=UNKNOWN
PartitionName=$PARTITION Nodes=$NODE Default=YES MaxTime=2-00:00:00 DefMemPerCPU=2000 State=UP
CONF
cat > /etc/slurm/cgroup.conf <<CONF
CgroupPlugin=autodetect
ConstrainCores=yes
ConstrainRAMSpace=yes
ConstrainSwapSpace=yes
AllowedSwapSpace=0
CONF
chmod 644 /etc/slurm/slurm.conf /etc/slurm/cgroup.conf

say "Job environment, job script, scratch"
mkdir -p "$SCRATCH"; chmod 1777 "$SCRATCH"
cat > /etc/vivado-slurm.env <<CONF
# Read by /opt/fpga-slurm/vivado_job.sbatch
VIVADO_SETTINGS=$SETTINGS
XILINXD_LICENSE_FILE=$LICENSE
FPGA_SCRATCH=$SCRATCH
CONF
chmod 644 /etc/vivado-slurm.env
install -D -m 755 "$KIT/vivado_job.sbatch" /opt/fpga-slurm/vivado_job.sbatch
echo "installed /opt/fpga-slurm/vivado_job.sbatch"

say "Vivado runs as $RUNUSER"
vcheck() { sudo -u "$RUNUSER" bash -c "source '$SETTINGS' >/dev/null 2>&1; vivado -version" 2>&1; }
OUT=$(vcheck) || true
if grep -q 'libtinfo.so.5' <<<"$OUT"; then
  echo "libtinfo.so.5 missing; linking it to libtinfo.so.6 (AMD AR 76616)"
  ln -sf /usr/lib/x86_64-linux-gnu/libtinfo.so.6 /usr/lib/x86_64-linux-gnu/libtinfo.so.5
  ldconfig; OUT=$(vcheck) || true
fi
echo "$OUT" | head -3
grep -q '^vivado v' <<<"$OUT" || echo "WARNING: 'vivado -version' did not succeed; see output above"

say "Start daemons"
systemctl daemon-reload
systemctl enable slurmctld slurmd >/dev/null
systemctl restart slurmctld; sleep 2; systemctl restart slurmd
for _ in $(seq 1 15); do sinfo -h -o %T 2>/dev/null | grep -qE 'idle|mixed|alloc' && break; sleep 2; done
sinfo -h -n "$NODE" -o %T | grep -qiE "down|drain" && scontrol update nodename="$NODE" state=resume || true
sinfo
scontrol show lic vivado

say "Memory right now"
free -g | head -2
AVAIL=$(awk '/MemAvailable/{print int($2/1048576)}' /proc/meminfo)
if (( AVAIL < JOB_MEM_GB )); then
  echo "WARNING: only ${AVAIL} GB is available now, but Slurm may give jobs ${JOB_MEM_GB} GB."
  echo "Slurm cannot see memory used by the LLM services. Jobs run with a high OOM score so the"
  echo "kernel kills Vivado before the LLM service, but large builds may still be killed."
  echo "Lower the budget with: sudo bash setup_slurm.sh --job-mem-gb <N>"
fi
say "Done. Smoke test (as $RUNUSER): cd ~/fpga-kit/smoke_test && sbatch /opt/fpga-slurm/vivado_job.sbatch build.tcl"
