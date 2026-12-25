# Slurm station for Vivado builds

The Ubuntu server `admin` (192.168.1.172, user `dpt1`) runs Vivado batch builds as Slurm jobs.
This PC sends a project folder, starts the job and fetches the results.

| File | Where it runs | Purpose |
|---|---|---|
| `server/setup_slurm.sh` | server, sudo | Installs Slurm and munge, writes the config, installs the job script |
| `server/vivado_job.sbatch` | server | Job script, installed to `/opt/fpga-slurm/vivado_job.sbatch` |
| `server/setup_license_server.sh` | server, sudo | Optional FlexLM server, if the license is served from `admin` itself |
| `smoke_test/` | server | Blinky for the Kria K26, which needs no license; its `build.tcl` is a template |
| `fpga-submit` | this PC | Sends a project, submits, follows the log, fetches results |

## 1. Copy the kit to the server (from this PC)
```bash
cd ~/Documents/UTU-Doctorate/nmpc_hls/hw/slurm
ssh dpt1@192.168.1.172 'mkdir -p ~/fpga-kit'
scp -r server smoke_test dpt1@192.168.1.172:~/fpga-kit/
```

## 2. Install and configure Slurm (on the server)
```bash
sudo bash ~/fpga-kit/server/setup_slurm.sh
```
Defaults: jobs may use 80 GB of RAM in total and 12 of the 16 cores, Slurm counts 5 license seats,
and Vivado asks `2100@localhost` for licenses. Change them with `--job-mem-gb`, `--spec-cores`,
`--seats` and `--license PORT@HOST`. Re-running the script is safe.

Slurm cannot see the memory used by the LLM services. Every job raises its own OOM score,
so the kernel kills the Vivado job before an LLM process if RAM runs out.

## 3. Smoke test (on the server)
```bash
cd ~/fpga-kit/smoke_test && sbatch /opt/fpga-slurm/vivado_job.sbatch build.tcl
squeue; tail -F slurm-vivado-*.out          # ends with BUILD_OK and out/blinky.bit
```

## 4. License
License served by `admin` itself:
```bash
sudo bash ~/fpga-kit/server/setup_license_server.sh hostid          # ID to rehost the license to
sudo bash ~/fpga-kit/server/setup_license_server.sh install ~/Xilinx_float.lic [utils_dir]
```
License served by another machine: `sudo bash ~/fpga-kit/server/setup_slurm.sh --license 2100@<host>`.
Check from the server with `lmutil lmstat -a -c <PORT@HOST>` (lmutil ships with Vivado).

## 5. Daily use from this PC
```bash
export PATH=~/Documents/UTU-Doctorate/nmpc_hls/hw/slurm:$PATH   # once, or add to ~/.bashrc
cd <project folder with build.tcl>
fpga-submit submit                                   # 4 CPUs, 12 GB, 24 h
fpga-submit submit -c 12 --mem=60G -- build.tcl   # bigger job; every job waits for a free seat
fpga-submit status | log | fetch | cancel | ssh
```
The helper uses the SSH alias `fpga-server` (or `FPGA_HOST`). With a password login it asks once,
then reuses the connection for 10 minutes. It writes `.fpga-last-job` in the project folder.
