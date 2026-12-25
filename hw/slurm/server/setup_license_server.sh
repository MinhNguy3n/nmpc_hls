#!/usr/bin/env bash
# FlexLM floating-license server (lmgrd + xilinxd) on this machine. Optional:
# only needed if the license is served from this server.
#   sudo bash setup_license_server.sh hostid [utils_dir]
#       Print the host ID to rehost the license to in AMD's licensing portal.
#   sudo bash setup_license_server.sh install <license.lic> [utils_dir] [--allow-from CIDR] [--force]
#       Install binaries, the license and a systemd service on ports 2100/2101.
# utils_dir: folder with lmgrd, lmutil and xilinxd (AMD "License Server Utilities"
# for Linux). Default: search /tools/Xilinx.
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo "Run with sudo." >&2; exit 1; }
MODE=${1:-}; shift || true
LIC=""; UTILS=/tools/Xilinx; ALLOW=""; FORCE=0
if [[ $MODE == install ]]; then LIC=${1:?license file}; shift; fi
while [[ $# -gt 0 ]]; do
  case $1 in --allow-from) ALLOW=$2; shift 2;; --force) FORCE=1; shift;; *) UTILS=$1; shift;; esac
done
NODE=$(hostname -s)
BIN=/opt/flexlm/bin

findbin() { find "$UTILS" -type f -name "$1" -perm -u+x 2>/dev/null | grep -m1 lnx64 || find "$UTILS" -type f -name "$1" 2>/dev/null | head -1; }
# FlexLM binaries look for the LSB loader.
[[ -e /lib64/ld-lsb-x86-64.so.3 ]] || ln -s /lib64/ld-linux-x86-64.so.2 /lib64/ld-lsb-x86-64.so.3

LMUTIL=$(command -v $BIN/lmutil 2>/dev/null || findbin lmutil)
[[ -n $LMUTIL ]] || { echo "lmutil not found under $UTILS" >&2; exit 1; }

case $MODE in
hostid)
  echo "Network interfaces:"; ip -br link | grep -v '^lo'
  echo; "$LMUTIL" lmhostid || true
  echo; echo "Rehost the floating license to this host ID (the wired NIC's MAC) and hostname $NODE."
  echo "If lmhostid prints nothing, the NIC may need the name eth0 (netplan set-name)."
  ;;
install)
  [[ -f $LIC ]] || { echo "license file not found: $LIC" >&2; exit 1; }
  for b in lmgrd lmutil xilinxd; do
    p=$(findbin $b); [[ -n $p ]] || { echo "$b not found under $UTILS" >&2; exit 1; }
    install -D -m 755 "$p" $BIN/$b
  done
  id flexlm >/dev/null 2>&1 || useradd --system --no-create-home --shell /usr/sbin/nologin flexlm
  mkdir -p /opt/flexlm/licenses /var/log/flexlm
  HOSTIDS=$($BIN/lmutil lmhostid 2>/dev/null | tr -d '"' | tr ' ' '\n' | grep -E '^[0-9a-fA-F]{12}$' || true)
  LICID=$(awk '$1=="SERVER"{print $3; exit}' "$LIC")
  echo "license hostid: $LICID   this machine: ${HOSTIDS:-none}"
  if ! grep -qix "$LICID" <<<"$HOSTIDS" && (( ! FORCE )); then
    echo "The license is not for this machine. Rehost it first (see: setup_license_server.sh hostid)," >&2
    echo "or pass --force if you know the ID is right." >&2; exit 1
  fi
  awk -v n="$NODE" -v b="$BIN" '
    $1=="SERVER" {print "SERVER", n, $3, 2100; next}
    $1=="VENDOR" {print "VENDOR xilinxd " b "/xilinxd PORT=2101"; next}
    {print}' "$LIC" > /opt/flexlm/licenses/Xilinx_float.lic
  grep -q '^USE_SERVER' /opt/flexlm/licenses/Xilinx_float.lic || sed -i '/^VENDOR/a USE_SERVER' /opt/flexlm/licenses/Xilinx_float.lic
  chown -R flexlm:flexlm /opt/flexlm/licenses /var/log/flexlm
  cat > /etc/systemd/system/lmgrd-xilinx.service <<UNIT
[Unit]
Description=FlexLM license server (AMD/Xilinx xilinxd)
After=network-online.target
Wants=network-online.target
[Service]
Type=simple
User=flexlm
Group=flexlm
ExecStart=$BIN/lmgrd -z -c /opt/flexlm/licenses/Xilinx_float.lic -l +/var/log/flexlm/lmgrd.log
ExecStop=$BIN/lmutil lmdown -q -force -c /opt/flexlm/licenses/Xilinx_float.lic
Restart=on-failure
RestartSec=15
[Install]
WantedBy=multi-user.target
UNIT
  systemctl daemon-reload; systemctl enable --now lmgrd-xilinx; sleep 5
  if [[ -n $ALLOW ]] && ufw status 2>/dev/null | grep -q 'Status: active'; then
    ufw allow from "$ALLOW" to any port 2100:2101 proto tcp
  fi
  $BIN/lmutil lmstat -a -c 2100@localhost | sed -n '1,40p'
  tail -5 /var/log/flexlm/lmgrd.log
  ;;
*) sed -n '2,10p' "$0"; exit 1;;
esac
