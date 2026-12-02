#!/usr/bin/env bash
# 보드가 부팅할 때마다 블루투스 ELM327(OBD 포트)에 붙어 /dev/rfcomm0을 열어 두게 한다
# (edgepilot-elm327.service). 보드에서 ELM327과 먼저 페어링해 두어야 한다(docs/board-setup.md의 ELM327).
# 블루투스 서비스는 켜져 있어야 한다(install_boot_tuning.sh가 켠다).
# 사용: scripts/install_elm327.sh <ELM327 주소> [root@<보드 IP>]   (또는 EDGEPILOT_BOARD=root@<보드 IP>)
#       scripts/install_elm327.sh --remove [root@<보드 IP>]
set -euo pipefail
cd "$(dirname "$0")/.."
usage() {
  echo "usage: $0 <elm327-address> [root@<board-ip>] | $0 --remove [root@<board-ip>]" >&2
  echo "       (or set EDGEPILOT_BOARD=root@<board-ip>)" >&2
  exit 2
}
[ $# -ge 1 ] || usage
ADDRESS="$1"
BOARD="${2:-${EDGEPILOT_BOARD:-}}"
[ -n "$BOARD" ] || usage
SSH=(ssh -o StrictHostKeyChecking=no "$BOARD")

if [ "$ADDRESS" = "--remove" ]; then
  "${SSH[@]}" "systemctl disable --now edgepilot-elm327.service 2>/dev/null || true
    rm -f /etc/systemd/system/edgepilot-elm327.service /etc/default/edgepilot-elm327
    systemctl daemon-reload"
  echo "ELM327 link removed on $BOARD"
  exit 0
fi
[[ "$ADDRESS" =~ ^([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}$ ]] || usage

"${SSH[@]}" "set -e
  systemctl is-enabled --quiet bluetooth.service ||
    { echo 'bluetooth.service is off: run scripts/install_boot_tuning.sh first' >&2; exit 1; }
  bluetoothctl info $ADDRESS | grep -q 'Paired: yes' ||
    { echo '$ADDRESS is not paired: pair it on the board first (docs/board-setup.md)' >&2; exit 1; }
  printf 'ELM327_ADDRESS=$ADDRESS\nELM327_CHANNEL=1\n' > /etc/default/edgepilot-elm327"
"${SSH[@]}" "cat > /etc/systemd/system/edgepilot-elm327.service && systemctl daemon-reload &&
  systemctl enable edgepilot-elm327.service && systemctl restart edgepilot-elm327.service" \
  < scripts/edgepilot-elm327.service
echo "ELM327 link installed on $BOARD (/dev/rfcomm0 while the ELM327 answers)"
