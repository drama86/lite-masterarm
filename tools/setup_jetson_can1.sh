#!/usr/bin/env bash
# J401 CAN1 initialization, isolated acceptance, then normal 1 Mbit/s mode.
set -euo pipefail
if (( $# != 0 )); then
  echo "Usage: sudo bash $0" >&2
  exit 2
fi
if (( EUID != 0 )); then
  echo 'Run with sudo; GPIO services and CAN network configuration require root.' >&2
  exit 1
fi
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$(readlink -f /sys/class/net/can1/device/driver)" != */mcp251xfd ]]; then
  echo 'Expected J401 MCP2518FD on can1; nothing changed.' >&2
  exit 1
fi
if [[ "$(gpiofind PY.04)" != 'gpiochip0 126' ]] || \
   [[ "$(gpiofind CAN1_STBY_3V3)" != 'gpiochip2 4' ]]; then
  echo 'Unexpected J401 GPIO mapping; nothing changed.' >&2
  exit 1
fi
python3 - <<'PY'
import json, subprocess
state=json.loads(subprocess.check_output(['ip','-json','link','show','can1']))[0]
if 'UP' in state['flags']:
    raise SystemExit('can1 must be DOWN before applying this setup. Stop its drivers first.')
PY

backup_dir="/var/backups/masterarm-can1/$(date +%Y%m%d_%H%M%S)"
install -d -m 0700 "$backup_dir"
for path in /etc/systemd/system/masterarm-can1-irq.service \
            /etc/systemd/system/masterarm-can1-transceiver.service \
            /usr/local/libexec/masterarm/hold_can1_irq_input.py; do
  if [[ -e "$path" ]]; then cp -a -- "$path" "$backup_dir/"; fi
done
echo "Previous files backed up to: $backup_dir"
systemctl stop masterarm-can1-transceiver.service 2>/dev/null || true
systemctl stop masterarm-can1-irq.service 2>/dev/null || true
install -d -m 0755 /usr/local/libexec/masterarm
install -o root -g root -m 0644 "$repo_root/tools/hold_can1_irq_input.py" \
  /usr/local/libexec/masterarm/hold_can1_irq_input.py

cat > /etc/systemd/system/masterarm-can1-irq.service <<'UNIT'
[Unit]
Description=J401 CAN1 interrupt GPIO input initialization
BindsTo=sys-subsystem-net-devices-can1.device
After=sys-subsystem-net-devices-can1.device

[Service]
Type=notify
NotifyAccess=main
ExecStart=/usr/bin/python3 /usr/local/libexec/masterarm/hold_can1_irq_input.py --quiet
Restart=on-failure
RestartSec=1
TimeoutStartSec=10

[Install]
WantedBy=multi-user.target
UNIT
cat > /etc/systemd/system/masterarm-can1-transceiver.service <<'UNIT'
[Unit]
Description=J401 CAN1 transceiver enable
Requires=masterarm-can1-irq.service
After=masterarm-can1-irq.service
BindsTo=sys-subsystem-net-devices-can1.device
After=sys-subsystem-net-devices-can1.device

[Service]
Type=simple
ExecStart=/usr/bin/gpioset --mode=signal gpiochip2 4=0
Restart=on-failure
RestartSec=1

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl start masterarm-can1-irq.service
systemctl is-active --quiet masterarm-can1-irq.service

echo 'Checking 90 seconds idle plus 15 seconds controller loopback before normal bus mode.'
if ! bash "$repo_root/tools/check_can1_loopback.sh" 15 90; then
  echo 'Isolated acceptance failed. can1 remains DOWN; normal bus mode was not enabled.' >&2
  exit 1
fi

systemctl enable masterarm-can1-irq.service masterarm-can1-transceiver.service
systemctl start masterarm-can1-transceiver.service
sleep .2
systemctl is-active --quiet masterarm-can1-transceiver.service
ip link set can1 type can bitrate 1000000 loopback off listen-only off
ip link set can1 up
ip -statistics -details link show can1
echo 'CAN1 GPIO initialization is persistent; can1 is UP in normal 1 Mbit/s mode.'
echo 'No motor enable or movement command was sent. Continue with ID 1 read-only feedback.'
