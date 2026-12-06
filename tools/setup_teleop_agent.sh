#!/usr/bin/env bash
# One-time Jetson installation; all subsequent session operations are in the GUI.
set -euo pipefail
if (( EUID != 0 || $# != 0 )); then
  echo "Usage: sudo bash $0" >&2; exit 1
fi
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
run_user="$(stat -c %U "$repo_root")"
run_home="$(getent passwd "$run_user" | cut -d: -f6)"
if [[ ! "$run_user" =~ ^[a-z_][a-z0-9_-]*$ || "$run_user" == root || "$repo_root" == *[[:space:]%]* ]]; then
  echo 'Expected a user-owned checkout at a path without whitespace or percent signs.' >&2; exit 1
fi
for file in "$repo_root/ros2_ws/install_ad10/setup.bash" "$repo_root/ros2_ws/install_ad10/slavearm_pkg/lib/slavearm_pkg/teleop_agent.py" "$run_home/.config/masterarm/fastdds-ad10.xml"; do
  if [[ ! -f "$file" ]]; then echo "Missing $file; build/configure DDS first." >&2; exit 1; fi
done
systemctl is-active --quiet masterarm-can1-irq.service
systemctl is-active --quiet masterarm-can1-transceiver.service
/usr/bin/python3 - <<'PY'
from pathlib import Path
for item in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        args = item.read_bytes().split(b'\0')
        names = {Path(arg.decode(errors='replace')).name for arg in args if arg}
        if names & {'teleop_test.py', 'check_single_joint_teleop.py', 'can_manager', 'manipulator_driver'}:
            raise SystemExit('Stop all teleoperation tests/drivers before installing the manager.')
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        pass
PY
backup_dir="/var/backups/masterarm-agent/$(date +%Y%m%d_%H%M%S)"
install -d -m 0700 "$backup_dir"
for file in /etc/systemd/system/masterarm-teleop-agent.service /etc/systemd/system/masterarm-can1-link.service /etc/sudoers.d/masterarm-can1-link; do
  if [[ -e "$file" ]]; then cp -a "$file" "$backup_dir/"; fi
done
cat > /etc/systemd/system/masterarm-can1-link.service <<'UNIT'
[Unit]
Description=Masterarm CAN1 normal 1 Mbit/s link
Requires=masterarm-can1-irq.service masterarm-can1-transceiver.service
After=masterarm-can1-irq.service masterarm-can1-transceiver.service
BindsTo=sys-subsystem-net-devices-can1.device
After=sys-subsystem-net-devices-can1.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/sbin/ip link set can1 down
ExecStart=/usr/sbin/ip link set can1 type can bitrate 1000000 restart-ms 100 loopback off listen-only off
ExecStart=/usr/sbin/ip link set can1 up
ExecStop=/usr/sbin/ip link set can1 down

[Install]
WantedBy=multi-user.target
UNIT
cat > /etc/systemd/system/masterarm-teleop-agent.service <<UNIT
[Unit]
Description=Masterarm headless teleoperation manager
Wants=network-online.target masterarm-can1-link.service
After=network-online.target masterarm-can1-link.service

[Service]
Type=simple
User=$run_user
WorkingDirectory=$repo_root
ExecStart=/bin/bash $repo_root/tools/run_teleop_agent.sh
Restart=on-failure
RestartSec=2
TimeoutStopSec=8
KillMode=mixed

[Install]
WantedBy=multi-user.target
UNIT
# Only this fixed root-owned unit can be restarted without a password.
printf '%s ALL=(root) NOPASSWD: /usr/bin/systemctl restart masterarm-can1-link.service\n' "$run_user" > /etc/sudoers.d/masterarm-can1-link
chmod 0440 /etc/sudoers.d/masterarm-can1-link
chown root:root /etc/sudoers.d/masterarm-can1-link /etc/systemd/system/masterarm-can1-link.service /etc/systemd/system/masterarm-teleop-agent.service
chmod 0644 /etc/systemd/system/masterarm-can1-link.service /etc/systemd/system/masterarm-teleop-agent.service
visudo -cf /etc/sudoers.d/masterarm-can1-link
systemd-analyze verify /etc/systemd/system/masterarm-can1-link.service /etc/systemd/system/masterarm-teleop-agent.service
systemctl daemon-reload
systemctl enable masterarm-can1-link.service masterarm-teleop-agent.service
systemctl start masterarm-can1-link.service
systemctl restart masterarm-teleop-agent.service
systemctl is-active --quiet masterarm-teleop-agent.service
echo "Installed. Backup: $backup_dir. Use the laptop GUI; startup does not enable any motor."
