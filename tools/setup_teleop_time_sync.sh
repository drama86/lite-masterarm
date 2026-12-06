#!/usr/bin/env bash
# Notebook is the wired time authority; Jetson can also run independently.
# Run with arm output stopped. Legacy server/client roles are intentionally rejected.
set -euo pipefail

usage() {
  echo "Usage: $0 pc|jetson [--print]" >&2
  echo 'pc: notebook 192.168.137.2 serves time; jetson: 192.168.137.1 follows it.' >&2
  echo 'Old server/client roles are no longer accepted; use explicit machine names.' >&2
}

role="${1:-}"
if [[ "$role" != pc && "$role" != jetson ]] || (( $# > 2 )); then
  usage
  exit 2
fi
if [[ -n "${2:-}" && "$2" != --print ]]; then
  usage
  exit 2
fi

render_config() {
  cat <<'CONFIG'
# Managed by master_arm/tools/setup_teleop_time_sync.sh
# Notebook -> Jetson. Never configure the notebook to follow Jetson.
driftfile /var/lib/chrony/chrony.drift
# Large steps are limited to the first three clock updates after daemon start.
makestep 0.1 3
rtcsync
logdir /var/log/chrony
# Internet sources use normal polling, not the fast wired-link polling below.
pool ntp.ubuntu.com iburst maxsources 4
CONFIG
  if [[ "$role" == pc ]]; then
    cat <<'CONFIG'

# With no Internet, serve the notebook's RTC-backed system time to Jetson.
# Bind wildcard sockets so hot-plugging the wired IP after boot also works.
# Access control below permits only the deployed Jetson to use this server.
local stratum 10
allow 192.168.137.1/32
CONFIG
  else
    cat <<'CONFIG'

# The deployed notebook is authoritative whenever reachable. Trust keeps it
# selectable even if public servers disagree; prefer prevents combining them.
# When it is unavailable, the Internet pool above is the fallback.
server 192.168.137.2 iburst minpoll 0 maxpoll 4 prefer trust
# With no sources, keep running from the RTC/system clock; do not serve time.
port 0
CONFIG
  fi
}

if [[ "${2:-}" == --print ]]; then
  render_config
  exit 0
fi
if (( EUID != 0 )); then
  echo 'Root is required. Close arm-control applications, then run with sudo.' >&2
  exit 1
fi
command -v apt-get >/dev/null
command -v systemctl >/dev/null
config_tmp=''
apt_work=''
cleanup() {
  if [[ -n "$config_tmp" ]]; then rm -f -- "$config_tmp"; fi
  if [[ -n "$apt_work" ]]; then rm -rf -- "$apt_work"; fi
}
trap cleanup EXIT
local_ip=192.168.137.2
if [[ "$role" == jetson ]]; then
  local_ip=192.168.137.1
fi
if [[ "$role" == pc ]] && ! ip -4 -o address show | awk '{print $4}' | cut -d/ -f1 | grep -Fx "$local_ip" >/dev/null; then
  echo "The PC role requires local address $local_ip; no configuration changed." >&2
  exit 1
fi
# Jetson may be installed standalone without its wired IP, but never on a PC.
if [[ "$role" == jetson && "$(dpkg --print-architecture)" != arm64 ]]; then
  echo 'The Jetson role requires ARM64; no configuration changed.' >&2
  exit 1
fi

backup_root=/var/backups/masterarm-time-sync
install -d -m 0700 "$backup_root"
backup_dir="$(mktemp -d "$backup_root/$(date +%Y%m%dT%H%M%S)-$role.XXXXXX")"
for path in /etc/chrony /etc/systemd/timesyncd.conf /etc/systemd/timesyncd.conf.d; do
  if [[ -e "$path" ]]; then
    cp -a -- "$path" "$backup_dir/"
  fi
done
for unit in chrony.service systemd-timesyncd.service; do
  {
    printf '%s\n' "$unit"
    systemctl is-active "$unit" || true
    systemctl is-enabled "$unit" 2>/dev/null || true
  } >> "$backup_dir/services-before.txt"
done
echo "Previous configuration backed up to: $backup_dir"

if ! command -v chronyd >/dev/null || ! command -v chronyc >/dev/null; then
  # Unrelated ROS/browser repositories must not block installation of chrony.
  # Use isolated, signed Ubuntu indexes; leave /etc/apt and normal lists intact.
  . /etc/os-release
  if [[ "${ID:-}" != ubuntu || -z "${VERSION_CODENAME:-}" ]]; then
    echo 'Automatic installation supports Ubuntu; install chrony manually on this OS.' >&2
    exit 1
  fi
  architecture="$(dpkg --print-architecture)"
  case "$architecture" in
    amd64)
      archive_url=https://archive.ubuntu.com/ubuntu
      security_url=https://security.ubuntu.com/ubuntu
      ;;
    arm64)
      archive_url=https://ports.ubuntu.com/ubuntu-ports
      security_url="$archive_url"
      ;;
    *) echo "Unsupported architecture: $architecture" >&2; exit 1 ;;
  esac
  keyring=/usr/share/keyrings/ubuntu-archive-keyring.gpg
  if [[ ! -r "$keyring" ]]; then
    echo "Missing Ubuntu archive keyring: $keyring" >&2
    exit 1
  fi
  apt_work="$(mktemp -d /var/tmp/masterarm-chrony-apt.XXXXXX)"
  chmod 0755 "$apt_work"
  install -d -m 0755 "$apt_work/lists"
  for suite in "$VERSION_CODENAME" "$VERSION_CODENAME-updates"; do
    printf 'deb [arch=%s signed-by=%s] %s %s main\n' \
      "$architecture" "$keyring" "$archive_url" "$suite"
  done > "$apt_work/ubuntu.list"
  printf 'deb [arch=%s signed-by=%s] %s %s-security main\n' \
    "$architecture" "$keyring" "$security_url" "$VERSION_CODENAME" \
    >> "$apt_work/ubuntu.list"
  apt_options=(
    -o "Dir::Etc::sourcelist=$apt_work/ubuntu.list"
    -o 'Dir::Etc::sourceparts=-'
    -o "Dir::State::lists=$apt_work/lists"
    -o "Dir::Cache::pkgcache=$apt_work/pkgcache.bin"
    -o "Dir::Cache::srcpkgcache=$apt_work/srcpkgcache.bin"
    -o 'Acquire::ForceIPv4=true'
    -o 'Acquire::Languages=none'
    -o 'Acquire::Retries=2'
    -o 'Acquire::http::Timeout=20'
    -o 'Acquire::https::Timeout=20'
    -o 'APT::Update::Error-Mode=any'
  )
  echo "Installing chrony from signed Ubuntu $VERSION_CODENAME repositories over IPv4."
  apt-get "${apt_options[@]}" update
  apt-get "${apt_options[@]}" install -y --no-install-recommends chrony
  rm -rf -- "$apt_work"
  apt_work=''
fi

install -d -m 0755 /etc/chrony
# Keep the parsed file within chronyd's packaged AppArmor read paths.
config_tmp="$(mktemp /etc/chrony/masterarm-XXXXXX.conf)"
render_config > "$config_tmp"
# Parse before replacing the installed configuration or restarting a daemon.
chronyd -p -f "$config_tmp" >/dev/null
install -m 0644 "$config_tmp" /etc/chrony/chrony.conf

if [[ "$(systemctl show -p LoadState --value systemd-timesyncd.service)" != not-found ]]; then
  systemctl disable --now systemd-timesyncd.service
fi
if [[ "$role" == pc ]] && command -v ufw >/dev/null; then
  if LC_ALL=C ufw status | grep -q '^Status: active'; then
    ufw allow from 192.168.137.1 to 192.168.137.2 port 123 proto udp \
      comment 'masterarm wired time sync'
  fi
fi
systemctl enable chrony.service
systemctl restart chrony.service
systemctl is-active --quiet chrony.service

if [[ "$role" == jetson ]]; then
  echo 'Waiting up to 30 seconds for a source and system correction below 2 ms...'
  if chronyc waitsync 30 0.002 0 1; then
    # Persist immediately; rtcsync also refreshes the kernel-selected RTC later.
    # Do not write a merely plausible, unsynchronised system clock into the RTC.
    if [[ -c /dev/rtc0 ]]; then
      hwclock --systohc --utc --rtc=/dev/rtc0
    fi
  else
    echo 'Configured, but no converged time source yet; standalone RTC time remains in use.' >&2
    echo 'Offline accuracy requires a working RTC backup battery. Teleoperation is not verified.' >&2
  fi
fi
chronyc -n sources -v
chronyc tracking
echo "Clock configuration applied: role=$role, local_ip=$local_ip"
echo 'Before teleoperation, verify Jetson selects 192.168.137.2 and recheck ROS timestamps.'
echo 'No notebook + Internet: public NTP. No sources: RTC holdover, with no UTC guarantee.'
