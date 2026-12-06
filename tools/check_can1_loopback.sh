#!/usr/bin/env bash
# Hardware-controller loopback only, with the J401 CAN1 transceiver in standby.
set -euo pipefail
duration="${1:-90}"
idle="${2:-0}"
if [[ ! "$duration" =~ ^[0-9]+$ ]] || (( duration < 10 || duration > 300 )); then
  echo "Usage: sudo bash $0 [traffic_seconds: 10..300] [idle_seconds: 0..180]" >&2
  exit 2
fi
if [[ ! "$idle" =~ ^[0-9]+$ ]] || (( idle > 180 )) || (( $# > 2 )); then
  echo "Usage: sudo bash $0 [traffic_seconds: 10..300] [idle_seconds: 0..180]" >&2
  exit 2
fi
if (( EUID != 0 )); then
  echo 'Run this diagnostic with sudo; it configures can1 temporarily.' >&2
  exit 1
fi
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$(readlink -f /sys/class/net/can1/device/driver)" != */mcp251xfd ]]; then
  echo 'Expected can1 to use the mcp251xfd controller; nothing changed.' >&2
  exit 1
fi
if ! gpioinfo gpiochip2 | grep -Eq 'line +4: +"CAN1_STBY_3V3"'; then
  echo 'Expected J401 CAN1_STBY_3V3 on gpiochip2 line 4; nothing changed.' >&2
  exit 1
fi
python3 - <<'PY'
import json, subprocess
info=json.loads(subprocess.check_output(['ip','-details','-json','link','show','can1']))[0]
if 'UP' in info['flags']:
    raise SystemExit('can1 must be DOWN before this isolated diagnostic. Stop its users first.')
PY

umask 022
evidence="$repo_root/ros2_ws/log_ad10/can1_loopback_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$evidence"
start_time="@$(date +%s)"
gpio_pid=''
cleanup() {
  ip link set can1 down || true
  ip link set can1 type can bitrate 1000000 loopback off listen-only off || true
  if [[ -n "$gpio_pid" ]]; then
    kill -TERM "$gpio_pid" 2>/dev/null || true
    wait "$gpio_pid" 2>/dev/null || true
  fi
  journalctl -k -b --no-pager -o short-monotonic --since "$start_time" \
    > "$evidence/kernel.log" 2>&1 || true
  ip -statistics -details link show can1 > "$evidence/link_after_cleanup.txt" || true
  echo "Diagnostic stopped; can1 is DOWN and loopback is OFF. Evidence: $evidence"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ip -statistics -details link show can1 > "$evidence/link_before.txt"
# Keep the external differential bus disconnected from this controller test.
gpioset --mode=signal gpiochip2 4=1 > "$evidence/transceiver.log" 2>&1 &
gpio_pid=$!
sleep .2
if ! kill -0 "$gpio_pid" 2>/dev/null; then
  cat "$evidence/transceiver.log" >&2
  exit 1
fi
ip link set can1 type can bitrate 1000000 loopback on listen-only off
ip link set can1 up
ip -statistics -details link show can1 > "$evidence/link_during.txt"
echo "Testing CAN1 internal loopback: idle $idle seconds, traffic $duration seconds; external transceiver in standby."

python3 - "$evidence" "$duration" "$idle" "$start_time" <<'PY'
from collections import deque
import json
import math
from pathlib import Path
import select
import socket
import statistics
import struct
import subprocess
import sys
import time

folder=Path(sys.argv[1])
duration=int(sys.argv[2])
idle=int(sys.argv[3])
start_time=sys.argv[4]
info=json.loads(subprocess.check_output(['ip','-details','-json','link','show','can1']))[0]
mode=info['linkinfo']['info_data'].get('ctrlmode', [])
if 'LOOPBACK' not in mode:
    raise SystemExit('Controller LOOPBACK flag missing; no frame sent.')

def interrupts():
    entries={}
    for path in Path('/sys/kernel/irq').glob('*/actions'):
        try:
            if 'spi1.0' in path.read_text():
                entry={name:(path.parent/name).read_text().strip()
                       for name in ('actions','per_cpu_count','type')}
                spurious=Path('/proc/irq')/path.parent.name/'spurious'
                if spurious.exists():
                    entry['spurious']=spurious.read_text()
                entries[path.parent.name]=entry
        except (OSError,PermissionError):
            continue
    return entries

before_irq=interrupts()
(folder/'irq_before.json').write_text(json.dumps(before_irq,indent=2))
def gpio_snapshot(name):
    lines=[]
    for path in (Path('/sys/kernel/debug/gpio'),
                 *Path('/sys/kernel/debug/pinctrl').glob('*/pinmux-pins'),
                 *Path('/sys/kernel/debug/pinctrl').glob('*/pinconf-groups')):
        try:
            selected=[line for line in path.read_text().splitlines()
                      if any(key in line for key in ('PY.04','spi3_cs1_py4','spi1.0'))]
            lines.append(str(path)+'\n'+'\n'.join(selected))
        except OSError:
            pass
    (folder/name).write_text('\n'.join(lines))
gpio_snapshot('gpio_before.txt')
if idle:
    until=time.monotonic()+idle
    progress=time.monotonic()+15
    while time.monotonic()<until:
        time.sleep(.1)
        if time.monotonic()>=progress:
            print(json.dumps({'phase':'idle','seconds_remaining':round(max(0,until-time.monotonic()),1)}),flush=True)
            progress=time.monotonic()+15
    (folder/'irq_after_idle.json').write_text(json.dumps(interrupts(),indent=2))
    gpio_snapshot('gpio_after_idle.txt')
sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
# Exclude SocketCAN's software TX echo; only controller RX can satisfy the test.
sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_LOOPBACK,0)
sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,0)
sock.bind(('can1',))
sock.setblocking(False)
# Retain the project's harmless ID 1 / position-read byte even in loopback.
packet=struct.pack('=IB3x8s',1,1,b'\x08'.ljust(8,b'\x00'))
pending=deque()
latencies=[]
received_times=[]
sent=0
send_errors={}
unexpected=0
origin=time.monotonic()
next_send=origin
end=origin+duration
progress=origin+15
try:
    while time.monotonic()<end+1:
        now=time.monotonic()
        if now>=next_send and now<end:
            try:
                sock.send(packet)
                pending.append(now)
                sent+=1
            except OSError as exc:
                send_errors[str(exc.errno)]=send_errors.get(str(exc.errno),0)+1
            next_send=now+.02
        timeout=max(0,min(.02,next_send-now)) if now<end else .02
        ready,_,_=select.select([sock],[],[],timeout)
        if ready:
            while True:
                try:
                    data=sock.recv(16)
                except BlockingIOError:
                    break
                can_id,dlc,payload=struct.unpack('=IB3x8s',data)
                if can_id==1 and dlc==1 and payload[0]==0x08 and pending:
                    received=time.monotonic()
                    latencies.append((received-pending.popleft())*1000)
                    received_times.append(received)
                else:
                    unexpected+=1
        if now>=progress:
            print(json.dumps({'elapsed_s':round(now-origin,1),'sent':sent,
                              'controller_rx':len(latencies),
                              'max_rtt_ms':max(latencies) if latencies else None}),flush=True)
            progress=now+15
finally:
    sock.close()

def stats(values):
    if not values:
        return None
    ordered=sorted(values)
    return {'min':ordered[0],'median':statistics.median(ordered),
            'p99':ordered[math.ceil(.99*len(ordered))-1],'max':ordered[-1]}

gaps=[(b-a)*1000 for a,b in zip(received_times,received_times[1:])]
after_irq=interrupts()
kernel_query=subprocess.run(['journalctl','-k','-b','--no-pager','-o','short-monotonic','--since',start_time],capture_output=True,text=True)
kernel=kernel_query.stdout
irq_disabled=any(f'Disabling IRQ #{irq}' in kernel for irq in before_irq)
excessive_unhandled=False
for entry in after_irq.values():
    fields={line.split()[0]:line.split()[1] for line in entry.get('spurious','').splitlines() if len(line.split())>=2}
    count=int(fields.get('count','0'))
    unhandled=int(fields.get('unhandled','0'))
    excessive_unhandled |= count>1000 and unhandled/count>.9
result={'mode':'controller internal loopback; software TX echo disabled; external transceiver standby',
        'duration_s':duration,'idle_s':idle,'sent':sent,'controller_rx':len(latencies),
        'missing':len(pending),'unexpected_frames':unexpected,'send_errors':send_errors,
        'rtt_ms':stats(latencies),'receive_gap_ms':stats(gaps),
        'receive_gaps_over_100ms':sum(x>100 for x in gaps)}
result['transport_result']='PASS' if (sent>0 and not pending and not unexpected and not send_errors
                            and result['rtt_ms'] and result['rtt_ms']['p99']<20
                            and result['receive_gaps_over_100ms']==0) else 'FAIL'
result['irq_disabled']=irq_disabled
result['excessive_unhandled_irq']=excessive_unhandled
result['kernel_log_query_error']=kernel_query.stderr if kernel_query.returncode else None
result['result']='PASS' if result['transport_result']=='PASS' and not irq_disabled and not excessive_unhandled and kernel_query.returncode==0 else 'FAIL'
(folder/'summary.json').write_text(json.dumps(result,indent=2))
(folder/'irq_after.json').write_text(json.dumps(after_irq,indent=2))
(folder/'link_after_test.json').write_text(subprocess.check_output(['ip','-statistics','-details','-json','link','show','can1'],text=True))
print(json.dumps(result),flush=True)
raise SystemExit(0 if result['result']=='PASS' else 1)
PY
