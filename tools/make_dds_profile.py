#!/usr/bin/env python3
"""Create a machine-local Fast DDS UDP profile; never configures an interface."""
import argparse
import ipaddress
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

MIN_INITIAL_PEERS = 100


def upgrade_profile(path):
    """Expand unicast discovery without changing addresses or transport policy.

    Fast DDS defaults to four candidate participant ports. A wider range
    allows the console and diagnostics to reconnect across process restarts.
    Keep the original file once, and replace atomically only when needed.
    """
    path = Path(path).expanduser()
    tree = ET.parse(path, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root, changed = tree.getroot(), False
    namespace = root.tag.split('}')[0]+'}' if root.tag.startswith('{') else ''
    for descriptor in root.iter(namespace+'transport_descriptor'):
        kind = descriptor.findtext(namespace+'type')
        if kind not in ('UDPv4', 'UDPv6'):
            continue
        limit = descriptor.find(namespace+'maxInitialPeersRange')
        if limit is None:
            limit = ET.SubElement(descriptor, namespace+'maxInitialPeersRange')
        elif int(limit.text or '0') >= MIN_INITIAL_PEERS:
            continue
        limit.text = str(MIN_INITIAL_PEERS)
        changed = True
    if not changed:
        return None
    backup = path.with_name(path.name+'.before-discovery-fix')
    if not backup.exists():
        shutil.copy2(path, backup)
    if namespace:
        ET.register_namespace('', namespace[1:-1])
    ET.indent(tree)
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=path.name+'.', delete=False) as output:
        pending = Path(output.name)
        try:
            tree.write(output, encoding='utf-8', xml_declaration=True)
            output.flush()
            shutil.copymode(path, pending)
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)
    return backup


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--local-ip')
    parser.add_argument('--peer-ip')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--upgrade-existing', type=Path,
                        help='Expand discovery in an existing profile, preserving addresses and a backup')
    args = parser.parse_args()
    if args.upgrade_existing:
        if args.local_ip or args.peer_ip or args.output:
            parser.error('--upgrade-existing cannot be combined with profile generation arguments')
        backup = upgrade_profile(args.upgrade_existing)
        if backup:
            print(f'已扩展 DDS 单播发现范围至 {MIN_INITIAL_PEERS}；原配置备份：{backup}')
        return
    if not all((args.local_ip, args.peer_ip, args.output)):
        parser.error('--local-ip, --peer-ip and --output are required to generate a profile')
    local, peer = str(ipaddress.IPv4Address(args.local_ip)), str(ipaddress.IPv4Address(args.peer_ip))
    root = ET.Element('dds', xmlns='http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles')
    profiles = ET.SubElement(root, 'profiles')
    transports = ET.SubElement(profiles, 'transport_descriptors')
    transport = ET.SubElement(transports, 'transport_descriptor')
    ET.SubElement(transport, 'transport_id').text = 'teleop_udp'
    ET.SubElement(transport, 'type').text = 'UDPv4'
    ET.SubElement(transport, 'maxInitialPeersRange').text = str(MIN_INITIAL_PEERS)
    whitelist = ET.SubElement(transport, 'interfaceWhiteList')
    for address in dict.fromkeys(('127.0.0.1', local)):
        ET.SubElement(whitelist, 'address').text = address
    participant = ET.SubElement(profiles, 'participant', profile_name='teleop', is_default_profile='true')
    rtps = ET.SubElement(participant, 'rtps')
    user = ET.SubElement(rtps, 'userTransports')
    ET.SubElement(user, 'transport_id').text = 'teleop_udp'
    ET.SubElement(rtps, 'useBuiltinTransports').text = 'false'
    builtin = ET.SubElement(rtps, 'builtin')
    peers = ET.SubElement(builtin, 'initialPeersList')
    for address in dict.fromkeys(('127.0.0.1', peer)):
        locator = ET.SubElement(peers, 'locator')
        udp = ET.SubElement(locator, 'udpv4')
        ET.SubElement(udp, 'address').text = address
    args.output.expanduser().parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root)
    ET.ElementTree(root).write(args.output.expanduser(), encoding='utf-8', xml_declaration=True)
    print(args.output.expanduser())


if __name__ == '__main__':
    main()
