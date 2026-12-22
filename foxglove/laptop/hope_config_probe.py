#!/usr/bin/env python3
"""Read-only evidence of laptop receipt and consumer environments."""
import json
import os
from pathlib import Path
import shlex
import socket
import struct
import subprocess
import xml.etree.ElementTree as ET
from mocap_config_evidence import startup_parameters, endpoint_evidence

KINDS = {'hope_live_scene.py': 'scene', 'hope_xbox_preview.py': 'xbox', 'client_node': 'vrpn',
         'foxglove_bridge': 'display', 'optitrack_mct_relay': 'motive_relay',
         'avatar_pro_vrpn_relay': 'vrpn_relay', 'motion_capture_tracking_node': 'motive',
         'hope_base_pose_flat_relay': 'base', 'hope_ball_flight_packetizer': 'packetizer'}


def read_receipt(path):
    receipt = {}
    for line in path.read_text().splitlines():
        if '=' in line and not line.startswith('#'):
            key, value = line.split('=', 1)
            parsed = shlex.split(value)
            if len(parsed) > 1 or key in receipt:
                raise ValueError('Malformed or duplicate runtime receipt key: ' + key)
            receipt[key] = parsed[0] if parsed else ''
    return receipt


def owns_display_listener(proc, processes):
    # Only a verified display process owning the guest loopback listener
    # satisfies field readback. An unrelated listener cannot mark it active.
    try:
        inodes = {row[9] for line in (proc/'net/tcp').read_text().splitlines()[1:]
                  if len(row := line.split()) > 9 and row[1] == '0100007F:223F' and row[3] == '0A'}
        sockets = {f'socket:[{inode}]' for inode in inodes}
        for process in processes:
            if process.get('kind') == 'display' and process.get('matches') and inodes:
                for fd in (proc/str(process['pid'])/'fd').iterdir():
                    try:
                        if os.readlink(fd) in sockets:
                            return True
                    except FileNotFoundError:
                        continue
    except OSError:
        pass
    return False


def motive_answers(ip, port=1510):
    """Ask Motive who it is. NAT_DISCOVERY (14) is answered with NAT_SERVERINFO (1) and, unlike
    NAT_CONNECT, does not register a streaming client, so a running receiver is not disturbed."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.settimeout(0.15)
            s.connect((ip, port))
            for _ in range(2):
                try:
                    s.send(struct.pack('<HH', 14, 0))
                    reply = s.recv(2048)
                except OSError:
                    continue
                if len(reply) >= 4 and reply[:2] == b'\x01\x00':
                    return True
    except OSError:
        pass
    return False


def vrpn_answers(ip, port):
    try:
        with socket.create_connection((ip, port), timeout=0.3):
            return True
    except (OSError, OverflowError):
        return False


def mocap_servers(receipt, motive=motive_answers, vrpn=vrpn_answers):
    """Which mocap system is switched on, OptiTrack or ChingMu. Only asked while mocap is None, so play never
    sees this traffic. One address may have been saved for the other system, so a system without its own
    address is looked for there. None = not looked for."""
    saved = {name: receipt.get(f'HOPE_LIFECYCLE_{name.upper()}_IP') or '' for name in ('motive', 'vrpn')}
    ips = {'motive': saved['motive'] or saved['vrpn'], 'vrpn': saved['vrpn'] or saved['motive']}
    ask = receipt.get('HOPE_LIFECYCLE_MOCAP_SOURCE') == 'none'
    port = int(receipt.get('HOPE_LIFECYCLE_VRPN_PORT') or 3883)
    return {'motive': {'ip': ips['motive'], 'answers': motive(ips['motive']) if ask and ips['motive'] else None},
            'vrpn': {'ip': ips['vrpn'], 'answers': vrpn(ips['vrpn'], port) if ask and ips['vrpn'] else None}}


def probe(receipt, proc=Path('/proc'), run=subprocess.run):
    target = receipt.get('HOPE_LIFECYCLE_HDU_IP', '')
    allowed = {target, receipt.get('HOPE_LIFECYCLE_LAPTOP_IP', ''), '127.0.0.1'} - {''}
    processes, errors = [], []
    for p in proc.glob('[0-9]*'):
        try:
            if p.stat().st_uid != os.getuid():
                continue
            argv = (p/'cmdline').read_bytes().decode().split('\0')
            # Match the actual executable/script, not a distrobox/bash launcher
            # whose argv merely mentions the eventual ROS consumer.
            program = argv[0]
            if Path(program).name.startswith('python'):
                program = next((x for x in argv[1:] if x and not x.startswith('-')), '')
            kind = KINDS.get(Path(program).name)
            if not kind:
                continue
            actual = p/'root'/program.lstrip('/') if program.startswith('/') else p/'cwd'/program
            result = {'pid': int(p.name), 'kind': kind, 'matches': False, 'program': str(actual.resolve())}
            processes.append(result)
            env = dict(v.split('=', 1) for v in (p/'environ').read_bytes().decode().split('\0') if '=' in v)
            peers = set(env.get('ROS_STATIC_PEERS', '').split(';')) - {''}
            result['peers'] = sorted(peers)
            result['matches'] = bool(target) and target in peers and peers <= allowed
            # Exported receipt values make a restarted receiver distinguishable
            # from one still using a previous side, source, or pants profile.
            if kind in {'vrpn', 'vrpn_relay', 'motive', 'base'}:
                keys = ('HDU_IP', 'TABLE_SIDE', 'PANTS_PROFILE', 'MOCAP_SOURCE', 'VRPN_IP', 'VRPN_PORT', 'VRPN_UNITS', 'MOTIVE_IP')
                result['runtime_values'] = {k: env.get('HOPE_LIFECYCLE_' + k) for k in keys}
                result['matches'] = result['matches'] and all(
                    env.get('HOPE_LIFECYCLE_' + k) == receipt.get('HOPE_LIFECYCLE_' + k) for k in keys)
                # The launch files place the mocap world from this exported selection. A receiver or
                # receipt that predates it ran the hope world.
                result['runtime_values']['WORLD_FRAME'] = env.get('HOPE_LIFECYCLE_WORLD_FRAME', 'hope')
                result['matches'] = result['matches'] and (
                    result['runtime_values']['WORLD_FRAME'] == receipt.get('HOPE_LIFECYCLE_WORLD_FRAME', 'hope'))
            if kind in {'vrpn', 'vrpn_relay', 'motive', 'base'}:
                parameters, files = startup_parameters(argv, p)
                result['parameter_files'] = files
                result['endpoint'] = endpoint_evidence(kind, parameters, receipt)
                result['matches'] = result['matches'] and result['endpoint'].get('matches', True)
            profile = env.get('FASTDDS_DEFAULT_PROFILES_FILE') or env.get('FASTRTPS_DEFAULT_PROFILES_FILE')
            if profile:
                addresses = {a.text for peers_node in ET.parse(profile).iter()
                             if peers_node.tag.split('}')[-1] == 'initialPeersList'
                             for a in peers_node.iter() if a.tag.split('}')[-1] == 'address'}
                result['profile_peers'] = sorted(addresses)
                if addresses:
                    result['matches'] = result['matches'] and target in addresses and addresses <= allowed
        except (OSError, ValueError, UnicodeError, ET.ParseError) as exc:
            # Fail closed when an identified consumer disappears mid-observation.
            if 'result' in locals() and result.get('pid') == int(p.name):
                result.update(matches=False, error=str(exc))
            elif not isinstance(exc, (FileNotFoundError, ProcessLookupError)):
                errors.append(str(exc))
    if os.environ.get('HOPE_FIELD_DISPLAY') == '1':
        active = owns_display_listener(proc, processes)
    else:
        r = run(['systemctl', '--user', 'is-active', 'hope-host-bridge.service'], capture_output=True, text=True, timeout=2)
        active = r.stdout.strip() == 'active'
    return {'receipt': receipt, 'processes': processes, 'errors': errors,
            'mocap_servers': mocap_servers(receipt),
            'mocap_setup': {'source': 'laptop-runtime.env (current generated receiver receipt)',
                'world_frame_confirmed': receipt.get('HOPE_VRPN_WORLD_FRAME_CONFIRMED') == 'true',
                'packetizer_running': any(p['kind'] == 'packetizer' for p in processes)},
            'display_active': active and not errors}


if __name__ == '__main__':
    print(json.dumps(probe(read_receipt(Path.home()/'.config/hope-foxglove/laptop-runtime.env'))))
