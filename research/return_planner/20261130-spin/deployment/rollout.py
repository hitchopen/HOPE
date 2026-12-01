#!/usr/bin/env python3
"""Check, install or restore the pinned receive-planner build on its HDU."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

PACKAGE = Path(__file__).resolve().parent
OWNER = Path('/var/lib/hope-lifecycle/config-owner.json')
LOCK = OWNER.parent / 'hardware-operation.lock'
ROOT = OWNER.parent / 'policy-models'
HELPER = '/usr/local/lib/hope-foxglove/hope_policy_models.py'
MDU_CHECK = """
from pathlib import Path
import hashlib, sys
if hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest() != sys.argv[1]:
    sys.exit('MDU identity changed')
for item in Path('/proc').glob('[0-9]*/comm'):
    try:
        if item.read_text().strip() == 'a3_deploy_onnx_ref_pingpong'[:15]:
            sys.exit('MDU Runner active')
    except (FileNotFoundError, ProcessLookupError):
        continue
"""
def digest(data):
    return hashlib.sha256(data).hexdigest()

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def identity(manifest):
    require(digest(Path('/etc/machine-id').read_bytes()) == manifest['hdu_identity'], 'HDU identity changed')

def stopped(manifest):
    owner = json.loads(OWNER.read_text())
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    require(owner['state'] == 'STOPPED' and owner['busy'] is False and owner['boot_id'] == boot
            and 0 <= time.monotonic() - owner['monotonic_s'] < 5, 'Managed STOPPED with fresh idle owner required')
    for proc in Path('/proc').glob('[0-9]*/comm'):
        try:
            require(proc.read_text().strip() not in {'hope_planner_cpp_node'[:15], 'a3_deploy_onnx_ref_pingpong'[:15]}, 'Planner/Runner active')
        except (ProcessLookupError, FileNotFoundError):
            continue
    args = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
            '-o', 'ConnectTimeout=3', 'agi@' + manifest['mdu_ip'], 'python3', '-', manifest['mdu_identity']]
    if os.geteuid() == 0:
        args = ['runuser', '-u', 'agi', '--', *args]
    subprocess.run(args, input=MDU_CHECK, text=True, timeout=8, check=True)

def atomic_replace(path, data):
    st = path.stat()
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.return-spin-', delete=False) as f:
            tmp = Path(f.name)
            f.write(data)
            if os.geteuid() == 0:
                os.fchown(f.fileno(), st.st_uid, st.st_gid)
            os.fchmod(f.fileno(), st.st_mode & 0o7777)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        fd = os.open(path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)

def inventory(manifest, prefix=Path('/')):
    states = []
    for entry in manifest['files']:
        path = prefix / entry['target'].lstrip('/')
        require(path.is_file() and not path.is_symlink(), f'Invalid installed path {path}')
        old, new = [(PACKAGE / entry[k]).read_bytes() for k in ('original', 'candidate')]
        allowed = [entry['original_sha256'], entry['candidate_sha256']]
        require([digest(old), digest(new)] == allowed, f'Bundle integrity failed {path.name}')
        current = path.read_bytes()
        require(digest(current) in allowed, f'Installed file changed {path}')
        states.append((path, current, old, new))
    return states

def transact(manifest, action, prefix=Path('/'), validate=lambda: None):
    rows = inventory(manifest, prefix)
    # The catalog is the last activation write. During an interrupted copy, mismatched
    # profiles fail the existing catalog digest check. Both endpoints can be resumed.
    for_target = 3 if action == 'install' else 2
    try:
        for row in rows:
            if row[1] != row[for_target]:
                atomic_replace(row[0], row[for_target])
        require(all(r[0].read_bytes() == r[for_target] for r in rows), 'Post-write verification failed')
        validate()
    except BaseException:
        for row in reversed(rows):
            if row[0].read_bytes() != row[1]:
                atomic_replace(row[0], row[1])
        raise

def verify_profiles():
    for name in ('model137000', 'model159000'):
        result = subprocess.run([sys.executable, '-B', HELPER, '--root', str(ROOT)],
                                input=json.dumps({'op': 'list_policy_models'}), text=True,
                                capture_output=True, check=True)
        require(json.loads(result.stdout)['models'][name]['available'], f'Unavailable profile {name}')

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check', 'install', 'rollback'])
    action = parser.parse_args().action
    manifest = json.loads((PACKAGE / 'manifest.json').read_text())
    identity(manifest)
    if action == 'check':
        states = inventory(manifest)
        for path, data, old, new in states:
            print(('original' if data == old else 'candidate'), path)
        stopped(manifest)
        print('Identity, payload, idle HDU and MDU checks passed')
        return
    require(os.geteuid() == 0, 'Use sudo on the HDU for install or rollback')
    with LOCK.open('r+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        stopped(manifest)
        transact(manifest, action, validate=verify_profiles)
    print(action + ' verified; managed lifecycle remains STOPPED')

if __name__ == '__main__':
    main()
