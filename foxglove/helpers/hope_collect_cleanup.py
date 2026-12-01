#!/usr/bin/env python3
"""Release only MDU recording payloads verified against a complete laptop Collect."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import stat
import subprocess
import sys

ROOT = Path('/agibot/data/bag/hope_pingpong_telemetry/sim2real_sessions')
SESSION = re.compile(r'[A-Za-z0-9_-]+_\d{8}T\d{6}Z')
PATTERN = re.compile(r'real/attempt_\d+/sim2real/recordings/record_[A-Za-z0-9_-]+/'
                     r'(?:runner_trace\.csv|policy_obs_actions\.csv|capture/body_raw/aimrtbag_[\w-]+/[\w.-]+\.mcap)')

def identity(st):
    return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns

def digest(path, sync=False):
    with path.open('rb') as handle:
        before = identity(os.fstat(handle.fileno()))
        if sync:
            os.fsync(handle.fileno())
        h = hashlib.sha256()
        for block in iter(lambda: handle.read(1024*1024), b''):
            h.update(block)
        if identity(os.fstat(handle.fileno())) != before or identity(path.lstat()) != before:
            raise ValueError(f'file changed: {path}')
    return h.hexdigest(), before

def files(root):
    found = {}
    for attempt in root.glob('real/attempt_*/sim2real/recordings/record_*'):
        candidates = [attempt/'runner_trace.csv', attempt/'policy_obs_actions.csv']
        candidates.extend((attempt/'capture/body_raw').glob('aimrtbag_*/*.mcap'))
        for p in candidates:
            name = p.relative_to(root).as_posix()
            if not PATTERN.fullmatch(name) or not p.exists():
                continue
            st = p.lstat()
            if p.resolve() != p or not stat.S_ISREG(st.st_mode) or st.st_dev != root.stat().st_dev:
                raise ValueError(f'unexpected recording path: {p}')
            found[name] = identity(st)
    return found

def assert_stopped(session, entries):
    inodes = {v[:2] for v in entries.values()}
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args = (proc/'cmdline').read_bytes().split(b'\0')
            if Path(os.fsdecode(args[0])).name == 'a3_deploy_onnx_ref_pingpong' and session.encode() in args:
                raise ValueError('the session Runner is still active')
            for fd in (proc/'fd').iterdir():
                try:
                    st = fd.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if (st.st_dev, st.st_ino) in inodes:
                    raise ValueError('a recording payload is still open')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue

def send(value):
    print(json.dumps(value, separators=(',', ':')), flush=True)

def remote(session):
    volume = Path('/agibot')
    root = ROOT/session/'mdu'
    if (not volume.is_mount() or root.resolve() != root
            or root.stat().st_dev != volume.stat().st_dev):
        raise ValueError('unexpected recording volume or session directory')
    # Serialize cleanup with another Collect for the same historical session.
    lock = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        entries = files(root)
        assert_stopped(session, entries)
        manifest = {}
        for name, before in sorted(entries.items()):
            sha, checked = digest(root/name)
            if checked != before:
                raise ValueError('recording changed before hashing')
            manifest[name] = sha
        send(manifest)
        if sys.stdin.readline().strip() != 'verified':
            return
        if files(root) != entries:
            raise ValueError('recording set changed during verification')
        assert_stopped(session, entries)
        removed = 0
        for name, before in entries.items():
            p = root/name
            if identity(p.lstat()) != before:
                raise ValueError('recording changed before cleanup')
            p.unlink()
            removed += before[2]
        send(dict(session=session,files=len(entries),bytes=removed,free=shutil.disk_usage(root).free))
    finally:
        os.close(lock)

def collected(local, session):
    values = dict(line.split('=', 1) for line in (local/'collection_status.txt').read_text().splitlines())
    return (values.get('session_id') == session and values.get('hdu_remote_logs') == '1'
            and values.get('mdu_remote_logs') == '1')

def verify_local(root, manifest):
    parents = set()
    for name, sha in manifest.items():
        if not PATTERN.fullmatch(name) or (root/name).resolve() != root/name:
            raise ValueError('unexpected archive path')
        if digest(root/name, sync=True)[0] != sha:
            raise ValueError(f'archive checksum mismatch: {name}')
        directory = (root/name).parent
        while directory not in parents:
            parents.add(directory)
            if directory == root:
                break
            directory = directory.parent
    for directory in sorted(parents, key=lambda p: -len(p.parts)):
        fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

def local(session, local_dir, jump, host):
    directory = Path(local_dir).resolve()
    if directory.name != session or not collected(directory, session):
        raise ValueError('no complete collection receipt')
    archive = directory/'mdu'
    if archive.resolve() != archive or not archive.is_dir():
        raise ValueError('invalid local MDU archive')
    # The receiver owns the hashes and the final unlink in one SSH process;
    # loss of the return path before the acknowledgement leaves the originals.
    command = shlex.join(['nice', '-n', '15', 'ionice', '-c', '2', '-n', '7', 'python3', '-c',
                          Path(__file__).read_text(), 'remote', session])
    with subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5',
                           '-o','ServerAliveInterval=10','-o','ServerAliveCountMax=3',
                           '-J',jump,host,command],text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE) as child:
        try:
            line = child.stdout.readline()
            if not line:
                raise ValueError('MDU refused cleanup or connection failed')
            manifest = json.loads(line)
            verify_local(archive, manifest)
            child.stdin.write('verified\n')
            child.stdin.flush()
            result = child.stdout.readline()
        finally:
            child.stdin.close()
        if child.wait() != 0 or not result:
            raise ValueError('MDU cleanup incomplete; retry Collect')
    receipt = json.loads(result)
    if manifest:
        # Keep prior receipts on repeated Collect, also when no files remain.
        with (directory/'mdu_cleanup.jsonl').open('a') as out:
            out.write(json.dumps(dict(receipt,sha256=manifest))+'\n')
    send(receipt)

if __name__ == '__main__':
    try:
        mode, session, *args = sys.argv[1:]
        if not SESSION.fullmatch(session):
            raise ValueError('invalid session')
        if mode == 'remote' and not args:
            remote(session)
        elif mode == 'local' and len(args) == 3:
            local(session, *args)
        else:
            raise ValueError('invalid cleanup invocation')
    except (ValueError, OSError, RuntimeError) as exc:
        sys.exit(f'Collect cleanup: {exc}')
