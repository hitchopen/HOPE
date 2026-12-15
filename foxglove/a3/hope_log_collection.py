"""Copy finished sessions to the operator computer without holding the lifecycle.

STOP used to wait for this copy (17 s to 5.5 min over WiFi) before the operator could
select another model. The copy now runs only while the lifecycle is stopped, gives way
to START and time calibration, and resumes afterwards. Sessions stay listed on disk
until the operator computer confirms the copy, so a restart or reboot loses none.
"""
import json
from pathlib import Path
import threading
import time

from hope_field_assets import atomic_write
from hope_lifecycle_core import validate_session_id

RETRY_S = 60.0


class LogCollector:
    """One background copy at a time.

    `allowed` is evaluated under this object's lock and may take the owner's lock, so the
    owner must never call in here while holding its own lock. START changes the owner's state
    first and calls pause() second: a copy that won the race is then always cancelled.
    """

    def __init__(self, path, collect, cancel, allowed, warn=lambda _text: None):
        self._path = Path(path)
        self._collect, self._cancel = collect, cancel
        self._allowed, self._warn = allowed, warn
        self._lock = threading.Lock()
        self._worker = None
        self._current = ""
        self._interrupted = False
        self._closed = False
        self._next_try = 0.0
        self._error = ""
        self._last_session = self._last_result = ""
        self._pending = self._load()

    def _load(self):
        try:
            value = json.loads(self._path.read_text())
            return list(dict.fromkeys(validate_session_id(item) for item in value["sessions"]))
        except FileNotFoundError:
            return []
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._warn(f"Pending log copies unreadable; old recordings stay on the robot: {exc}")
            return []

    def _save_locked(self):
        try:
            atomic_write(self._path, json.dumps({"sessions": self._pending}).encode())
        except OSError as exc:
            self._warn(f"Pending log copies not saved: {exc}")

    def add(self, session):
        validate_session_id(session)
        with self._lock:
            if session not in self._pending:
                self._pending.append(session)
                self._save_locked()
            self._next_try = 0.0

    def tick(self):
        """Start a due copy, or interrupt one that is no longer allowed. Never blocks on SSH."""
        with self._lock:
            if self._closed:
                return
            allowed = self._allowed()
            if self._worker is not None:
                if not allowed and self._current and not self._interrupted:
                    threading.Thread(target=self.pause, name="hope-log-pause", daemon=True).start()
                return
            if not allowed or not self._pending or time.monotonic() < self._next_try:
                return
            self._interrupted = False
            self._worker = threading.Thread(target=self._work, name="hope-log-copy", daemon=True)
            self._worker.start()

    def _work(self):
        tried = set()
        while True:
            with self._lock:
                session = next((item for item in self._pending if item not in tried), "")
                if not session or self._closed or self._interrupted or not self._allowed():
                    self._next_try = 0.0 if self._interrupted else time.monotonic() + RETRY_S
                    self._current, self._worker = "", None
                    return
                tried.add(session)
                self._current = session
            try:
                result, error = self._collect(session, lambda: self._interrupted), ""
            except Exception as exc:  # noqa: BLE001 - a copy must never take down the lifecycle owner
                result, error = "", str(exc)[:240] or type(exc).__name__
            with self._lock:
                if not error:
                    self._pending.remove(session)
                    self._save_locked()
                    self._last_session, self._last_result = session, result
                    self._error = ""
                elif not self._interrupted:
                    self._error = error
            if error and not self._interrupted:
                self._warn(f"Log copy of {session} failed; it stays queued: {error}")

    def pause(self, timeout_s=10.0):
        """Interrupt a running copy and wait until it ended. True when nothing is being copied."""
        with self._lock:
            worker, session = self._worker, self._current
            if worker is None:
                return True
            self._interrupted = True
        deadline = time.monotonic() + timeout_s
        failure = ""
        # Repeat: the first cancel can reach the computer before the copy's own SSH login does.
        while worker.is_alive() and time.monotonic() < deadline:
            if session:
                try:
                    self._cancel(session)
                    failure = ""
                except Exception as exc:  # noqa: BLE001 - START continues; its preflight checks the laptop
                    failure = str(exc)[:240]
            worker.join(max(0.0, min(1.0, deadline - time.monotonic())))
        if worker.is_alive():
            self._warn(f"Log copy of {session} is still running: {failure or 'no confirmation'}")
        return not worker.is_alive()

    def close(self):
        with self._lock:
            self._closed = True
        self.pause()

    def status(self):
        with self._lock:
            copying = bool(self._current) and not self._interrupted
            return {"state": "COPYING" if copying else "RETRY" if self._error and self._pending
                    else "WAITING" if self._pending else "IDLE",
                    "session": self._current or (self._pending[0] if self._pending else ""),
                    "pending": len(self._pending), "error": self._error if self._pending else "",
                    "last_session": self._last_session, "last_result": self._last_result}
