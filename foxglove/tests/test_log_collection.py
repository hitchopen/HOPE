"""Background copy: never blocks STOP, yields to START, loses no session."""
import json
from pathlib import Path
import sys
import threading
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "a3"))
from hope_log_collection import LogCollector

A, B = "model21800_20261212T193348Z", "model21800_20261212T213906Z"


class Laptop:
    """Stands in for the helper: a copy runs until released or cancelled."""
    def __init__(self):
        self.copied, self.cancelled, self.release = [], [], threading.Event()
        self.entered, self.error, self.stop = threading.Event(), "", threading.Event()

    def collect(self, session, interrupted):
        self.entered.set()
        while not self.release.wait(.005):
            if self.stop.is_set():
                raise RuntimeError("helper failed: exit code 143")
        if self.error:
            raise RuntimeError(self.error)
        self.copied.append(session)
        return "LOGS_COLLECTED"

    def cancel(self, session):
        self.cancelled.append(session)
        self.stop.set()


@pytest.fixture
def setup(tmp_path):
    laptop, state = Laptop(), {"stopped": True}
    path = tmp_path / "pending.json"
    make = lambda: LogCollector(path, laptop.collect, laptop.cancel, lambda: state["stopped"])
    return laptop, state, path, make


def wait(condition):
    deadline = time.monotonic() + 3
    while not condition():
        assert time.monotonic() < deadline
        time.sleep(.005)


def test_copies_only_while_stopped_and_forgets_only_confirmed_sessions(setup):
    laptop, state, path, make = setup
    state["stopped"] = False
    collector = make()
    collector.add(A); collector.add(B); collector.add(A)
    collector.tick()
    assert not laptop.entered.is_set() and collector.status()["pending"] == 2
    state["stopped"] = True
    laptop.release.set()
    collector.tick()
    wait(lambda: collector.status()["state"] == "IDLE")
    assert laptop.copied == [A, B] and json.loads(path.read_text()) == {"sessions": []}


def test_start_interrupts_a_copy_and_it_continues_after_the_next_stop(setup):
    laptop, state, path, make = setup
    collector = make()
    collector.add(A)
    collector.tick()
    laptop.entered.wait(3)
    assert collector.status()["state"] == "COPYING"
    state["stopped"] = False
    assert collector.pause() and laptop.cancelled == [A]
    collector.tick()
    assert collector.status()["state"] == "WAITING" and collector.status()["error"] == ""
    assert json.loads(path.read_text()) == {"sessions": [A]}
    state["stopped"] = True
    laptop.stop.clear(); laptop.release.set()
    collector.tick()
    wait(lambda: laptop.copied == [A])


def test_cancel_that_arrives_before_the_copy_is_repeated(setup):
    laptop, state, path, make = setup
    collector = make()
    real, calls = laptop.cancel, []
    def late(session):
        calls.append(session)
        if len(calls) > 1: real(session)
    collector._cancel = late
    collector.add(A)
    collector.tick()
    laptop.entered.wait(3)
    assert collector.pause(5) and len(calls) == 2


def test_time_calibration_interrupts_through_tick_without_blocking_it(setup):
    laptop, state, path, make = setup
    collector = make()
    collector.add(A)
    collector.tick()
    laptop.entered.wait(3)
    state["stopped"] = False
    started = time.monotonic()
    collector.tick()
    assert time.monotonic() - started < .5
    wait(lambda: laptop.cancelled and collector.status()["state"] == "WAITING")


def test_failure_stays_queued_with_its_reason_and_survives_restart(setup):
    laptop, state, path, make = setup
    laptop.error = "HDU_UNREACHABLE"; laptop.release.set()
    collector = make()
    collector.add(A)
    collector.tick()
    wait(lambda: collector.status()["state"] == "RETRY")
    assert "HDU_UNREACHABLE" in collector.status()["error"]
    laptop.entered.clear()
    collector.tick()
    assert not laptop.entered.is_set()  # 60 s back-off
    laptop.error = ""
    restarted = make()
    restarted.tick()
    wait(lambda: laptop.copied == [A])


def test_unconfirmed_interrupt_is_bounded_and_damaged_queue_is_not_fatal(setup):
    laptop, state, path, make = setup
    collector = make()
    collector._cancel = lambda session: (_ for _ in ()).throw(RuntimeError("no route"))
    collector.add(A)
    collector.tick()
    laptop.entered.wait(3)
    started = time.monotonic()
    assert collector.pause(.2) is False and time.monotonic() - started < 2
    laptop.release.set()
    path.write_text("{broken")
    assert make().status()["pending"] == 0
