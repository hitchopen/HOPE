"""Hold-to-walk via the Runner's existing HumanLike TELEOP and Stand actions."""
import math

TOPIC = "/hope/operator/keyboard_walk"
NEUTRAL = (0., 0., 0.)
LEASE = .18


class KeyboardWalk:
    """One physical key gesture, bound to one Runner boot and lifecycle session."""
    def __init__(self):
        self.phase = "idle"
        self.last_stamp = 0
        self.gesture = None
        self.seen = None
        self.axes = NEUTRAL
        self.stop = False
        self.request_id = None

    def receive(self, data, wall, now, state, phase, allowed):
        # [1, boot, session fingerprint, random gesture id, seq, wall ms, held, vx/vy/wz signs]
        if len(data) != 10 or not all(math.isfinite(x) and int(x) == x for x in data):
            return
        version, boot, fingerprint, gesture, seq, stamp, held, *axes = data
        if (version != 1 or held not in (0, 1) or (not held and any(axes)) or not all(0 < x < 2**52 for x in (boot, fingerprint, gesture, seq))
                or not -.04 <= wall - stamp / 1000 <= LEASE or any(abs(x) > 1 for x in axes)):
            return
        if state and (boot, fingerprint) == (state.boot_id, state.session_fingerprint):
            self.seen = (int(gesture), int(seq))
        identity = (boot, fingerprint, gesture)
        if self.phase == "idle":
            if (seq != 1 or not any(axes) or stamp <= self.last_stamp or not allowed
                    or state is None or (state.boot_id, state.session_fingerprint) != identity[:2]
                    or state.run_mode != "WALK_STAND" or phase != 2):
                return
            self.gesture = identity
            self.seq = 0
            self.phase = "neutral"
            self.started = now
            self.initial_action = state.last_action_id
            self.stop = False
            self.request_id = None
        if self.gesture != identity or seq <= self.seq or stamp < self.last_stamp or self.stop:
            return
        if self.seq and now - self.received > LEASE:
            self.stop = True
            return
        self.seq, self.last_stamp, self.received = seq, stamp, now
        self.axes = tuple(axes)
        if not held:
            self.stop = True

    def acknowledge(self, success, message):
        if self.phase != "requesting":
            return
        fields = dict(x.split("=", 1) for x in message.split() if "=" in x)
        if (success and fields.get("action") == "ENTER_TELEOP" and fields.get("result") == "APPLIED"
                and fields.get("boot") == str(int(self.gesture[0])) and fields.get("request", "").isdigit()):
            self.request_id = int(fields["request"])
            self.phase = "confirming"
        else:
            self.phase = "idle"

    def tick(self, now, wall, state, telemetry, allowed):
        """Return an input override (enabled, axes, source time) and an optional mode RPC."""
        neutral = (False, NEUTRAL, wall)
        if self.phase == "idle":
            return None, None
        if (state is None or (state.boot_id, state.session_fingerprint) != self.gesture[:2]
                or telemetry is None or telemetry[1] != state.boot_id or not allowed):
            self.phase = "idle"
            return neutral, None
        if now - self.received > LEASE or not -.04 <= wall - self.last_stamp / 1000 <= LEASE:
            self.stop = True
        if self.phase == "neutral":
            if self.stop or state.run_mode != "WALK_STAND" or telemetry[3] != 2 or state.last_action_id != self.initial_action:
                self.phase = "idle"
            elif now - self.started >= .18:
                self.phase = "requesting"
                self.started = now
                return neutral, "enter_teleop"
            return neutral, None
        if self.phase in ("requesting", "confirming"):
            if now - self.started > 3.0 or state.run_mode not in ("WALK_STAND", "TELEOP"):
                self.phase = "idle"
            elif self.phase == "confirming" and state.run_mode == "TELEOP" and state.last_action_id == self.request_id:
                self.phase = "release"
                self.started = now
            return neutral, None
        # Only finish or drive the TELEOP entry actually accepted for this gesture.
        if state.run_mode != "TELEOP" or state.last_action_id != self.request_id or telemetry[3] != 2:
            self.phase = "idle"
            return neutral, None
        if self.stop or (self.phase in ("release", "arming") and now - self.started > 1.5):
            self.phase = "idle"
            return neutral, "enter_pd_stand"
        if self.phase == "release":
            if now - self.started < .08:
                return neutral, None
            self.phase = "arming"
        if self.phase == "arming":
            if telemetry[9] != 1:
                return (True, NEUTRAL, wall), None
            self.phase = "moving"
        if telemetry[9] != 1:
            self.phase = "idle"
            return neutral, "enter_pd_stand"
        return (True, self.axes, self.last_stamp / 1000), None
