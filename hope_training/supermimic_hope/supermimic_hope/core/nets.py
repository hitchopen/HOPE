"""Actor and critic networks.

The actor is the deployed policy: ``frames`` consecutive 110-D hitter_pure
observations, oldest first, flattened to one ``[B, 110 * frames]`` input (the
runner's ``obs_frame_history`` contract), mapped to 31 raw actions.
"""

from __future__ import annotations

import torch
from torch import nn

from .dynamics import RunningNorm, mlp

OBS = 110
ACT = 31


FOLLOW_DT, FOLLOW_WINDOW, FOLLOW_Z_STEP = 0.02, 0.15, 0.012


def follow_history(x, age, later, window=FOLLOW_WINDOW, z_step=FOLLOW_Z_STEP):
    """The frames ``x`` (B, frames, 110, oldest first) with the stored frames of the running stroke carrying the newest
    command (``Actor.follow``, ``TrainCfg.history_follow``, ``build_gate3_bundle.py --history-follow``).

    When the stream revises a stroke only the newest frame says so; the older ones still describe the old stroke, a
    history no unrevised stroke contains (Gate3 2026-12-09: a strike time pulled 65-100 ms earlier 0.15 s before the
    strike leaves the racket 10-20 cm from the last command). Columns (``FourStrokeTask.frame``): 101-102 minus the
    pelvis' place, 103-105 the target relative to the pelvis, 106-108 the target velocity, 109 the time to the strike.
    An older frame belongs to the running stroke when its clock is within ``window`` of the newest clock counted back
    (``age``: (1, frames) seconds); it then gets the newest command's place in x and y (exact: target + pelvis), the
    height steps larger than ``z_step`` per tick made since (the pelvis does not move that fast), the newest velocity
    and the counted-back clock. Frames of the hold (clock 1.2) or of another stroke, and everything after the strike,
    stay as they are; an unrevised stroke passes unchanged. ``later`` is ``tril(ones(frames - 1, frames))``."""
    tts, now = x[:, :, 109], x[:, -1:, 109]
    want = now + age
    same = (tts < 1.0) & (now < 1.0) & (now > -0.05) & ((tts - want).abs() < window)
    place = x[:, :, 103:105] - x[:, :, 101:103]
    step = x[:, 1:, 105] - x[:, :-1, 105]
    dz = torch.matmul(torch.where(step.abs() > z_step, step, torch.zeros_like(step)), later)
    shift = torch.cat((place[:, -1:] - place, dz[:, :, None], x[:, -1:, 106:109] - x[:, :, 106:109], (want - tts)[:, :, None]), -1)
    shift = torch.where(same[:, :, None], shift, torch.zeros_like(shift))
    return torch.cat((x[:, :, :103], x[:, :, 103:] + shift), -1)


HOLD_PARTS = ("place", "velocity", "clock", "side")
HOLD_SIDE_MARGIN = 0.002


def hold_late(x, age, later, floor, parts=("place", "velocity", "clock"), window=FOLLOW_WINDOW, z_step=FOLLOW_Z_STEP, bounds=None):
    """The frames ``x`` (B, frames, 110, oldest first) with the named parts of the command held, in the running stroke,
    as they stood when its clock passed ``floor`` seconds before the strike (``build_gate3_bundle.py --late-hold``).

    The opposite of ``follow_history``, for the same revisions. Gate3 2026-12-09, robot-like view with the stream: the
    correction the Planner makes after the bounce comes 0.13-0.15 s before the strike in one piece; with it the asked
    racket elevation rises by 5-7 deg and the racket's own by 9 deg, and heavy top spin is returned 6 of 20 instead of 19.
    Stateless: the hold frame is the oldest stored frame of the running stroke whose clock is at or under ``floor``, so
    with ten frames the hold is exact for ``floor`` <= 0.16 until the strike has passed. ``parts``: "place" (x and y
    exact, height steps over ``z_step`` per tick removed), "velocity", "clock" (counted down from the hold frame),
    "side" (the target's y in station axes, column 104 minus 102, stays inside the lateral range it was in at the
    hold frame: ``bounds`` are the boundaries between the strokes' ranges, ``TaskCfg.side_bounds`` and
    ``jam_bounds``; a revision that crosses one is told ``HOLD_SIDE_MARGIN`` inside it. The policy reads the stroke
    from where the target is, and no training target leaves its stroke's range).
    Frames before the floor, of the hold or of another stroke stay; a stroke that is not revised passes unchanged."""
    tts, now = x[:, :, 109], x[:, -1:, 109]
    same = (tts < 1.0) & (now < 1.0) & (now > -0.10) & ((tts - now - age).abs() < window)
    late = same & (tts <= floor)
    first = (late & (late.float().cumsum(1) < 1.5)).to(x.dtype)  # one-hot at the hold frame (all zero before the floor)
    pick = lambda v: (first[:, :, None] * v).sum(1, keepdim=True)  # noqa: E731
    out = [x[:, :, :103]]
    if "place" in parts:
        step = x[:, 1:, 105] - x[:, :-1, 105]
        since = torch.matmul(torch.where(step.abs() > z_step, step, torch.zeros_like(step)), 1.0 - later)  # steps made before each frame
        xy = pick(x[:, :, 103:105] - x[:, :, 101:103]) + x[:, :, 101:103]
        z = x[:, :, 105] - (since - pick(since[:, :, None])[:, :, 0])
        out.append(torch.cat((xy, z[:, :, None]), -1))
    else:
        out.append(x[:, :, 103:106])
    if "side" in parts:
        b = torch.as_tensor(bounds, dtype=x.dtype, device=x.device)[None, None]
        y = out[1][:, :, 1] - x[:, :, 102]
        yh = pick((x[:, :, 104] - x[:, :, 102])[:, :, None])  # (B, 1, 1): where the target was at the hold frame
        lo = torch.where(b < yh, b, torch.full_like(b, -9.0)).amax(-1)
        hi = torch.where(b >= yh, b, torch.full_like(b, 9.0)).amin(-1)
        y = torch.where(y < lo, lo + HOLD_SIDE_MARGIN, torch.where(y > hi, hi - HOLD_SIDE_MARGIN, y))
        out[1] = torch.cat((out[1][:, :, :1], (y + x[:, :, 102])[:, :, None], out[1][:, :, 2:]), -1)
    out.append(pick(x[:, :, 106:109]).expand(-1, x.shape[1], -1) if "velocity" in parts else x[:, :, 106:109])
    out.append((pick(tts[:, :, None]) - (pick(age.expand_as(tts)[:, :, None]) - age[:, :, None])) if "clock" in parts else tts[:, :, None])
    return torch.cat((out[0], torch.where(late[:, :, None], torch.cat(out[1:], -1), x[:, :, 103:])), -1)


RESTART_TTS = -1.58  # the clock of the hold between strokes (task.HOLD_TTS): what a frame before an announcement reads


def restart_revised(x, step, floor, dt=FOLLOW_DT, hold_tts=RESTART_TTS, chain=False):
    """A stroke whose strike time is pulled much earlier while it is still being prepared, read as a NEW announcement.

    Gate3, robot-like view, first command 0.45 s ahead, 2026-12-09: a served ball's first command is 170 ms late and
    20 cm low; the correction comes 0.21 s before the strike, when the body has hardly left the hold (the Runner
    passes it on 60 ms per tick: 0.40, 0.32, 0.24, 0.17). The policy then holds frames that promise the strike at
    0.40 s beside one that says 0.17 s - a history no episode contains - and rushes (0 of 10 returned; the same ball
    first announced 0.21 s ahead: 8 of 10). Here every frame of the stroke taken before such a jump gets the hold's
    clock (``hold_tts``); its target stays, as the frames between two strokes carry the last stroke's target. A jump
    is a clock that falls by more than ``dt + step`` seconds from one frame to the next, from a clock above ``floor``
    (the late hold's: under it the clock is held, so no jump is left to see). Drift of a few ms per tick is no jump.
    Stateless over the history: a rewritten frame stays as it is until it leaves. ``x`` (B, frames, 110) oldest first,
    after ``hold_late``.

    ``chain``: only jumps that come in two or more consecutive ticks count, i.e. corrections the Runner had to split
    (over about 90 ms). Gate3 per ball, same day: single steps (37-85 ms) are followed well as they are (11 of 11 on a
    real-ball scene, restarted 9 of 11), the split ones are not (2 of 16 followed, 12 of 16 restarted). The oldest
    pair of the history counts as part of a chain: its other half may have left."""
    tts = x[:, :, 109]
    a, b = tts[:, :-1], tts[:, 1:]
    jump = (a < 1.0) & (a > floor) & (b < 1.0) & (b > -0.10) & (a - b - dt > step)
    n = tts.shape[1]
    if chain:
        j = jump.to(x.dtype)
        before = torch.cat((torch.ones_like(j[:, :1]), j[:, :-1]), 1)
        after = torch.cat((j[:, 1:], torch.zeros_like(j[:, :1])), 1)
        jump = jump & ((before + after) > 0.5)
    ahead = torch.matmul(jump.to(x.dtype), torch.tril(torch.ones(n - 1, n, dtype=x.dtype, device=x.device)))  # jumps at or after a frame
    stale = (ahead > 0.5) & (tts < 1.0) & (tts > 0.0)
    return torch.cat((x[:, :, :109], torch.where(stale, torch.full_like(tts, hold_tts), tts)[:, :, None]), -1)


class Actor(nn.Module):
    def __init__(self, frames=10, hidden=(2048, 1024, 512, 256), active=None, amp=False):
        super().__init__()
        self.frames, self.amp = frames, amp
        self.norm = RunningNorm(OBS)  # one normalizer shared by every frame of the history
        self.net = mlp(OBS * frames, hidden, ACT)
        with torch.no_grad():
            # Start from near-zero actions: q_des at the default pose.
            self.net[-1].weight.mul_(0.01)
            self.net[-1].bias.zero_()
        self.register_buffer("active", torch.ones(ACT) if active is None else active.clone())
        # 1: the stored frames of a revised stroke are rewritten to the newest command before the network reads them
        # (follow_history). Saved with the weights, so that every tool and the exported bundle do what the training did.
        self.register_buffer("follow", torch.zeros(()))
        self.register_buffer("_follow_age", (torch.arange(frames - 1, -1, -1, dtype=torch.float32) * FOLLOW_DT)[None], persistent=False)
        self.register_buffer("_follow_later", torch.tril(torch.ones(frames - 1, frames)), persistent=False)
        self._follow_on = False

    def set_follow(self, on):
        self.follow.fill_(1.0 if on else 0.0)
        self._follow_on = bool(on)

    def load_state_dict(self, state_dict, strict=True, **kwargs):
        if "follow" not in state_dict:  # checkpoints from before 2026-12-09
            state_dict = dict(state_dict, follow=torch.zeros((), device=self.follow.device))
        out = super().load_state_dict(state_dict, strict=strict, **kwargs)
        self._follow_on = bool(self.follow > 0.5)
        return out

    def forward(self, history):
        """``history`` (B, frames, 110), oldest first -> raw actions (B, 31); passive joints 0."""
        if self._follow_on:
            history = follow_history(history, self._follow_age, self._follow_later)
        x = self.norm(history).flatten(1)
        with torch.autocast("cuda", dtype=torch.bfloat16, enabled=self.amp and x.is_cuda):
            out = self.net(x)
        return out.float() * self.active

    def flat_forward(self, flat):
        """Deploy entry: ``flat`` (B, 110 * frames)."""
        return self.forward(flat.unflatten(1, (self.frames, OBS)))


class Critic(nn.Module):
    def __init__(self, dim, hidden=(256, 128)):
        super().__init__()
        self.norm = RunningNorm(dim)
        self.net = mlp(dim, hidden, 1)

    def forward(self, x):
        return self.net(self.norm(x)).squeeze(-1)
