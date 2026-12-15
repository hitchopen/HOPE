import { Translator } from "./i18n";
import { LiveTelemetrySnapshot, LiveVec, liveSourceFresh } from "./liveTelemetry";
import type { MessageKey } from "./messages.en";

// Turns the Planner's play state into one plain sentence. Display only; it never decides anything.
export type Side = "ours" | "theirs";
export type BallTone = "incoming" | "outgoing" | "lost" | "idle";
export type BallStory = { tone: BallTone; title: string; detail: string; raw: string };
export type Strike = { generation: number; delta: LiveVec | null; sampleAgeMs: number };
/** What has to be remembered between samples: who hit the flight that just ended, and the last strike. */
export type PlayMemory = { session: string; side?: Side; strike?: Strike };

const OURS = ["SERVE", "RALLY"];
const THEIRS = ["OPPONENT_SERVE", "OPPONENT_RALLY"];

export function rememberPlay(memory: PlayMemory | undefined, value: LiveTelemetrySnapshot): PlayMemory {
  const kept = memory?.session === value.session_id ? memory : undefined;
  const play = value.play_state;
  const waiting = play?.serve_armed === true || play?.receive_armed === true;
  const side: Side | undefined = waiting || play == undefined || !liveSourceFresh(value.play_state_age_ms) ? undefined
    : OURS.includes(play.state) ? "ours" : THEIRS.includes(play.state) ? "theirs" : undefined;
  const snapshot = value.policy_frozen;
  return {
    session: value.session_id,
    side: side ?? kept?.side,
    strike: snapshot
      ? { generation: snapshot.generation, delta: snapshot.delta_xyz, sampleAgeMs: snapshot.sample_age_ms } : kept?.strike,
  };
}

type Ending = "net" | "out" | "early" | "missed" | "stopped" | "under";
const ENDINGS: Readonly<Record<string, Ending>> = {
  no_receiver_bounce: "out", missed_table_or_return: "out",
  return_before_receiver_bounce: "early",
  return_bounced_on_striker_side: "net", second_striker_bounce: "net", net_rebound: "net",
  serve_crossed_net_before_first_bounce: "early", striker_contact_after_net: "net",
  second_receiver_bounce: "missed", third_serve_bounce: "missed", no_return_after_low_ball: "missed",
  held_ball: "stopped", rally_speed_below_threshold: "stopped", under_table: "under",
};
const ENDING_TEXT: Readonly<Record<Side, Record<Ending, MessageKey>>> = {
  ours: { net: "ball.oursNet", out: "ball.oursOut", early: "ball.oursEarly", missed: "ball.theyMissed",
    stopped: "ball.stopped", under: "ball.under" },
  theirs: { net: "ball.theirsNet", out: "ball.theirsOut", early: "ball.theirsEarly", missed: "ball.weMissed",
    stopped: "ball.stopped", under: "ball.under" },
};

/** `value` is undefined when the live scene service is not delivering. */
export function ballStory(value: LiveTelemetrySnapshot | undefined, memory: PlayMemory | undefined, t: Translator): BallStory {
  const play = value?.play_state;
  const raw = play ? [play.state, play.reason].filter(Boolean).join(" · ") : "";
  const story = (tone: BallTone, title: MessageKey, detail: MessageKey): BallStory =>
    ({ tone, title: t.text({ key: title }), detail: t.text({ key: detail }), raw });
  if (value == undefined) { return story("idle", "ball.noData", "ball.noDataDetail"); }
  if (play == undefined || !liveSourceFresh(value.play_state_age_ms)) {
    return story("idle", "ball.notJudged", "ball.notJudgedDetail");
  }
  if (play.local_stopped === true) { return story("idle", "ball.localStopped", "ball.localStoppedDetail"); }
  const seen: MessageKey = play.observation_missing ? "ball.notSeenYet" : "ball.seenWaiting";
  if (play.receive_armed === true) { return story("idle", "ball.waitTheirServe", seen); }
  if (play.serve_armed === true) { return story("idle", "ball.waitOurServe", seen); }
  const landed = (play.receiver_bounces ?? 0) > 0;
  if (THEIRS.includes(play.state)) {
    if (play.observation_missing) { return story("lost", "ball.lost", "ball.lostIncoming"); }
    return story("incoming", play.state === "OPPONENT_SERVE" ? "ball.theirServe" : "ball.theirReturn",
      value.target_xyz?.length === 3 ? "ball.targetReady" : "ball.targetPending");
  }
  if (OURS.includes(play.state)) {
    if (play.observation_missing) { return story("idle", "ball.lost", landed ? "ball.lostLanded" : "ball.lostOutgoing"); }
    return story("outgoing", play.state === "SERVE" ? "ball.ourServe" : "ball.ourReturn",
      landed ? "ball.landedThere" : "ball.flyingThere");
  }
  const ending = ENDINGS[play.reason];
  if (ending == undefined) { return story("idle", "ball.waiting", seen); }
  if (memory?.side == undefined) {
    return story("idle", ending === "stopped" ? "ball.stopped" : ending === "under" ? "ball.under" : "ball.over", "ball.waitNext");
  }
  return story("idle", ENDING_TEXT[memory.side][ending], "ball.waitNext");
}

/** "40 mm short, 12 mm left, 5 mm low" seen from the robot; axes within half a millimetre are left out. */
export function strikeWords(delta: LiveVec | null | undefined, t: Translator): { totalMm: number; words: string } | undefined {
  if (delta?.length !== 3 || !delta.every((v) => Number.isFinite(v))) { return undefined; }
  const keys: readonly (readonly [MessageKey, MessageKey])[] = [
    ["strike.forward", "strike.back"], ["strike.left", "strike.right"], ["strike.high", "strike.low"]];
  const words = delta.flatMap((v, i) => {
    const mm = Math.round(Math.abs(v) * 1000);
    return mm === 0 ? [] : [t.text({ key: keys[i]![v > 0 ? 0 : 1], parameters: { mm } })];
  });
  return { totalMm: Math.hypot(delta[0]!, delta[1]!, delta[2]!) * 1000, words: words.join(" · ") || t("strike.exact") };
}

/** Short number for reading at a distance: real minus sign, no "−0", a dash when unknown. */
export function readable(v: number | null | undefined, digits: number): string {
  if (typeof v !== "number" || !Number.isFinite(v)) { return "—"; }
  const text = Math.abs(v).toFixed(digits);
  return v < 0 && Number(text) !== 0 ? `−${text}` : text;
}
