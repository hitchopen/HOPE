import { PanelExtensionContext } from "@foxglove/extension";
import { Fragment, useEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";

import { PlayMemory, ballStory, readable, rememberPlay, strikeWords } from "./ballStory";
import { BallYFilterDraft, withBallYPreview } from "./ballYFilterPreview";
import { createTranslator, Locale, readLocale, sharedLocale, Translator } from "./i18n";
import {
  LiveTelemetrySnapshot,
  liveSourceFresh,
  liveRunnerLabel,
  liveRunnerShort,
  liveTelemetryFresh,
  parseLiveTelemetry,
  robotPose,
} from "./liveTelemetry";
import "./liveTelemetry.css";

const TOPIC = "/hope/live/telemetry";
const fmt = (v: unknown, digits = 3): string =>
  typeof v === "number" && Number.isFinite(v) ? v.toFixed(digits) : "—";
type PreviewDraft = BallYFilterDraft & { kernelMode: boolean };

/**
 * Apply the Console's local y-filter preview (variable hopeLocalPreview) to the
 * sibling 3D panel. Display only: never publishes ROS messages.
 */
function applyPreviewVariable(
  context: PanelExtensionContext,
  variables: ReadonlyMap<string, unknown> | undefined,
  applied: { current: string },
  t: Translator,
): void {
  const preview = variables?.get("hopeLocalPreview") as PreviewDraft | undefined;
  if (
    preview &&
    typeof preview.enabled === "boolean" &&
    typeof preview.min === "string" &&
    typeof preview.max === "string" &&
    typeof preview.kernelMode === "boolean"
  ) {
    const identity = JSON.stringify(preview);
    if (identity !== applied.current) {
      applied.current = identity;
      context.layout.addPanel({
        position: "sibling",
        type: "3D",
        updateIfExists: true,
        getState: (existing) =>
          withBallYPreview(existing, preview, { kernelMode: preview.kernelMode }, t),
      });
    }
  }
}

function LiveTelemetry({ context }: { context: PanelExtensionContext }) {
  // Follows the Console's 中文/English switch (layout variable); own config until it is published.
  const [locale, setLocale] = useState<Locale>(readLocale(context.initialState));
  const t = useMemo(() => createTranslator(locale), [locale]);
  const latestT = useRef(t);
  latestT.current = t;
  const [sample, setSample] = useState<{ value: LiveTelemetrySnapshot; receivedAt: number }>();
  const [memory, setMemory] = useState<PlayMemory>();
  const [now, setNow] = useState(Date.now());
  const pendingDone = useRef<() => void>();
  const [revision, setRevision] = useState(0);
  const previewApplied = useRef("");
  useEffect(() => {
    context.setDefaultPanelTitle(t("telemetry.liveTitle"));
  }, [context, t]);
  useEffect(() => {
    // Opt-in (panel config ownsPreview: true) for layouts where this panel, not
    // HOPE Live Status, is the 3D panel's split sibling.
    const ownsPreview =
      (context.initialState as { ownsPreview?: unknown } | undefined)?.ownsPreview === true;
    context.onRender = (state, done) => {
      const shared = sharedLocale(state.variables);
      if (shared) {
        setLocale(shared);
      }
      if (ownsPreview) {
        applyPreviewVariable(context, state.variables, previewApplied, latestT.current);
      }
      if (state.didSeek === true) {
        setSample(undefined);
        setMemory(undefined);
      }
      for (const event of state.currentFrame ?? []) {
        if (event.topic !== TOPIC) {
          continue;
        }
        const value = parseLiveTelemetry((event.message as { data?: unknown }).data);
        setSample(value ? { value, receivedAt: Date.now() } : undefined);
        if (value) { setMemory((old) => rememberPlay(old, value)); }
      }
      setNow(Date.now());
      pendingDone.current = done;
      setRevision((v) => v + 1);
    };
    context.watch("currentFrame");
    context.watch("didSeek");
    context.watch("variables");
    context.subscribe([{ topic: TOPIC }]);
    const timer = window.setInterval(() => {
      setNow(Date.now());
    }, 200);
    return () => {
      window.clearInterval(timer);
      context.onRender = undefined;
      context.unsubscribeAll();
    };
  }, [context]);
  useEffect(() => {
    const done = pendingDone.current;
    pendingDone.current = undefined;
    done?.();
  }, [revision]);
  const fresh = liveTelemetryFresh(sample?.value, sample?.receivedAt ?? 0, now);
  const value = fresh ? sample?.value : undefined;
  const play = liveSourceFresh(value?.play_state_age_ms) ? value?.play_state : undefined;
  const story = ballStory(value, memory, t);
  const pose = robotPose(value);
  const poseNote = pose.live ? (pose.joints ? undefined : t("ball.poseOnly"))
    : pose.heldSeconds != undefined ? t("ball.poseLast", { seconds: pose.heldSeconds }) : t("ball.poseNone");
  // A name at every number; the position in metres is named as in the 3D table.
  const poseColumns = [
    { values: pose.xyz, digits: 2, unit: "", names: [`${t("live3d.axisX")} X`, `${t("live3d.axisY")} Y`, `${t("live3d.axisZ")} Z`] },
    { values: pose.rpy, digits: 0, unit: "°", names: [t("numbers.roll"), t("numbers.pitch"), t("numbers.yaw")] },
  ];
  // The last strike stays until the next one; a new ball does not blank it.
  const strike = memory?.strike;
  const off = strikeWords(strike?.delta, t);
  return (
    <main className="hope-ball-state">
      <section className={`hb-card hb-ball ${story.tone}`}>
        <h3>{t("ball.heading")}<span>{value ? t("ball.number", { shot: value.generation }) : ""}</span></h3>
        <div>
          <strong title={story.raw}>{story.title}</strong>
          <p>
            <span>{story.detail}</span>
            {play && <span className={play.observation_missing ? "no" : "yes"}>{t(play.observation_missing ? "ball.factNotSeen" : "ball.factSeen")}</span>}
            {play && <span className={play.forwarding ? "yes" : "no"}>{t(play.forwarding ? "ball.factSending" : "ball.factNotSending")}</span>}
          </p>
        </div>
      </section>
      <section className={`hb-card hb-robot ${pose.joints ? "good" : pose.live ? "part" : "idle"}`}>
        <div>
          <h3>{t("ball.robotHeading")}{poseNote != undefined && <em>{poseNote}</em>}</h3>
          <strong title={liveRunnerLabel(value, t)}>{liveRunnerShort(value, t)}</strong>
        </div>
        <div className={`hb-pose${pose.live ? "" : " off"}`}>
          {poseColumns.map(({ values, digits, unit, names }) => (
            <div key={digits}>
              {names.map((name, i) => {
                const text = readable(values?.[i], digits);
                return <Fragment key={name}><i>{name}</i><span>{text === "—" ? text : text + unit}</span></Fragment>;
              })}
            </div>
          ))}
        </div>
      </section>
      <section className={`hb-card ${strike ? "strike" : "idle"}`}>
        <h3>{t("ball.strikeHeading")}<span>{strike ? t("ball.number", { shot: strike.generation }) : ""}</span></h3>
        <div>
          <strong>{strike == undefined ? t("strike.none") : off ? t("strike.off", { mm: off.totalMm.toFixed(0) }) : t("strike.noTarget")}</strong>
          <p>
            <span>{strike == undefined ? t("strike.noneDetail") : off?.words ?? ""}</span>
            <span>{t("ball.racketSpeed", { speed: fmt(pose.joints ? value?.racket_speed : null, 2) })}</span>
          </p>
        </div>
      </section>
    </main>
  );
}

function LiveViewPreview({ context }: { context: PanelExtensionContext }) {
  const applied = useRef("");
  const pendingDone = useRef<() => void>();
  const [revision, setRevision] = useState(0);
  useEffect(() => {
    const t = createTranslator(readLocale(context.initialState));
    context.onRender = (state, done) => {
      applyPreviewVariable(context, state.variables, applied, t);
      pendingDone.current = done;
      setRevision((v) => v + 1);
    };
    context.watch("variables");
    return () => {
      context.onRender = undefined;
    };
  }, [context]);
  useEffect(() => {
    const done = pendingDone.current;
    pendingDone.current = undefined;
    done?.();
  }, [revision]);
  return null;
}
export function initLiveTelemetry(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<LiveTelemetry context={context} />);
  return () => {
    root.unmount();
  };
}
export function initLiveViewPreview(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<LiveViewPreview context={context} />);
  return () => {
    root.unmount();
  };
}
