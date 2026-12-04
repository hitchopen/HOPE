import { PanelExtensionContext } from "@foxglove/extension";
import { useEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import { localize3DView } from "./ballYFilterPreview";
import { createTranslator, readLayoutLocale, readLocale, translateViewTitle, Translator } from "./i18n";
import "./replayTelemetry.css";

type Vec = readonly number[];
type Telemetry = {
  timestamp_s: number;
  shot: number;
  target_swing_sign?: number;
  policy_swing_sign?: number;
  play_state?: {
    state: string;
    reason: string;
    observation_missing: boolean;
    forwarding: boolean;
    serve_armed?: boolean;
    receive_armed?: boolean;
  };
  robot_xyz: Vec;
  robot_rpy_deg: Vec;
  ball_xyz?: Vec | null;
  racket_xyz: Vec;
  racket_speed: number;
  target_xyz?: Vec | null;
  frozen?: {
    timestamp_s: number;
    ball_xyz: Vec;
  } | null;
  policy_frozen?: {
    timestamp_s: number;
    racket_xyz: Vec;
    delta_xyz: Vec;
    sample_age_ms: number;
  } | null;
};
const TOPIC = "/hope/replay/telemetry";
const RESET = "hopeReplayCameraReset";
const stateNames = (t: Translator): Record<string, string> => ({
  SERVE: t("telemetry.ourServe"),
  RALLY: t("telemetry.ourRally"),
  OPPONENT_SERVE: t("telemetry.theirServe"),
  OPPONENT_RALLY: t("telemetry.theirRally"),
  INVALID: t("telemetry.invalid"),
});
const handName = (sign: number | undefined, t: Translator): string =>
  sign === 1 ? t("telemetry.forehand") : sign === -1 ? t("telemetry.backhand") : "—";
const fmt = (value: unknown, digits = 3): string =>
  typeof value === "number" && Number.isFinite(value) ? value.toFixed(digits) : "—";
const xyz = (value: Vec | null | undefined, digits = 3): string =>
  value?.length === 3 ? value.map((v) => fmt(v, digits)).join("  ") : "—  —  —";
function readTelemetry(raw: unknown): Telemetry | undefined {
  if (typeof raw !== "string") {
    return undefined;
  }
  try {
    const x = JSON.parse(raw) as Telemetry;
    return Number.isFinite(x.timestamp_s) &&
      Number.isInteger(x.shot) &&
      Array.isArray(x.robot_xyz) &&
      Array.isArray(x.robot_rpy_deg)
      ? x
      : undefined;
  } catch {
    return undefined;
  }
}
function ReplayTelemetry({ context }: { context: PanelExtensionContext }) {
  const [locale, setLocale] = useState(readLocale(context.initialState));
  const t = useMemo(() => createTranslator(locale), [locale]);
  const latest = useRef<Telemetry>();
  const [value, setValue] = useState<Telemetry>();
  const pendingDone = useRef<() => void>();
  const [renderRevision, setRenderRevision] = useState(0);
  const [resetSerial, setResetSerial] = useState(0);
  useEffect(() => {
    context.setDefaultPanelTitle(t("telemetry.replayTitle"));
  }, [context, t]);
  useEffect(() => {
    let language = readLocale(context.initialState);
    context.onRender = (state, renderDone) => {
      const changed = readLayoutLocale(state.variables);
      if (changed != undefined && changed !== language) {
        language = changed;
        setLocale(language);
      }
      if (state.didSeek === true) {
        latest.current = undefined;
      }
      for (const event of state.currentFrame ?? []) {
        if (event.topic === TOPIC) {
          latest.current = readTelemetry((event.message as { data?: unknown }).data);
        }
      }
      const clock = state.currentTime
        ? state.currentTime.sec + state.currentTime.nsec / 1e9
        : undefined;
      const candidate = latest.current;
      setValue(
        candidate &&
          (clock == undefined ||
            (clock >= candidate.timestamp_s - 0.001 && clock - candidate.timestamp_s < 0.25))
          ? candidate
          : undefined,
      );
      pendingDone.current = renderDone;
      setRenderRevision((revision) => revision + 1);
    };
    context.watch("currentFrame");
    context.watch("currentTime");
    context.watch("didSeek");
    context.watch("variables");
    context.subscribe([{ topic: TOPIC }]);
    return () => {
      context.onRender = undefined;
      context.unsubscribeAll();
    };
  }, [context]);
  useEffect(() => {
    const done = pendingDone.current;
    pendingDone.current = undefined;
    done?.();
  }, [renderRevision]);
  const cell = (label: string, number: string, className = "") => (
    <div className={`hope-replay-cell ${className}`}>
      <span>{label}</span>
      <strong>{number}</strong>
    </div>
  );
  const resetAll = () => {
    const serial = resetSerial + 1;
    setResetSerial(serial);
    context.setVariable(RESET, `${Date.now()}-${serial}`);
  };
  return (
    <main className="hope-replay-metrics">
      <header className="hope-replay-state">
        <strong>
          {t("telemetry.ballPrefix")}
          {value?.play_state ? (stateNames(t)[value.play_state.state] ?? t.text(value.play_state.state)) : "—"}
        </strong>
        <span className="muted">{t("telemetry.recomputed")}</span>
        <span>
          {value?.play_state?.serve_armed === true
            ? t("telemetry.waitServe")
            : value?.play_state?.receive_armed === true
              ? t("telemetry.waitReceive")
              : ""}
        </span>
        <span>
          {value?.play_state
            ? value.play_state.observation_missing
              ? t("telemetry.missingHeld")
              : t("telemetry.observed")
            : t("telemetry.stateMissing")}
        </span>
        <span>{value?.play_state?.forwarding === true ? t("telemetry.forwarding") : t("telemetry.forwardPaused")}</span>
        {value?.play_state?.state === "INVALID" && (
          <span className="reason">{t.text(value.play_state.reason)}</span>
        )}
        <button onClick={resetAll}>{t("telemetry.resetViews")}</button>
      </header>
      <div className="hope-replay-grid">
        {cell(t("telemetry.robotXYZ"), xyz(value?.robot_xyz))}
        {cell(t("telemetry.robotRPY"), xyz(value?.robot_rpy_deg, 1))}
        {cell(t("telemetry.ballXYZ"), xyz(value?.ball_xyz))}
        {cell(t("telemetry.racketSpeed"), fmt(value?.racket_speed, 2))}
        {cell(t("telemetry.targetXYZ"), xyz(value?.target_xyz), "target")}
        {cell(t("telemetry.planeXYZ"), xyz(value?.frozen?.ball_xyz), "ball")}
        {cell(t("telemetry.contactXYZ"), xyz(value?.policy_frozen?.racket_xyz), "actual")}
        {cell(
          t("telemetry.delta"),
          xyz(
            value?.policy_frozen?.delta_xyz.map((v) => v * 1000),
            1,
          ),
        )}
      </div>
      <footer>
        <span>{t("telemetry.history", {shot: value?.shot ?? "—"})}</span>
        <span>
          {t("telemetry.hands", {target: handName(value?.target_swing_sign, t), runner: handName(value?.policy_swing_sign, t)})}
        </span>
        <span className="target">{t("telemetry.targetLegend")}</span>
        <span className="actual">{t("telemetry.racketLegend")}</span>
        <span className="ball">{t("telemetry.ballLegend")}</span>
        <span>
          {value?.frozen
            ? t("telemetry.frozenAt", {time: new Date(value.frozen.timestamp_s * 1000).toISOString().slice(11, 23)})
            : t("telemetry.waitPlane")}
        </span>
        <span>
          {value?.policy_frozen
            ? t("telemetry.contactAt", {time: new Date(value.policy_frozen.timestamp_s * 1000).toISOString().slice(11, 23), age: fmt(value.policy_frozen.sample_age_ms, 1)})
            : t("telemetry.waitContact")}
        </span>
      </footer>
    </main>
  );
}

type CameraConfig = { view?: string; cameraState?: Record<string, unknown> };
function ReplayViewControls({ context }: { context: PanelExtensionContext }) {
  const config = context.initialState as CameraConfig | undefined;
  const applied = useRef<unknown>();
  const pendingDone = useRef<() => void>();
  const [renderRevision, setRenderRevision] = useState(0);
  useEffect(() => {
    let locale = readLocale(context.initialState);
    const localizeTitle = () => {
      const t = createTranslator(locale);
      context.setDefaultPanelTitle(config?.view == undefined ? t("telemetry.view") : translateViewTitle(config.view, t));
    };
    localizeTitle();
    context.onRender = (state, renderDone) => {
      const changed = readLayoutLocale(state.variables);
      const languageChanged = changed != undefined && changed !== locale;
      if (languageChanged) {
        locale = changed;
        localizeTitle();
      }
      const token = state.variables?.get(RESET);
      const reset = token != undefined && token !== applied.current;
      if (reset) {
        applied.current = token;
      }
      if (config?.cameraState && (reset || languageChanged)) {
        const t = createTranslator(locale);
        context.layout.addPanel({
          position: "sibling", type: "3D", updateIfExists: true,
          getState: (existing) => {
            const view = localize3DView(existing, t);
            return reset ? { ...view, cameraState: { ...config.cameraState } } : view;
          },
        });
      }
      pendingDone.current = renderDone;
      setRenderRevision((revision) => revision + 1);
    };
    context.watch("variables");
    return () => {
      context.onRender = undefined;
    };
  }, [context, config]);
  useEffect(() => {
    const done = pendingDone.current;
    pendingDone.current = undefined;
    done?.();
  }, [renderRevision]);
  // The zero-height sibling stays mounted to route the single global reset.
  return null;
}
export function initReplayTelemetry(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<ReplayTelemetry context={context} />);
  return () => {
    root.unmount();
  };
}
export function initReplayViewControls(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<ReplayViewControls context={context} />);
  return () => {
    root.unmount();
  };
}
