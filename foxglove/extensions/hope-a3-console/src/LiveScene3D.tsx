import { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";

import { LiveNumbers } from "./LiveNumbers";
import { createTranslator, Locale, readLocale, sharedLocale } from "./i18n";
import { OrbitCamera, SHOULDER_CAMERA, Vec3, project, validOrbitCamera } from "./live3dMath";
import { MeshData, clusterCell, parseBinaryStl, simplifySteps } from "./live3dMesh";
import { LiveRenderer } from "./live3dRenderer";
import { LIVE_SCENE_TOPICS, LiveSceneStore } from "./liveSceneStore";
import { Size, ViewCamera, previewLane, viewCamera, viewFrame } from "./liveSceneViews";
import { LiveTelemetrySnapshot, SettledNotice, liveTelemetryFresh, parseLiveTelemetry, poseNotice, settleNotice } from "./liveTelemetry";
import "@fontsource/ibm-plex-mono/400.css";
import "@fontsource/ibm-plex-mono/600.css";
import "@fontsource/ibm-plex-sans/400.css";
import "@fontsource/ibm-plex-sans/500.css";
import "./liveScene3D.css";

const TELEMETRY = "/hope/live/telemetry";
const STALE_MS = 1_500;
const WORK_MS = 5;
const pause = async () => { await new Promise((resolve) => setTimeout(resolve, 0)); };
const loaded = new Map<string, Promise<MeshData>>();

/** Meshes come from the laptop's own loopback server, once per Foxglove window. */
async function loadMesh(url: string): Promise<MeshData> {
  let pending = loaded.get(url);
  if (pending == undefined) {
    pending = (async () => {
      const response = await fetch(url);
      if (!response.ok) { throw new Error(`mesh ${response.status}`); }
      const soup = parseBinaryStl(await response.arrayBuffer());
      await pause();
      const steps = simplifySteps(soup, clusterCell(soup));
      for (let began = performance.now(); ;) {
        const step = steps.next();
        if (step.done === true) { return step.value; }
        if (performance.now() - began > WORK_MS) { await pause(); began = performance.now(); }
      }
    })();
    loaded.set(url, pending);
    pending.catch(() => { loaded.delete(url); });
  }
  return await pending;
}

type Lead = { group: SVGGElement | null; line: SVGPolylineElement | null; text: SVGTextElement | null };

/** Right and bottom edge of the number card in the top left corner. */
type Corner = { right: number; bottom: number };

/** Leader line from a measured point to its label; the label stays inside the view and clear of the number card. */
function placeLead(lead: Lead, at: readonly [number, number] | undefined, dx: number, dy: number, rect: Size, card: Corner): void {
  if (lead.group == undefined) { return; }
  const inside = at != undefined && at[0] > 0 && at[1] > 0 && at[0] < rect.width && at[1] < rect.height;
  lead.group.style.display = inside ? "" : "none";
  if (!inside) { return; }
  const width = 74;
  const left = Math.min(rect.width - width - 8, Math.max(8, at[0] + dx - width / 2));
  const top = left < card.right + 6 ? Math.max(64, card.bottom + 24) : 64;
  // Too little room between the card and the point: the label goes below the point instead.
  const wanted = at[1] + dy >= top ? at[1] + dy : at[1] - top >= 48 ? top : at[1] + Math.abs(dy);
  const y = Math.min(rect.height - 12, wanted);
  const near = at[0] >= left + width / 2 ? left + width : left;
  const far = near === left ? left + width : left;
  const bend = Math.sign(y - at[1]);
  lead.line?.setAttribute("points",
    `${at[0]},${at[1] + bend * 14} ${at[0]},${y - bend * 16} ${near},${y} ${far},${y}`);
  lead.text?.setAttribute("x", String(left + width / 2));
  lead.text?.setAttribute("y", String(y - 7));
}

class SceneController {
  readonly store = new LiveSceneStore();
  camera: OrbitCamera = SHOULDER_CAMERA;
  size: Size = { width: 0, height: 0 };
  card: Corner = { right: 0, bottom: 0 };
  onLoading: (done: number, total: number) => void = () => undefined;
  labels: { target: Lead; bounce: Lead; reticle: SVGGElement | null } = {
    target: { group: null, line: null, text: null }, bounce: { group: null, line: null, text: null }, reticle: null };
  private renderer: LiveRenderer | undefined;
  private frame = 0;
  private closed = false;
  private loading = new Set<string>();
  private failedAt = new Map<string, number>();

  constructor(private readonly canvas: HTMLCanvasElement) {
    const gl = canvas.getContext("webgl2", { antialias: true, alpha: false, powerPreference: "high-performance" });
    if (gl == undefined) { throw new Error("webgl2"); }
    this.renderer = new LiveRenderer(gl);
    // The graphics driver can drop the picture (suspend, GPU reset): rebuild it instead of staying black.
    canvas.addEventListener("webglcontextlost", (event) => { event.preventDefault(); this.renderer = undefined; });
    canvas.addEventListener("webglcontextrestored", () => {
      if (this.closed) { return; }
      this.renderer = new LiveRenderer(gl);
      this.requestMeshes();
      this.invalidate();
    });
  }

  close(): void {
    this.closed = true;
    cancelAnimationFrame(this.frame);
    this.renderer?.dispose();
    this.renderer = undefined;
  }

  /** Draw once on the next display frame; nothing runs while nothing changes. */
  invalidate(): void {
    if (this.frame !== 0 || this.closed) { return; }
    this.frame = requestAnimationFrame(() => { this.frame = 0; this.draw(); });
  }

  requestMeshes(): void {
    const { renderer } = this;
    if (renderer == undefined) { return; }
    const urls = this.store.meshUrls();
    const missing = urls.filter((url) => !renderer.has(url) && !this.loading.has(url) &&
      Date.now() - (this.failedAt.get(url) ?? 0) > 3_000);
    if (missing.length > 0) {
      missing.forEach((url) => this.loading.add(url));
      void this.load(missing);
    }
    this.onLoading(urls.filter((url) => renderer.has(url)).length, urls.length);
  }

  private async load(urls: string[]): Promise<void> {
    for (const url of urls) {
      try {
        const mesh = await loadMesh(url);
        if (this.closed) { return; }
        this.renderer?.upload(url, mesh);
        this.invalidate();
      } catch { this.failedAt.set(url, Date.now()); }
      finally { this.loading.delete(url); }
      // One part at a time, with a pause, so the rest of Foxglove stays responsive.
      await pause();
    }
  }

  private draw(): void {
    const { renderer, canvas, store } = this;
    if (renderer == undefined) { return; }
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    const width = Math.round(canvas.clientWidth * ratio), height = Math.round(canvas.clientHeight * ratio);
    if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
    const { size } = this;
    if (size.width < 2 || size.height < 2) { return; }
    const camera = viewCamera(size, this.camera);
    renderer.render(viewFrame(camera, size, ratio, store));
    this.drawLabels(camera, size);
  }

  private drawLabels(camera: ViewCamera, rect: Size): void {
    const at = (p: Vec3 | undefined) => p ? project(camera.viewProjection, p, rect.width, rect.height) : undefined;
    const target = at(this.store.target);
    const { labels } = this;
    if (labels.reticle) {
      labels.reticle.style.display = target ? "" : "none";
      if (target) { labels.reticle.setAttribute("transform", `translate(${target[0].toFixed(1)} ${target[1].toFixed(1)})`); }
    }
    const bounce = at(this.store.shot.bounces[this.store.shot.bounces.length - 1]);
    // The two labels point away from each other, so they never cover the other marker.
    const right = target == undefined || bounce == undefined || bounce[0] >= target[0] ? 1 : -1;
    placeLead(labels.target, target, -right * 78, -96, rect, this.card);
    placeLead(labels.bounce, bounce, right * 76, 46, rect, this.card);
  }
}

function LiveScene3D({ context }: { context: PanelExtensionContext }): ReactElement {
  const [locale, setLocale] = useState<Locale>(readLocale(context.initialState));
  const t = useMemo(() => createTranslator(locale), [locale]);
  const saved = useRef((context.initialState ?? {}) as Record<string, unknown>);
  const root = useRef<HTMLDivElement>(null);
  const canvas = useRef<HTMLCanvasElement>(null);
  const controller = useRef<SceneController>();
  const [size, setSize] = useState({ width: 0, height: 0 });
  const [failed, setFailed] = useState(false);
  const [parts, setParts] = useState({ done: 0, total: 0 });
  const [sample, setSample] = useState<{ value: LiveTelemetrySnapshot; receivedAt: number }>();
  const [notice, setNotice] = useState<SettledNotice>({ shown: undefined, next: undefined, since: 0 });
  const [now, setNow] = useState(Date.now());

  useEffect(() => { context.setDefaultPanelTitle(t("live3d.title")); }, [context, t]);

  useEffect(() => {
    if (canvas.current == undefined || root.current == undefined) { return undefined; }
    let scene: SceneController;
    try { scene = new SceneController(canvas.current); } catch { setFailed(true); return undefined; }
    controller.current = scene;
    scene.camera = validOrbitCamera(saved.current.camera) ?? SHOULDER_CAMERA;
    scene.onLoading = (done, total) => {
      setParts((old) => old.done === done && old.total === total ? old : { done, total });
    };
    const resize = new ResizeObserver(([entry]) => {
      if (entry) { setSize({ width: Math.round(entry.contentRect.width), height: Math.round(entry.contentRect.height) }); }
    });
    resize.observe(root.current);
    context.onRender = (state, done) => {
      const shared = sharedLocale(state.variables);
      if (shared) { setLocale(shared); }
      const lane = previewLane(state.variables?.get("hopeLocalPreview"));
      const laneChanged = String(lane) !== String(scene.store.lane);
      scene.store.lane = lane;
      const receivedAt = Date.now();
      if (state.didSeek === true) { scene.store.clear(); setSample(undefined); }
      let changed = state.didSeek === true || laneChanged;
      let markers = false;
      for (const event of state.currentFrame ?? []) {
        if (event.topic === TELEMETRY) {
          const value = parseLiveTelemetry((event.message as { data?: unknown }).data);
          const next = poseNotice(value, receivedAt, receivedAt);
          setSample(value ? { value, receivedAt } : undefined);
          setNow(receivedAt);
          setNotice((old) => settleNotice(old, next, receivedAt));
        } else if (scene.store.apply(event.topic, event.message, receivedAt)) {
          changed = true;
          markers ||= event.topic !== LIVE_SCENE_TOPICS.tf && event.topic !== LIVE_SCENE_TOPICS.scene;
        }
      }
      if (markers) { scene.requestMeshes(); }
      if (changed) { scene.invalidate(); }
      done();
    };
    context.watch("currentFrame");
    context.watch("didSeek");
    context.watch("variables");
    context.subscribe([...Object.values(LIVE_SCENE_TOPICS), TELEMETRY].map((topic) => ({ topic })));
    const timer = window.setInterval(() => { setNow(Date.now()); scene.requestMeshes(); }, 500);
    return () => {
      window.clearInterval(timer);
      resize.disconnect();
      context.onRender = undefined;
      context.unsubscribeAll();
      scene.close();
      controller.current = undefined;
    };
  }, [context]);

  useEffect(() => {
    if (controller.current) { controller.current.size = size; controller.current.invalidate(); }
  }, [size]);

  const value = liveTelemetryFresh(sample?.value, sample?.receivedAt ?? 0, now) ? sample?.value : undefined;
  // The card changes its size with its digits; the labels keep clear of it.
  useEffect(() => {
    if (controller.current == undefined) { return; }
    const card = root.current?.querySelector<HTMLElement>(".l3-numbers");
    controller.current.card = card ? { right: card.offsetLeft + card.offsetWidth, bottom: card.offsetTop + card.offsetHeight }
      : { right: 0, bottom: 0 };
  });

  const setCamera = useCallback((camera: OrbitCamera) => {
    if (controller.current) { controller.current.camera = camera; controller.current.invalidate(); }
  }, []);
  const saveCamera = useCallback((camera: OrbitCamera | undefined) => {
    saved.current = { ...saved.current, camera };
    context.saveState(saved.current);
  }, [context]);

  // Drag turns, right button or Shift drag moves, wheel zooms, double click restores the shoulder view.
  const mainView = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const element = mainView.current;
    if (element == undefined) { return undefined; }
    let drag: { x: number; y: number; pan: boolean } | undefined;
    let saveTimer = 0;
    const saveSoon = () => {
      window.clearTimeout(saveTimer);
      saveTimer = window.setTimeout(() => { if (controller.current) { saveCamera(controller.current.camera); } }, 600);
    };
    const down = (event: PointerEvent) => {
      if ((event.target as Element).closest("button")) { return; }
      drag = { x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey };
      element.setPointerCapture(event.pointerId);
    };
    const move = (event: PointerEvent) => {
      const camera = controller.current?.camera;
      if (drag == undefined || camera == undefined) { return; }
      const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
      drag = { ...drag, x: event.clientX, y: event.clientY };
      if (drag.pan) {
        const step = (camera.distance * 0.62) / Math.max(200, element.clientHeight);
        const az = (camera.azimuthDeg * Math.PI) / 180;
        setCamera({ ...camera, target: [
          camera.target[0] + (dx * Math.sin(az) - dy * Math.cos(az)) * step,
          camera.target[1] + (-dx * Math.cos(az) - dy * Math.sin(az)) * step, camera.target[2]] });
      } else {
        setCamera({ ...camera, azimuthDeg: (camera.azimuthDeg - dx * 0.35) % 360,
          elevationDeg: Math.min(88, Math.max(-8, camera.elevationDeg + dy * 0.3)) });
      }
    };
    const up = () => { if (drag) { drag = undefined; saveSoon(); } };
    const wheel = (event: WheelEvent) => {
      const camera = controller.current?.camera;
      if (camera == undefined) { return; }
      event.preventDefault();
      setCamera({ ...camera, distance: Math.min(14, Math.max(1, camera.distance * Math.exp(event.deltaY * 0.001))) });
      saveSoon();
    };
    const reset = (event: MouseEvent) => {
      if ((event.target as Element).closest("button")) { return; }
      setCamera(SHOULDER_CAMERA); saveCamera(undefined);
    };
    const menu = (event: Event) => { event.preventDefault(); };
    element.addEventListener("pointerdown", down);
    element.addEventListener("pointermove", move);
    element.addEventListener("pointerup", up);
    element.addEventListener("pointercancel", up);
    element.addEventListener("wheel", wheel, { passive: false });
    element.addEventListener("dblclick", reset);
    element.addEventListener("contextmenu", menu);
    return () => {
      window.clearTimeout(saveTimer);
      element.removeEventListener("pointerdown", down);
      element.removeEventListener("pointermove", move);
      element.removeEventListener("pointerup", up);
      element.removeEventListener("pointercancel", up);
      element.removeEventListener("wheel", wheel);
      element.removeEventListener("dblclick", reset);
      element.removeEventListener("contextmenu", menu);
    };
  }, [saveCamera, setCamera]);

  const scene = controller.current;
  const sceneAge = scene && scene.store.sceneAt > 0 ? now - scene.store.sceneAt : undefined;
  const status = failed ? t("live3d.noWebgl")
    : sceneAge == undefined ? t("live3d.waiting")
      : sceneAge > STALE_MS ? t("live3d.stale", { seconds: Math.floor(sceneAge / 1000) })
        : parts.done < parts.total ? t("live3d.loading", { done: parts.done, total: parts.total })
          : notice.shown === "held" ? t("live3d.held")
            : notice.shown === "jointsHeld" ? t("live3d.jointsHeld") : undefined;
  return (
    <div className="hope-live3d" ref={root}>
      <canvas ref={canvas} />
      <section className="l3-view" ref={mainView} title={t("live3d.mouseHint")}>
        <div className="l3-tools">
          <button type="button" title={t("live3d.resetView")} aria-label={t("live3d.resetView")}
            onClick={() => { setCamera(SHOULDER_CAMERA); saveCamera(undefined); }}>
            <svg viewBox="0 0 16 16" aria-hidden="true"><path d="M3 8a5 5 0 1 0 1.6-3.7M3 2.5v3h3" /></svg>
          </button>
        </div>
        <svg className="l3-overlay" width={size.width} height={size.height} aria-hidden="true">
          <g className="l3-lead target" style={{ display: "none" }} ref={(e) => { if (controller.current) { controller.current.labels.target.group = e; } }}>
            <polyline ref={(e) => { if (controller.current) { controller.current.labels.target.line = e; } }} />
            <text ref={(e) => { if (controller.current) { controller.current.labels.target.text = e; } }}>{t("live3d.targetPoint")}</text>
          </g>
          <g className="l3-lead bounce" style={{ display: "none" }} ref={(e) => { if (controller.current) { controller.current.labels.bounce.group = e; } }}>
            <polyline ref={(e) => { if (controller.current) { controller.current.labels.bounce.line = e; } }} />
            <text ref={(e) => { if (controller.current) { controller.current.labels.bounce.text = e; } }}>{t("live3d.bouncePoint")}</text>
          </g>
          <g className="l3-reticle" style={{ display: "none" }} ref={(e) => { if (controller.current) { controller.current.labels.reticle = e; } }}>
            <circle r="19" /><path d="M-29 0h14M15 0h14M0 -29v14M0 15v14" />
          </g>
        </svg>
        {status != undefined && <div className="l3-status" role="status">{status}</div>}
        <div className="l3-card l3-legend">
          <span className="target">{t("live3d.legendTarget")}</span>
          <span className="ball">{t("live3d.legendBall")}</span>
          <span className="actual">{t("live3d.legendActual")}</span>
        </div>
        {size.width >= 480 && size.height >= 260 && <LiveNumbers t={t} value={value} />}
      </section>
    </div>
  );
}

export function initLiveScene3D(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<LiveScene3D context={context} />);
  return () => { root.unmount(); };
}
