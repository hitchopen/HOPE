import { ReactElement, useState } from "react";
import { useI18n } from "./LanguageContext";

// Bit order is the packetizer's feature mask: 1, 2, 4, 8, 16, 32, 64.
const names = ["pre_net", "stream", "serve_spin", "flight_spin", "own_spin", "bounce_prior", "bounce_serve"] as const;
const maskLimit = (1 << names.length) - 1;
export type IncomingFeature = typeof names[number];
export type IncomingState = { active: number; requested: number };
export function decodeIncomingFeatures(data: unknown): IncomingState | undefined {
  if (!(Array.isArray(data) || data instanceof Uint8Array) || data.length !== 2) return undefined;
  const [active, requested] = data;
  if (![active, requested].every(x => Number.isInteger(x) && x >= 0 && x <= maskLimit)) return undefined;
  return { active, requested };
}
export function IncomingFeatures({state, available, apply}: {
  state?: IncomingState; available: boolean;
  apply: (name: IncomingFeature, bit: number, enabled: boolean) => Promise<void>;
}): ReactElement {
  const t = useI18n();
  const [busy,setBusy] = useState(false);
  const [error,setError] = useState("");
  const toggle = async (name: IncomingFeature, index: number, enabled: boolean) => {
    setBusy(true); setError("");
    try { await apply(name, 1 << index, enabled); }
    catch (e) { setError(e instanceof Error ? e.message : String(e)); }
    finally { setBusy(false); }
  };
  return <fieldset style={{border:0,margin:0,padding:"6px 0"}}>
    <legend>{t("incoming.title")}</legend>
    {names.map((name,i) => {
      const bit=1<<i, queued=state !== undefined && ((state.active ^ state.requested) & bit)!==0;
      return <label key={name} style={{display:"flex",gap:6,alignItems:"center",padding:"3px 0"}}>
        <input type="checkbox" role="switch" disabled={!available || !state || busy}
          checked={!!(state && (state.requested & bit))} onChange={e=>void toggle(name,i,e.target.checked)}/>
        {t(`incoming.${name}`)} {queued && <small>{t("incoming.next")}</small>}
      </label>;
    })}
    {!available && <small>{t("incoming.unavailable")}</small>}
    {error && <div role="alert">{error}</div>}
  </fieldset>;
}
