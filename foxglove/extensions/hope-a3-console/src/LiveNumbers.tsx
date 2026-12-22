import { ReactElement } from "react";

import { readable } from "./ballStory";
import { Translator } from "./i18n";
import { LiveTelemetrySnapshot, LiveVec } from "./liveTelemetry";

type Column = { value: LiveVec | null | undefined; digits: number; tone?: string };

/**
 * One direction per row, so target, racket and their difference are read side by side.
 * The column colours are those of the same things in the 3D picture. The robot's pose is in its card above.
 */
export function LiveNumbers({ t, value }: { t: Translator; value: LiveTelemetrySnapshot | undefined }): ReactElement {
  const columns: readonly Column[] = [
    { value: value?.target_xyz, digits: 2, tone: "target" },
    { value: value?.frozen?.ball_xyz, digits: 2, tone: "ball" },
    { value: value?.policy_frozen?.racket_xyz, digits: 2, tone: "actual" },
    { value: value?.policy_frozen?.delta_xyz?.map((v) => v * 1000), digits: 0, tone: "delta" },
    { value: value?.ball_xyz, digits: 2, tone: "edge" },
  ];
  const rows = [
    ["X", t("live3d.axisX")], ["Y", t("live3d.axisY")], ["Z", t("live3d.axisZ")],
  ] as const;
  return (
    <table className="l3-card l3-numbers">
      <thead>
        <tr>
          <th className="unit">{t("numbers.unit")}</th>
          <th className="target" title={t("telemetry.targetXYZ")}>{t("live3d.legendTarget")}</th>
          <th className="ball" title={t("telemetry.planeXYZ")}>{t("numbers.plane")}</th>
          <th className="actual" title={t("telemetry.contactXYZ")}>{t("numbers.racket")}</th>
          <th className="delta" title={t("telemetry.delta")}>{t("numbers.delta")}</th>
          <th className="edge" title={t("telemetry.ballXYZ")}>{t("numbers.ball")}</th>
        </tr>
      </thead>
      <tbody>
        {rows.map(([axis, name], i) => (
          <tr key={axis}>
            <th scope="row">{name}<i>{axis}</i></th>
            {columns.map(({ value: xyz, digits, tone = "" }, c) => {
              const v = xyz?.length === 3 ? xyz[i] : undefined;
              const known = typeof v === "number" && Number.isFinite(v);
              return (
                <td key={c} className={known ? tone : `${tone} off`} title={known ? v.toFixed(digits === 2 ? 3 : 1) : undefined}>
                  {readable(v, digits)}
                </td>
              );
            })}
          </tr>
        ))}
      </tbody>
    </table>
  );
}
