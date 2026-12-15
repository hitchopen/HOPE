// A Setup choice the operator clicked and the robot has not read back yet. It is shown as "switching",
// never as selected: only /hope/field/status says what the robot really uses.
export type ChoiceKind = "policy" | "ball" | "mode" | "tilt";
export type PendingChoice = { kind: ChoiceKind; value: string };
export type ConfirmedChoices = Partial<Record<ChoiceKind, string>>;

// The status topic follows an accepted command within a second; after this the marker is dropped anyway.
export const CHOICE_READBACK_MS = 3_000;

// How long to wait for the robot's reply. A Setup choice normally takes 1 to 2 s; a CSV upload, a recording
// switch or a mocap reconnect may take much longer.
const CHOICE_OPERATIONS = new Set(["set_policy_model", "set_ball_model", "set_mode", "set_base_tilt"]);
export function fieldReplyLimitMs(operation: string): number {
  return CHOICE_OPERATIONS.has(operation) ? 15_000 : 90_000;
}

export function choiceConfirmed(pending: PendingChoice, confirmed: ConfirmedChoices): boolean {
  return confirmed[pending.kind] === pending.value;
}

export function isPendingChoice(pending: PendingChoice | undefined, kind: ChoiceKind, value: string): boolean {
  return pending?.kind === kind && pending.value === value;
}
