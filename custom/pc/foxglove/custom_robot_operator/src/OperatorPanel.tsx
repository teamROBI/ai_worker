import type { PanelExtensionContext } from "@foxglove/extension";
import { useCallback, useEffect, useRef, useState, type KeyboardEvent as ReactKeyboardEvent, type PointerEvent as ReactPointerEvent, type ReactElement } from "react";
import { createRoot } from "react-dom/client";
import { flushSync } from "react-dom";

const COMMAND_TOPIC = "/custom_robot_manager/operator_command";
const STATE_TOPIC = "/custom_robot_manager/operator_state";
const RESULT_TOPIC = "/custom_robot_manager/operator_result";
const FEEDBACK_TIMEOUT_MS = 1500;
const CONTROL_RATE_MS = 50;

type Joint = {
  name: string;
  position: number | null;
  lower: number;
  upper: number;
  unit: "rad" | "m";
  available: boolean;
};

type OperatorState = {
  stamp: number;
  profile: string | null;
  follower_running: boolean;
  leader_running: boolean;
  joint_feedback_fresh: boolean;
  joint_feedback_age: number | null;
  joint_count: number;
  control_owner: string | null;
  lease_remaining: number;
  cartesian_ready: boolean;
  cartesian_status: string;
  joints: Joint[];
  cameras: Record<string, boolean>;
  lidars: Record<string, boolean>;
  batteries: Record<string, { percentage: number | null; charge_status: string | null; fresh: boolean }>;
};

type OperatorResult = { request_id?: string | null; ok: boolean; result?: unknown; error?: string | null };
type RequestBody = Record<string, unknown> & { op: string };
type PendingRequest = { resolve: (value: unknown) => void; reject: (reason: Error) => void; timeout: number };
type GamepadLayout = {
  leftX: number; leftY: number; rightX: number; rightY: number;
  leftTriggerAxis: number | null; rightTriggerAxis: number | null;
  leftBumper: number; rightBumper: number;
  dpadUp: number; dpadDown: number; dpadLeft: number; dpadRight: number;
  name: string;
};
type PadSnapshot = { name: string; mapping: string; leftX: number; leftY: number; rightX: number; rightY: number; lb: boolean; rb: boolean; lt: number; rt: number };
type Preset = { name: string; profile: string; positions: Record<string, number> };
type LiveConnectionMetadata = { connection?: { host?: string } };

const CSS = `
  * { box-sizing: border-box; }
  .cro { color: #e9eef5; background: #171b20; font: 12px/1.35 Inter, system-ui, sans-serif; height: 100%; min-height: 0; overflow: auto; padding: 12px; }
  .cro button, .cro input, .cro select { font: inherit; }
  .cro button { background: #1678bd; color: #fff; border: 1px solid #278ed2; border-radius: 5px; padding: 7px 11px; cursor: pointer; font-weight: 650; }
  .cro button:hover:not(:disabled) { background: #238bd0; }
  .cro button:disabled { opacity: .45; cursor: not-allowed; }
  .cro button.secondary { background: #30363e; border-color: #49515d; }
  .cro button.danger { color: #ff9d93; background: #351e20; border-color: #75403c; }
  .cro input, .cro select { color: #edf2f7; background: #111519; border: 1px solid #414b57; border-radius: 4px; min-width: 0; padding: 6px 7px; }
  .cro input[type=range] { padding: 0; accent-color: #2495df; width: 100%; }
  .cro-header { display: flex; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: 9px; }
  .cro-title { font-size: 17px; font-weight: 730; letter-spacing: .01em; }
  .cro-subtitle, .cro-muted { color: #9aa8b8; }
  .cro-statusline { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  .cro-pill { border: 1px solid #46515d; color: #b9c5d2; background: #272d34; border-radius: 99px; padding: 3px 8px; white-space: nowrap; }
  .cro-pill.good { background: #163329; color: #72e0ad; border-color: #236749; }
  .cro-pill.bad { background: #392020; color: #ff8f84; border-color: #74423d; }
  .cro-toolbar { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; margin-bottom: 9px; }
  .cro-toolbar label { display: inline-flex; gap: 6px; align-items: center; color: #afbac6; }
  .cro-toolbar select { min-width: 170px; }
  .cro-banner { padding: 7px 9px; border-radius: 5px; color: #f4d999; background: #30291b; border: 1px solid #69542c; margin: 5px 0 9px; }
  .cro-banner.error { color: #ffaba2; background: #331e20; border-color: #71403c; }
  .cro-layout { display: grid; grid-template-columns: minmax(0, 2.2fr) minmax(235px, .8fr); gap: 10px; align-items: start; }
  .cro-card { border: 1px solid #353e48; background: #20252b; border-radius: 7px; padding: 9px; min-width: 0; }
  .cro-card h3 { font-size: 13px; margin: 0 0 7px; }
  .cro-section-title { color: #8297ad; font-size: 9px; font-weight: 800; text-transform: uppercase; letter-spacing: .12em; margin: 8px 0 5px; }
  .cro-preset-row { display: grid; grid-template-columns: minmax(130px, 1fr) minmax(150px, 1.2fr) auto auto; gap: 6px; align-items: center; margin-bottom: 8px; }
  .cro-joint-grid { display: grid; grid-template-columns: repeat(2, minmax(260px, 1fr)); gap: 7px; }
  .cro-joint-group { border: 1px solid #363f49; border-radius: 5px; padding: 6px 7px; min-width: 0; }
  .cro-joint-group h4 { color: #cdd8e4; margin: 0 0 4px; font-size: 11px; }
  .cro-joint-row { display: grid; grid-template-columns: 68px minmax(40px, 1fr) 48px 54px 54px auto; gap: 5px; align-items: center; min-height: 29px; border-top: 1px solid #303841; }
  .cro-joint-row:first-of-type { border-top: 0; }
  .cro-joint-name { overflow: hidden; text-overflow: ellipsis; white-space: nowrap; color: #b8c4d1; }
  .cro-joint-live { color: #90a1b1; font-variant-numeric: tabular-nums; text-align: right; white-space: nowrap; }
  .cro-joint-input { width: 100%; text-align: right; font-variant-numeric: tabular-nums; }
  .cro-joint-row button { padding: 4px 7px; font-size: 10px; }
  .cro-jog-buttons { display: grid; grid-template-columns: repeat(2, 26px); gap: 3px; }
  .cro-joint-row .cro-jog-button { padding: 3px; touch-action: none; user-select: none; }
  .cro-grippers { display: grid; grid-template-columns: repeat(2, minmax(180px, 1fr)); gap: 7px; margin-top: 7px; }
  .cro-gripper label { display: flex; justify-content: space-between; margin-bottom: 3px; }
  .cro-gripper-actions { display: flex; justify-content: space-between; align-items: center; gap: 8px; }
  .cro-drive { display: grid; grid-template-columns: 1fr 1fr; gap: 7px; }
  .cro-drive-direction { display: grid; grid-template-columns: repeat(3, 1fr); gap: 4px; justify-items: stretch; }
  .cro-drive-direction .spacer { visibility: hidden; }
  .cro-drive-direction button { min-height: 34px; padding: 5px; background: #2d3540; border-color: #495663; }
  .cro-drive-direction button.active { color: #fff; background: #1e81c4; border-color: #57afe9; }
  .cro-keycap { display: inline-block; padding: 1px 5px; border: 1px solid #53606e; border-radius: 3px; color: #d6e0e9; background: #15191e; font-size: 10px; }
  .cro-gamepad-help { display: grid; grid-template-columns: repeat(2, minmax(160px, 1fr)); gap: 6px; }
  .cro-help-item { border: 1px solid #343d47; border-radius: 5px; padding: 7px; color: #bdc9d5; }
  .cro-gyro-box { border: 1px solid #3a4652; border-radius: 5px; background: #191e23; padding: 8px; margin: 8px 0; }
  .cro-gyro-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; flex-wrap: wrap; }
  .cro-gyro-url { display: grid; grid-template-columns: minmax(180px, 1fr) auto; gap: 6px; align-items: center; margin-top: 7px; }
  .cro-health { display: grid; grid-template-columns: repeat(2, minmax(100px, 1fr)); gap: 5px; margin-top: 8px; }
  .cro-health-item { display: flex; align-items: center; justify-content: space-between; gap: 5px; color: #b7c3d0; border-bottom: 1px solid #313943; padding: 4px 0; }
  .cro-health-item b { font-size: 10px; }
  .cro-raw { color: #9eacbb; font: 10px ui-monospace, monospace; margin-top: 7px; }
  .cro-note { color: #8f9dac; font-size: 10px; margin-top: 7px; }
  @media (max-width: 950px) { .cro-layout { grid-template-columns: 1fr; } .cro-joint-grid { grid-template-columns: 1fr; } .cro-preset-row { grid-template-columns: 1fr 1fr; } }
`;

function parseStringMessage(event: { message?: unknown }): string | null {
  const message = event.message as { data?: unknown } | undefined;
  return typeof message?.data === "string" ? message.data : null;
}

function displayValue(joint: Joint, value: number): number {
  return joint.unit === "rad" ? (value * 180) / Math.PI : value * 1000;
}

function robotValue(joint: Joint, value: number): number {
  return joint.unit === "rad" ? (value * Math.PI) / 180 : value / 1000;
}

function displayBounds(joint: Joint): [number, number] {
  return [displayValue(joint, joint.lower), displayValue(joint, joint.upper)];
}

function displayPrecision(joint: Joint): number {
  return joint.unit === "rad" ? 1 : 0;
}

function formatJoint(joint: Joint, value: number | null): string {
  if (value === null || !Number.isFinite(value)) return "—";
  const shown = displayValue(joint, value);
  return `${shown.toFixed(displayPrecision(joint))}${joint.unit === "rad" ? "°" : " mm"}`;
}

function groupJoints(joints: Joint[], names: string[]): Joint[] {
  const available = new Map(joints.map((joint) => [joint.name, joint]));
  return names.map((name) => available.get(name)).filter((joint): joint is Joint => joint !== undefined);
}

function profileLabel(profile: string | null): string {
  switch (profile) {
    case "sg2": return "SG2";
    case "sh5": return "SH5";
    case "sg2l_sh5r": return "SG2 left · SH5 right";
    default: return profile || "Waiting for robot profile";
  }
}

function handLabel(side: "left" | "right", joints: Joint[]): string {
  const prefix = side === "left" ? "l" : "r";
  const sideName = side === "left" ? "Left" : "Right";
  if (joints.some((joint) => joint.name === `gripper_${prefix}_joint1`)) return `${sideName} · 2F gripper`;
  if (joints.some((joint) => joint.name === `finger_${prefix}_joint1`)) return `${sideName} · SH5 hand`;
  return `${sideName} · hand unavailable`;
}

function jointGroups(joints: Joint[]): Array<{ title: string; joints: Joint[] }> {
  return [
    { title: "Left arm", joints: groupJoints(joints, Array.from({ length: 7 }, (_, i) => `arm_l_joint${i + 1}`)) },
    { title: "Right arm", joints: groupJoints(joints, Array.from({ length: 7 }, (_, i) => `arm_r_joint${i + 1}`)) },
    { title: "Head", joints: groupJoints(joints, ["head_joint1", "head_joint2"]) },
    { title: "Lift", joints: groupJoints(joints, ["lift_joint"]) },
  ].filter((group) => group.joints.length > 0);
}

function adjustedAxis(value: number, deadzone = 0.14): number {
  if (!Number.isFinite(value) || Math.abs(value) <= deadzone) return 0;
  return Math.sign(value) * (Math.abs(value) - deadzone) / (1 - deadzone);
}

function shapedAxis(value: number): number {
  const adjusted = adjustedAxis(value);
  return Math.sign(adjusted) * Math.pow(Math.abs(adjusted), 1.45);
}

function shapedVector(xValue: number, yValue: number): { x: number; y: number } {
  const x = Number.isFinite(xValue) ? xValue : 0;
  const y = Number.isFinite(yValue) ? yValue : 0;
  const magnitude = Math.hypot(x, y);
  const deadzone = 0.14;
  if (magnitude <= deadzone) return { x: 0, y: 0 };
  const adjusted = Math.pow((Math.min(1, magnitude) - deadzone) / (1 - deadzone), 1.45);
  return { x: (x / magnitude) * adjusted, y: (y / magnitude) * adjusted };
}

function gamepadLayout(pad: Gamepad, selected: string): GamepadLayout {
  if (selected === "sdl") {
    return { leftX: 0, leftY: 1, rightX: 2, rightY: 3, leftTriggerAxis: 4, rightTriggerAxis: 5, leftBumper: 4, rightBumper: 5, dpadUp: 11, dpadDown: 12, dpadLeft: 13, dpadRight: 14, name: "Raw SDL six-axis" };
  }
  if (selected === "ally-xinput" || (selected === "auto" && pad.mapping !== "standard" && pad.axes.length >= 6)) {
    return { leftX: 0, leftY: 1, rightX: 3, rightY: 4, leftTriggerAxis: 2, rightTriggerAxis: 5, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, name: "ROG Ally raw six-axis" };
  }
  return { leftX: 0, leftY: 1, rightX: 2, rightY: 3, leftTriggerAxis: null, rightTriggerAxis: null, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, name: "Standard Xbox" };
}

function buttonPressed(pad: Gamepad, index: number): boolean {
  const button = pad.buttons[index];
  return Boolean(button && (button.pressed || button.value > 0.5));
}

function triggerValue(pad: Gamepad, axisIndex: number | null, buttonIndex: number): number {
  if (axisIndex === null || axisIndex >= pad.axes.length) return Math.max(0, Math.min(1, pad.buttons[buttonIndex]?.value ?? 0));
  const raw = pad.axes[axisIndex] ?? Number.NaN;
  if (!Number.isFinite(raw)) return Math.max(0, Math.min(1, pad.buttons[buttonIndex]?.value ?? 0));
  const normalized = Math.max(0, Math.min(1, (raw + 1) / 2));
  return normalized <= 0.05 ? 0 : (normalized - 0.05) / 0.95;
}

function initialPresets(profile: string | null): Preset[] {
  try {
    const saved = JSON.parse(localStorage.getItem(`custom-robot-operator-presets:${profile ?? "unknown"}`) ?? "[]");
    return Array.isArray(saved) ? saved.filter((item) => item && typeof item.name === "string" && item.positions) : [];
  } catch {
    return [];
  }
}

function OperatorPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [robotState, setRobotState] = useState<OperatorState | null>(null);
  const [feedAt, setFeedAt] = useState(0);
  const [connection, setConnection] = useState({ connected: false, publish: false });
  const [mode, setMode] = useState<"browser" | "gamepad">("browser");
  const [armed, setArmed] = useState(false);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const [notice, setNotice] = useState("");
  const [targets, setTargets] = useState<Record<string, number>>({});
  const [grippers, setGrippers] = useState({ left: 0, right: 0 });
  const [jogStep, setJogStep] = useState(0.5);
  const [motionSpeed, setMotionSpeed] = useState(0.5);
  const [presetName, setPresetName] = useState("");
  const [presets, setPresets] = useState<Preset[]>(initialPresets(null));
  const [selectedPreset, setSelectedPreset] = useState("");
  const [layoutName, setLayoutName] = useState("auto");
  const [padSnapshot, setPadSnapshot] = useState<PadSnapshot | null>(null);
  const [pressedKeys, setPressedKeys] = useState<string[]>([]);
  const [managerUrl, setManagerUrl] = useState(() => {
    try { return localStorage.getItem("custom-robot-operator-manager-url") ?? ""; } catch { return ""; }
  });
  const [gyroEnabled, setGyroEnabled] = useState(false);
  const [gyroStatus, setGyroStatus] = useState("Off");

  const contextRef = useRef(context);
  const managerUrlRef = useRef("");
  const gyroEnabledRef = useRef(false);
  const gyroStreamRef = useRef<EventSource | null>(null);
  const gyroConnectedRef = useRef(false);
  const gyroLastTimestampRef = useRef<number | null>(null);
  const gyroDeltaRef = useRef({ roll: 0, pitch: 0, yaw: 0 });
  const pending = useRef(new Map<string, PendingRequest>());
  const requestCounter = useRef(0);
  const jointJogTimersRef = useRef(new Map<string, number>());
  const jointJogInFlightRef = useRef(new Set<string>());
  const armedRef = useRef(false);
  const leaseSeenRef = useRef(false);
  const modeRef = useRef(mode);
  const robotStateRef = useRef(robotState);
  const feedAtRef = useRef(0);
  const pressedKeysRef = useRef(new Set<string>());
  const activeArmRef = useRef<string | null>(null);
  const cartesianReadyRef = useRef<string | null>(null);
  const cartesianBusyRef = useRef(false);
  const lastCartesianAtRef = useRef(0);
  const lastRawUiAtRef = useRef(0);
  const lastGripRef = useRef({ left: -1, right: -1 });
  const gamepadGripLockedRef = useRef(false);
  const cartesianFailedArmRef = useRef<string | null>(null);
  const controlErrorRef = useRef("");

  const closeGyroStream = useCallback((message = "Off") => {
    gyroStreamRef.current?.close();
    gyroStreamRef.current = null;
    gyroConnectedRef.current = false;
    gyroLastTimestampRef.current = null;
    gyroDeltaRef.current = { roll: 0, pitch: 0, yaw: 0 };
    setGyroStatus(message);
  }, []);

  const openGyroStream = useCallback(() => {
    if (gyroStreamRef.current || !gyroEnabledRef.current) return;
    const base = managerUrlRef.current.replace(/\/+$/, "");
    if (!base) {
      setGyroStatus("Enter the robot manager URL first.");
      return;
    }
    try {
      const url = new URL(/^https?:\/\//i.test(base) ? base : `https://${base}`);
      if (url.protocol !== "https:") throw new Error("The robot manager gyro stream requires HTTPS.");
      if (!url.port) url.port = "8443";
      url.pathname = "/api/gyro/stream";
      url.search = "";
      const stream = new EventSource(url.toString());
      gyroStreamRef.current = stream;
      gyroLastTimestampRef.current = null;
      gyroDeltaRef.current = { roll: 0, pitch: 0, yaw: 0 };
      setGyroStatus("Connecting to the Ally bridge…");
      stream.onmessage = (event) => {
        if (gyroStreamRef.current !== stream) return;
        try {
          const sample = JSON.parse(event.data) as {
            connected?: boolean;
            message?: string;
            timestamp_us?: number;
            gyro_dps?: number[];
          };
          if (!sample.connected || !Array.isArray(sample.gyro_dps) || sample.gyro_dps.length !== 3) {
            gyroConnectedRef.current = false;
            gyroLastTimestampRef.current = null;
            gyroDeltaRef.current = { roll: 0, pitch: 0, yaw: 0 };
            setGyroStatus(sample.message || "Waiting for the Ally IIO gyro bridge on UDP 26761.");
            return;
          }
          const timestampUs = Number(sample.timestamp_us);
          const rawDps = sample.gyro_dps.map(Number);
          if (!Number.isFinite(timestampUs) || rawDps.some((value) => !Number.isFinite(value))) return;

          // Keep the same Ally-to-robot RPY mapping and sign convention already
          // tested in the Custom Robot Manager Controls page.
          const allyX = rawDps[0];
          const allyY = rawDps[1];
          const allyZ = rawDps[2];
          if (allyX === undefined || allyY === undefined || allyZ === undefined) return;
          const rates = [allyY, allyX, -allyZ].map((value) => (value * Math.PI) / 180) as [number, number, number];
          const previousTimestamp = gyroLastTimestampRef.current;
          if (previousTimestamp !== null && timestampUs > previousTimestamp) {
            const dt = Math.max(0, Math.min(0.04, (timestampUs - previousTimestamp) / 1_000_000));
            const addRate = (rate: number) => Math.abs(rate) < 0.02 ? 0 : rate * dt * 0.4;
            gyroDeltaRef.current = {
              roll: Math.max(-0.08, Math.min(0.08, gyroDeltaRef.current.roll + addRate(rates[0]))),
              pitch: Math.max(-0.08, Math.min(0.08, gyroDeltaRef.current.pitch + addRate(rates[1]))),
              yaw: Math.max(-0.08, Math.min(0.08, gyroDeltaRef.current.yaw + addRate(rates[2]))),
            };
          }
          gyroLastTimestampRef.current = timestampUs;
          gyroConnectedRef.current = true;
          setGyroStatus("Connected · direct Ally gyro input active");
        } catch {
          setGyroStatus("The Ally gyro stream sent unreadable data.");
        }
      };
      stream.onerror = () => {
        if (gyroStreamRef.current !== stream) return;
        gyroConnectedRef.current = false;
        gyroLastTimestampRef.current = null;
        gyroDeltaRef.current = { roll: 0, pitch: 0, yaw: 0 };
        setGyroStatus("Cannot reach gyro stream. Check the robot manager URL, HTTPS certificate, and Ally bridge.");
      };
    } catch (streamError) {
      setGyroStatus(streamError instanceof Error ? streamError.message : String(streamError));
    }
  }, []);

  const fire = useCallback((body: RequestBody) => {
    try {
      if (!contextRef.current.publish) throw new Error("The active Foxglove connection does not support publishing.");
      contextRef.current.publish(COMMAND_TOPIC, { data: JSON.stringify(body) });
      return true;
    } catch (sendError) {
      setError(sendError instanceof Error ? sendError.message : String(sendError));
      return false;
    }
  }, []);

  const request = useCallback((body: RequestBody, timeoutMs = 5000): Promise<unknown> => {
    const requestId = `op-${Date.now()}-${++requestCounter.current}`;
    return new Promise((resolve, reject) => {
      const timeout = window.setTimeout(() => {
        pending.current.delete(requestId);
        reject(new Error("No response from the robot manager. Check the Foxglove connection and ROS health."));
      }, timeoutMs);
      pending.current.set(requestId, { resolve, reject, timeout });
      if (!fire({ ...body, request_id: requestId })) {
        window.clearTimeout(timeout);
        pending.current.delete(requestId);
        reject(new Error("Could not publish to the custom robot manager."));
        return;
      }
    });
  }, [fire]);

  const stopJointJog = useCallback((jointName: string) => {
    const timer = jointJogTimersRef.current.get(jointName);
    if (timer !== undefined) window.clearInterval(timer);
    jointJogTimersRef.current.delete(jointName);
  }, []);

  const stopAllJointJogs = useCallback(() => {
    for (const timer of jointJogTimersRef.current.values()) window.clearInterval(timer);
    jointJogTimersRef.current.clear();
  }, []);

  const sendJointJog = useCallback(async (joint: Joint, direction: -1 | 1) => {
    if (!armedRef.current || modeRef.current !== "browser" || Date.now() - feedAtRef.current > FEEDBACK_TIMEOUT_MS) {
      stopJointJog(joint.name);
      return;
    }
    if (jointJogInFlightRef.current.has(joint.name)) return;
    jointJogInFlightRef.current.add(joint.name);
    const increment = (joint.unit === "m" ? jogStep / 1000 : (jogStep * Math.PI) / 180) * motionSpeed;
    try {
      await request({ op: "jog_joint", joint: joint.name, direction, increment, duration: 0.18 }, 3000);
      setError("");
    } catch (jogError) {
      setError(jogError instanceof Error ? jogError.message : String(jogError));
    } finally {
      jointJogInFlightRef.current.delete(joint.name);
    }
  }, [jogStep, motionSpeed, request, stopJointJog]);

  const stopRobotControl = useCallback(async (message = "Motion control stopped.") => {
    stopAllJointJogs();
    fire({ op: "base", x: 0, y: 0, yaw: 0, lift_axis: 0, head_pitch_axis: 0, head_yaw_axis: 0 });
    if (activeArmRef.current) fire({ op: "cartesian_release" });
    closeGyroStream();
    activeArmRef.current = null;
    cartesianReadyRef.current = null;
    armedRef.current = false;
    leaseSeenRef.current = false;
    setArmed(false);
    setBusy(false);
    try {
      await request({ op: "stop_control" }, 2500);
      setNotice(message);
    } catch (stopError) {
      setNotice(stopError instanceof Error ? `${message} The manager lease will expire automatically.` : message);
    }
  }, [closeGyroStream, fire, request, stopAllJointJogs]);

  useEffect(() => {
    modeRef.current = mode;
  }, [mode]);

  useEffect(() => {
    robotStateRef.current = robotState;
  }, [robotState]);

  useEffect(() => {
    armedRef.current = armed;
  }, [armed]);

  useEffect(() => {
    context.setDefaultPanelTitle("Robot Operator");
    context.subscribe([{ topic: STATE_TOPIC }, { topic: RESULT_TOPIC }]);
    context.watch("currentFrame");
    // `connection` is available in newer Foxglove runtimes but not in the
    // version of @foxglove/extension currently pinned by this project.
    try {
      (context as unknown as { watch(field: string): void }).watch("connection");
    } catch { /* Older Foxglove versions may not recognize this render field. */ }
    try {
      context.advertise?.(COMMAND_TOPIC, "std_msgs/msg/String");
      setConnection({ connected: false, publish: Boolean(context.publish && context.advertise) });
    } catch {
      setConnection({ connected: false, publish: false });
    }

    const previousRender = context.onRender;
    context.onRender = (renderState, done) => {
      try {
        // Newer Foxglove Desktop versions include connection metadata at runtime;
        // the SDK version pinned by this project does not yet type that field.
        const host = (renderState as typeof renderState & LiveConnectionMetadata).connection?.host;
        if (host && !managerUrlRef.current) {
          const inferred = `https://${host}:8443`;
          managerUrlRef.current = inferred;
          setManagerUrl(inferred);
        }
        let nextState: OperatorState | null = null;
        let gotState = false;
        const resolved: Array<{ pending: PendingRequest; result: OperatorResult }> = [];
        for (const event of renderState.currentFrame ?? []) {
          const encoded = parseStringMessage(event);
          if (!encoded) continue;
          if (event.topic === STATE_TOPIC) {
            try {
              nextState = JSON.parse(encoded) as OperatorState;
              gotState = true;
            } catch {
              setError("The robot manager published unreadable operator state.");
            }
          } else if (event.topic === RESULT_TOPIC) {
            try {
              const result = JSON.parse(encoded) as OperatorResult;
              const waiting = result.request_id ? pending.current.get(result.request_id) : undefined;
              if (waiting && result.request_id) {
                pending.current.delete(result.request_id);
                window.clearTimeout(waiting.timeout);
                resolved.push({ pending: waiting, result });
              }
            } catch {
              setError("The robot manager published an unreadable command response.");
            }
          }
        }
        flushSync(() => {
          if (gotState && nextState) {
            setRobotState(nextState);
            feedAtRef.current = Date.now();
            setFeedAt(feedAtRef.current);
            setConnection({ connected: true, publish: Boolean(context.publish && context.advertise) });
            setPresets(initialPresets(nextState.profile));
            if (nextState.control_owner === "foxglove") {
              leaseSeenRef.current = true;
            } else if (armedRef.current && leaseSeenRef.current) {
              leaseSeenRef.current = false;
              armedRef.current = false;
              setArmed(false);
              activeArmRef.current = null;
              cartesianReadyRef.current = null;
              closeGyroStream("Control lease ended");
              closeGyroStream("Arm control released");
              stopAllJointJogs();
              setNotice("The robot control lease ended; enable controls again.");
            }
          }
          for (const { pending: waiter, result } of resolved) {
            if (result.ok) waiter.resolve(result.result);
            else waiter.reject(new Error(result.error || "Robot manager rejected the command."));
          }
        });
      } finally {
        done();
      }
    };

    return () => {
      context.onRender = previousRender;
      stopAllJointJogs();
      closeGyroStream("Panel closed");
      fire({ op: "base", x: 0, y: 0, yaw: 0, lift_axis: 0, head_pitch_axis: 0, head_yaw_axis: 0 });
      fire({ op: "stop_control" });
      for (const waiting of pending.current.values()) {
        window.clearTimeout(waiting.timeout);
        waiting.reject(new Error("Operator panel closed."));
      }
      pending.current.clear();
      context.unadvertise?.(COMMAND_TOPIC);
    };
  }, [closeGyroStream, context, fire, stopAllJointJogs]);

  useEffect(() => {
    managerUrlRef.current = managerUrl.trim().replace(/\/+$/, "");
    try {
      if (managerUrlRef.current) localStorage.setItem("custom-robot-operator-manager-url", managerUrlRef.current);
    } catch { /* Storage may be disabled in the Foxglove environment. */ }
  }, [managerUrl]);

  useEffect(() => {
    gyroEnabledRef.current = gyroEnabled;
    if (!gyroEnabled) closeGyroStream("Off");
    else if (activeArmRef.current && cartesianReadyRef.current === activeArmRef.current && armedRef.current) openGyroStream();
  }, [closeGyroStream, gyroEnabled, openGyroStream]);

  useEffect(() => {
    if (!robotState) return;
    const entries: Record<string, number> = {};
    for (const joint of robotState.joints) {
      entries[joint.name] = targets[joint.name] ?? (joint.position === null ? 0 : displayValue(joint, joint.position));
    }
    setTargets(entries);
    setPresets(initialPresets(robotState.profile));
  // Robot-description limits are stable for a selected profile; preserve in-progress target edits between state frames.
  // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [robotState?.profile, robotState?.joint_count]);

  useEffect(() => {
    let latestStateAt = feedAt;
    const interval = window.setInterval(() => {
      const current = robotStateRef.current;
      const age = latestStateAt ? Date.now() - latestStateAt : Number.POSITIVE_INFINITY;
      if (feedAtRef.current !== latestStateAt) latestStateAt = feedAtRef.current;
      if (age > FEEDBACK_TIMEOUT_MS) {
        setConnection((value) => value.connected ? { ...value, connected: false } : value);
        if (armedRef.current) void stopRobotControl("Robot state feed lost; controls disarmed.");
        else closeGyroStream("Robot state feed lost");
      } else if (current && armedRef.current && leaseSeenRef.current && current.control_owner !== "foxglove" && current.lease_remaining <= 0) {
        leaseSeenRef.current = false;
        armedRef.current = false;
        setArmed(false);
        activeArmRef.current = null;
        cartesianReadyRef.current = null;
        setNotice("The robot control lease ended; enable controls again.");
      }
    }, 300);
    return () => window.clearInterval(interval);
  }, [closeGyroStream, feedAt, stopRobotControl]);

  useEffect(() => {
    const keyName = (event: KeyboardEvent) => event.key.toLowerCase();
    const typingTarget = (target: EventTarget | null) => {
      const element = target as HTMLElement | null;
      return Boolean(element?.closest("input, textarea, select, [contenteditable=true]"));
    };
    const update = () => setPressedKeys(Array.from(pressedKeysRef.current));
    const onDown = (event: KeyboardEvent) => {
      if (modeRef.current !== "browser" || !armedRef.current || typingTarget(event.target)) return;
      const key = keyName(event);
      if (!["arrowup", "arrowdown", "arrowleft", "arrowright", "a", "d"].includes(key)) return;
      event.preventDefault();
      pressedKeysRef.current.add(key);
      update();
    };
    const sendBase = () => {
      if (modeRef.current !== "browser" || !armedRef.current) return;
      const keys = pressedKeysRef.current;
      const x = (keys.has("arrowup") ? 1 : 0) - (keys.has("arrowdown") ? 1 : 0);
      const y = (keys.has("arrowleft") ? 1 : 0) - (keys.has("arrowright") ? 1 : 0);
      const yaw = (keys.has("a") ? 1 : 0) - (keys.has("d") ? 1 : 0);
      fire({ op: "base", x: x * 0.18, y: y * 0.18, yaw: yaw * 0.3 });
    };
    const onUp = (event: KeyboardEvent) => {
      const key = keyName(event);
      if (!pressedKeysRef.current.delete(key)) return;
      update();
      sendBase();
      if (pressedKeysRef.current.size === 0) fire({ op: "base", x: 0, y: 0, yaw: 0 });
    };
    const clearKeys = () => {
      if (!pressedKeysRef.current.size) return;
      pressedKeysRef.current.clear();
      update();
      fire({ op: "base", x: 0, y: 0, yaw: 0 });
    };
    const onFocusLost = () => {
      clearKeys();
      if (armedRef.current) void stopRobotControl("Window focus lost; controls disarmed.");
    };
    const onVisibility = () => { if (document.hidden) onFocusLost(); };
    const driveTimer = window.setInterval(() => {
      if (!armedRef.current || modeRef.current !== "browser") return;
      if (pressedKeysRef.current.size) sendBase();
      else fire({ op: "heartbeat" });
    }, 150);
    window.addEventListener("keydown", onDown);
    window.addEventListener("keyup", onUp);
    window.addEventListener("blur", onFocusLost);
    window.addEventListener("pagehide", onFocusLost);
    document.addEventListener("visibilitychange", onVisibility);
    return () => {
      window.clearInterval(driveTimer);
      window.removeEventListener("keydown", onDown);
      window.removeEventListener("keyup", onUp);
      window.removeEventListener("blur", onFocusLost);
      window.removeEventListener("pagehide", onFocusLost);
      document.removeEventListener("visibilitychange", onVisibility);
      clearKeys();
    };
  }, [fire, stopRobotControl]);

  useEffect(() => {
    let disposed = false;
    const poll = async () => {
      if (disposed || !navigator.getGamepads) return;
      const gamepads = Array.from(navigator.getGamepads());
      const pad = gamepads.find((candidate): candidate is Gamepad => Boolean(candidate?.connected));
      if (!pad) {
        setPadSnapshot(null);
        if (modeRef.current === "gamepad" && armedRef.current) void stopRobotControl("Gamepad disconnected; controls disarmed.");
        else closeGyroStream("Gamepad disconnected");
        return;
      }
      const layout = gamepadLayout(pad, layoutName);
      const left = shapedVector(pad.axes[layout.leftX] ?? 0, pad.axes[layout.leftY] ?? 0);
      const rightX = shapedAxis(pad.axes[layout.rightX] ?? 0);
      const rightY = shapedAxis(pad.axes[layout.rightY] ?? 0);
      const lb = buttonPressed(pad, layout.leftBumper);
      const rb = buttonPressed(pad, layout.rightBumper);
      const lt = triggerValue(pad, layout.leftTriggerAxis, 6);
      const rt = triggerValue(pad, layout.rightTriggerAxis, 7);
      const now = Date.now();
      if (now - lastRawUiAtRef.current >= 200) {
        lastRawUiAtRef.current = now;
        setPadSnapshot({ name: pad.id || "Gamepad", mapping: layout.name, leftX: left.x, leftY: left.y, rightX, rightY, lb, rb, lt, rt });
      }
      if (!armedRef.current || modeRef.current !== "gamepad" || document.hidden || !document.hasFocus()) return;

      if (lb && rb) {
        gamepadGripLockedRef.current = true;
        cartesianFailedArmRef.current = null;
        if (activeArmRef.current) fire({ op: "cartesian_release" });
        closeGyroStream("Release one bumper to select an arm");
        activeArmRef.current = null;
        cartesianReadyRef.current = null;
        fire({ op: "base", x: 0, y: 0, yaw: 0, lift_axis: 0, head_pitch_axis: 0, head_yaw_axis: 0 });
        return;
      }
      const selectedArm = lb ? "arm_l" : rb ? "arm_r" : null;

      if (selectedArm) {
        gamepadGripLockedRef.current = true;
        fire({ op: "base", x: 0, y: 0, yaw: 0, lift_axis: 0, head_pitch_axis: 0, head_yaw_axis: 0 });
        const currentState = robotStateRef.current;
        if (!currentState?.cartesian_ready) {
          if (activeArmRef.current) fire({ op: "cartesian_release" });
          closeGyroStream(currentState?.cartesian_status || "MoveIt Cartesian services are not ready.");
          activeArmRef.current = null;
          cartesianReadyRef.current = null;
          controlErrorRef.current = currentState?.cartesian_status || "MoveIt Cartesian services are not ready.";
          return;
        }
        if (cartesianFailedArmRef.current === selectedArm) return;
        if (activeArmRef.current !== selectedArm) {
          if (activeArmRef.current) fire({ op: "cartesian_release" });
          closeGyroStream("Syncing arm pose…");
          activeArmRef.current = selectedArm;
          cartesianReadyRef.current = null;
          cartesianBusyRef.current = true;
          setNotice(`Syncing ${selectedArm === "arm_l" ? "left" : "right"} end-effector pose…`);
          request({ op: "cartesian_sync", arm: selectedArm }, 7000)
            .then(() => {
              if (!armedRef.current || activeArmRef.current !== selectedArm) {
                fire({ op: "cartesian_release" });
                closeGyroStream("Arm control released");
                return;
              }
              cartesianReadyRef.current = selectedArm;
              controlErrorRef.current = "";
              setNotice(`${selectedArm === "arm_l" ? "Left" : "Right"} arm Cartesian control ready.`);
              if (gyroEnabledRef.current && armedRef.current && activeArmRef.current === selectedArm) openGyroStream();
            })
            .catch((syncError: unknown) => {
              controlErrorRef.current = syncError instanceof Error ? syncError.message : String(syncError);
              setError(controlErrorRef.current);
              closeGyroStream("Cartesian pose sync failed");
              cartesianFailedArmRef.current = selectedArm;
              activeArmRef.current = null;
            })
            .finally(() => { cartesianBusyRef.current = false; });
          return;
        }
        if (cartesianReadyRef.current !== selectedArm || cartesianBusyRef.current || now - lastCartesianAtRef.current < 100) return;
        const elapsed = Math.max(0.04, Math.min(0.12, (now - (lastCartesianAtRef.current || now - 100)) / 1000));
        const dx = -left.y * 0.02 * elapsed;
        const dy = -left.x * 0.02 * elapsed;
        const dz = -rightY * 0.02 * elapsed;
        const rotation = gyroConnectedRef.current ? gyroDeltaRef.current : { roll: 0, pitch: 0, yaw: 0 };
        if (Math.max(Math.abs(dx), Math.abs(dy), Math.abs(dz), Math.abs(rotation.roll), Math.abs(rotation.pitch), Math.abs(rotation.yaw)) < 0.00001) return;
        cartesianBusyRef.current = true;
        lastCartesianAtRef.current = now;
        const movement = { ...rotation };
        gyroDeltaRef.current = { roll: 0, pitch: 0, yaw: 0 };
        request({ op: "cartesian_jog", arm: selectedArm, dx, dy, dz, droll: movement.roll, dpitch: movement.pitch, dyaw: movement.yaw }, 3500)
          .catch((jogError: unknown) => {
            controlErrorRef.current = jogError instanceof Error ? jogError.message : String(jogError);
            setError(controlErrorRef.current);
          })
          .finally(() => { cartesianBusyRef.current = false; });
        return;
      }

      if (activeArmRef.current) {
        fire({ op: "cartesian_release" });
        activeArmRef.current = null;
        cartesianReadyRef.current = null;
      }
      closeGyroStream("Hold LB or RB to select an arm");
      cartesianFailedArmRef.current = null;

      const headPitch = buttonPressed(pad, layout.dpadUp) === buttonPressed(pad, layout.dpadDown)
        ? 0 : (buttonPressed(pad, layout.dpadUp) ? -1 : 1);
      const headYaw = buttonPressed(pad, layout.dpadLeft) === buttonPressed(pad, layout.dpadRight)
        ? 0 : (buttonPressed(pad, layout.dpadLeft) ? 1 : -1);
      fire({
        op: "base",
        x: -left.y * 0.3,
        y: -left.x * 0.3,
        yaw: -rightX * 0.6,
        lift_axis: -rightY,
        head_pitch_axis: headPitch,
        head_yaw_axis: headYaw,
      });

      for (const [side, trigger] of [["left", lt], ["right", rt]] as const) {
        const nextPercent = Math.round(trigger * 100);
        const previousPercent = lastGripRef.current[side];
        if (gamepadGripLockedRef.current) {
          if (lt < 0.03 && rt < 0.03) {
            gamepadGripLockedRef.current = false;
            lastGripRef.current = { left: 0, right: 0 };
          }
          continue;
        }
        if (Math.abs(nextPercent - previousPercent) >= 4 || (previousPercent < 0 && nextPercent > 2)) {
          lastGripRef.current[side] = nextPercent;
          fire({ op: "gripper", side, percent: nextPercent });
        }
      }
    };

    const timer = window.setInterval(() => { void poll(); }, CONTROL_RATE_MS);
    const onGamepadConnected = () => { void poll(); };
    const onGamepadDisconnected = () => {
      if (modeRef.current === "gamepad" && armedRef.current) void stopRobotControl("Gamepad disconnected; controls disarmed.");
    };
    window.addEventListener("gamepadconnected", onGamepadConnected);
    window.addEventListener("gamepaddisconnected", onGamepadDisconnected);
    return () => {
      disposed = true;
      window.clearInterval(timer);
      window.removeEventListener("gamepadconnected", onGamepadConnected);
      window.removeEventListener("gamepaddisconnected", onGamepadDisconnected);
      if (activeArmRef.current) fire({ op: "cartesian_release" });
      closeGyroStream("Gamepad control stopped");
      activeArmRef.current = null;
      cartesianReadyRef.current = null;
    };
  }, [closeGyroStream, fire, layoutName, openGyroStream, request, stopRobotControl]);

  const readyForEnable = Boolean(robotState?.follower_running && !robotState.leader_running && robotState.joint_feedback_fresh);
  const cartesianSupported = robotState?.profile === "sg2" || robotState?.profile === "sg2l_sh5r";
  const live = Boolean(feedAt && Date.now() - feedAt < FEEDBACK_TIMEOUT_MS);
  const profile = profileLabel(robotState?.profile ?? null);
  const groups = jointGroups(robotState?.joints ?? []);
  const sensorHealthItems: Array<[string, boolean | undefined]> = [
    ["Left wrist camera", robotState?.cameras.left],
    ["Head camera", robotState?.cameras.head],
    ["Right wrist camera", robotState?.cameras.right],
    ["Left lidar", robotState?.lidars.left],
    ["Right lidar", robotState?.lidars.right],
    ["Merged scan", robotState?.lidars.merged],
    ["Point cloud", robotState?.lidars.cloud],
  ];
  const gripperAvailable = (side: "left" | "right") => Boolean(robotState?.joints.some((joint) =>
    side === "left" ? joint.name === "gripper_l_joint1" || joint.name === "finger_l_joint1" : joint.name === "gripper_r_joint1" || joint.name === "finger_r_joint1",
  ));

  async function enableControl() {
    setError("");
    setNotice("Checking follower, LG2 leader, and live joint feedback…");
    setBusy(true);
    try {
      await request({ op: "enable_control" });
      leaseSeenRef.current = false;
      armedRef.current = true;
      setArmed(true);
      setNotice(mode === "browser" ? "Controls enabled. Hold the base keys to move." : "Controls enabled. Gamepad input is live.");
    } catch (enableError) {
      setError(enableError instanceof Error ? enableError.message : String(enableError));
      setNotice("");
    } finally {
      setBusy(false);
    }
  }

  function durationForTargets(positions: Record<string, number>): number {
    const joints = robotState?.joints ?? [];
    const jointsByName = new Map(joints.map((joint) => [joint.name, joint]));
    let seconds = 0;
    for (const [name, target] of Object.entries(positions)) {
      const joint = jointsByName.get(name);
      if (!joint || joint.position === null || !Number.isFinite(target)) continue;
      const speed = joint.unit === "m" ? 0.04 : (name.startsWith("finger_") ? 0.55 : 0.35);
      seconds = Math.max(seconds, Math.abs(target - joint.position) / (speed * motionSpeed));
    }
    return Math.max(0.5, Math.min(30, seconds || 0.5));
  }

  async function commandJointTarget(joint: Joint, shown: number) {
    if (shown === undefined || !Number.isFinite(shown)) return;
    const [lower, upper] = displayBounds(joint);
    const bounded = Math.max(lower, Math.min(upper, shown));
    const position = robotValue(joint, bounded);
    setTargets((value) => ({ ...value, [joint.name]: bounded }));
    setError("");
    try {
      await request({ op: "command_joints", positions: { [joint.name]: position }, duration: durationForTargets({ [joint.name]: position }) });
      setNotice(`${joint.name} target sent.`);
    } catch (setErrorValue) {
      setError(setErrorValue instanceof Error ? setErrorValue.message : String(setErrorValue));
    }
  }

  async function setJointTarget(joint: Joint) {
    const shown = targets[joint.name];
    if (shown !== undefined) await commandJointTarget(joint, shown);
  }

  function beginJointSliderChange(event: ReactPointerEvent<HTMLInputElement>) {
    event.currentTarget.dataset.pointerStartValue = event.currentTarget.value;
  }

  function finishJointSliderChange(joint: Joint, event: ReactPointerEvent<HTMLInputElement>) {
    const slider = event.currentTarget;
    const startValue = slider.dataset.pointerStartValue;
    delete slider.dataset.pointerStartValue;
    if (startValue !== undefined && Number(startValue) !== Number(slider.value)) {
      void commandJointTarget(joint, Number(slider.value));
    }
  }

  function beginJointKeyboardChange(event: ReactKeyboardEvent<HTMLInputElement>) {
    if (["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "PageUp", "PageDown", "Home", "End"].includes(event.key) && event.currentTarget.dataset.keyStartValue === undefined) {
      event.currentTarget.dataset.keyStartValue = event.currentTarget.value;
    }
  }

  function finishJointKeyboardChange(joint: Joint, event: ReactKeyboardEvent<HTMLInputElement>) {
    const slider = event.currentTarget;
    const startValue = slider.dataset.keyStartValue;
    delete slider.dataset.keyStartValue;
    if (startValue !== undefined && Number(startValue) !== Number(slider.value)) {
      void commandJointTarget(joint, Number(slider.value));
    }
  }

  function beginJointJog(joint: Joint, direction: -1 | 1, event: ReactPointerEvent<HTMLButtonElement>) {
    if (event.button > 0 || !armedRef.current || modeRef.current !== "browser" || Date.now() - feedAtRef.current > FEEDBACK_TIMEOUT_MS) return;
    event.preventDefault();
    try { event.currentTarget.setPointerCapture(event.pointerId); } catch { /* Pointer capture is optional in embedded panels. */ }
    stopJointJog(joint.name);
    void sendJointJog(joint, direction);
    const timer = window.setInterval(() => { void sendJointJog(joint, direction); }, 220);
    jointJogTimersRef.current.set(joint.name, timer);
  }

  async function setGripper(side: "left" | "right") {
    setError("");
    try {
      await request({ op: "gripper", side, percent: grippers[side] });
      setNotice(`${side === "left" ? "Left" : "Right"} hand target sent.`);
    } catch (gripError) {
      setError(gripError instanceof Error ? gripError.message : String(gripError));
    }
  }

  async function startMoveIt() {
    setError("");
    setBusy(true);
    setNotice("Starting MoveIt and waiting for inverse-kinematics services…");
    try {
      await request({ op: "start_moveit" }, 120000);
      setNotice("MoveIt is starting. Wait for IK services to report Ready.");
    } catch (moveItError) {
      setError(moveItError instanceof Error ? moveItError.message : String(moveItError));
      setNotice("");
    } finally {
      setBusy(false);
    }
  }

  function savePose() {
    const name = presetName.trim();
    if (!name || !robotState) return;
    const positions: Record<string, number> = {};
    for (const joint of robotState.joints) {
      if (joint.position !== null && Number.isFinite(joint.position)) positions[joint.name] = joint.position;
    }
    const next = [...presets.filter((preset) => preset.name !== name), { name, profile: robotState.profile ?? "unknown", positions }];
    setPresets(next);
    setSelectedPreset(name);
    localStorage.setItem(`custom-robot-operator-presets:${robotState.profile ?? "unknown"}`, JSON.stringify(next));
    setPresetName("");
    setNotice(`Saved pose “${name}” on this PC.`);
  }

  async function loadPose() {
    const preset = presets.find((item) => item.name === selectedPreset);
    if (!preset) return;
    try {
      await request({ op: "command_joints", positions: preset.positions, duration: durationForTargets(preset.positions) });
      const next: Record<string, number> = {};
      for (const joint of robotState?.joints ?? []) {
        const value = preset.positions[joint.name];
        if (value !== undefined) next[joint.name] = displayValue(joint, value);
      }
      setTargets((current) => ({ ...current, ...next }));
      setNotice(`Pose “${preset.name}” sent to the robot.`);
    } catch (loadError) {
      setError(loadError instanceof Error ? loadError.message : String(loadError));
    }
  }

  async function deletePose() {
    const next = presets.filter((item) => item.name !== selectedPreset);
    setPresets(next);
    localStorage.setItem(`custom-robot-operator-presets:${robotState?.profile ?? "unknown"}`, JSON.stringify(next));
    setSelectedPreset("");
  }

  const controlDisabled = !armed || !live || mode !== "browser";

  return (
    <div className="cro">
      <style>{CSS}</style>
      <div className="cro-header">
        <div>
          <div className="cro-title">Robot operator</div>
          <div className="cro-subtitle">{profile} · Foxglove live control</div>
        </div>
        <div className="cro-statusline">
          <span className={`cro-pill ${live ? "good" : "bad"}`}>{live ? "ROS link live" : "No live state"}</span>
          <span className={`cro-pill ${robotState?.follower_running ? "good" : "bad"}`}>{robotState?.follower_running ? "Follower running" : "Follower stopped"}</span>
          <span className={`cro-pill ${robotState?.leader_running ? "bad" : "good"}`}>{robotState?.leader_running ? "LG2 active" : "LG2 stopped"}</span>
          <span className={`cro-pill ${robotState?.joint_feedback_fresh ? "good" : "bad"}`}>{robotState?.joint_feedback_fresh ? `${robotState.joint_count} joints live` : "Joint feedback stale"}</span>
        </div>
      </div>

      {!connection.publish && <div className="cro-banner error">This Foxglove data source cannot publish. Connect to the robot’s Foxglove Bridge on port 8765.</div>}
      {error && <div className="cro-banner error">{error}</div>}
      {notice && !error && <div className="cro-banner">{notice}</div>}

      <div className="cro-toolbar">
        <label>Input
          <select value={mode} disabled={armed} onChange={(event) => setMode(event.target.value as "browser" | "gamepad")}>
            <option value="browser">Browser + keyboard</option>
            <option value="gamepad">Gamepad</option>
          </select>
        </label>
        <label>Motion speed
          <select value={motionSpeed} disabled={controlDisabled} onChange={(event) => setMotionSpeed(Number(event.target.value))}>
            <option value={0.5}>Slow</option>
            <option value={1}>Normal</option>
            <option value={1.5}>Fast</option>
          </select>
        </label>
        <button disabled={busy || (!armed && (!readyForEnable || !live || !connection.publish))} onClick={() => armed ? void stopRobotControl() : void enableControl()}>
          {busy ? "Checking…" : armed ? "Stop controls" : "Enable controls"}
        </button>
        {armed && <span className="cro-pill good">Motion lease active</span>}
        {!robotState?.follower_running && <span className="cro-muted">Start follower bringup in System first.</span>}
        {robotState?.leader_running && <span className="cro-muted">Stop LG2 before enabling manual control.</span>}
      </div>

      {mode === "browser" ? (
        <div className="cro-layout">
          <div className="cro-card">
            <div className="cro-section-title">Joint presets</div>
            <div className="cro-preset-row">
              <input aria-label="Pose name" placeholder="Pose name" value={presetName} onChange={(event) => setPresetName(event.target.value)} />
              <select aria-label="Saved pose" value={selectedPreset} onChange={(event) => setSelectedPreset(event.target.value)}>
                <option value="">{presets.length ? "Choose saved pose" : "No saved poses for this profile"}</option>
                {presets.map((preset) => <option key={preset.name} value={preset.name}>{preset.name}</option>)}
              </select>
              <button className="secondary" disabled={!robotState?.joint_feedback_fresh || !presetName.trim()} onClick={savePose}>Save current</button>
              <button disabled={!selectedPreset || !armed || !robotState?.joint_feedback_fresh} onClick={() => void loadPose()}>Load pose</button>
              <button className="danger" disabled={!selectedPreset} onClick={() => void deletePose()}>Delete</button>
            </div>
            <div className="cro-section-title">Arm, head, and lift targets</div>
            <div className="cro-toolbar">
              <label>Jog step
                <select value={jogStep} disabled={controlDisabled} onChange={(event) => setJogStep(Number(event.target.value))}>
                  <option value={0.1}>Fine · 0.1</option>
                  <option value={0.5}>Normal · 0.5</option>
                  <option value={2}>Coarse · 2</option>
                </select>
              </label>
            </div>
            <div className="cro-joint-grid">
              {groups.map((group) => (
                <div className="cro-joint-group" key={group.title}>
                  <h4>{group.title}</h4>
                  {group.joints.map((joint) => {
                    const [lower, upper] = displayBounds(joint);
                    const candidate = targets[joint.name];
                    const target = candidate !== undefined && Number.isFinite(candidate) ? candidate : (joint.position === null ? 0 : displayValue(joint, joint.position));
                    const inputValue = candidate !== undefined && Number.isFinite(candidate) ? Number(candidate.toFixed(displayPrecision(joint))) : "";
                    return (
                      <div className="cro-joint-row" key={joint.name}>
                        <span className="cro-joint-name" title={joint.name}>{joint.name.replace("arm_l_", "L ").replace("arm_r_", "R ").replace("head_", "Head ").replace("_joint", " ")}</span>
                        <input type="range" min={lower} max={upper} step={jogStep} value={Math.max(lower, Math.min(upper, target))} disabled={controlDisabled || !joint.available} onChange={(event) => setTargets((value) => ({ ...value, [joint.name]: Number(event.target.value) }))} onPointerDown={beginJointSliderChange} onPointerUp={(event) => finishJointSliderChange(joint, event)} onPointerCancel={(event) => { delete event.currentTarget.dataset.pointerStartValue; }} onKeyDown={beginJointKeyboardChange} onKeyUp={(event) => finishJointKeyboardChange(joint, event)} aria-label={`${joint.name} target slider`} />
                        <span className="cro-joint-live">{formatJoint(joint, joint.position)}</span>
                        <input className="cro-joint-input" type="number" step={jogStep} value={inputValue} disabled={controlDisabled || !joint.available} onChange={(event) => setTargets((value) => ({ ...value, [joint.name]: event.target.value.trim() ? Number(event.target.value) : Number.NaN }))} onKeyDown={(event) => { if (event.key === "Enter") void setJointTarget(joint); }} aria-label={`${joint.name} target`} />
                        <div className="cro-jog-buttons" aria-label={`Jog ${joint.name}`}>
                          {([-1, 1] as const).map((direction) => <button key={direction} type="button" className="secondary cro-jog-button" title={`Hold to jog ${direction < 0 ? "down" : "up"}`} aria-label={`Jog ${joint.name} ${direction < 0 ? "down" : "up"}`} disabled={controlDisabled || !joint.available} onPointerDown={(event) => beginJointJog(joint, direction, event)} onPointerUp={() => stopJointJog(joint.name)} onPointerCancel={() => stopJointJog(joint.name)} onLostPointerCapture={() => stopJointJog(joint.name)} onBlur={() => stopJointJog(joint.name)} onClick={(event) => { if (event.detail === 0) void sendJointJog(joint, direction); }}> {direction < 0 ? "−" : "+"} </button>)}
                        </div>
                        <button disabled={controlDisabled || !joint.available} onClick={() => void setJointTarget(joint)}>Set</button>
                      </div>
                    );
                  })}
                </div>
              ))}
            </div>
            <div className="cro-section-title">Grippers</div>
            <div className="cro-grippers">
              {(["left", "right"] as const).map((side) => (
                <div className="cro-gripper" key={side}>
                  <label><span>{handLabel(side, robotState?.joints ?? [])}</span><b>{grippers[side]}%</b></label>
                  <input type="range" min="0" max="100" step="1" value={grippers[side]} disabled={controlDisabled || !gripperAvailable(side)} onChange={(event) => setGrippers((current) => ({ ...current, [side]: Number(event.target.value) }))} />
                  <div className="cro-gripper-actions"><span className="cro-muted">Open ← → Close</span><button disabled={controlDisabled || !gripperAvailable(side)} onClick={() => void setGripper(side)}>Set position</button></div>
                </div>
              ))}
            </div>
            <div className="cro-note">Drag a slider and release to move. Enter a value and press Set or Enter, or hold −/+ to jog by the selected step. Motion limits and the selected speed apply. Pose files stay in this PC’s browser storage and are separated by robot profile.</div>
          </div>

          <div className="cro-card">
            <h3>Mobile base</h3>
            <div className="cro-muted">Arrow keys drive linear X/Y. A and D turn. Release a key or change window focus to stop.</div>
            <div className="cro-drive" style={{ marginTop: 9 }}>
              <div className="cro-drive-direction">
                <span className="spacer" />
                <button className={pressedKeys.includes("arrowup") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("arrowup"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("arrowup"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("arrowup")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>↑</button>
                <span className="spacer" />
                <button className={pressedKeys.includes("arrowleft") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("arrowleft"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("arrowleft"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("arrowleft")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>←</button>
                <button className={pressedKeys.includes("arrowdown") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("arrowdown"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("arrowdown"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("arrowdown")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>↓</button>
                <button className={pressedKeys.includes("arrowright") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("arrowright"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("arrowright"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("arrowright")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>→</button>
              </div>
              <div className="cro-drive-direction">
                <span className="spacer" />
                <button className={pressedKeys.includes("a") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("a"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("a"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("a")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>A</button>
                <span className="spacer" />
                <span className="spacer" />
                <button className={pressedKeys.includes("d") ? "active" : ""} disabled={!armed || !live} onMouseDown={() => { pressedKeysRef.current.add("d"); setPressedKeys(Array.from(pressedKeysRef.current)); }} onMouseUp={() => { pressedKeysRef.current.delete("d"); setPressedKeys(Array.from(pressedKeysRef.current)); fire({ op: "base", x: 0, y: 0, yaw: 0 }); }} onMouseLeave={() => { if (pressedKeysRef.current.delete("d")) fire({ op: "base", x: 0, y: 0, yaw: 0 }); }}>D</button>
                <span className="spacer" />
              </div>
            </div>
            <div className="cro-section-title">Robot health</div>
            <div className="cro-health">
              {sensorHealthItems.map(([label, healthy]) => <div className="cro-health-item" key={label}><span>{label}</span><b className={`cro-pill ${healthy ? "good" : "bad"}`}>{healthy ? "Live" : "No feed"}</b></div>)}
            </div>
            <div className="cro-health">
              {(["left", "right"] as const).map((side) => {
                const battery = robotState?.batteries[side];
                const chargeStatus = battery?.charge_status?.trim();
                const knownChargeStatus = chargeStatus && chargeStatus.toLowerCase() !== "unknown" ? chargeStatus : null;
                const batteryText = battery?.percentage !== null && battery?.percentage !== undefined
                  ? `${Math.round(battery.percentage * 100)}%${knownChargeStatus ? ` · ${knownChargeStatus}` : ""}`
                  : "—";
                return <div className="cro-health-item" key={side}><span>{side === "left" ? "Left battery" : "Right battery"}</span><b>{batteryText}</b></div>;
              })}
            </div>
            <div className="cro-note">Base speed is capped by the manager. Keep a clear area and the physical E-stop within reach.</div>
          </div>
        </div>
      ) : (
        <div className="cro-layout">
          <div className="cro-card">
            <h3>Gamepad teleoperation</h3>
            <div className="cro-toolbar">
              <span className={`cro-pill ${padSnapshot ? "good" : "bad"}`}>{padSnapshot?.name ?? "No controller detected"}</span>
              <label>Button map
                <select value={layoutName} disabled={armed} onChange={(event) => setLayoutName(event.target.value)}>
                  <option value="auto">Auto detect</option>
                  <option value="ally-xinput">ROG Ally X · raw</option>
                  <option value="sdl">Raw SDL</option>
                </select>
              </label>
            </div>
            <div className="cro-gamepad-help">
              <div className="cro-help-item"><b>Base</b><br />Left stick: linear X/Y · Right X: turn · Right Y: lift</div>
              <div className="cro-help-item"><b>Head and hands</b><br />D-pad: head · LT/RT: left/right gripper open-close</div>
              <div className="cro-help-item"><b>Cartesian arm</b><br />Hold LB for left or RB for right · Left stick: X/Y · Right Y: Z</div>
              <div className="cro-help-item"><b>MoveIt</b><br />{robotState?.cartesian_ready ? "IK services ready" : robotState?.cartesian_status ?? "Waiting for robot state"}</div>
            </div>
            {cartesianSupported && !robotState?.cartesian_ready && <div className="cro-toolbar" style={{ marginTop: 8 }}><button disabled={busy || armed || !robotState?.follower_running || robotState.leader_running || !live} onClick={() => void startMoveIt()}>{busy ? "Starting…" : "Start MoveIt"}</button><span className="cro-muted">Start the follower first; stop LG2 before MoveIt.</span></div>}
            {!cartesianSupported && robotState?.profile && <div className="cro-note">MoveIt Cartesian arm jogging is not configured for SH5-only. Switch to Browser + Keyboard mode for bounded direct joint targets.</div>}
            <div className="cro-raw">{padSnapshot ? `${padSnapshot.mapping} · LX ${padSnapshot.leftX.toFixed(2)} · LY ${padSnapshot.leftY.toFixed(2)} · RX ${padSnapshot.rightX.toFixed(2)} · RY ${padSnapshot.rightY.toFixed(2)} · LB ${padSnapshot.lb ? "held" : "up"} · RB ${padSnapshot.rb ? "held" : "up"} · LT ${Math.round(padSnapshot.lt * 100)}% · RT ${Math.round(padSnapshot.rt * 100)}%` : "Raw gamepad axes and buttons appear when a controller is connected."}</div>
            <div className="cro-gyro-box">
              <div className="cro-gyro-head">
                <label><input type="checkbox" checked={gyroEnabled} disabled={!armed} onChange={(event) => setGyroEnabled(event.target.checked)} /> Use the Ally gyro for wrist rotation</label>
                <span className={`cro-pill ${gyroConnectedRef.current ? "good" : ""}`}>{gyroEnabled ? gyroStatus : "Off"}</span>
              </div>
              <div className="cro-gyro-url">
                <input aria-label="Robot manager HTTPS URL" placeholder="https://robot-ip:8443" value={managerUrl} disabled={gyroStreamRef.current !== null} onChange={(event) => setManagerUrl(event.target.value)} />
                {managerUrl && <a className="cro-muted" href={managerUrl} target="_blank" rel="noreferrer">Open manager</a>}
              </div>
              <div className="cro-note">The URL is inferred from the Foxglove robot connection and saved on this PC. Run <code>custom/pc/ally/scripts/start_ally_gyro_bridge.sh</code> on the Ally and turn off HHD motion input. The gyro stream opens only while LB/RB selects an arm; its RPY axis mapping matches the tested Custom Manager mapping.</div>
            </div>
          </div>
          <div className="cro-card">
            <h3>Robot readiness</h3>
            <div className="cro-health">
              <div className="cro-health-item"><span>Follower</span><b className={`cro-pill ${robotState?.follower_running ? "good" : "bad"}`}>{robotState?.follower_running ? "Running" : "Stopped"}</b></div>
              <div className="cro-health-item"><span>LG2 leader</span><b className={`cro-pill ${robotState?.leader_running ? "bad" : "good"}`}>{robotState?.leader_running ? "Running" : "Stopped"}</b></div>
              <div className="cro-health-item"><span>Joint feedback</span><b className={`cro-pill ${robotState?.joint_feedback_fresh ? "good" : "bad"}`}>{robotState?.joint_feedback_fresh ? "Fresh" : "Stale"}</b></div>
              <div className="cro-health-item"><span>MoveIt Cartesian</span><b className={`cro-pill ${robotState?.cartesian_ready ? "good" : "bad"}`}>{robotState?.cartesian_ready ? "Ready" : "Unavailable"}</b></div>
              {(["left", "head", "right"] as const).map((camera) => <div className="cro-health-item" key={camera}><span>{camera === "left" ? "Left wrist" : camera === "right" ? "Right wrist" : "Head"} camera</span><b className={`cro-pill ${robotState?.cameras[camera] ? "good" : "bad"}`}>{robotState?.cameras[camera] ? "Live" : "No feed"}</b></div>)}
            </div>
            <div className="cro-note">If the controller disconnects, the browser loses focus, or telemetry stops, this panel releases control and the manager’s 1.5-second lease expires.</div>
          </div>
        </div>
      )}
    </div>
  );
}

export function initOperatorPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<OperatorPanel context={context} />);
  return () => root.unmount();
}
