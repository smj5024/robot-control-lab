/**
 * Pure client-side JSONL parser, (scenario, seed) pairer, and timeline sampler
 * for cart-pole trajectory replay.
 *
 * Strictly replays recorded JSONL frames without recomputing dynamics.
 * - Supports selecting any two recorded `controller_id` methods (e.g. lqr, pid,
 *   ppo-seed11, ppo-seed22, ppo-seed33) while defaulting to lqr / pid when present.
 * - Frame 0 comes from `initial_state` (time_s defaults to 0).
 * - Frame k (k >= 1) comes from `trace[k - 1].state_after` at `state_after.time_s`,
 *   with control interval `[frames[k - 1].time_s, frames[k].time_s]` carrying
 *   `trace[k - 1].requested_action` and `trace[k - 1].applied_action` (in N).
 * - Right is positive. Angles are stored in radians and converted to degrees for display.
 * - When one controller terminates earlier than the other, its sample freezes at its
 *   exact final recorded frame without extrapolation.
 */

export const RAD_TO_DEG = 180 / Math.PI;
export const DEFAULT_TRACK_LIMIT_M = 2.4;
export const DEFAULT_ANGLE_LIMIT_DEG = 90;
export const DEFAULT_FORCE_LIMIT_N = 10;

const TIME_EPS = 1e-9;
const DIFF_EPS = 1e-12;

export function radToDeg(rad) {
  return rad * RAD_TO_DEG;
}

export function formatSigned(value, digits = 3) {
  if (value === null || value === undefined || Number.isNaN(value)) {
    return "—";
  }
  const normalized = Math.abs(value) < Math.pow(10, -(digits + 2)) ? 0 : value;
  const sign = normalized > 0 ? "+" : normalized < 0 ? "-" : "";
  return `${sign}${Math.abs(normalized).toFixed(digits)}`;
}

export function formatUnsigned(value, digits = 3) {
  if (value === null || value === undefined || Number.isNaN(value)) {
    return "—";
  }
  return Number(value).toFixed(digits);
}

export function statusMeta(status) {
  switch (status) {
    case "success":
      return { label: "成功", badge: "success", full: "成功 (success)" };
    case "timeout":
      return { label: "超时", badge: "timeout", full: "超时 (timeout)" };
    case "failure":
      return { label: "失败", badge: "failure", full: "失败 (failure)" };
    default:
      return { label: status || "未知", badge: "neutral", full: String(status || "unknown") };
  }
}

export function reasonMeta(reason) {
  switch (reason) {
    case "stable_at_horizon":
      return { label: "期末达稳", full: "期末达稳 (stable_at_horizon)" };
    case "step_limit":
      return { label: "达到时限未达稳", full: "达到时限未达稳 (step_limit)" };
    case "cart_out_of_bounds":
      return { label: "小车越界 (±2.4 m)", full: "小车越界 (cart_out_of_bounds)" };
    case "pole_out_of_bounds":
    case "angle_out_of_bounds":
    case "pole_fell":
      return { label: "杆角越界 (±90°)", full: `杆角越界 (${reason})` };
    default:
      return { label: reason || "—", full: String(reason || "—") };
  }
}

const KNOWN_SCENARIO_LABELS = {
  "small-tilt": { shortLabel: "小角 (small-tilt)", order: 10 },
  "large-tilt": { shortLabel: "较大角 (large-tilt)", order: 20 },
  "noisy-upright": { shortLabel: "观测噪声 (noisy-upright)", order: 30 },
  "impulse-disturbance": { shortLabel: "外力脉冲 (impulse-disturbance)", order: 40 },
};

export function scenarioDisplay(scenario, initialThetaDeg = null) {
  const match = /^tilt-(\d+(?:\.\d+)?)deg$/i.exec(scenario || "");
  if (match) {
    const angleNum = Number(match[1]);
    return {
      shortLabel: `${angleNum}°`,
      angleDeg: angleNum,
      sortGroup: 0,
      raw: scenario,
    };
  }
  if (scenario && KNOWN_SCENARIO_LABELS[scenario]) {
    const info = KNOWN_SCENARIO_LABELS[scenario];
    return {
      shortLabel: info.shortLabel,
      angleDeg: info.order,
      sortGroup: 1,
      raw: scenario,
    };
  }
  if (typeof initialThetaDeg === "number" && Number.isFinite(initialThetaDeg)) {
    return {
      shortLabel: scenario || `${Math.round(Math.abs(initialThetaDeg) * 10) / 10}°`,
      angleDeg: Math.abs(initialThetaDeg),
      sortGroup: 2,
      raw: scenario || "",
    };
  }
  return {
    shortLabel: scenario || "未命名工况",
    angleDeg: Number.POSITIVE_INFINITY,
    sortGroup: 3,
    raw: scenario || "",
  };
}

function assertFiniteNumber(value, fieldName, lineNo) {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new Error(`第 ${lineNo} 行字段 "${fieldName}" 必须是有限数值。`);
  }
  return value;
}

function parseState(raw, fieldName, lineNo, requireTime) {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) {
    throw new Error(`第 ${lineNo} 行缺少对象字段 "${fieldName}"。`);
  }
  const x = assertFiniteNumber(raw.x, `${fieldName}.x`, lineNo);
  const v = assertFiniteNumber(raw.v, `${fieldName}.v`, lineNo);
  const theta = assertFiniteNumber(raw.theta, `${fieldName}.theta`, lineNo);
  const omega = assertFiniteNumber(raw.omega, `${fieldName}.omega`, lineNo);
  let time_s = 0;
  if (raw.time_s !== undefined && raw.time_s !== null) {
    time_s = assertFiniteNumber(raw.time_s, `${fieldName}.time_s`, lineNo);
  } else if (requireTime) {
    throw new Error(`第 ${lineNo} 行缺少 "${fieldName}.time_s"。`);
  }
  const stable_dwell_s =
    typeof raw.stable_dwell_s === "number" && Number.isFinite(raw.stable_dwell_s)
      ? raw.stable_dwell_s
      : null;
  return { time_s, x, v, theta, omega, stable_dwell_s };
}

function normalizeEpisode(raw, lineNo) {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) {
    throw new Error(`第 ${lineNo} 行不是有效的 JSON 对象。`);
  }
  for (const field of ["scenario", "seed", "controller_id", "initial_state", "trace", "status", "reason"]) {
    if (raw[field] === undefined || raw[field] === null) {
      throw new Error(`第 ${lineNo} 行缺少必需字段 "${field}"。`);
    }
  }
  if (typeof raw.scenario !== "string" || !raw.scenario.trim()) {
    throw new Error(`第 ${lineNo} 行 "scenario" 必须为非空字符串。`);
  }
  if (!Number.isInteger(raw.seed)) {
    throw new Error(`第 ${lineNo} 行 "seed" 必须为整数。`);
  }
  if (typeof raw.controller_id !== "string" || !raw.controller_id.trim()) {
    throw new Error(`第 ${lineNo} 行 "controller_id" 必须为非空字符串。`);
  }
  if (!Array.isArray(raw.trace)) {
    throw new Error(`第 ${lineNo} 行 "trace" 必须为数组。`);
  }

  const init = parseState(raw.initial_state, "initial_state", lineNo, false);
  const frames = [
    {
      index: 0,
      step: null,
      intervalStart_s: null,
      time_s: init.time_s,
      x: init.x,
      v: init.v,
      theta_rad: init.theta,
      theta_deg: radToDeg(init.theta),
      omega_rad_s: init.omega,
      omega_deg_s: radToDeg(init.omega),
      requested_action: null,
      applied_action: null,
      disturbance_n: 0,
      saturated: false,
      stable_dwell_s: init.stable_dwell_s,
    },
  ];

  let prevTime = init.time_s;
  let saturatedCount = 0;
  let minX = init.x;
  let maxX = init.x;
  let minThetaDeg = frames[0].theta_deg;
  let maxThetaDeg = frames[0].theta_deg;
  let minForce = 0;
  let maxForce = 0;
  let minReq = 0;
  let maxReq = 0;
  const disturbanceWindows = [];

  for (let i = 0; i < raw.trace.length; i += 1) {
    const item = raw.trace[i];
    if (!item || typeof item !== "object") {
      throw new Error(`第 ${lineNo} 行 trace[${i}] 必须为对象。`);
    }
    if (item.requested_action === null && item.applied_action === null && item.state_after === null) {
      if (raw.status !== "failure" || i !== raw.trace.length - 1) {
        throw new Error(`第 ${lineNo} 行仅允许失败回合的最后一拍没有动作。`);
      }
      // 控制器异常结束时没有产生新状态，使用上一个有效帧。
      continue;
    }
    const requested = assertFiniteNumber(item.requested_action, `trace[${i}].requested_action`, lineNo);
    const applied = assertFiniteNumber(item.applied_action, `trace[${i}].applied_action`, lineNo);
    const after = parseState(item.state_after, `trace[${i}].state_after`, lineNo, true);
    if (after.time_s < prevTime - TIME_EPS) {
      throw new Error(
        `第 ${lineNo} 行 trace[${i}].state_after.time_s (${after.time_s}) 小于前一帧 (${prevTime})。`,
      );
    }
    const saturated = Math.abs(requested - applied) > DIFF_EPS;
    if (saturated) {
      saturatedCount += 1;
    }
    let disturbanceN = 0;
    if (Array.isArray(item.disturbance) && item.disturbance.length > 0) {
      const val = item.disturbance[0];
      if (typeof val === "number" && Number.isFinite(val)) {
        disturbanceN = val;
      }
    }
    if (disturbanceN !== 0) {
      disturbanceWindows.push({
        start_s: prevTime,
        end_s: after.time_s,
        force_n: disturbanceN,
      });
    }

    const thetaDeg = radToDeg(after.theta);
    const omegaDeg = radToDeg(after.omega);

    frames.push({
      index: frames.length,
      step: Number.isInteger(item.step) ? item.step : i,
      intervalStart_s: prevTime,
      time_s: after.time_s,
      x: after.x,
      v: after.v,
      theta_rad: after.theta,
      theta_deg: thetaDeg,
      omega_rad_s: after.omega,
      omega_deg_s: omegaDeg,
      requested_action: requested,
      applied_action: applied,
      disturbance_n: disturbanceN,
      saturated,
      stable_dwell_s: after.stable_dwell_s,
    });

    minX = Math.min(minX, after.x);
    maxX = Math.max(maxX, after.x);
    minThetaDeg = Math.min(minThetaDeg, thetaDeg);
    maxThetaDeg = Math.max(maxThetaDeg, thetaDeg);
    minForce = Math.min(minForce, applied);
    maxForce = Math.max(maxForce, applied);
    minReq = Math.min(minReq, requested);
    maxReq = Math.max(maxReq, requested);
    prevTime = after.time_s;
  }

  let actionLimits = [-DEFAULT_FORCE_LIMIT_N, DEFAULT_FORCE_LIMIT_N];
  if (
    Array.isArray(raw.action_limits) &&
    raw.action_limits.length === 2 &&
    typeof raw.action_limits[0] === "number" &&
    typeof raw.action_limits[1] === "number"
  ) {
    actionLimits = [raw.action_limits[0], raw.action_limits[1]];
  }

  const lastFrame = frames[frames.length - 1];
  const controllerId = raw.controller_id.trim();

  return {
    scenario: raw.scenario,
    seed: raw.seed,
    controller_id: controllerId,
    controllerKey: controllerId.toLowerCase(),
    status: String(raw.status),
    reason: String(raw.reason),
    dt: typeof raw.dt === "number" && Number.isFinite(raw.dt) ? raw.dt : null,
    actionLimits,
    metrics: raw.metrics && typeof raw.metrics === "object" ? raw.metrics : {},
    frames,
    traceCount: frames.length - 1,
    saturatedCount,
    disturbanceWindows,
    startTime_s: frames[0].time_s,
    endTime_s: lastFrame.time_s,
    initialFrame: frames[0],
    finalFrame: lastFrame,
    bounds: {
      minX,
      maxX,
      minThetaDeg,
      maxThetaDeg,
      minForce,
      maxForce,
      minReq,
      maxReq,
    },
  };
}

function buildUnionTimeline(episodes) {
  const allTimes = [];
  for (const ep of episodes) {
    if (!ep) continue;
    for (const frame of ep.frames) {
      allTimes.push(frame.time_s);
    }
  }
  allTimes.sort((a, b) => a - b);
  const unique = [];
  for (const t of allTimes) {
    if (unique.length === 0 || Math.abs(t - unique[unique.length - 1]) > TIME_EPS) {
      unique.push(t);
    }
  }
  return unique.length > 0 ? unique : [0];
}

export function computePairDiagnostics(epA, epB) {
  if (!epA || !epB) {
    return {
      bothPresent: false,
      sameFrameCount: false,
      sameTimestamps: false,
      unequalDuration: false,
      overlapEnd_s: 0,
      overlapKeyframeCount: 0,
      allPosesIdentical: false,
      allAppliedIdentical: false,
      requestedDiffCount: 0,
      maxAbsDx: null,
      maxAbsDThetaDeg: null,
      maxAbsDApplied: null,
      maxAbsDRequested: null,
      sharedConstantApplied: null,
    };
  }

  const overlapEnd_s = Math.min(epA.endTime_s, epB.endTime_s);
  const unequalDuration = Math.abs(epA.endTime_s - epB.endTime_s) > TIME_EPS;
  const sameFrameCount = epA.frames.length === epB.frames.length;
  let sameTimestamps = sameFrameCount && !unequalDuration;
  if (sameTimestamps) {
    for (let i = 0; i < epA.frames.length; i += 1) {
      if (Math.abs(epA.frames[i].time_s - epB.frames[i].time_s) > TIME_EPS) {
        sameTimestamps = false;
        break;
      }
    }
  }

  // Evaluate max pose/action deltas strictly at aligned timestamps within the
  // shared observed window [0, min(epA.endTime_s, epB.endTime_s)].
  const overlapTimes = buildUnionTimeline([epA, epB]).filter(
    (t) => t <= overlapEnd_s + TIME_EPS,
  );

  let maxAbsDx = 0;
  let maxAbsDThetaDeg = 0;
  let maxAbsDApplied = 0;
  let maxAbsDRequested = 0;
  let requestedDiffCount = 0;
  let sharedAppliedVal = null;
  let allAppliedSameConst = true;
  let comparedIntervals = 0;

  for (const t of overlapTimes) {
    const sA = sampleEpisodeAtTime(epA, t);
    const sB = sampleEpisodeAtTime(epB, t);
    if (!sA || !sB) continue;
    maxAbsDx = Math.max(maxAbsDx, Math.abs(sA.x - sB.x));
    maxAbsDThetaDeg = Math.max(maxAbsDThetaDeg, Math.abs(sA.theta_deg - sB.theta_deg));

    if (!sA.isInitial && !sB.isInitial && sA.applied_action !== null && sB.applied_action !== null) {
      comparedIntervals += 1;
      const dApp = Math.abs(sA.applied_action - sB.applied_action);
      const dReq = Math.abs(sA.requested_action - sB.requested_action);
      maxAbsDApplied = Math.max(maxAbsDApplied, dApp);
      maxAbsDRequested = Math.max(maxAbsDRequested, dReq);
      if (dReq > DIFF_EPS) {
        requestedDiffCount += 1;
      }
      if (sharedAppliedVal === null) {
        sharedAppliedVal = sA.applied_action;
      }
      if (
        Math.abs(sA.applied_action - sharedAppliedVal) > DIFF_EPS ||
        Math.abs(sB.applied_action - sharedAppliedVal) > DIFF_EPS
      ) {
        allAppliedSameConst = false;
      }
    }
  }

  const allPosesIdentical =
    sameFrameCount && sameTimestamps && maxAbsDx <= DIFF_EPS && maxAbsDThetaDeg <= DIFF_EPS;
  const allAppliedIdentical =
    sameFrameCount && sameTimestamps && comparedIntervals > 0 && maxAbsDApplied <= DIFF_EPS;

  return {
    bothPresent: true,
    sameFrameCount,
    sameTimestamps,
    unequalDuration,
    overlapEnd_s,
    overlapKeyframeCount: overlapTimes.length,
    allPosesIdentical,
    allAppliedIdentical,
    requestedDiffCount,
    maxAbsDx,
    maxAbsDThetaDeg,
    maxAbsDApplied,
    maxAbsDRequested,
    sharedConstantApplied: allAppliedIdentical && allAppliedSameConst ? sharedAppliedVal : null,
  };
}

export function summarizePairStatus(epA, epB) {
  if (epA && epB) {
    if (epA.status === epB.status) {
      if (epA.status === "success") return { text: "双方成功", tone: "ok" };
      if (epA.status === "timeout") return { text: "双方超时", tone: "warn" };
      if (epA.reason === "cart_out_of_bounds" && epB.reason === "cart_out_of_bounds") {
        return { text: "双方越界", tone: "err" };
      }
      return { text: "双方失败", tone: "err" };
    }
    return {
      text: `${epA.controller_id} ${statusMeta(epA.status).label} / ${epB.controller_id} ${statusMeta(epB.status).label}`,
      tone: "",
    };
  }
  const only = epA || epB;
  if (!only) return { text: "无记录", tone: "" };
  return {
    text: `仅 ${only.controller_id} (${statusMeta(only.status).label})`,
    tone: "",
  };
}

/**
 * Resolve an active comparison pair view for a given `(scenario, seed)` group
 * and two chosen `controller_id` names (`controllerA`, `controllerB`).
 */
export function buildActiveComparison(group, controllerAId, controllerBId) {
  if (!group) return null;
  const epA = controllerAId ? group.controllers.get(controllerAId) || null : null;
  const epB = controllerBId ? group.controllers.get(controllerBId) || null : null;
  const activeList = [epA, epB].filter(Boolean);
  const primary = epA || epB || Array.from(group.controllers.values())[0] || null;
  const duration_s = Math.max(...activeList.map((ep) => ep.endTime_s), 0);
  const timelineTimes = buildUnionTimeline(activeList);
  const actionLimits = primary
    ? primary.actionLimits
    : [-DEFAULT_FORCE_LIMIT_N, DEFAULT_FORCE_LIMIT_N];

  const maxAbsX = Math.max(
    DEFAULT_TRACK_LIMIT_M,
    ...activeList.map((ep) => Math.max(Math.abs(ep.bounds.minX), Math.abs(ep.bounds.maxX))),
  );
  const minThetaDeg = Math.min(...activeList.map((ep) => ep.bounds.minThetaDeg), 0);
  const maxThetaDeg = Math.max(...activeList.map((ep) => ep.bounds.maxThetaDeg), 0);
  const minReqForce = Math.min(...activeList.map((ep) => ep.bounds.minReq), actionLimits[0]);
  const maxReqForce = Math.max(...activeList.map((ep) => ep.bounds.maxReq), actionLimits[1]);
  const disturbanceWindows = (epA?.disturbanceWindows?.length
    ? epA.disturbanceWindows
    : epB?.disturbanceWindows) || [];

  const findSelectedByKey = (targetKey) => {
    if (epA && epA.controllerKey === targetKey) return epA;
    if (epB && epB.controllerKey === targetKey) return epB;
    return null;
  };
  const selectedLqr = findSelectedByKey("lqr");
  const selectedPid = findSelectedByKey("pid");

  const diagnostics = computePairDiagnostics(epA, epB);
  const statusInfo = summarizePairStatus(epA, epB);

  return {
    key: group.key,
    scenario: group.scenario,
    seed: group.seed,
    display: group.display,
    controllerAId: epA ? epA.controller_id : controllerAId,
    controllerBId: epB ? epB.controller_id : controllerBId,
    epA,
    epB,
    // Legacy aliases resolve strictly by controller identity among selected pair (never by slot)
    lqr: selectedLqr,
    pid: selectedPid,
    availableControllerIds: group.controllerIds,
    duration_s,
    timelineTimes,
    actionLimits,
    trackLimit_m: DEFAULT_TRACK_LIMIT_M,
    maxAbsX,
    thetaRangeDeg: [minThetaDeg, maxThetaDeg],
    forceRangeN: [minReqForce, maxReqForce],
    disturbanceWindows,
    diagnostics,
    pairStatusSummary: statusInfo.text,
    pairStatusTone: statusInfo.tone,
  };
}

/**
 * Resolve debug/inspection samples for the active pair at timeline time `t`.
 *
 * - `sampleA` / `sampleB` preserve left/right selection order (`epA` / `epB`).
 * - `lqrSample` / `pidSample` resolve strictly by controller identity (`lqr` / `pid`)
 *   within the currently selected pair, returning `null` when that controller is not selected.
 */
export function resolveSelectedControllerSamples(pair, t) {
  if (!pair) {
    return {
      sampleA: null,
      sampleB: null,
      lqrSample: null,
      pidSample: null,
    };
  }
  const sampleA = sampleEpisodeAtTime(pair.epA, t);
  const sampleB = sampleEpisodeAtTime(pair.epB, t);
  let lqrSample = null;
  let pidSample = null;
  if (pair.epA && pair.epA.controllerKey === "lqr") {
    lqrSample = sampleA;
  } else if (pair.epB && pair.epB.controllerKey === "lqr") {
    lqrSample = sampleB;
  }
  if (pair.epA && pair.epA.controllerKey === "pid") {
    pidSample = sampleA;
  } else if (pair.epB && pair.epB.controllerKey === "pid") {
    pidSample = sampleB;
  }
  return { sampleA, sampleB, lqrSample, pidSample };
}

function defaultControllerOrder(id) {
  const lower = id.toLowerCase();
  if (lower === "lqr") return [0, id];
  if (lower === "pid") return [1, id];
  return [2, id];
}

export function pickDefaultControllerPair(controllerIds) {
  if (!controllerIds || controllerIds.length === 0) return [null, null];
  const byLower = new Map(controllerIds.map((id) => [id.toLowerCase(), id]));
  if (byLower.has("lqr") && byLower.has("pid")) {
    return [byLower.get("lqr"), byLower.get("pid")];
  }
  if (controllerIds.length === 1) {
    return [controllerIds[0], null];
  }
  return [controllerIds[0], controllerIds[1]];
}

/**
 * Parse raw JSONL text into `(scenario, seed)` groups indexed by exact `controller_id`.
 */
export function parseEpisodesDataset(text, sourceLabel = "本地文件") {
  if (typeof text !== "string") {
    throw new Error("输入数据必须是 JSONL 文本。");
  }
  const lines = text.split(/\r?\n/);
  const episodes = [];
  for (let i = 0; i < lines.length; i += 1) {
    const trimmed = lines[i].trim();
    if (!trimmed) continue;
    let parsed;
    try {
      parsed = JSON.parse(trimmed);
    } catch (err) {
      throw new Error(`第 ${i + 1} 行 JSON 解析失败：${err.message}`);
    }
    episodes.push(normalizeEpisode(parsed, i + 1));
  }

  if (episodes.length === 0) {
    throw new Error("未在 JSONL 文件中找到任何回合记录。");
  }

  const grouped = new Map();
  const controllerIdSet = new Set();

  for (const ep of episodes) {
    controllerIdSet.add(ep.controller_id);
    const pairKey = `${ep.scenario}::${ep.seed}`;
    let entry = grouped.get(pairKey);
    if (!entry) {
      entry = {
        key: pairKey,
        scenario: ep.scenario,
        seed: ep.seed,
        controllers: new Map(),
      };
      grouped.set(pairKey, entry);
    }
    if (entry.controllers.has(ep.controller_id)) {
      throw new Error(
        `工况 "${ep.scenario}" (seed=${ep.seed}) 中存在重复的 controller_id "${ep.controller_id}"。`,
      );
    }
    entry.controllers.set(ep.controller_id, ep);
  }

  const controllerIds = Array.from(controllerIdSet).sort((a, b) => {
    const [ga, na] = defaultControllerOrder(a);
    const [gb, nb] = defaultControllerOrder(b);
    return ga !== gb ? ga - gb : na.localeCompare(nb);
  });

  const pairs = [];
  for (const entry of grouped.values()) {
    const allList = Array.from(entry.controllers.values());
    const primary = allList[0];
    const display = scenarioDisplay(entry.scenario, primary ? primary.initialFrame.theta_deg : null);
    const ids = Array.from(entry.controllers.keys()).sort((a, b) => {
      const [ga, na] = defaultControllerOrder(a);
      const [gb, nb] = defaultControllerOrder(b);
      return ga !== gb ? ga - gb : na.localeCompare(nb);
    });
    pairs.push({
      key: entry.key,
      scenario: entry.scenario,
      seed: entry.seed,
      display,
      controllers: entry.controllers,
      controllerIds: ids,
    });
  }

  pairs.sort((a, b) => {
    if (a.display.sortGroup !== b.display.sortGroup) {
      return a.display.sortGroup - b.display.sortGroup;
    }
    if (a.display.angleDeg !== b.display.angleDeg) {
      return a.display.angleDeg - b.display.angleDeg;
    }
    if (a.scenario !== b.scenario) {
      return a.scenario.localeCompare(b.scenario);
    }
    return a.seed - b.seed;
  });

  const seeds = Array.from(new Set(pairs.map((p) => p.seed))).sort((a, b) => a - b);

  return {
    sourceLabel,
    episodeCount: episodes.length,
    pairs,
    seeds,
    controllerIds,
  };
}

function lerpExact(a, b, alpha) {
  if (a === b) return a;
  return a + (b - a) * alpha;
}

/**
 * Sample an episode at shared timeline time `t` without recomputing dynamics.
 *
 * - At `t == 0`: exact `initial_state` frame, no active completed interval.
 * - At `t >= endTime_s`: frozen on the exact final frame (`ended = true`), no extrapolation.
 * - Inside interval `(frames[k - 1].time_s, frames[k].time_s]`:
 *   - `requested_action` / `applied_action` strictly equal the zero-order-held
 *     values of control interval `frames[k]` (never interpolated).
 *   - State equals exact `frames[k]` when `t` matches `frames[k].time_s`; otherwise
 *     uses pure linear visual blending between adjacent recorded frames `k - 1` and `k`.
 */
export function sampleEpisodeAtTime(episode, t) {
  if (!episode || !episode.frames || episode.frames.length === 0) {
    return null;
  }
  const frames = episode.frames;
  const first = frames[0];
  const last = frames[frames.length - 1];

  if (frames.length === 1 || t <= first.time_s + TIME_EPS) {
    return {
      time_s: first.time_s,
      x: first.x,
      v: first.v,
      theta_rad: first.theta_rad,
      theta_deg: first.theta_deg,
      omega_rad_s: first.omega_rad_s,
      omega_deg_s: first.omega_deg_s,
      requested_action: null,
      applied_action: null,
      disturbance_n: 0,
      saturated: false,
      step: null,
      frameIndex: 0,
      intervalStart_s: null,
      intervalEnd_s: null,
      isInitial: true,
      ended: frames.length === 1,
      interpolated: false,
      stable_dwell_s: first.stable_dwell_s,
    };
  }

  if (t >= last.time_s - TIME_EPS) {
    return {
      time_s: last.time_s,
      x: last.x,
      v: last.v,
      theta_rad: last.theta_rad,
      theta_deg: last.theta_deg,
      omega_rad_s: last.omega_rad_s,
      omega_deg_s: last.omega_deg_s,
      requested_action: last.requested_action,
      applied_action: last.applied_action,
      disturbance_n: last.disturbance_n || 0,
      saturated: last.saturated,
      step: last.step,
      frameIndex: last.index,
      intervalStart_s: last.intervalStart_s,
      intervalEnd_s: last.time_s,
      isInitial: false,
      ended: true,
      interpolated: false,
      stable_dwell_s: last.stable_dwell_s,
    };
  }

  let lo = 1;
  let hi = frames.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (frames[mid].time_s < t - TIME_EPS) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }

  const prev = frames[lo - 1];
  const curr = frames[lo];

  if (Math.abs(t - curr.time_s) <= TIME_EPS || curr.time_s <= prev.time_s) {
    return {
      time_s: curr.time_s,
      x: curr.x,
      v: curr.v,
      theta_rad: curr.theta_rad,
      theta_deg: curr.theta_deg,
      omega_rad_s: curr.omega_rad_s,
      omega_deg_s: curr.omega_deg_s,
      requested_action: curr.requested_action,
      applied_action: curr.applied_action,
      disturbance_n: curr.disturbance_n || 0,
      saturated: curr.saturated,
      step: curr.step,
      frameIndex: curr.index,
      intervalStart_s: curr.intervalStart_s,
      intervalEnd_s: curr.time_s,
      isInitial: false,
      ended: lo === frames.length - 1,
      interpolated: false,
      stable_dwell_s: curr.stable_dwell_s,
    };
  }

  const span = curr.time_s - prev.time_s;
  const alpha = Math.max(0, Math.min(1, (t - prev.time_s) / span));
  const thetaRad = lerpExact(prev.theta_rad, curr.theta_rad, alpha);
  const omegaRad = lerpExact(prev.omega_rad_s, curr.omega_rad_s, alpha);

  return {
    time_s: t,
    x: lerpExact(prev.x, curr.x, alpha),
    v: lerpExact(prev.v, curr.v, alpha),
    theta_rad: thetaRad,
    theta_deg: radToDeg(thetaRad),
    omega_rad_s: omegaRad,
    omega_deg_s: radToDeg(omegaRad),
    requested_action: curr.requested_action,
    applied_action: curr.applied_action,
    disturbance_n: curr.disturbance_n || 0,
    saturated: curr.saturated,
    step: curr.step,
    frameIndex: curr.index,
    intervalStart_s: curr.intervalStart_s,
    intervalEnd_s: curr.time_s,
    isInitial: false,
    ended: false,
    interpolated: true,
    stable_dwell_s: curr.stable_dwell_s,
  };
}
