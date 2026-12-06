import {
  buildActiveComparison,
  formatSigned,
  parseEpisodesDataset,
  pickDefaultControllerPair,
  reasonMeta,
  resolveSelectedControllerSamples,
  sampleEpisodeAtTime,
  statusMeta,
  summarizePairStatus,
} from "./parser.js";
import { renderCharts, renderStageCanvas } from "./renderer.js";

const SLIDER_MAX = 10000;
const TIME_EPS = 1e-9;

const state = {
  dataset: null,
  defaultAvailable: false,
  selectedSeed: null,
  selectedPairKey: null,
  controllerAId: null,
  controllerBId: null,
  currentTime: 0,
  playing: false,
  speed: 1,
  viewMode: "overlay",
  showRequestedForce: true,
  rafId: null,
  lastTickMs: null,
  activeRowIndex: -1,
};

const dom = {
  brandTitleText: document.getElementById("brand-title-text"),
  telemetryStack: document.getElementById("telemetry-stack"),
  sourceChip: document.getElementById("source-chip"),
  fileInput: document.getElementById("jsonl-file-input"),
  reloadDefaultBtn: document.getElementById("reload-default-btn"),
  errorBanner: document.getElementById("error-banner"),
  scenarioButtons: document.getElementById("scenario-buttons"),
  controllerASelect: document.getElementById("controller-a-select"),
  controllerBSelect: document.getElementById("controller-b-select"),
  seedLabel: document.getElementById("seed-label"),
  seedSelect: document.getElementById("seed-select"),
  modeOverlayBtn: document.getElementById("mode-overlay-btn"),
  modeStackedBtn: document.getElementById("mode-stacked-btn"),
  stageCanvas: document.getElementById("stage-canvas"),
  currentTimeLabel: document.getElementById("current-time-label"),
  totalTimeLabel: document.getElementById("total-time-label"),
  timelineSlider: document.getElementById("timeline-slider"),
  playPauseBtn: document.getElementById("play-pause-btn"),
  restartBtn: document.getElementById("restart-btn"),
  startFrameBtn: document.getElementById("start-frame-btn"),
  prevFrameBtn: document.getElementById("prev-frame-btn"),
  nextFrameBtn: document.getElementById("next-frame-btn"),
  endFrameBtn: document.getElementById("end-frame-btn"),
  speedButtons: Array.from(document.querySelectorAll(".speed-btn")),
  parityBanner: document.getElementById("parity-banner"),
  legendALabel: document.getElementById("legend-a-label"),
  legendBLabel: document.getElementById("legend-b-label"),
  positionCanvas: document.getElementById("chart-position"),
  angleCanvas: document.getElementById("chart-angle"),
  forceCanvas: document.getElementById("chart-force"),
  toggleRequestedForce: document.getElementById("toggle-requested-force"),
  frameTableBody: document.getElementById("frame-table-body"),
  frameTableTitle: document.getElementById("frame-table-title"),
  thAX: document.getElementById("th-a-x"),
  thBX: document.getElementById("th-b-x"),
  thATheta: document.getElementById("th-a-theta"),
  thBTheta: document.getElementById("th-b-theta"),
  thAForce: document.getElementById("th-a-force"),
  thBForce: document.getElementById("th-b-force"),
  dropOverlay: document.getElementById("drop-overlay"),
};

function getControllerDom(prefix) {
  return {
    card: document.getElementById(`card-${prefix}`),
    titleName: document.getElementById(`${prefix}-title-name`),
    intervalLabel: document.getElementById(`${prefix}-interval-label`),
    statusBadge: document.getElementById(`${prefix}-status-badge`),
    x: document.getElementById(`${prefix}-x`),
    v: document.getElementById(`${prefix}-v`),
    theta: document.getElementById(`${prefix}-theta`),
    omega: document.getElementById(`${prefix}-omega`),
    reqBox: document.getElementById(`${prefix}-req-box`),
    req: document.getElementById(`${prefix}-req`),
    stepWindow: document.getElementById(`${prefix}-step-window`),
    appBox: document.getElementById(`${prefix}-app-box`),
    app: document.getElementById(`${prefix}-app`),
    satPill: document.getElementById(`${prefix}-sat-pill`),
    satCount: document.getElementById(`${prefix}-sat-count`),
    reason: document.getElementById(`${prefix}-reason`),
    finalSummary: document.getElementById(`${prefix}-final-summary`),
  };
}

const ctrlDom = {
  a: getControllerDom("lqr"),
  b: getControllerDom("pid"),
};

function appendStrong(parent, text) {
  const strong = document.createElement("strong");
  strong.textContent = text;
  parent.appendChild(strong);
}

function appendText(parent, text) {
  parent.appendChild(document.createTextNode(text));
}

function showError(message) {
  if (!message) {
    dom.errorBanner.hidden = true;
    dom.errorBanner.textContent = "";
    return;
  }
  dom.errorBanner.hidden = false;
  dom.errorBanner.textContent = message;
}

function getActiveGroup() {
  if (!state.dataset) return null;
  return state.dataset.pairs.find((p) => p.key === state.selectedPairKey) || null;
}

function getActivePair() {
  const group = getActiveGroup();
  if (!group) return null;
  return buildActiveComparison(group, state.controllerAId, state.controllerBId);
}

function getPairsForSeed(seed) {
  if (!state.dataset) return [];
  return state.dataset.pairs.filter((p) => p.seed === seed);
}

function stopPlayback() {
  state.playing = false;
  state.lastTickMs = null;
  if (state.rafId !== null) {
    cancelAnimationFrame(state.rafId);
    state.rafId = null;
  }
  dom.playPauseBtn.textContent = "播放";
}

function startPlayback() {
  const pair = getActivePair();
  if (!pair || pair.duration_s <= 0) return;
  if (state.currentTime >= pair.duration_s - TIME_EPS) {
    state.currentTime = 0;
  }
  state.playing = true;
  state.lastTickMs = null;
  dom.playPauseBtn.textContent = "暂停";
  if (state.rafId === null) {
    state.rafId = requestAnimationFrame(onAnimationFrame);
  }
}

function onAnimationFrame(timestampMs) {
  state.rafId = null;
  if (!state.playing) return;
  const pair = getActivePair();
  if (!pair) {
    stopPlayback();
    return;
  }
  if (state.lastTickMs !== null) {
    const dtWall = Math.min(0.1, Math.max(0, (timestampMs - state.lastTickMs) / 1000));
    state.currentTime = Math.min(pair.duration_s, state.currentTime + dtWall * state.speed);
  }
  state.lastTickMs = timestampMs;
  renderFrame();

  if (state.currentTime >= pair.duration_s - TIME_EPS) {
    state.currentTime = pair.duration_s;
    renderFrame();
    stopPlayback();
    return;
  }
  state.rafId = requestAnimationFrame(onAnimationFrame);
}

function setTime(nextTime, { pause = false } = {}) {
  const pair = getActivePair();
  if (!pair) return;
  if (pause) {
    stopPlayback();
  }
  state.currentTime = Math.max(0, Math.min(pair.duration_s, nextTime));
  renderFrame();
}

function stepFrame(delta) {
  const pair = getActivePair();
  if (!pair || pair.timelineTimes.length === 0) return;
  stopPlayback();
  const times = pair.timelineTimes;
  let targetIdx = 0;

  if (delta > 0) {
    targetIdx = times.findIndex((t) => t > state.currentTime + TIME_EPS);
    if (targetIdx === -1) targetIdx = times.length - 1;
  } else {
    for (let i = times.length - 1; i >= 0; i -= 1) {
      if (times[i] < state.currentTime - TIME_EPS) {
        targetIdx = i;
        break;
      }
    }
  }
  setTime(times[targetIdx], { pause: true });
}

function updateControllerLabels(pair) {
  const labelA = pair?.controllerAId ? pair.controllerAId.toUpperCase() : "方法 A";
  const labelB = pair?.controllerBId ? pair.controllerBId.toUpperCase() : "方法 B";

  if (pair?.controllerAId && pair?.controllerBId) {
    dom.brandTitleText.textContent = `倒立摆 ${labelA} 与 ${labelB} 轨迹回放`;
    document.title = `${labelA} vs ${labelB} · 倒立摆轨迹回放 · Robot Control Lab`;
    dom.telemetryStack.setAttribute("aria-label", `${labelA} 与 ${labelB} 实时状态对比`);
  } else if (pair?.controllerAId) {
    dom.brandTitleText.textContent = `倒立摆 ${labelA} 轨迹回放`;
    document.title = `${labelA} · 倒立摆轨迹回放 · Robot Control Lab`;
    dom.telemetryStack.setAttribute("aria-label", `${labelA} 实时状态对比`);
  } else {
    dom.brandTitleText.textContent = "倒立摆轨迹对比回放";
    document.title = "倒立摆轨迹对比回放 · Robot Control Lab";
    dom.telemetryStack.setAttribute("aria-label", "双控制器实时状态对比");
  }

  ctrlDom.a.titleName.textContent = labelA;
  ctrlDom.b.titleName.textContent = labelB;
  dom.legendALabel.textContent = `${labelA} 实际`;
  dom.legendBLabel.textContent = `${labelB} 实际`;
  dom.thAX.textContent = `${labelA} x (m)`;
  dom.thBX.textContent = `${labelB} x (m)`;
  dom.thATheta.textContent = `${labelA} θ (°)`;
  dom.thBTheta.textContent = `${labelB} θ (°)`;
  dom.thAForce.textContent = `${labelA} 请求 / 实际 (N)`;
  dom.thBForce.textContent = `${labelB} 请求 / 实际 (N)`;
}

function updateControllerCard(slot, episode, sample, currentTime) {
  const ui = ctrlDom[slot];
  if (!episode || !sample) {
    ui.card.classList.remove("ended-failure");
    ui.intervalLabel.textContent = "无记录";
    ui.statusBadge.className = "status-badge neutral";
    ui.statusBadge.textContent = "缺失";
    ui.x.textContent = "—";
    ui.v.textContent = "v = —";
    ui.theta.textContent = "—";
    ui.omega.textContent = "ω = —";
    ui.req.textContent = "—";
    ui.app.textContent = "—";
    ui.stepWindow.textContent = "当前配对未包含该控制器";
    ui.satCount.textContent = "饱和 —";
    ui.satPill.hidden = true;
    ui.appBox.classList.remove("saturated");
    ui.reason.textContent = "—";
    ui.finalSummary.textContent = "—";
    return;
  }

  const sMeta = statusMeta(episode.status);
  const rMeta = reasonMeta(episode.reason);
  const frozenPastEnd = sample.ended && currentTime > episode.endTime_s + TIME_EPS;

  ui.statusBadge.className = `status-badge ${sMeta.badge}`;
  ui.statusBadge.textContent = frozenPastEnd
    ? `${sMeta.full} · 已冻结`
    : sample.ended
      ? `${sMeta.full} · 已结束`
      : sMeta.full;
  ui.card.classList.toggle("ended-failure", sample.ended && episode.status === "failure");

  ui.intervalLabel.textContent = sample.isInitial
    ? `首帧 0 / ${episode.traceCount}`
    : frozenPastEnd
      ? `末帧冻结 #${sample.step + 1} / ${episode.traceCount}`
      : `区间 #${sample.step + 1} / ${episode.traceCount}`;

  ui.x.textContent = `${formatSigned(sample.x, 5)} m`;
  ui.v.textContent = `v = ${formatSigned(sample.v, 4)} m/s`;
  ui.theta.textContent = `${formatSigned(sample.theta_deg, 2)}°`;
  ui.omega.textContent = `ω = ${formatSigned(sample.omega_deg_s, 2)} °/s (${formatSigned(sample.theta_rad, 4)} rad)`;

  if (sample.isInitial) {
    ui.req.textContent = "—";
    ui.app.textContent = "—";
    ui.stepWindow.textContent = "初始帧 (initial_state)";
    ui.satPill.hidden = true;
    ui.appBox.classList.remove("saturated");
  } else {
    ui.req.textContent = `${formatSigned(sample.requested_action, 3)} N`;
    ui.app.textContent = `${formatSigned(sample.applied_action, 3)} N`;
    const distSuffix = sample.disturbance_n
      ? ` · 脉冲 ${formatSigned(sample.disturbance_n, 2)} N`
      : "";
    ui.stepWindow.textContent = frozenPastEnd
      ? `已于 ${episode.endTime_s.toFixed(6)} s 冻结（不外推）`
      : `区间 [${sample.intervalStart_s.toFixed(4)}s → ${sample.intervalEnd_s.toFixed(4)}s]${distSuffix}`;
    ui.satPill.hidden = !sample.saturated;
    ui.appBox.classList.toggle("saturated", sample.saturated);
  }

  const rec = episode.metrics?.recovery_time;
  const recSuffix =
    typeof rec === "number" && Number.isFinite(rec) ? ` · 恢复 ${rec.toFixed(3)} s` : "";
  ui.satCount.textContent = `全程限幅 ${episode.saturatedCount} / ${episode.traceCount} 次${recSuffix}`;
  ui.reason.textContent = rMeta.full;
  ui.finalSummary.textContent = `${episode.endTime_s.toFixed(6)} s · x = ${formatSigned(episode.finalFrame.x, 5)} m`;
}

function renderParityBanner(pair) {
  dom.parityBanner.replaceChildren();
  if (!pair) {
    dom.parityBanner.className = "parity-banner";
    dom.parityBanner.textContent = "尚未加载轨迹数据。";
    return;
  }
  const d = pair.diagnostics;
  if (!d.bothPresent) {
    dom.parityBanner.className = "parity-banner";
    const span = document.createElement("span");
    appendText(span, "工况 ");
    appendStrong(span, pair.scenario);
    appendText(span, ` (seed=${pair.seed}) 当前仅匹配到单侧控制器记录。`);
    dom.parityBanner.appendChild(span);
    return;
  }

  const left = document.createElement("span");
  const right = document.createElement("span");

  if (d.allPosesIdentical && d.allAppliedIdentical && d.requestedDiffCount > 0) {
    const appText =
      d.sharedConstantApplied !== null
        ? `全部 ${pair.epA.traceCount} 次实际施力均为 ${formatSigned(d.sharedConstantApplied, 2)} N`
        : `全部 ${pair.epA.traceCount} 次实际施力完全一致`;
    dom.parityBanner.className = "parity-banner highlight";
    appendStrong(left, "轨迹重合诊断：");
    appendText(
      left,
      `${d.requestedDiffCount} / ${pair.epA.traceCount} 次控制周期请求推力不同，但${appText}，故姿态全程重合（max |Δx| = 0.00000 m, max |Δθ| = 0.0000°）。`,
    );
    appendText(right, "末帧：");
    appendStrong(right, `${pair.duration_s.toFixed(6)} s`);
    appendText(right, " · ");
    appendStrong(right, `x = ${formatSigned(pair.epA.finalFrame.x, 5)} m`);
    dom.parityBanner.append(left, right);
    return;
  }

  dom.parityBanner.className = "parity-banner";
  appendText(left, "工况 ");
  appendStrong(left, pair.scenario);
  appendText(left, ` (seed=${pair.seed}) · 共用时长 `);
  appendStrong(left, `${pair.duration_s.toFixed(6)} s`);
  appendText(left, ` · 共同观测时段 [0 → ${d.overlapEnd_s.toFixed(6)} s] 关键帧最大差 |Δx| = `);
  appendStrong(left, `${d.maxAbsDx.toFixed(5)} m`);
  appendText(left, " · |Δθ| = ");
  appendStrong(left, `${d.maxAbsDThetaDeg.toFixed(3)}°`);
  if (d.unequalDuration) {
    appendText(left, "（较短轨迹提前结束后冻结不外推）");
  }

  appendText(
    right,
    `饱和次数：${pair.epA.controller_id} ${pair.epA.saturatedCount}/${pair.epA.traceCount} · ${pair.epB.controller_id} ${pair.epB.saturatedCount}/${pair.epB.traceCount}`,
  );
  dom.parityBanner.append(left, right);
}

function buildFrameTable(pair) {
  dom.frameTableBody.replaceChildren();
  state.activeRowIndex = -1;
  if (!pair) return;

  dom.frameTableTitle.textContent = `记录帧与控制区间逐帧核对 · ${pair.display.shortLabel} (${pair.scenario}, seed=${pair.seed} · 共 ${pair.timelineTimes.length} 个关键帧)`;

  const frag = document.createDocumentFragment();
  pair.timelineTimes.forEach((t, rowIdx) => {
    const pastEndA = Boolean(pair.epA) && t > pair.epA.endTime_s + TIME_EPS;
    const pastEndB = Boolean(pair.epB) && t > pair.epB.endTime_s + TIME_EPS;
    const sampleA = sampleEpisodeAtTime(pair.epA, t);
    const sampleB = sampleEpisodeAtTime(pair.epB, t);
    const tr = document.createElement("tr");
    tr.dataset.time = String(t);
    tr.dataset.rowIndex = String(rowIdx);

    const frameLabel = rowIdx === 0 ? "首帧 (init)" : `关键帧 #${rowIdx}`;
    const formatForcePair = (s, pastEnd) => {
      if (!s || s.isInitial) return "—";
      if (pastEnd) return "— (已结束)";
      const mark = s.saturated ? " !" : "";
      return `${formatSigned(s.requested_action, 3)} / ${formatSigned(s.applied_action, 3)}${mark}`;
    };

    const tdVals = [
      { text: frameLabel, cls: "" },
      { text: t.toFixed(6), cls: "" },
      { text: !sampleA ? "—" : pastEndA ? "— (冻结)" : formatSigned(sampleA.x, 5), cls: "col-lqr" },
      { text: !sampleB ? "—" : pastEndB ? "— (冻结)" : formatSigned(sampleB.x, 5), cls: "col-pid" },
      { text: !sampleA ? "—" : pastEndA ? "— (冻结)" : formatSigned(sampleA.theta_deg, 2), cls: "col-lqr" },
      { text: !sampleB ? "—" : pastEndB ? "— (冻结)" : formatSigned(sampleB.theta_deg, 2), cls: "col-pid" },
      {
        text: formatForcePair(sampleA, pastEndA),
        cls: !pastEndA && sampleA?.saturated ? "col-sat" : "col-lqr",
      },
      {
        text: formatForcePair(sampleB, pastEndB),
        cls: !pastEndB && sampleB?.saturated ? "col-sat" : "col-pid",
      },
    ];

    for (const cell of tdVals) {
      const td = document.createElement("td");
      td.textContent = cell.text;
      if (cell.cls) td.className = cell.cls;
      tr.appendChild(td);
    }

    tr.addEventListener("click", () => {
      setTime(t, { pause: true });
    });

    frag.appendChild(tr);
  });

  dom.frameTableBody.appendChild(frag);
}

function highlightClosestTableRow(pair) {
  if (!pair || pair.timelineTimes.length === 0) return;
  const times = pair.timelineTimes;
  let bestIdx = 0;
  let bestDist = Infinity;
  for (let i = 0; i < times.length; i += 1) {
    const dist = Math.abs(times[i] - state.currentTime);
    if (dist < bestDist) {
      bestDist = dist;
      bestIdx = i;
    }
  }
  if (bestIdx === state.activeRowIndex) return;
  const rows = dom.frameTableBody.children;
  if (state.activeRowIndex >= 0 && rows[state.activeRowIndex]) {
    rows[state.activeRowIndex].classList.remove("active-row");
  }
  if (rows[bestIdx]) {
    rows[bestIdx].classList.add("active-row");
  }
  state.activeRowIndex = bestIdx;
}

function renderControllerSelectors() {
  const group = getActiveGroup();
  const ids = group?.controllerIds?.length ? group.controllerIds : (state.dataset?.controllerIds || []);

  const populate = (selectEl, selectedId) => {
    selectEl.replaceChildren();
    for (const id of ids) {
      const opt = document.createElement("option");
      opt.value = id;
      opt.textContent = id;
      if (id === selectedId) opt.selected = true;
      selectEl.appendChild(opt);
    }
    selectEl.disabled = ids.length <= 1;
  };

  if (ids.length > 0 && !ids.includes(state.controllerAId)) {
    [state.controllerAId, state.controllerBId] = pickDefaultControllerPair(ids);
  }
  if (ids.length > 1 && (!state.controllerBId || !ids.includes(state.controllerBId))) {
    state.controllerBId = ids.find((id) => id !== state.controllerAId) || ids[0];
  } else if (ids.length <= 1) {
    state.controllerBId = null;
  }

  populate(dom.controllerASelect, state.controllerAId);
  populate(dom.controllerBSelect, state.controllerBId);
}

function renderScenarioButtons() {
  dom.scenarioButtons.replaceChildren();
  const pairs = getPairsForSeed(state.selectedSeed);

  for (const group of pairs) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = `scenario-btn${group.key === state.selectedPairKey ? " active" : ""}`;
    btn.dataset.pairKey = group.key;
    btn.dataset.scenario = group.scenario;

    const angleSpan = document.createElement("span");
    angleSpan.className = "scenario-angle";
    angleSpan.textContent = group.display.shortLabel;

    const epA = state.controllerAId ? group.controllers.get(state.controllerAId) || null : null;
    const epB = state.controllerBId ? group.controllers.get(state.controllerBId) || null : null;
    const statusInfo = summarizePairStatus(epA, epB);

    const tagSpan = document.createElement("span");
    tagSpan.className = `scenario-tag${statusInfo.tone ? ` ${statusInfo.tone}` : ""}`;
    tagSpan.textContent = statusInfo.text;

    btn.append(angleSpan, tagSpan);
    btn.addEventListener("click", () => selectPair(group.key));
    dom.scenarioButtons.appendChild(btn);
  }
}

function renderSeedSelector() {
  dom.seedSelect.replaceChildren();
  if (!state.dataset) return;
  for (const seed of state.dataset.seeds) {
    const opt = document.createElement("option");
    opt.value = String(seed);
    opt.textContent = `seed = ${seed}`;
    if (seed === state.selectedSeed) opt.selected = true;
    dom.seedSelect.appendChild(opt);
  }
  dom.seedSelect.disabled = state.dataset.seeds.length <= 1;
}

function refreshActiveComparison({ resetTime = true } = {}) {
  stopPlayback();
  if (resetTime) {
    state.currentTime = 0;
  }
  renderControllerSelectors();
  const pair = getActivePair();
  if (pair && state.currentTime > pair.duration_s) {
    state.currentTime = pair.duration_s;
  }
  updateControllerLabels(pair);
  renderScenarioButtons();
  renderParityBanner(pair);
  buildFrameTable(pair);
  renderFrame();
}

function selectPair(pairKey) {
  state.selectedPairKey = pairKey;
  refreshActiveComparison({ resetTime: true });
}

function renderFrame() {
  const pair = getActivePair();
  if (!pair) {
    dom.currentTimeLabel.textContent = "0.000000 s";
    dom.totalTimeLabel.textContent = "/ 0.000000 s";
    dom.timelineSlider.value = "0";
    renderStageCanvas(dom.stageCanvas, {
      pair: null,
      sampleA: null,
      sampleB: null,
      viewMode: state.viewMode,
      currentTime: 0,
    });
    updateControllerCard("a", null, null, 0);
    updateControllerCard("b", null, null, 0);
    return;
  }

  const t = Math.max(0, Math.min(pair.duration_s, state.currentTime));
  const sampleA = sampleEpisodeAtTime(pair.epA, t);
  const sampleB = sampleEpisodeAtTime(pair.epB, t);

  dom.currentTimeLabel.textContent = `${t.toFixed(6)} s`;
  dom.totalTimeLabel.textContent = `/ ${pair.duration_s.toFixed(6)} s`;
  const ratio = pair.duration_s > 0 ? t / pair.duration_s : 0;
  dom.timelineSlider.value = String(Math.round(ratio * SLIDER_MAX));

  updateControllerCard("a", pair.epA, sampleA, t);
  updateControllerCard("b", pair.epB, sampleB, t);

  renderStageCanvas(dom.stageCanvas, {
    pair,
    sampleA,
    sampleB,
    viewMode: state.viewMode,
    currentTime: t,
  });

  renderCharts(
    {
      positionCanvas: dom.positionCanvas,
      angleCanvas: dom.angleCanvas,
      forceCanvas: dom.forceCanvas,
    },
    {
      pair,
      sampleA,
      sampleB,
      currentTime: t,
      showRequestedForce: state.showRequestedForce,
    },
  );

  highlightClosestTableRow(pair);
}

function applyDataset(text, sourceLabel) {
  const parsed = parseEpisodesDataset(text, sourceLabel);
  showError("");
  stopPlayback();
  state.dataset = parsed;
  state.selectedSeed = parsed.seeds[0];
  [state.controllerAId, state.controllerBId] = pickDefaultControllerPair(parsed.controllerIds);
  const seedPairs = getPairsForSeed(state.selectedSeed);
  state.selectedPairKey = seedPairs.length > 0 ? seedPairs[0].key : null;
  state.currentTime = 0;

  dom.sourceChip.textContent = `${sourceLabel} · ${parsed.episodeCount} 条记录 / ${parsed.pairs.length} 组配对`;
  dom.sourceChip.title = `${sourceLabel} (${parsed.episodeCount} 条记录)`;

  renderSeedSelector();
  refreshActiveComparison({ resetTime: true });
}

function decodeSourceHeader(rawHeader, encodingHeader) {
  if (!rawHeader) return "默认 episodes.jsonl";
  if (encodingHeader === "utf-8-percent") {
    try {
      return decodeURIComponent(rawHeader);
    } catch {
      return rawHeader;
    }
  }
  return rawHeader;
}

async function loadDefaultEpisodes() {
  if (window.location.protocol === "file:") {
    dom.sourceChip.textContent = "本地直开模式：请选择 episodes.jsonl 文件";
    renderFrame();
    return;
  }
  try {
    const response = await fetch("./api/default-episodes", { cache: "no-store" });
    if (!response.ok) {
      state.defaultAvailable = false;
      dom.reloadDefaultBtn.hidden = true;
      dom.sourceChip.textContent = "未配置默认记录：请选择本地 JSONL 文件";
      renderFrame();
      return;
    }
    const sourceHeader = decodeSourceHeader(
      response.headers.get("X-Episodes-Source"),
      response.headers.get("X-Episodes-Source-Encoding"),
    );
    const text = await response.text();
    state.defaultAvailable = true;
    dom.reloadDefaultBtn.hidden = false;
    const shortName = sourceHeader.split(/[\\/]/).slice(-2).join("/");
    applyDataset(text, shortName || sourceHeader);
    dom.sourceChip.title = sourceHeader;
  } catch (err) {
    state.defaultAvailable = false;
    dom.reloadDefaultBtn.hidden = true;
    dom.sourceChip.textContent = "请选择本地 JSONL 文件";
    showError(`加载默认数据失败：${err.message}`);
    renderFrame();
  }
}

async function loadLocalFile(file) {
  if (!file) return;
  try {
    const text = await file.text();
    applyDataset(text, `本地文件: ${file.name}`);
  } catch (err) {
    showError(`解析文件 "${file.name}" 失败：${err.message}`);
  }
}

function attachChartScrubber(canvas) {
  let dragging = false;
  const scrubToClientX = (clientX) => {
    const geom = canvas.__plotGeom;
    const pair = getActivePair();
    if (!geom || !pair) return;
    const rect = canvas.getBoundingClientRect();
    const x = clientX - rect.left;
    const frac = Math.max(0, Math.min(1, (x - geom.left) / geom.width));
    setTime(frac * pair.duration_s, { pause: true });
  };

  canvas.addEventListener("pointerdown", (ev) => {
    dragging = true;
    canvas.setPointerCapture(ev.pointerId);
    scrubToClientX(ev.clientX);
  });
  canvas.addEventListener("pointermove", (ev) => {
    if (!dragging) return;
    scrubToClientX(ev.clientX);
  });
  canvas.addEventListener("pointerup", (ev) => {
    if (!dragging) return;
    dragging = false;
    canvas.releasePointerCapture(ev.pointerId);
  });
  canvas.addEventListener("pointercancel", () => {
    dragging = false;
  });
}

function bindEvents() {
  dom.fileInput.addEventListener("change", (ev) => {
    const file = ev.target.files?.[0];
    if (file) {
      loadLocalFile(file);
    }
    ev.target.value = "";
  });

  dom.reloadDefaultBtn.addEventListener("click", () => {
    loadDefaultEpisodes();
  });

  dom.controllerASelect.addEventListener("change", (ev) => {
    const nextA = ev.target.value;
    if (nextA === state.controllerBId) {
      state.controllerBId = state.controllerAId;
    }
    state.controllerAId = nextA;
    refreshActiveComparison({ resetTime: false });
  });

  dom.controllerBSelect.addEventListener("change", (ev) => {
    const nextB = ev.target.value;
    if (nextB === state.controllerAId) {
      state.controllerAId = state.controllerBId;
    }
    state.controllerBId = nextB;
    refreshActiveComparison({ resetTime: false });
  });

  dom.seedSelect.addEventListener("change", (ev) => {
    const currentGroup = getActiveGroup();
    const prevScenario = currentGroup?.scenario ?? null;
    state.selectedSeed = Number(ev.target.value);
    const pairs = getPairsForSeed(state.selectedSeed);
    const sameScenario = pairs.find((p) => p.scenario === prevScenario);
    if (sameScenario) {
      selectPair(sameScenario.key);
    } else if (pairs.length > 0) {
      selectPair(pairs[0].key);
    }
  });

  const setViewMode = (mode) => {
    state.viewMode = mode;
    dom.modeOverlayBtn.classList.toggle("active", mode === "overlay");
    dom.modeStackedBtn.classList.toggle("active", mode === "stacked");
    dom.stageCanvas.classList.toggle("stacked", mode === "stacked");
    renderFrame();
  };
  dom.modeOverlayBtn.addEventListener("click", () => setViewMode("overlay"));
  dom.modeStackedBtn.addEventListener("click", () => setViewMode("stacked"));

  dom.playPauseBtn.addEventListener("click", () => {
    if (state.playing) stopPlayback();
    else startPlayback();
  });

  dom.restartBtn.addEventListener("click", () => {
    setTime(0, { pause: true });
    startPlayback();
  });

  dom.startFrameBtn.addEventListener("click", () => {
    setTime(0, { pause: true });
  });

  dom.prevFrameBtn.addEventListener("click", () => stepFrame(-1));
  dom.nextFrameBtn.addEventListener("click", () => stepFrame(1));

  dom.endFrameBtn.addEventListener("click", () => {
    const pair = getActivePair();
    if (pair) setTime(pair.duration_s, { pause: true });
  });

  dom.timelineSlider.addEventListener("input", (ev) => {
    const pair = getActivePair();
    if (!pair) return;
    const raw = Number(ev.target.value);
    const t = (raw / SLIDER_MAX) * pair.duration_s;
    setTime(t, { pause: true });
  });

  for (const btn of dom.speedButtons) {
    btn.addEventListener("click", () => {
      state.speed = Number(btn.dataset.speed);
      for (const other of dom.speedButtons) {
        other.classList.toggle("active", other === btn);
      }
    });
  }

  dom.toggleRequestedForce.addEventListener("change", (ev) => {
    state.showRequestedForce = Boolean(ev.target.checked);
    renderFrame();
  });

  attachChartScrubber(dom.positionCanvas);
  attachChartScrubber(dom.angleCanvas);
  attachChartScrubber(dom.forceCanvas);

  // Drag-and-drop JSONL anywhere on the window
  let dragDepth = 0;
  window.addEventListener("dragenter", (ev) => {
    ev.preventDefault();
    dragDepth += 1;
    dom.dropOverlay.hidden = false;
  });
  window.addEventListener("dragover", (ev) => {
    ev.preventDefault();
  });
  window.addEventListener("dragleave", () => {
    dragDepth = Math.max(0, dragDepth - 1);
    if (dragDepth === 0) dom.dropOverlay.hidden = true;
  });
  window.addEventListener("drop", (ev) => {
    ev.preventDefault();
    dragDepth = 0;
    dom.dropOverlay.hidden = true;
    const file = ev.dataTransfer?.files?.[0];
    if (file) loadLocalFile(file);
  });

  // Keyboard shortcuts
  window.addEventListener("keydown", (ev) => {
    if (ev.target && ["INPUT", "SELECT", "TEXTAREA", "BUTTON"].includes(ev.target.tagName)) {
      if (ev.code === "Space" && ev.target.tagName === "INPUT" && ev.target.type === "range") {
        ev.preventDefault();
        if (state.playing) stopPlayback();
        else startPlayback();
      }
      return;
    }
    if (ev.code === "Space") {
      ev.preventDefault();
      if (state.playing) stopPlayback();
      else startPlayback();
    } else if (ev.code === "ArrowRight") {
      ev.preventDefault();
      stepFrame(1);
    } else if (ev.code === "ArrowLeft") {
      ev.preventDefault();
      stepFrame(-1);
    } else if (ev.key === "r" || ev.key === "R") {
      ev.preventDefault();
      setTime(0, { pause: true });
      startPlayback();
    }
  });

  window.addEventListener("resize", () => {
    renderFrame();
  });
}

// Expose read-only inspection handle for verification / debugging without mutating physics
window.__cartpoleReplay = {
  getState: () => {
    const pair = getActivePair();
    const { sampleA, sampleB, lqrSample, pidSample } = resolveSelectedControllerSamples(
      pair,
      state.currentTime,
    );
    return {
      sourceLabel: state.dataset?.sourceLabel ?? null,
      episodeCount: state.dataset?.episodeCount ?? 0,
      pairCount: state.dataset?.pairs.length ?? 0,
      controllerIds: state.dataset?.controllerIds ?? [],
      controllerAId: pair?.controllerAId ?? null,
      controllerBId: pair?.controllerBId ?? null,
      selectedScenario: pair?.scenario ?? null,
      selectedSeed: pair?.seed ?? null,
      currentTime: state.currentTime,
      duration_s: pair?.duration_s ?? 0,
      playing: state.playing,
      speed: state.speed,
      viewMode: state.viewMode,
      sampleA,
      sampleB,
      lqrSample,
      pidSample,
      diagnostics: pair?.diagnostics ?? null,
    };
  },
};

bindEvents();
loadDefaultEpisodes();
