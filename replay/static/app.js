import {
  formatSigned,
  parseEpisodesDataset,
  reasonMeta,
  sampleEpisodeAtTime,
  statusMeta,
} from "./parser.js";
import { renderCharts, renderStageCanvas } from "./renderer.js";

const SLIDER_MAX = 10000;
const TIME_EPS = 1e-9;

const state = {
  dataset: null,
  defaultAvailable: false,
  selectedSeed: null,
  selectedPairKey: null,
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
  sourceChip: document.getElementById("source-chip"),
  fileInput: document.getElementById("jsonl-file-input"),
  reloadDefaultBtn: document.getElementById("reload-default-btn"),
  errorBanner: document.getElementById("error-banner"),
  scenarioButtons: document.getElementById("scenario-buttons"),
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
  positionCanvas: document.getElementById("chart-position"),
  angleCanvas: document.getElementById("chart-angle"),
  forceCanvas: document.getElementById("chart-force"),
  toggleRequestedForce: document.getElementById("toggle-requested-force"),
  frameTableBody: document.getElementById("frame-table-body"),
  frameTableTitle: document.getElementById("frame-table-title"),
  dropOverlay: document.getElementById("drop-overlay"),
};

function getControllerDom(prefix) {
  return {
    card: document.getElementById(`card-${prefix}`),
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
  lqr: getControllerDom("lqr"),
  pid: getControllerDom("pid"),
};

function showError(message) {
  if (!message) {
    dom.errorBanner.hidden = true;
    dom.errorBanner.textContent = "";
    return;
  }
  dom.errorBanner.hidden = false;
  dom.errorBanner.textContent = message;
}

function getActivePair() {
  if (!state.dataset) return null;
  return state.dataset.pairs.find((p) => p.key === state.selectedPairKey) || null;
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

function updateControllerCard(key, episode, sample) {
  const ui = ctrlDom[key];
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

  ui.statusBadge.className = `status-badge ${sMeta.badge}`;
  ui.statusBadge.textContent = sample.ended ? `${sMeta.full} · 已结束` : sMeta.full;
  ui.card.classList.toggle("ended-failure", sample.ended && episode.status === "failure");

  ui.intervalLabel.textContent = sample.isInitial
    ? `首帧 0 / ${episode.traceCount}`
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
    ui.stepWindow.textContent = `区间 [${sample.intervalStart_s.toFixed(4)}s → ${sample.intervalEnd_s.toFixed(4)}s]`;
    ui.satPill.hidden = !sample.saturated;
    ui.appBox.classList.toggle("saturated", sample.saturated);
  }

  ui.satCount.textContent = `全程限幅 ${episode.saturatedCount} / ${episode.traceCount} 次`;
  ui.reason.textContent = rMeta.full;
  ui.finalSummary.textContent = `${episode.endTime_s.toFixed(6)} s · x = ${formatSigned(episode.finalFrame.x, 5)} m`;
}

function renderParityBanner(pair) {
  if (!pair) {
    dom.parityBanner.className = "parity-banner";
    dom.parityBanner.textContent = "尚未加载轨迹数据。";
    return;
  }
  const d = pair.diagnostics;
  if (!d.bothPresent) {
    dom.parityBanner.className = "parity-banner";
    dom.parityBanner.textContent = `工况 ${pair.scenario} (seed=${pair.seed}) 仅包含单侧控制器记录。`;
    return;
  }

  if (d.allPosesIdentical && d.allAppliedIdentical && d.requestedDiffCount > 0) {
    const appText =
      d.sharedConstantApplied !== null
        ? `全部 ${pair.lqr.traceCount} 次实际施力均为 ${formatSigned(d.sharedConstantApplied, 2)} N`
        : `全部 ${pair.lqr.traceCount} 次实际施力完全一致`;
    dom.parityBanner.className = "parity-banner highlight";
    dom.parityBanner.innerHTML =
      `<span><strong>轨迹重合诊断：</strong>${d.requestedDiffCount} / ${pair.lqr.traceCount} 次控制周期请求推力不同，但${appText}，故姿态全程重合（max |Δx| = 0.00000 m, max |Δθ| = 0.0000°）。</span>` +
      `<span>末帧：<strong>${pair.duration_s.toFixed(6)} s</strong> · <strong>x = ${formatSigned(pair.lqr.finalFrame.x, 5)} m</strong></span>`;
    return;
  }

  dom.parityBanner.className = "parity-banner";
  dom.parityBanner.innerHTML =
    `<span>工况 <strong>${pair.scenario}</strong> (seed=${pair.seed}) · 共用时长 <strong>${pair.duration_s.toFixed(6)} s</strong> · 全程最大位置差 |Δx| = <strong>${d.maxAbsDx.toFixed(5)} m</strong> · 最大角差 |Δθ| = <strong>${d.maxAbsDThetaDeg.toFixed(3)}°</strong></span>` +
    `<span>饱和次数：LQR ${pair.lqr.saturatedCount}/${pair.lqr.traceCount} · PID ${pair.pid.saturatedCount}/${pair.pid.traceCount}</span>`;
}

function buildFrameTable(pair) {
  dom.frameTableBody.innerHTML = "";
  state.activeRowIndex = -1;
  if (!pair) return;

  dom.frameTableTitle.textContent = `记录帧与控制区间逐帧核对 · ${pair.display.shortLabel} (${pair.scenario}, seed=${pair.seed} · 共 ${pair.timelineTimes.length} 个关键帧)`;

  const frag = document.createDocumentFragment();
  pair.timelineTimes.forEach((t, rowIdx) => {
    const lqrS = sampleEpisodeAtTime(pair.lqr, t);
    const pidS = sampleEpisodeAtTime(pair.pid, t);
    const tr = document.createElement("tr");
    tr.dataset.time = String(t);
    tr.dataset.rowIndex = String(rowIdx);

    const frameLabel = rowIdx === 0 ? "首帧 (init)" : `区间 #${rowIdx}`;
    const formatForcePair = (s) => {
      if (!s) return "—";
      if (s.isInitial) return "—";
      const mark = s.saturated ? " !" : "";
      return `${formatSigned(s.requested_action, 3)} / ${formatSigned(s.applied_action, 3)}${mark}`;
    };

    const tdVals = [
      { text: frameLabel, cls: "" },
      { text: t.toFixed(6), cls: "" },
      { text: lqrS ? formatSigned(lqrS.x, 5) : "—", cls: "col-lqr" },
      { text: pidS ? formatSigned(pidS.x, 5) : "—", cls: "col-pid" },
      { text: lqrS ? formatSigned(lqrS.theta_deg, 2) : "—", cls: "col-lqr" },
      { text: pidS ? formatSigned(pidS.theta_deg, 2) : "—", cls: "col-pid" },
      { text: formatForcePair(lqrS), cls: lqrS?.saturated ? "col-sat" : "col-lqr" },
      { text: formatForcePair(pidS), cls: pidS?.saturated ? "col-sat" : "col-pid" },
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

function renderScenarioButtons() {
  dom.scenarioButtons.innerHTML = "";
  const pairs = getPairsForSeed(state.selectedSeed);

  for (const pair of pairs) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = `scenario-btn${pair.key === state.selectedPairKey ? " active" : ""}`;
    btn.dataset.pairKey = pair.key;
    btn.dataset.scenario = pair.scenario;

    const angleSpan = document.createElement("span");
    angleSpan.className = "scenario-angle";
    angleSpan.textContent = pair.display.shortLabel;

    const tagSpan = document.createElement("span");
    let tone = "";
    if (pair.lqr && pair.pid && pair.lqr.status === pair.pid.status) {
      if (pair.lqr.status === "success") tone = " ok";
      else if (pair.lqr.status === "timeout") tone = " warn";
      else if (pair.lqr.status === "failure") tone = " err";
    }
    tagSpan.className = `scenario-tag${tone}`;
    tagSpan.textContent = pair.pairStatusSummary;

    btn.appendChild(angleSpan);
    btn.appendChild(tagSpan);
    btn.addEventListener("click", () => selectPair(pair.key));
    dom.scenarioButtons.appendChild(btn);
  }
}

function renderSeedSelector() {
  dom.seedSelect.innerHTML = "";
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

function selectPair(pairKey) {
  stopPlayback();
  state.selectedPairKey = pairKey;
  state.currentTime = 0;
  const pair = getActivePair();
  renderScenarioButtons();
  renderParityBanner(pair);
  buildFrameTable(pair);
  renderFrame();
}

function renderFrame() {
  const pair = getActivePair();
  if (!pair) {
    dom.currentTimeLabel.textContent = "0.000000 s";
    dom.totalTimeLabel.textContent = "/ 0.000000 s";
    dom.timelineSlider.value = "0";
    renderStageCanvas(dom.stageCanvas, {
      pair: null,
      lqrSample: null,
      pidSample: null,
      viewMode: state.viewMode,
      currentTime: 0,
    });
    updateControllerCard("lqr", null, null);
    updateControllerCard("pid", null, null);
    return;
  }

  const t = Math.max(0, Math.min(pair.duration_s, state.currentTime));
  const lqrSample = sampleEpisodeAtTime(pair.lqr, t);
  const pidSample = sampleEpisodeAtTime(pair.pid, t);

  dom.currentTimeLabel.textContent = `${t.toFixed(6)} s`;
  dom.totalTimeLabel.textContent = `/ ${pair.duration_s.toFixed(6)} s`;
  const ratio = pair.duration_s > 0 ? t / pair.duration_s : 0;
  dom.timelineSlider.value = String(Math.round(ratio * SLIDER_MAX));

  updateControllerCard("lqr", pair.lqr, lqrSample);
  updateControllerCard("pid", pair.pid, pidSample);

  renderStageCanvas(dom.stageCanvas, {
    pair,
    lqrSample,
    pidSample,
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
      lqrSample,
      pidSample,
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
  const seedPairs = getPairsForSeed(state.selectedSeed);
  state.selectedPairKey = seedPairs.length > 0 ? seedPairs[0].key : null;
  state.currentTime = 0;

  dom.sourceChip.textContent = `${sourceLabel} · ${parsed.episodeCount} 条记录 / ${parsed.pairs.length} 组配对`;
  dom.sourceChip.title = `${sourceLabel} (${parsed.episodeCount} 条记录)`;

  renderSeedSelector();
  renderScenarioButtons();
  const activePair = getActivePair();
  renderParityBanner(activePair);
  buildFrameTable(activePair);
  renderFrame();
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
    const sourceHeader = response.headers.get("X-Episodes-Source") || "默认 episodes.jsonl";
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

  dom.seedSelect.addEventListener("change", (ev) => {
    state.selectedSeed = Number(ev.target.value);
    const pairs = getPairsForSeed(state.selectedSeed);
    if (pairs.length > 0) {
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
    return {
      sourceLabel: state.dataset?.sourceLabel ?? null,
      episodeCount: state.dataset?.episodeCount ?? 0,
      pairCount: state.dataset?.pairs.length ?? 0,
      selectedScenario: pair?.scenario ?? null,
      selectedSeed: pair?.seed ?? null,
      currentTime: state.currentTime,
      duration_s: pair?.duration_s ?? 0,
      playing: state.playing,
      speed: state.speed,
      viewMode: state.viewMode,
      lqrSample: pair ? sampleEpisodeAtTime(pair.lqr, state.currentTime) : null,
      pidSample: pair ? sampleEpisodeAtTime(pair.pid, state.currentTime) : null,
      diagnostics: pair?.diagnostics ?? null,
    };
  },
};

bindEvents();
loadDefaultEpisodes();
