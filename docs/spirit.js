"use strict";

/* -------------------- 导航栏与页面区块高亮 -------------------- */
const mast = document.querySelector(".mast");
const menu = mast.querySelector(".menu");
const links = [...mast.querySelectorAll("nav a")];

function setMenu(open) {
  mast.classList.toggle("open", open);
  menu.setAttribute("aria-expanded", String(open));
}

menu.addEventListener("click", () => setMenu(!mast.classList.contains("open")));
document.addEventListener("click", event => {
  if (!menu.contains(event.target)) setMenu(false);
});
document.addEventListener("keydown", event => {
  if (event.key === "Escape" && mast.classList.contains("open")) {
    setMenu(false);
    menu.focus();
  }
});

function markSection() {
  mast.classList.toggle("scrolled", window.scrollY > 35);
  const atEnd = window.innerHeight + window.scrollY >= document.body.scrollHeight - 2;
  let current = "#vision";
  for (const link of links) {
    const section = document.querySelector(link.hash);
    if (section && section.getBoundingClientRect().top <= 92) {
      current = link.hash;
    }
  }
  if (atEnd) {
    current = location.hash === "#roadmap" ? "#roadmap" : "#developers";
  }
  for (const link of links) {
    if (link.hash === current) link.setAttribute("aria-current", "location");
    else link.removeAttribute("aria-current");
  }
}

window.addEventListener("scroll", markSection, { passive: true });
window.addEventListener("resize", markSection);
window.addEventListener("hashchange", markSection);
markSection();

/* -------------------- 控制实验室选项卡与命令复制 -------------------- */
const models = [...document.querySelectorAll(".models button")];
const command = document.querySelector("#demo");
const note = document.querySelector("#command-note");
const copy = document.querySelector("#copy");
const cartpoleCommand = command.textContent;
const cartpoleNote = note.textContent;

function showTask(button) {
  for (const option of models) {
    option.setAttribute("aria-pressed", String(option === button));
    document.getElementById(option.getAttribute("aria-controls")).hidden = option !== button;
  }
  const task = button.getAttribute("aria-controls");
  command.textContent = task === "cartpole" ? cartpoleCommand :
    `python -m robot_control_lab demo --task ${task} --out runs/${task}-01`;
  note.textContent = task === "cartpole" ? cartpoleNote :
    "安装项目（pip install \".[linear]\"）后可直接运行。每次运行请指定新的输出目录。";
  copy.textContent = "复制命令";
  markSection();
}

models.forEach(button => button.addEventListener("click", () => showTask(button)));

copy.addEventListener("click", async () => {
  const text = command.textContent;
  try {
    await navigator.clipboard.writeText(text);
    if (text === command.textContent) copy.textContent = "已复制";
  } catch {
    if (text !== command.textContent) return;
    const range = document.createRange();
    range.selectNodeContents(command);
    const selection = window.getSelection();
    selection.removeAllRanges();
    selection.addRange(range);
    copy.textContent = "请手动复制";
  }
});

/* -------------------- 首屏与全场景骨骼驱动真运动演示 -------------------- */
(function initCubiniRigUI() {
  const api = window.SpiritReels;
  const photos = [...document.querySelectorAll(".panorama img")];
  const heroBtns = [...document.querySelectorAll(".frames button")];
  const heroHeading = document.querySelector(".vision h1");
  const heroCaption = document.querySelector(".vision .caption");
  const heroCanvas = document.querySelector("#hero-canvas");
  const heroMotionToggle = document.querySelector("#hero-motion-toggle");
  const heroWatchBtn = document.querySelector("#hero-watch-btn");

  const reelTabs = [...document.querySelectorAll(".reel-tabs button")];
  const reelCards = [...document.querySelectorAll(".reel-card")];
  const reelCanvas = document.querySelector("#reel-canvas");
  const cinemaViewport = document.querySelector("#cinema-viewport");
  const cinemaHudTop = document.querySelector("#cinema-hud-top");
  const orbitHint = document.querySelector("#orbit-hint");
  const playBtn = document.querySelector("#reel-play");
  const rateBtn = document.querySelector("#reel-rate");
  const cleanBtn = document.querySelector("#reel-clean");
  const resetCamBtn = document.querySelector("#reel-reset-cam");
  const exportBtn = document.querySelector("#reel-export");
  const scrub = document.querySelector("#reel-scrub");
  const timecode = document.querySelector("#reel-timecode");
  const exportStatus = document.querySelector("#export-status");
  const actButtons = [...document.querySelectorAll("#reel-acts button")];
  const metricLabels = [0, 1, 2].map(i => document.querySelector(`#metric-label-${i}`));
  const metricVals = [0, 1, 2].map(i => document.querySelector(`#metric-val-${i}`));

  if (!api || !reelCanvas) return;

  const { DURATION, REELS, CubiniRigEngine, pickVideoMime } = api;
  const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const engine = new CubiniRigEngine();
  const heroCtx = heroCanvas ? heroCanvas.getContext("2d") : null;
  const reelCtx = reelCanvas.getContext("2d");

  let heroIdx = 0;
  let heroTime = 0.6;
  let heroPlaying = !reducedMotion;

  let activeIdx = 0;
  let simTime = 0.0;
  let playing = !reducedMotion;
  let rate = 1.0;
  let cleanMode = false;
  let orbit = { yaw: 0, pitch: 0, zoom: 1.0 };

  let heroVisible = true;
  let cinemaVisible = true;
  let recording = null;

  function formatTime(sec) {
    const s = Math.max(0, Math.min(DURATION, sec));
    return `00:${s.toFixed(1).padStart(4, "0")}`;
  }

  function updateCamResetUI() {
    const moved = Math.abs(orbit.yaw) > 0.01 || Math.abs(orbit.pitch) > 0.01 || Math.abs(orbit.zoom - 1) > 0.01;
    resetCamBtn.hidden = !moved;
  }

  function setHeroScene(index, syncTime = true) {
    heroIdx = (index + REELS.length) % REELS.length;
    const reel = REELS[heroIdx];
    heroBtns.forEach((btn, i) => {
      btn.setAttribute("aria-pressed", String(i === heroIdx));
      if (photos[i]) {
        photos[i].classList.toggle("shown", i === heroIdx);
        photos[i].setAttribute("aria-hidden", String(i !== heroIdx));
      }
    });
    if (heroHeading) heroHeading.textContent = reel.heroHeading;
    if (heroCaption) heroCaption.textContent = reel.heroCaption;
    if (syncTime) heroTime = 0.6;
    renderHeroFrame();
  }

  function selectReel(index, autoPlay = false) {
    if (recording) stopRecording(true);
    activeIdx = (index + REELS.length) % REELS.length;
    const reel = REELS[activeIdx];
    simTime = 0.0;
    orbit = { yaw: 0, pitch: 0, zoom: 1.0 };
    updateCamResetUI();

    reelTabs.forEach((btn, i) => btn.setAttribute("aria-selected", String(i === activeIdx)));
    reelCards.forEach((card, i) => card.classList.toggle("is-active", i === activeIdx));

    reel.metricLabels.forEach((lbl, i) => {
      if (metricLabels[i]) metricLabels[i].textContent = lbl;
    });
    reel.acts.forEach((act, i) => {
      if (actButtons[i]) actButtons[i].textContent = act.label;
    });

    if (autoPlay) {
      playing = true;
      playBtn.textContent = "暂停";
    }
    scrub.value = "0";
    renderCinemaFrame();
  }

  function renderHeroFrame() {
    if (!heroCtx) return;
    engine.renderToCanvas(heroCtx, heroCanvas.width, heroCanvas.height, heroIdx, heroTime, { isHero: true });
    heroCanvas.classList.add("active");
  }

  function renderCinemaFrame() {
    const info = engine.renderToCanvas(reelCtx, reelCanvas.width, reelCanvas.height, activeIdx, simTime, {
      clean: cleanMode,
      orbit,
    });
    if (info) {
      actButtons.forEach((btn, idx) => btn.setAttribute("aria-pressed", String(idx === info.actIdx)));
      info.metrics.forEach((val, idx) => {
        if (metricVals[idx]) metricVals[idx].textContent = val;
      });
    }
    timecode.textContent = `${formatTime(simTime)} / ${formatTime(DURATION)}`;
    scrub.value = simTime.toFixed(2);
  }

  // 为三联画按 1280×720 等比缩放渲染三张高清合成关键帧（草径疾行 / 六轮列车合体 / 跨谷悬拍）
  function renderGalleryThumbnails() {
    const sampleTimes = [1.8, 8.3, 7.6];
    document.querySelectorAll(".thumb-canvas").forEach(thumb => {
      const idx = Number(thumb.dataset.thumbIdx);
      const tCtx = thumb.getContext("2d");
      tCtx.save();
      tCtx.setTransform(thumb.width / 1280, 0, 0, thumb.height / 720, 0, 0);
      engine.renderToCanvas(tCtx, 1280, 720, idx, sampleTimes[idx], { isHero: true });
      tCtx.restore();
      thumb.classList.add("ready");
    });
  }

  engine.onAssetLoaded = () => {
    renderHeroFrame();
    renderCinemaFrame();
    renderGalleryThumbnails();
  };

  /* -------------------- 一键导出高清 .webm 视频 -------------------- */
  function startRecording(reelIdx = activeIdx) {
    const mime = pickVideoMime();
    if (!mime || typeof reelCanvas.captureStream !== "function") {
      exportStatus.textContent = "当前浏览器不支持 MediaRecorder，建议使用最新版 Edge / Chrome 导出";
      return;
    }
    if (recording) {
      stopRecording(true);
      return;
    }
    if (reelIdx !== activeIdx) selectReel(reelIdx, false);

    orbit = { yaw: 0, pitch: 0, zoom: 1.0 };
    updateCamResetUI();
    rate = 1.0;
    rateBtn.textContent = "1.0×";
    simTime = 0.0;
    playing = true;
    playBtn.textContent = "暂停";
    renderCinemaFrame();

    let stream;
    try {
      stream = reelCanvas.captureStream(30);
    } catch {
      exportStatus.textContent = "浏览器限制 file:// 直接录屏，请通过官网或本地 http.server 打开后导出 .webm";
      return;
    }

    const chunks = [];
    const recorder = new MediaRecorder(stream, {
      mimeType: mime,
      videoBitsPerSecond: 7500000,
    });
    const reel = REELS[activeIdx];

    recorder.ondataavailable = ev => {
      if (ev.data && ev.data.size > 0) chunks.push(ev.data);
    };
    recorder.onstop = () => {
      const aborted = recording && recording.aborted;
      recording = null;
      exportBtn.classList.remove("recording");
      exportBtn.textContent = "导出 .webm";
      if (aborted || chunks.length === 0) {
        exportStatus.textContent = "已取消录制";
        return;
      }
      const blob = new Blob(chunks, { type: mime });
      const url = URL.createObjectURL(blob);
      const link = document.createElement("a");
      link.href = url;
      link.download = reel.fileName;
      document.body.appendChild(link);
      link.click();
      link.remove();
      setTimeout(() => URL.revokeObjectURL(url), 10000);
      exportStatus.textContent = `已导出 ${reel.fileName} (${(blob.size / 1048576).toFixed(1)} MB)`;
    };

    recording = { recorder, aborted: false };
    exportBtn.classList.add("recording");
    exportBtn.textContent = "停止录制 0%";
    exportStatus.textContent = `正在录制 ${reel.title}（12 秒）…`;
    recorder.start(250);
  }

  function stopRecording(aborted = false) {
    if (!recording) return;
    recording.aborted = aborted;
    if (recording.recorder.state !== "inactive") {
      recording.recorder.stop();
    }
  }

  /* -------------------- 交互绑定 -------------------- */
  heroBtns.forEach(btn => {
    btn.addEventListener("click", () => setHeroScene(Number(btn.dataset.reel)));
  });
  document.querySelectorAll(".arrows button[data-step]").forEach(btn => {
    btn.addEventListener("click", () => setHeroScene(heroIdx + Number(btn.dataset.step)));
  });
  if (heroWatchBtn) {
    heroWatchBtn.addEventListener("click", () => selectReel(heroIdx, true));
  }
  if (heroMotionToggle) {
    heroMotionToggle.addEventListener("click", () => {
      heroPlaying = !heroPlaying;
      heroMotionToggle.setAttribute("aria-pressed", String(heroPlaying));
      heroMotionToggle.textContent = heroPlaying ? "❚❚" : "▶";
    });
  }

  reelTabs.forEach(tab => {
    tab.addEventListener("click", () => selectReel(Number(tab.dataset.reelIdx), true));
  });

  document.querySelectorAll("[data-play-reel]").forEach(btn => {
    btn.addEventListener("click", () => {
      selectReel(Number(btn.dataset.playReel), true);
      cinemaViewport.scrollIntoView({ behavior: "smooth", block: "center" });
    });
  });
  document.querySelectorAll("[data-export-reel]").forEach(btn => {
    btn.addEventListener("click", () => {
      const idx = Number(btn.dataset.exportReel);
      cinemaViewport.scrollIntoView({ behavior: "smooth", block: "center" });
      startRecording(idx);
    });
  });

  playBtn.addEventListener("click", () => {
    playing = !playing;
    playBtn.textContent = playing ? "暂停" : "播放";
  });

  const rates = [0.5, 1.0, 1.5];
  rateBtn.addEventListener("click", () => {
    const next = rates[(rates.indexOf(rate) + 1) % rates.length];
    rate = next;
    rateBtn.textContent = rate.toFixed(1) + "×";
  });

  cleanBtn.addEventListener("click", () => {
    cleanMode = !cleanMode;
    cleanBtn.setAttribute("aria-pressed", String(cleanMode));
    cinemaHudTop.classList.toggle("hidden-hud", cleanMode);
    renderCinemaFrame();
  });

  resetCamBtn.addEventListener("click", () => {
    orbit = { yaw: 0, pitch: 0, zoom: 1.0 };
    updateCamResetUI();
    renderCinemaFrame();
  });

  exportBtn.addEventListener("click", () => startRecording(activeIdx));

  scrub.addEventListener("input", () => {
    simTime = Number(scrub.value);
    renderCinemaFrame();
  });

  actButtons.forEach((btn, idx) => {
    btn.addEventListener("click", () => {
      const act = REELS[activeIdx].acts[idx];
      if (!act) return;
      simTime = act.jump;
      renderCinemaFrame();
    });
  });

  let drag = null;
  cinemaViewport.addEventListener("pointerdown", ev => {
    if (ev.button !== 0 && ev.pointerType === "mouse") return;
    ev.preventDefault();
    const sel = window.getSelection();
    if (sel) sel.removeAllRanges();
    drag = { x: ev.clientX, y: ev.clientY, yaw: orbit.yaw, pitch: orbit.pitch };
    cinemaViewport.classList.add("dragging");
    document.body.classList.add("is-dragging");
    cinemaViewport.setPointerCapture(ev.pointerId);
    if (orbitHint) orbitHint.hidden = true;
  });
  cinemaViewport.addEventListener("pointermove", ev => {
    if (!drag) return;
    orbit.yaw = Math.max(-1.1, Math.min(1.1, drag.yaw + (ev.clientX - drag.x) * 0.005));
    orbit.pitch = Math.max(-0.85, Math.min(0.85, drag.pitch + (ev.clientY - drag.y) * 0.005));
    updateCamResetUI();
    if (!playing) renderCinemaFrame();
  });
  const endDrag = () => {
    drag = null;
    cinemaViewport.classList.remove("dragging");
    document.body.classList.remove("is-dragging");
  };
  cinemaViewport.addEventListener("pointerup", endDrag);
  cinemaViewport.addEventListener("pointercancel", endDrag);
  cinemaViewport.addEventListener("dblclick", () => {
    orbit = { yaw: 0, pitch: 0, zoom: 1.0 };
    updateCamResetUI();
    renderCinemaFrame();
  });
  cinemaViewport.addEventListener("wheel", ev => {
    if (!ev.ctrlKey && !ev.shiftKey) return;
    ev.preventDefault();
    orbit.zoom = Math.max(0.95, Math.min(1.3, orbit.zoom - Math.sign(ev.deltaY) * 0.06));
    updateCamResetUI();
    if (!playing) renderCinemaFrame();
  }, { passive: false });

  /* -------------------- 初始化与主循环 -------------------- */
  if (!heroPlaying && heroMotionToggle) {
    heroMotionToggle.setAttribute("aria-pressed", "false");
    heroMotionToggle.textContent = "▶";
  }
  if (!playing) playBtn.textContent = "播放";

  setHeroScene(0, true);
  selectReel(0, false);
  renderGalleryThumbnails();

  if ("IntersectionObserver" in window) {
    const heroSec = document.querySelector("#vision");
    const reelSec = document.querySelector("#promo-reels");
    const io = new IntersectionObserver(entries => {
      for (const e of entries) {
        if (e.target === heroSec) heroVisible = e.isIntersecting;
        if (e.target === reelSec) cinemaVisible = e.isIntersecting;
      }
    }, { threshold: 0.04 });
    if (heroSec) io.observe(heroSec);
    if (reelSec) io.observe(reelSec);
  }

  let lastStamp = performance.now();
  function tick(now) {
    const dt = Math.min(0.05, Math.max(0, (now - lastStamp) / 1000));
    lastStamp = now;

    if (heroVisible && heroPlaying && !recording) {
      heroTime += dt;
      if (heroTime >= DURATION) {
        setHeroScene(heroIdx + 1, true);
      } else {
        renderHeroFrame();
      }
    }

    if (cinemaVisible || recording) {
      if (playing) {
        const nextT = simTime + dt * rate;
        if (recording) {
          const pct = Math.min(100, Math.round((nextT / DURATION) * 100));
          exportBtn.textContent = `停止录制 ${pct}%`;
          if (nextT >= DURATION) {
            simTime = DURATION - 0.01;
            renderCinemaFrame();
            stopRecording(false);
          } else {
            simTime = nextT;
            renderCinemaFrame();
          }
        } else {
          simTime = nextT % DURATION;
          renderCinemaFrame();
        }
      }
    }
    requestAnimationFrame(tick);
  }

  requestAnimationFrame(tick);
})();
