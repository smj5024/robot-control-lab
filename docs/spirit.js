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

/* -------------------- 首屏与全场景三维运动演示 -------------------- */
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
  if (!engine.renderer) {
    const fallback=document.querySelector(".cinema-fallback");
    reelCanvas.hidden=true;
    reelCanvas.style.display="none";
    fallback.hidden=false;
    cinemaHudTop.style.display="none";
    document.querySelector(".cinema-controls").hidden=true;
    document.querySelector(".cinema-controls").style.display="none";
    const choose=i=>{
      photos.forEach((img,j)=>{
        img.classList.toggle("shown",i===j);
        img.setAttribute("aria-hidden",String(i!==j));
      });
      reelCards.forEach((card,j)=>card.classList.toggle("is-active",i===j));
      heroBtns.forEach((b,j)=>b.setAttribute("aria-pressed",i===j));
      reelTabs.forEach((b,j)=>b.setAttribute("aria-selected",i===j));
      heroHeading.textContent=REELS[i].heroHeading;
      heroCaption.textContent=REELS[i].heroCaption;
      fallback.querySelector("img").src=photos[i].src;
    };
    choose(0);
    heroBtns.forEach((b,i)=>b.onclick=()=>choose(i));
    reelTabs.forEach((b,i)=>b.onclick=()=>choose(i));
    document.querySelectorAll(".reel-card-actions,.arrows").forEach(el=>el.style.display="none");
    return;
  }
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
  const defaultView = (mode="follow")=>({yaw:0,pitch:0,zoom:1,mode});
  const viewButtons=[...document.querySelectorAll("[data-view]")];
  let orbit = defaultView();

  let heroVisible = true;
  let cinemaVisible = true;
  let recording = null;

  function formatTime(sec) {
    const s = Math.max(0, Math.min(DURATION, sec));
    return `00:${s.toFixed(2).padStart(5, "0")}`;
  }

  function updateCamResetUI() {
    viewButtons.forEach(btn=>btn.setAttribute("aria-pressed",String(btn.dataset.view===orbit.mode)));
    const moved = orbit.mode!=="follow" || Math.abs(orbit.yaw) > 0.01 || Math.abs(orbit.pitch) > 0.01 || Math.abs(orbit.zoom - 1) > 0.01;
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
    orbit = defaultView();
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
    const portrait=window.innerWidth<=900;
    engine.renderToCanvas(heroCtx,heroCanvas.width,heroCanvas.height,heroIdx,heroTime,{isHero:true,portrait});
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
    scrub.value = simTime.toFixed(3);
  }

  // 缩略图直接取自同一场景的透视相机。
  function renderGalleryThumbnails() {
    const sampleTimes = [1.8, 8.3, 7.6];
    document.querySelectorAll(".thumb-canvas").forEach(thumb => {
      const idx = Number(thumb.dataset.thumbIdx);
      const tCtx = thumb.getContext("2d");
      engine.renderToCanvas(tCtx,thumb.width,thumb.height,idx,sampleTimes[idx],{clean:true});
      thumb.classList.add("ready");
      const preview=heroBtns[idx]?.querySelector("img");
      if(preview)preview.src=thumb.toDataURL("image/webp",.88);
    });
  }

  // 独立离线录制可按精确时刻索取每一帧，不受机器实时帧率影响。
  const output=document.createElement("canvas"), capture=output.getContext("2d");
  window.cubiniStudio={
    freeze(){heroPlaying=playing=false;},
    frame(index,time,width,height,clean=true,view) {
      if(output.width!==width || output.height!==height){
        output.width=width;output.height=height;
      }
      engine.renderToCanvas(capture,width,height,index,time,{clean,orbit:view});
      return output;
    }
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
    let recorder;
    try {
      recorder=new MediaRecorder(stream,{mimeType:mime,videoBitsPerSecond:8000000});
    } catch {
      stream.getTracks().forEach(track=>track.stop());
      exportStatus.textContent="浏览器无法创建视频编码器，请检查录制支持";
      return;
    }
    function lock(value) {
      for(const el of document.querySelectorAll(".cinema-controls button:not(#reel-export),#reel-scrub,.card-export")){
        el.disabled=value;
      }
    }
    const reel = REELS[activeIdx];

    recorder.ondataavailable = ev => {
      if (ev.data && ev.data.size > 0) chunks.push(ev.data);
    };
    recorder.onstop = () => {
      stream.getTracks().forEach(track=>track.stop());
      lock(false);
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
    try {
      recorder.start(250);
      recording.start=performance.now();
      lock(true);
    } catch {
      recording=null;
      stream.getTracks().forEach(track=>track.stop());
      exportBtn.classList.remove("recording");exportBtn.textContent="导出 .webm";
      exportStatus.textContent="编码器启动失败";
    }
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
    if(orbitHint)orbitHint.hidden=cleanMode;
    renderCinemaFrame();
  });

  resetCamBtn.addEventListener("click", () => {
    orbit = defaultView();
    updateCamResetUI();
    renderCinemaFrame();
  });

  exportBtn.addEventListener("click", () => startRecording(activeIdx));

  scrub.addEventListener("input", () => {
    if(recording)return;
    playing=false; playBtn.textContent="播放";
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

  for(const btn of viewButtons)btn.onclick=()=>{
    orbit=defaultView(btn.dataset.view);
    updateCamResetUI();renderCinemaFrame();
  };
  function jog(sign) {
    if(recording)return;
    playing=false;
    playBtn.textContent="播放";
    simTime=Math.max(0,Math.min(DURATION,simTime+sign/30));
    renderCinemaFrame();
  }
  document.querySelectorAll("[data-jog]").forEach(btn=>btn.onclick=()=>jog(+btn.dataset.jog));
  document.querySelectorAll("[data-zoom]").forEach(btn=>btn.onclick=()=>{
    orbit.zoom=Math.max(.68,Math.min(2.25,orbit.zoom+.15*Number(btn.dataset.zoom)));
    updateCamResetUI();renderCinemaFrame();
  });
  cinemaViewport.addEventListener("keydown",ev=>{
    if(recording)return;
    switch(ev.key) {
      case "ArrowLeft": orbit.yaw-=.15;break;
      case "ArrowRight": orbit.yaw+=.15;break;
      case "ArrowUp": orbit.pitch=Math.min(1.44,orbit.pitch+.1);break;
      case "ArrowDown": orbit.pitch=Math.max(-.65,orbit.pitch-.1);break;
      case "=":case "+":orbit.zoom=Math.min(2.25,orbit.zoom+.1);break;
      case "-":orbit.zoom=Math.max(.68,orbit.zoom-.1);break;
      case ",":jog(-1);return;
      case ".":jog(1);return;
      case "Home":resetCamBtn.click();break;
      case " ":playBtn.click();break;
      default:return;
    }
    ev.preventDefault();updateCamResetUI();renderCinemaFrame();
  });
  let drag = null;
  cinemaViewport.addEventListener("pointerdown", ev => {
    if (recording || ev.button !== 0 && ev.pointerType === "mouse") return;
    ev.preventDefault();
    cinemaViewport.focus({preventScroll:true});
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
    orbit.yaw = drag.yaw + (ev.clientX - drag.x) * 5.6 / cinemaViewport.clientWidth;
    orbit.pitch = Math.max(-0.65, Math.min(1.44, drag.pitch + (ev.clientY - drag.y) * 0.006));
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
    if(recording)return;
    orbit = defaultView();
    updateCamResetUI();
    renderCinemaFrame();
  });
  cinemaViewport.addEventListener("wheel", ev => {
    if (recording || (!ev.ctrlKey && !ev.shiftKey)) return;
    ev.preventDefault();
    orbit.zoom = Math.max(.68, Math.min(2.25, orbit.zoom - Math.sign(ev.deltaY) * .09));
    updateCamResetUI();
    if (!playing) renderCinemaFrame();
  }, { passive: false });

  /* -------------------- 初始化与主循环 -------------------- */
  if (!heroPlaying && heroMotionToggle) {
    heroMotionToggle.setAttribute("aria-pressed", "false");
    heroMotionToggle.textContent = "▶";
  }
  if (!playing) playBtn.textContent = "播放";

  function sizeHero() {
    const ratio=heroCanvas.clientWidth/Math.max(1,heroCanvas.clientHeight);
    heroCanvas.width=Math.min(1600,Math.max(648,Math.round(heroCanvas.clientWidth*devicePixelRatio)));
    heroCanvas.height=Math.min(1080,Math.round(heroCanvas.width/ratio));
  }
  sizeHero();
  window.addEventListener("resize",()=>{sizeHero();renderHeroFrame();});
  setHeroScene(0, true);
  selectReel(0, false);
  setTimeout(renderGalleryThumbnails,450);

  if ("IntersectionObserver" in window) {
    const heroSec = document.querySelector("#vision");
    const reelSec = document.querySelector("#promo-reels");
    const io = new IntersectionObserver(entries => {
      for (const e of entries) {
        if (e.target === heroSec) heroVisible = e.isIntersecting;
        if (e.target === cinemaViewport) cinemaVisible = e.isIntersecting;
      }
    }, { threshold: 0.04 });
    if (heroSec) io.observe(heroSec);
    if (reelSec) io.observe(cinemaViewport);
  }

  let lastStamp = performance.now();
  function tick(now) {
    const dt = Math.min(.15, Math.max(0, (now - lastStamp) / 1000));
    lastStamp = now;

    if (heroVisible && heroPlaying && !recording && !(cinemaVisible && playing)) {
      heroTime += dt;
      if (heroTime >= DURATION) {
        setHeroScene(heroIdx + 1, true);
      } else {
        renderHeroFrame();
      }
    }

    if (cinemaVisible || recording) {
      if (playing) {
        const nextT = recording ? Math.max(0,(now-recording.start)/1000) : simTime + dt * rate;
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
