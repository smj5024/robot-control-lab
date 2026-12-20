/* 演示导航、交互参数及逐拍回放。不从网络获取数据。 */
(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const all = selector => [...document.querySelectorAll(selector)];
  const policies = {
    pid: ["串级 PID","先根据车位偏差给出目标倾角，再让角度环驱动小车追上摆杆。"],
    lqr: ["离散 LQR","把车位、车速、杆角和角速度一起反馈。提高用力代价后，控制器会更节制地施力。"],
    guard: ["固定 LQR 8 + a12 + g13","保持 LQR 8 增益不变，先由新息自适应 a12 滤波并识别外力，再由 g13 在近静止区削弱噪声抖动、软限预测车速。"],
    poles: ["极点配置","先指定希望系统多快回稳，再计算反馈增益。适合对响应速度有明确要求的任务。"],
    mpc: ["模型预测控制","预测未来几拍的动作和位置，每次只执行第一拍。适合需要同时处理多种约束的任务。"],
  };
  let page = 0, method = "lqr";
  const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");
  $("illustration").innerHTML = LabArt.hero();
  $("stage").innerHTML = LabArt.stage();
  $("matrices").onclick = () => $("matrix").showModal();
  $("close").onclick = () => $("matrix").close();
  $("matrix").onclick = e => { if (e.target === $("matrix")) $("matrix").close(); };

  function describe(key) {
    const available = key === "pid" || key === "lqr" || key === "guard";
    all("[data-method]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.method===key));
    $("method-title").textContent = policies[key][0];
    $("tested").textContent = available ? "已接入仿真" : "方法示意";
    $("loop").innerHTML = LabArt.classic(key);
    $("loop").setAttribute("aria-label",policies[key].join("。"));
    $("method-caption").textContent = policies[key][1];
    $("try-method").hidden = !available;
    if (available) {
      $("try-method").textContent = key === "guard" ? "去带噪对比 →" : "试调参数 →";
      $("try-method").href = "?policy="+key+"#slide-3";
    }
  }
  all("[data-method]").forEach(b=>b.onclick=()=>describe(b.dataset.method));
  describe("pid");

  // 2026-12-17 独立复调开发组排名第一的两组候选。原基线仍使用 LabSim.defaults。
  const challenger = {
    pid: {
      position_kp:.17564550724637681, position_ki:.0001, position_kd:.17652173913043478,
      angle_kp:57.5, angle_kd:14.1, tilt_limit_rad:.24434609527920614,
    },
    lqr: {
      q_position:2.53968253968254, q_velocity:.10457516339869281,
      q_angle:1.3445378151260505, q_omega:.011204481792716603,r_force:.007469654528478058,
    },
  };

  // Q 和 R 跨多个数量级，滑块按对数移动，数字输入保留物理值。
  const specs = {
    shared: [
      ["angleDeg","初始角 °",-45,45,1],["forceLimit","力上限 N",1,10,.1],
    ],
    pid: [
      ["position_kp","位置 P",.02,.55,.001],
      ["position_ki","位置 I",0,.06,.0001],
      ["position_kd","位置 D",.02,.45,.001],
      ["angle_kp","角度 P",15,100,.1],
      ["angle_kd","角度 D",2,30,.1],
      ["tilt_limit_rad","倾角限幅 °",3,28,.5],
    ],
    lqr: [
      ["q_position","Q · 车位",.01,25],["q_velocity","Q · 车速",.00001,10],
      ["q_angle","Q · 杆角",.01,100],["q_omega","Q · 角速度",.000001,10],
      ["r_force","R · 推力",.0001,1],
    ],
  };
  const guardVariants = [
    ["g13", "a12 + g13"],
    ["a12", "原 a12"],
    ["q22", "固定 q22"],
  ];
  const noiseChoices = [
    [0, "无噪声"],
    [0.001, "0.10%"],
    [0.0015, "0.15%"],
    [0.002, "0.20%"],
  ];
  const seedLabels = [
    [LabSim.frozen.demoSeeds[0], "#1 典型"],
    [LabSim.frozen.demoSeeds[1], "#2 抖动"],
    [LabSim.frozen.demoSeeds[2], "#3 代价"],
  ];
  let setup = {angleDeg:12,forceLimit:10};
  let guardSetup = {angleDeg:LabSim.frozen.demo.angleDeg,forceLimit:LabSim.frozen.demo.forceLimit};
  let guardConfig = {variant:LabSim.frozen.demo.variant,noise:LabSim.frozen.demo.noise,seed:LabSim.frozen.demo.seed};
  let guardBundle = null;
  const selected = {pid:"base", lqr:"base"};
  const gain = {pid:{...LabSim.defaults.pid},lqr:{...LabSim.defaults.lqr}};
  let experiment, compareExperiment = null, elapsed = 0, animation = 0, last, trace = "angleDeg", zoomTail = false, windowStart = 0, line;
  const statusText = {success:"达标",timeout:"超时",failure:"越界"};
  const baseFootnote = "单次无噪声仿真 · 控制 15 Hz · 物理步进 750 Hz · 最后 8 拍的车位、车速、杆角和角速度都在稳定范围内才达标。";
  const noisyFootnote = "教学单次演示（固定种子同噪对比，与 1,536 例正式组分开） · 锁定 LQR 8、q22、a12、g13 · 噪声为传感器全量程百分比 · 推力抖动取末 30 拍相邻实加力差 RMS · 估计器仅用测量与上拍限幅后实加力。";
  function mark(input) {
    const ratio=(+input.value - +input.min)/(+input.max - +input.min);
    input.style.setProperty("--fill",100*ratio+"%");
  }

  function settings(host, fields, config) {
    host.replaceChildren();
    for (const [key,label,min,max,step] of fields) {
      const degree = key === "tilt_limit_rad" ? 180/Math.PI : 1;
      const row = document.createElement("div");
      row.className = "setting";
      row.innerHTML = `<label for="${key}">${label}</label>
        <input id="${key}" type="range" aria-label="${label}">
        <input type="number" step="any" aria-label="${label} 数值" min="${min}" max="${max}">`;
      const [slider,number] = row.querySelectorAll("input");
      const log = !step;
      slider.min = log ? 0 : min;
      slider.max = log ? 1000 : max;
      slider.step = step || 1;
      const reflect = () => {
        const val = config[key]*degree;
        number.value = Number(val.toPrecision(5));
        slider.value = log ? 1000*Math.log(val/min)/Math.log(max/min) : val;
        slider.setAttribute("aria-valuetext",number.value);
        slider.title = number.title = label+" · "+Number(val.toPrecision(9));
        mark(slider);
      };
      const update = value => {
        config[key] = Math.max(min,Math.min(max,value))/degree;
        reflect();
        if (config !== setup && config !== guardSetup) selected[method] = $("preset").value = "custom";
        run(false);
      };
      slider.oninput = () => {
        const raw = +slider.value;
        update(log ? min * (max/min)**(raw/1000) : raw);
      };
      slider.onchange = () => { if (!reduceMotion.matches) start(); };
      number.onchange = () => {
        if (Number.isFinite(number.valueAsNumber)) {
          update(number.valueAsNumber);
          if (!reduceMotion.matches) start();
        } else reflect();
      };
      number.onkeydown = e => { if (e.key === "Enter") number.blur(); };
      reflect();
      host.append(row);
    }
  }

  function renderGuardPanel() {
    const host = $("gains");
    host.replaceChildren();
    const block = document.createElement("div");
    block.className = "noise-block";
    const noiseButtons = noiseChoices.map(([val, label]) =>
      `<button type="button" data-noise="${val}" aria-pressed="${guardConfig.noise === val}">${label}</button>`).join("");
    const seedButtons = seedLabels.map(([val, label]) =>
      `<button type="button" data-demo-seed="${val}" aria-pressed="${guardConfig.seed === val}">${label}</button>`).join("");
    block.innerHTML = `
      <div class="noise-row"><span>传感器噪声</span><div class="pill-group" role="group" aria-label="选择传感器噪声">${noiseButtons}</div></div>
      <div class="noise-row"><span>固定噪声</span><div class="pill-group" role="group" aria-label="选择可复现噪声序列">${seedButtons}</div></div>
      <table class="compare-mini" aria-label="同噪声单次教学对比">
        <thead><tr><th>同噪方案</th><th>结果</th><th>末8拍峰速</th><th>推力抖动</th></tr></thead>
        <tbody id="guard-compare"></tbody>
      </table>
      <div class="lock-note" id="guard-lock">锁定 LQR 8 · a12 (0.005N/2N) · g13 (12%, 4.4cm/s, 0.32N) · 种子 ${guardConfig.seed}</div>`;
    block.querySelectorAll("[data-noise]").forEach(btn => {
      btn.onclick = () => {
        guardConfig.noise = +btn.dataset.noise;
        renderGuardPanel();
        run(true);
      };
    });
    block.querySelectorAll("[data-demo-seed]").forEach(btn => {
      btn.onclick = () => {
        guardConfig.seed = +btn.dataset.demoSeed;
        renderGuardPanel();
        run(true);
      };
    });
    host.append(block);
  }

  function timeoutDetail(r) {
    const out = r.tailOutside;
    if (!out) return "超时";
    const [x, v, th, om] = out;
    if (x && !v && !th && !om) return "车位超限";
    if (v && !x && !th && !om) return "车速超限";
    if (x && v && !th && !om) return "车位/车速";
    if (th || om) return "姿态超限";
    return "超时";
  }

  function renderGuardTable() {
    const body = $("guard-compare");
    if (!body || !guardBundle) return;
    body.innerHTML = guardVariants.map(([key, label]) => {
      const r = guardBundle[key];
      const active = guardConfig.variant === key;
      const cls = r.status === "success" ? "ok" : "warn";
      let outcome;
      if (r.status === "failure") {
        outcome = "提前越界";
      } else if (r.status === "success") {
        outcome = r.recoveryS !== null ? `达标·复${r.recoveryS.toFixed(1)}s` : "达标";
      } else {
        const why = timeoutDetail(r);
        outcome = r.recoveryS !== null ? `复${r.recoveryS.toFixed(1)}s·${why.replace("超限","")}` : why;
      }
      const hasTail = r.tailPeakSpeedCm !== null;
      const spdCls = !hasTail ? "warn" : r.tailOverspeed ? "warn" : "ok";
      const spdText = hasTail ? `${r.tailPeakSpeedCm.toFixed(2)} cm/s` : "无末窗";
      return `<tr data-variant="${key}" data-active="${active}">
        <td>${label}</td>
        <td class="${cls}">${outcome}</td>
        <td class="${spdCls}">${spdText}</td>
        <td>${r.duN.toFixed(3)} N</td>
      </tr>`;
    }).join("");
    body.querySelectorAll("tr").forEach(tr => {
      tr.onclick = () => {
        guardConfig.variant = tr.dataset.variant;
        $("preset").value = guardConfig.variant;
        selectGuardVariant(true);
      };
    });
  }

  function selectGuardVariant(auto) {
    if (!guardBundle) return;
    experiment = guardBundle[guardConfig.variant];
    compareExperiment = guardConfig.variant === "a12" ? guardBundle.g13 : guardBundle.a12;
    if (experiment.status === "failure" || experiment.duration <= 4) zoomTail = false;
    elapsed = Math.min(elapsed, experiment.duration);
    if (zoomTail && elapsed < 4) elapsed = 4;
    renderGuardTable();
    $("play").disabled = $("seek").disabled = false;
    $("seek").max = experiment.duration;
    plotTrace();
    if (auto && !reduceMotion.matches) start();
  }

  function choose(key, auto = false) {
    const prev = method;
    method = key;
    const noisy = method === "guard";
    all("[data-controller]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.controller === method));
    document.querySelector(".readings").dataset.noisy = noisy;
    $("speed-read").hidden = !noisy;
    $("force-label").textContent = noisy ? "实加力" : "推力";
    $("delta-tag").hidden = !noisy;
    $("lab-footnote").textContent = noisy ? noisyFootnote : baseFootnote;
    const vBtn = document.querySelector('[data-trace="vCm"]');
    if (vBtn) vBtn.hidden = !noisy;
    if (!noisy) zoomTail = false;
    if (noisy) {
      if (prev !== "guard") { trace = "vCm"; zoomTail = false; }
      $("preset-label").textContent = "动画对象";
      $("preset").innerHTML = guardVariants.map(([v, label]) =>
        `<option value="${v}">${label}</option>`).join("");
      $("preset").value = guardConfig.variant;
      settings($("initial"), specs.shared, guardSetup);
      renderGuardPanel();
    } else {
      if (trace === "vCm") trace = "angleDeg";
      $("preset-label").textContent = "参数方案";
      const ids = method === "pid" ? ["PID 2","PID 7"] : ["LQR 8","LQR 6"];
      $("preset").innerHTML = `<option value="base">基线 · ${ids[0]}</option>
        <option value="extra">12/17 复调 · ${ids[1]}</option><option value="custom" disabled>自定义参数</option>`;
      $("preset").value = selected[method];
      settings($("initial"),specs.shared,setup);
      settings($("gains"),specs[method],gain[method]);
    }
    run(auto);
  }
  $("preset").onchange = e => {
    if (method === "guard") {
      guardConfig.variant = e.target.value;
      stop();
      elapsed = zoomTail ? 4 : 0;
      selectGuardVariant(true);
      return;
    }
    selected[method] = e.target.value;
    gain[method] = {...(selected[method]==="base" ? LabSim.defaults : challenger)[method]};
    choose(method,true);
  };
  $("reset").onclick = () => {
    if (method === "guard") {
      guardSetup = {angleDeg:LabSim.frozen.demo.angleDeg,forceLimit:LabSim.frozen.demo.forceLimit};
      guardConfig = {variant:LabSim.frozen.demo.variant,noise:LabSim.frozen.demo.noise,seed:LabSim.frozen.demo.seed};
      $("pulse").checked = false;
      $("speed").value = "1";
      trace = "vCm";
      zoomTail = false;
      choose("guard", true);
      return;
    }
    selected[method] = "base";
    gain[method] = {...LabSim.defaults[method]};
    setup = {angleDeg:12,forceLimit:10};
    $("pulse").checked = false;
    $("speed").value = "1";
    choose(method);
  };
  $("pulse").onchange = () => run(true);

  function compareSeries(startIdx) {
    if (method !== "guard" || !experiment || !guardBundle) return null;
    const endIdx = experiment.frames.length;
    if (trace === "force" && guardConfig.variant === "g13") {
      return {
        values: experiment.frames.slice(startIdx, endIdx).map(f => f.rawForce),
        legend: `实线 实加力 · 虚线 原请求 · g13 修正 ${experiment.guardSteps} 拍`,
      };
    }
    const peerName = guardConfig.variant === "a12" ? "a12+g13" : "原 a12";
    const curName = guardVariants.find(([k]) => k === guardConfig.variant)[1];
    const extra = trace === "vCm" ? " · 绿虚线 ±5 cm/s" : "";
    const peerFrames = compareExperiment.frames.slice(startIdx, endIdx);
    return {
      values: peerFrames.length ? peerFrames.map(f => f[trace]) : null,
      legend: `实线 ${curName} · 虚线 同噪 ${peerName}${extra}`,
    };
  }

  function plotTrace() {
    if (!experiment) return;
    const canZoom = method === "guard" && (trace === "vCm" || trace === "force") &&
      experiment.status !== "failure" && experiment.duration > 4;
    if (!canZoom) zoomTail = false;
    const zoomBtn = $("zoom-trace");
    if (zoomBtn) {
      zoomBtn.hidden = !canZoom;
      zoomBtn.setAttribute("aria-pressed", zoomTail);
    }
    const startIdx = canZoom && zoomTail ? Math.min(60, experiment.frames.length - 2) : 0;
    windowStart = startIdx;
    const values = experiment.frames.slice(startIdx).map(f=>f[trace]);
    const ref = compareSeries(startIdx);
    const refVals = ref && ref.values ? ref.values : null;
    const allVals = refVals ? values.concat(refVals) : values;
    const digits = trace==="x" ? 2 : 1;
    const minSpan = trace === "x" ? .01 : trace === "vCm" ? 6 : canZoom && zoomTail ? .3 : 1;
    const limit = Math.max(...allVals.map(Math.abs), minSpan);
    const bound = Math.ceil(limit*(10**digits))/(10**digits);
    const length = values.length - 1;
    const graph = $("trace");
    const marks = graph.clientWidth < 400 ? [0,length/2,length] :
      [0,length/4,length/2,3*length/4,length];
    const bands = trace === "vCm"
      ? [{value:5,color:"#70e5be"},{value:-5,color:"#70e5be"}]
      : null;
    line = LabLearning.graph(graph,values,{
      lo:-bound,hi:bound,count:2,color:"#6ae1ff",format:v=>Number(v.toFixed(digits)),
      hold:trace==="force",marks,xLabel:i=>Number(((startIdx+i)/15).toFixed(2))+"s",
      bands,compare:refVals,compareColor:"#ffa969",
    });
    if (ref) {
      $("summary").textContent = experiment.status === "failure"
        ? `提前越界 · ${experiment.duration.toFixed(2)} s · 无末窗`
        : ref.legend;
    }
    all("[data-trace]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.trace===trace));
    draw();
  }

  function draw() {
    if (!experiment) return;
    const f = LabSim.sample(experiment,elapsed);
    LabArt.drawFrame(f);
    $("angle").textContent = f.angleDeg.toFixed(2);
    $("x").textContent = f.x.toFixed(3);
    $("force").textContent = f.force.toFixed(2);
    if (method === "guard") {
      const vCm = Number.isFinite(f.vCm) ? f.vCm : f.v * 100;
      $("vcm").textContent = vCm.toFixed(2);
      $("speed-read").dataset.over = Math.abs(vCm) > 5;
      const d = Number.isFinite(f.guardDelta) ? f.guardDelta : 0;
      const clipped = Number.isFinite(f.requestedForce) && Math.abs(f.requestedForce - f.force) > 1e-6;
      const tag = $("delta-tag");
      tag.hidden = false;
      if (guardConfig.variant === "g13" && Math.abs(d) > 0.005) {
        tag.dataset.active = "true";
        tag.textContent = `g13 ${d > 0 ? "+" : ""}${d.toFixed(2)} N`;
      } else if (clipped) {
        tag.dataset.active = "false";
        tag.textContent = "已限幅 · 修正 0";
      } else {
        tag.dataset.active = "false";
        tag.textContent = guardConfig.variant === "g13" ? "g13 0.00 N" : "原请求";
      }
    }
    $("time").textContent = elapsed.toFixed(2)+" / "+experiment.duration.toFixed(2)+" s";
    $("seek").value = elapsed;
    mark($("seek"));
    const end = elapsed >= experiment.duration;
    const flag = end ? experiment.status : animation ? "running" : "paused";
    $("state").textContent = end ? (flag === "failure" ? "提前越界" : statusText[flag]) :
      animation ? "运行中" : elapsed ? "暂停" : "待开始";
    $("state").dataset.status = flag;
    const text = animation ? "暂停" : end ? "重播" : "播放";
    $("play").setAttribute("aria-label",text);
    $("play").title = text;
    if ($("play").dataset.mode !== text) {
      const icon = animation ? '<path d="M6 4h4v16H6zm8 0h4v16h-4z"/>' :
        end ? '<path d="M5 7V2L0 8l5 5V9a7 7 0 1 1 0 6l-2 2A10 10 0 1 0 5 7Z"/>' :
        '<path d="M6 3v18l15-9z"/>';
      $("play").innerHTML = `<svg width="17" height="17" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">${icon}</svg>`;
      $("play").dataset.mode = text;
    }
    // 曲线按控制拍连线，光标和动画共用同一个模拟时钟；对照轨迹提前结束则隐藏对照光点。
    const t = elapsed * 15;
    const i = Math.min(Math.floor(t), experiment.frames.length - 1);
    const a = experiment.frames[i][trace], b = experiment.frames[i+1]?.[trace] ?? a;
    const val = trace === "force" ? f.force : a + (b - a) * (t - i);
    const localT = Math.max(0, Math.min(experiment.frames.length - 1 - windowStart, t - windowStart));
    let refVal;
    if (method === "guard" && guardBundle) {
      if (trace === "force" && guardConfig.variant === "g13") {
        refVal = f.rawForce;
      } else if (compareExperiment && t <= compareExperiment.frames.length - 1 + 1e-9) {
        const j = Math.min(Math.floor(t), compareExperiment.frames.length - 1);
        const ca = compareExperiment.frames[j][trace];
        const cb = compareExperiment.frames[j + 1]?.[trace] ?? ca;
        refVal = trace === "force" ? ca : ca + (cb - ca) * (t - j);
      }
    }
    line.set(localT, val, refVal);
  }

  function stop() {
    cancelAnimationFrame(animation);
    animation = 0;
    last = undefined;
  }
  function tick(now) {
    elapsed = Math.min(experiment.duration,elapsed+(now-(last ?? now))*Number($("speed").value)/1000);
    last = now;
    if (elapsed === experiment.duration) stop();
    else animation = requestAnimationFrame(tick);
    draw();
  }
  function start() {
    if (!experiment || page!==3) return;
    stop();
    if (elapsed>=experiment.duration) {
      elapsed = 0;
      if (zoomTail) { zoomTail = false; plotTrace(); }
    }
    animation=requestAnimationFrame(tick);
    draw();
  }
  function run(auto) {
    stop();
    elapsed = 0;
    zoomTail = false;
    try {
      if (method === "guard") {
        guardBundle = LabSim.compareNoisy({
          ...guardSetup,
          noise: guardConfig.noise,
          seed: guardConfig.seed,
          pulseN: $("pulse").checked ? 2.4 : 0,
        });
        selectGuardVariant(auto);
        return;
      }
      guardBundle = null;
      compareExperiment = null;
      experiment = LabSim.run({...setup,method,params:gain[method],pulseN:$("pulse").checked ? 2.4 : 0});
    } catch (error) {
      experiment=null;
      $("state").textContent="参数无效";
      $("summary").textContent=error.message;
      $("trace").replaceChildren();
      $("play").disabled=$("seek").disabled=true;
      return;
    }
    $("play").disabled=$("seek").disabled=false;
    $("seek").max=experiment.duration;
    const t = experiment.settling;
    $("summary").textContent = t===null ? statusText[experiment.status]+" · "+experiment.duration.toFixed(2)+" s" :
      "调节时间 "+t.toFixed(2)+" s";
    plotTrace();
    if (auto && !reduceMotion.matches) start();
  }
  $("play").onclick = () => { if (animation) {stop();draw();} else start(); };
  $("seek").oninput = e => {
    stop();
    elapsed = +e.target.value;
    if (zoomTail && elapsed < windowStart / 15) {
      zoomTail = false;
      plotTrace();
      return;
    }
    draw();
  };
  function scrubTrace(e) {
    if (!experiment) return;
    stop();
    const startSec = windowStart / 15;
    elapsed = startSec + line.index(e.clientX) * (experiment.duration - startSec);
    draw();
  }
  $("trace").onclick = scrubTrace;
  $("trace").onpointermove = e => { if (e.buttons === 1) scrubTrace(e); };
  all("[data-trace]").forEach(b=>b.onclick=()=>{trace=b.dataset.trace;plotTrace();});
  if ($("zoom-trace")) {
    $("zoom-trace").onclick = () => {
      if (!experiment || experiment.status === "failure" || experiment.duration <= 4) return;
      zoomTail = !zoomTail;
      if (zoomTail && elapsed < 4) { stop(); elapsed = 4; }
      plotTrace();
    };
  }
  document.addEventListener("visibilitychange",()=>{if (document.hidden) {stop();draw();}});

  let shownUrl;
  function show() {
    shownUrl = location.href;
    const params = new URLSearchParams(location.search);
    const policy = params.get("policy");
    const noisyAlias = ["guard","g13","a12","q22"].includes(policy);
    const classic = ["lqr","pid"].includes(policy) || noisyAlias;
    const learning = ["ppo","sac"].includes(policy);
    const benchParam = params.get("bench");
    const old = location.hash==="#control-loops" || location.hash==="#slide-13";
    let n = Number(location.hash.match(/^#slide-(\d+)$/)?.[1]) || 1;
    const legacy = {6:2,7:3,8:2,9:4,10:5,11:3,12:5};
    if (old || (!location.hash && policy)) n = learning ? 4 : classic ? 3 : 2;
    else if (!location.hash && benchParam === "jitter") n = 5;
    else n = legacy[n] || (n>5 ? 1 : n);
    if (noisyAlias) {
      guardConfig.variant = policy === "guard" ? "g13" : policy;
      const noiseParam = params.get("noise");
      if (noiseParam !== null) {
        const parsed = Number(noiseParam);
        const mapped = parsed > 0.05 ? parsed / 100 : parsed;
        if (LabSim.frozen.noiseLevels.includes(mapped)) guardConfig.noise = mapped;
      }
      const seedParam = params.get("seed");
      if (seedParam !== null && Number.isInteger(Number(seedParam))) {
        guardConfig.seed = Number(seedParam);
      }
      if (params.get("pulse") === "1") $("pulse").checked = true;
    }
    const traceParam = params.get("trace");
    if (["vCm","angleDeg","x","force"].includes(traceParam)) trace = traceParam;
    stop();
    page = n;
    all(".slide").forEach((s,i) => { s.hidden = n !== i+1; });
    all("#pages a").forEach((a,i)=>{
      if (i+1===n) a.setAttribute("aria-current","page"); else a.removeAttribute("aria-current");
    });
    $("number").textContent="0"+n;
    document.querySelector(".progress i").style.width = 20*n+"%";
    $("prev").disabled=n===1;
    $("next").innerHTML = n===5 ? "回到开头 <span>↺</span>" : "下一页 <span>→</span>";
    document.title=$("title"+n).textContent+" · Cubini 控制实验室";
    if (n===2 && classic) describe(noisyAlias ? "guard" : policy);
    if (n===3) {
      choose(noisyAlias ? "guard" : classic ? policy : method, true);
      if (["vCm","angleDeg","x","force"].includes(traceParam) && (method === "guard" || traceParam !== "vCm")) {
        trace = traceParam;
        plotTrace();
      }
    }
    if ((n===4 || n===5) && learning) LabLearning.setMethod(policy);
    if (n===5) {
      if (benchParam === "jitter" || benchParam === "servo") LabLearning.setBench(benchParam);
      LabLearning.renderPlot();
    }
    window.scrollTo(0,0);
  }
  function go(n) {
    if (n<1 || n>5 || n===page) return;
    const query = [4,5].includes(n) && [4,5].includes(page) ? location.search : "";
    history.pushState(null,"",location.pathname+query+"#slide-"+n);
    show();
  }
  all("#pages a").forEach((a,i)=>a.onclick=e=>{
    if (e.ctrlKey || e.metaKey || e.shiftKey) return;
    e.preventDefault(); go(i+1);
  });
  all("[data-controller]").forEach(b=>b.onclick=()=>{
    const key=b.dataset.controller;
    history.replaceState(null,"","?policy="+key+"#slide-3");
    shownUrl = location.href;
    choose(key,true);
  });
  all("[data-rl]").forEach(b=>b.addEventListener("click",()=>{
    history.replaceState(null,"","?policy="+b.dataset.rl+"#slide-"+page);
    shownUrl = location.href;
  }));
  $("prev").onclick=()=>go(page-1);
  $("next").onclick=()=>go(page===5 ? 1 : page+1);
  // 返回时可能只变更策略查询参数。两个事件同时到达时只重画一次。
  function restorePage() {
    if (shownUrl !== location.href) show();
  }
  window.addEventListener("popstate",restorePage);
  window.addEventListener("hashchange",restorePage);
  window.addEventListener("keydown",e=>{
    if ($("matrix").open || e.ctrlKey || e.metaKey || e.altKey ||
        e.target.matches("input,select,textarea,[contenteditable]")) return;
    const to = {ArrowLeft:page-1,ArrowRight:page+1,PageUp:page-1,PageDown:page+1,Home:1,End:5}[e.key];
    if (to) { e.preventDefault();go(to); }
    if (e.code==="Space" && page===3 && !e.target.closest("a,button")) {
      e.preventDefault(); $("play").click();
    }
  });
  const full=$("fullscreen");
  full.hidden=!document.fullscreenEnabled;
  full.onclick=async()=>{
    if (document.fullscreenElement) await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
  };
  document.addEventListener("fullscreenchange",()=>{
    full.title = document.fullscreenElement ? "退出全屏" : "全屏演示";
    full.setAttribute("aria-label",full.title);
  });
  window.addEventListener("resize",()=>{
    if(page===3) plotTrace();
    if(page===5) LabLearning.renderPlot();
  });
  window.addEventListener("beforeprint",()=>{
    if (!experiment) choose(method); else plotTrace();
    LabLearning.renderPlot();
  });
  show();
})();
