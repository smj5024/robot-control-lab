/* 演示导航、交互参数及逐拍回放。不从网络获取数据。 */
(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const all = selector => [...document.querySelectorAll(selector)];
  const policies = {
    pid: ["串级 PID","先根据车位偏差给出目标倾角，再让角度环驱动小车追上摆杆。"],
    lqr: ["离散 LQR","先用模型和权重 Q、R 算出增益 K。每拍用直立回中的目标减去四项反馈，再乘以 K 得到请求推力。"],
    mpc: ["独立 MPC","起步时优先接住摆杆，接近直立后提高车速和车位权重。根据反馈和上拍实加力规划未来 12 拍，执行第一拍后重新规划。"],
  };
  const keys = Object.keys(policies);
  const colors = {pid:"#ffa969", lqr:"#6ae1ff", mpc:"#b7a0ff"};
  let page = 0, method = "lqr";
  const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");
  $("illustration").innerHTML = LabArt.hero();
  $("stage").innerHTML = LabArt.stage();
  $("matrices").onclick = () => $("matrix").showModal();
  $("close").onclick = () => $("matrix").close();
  $("matrix").onclick = e => { if (e.target === $("matrix")) $("matrix").close(); };

  function describe(key) {
    all("[data-method]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.method===key));
    $("method-title").textContent = policies[key][0];
    $("tested").textContent = {pid:"位置外环 · 角度内环",lqr:"离线设计 · 在线反馈",mpc:"分段调权 · 滚动优化"}[key];
    $("loop").innerHTML = LabArt.classic(key);
    $("loop").setAttribute("aria-label",policies[key].join("。")+"反馈支路可选卡尔曼滤波。");
    $("method-caption").textContent = policies[key][1];
    $("try-method").href = "?policy="+key+"#slide-3";
  }
  all("[data-method]").forEach(b=>b.onclick=()=>describe(b.dataset.method));
  describe("pid");

  // Q 和 R 跨多个数量级，滑块按对数移动，数字输入保留物理值。PID 2 与 LQR 8 为唯一默认。
  const specs = {
    noise: [
      ["noiseScale","传感器 ×",0,3,.05], ["motorSigma","电机 σ N",0,.6,.01],
    ],
    shared: [
      ["angleDeg","初始角 °",-45,45,1],["forceLimit","力上限 N",1,10,.1],
      ["slewLimit","每拍限差 N",1,20,.1],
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
    mpc: [
      ["horizon","预测步数",6,18,1],
      ["q_position","Q · 车位",25,1000],["q_velocity","Q · 车速",.001,50],
      ["q_angle","Q · 杆角",100,2000],["q_omega","Q · 角速度",.0001,40],
      ["r_force","R · 推力",.1,10],["s_delta","S · 力差",0,5,.001],
    ],
  };

  const initial = {angleDeg:12,forceLimit:10,slewLimit:20};
  let setup = {...initial};
  // 工况、噪声和控制器参数分别保存。换方法、回放或改变增益都不重新抽样。
  const noiseModes = {
    quiet: [0,0], sensor:[1,0], "motor-only":[0,.15], both:[1,.15],
  };
  const noise = {noiseScale:0, motorSigma:0, seed:42};
  const launch = new URLSearchParams(location.search);
  const launchNoise = launch.get("noise")==="motor" ? "motor-only" : launch.get("noise");
  if (Object.hasOwn(noiseModes,launchNoise)) {
    [noise.noiseScale,noise.motorSigma]=noiseModes[launchNoise];
  }
  const feedbackLabels = {raw:"直接测量", kf:"KF 15 Hz", fast:"KF 75 Hz"};
  const modes = Object.keys(feedbackLabels);
  const requested = modes.includes(launch.get("feedback")) ? launch.get("feedback") : "raw";
  const atStudy = launch.get("study")==="noise";
  let feedback = atStudy ? "raw" : requested;
  let zoom = launch.get("window")==="tail", from = 0;
  const launchSeed = launch.get("seed");
  if (/^\d{1,10}$/.test(launchSeed) && Number(launchSeed)<=0xffffffff) {
    noise.seed = Number(launchSeed);
  }

  function feedbackLabel(mode) {
    const bypass = mode!=="raw" && noise.noiseScale<LabSim.minFilterScale;
    if (bypass && noise.noiseScale>0) return feedbackLabels[mode]+" · 微小噪声，直接采用测量";
    return feedbackLabels[mode]+(bypass ? " · 测量无噪声，直接采用测量" : "");
  }

  // 75 Hz 模式的差异来自额外的真实采样，控制和滤波校正都保持 15 Hz。
  const fastHelp = "首拍后每拍多测 4 次，按上拍实加力推算到当拍。卡尔曼校正通常用平均值，检测到强冲击时改用本拍最新测量。";
  function feedbackHelp() {
    if (feedback!=="raw" && !noise.noiseScale) return "测量无噪声，直接采用测量。";
    if (feedback!=="raw" && noise.noiseScale<LabSim.minFilterScale) return "测量倍率低于 0.0001，直接采用测量。";
    if (feedback==="fast") return "75 Hz 采样。"+fastHelp;
    if (feedback==="kf") return "15 Hz 采样。卡尔曼滤波用上拍实加力预测，再用本拍测量修正。";
    return "直接测量为 15 Hz。KF 为卡尔曼滤波，按钮标注测量频率。";
  }

  // 共用初态、种子和当前时刻，切换时保留暂停状态。
  for (const mode of modes) {
    $("feedback-"+mode).onclick = () => {
      if (mode===feedback) return;
      feedback = mode;
      run(Boolean(animation),elapsed);
    };
  }
  const stateNames = {x:"车位",v:"车速",theta:"杆角",omega:"角速度"};
  function editNoise(active) {
    $("edit-gains").setAttribute("aria-pressed", !active);
    $("edit-noise").setAttribute("aria-pressed", active);
    $("gains").hidden = active;
    $("noise-panel").hidden = !active;
    if (page===3 && experiment) plotTrace();
  }
  if (Object.hasOwn(noiseModes,launchNoise)) editNoise(true);
  $("edit-gains").onclick=()=>editNoise(false);
  $("edit-noise").onclick=()=>editNoise(true);

  function noiseLabel() {
    const {noiseScale:s, motorSigma:m, seed} = noise;
    if (!s && !m) return "噪声关闭";
    const text = [s && "传感器 ×"+s, m && "电机 σ "+m+" N"].filter(Boolean);
    return text.join(" · ")+" · 种子 "+seed;
  }
  function refreshNoise() {
    const {noiseScale:s, motorSigma:m, seed} = noise;
    $("seed").value = seed;
    $("edit-noise").dataset.active = String(Boolean(s || m));
    $("noise-note").textContent = noiseLabel();
    $("feedback-note").textContent = feedbackHelp();
    for (const mode of modes) {
      $("feedback-"+mode).setAttribute("aria-pressed",feedback===mode);
    }
    $("noise-help").textContent = "1 倍测量标准差依次为车位 2 mm、车速 1 cm/s、杆角 0.15°、角速度 1°/s。电机误差在限幅、限差前叠加。";
    for (const [id,[a,b]] of Object.entries(noiseModes)) {
      $(id).setAttribute("aria-pressed", s===a && m===b);
    }
  }
  for (const [id,[scale,motor]] of Object.entries(noiseModes)) {
    $(id).onclick=()=>{
      noise.noiseScale = scale;
      noise.motorSigma = motor;
      choose(method);
    };
  }
  $("seed").onchange = () => {
    const n = $("seed").valueAsNumber;
    if (Number.isInteger(n) && n>=0 && n<=0xffffffff) noise.seed=n;
    run(true);
  };
  $("resample").onclick = () => {
    noise.seed=(noise.seed+1)>>>0;
    run(true);
  };
  const gain = Object.fromEntries(keys.map(k=>[k,{...LabSim.defaults[k]}]));
  const statusText = {success:"达标",timeout:"超时",failure:"越界"};
  const cache = {};
  let runs = {}, experiment, elapsed = 0, animation = 0, last, trace = "angleDeg";
  let length = 6, xStart = 0, xSpan = 1;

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
        if (key === "horizon") value = Math.round(value);
        config[key] = Math.max(min,Math.min(max,value))/degree;
        reflect();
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


  function choose(key, auto = true) {
    method = key;
    all("[data-controller]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.controller === key));
    settings($("initial"),specs.shared,setup);
    $("edit-gains").textContent = key==="mpc" ? "近直立调参" : "控制参数";
    settings($("gains"),specs[key],gain[key]);
    settings($("noise-inputs"),specs.noise,noise);
    run(auto);
  }
  $("reset").onclick = () => {
    gain[method] = {...LabSim.defaults[method]};
    setup = {...initial};
    Object.assign(noise, {noiseScale:0,motorSigma:0,seed:42});
    zoom=false;
    feedback="raw";
    $("pulse").checked = false;
    $("speed").value = "1";
    choose(method);
  };
  $("pulse").onchange = () => run(true);
  const scenarios = {
    standard:{slewLimit:20,pulse:false},
    limited:{slewLimit:1,pulse:false},
    disturbed:{slewLimit:20,pulse:true},
  };
  for (const [id,preset] of Object.entries(scenarios)) {
    $(id).onclick=()=>{
      setup = {...initial,slewLimit:preset.slewLimit};
      $("pulse").checked = preset.pulse;
      choose(method);
    };
  }

  // 初态和执行器限制对三者同时生效。只改某一项增益时复用其余两条计算结果。
  function calculate(key, mode = feedback) {
    const config = {...setup,...noise,feedback:mode,method:key,
      params:gain[key],pulseN:$("pulse").checked ? 2.4 : 0};
    const signature = JSON.stringify(config);
    const slot = key+"-"+mode;
    if (cache[slot]?.signature !== signature) {
      cache[slot] = {signature, result: LabSim.run(config)};
    }
    return cache[slot].result;
  }

  function tryRun(key, mode) {
    try { return calculate(key,mode); }
    catch (error) { return null; }
  }

  function outcome(r, compact = false) {
    if (!r) return "参数无效";
    if (r.status==="success") return "回稳 "+r.settling.toFixed(2)+" s";
    return statusText[r.status]+(compact ? "" : " "+r.duration.toFixed(2)+" s");
  }

  function valueAt(f) {
    return trace === "vCm" ? f.v * 100 : f[trace];
  }

  // 直达链接只记录预设及视图，手动增益和自定工况留在当前会话。
  function liveAddress() {
    if (page!==3) return;
    const params = new URLSearchParams();
    params.set("policy",method);
    if (feedback!=="raw") params.set("feedback",feedback);
    const mode = Object.keys(noiseModes).find(id=>
      noiseModes[id][0]===noise.noiseScale && noiseModes[id][1]===noise.motorSigma);
    if (mode && (mode!=="quiet" || !$("noise-panel").hidden)) {
      params.set("noise",mode==="motor-only" ? "motor" : mode);
    }
    if (noise.seed!==42) params.set("seed",String(noise.seed));
    if (zoom) params.set("window","tail");
    if (trace!=="angleDeg") params.set("trace",trace);
    const url = "?"+params+"#slide-3";
    if (url!==location.search+location.hash) {
      history.replaceState(null,"",url);
      shownUrl = location.href;
    }
  }

  function plotTrace() {
    if (!experiment) return;
    liveAddress();
    const graph = $("trace");
    const w = Math.max(230,graph.clientWidth), h = Math.max(90,graph.clientHeight);
    xStart = 45;
    xSpan = w - xStart - 14;
    // 只放大真实末段。提前越界的曲线绝不外推，暂停、切换和定位共用同一时间轴。
    from = zoom ? 4 : 0;
    $("tail").setAttribute("aria-pressed",zoom);
    $("tail").textContent = zoom ? "查看全程" : "放大末 2 秒";
    const visible = k => runs[k]?.frames.filter(f=>f.t>=from) || [];
    const band = zoom ? {angleDeg:1,x:.02,vCm:5}[trace] : undefined;
    const floor = band ? band*1.2 : trace==="x" ? .02 : 1;
    const span = Math.max(floor,...keys.flatMap(k=>visible(k).map(f=>Math.abs(valueAt(f)))));
    const x = t => xStart + (t-from)/(length-from)*xSpan;
    const y = v => 9 + (1-v/span)*(h-30)/2;
    let svg = '<svg aria-hidden="true" viewBox="0 0 '+w+' '+h+'" preserveAspectRatio="none">';
    // 评判只取末 8 个真值采样点。绿色框从第 83 拍结束开始，推力没有稳定阈值。
    if (band) {
      const left = x(experiment.frames.at(-8).t);
      svg += '<rect data-band="true" x="'+left+'" y="'+y(band)+'" width="'+(x(length)-left)+
        '" height="'+(y(-band)-y(band))+'" fill="#70e5be" fill-opacity=".12" stroke="#70e5be" stroke-dasharray="3 3"/>';
    }
    for (const v of [span,0,-span]) {
      const label = Number(v.toFixed(trace==="x" ? 2 : 1));
      svg += '<path stroke="#2c4459" d="M'+xStart+' '+y(v)+'h'+xSpan+'"/>';
      svg += '<text x="39" text-anchor="end" y="'+(4+y(v))+'">'+label+'</text>';
    }
    for (let i=0;i<=4;i++) {
      const t = from + (length-from)*i/4;
      svg += '<text x="'+x(t)+'" y="'+(h-3)+'" text-anchor="middle">'+Number(t.toFixed(2))+'s</text>';
    }
    // 同一时间轴上按真实时长截断失败轨迹。推力是零阶保持，不能斜线插值。
    for (const k of [...keys.filter(k=>k!==method),method]) {
      if (!runs[k]) continue;
      let d = "";
      for (const f of visible(k)) {
        const yNow = y(valueAt(f));
        if (!d) d = "M"+x(f.t)+" "+yNow;
        else if (trace === "force") d += "H"+x(f.t)+"V"+yNow;
        else d += "L"+x(f.t)+" "+yNow;
      }
      if (!d) continue;
      const style = k===method ? 'stroke-width="2.4"' : 'stroke-width="1.6" stroke-dasharray="5 3"';
      svg += '<path data-series="'+k+'" fill="none" stroke="'+colors[k]+'" '+style+' d="'+d+'"/>';
    }
    if (band) {
      for (const f of experiment.frames.slice(-8)) {
        const value = valueAt(f);
        const color = Math.abs(value)>band ? "#ff8686" : "#70e5be";
        svg += '<circle cx="'+x(f.t)+'" cy="'+y(value)+'" r="2.6" fill="'+color+'" stroke="#07101b"/>';
      }
    }
    $("band-key").hidden = !band;
    graph.innerHTML = svg+'<path id="cursor" stroke="#e0eeff" opacity=".75" d="M0 2V'+(h-17)+'"/></svg>';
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

    $("vcm").textContent = (f.v*100).toFixed(1);
    $("cursor").setAttribute("visibility", elapsed<from ? "hidden" : "visible");
    $("cursor").setAttribute("transform","translate("+(xStart+xSpan*(elapsed-from)/(length-from))+" 0)");
    // 终点只有真实状态，面板保留最后一个已执行控制拍的测量及请求。
    const i = Math.min(experiment.frames.length-2, Math.floor(elapsed*15+1e-12));
    const beat = experiment.frames[i];
    const measured = beat.measurement[2]*180/Math.PI;
    $("sensor-readout").textContent = "第 "+(i+1)+" 拍 · 杆角真值 "+beat.angleDeg.toFixed(2)+"°";
    const filtered = feedback!=="raw" && noise.noiseScale>=LabSim.minFilterScale;
    $("estimate-readout").textContent = "本拍测量 "+measured.toFixed(2)+"°"+(filtered
      ? " → 估计 "+(beat.estimate[2]*180/Math.PI).toFixed(2)+"°" : " · 直接反馈");
    $("motor-readout").textContent = "请求 "+beat.request.toFixed(2)+" N → 实加 "+beat.force.toFixed(2)+" N";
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
    if (elapsed>=experiment.duration) elapsed = from;
    animation=requestAnimationFrame(tick);
    draw();
  }

  function run(auto, resumeAt = null) {
    stop();
    elapsed = 0;
    refreshNoise();
    for (const [id,preset] of Object.entries(scenarios)) {
      const active = setup.angleDeg === initial.angleDeg && setup.forceLimit === initial.forceLimit
        && setup.slewLimit === preset.slewLimit && $("pulse").checked === preset.pulse;
      $(id).setAttribute("aria-pressed",active);
    }
    runs = {};
    for (const key of keys) runs[key] = tryRun(key,feedback);
    experiment = runs[method];
    // 两档滤波均以直接测量为参照。无测量误差时不重复展示相同轨迹。
    const other = feedback==="raw" ? "kf" : "raw";
    $("legend").innerHTML = keys.map(k => {
      const paired = noise.noiseScale ? '<small>'+feedbackLabels[other]+' · '+
        outcome(tryRun(k,other), true)+'</small>' : '';
      return '<button data-play-method="'+k+'" style="--color:'+colors[k]+
        '" aria-pressed="'+(k===method)+'" title="切换至 '+k.toUpperCase()+' 回放">'+
        k.toUpperCase()+' <span>'+outcome(runs[k])+'</span>'+paired+'</button>';
    }).join("");
    all("[data-play-method]").forEach(b=>b.onclick=()=>selectController(b.dataset.playMethod));
    $("play").disabled=$("seek").disabled=!experiment;
    if (!experiment) {
      $("band-key").hidden=true;
      $("state").textContent="参数无效";
      $("state").dataset.status="failure";
      $("summary").textContent="请调整参数或重置";
      $("sensor-readout").textContent=$("estimate-readout").textContent=$("motor-readout").textContent="—";
      $("tail").disabled=true;
      $("trace").replaceChildren();
      $("stage").style.visibility="hidden";
      for (const id of ["angle","vcm","x","force","time"]) $(id).textContent="—";
      return;
    }
    $("stage").style.visibility="visible";
    $("seek").max=experiment.duration;
    length = Math.max(...keys.map(k=>runs[k]?.duration || 0),1/15);
    $("tail").disabled = experiment.duration<6;
    if ($("tail").disabled) zoom=false;
    if (zoom) elapsed=4;
    if (resumeAt!==null) elapsed=Math.min(experiment.duration,resumeAt);
    const why = experiment.missed.map(k=>stateNames[k]).join("、");
    $("summary").textContent = method.toUpperCase() + (why ? " 末 8 拍超限 · "+why : " 实线 · 点击曲线定位");
    plotTrace();
    if (auto && !reduceMotion.matches && elapsed<experiment.duration) start();
  }
  $("tail").onclick = () => {
    if (!experiment || experiment.duration<6) return;
    stop();
    zoom=!zoom;
    if (zoom) elapsed=4;
    plotTrace();
  };
  $("play").onclick = () => { if (animation) {stop();draw();} else start(); };
  $("seek").oninput = e => {
    if (!experiment) return;
    stop();
    // Chrome 会把 14/15 秒等非整拍秒数序列化成较短的小数。拖到末端时
    // 恢复实际终止时刻，避免末帧显示“暂停”或读到前一拍的力。
    const value = +e.target.value;
    elapsed = value >= experiment.duration - 1e-8
      ? experiment.duration : Math.max(0,value);
    if (elapsed<from) { zoom=false; plotTrace(); }
    else draw();
  };
  function scrubTrace(e) {
    if (!experiment) return;
    stop();
    const x = e.clientX - $("trace").getBoundingClientRect().left;
    elapsed = Math.max(from,Math.min(experiment.duration,from+(length-from)*(x-xStart)/xSpan));
    draw();
  }
  $("trace").onclick = scrubTrace;
  $("trace").onpointermove = e => { if (e.buttons===1) scrubTrace(e); };
  all("[data-trace]").forEach(b=>b.onclick=()=>{trace=b.dataset.trace;plotTrace();});
  document.addEventListener("visibilitychange",()=>{if(document.hidden){stop();draw();}});

  // 第四页沿用互动页的工况，左右移动时逐拍展示真正求出的预测序列。
  let plans = [];
  function drawPlan() {
    const slider = $("plan-step");
    const index = +slider.value;
    const sequence = plans[index] || [];
    $("plan-back").disabled = !index;
    $("plan-next").disabled = index >= plans.length-1;
    slider.disabled = plans.length<2;
    if (!sequence.length) {
      $("plan").replaceChildren();
      $("plan-size").textContent = "无规划";
      $("planned-force").textContent = "—";
      $("plan-time").textContent = "";
      $("plan-caption").textContent = "当前参数无法完成规划，请回第 3 页调整 MPC 参数。";
      return;
    }
    mark(slider);
    $("plan-size").textContent = sequence.length+" 拍 · "+(sequence.length/15).toFixed(2)+" s";
    $("planned-force").textContent = sequence[0].toFixed(2);
    $("plan-time").textContent = "第 "+(index+1)+" 拍 · "+(index/15).toFixed(2)+" s";
    const span = setup.forceLimit;
    const w = Math.max(250,$("plan").clientWidth);
    const h = Math.max(120,$("plan").clientHeight);
    const center = (h-20)/2;
    const step = (w-41)/sequence.length;
    let svg = '<svg viewBox="0 0 '+w+' '+h+'" aria-hidden="true">';
    for (const dir of [1,0,-1]) {
      const y = center - dir*(center-12);
      svg += '<path d="M34 '+y+'H'+w+'" stroke="#355064" stroke-dasharray="'+(dir ? "4 5":"none")+'"/>';
      svg += '<text text-anchor="end" x="30" y="'+(y+4)+'">'+Number((span*dir).toFixed(1))+'</text>';
    }
    sequence.forEach((force,i)=>{
      const x=35+step*(i+.5), value=force/span*(center-12);
      const color=i===0 ? colors.mpc : "#438aa9";
      svg += '<rect x="'+(x-.32*step)+'" y="'+(center-Math.max(value,0))+'" width="'+(.64*step)+
        '" height="'+Math.max(1,Math.abs(value))+'" rx="2" fill="'+color+'"><title>第 '+(i+1)+
        ' 拍 '+force.toFixed(3)+' N</title></rect>';
      if (step>19 || i===0 || i===sequence.length-1 || (i%3===0 && i<sequence.length-2)) {
        svg += '<text x="'+x+'" y="'+(h-4)+'" text-anchor="middle">'+(i+1)+'</text>';
      }
    });
    $("plan").innerHTML = svg+"</svg>";
    const kick = $("pulse").checked ? "，第 2 秒加外力" : "";
    const beat = calculate("mpc").frames[index];
    const phase = beat.fine ? "近直立权重" : "起步权重";
    $("plan-caption").textContent = "初始 "+setup.angleDeg+"°"+kick+" · "+feedbackLabel(feedback)+" · "+noiseLabel()+
      "。"+phase+"，本拍实加 "+beat.force.toFixed(2)+" N。上方为右推，下方为左推。";
  }
  function showPlan() {
    $("plan-feedback").textContent = feedback!=="raw" && noise.noiseScale>=LabSim.minFilterScale
      ? feedbackHelp()+"MPC 每隔 66.7 ms 读取一次估计。"
      : "每隔 66.7 ms，直接读取车位、车速、杆角和角速度的测量值。";
    try { plans = calculate("mpc").plans; }
    catch (error) { plans = []; }
    const slider=$("plan-step");
    slider.max = Math.max(1,plans.length-1);
    slider.value=0;
    drawPlan();
  }
  $("plan-step").oninput=drawPlan;
  function incrementPlan(delta) {
    const slider = $("plan-step");
    slider.value = Math.max(0,Math.min(plans.length-1,+slider.value+delta));
    drawPlan();
  }
  $("plan-back").onclick=()=>incrementPlan(-1);
  $("plan-next").onclick=()=>incrementPlan(1);

  // 第五页只读冻结后的独立数据，当前用户在浏览器调整的权重不会混入。
  const cleanMetrics = {
    success:["达标数","例","末 8 拍的车位、车速、杆角和角速度全部达标才计为成功。越界与超时都计入分母。"],
    position_cm:["车位误差","cm","全程车位均方根误差，越小表示小车离中心越近。"],
    angle_deg:["摆角误差","°","全程摆角均方根误差，越小表示摆杆越接近直立。"],
    settle_s:["回稳时间","s","从起步到最后一次进入稳定带且不再离开的时间，越短越好。"],
    energy:["用力代价","N²·s","实际电机推力平方的时间积分，越小表示总体用力越少。"],
    delta_n:["推力变化","N","逐回合相邻推力变化的均方根再取平均，越小越平稳。"],
  };
  const noiseMetrics = {
    success: cleanMetrics.success,
    timeout: ["超时数","例","跑满 6 秒，但最后 8 拍未能持续满足全部要求。越界另计。"],
    tailVelocity:["车速","cm/s","末 2 秒真实车速的均方根。即使最终未达标，完整回合也计入。"],
    tailPosition:["车位","cm","末 2 秒小车偏离中心的均方根，越小越接近中心。"],
    tailAngle:["杆角","°","末 2 秒真实摆角的均方根，越小表示摆杆越接近直立。"],
    tailDelta:["推力变化","N","末 2 秒相邻实加推力差的均方根。越小越平稳，但未必更容易达标。"],
  };
  const diagnosticMetrics = {
    timeout: noiseMetrics.timeout,
    x:["车位超限","例","末 8 拍中至少一次偏离中心超过 2 cm。"],
    v:["车速超限","例","末 8 拍中至少一次车速绝对值超过 5 cm/s。"],
    theta:["杆角超限","例","末 8 拍中至少一次偏离直立超过 1°。"],
    omega:["角速度超限","例","末 8 拍中至少一次角速度绝对值超过 5°/s。"],
  };
  const cleanGroups = window.CleanResults?.groups || [];
  const noiseGroups = {
    raw: window.NoiseResults?.groups || [],
    kf: window.NoiseResults?.filtered || [],
    fast: window.NoiseResults?.fast || [],
  };
  // 教学对照是预先复算的数据，不读取第 3 页的增益、噪声强度或随机种子。
  const preferred = atStudy && launch.has("feedback") ? requested : "fast";
  let studyFeedback = noiseGroups[preferred].length ? preferred : "raw";
  for (const mode of modes) $("study-"+mode).disabled = !noiseGroups[mode].length;
  const cleanNote = $("results-note").textContent;
  let noisy = false, metrics = cleanMetrics, groups = cleanGroups;
  const shortcuts = {"all-scenarios":"all","slew-scenario":"slew","rail-scenario":"rail"};
  const noiseShortcuts = {"view-quiet":"quiet","view-sensor":"sensor","view-motor":"motor","view-both":"both"};
  const sceneInfo = {
    quiet:"关闭两类噪声，与其余三组使用相同的 64 个初态。",
    sensor:"仅在四个状态读数上叠加 1 倍测量噪声，电机不加随机误差。",
    motor:"状态读数准确。电机在限幅和限差前叠加标准差 0.15 N 的误差。",
    both:"同时施加 1 倍测量噪声和 0.15 N 电机噪声。比较推力变化与车速，看平稳性和精度的取舍。",
    all:"10 类工况等量配对。MPC 在力差受限时达标更多，窄轨上达标更少。",
    angle:"从静止出发，摆杆向左或向右偏离竖直方向 3° 至 17°。",
    position:"摆杆初始直立，小车与中心相距 18 至 55 cm。",
    velocity:"小车从中心起步，初速大小为 0.35 至 1.10 m/s。",
    spin:"摆杆初始直立，初始角速度大小为 25 至 85°/s。",
    mass:"小车质量比标称值增大或减小 10% 至 25%。控制器不知道实际质量。",
    length:"摆杆长度比标称值增大或减小 10% 至 25%。控制器不知道实际长度。",
    pulse:"第 2 秒起施加 1.4 至 3.8 N 的未知水平外力，持续 4 拍。",
    force:"三者使用相同的电机推力上限，每组在 3 至 7 N 间取值。",
    slew:"每拍最多改变 1 至 3 N，首拍从零开始。共同成功样本少，误差均值仅供参考。",
    rail:"轨道半宽为 16 至 43 cm。小车一旦越界，立即终止这一回合。",
  };
  let metric = "success";
  function results() {
    if (!groups.length) {
      $("comparison").hidden=true;
      $("scene").disabled=true;
      $("results-note").textContent="暂无复验数据。请查看第 3 页的单次仿真。";
      return;
    }
    const g = groups.find(item=>item.id===$("scene").value) || groups[0];
    const diagnosing = metrics===diagnosticMetrics;
    const raw = (k,id) => g[k].exceeded?.[id] ?? g[k][id];
    const format = (id,v) => !Number.isFinite(v) ? "—" : diagnosing || ["success","timeout"].includes(id)
      ? v+" / "+g.n : Number(v).toFixed(["delta_n","tailDelta"].includes(id) ? 3:2);
    if (page===5) {
      const url = (noisy ? "?study=noise&feedback="+studyFeedback : "")+"#slide-5";
      if (url!==location.search+location.hash) {
        history.replaceState(null,"",noisy ? url : location.pathname+url);
        shownUrl = location.href;
      }
    }
    for (const mode of modes) {
      $("study-"+mode).setAttribute("aria-pressed",studyFeedback===mode);
    }
    $("sample-size").textContent = g.name+" · "+g.n+" 例";
    $("metric-title").textContent = metrics[metric][0]+" · "+metrics[metric][1];
    $("metric-copy").textContent = metrics[metric][2];
    const common = Number.isInteger(g.common) ? "三者共同达标 "+g.common+" / "+g.n+" 例。" : "";
    $("results-title").textContent = noisy
      ? feedbackLabels[studyFeedback]+(diagnosing ? " · 末 8 拍超限" : " · 末段表现")
      : "历史复验 · 固定权重";
    $("diagnose").textContent = diagnosing ? "← 返回表现" : "查看超限项 →";
    $("diagnose").setAttribute("aria-pressed",diagnosing);
    $("sample-caption").textContent = diagnosing
      ? "按回合统计，每项只计一次。同一回合可有多项超限，各项之和可能大于超时数。"
      : (noisy ? "三者共同跑满 "+g.commonFull+" / "+g.n+" 例。" : common)+sceneInfo[g.id];
    for (const [id,group] of Object.entries(noisy ? noiseShortcuts : shortcuts)) {
      $(id).setAttribute("aria-pressed",group===g.id);
    }
    $("score-body").innerHTML = Object.entries(metrics).map(([id,[name,unit]])=>{
      const cells = keys.map(k=>'<td>'+format(id,raw(k,id))+'</td>').join("");
      return '<tr data-active="'+(metric===id)+'"><th scope="row"><button data-metric="'+id+
        '" aria-pressed="'+(metric===id)+'">'+name+' <small>'+unit+'</small></button></th>'+cells+'</tr>';
    }).join("");
    all("[data-metric]").forEach(b=>b.onclick=()=>{
      metric=b.dataset.metric;
      results();
      document.querySelector('[data-metric="'+metric+'"]')?.focus();
    });
    const count = diagnosing || metric==="success" || metric==="timeout";
    // 三种反馈使用同一个横轴范围，切换时条形长度才可直接比较。
    const sameScene = noisy ? Object.values(noiseGroups).flat().filter(item=>item.id===g.id) : [g];
    const peak = count ? g.n : Math.max(1e-12,...sameScene.flatMap(item=>
      keys.map(k=>item[k][metric] || 0)));
    $("bars").innerHTML=keys.map(k=>{
      const value = raw(k,metric);
      const label = count && g.n ? (100*value/g.n).toFixed(1)+"%" : format(metric,value);
      const width = Number.isFinite(value) ? 100*value/peak : 0;
      return '<div style="--color:'+colors[k]+'"><div class="row"><b>'+k.toUpperCase()+'</b><span>'+
        label+'</span></div><div class="track"><i style="width:'+width+'%"></i></div></div>';
    }).join("");
  }
  function selectStudy(useNoise) {
    noisy = useNoise;
    metric = "success";
    metrics = noisy ? noiseMetrics : cleanMetrics;
    groups = noisy ? noiseGroups[studyFeedback] : cleanGroups;
    $("study-feedback").hidden = !noisy;
    $("noise-study").setAttribute("aria-pressed",noisy);
    $("clean-study").setAttribute("aria-pressed",!noisy);
    $("clean-shortcuts").hidden = noisy;
    $("noise-shortcuts").hidden = !noisy;
    $("comparison").hidden = $("scene").disabled = !groups.length;
    $("diagnose").hidden=!noisy;
    $("metric-hint").hidden=noisy;
    $("results-note").textContent = noisy ?
      "MPC 随状态调权。直接测量为 15 Hz。75 Hz 组每拍多测 4 次，结果包含提高采样率的影响。测量无噪声时直接采用测量。计数用全部回合，其余按三者共同跑满 6 秒的回合计算，含超时。本表不随调参改变。" : cleanNote;
    $("scene").innerHTML=groups.map(g=>'<option value="'+g.id+'">'+g.name+'</option>').join("");
    $("scene").value=noisy ? "both" : "all";
    results();
  }
  $("diagnose").onclick=()=>{
    if (!noisy) return;
    metrics = metrics===noiseMetrics ? diagnosticMetrics : noiseMetrics;
    metric = metrics===diagnosticMetrics ? "v" : "success";
    results();
  };
  for (const mode of modes) {
    $("study-"+mode).onclick = () => {
      if (!noisy || !noiseGroups[mode].length) return;
      studyFeedback = mode;
      groups = noiseGroups[mode];
      results();
    };
  }
  $("noise-study").onclick=()=>selectStudy(true);
  $("clean-study").onclick=()=>selectStudy(false);
  $("scene").onchange=results;
  selectStudy(noiseGroups[studyFeedback].length > 0);
  for (const [id,group] of Object.entries({...shortcuts,...noiseShortcuts})) {
    $(id).onclick=()=>{
      $("scene").value=group;
      results();
    };
  }

  let shownUrl;
  function show() {
    shownUrl = location.href;
    const params = new URLSearchParams(location.search);
    const policy = params.get("policy");
    const classic = keys.includes(policy);
    const traceParam = params.get("trace");
    if (["vCm","angleDeg","x","force"].includes(traceParam)) trace = traceParam;
    let n = Number(location.hash.match(/^#slide-(\d+)$/)?.[1]) || 1;
    if (!location.hash && params.get("study")==="noise") n=5;
    else if (!location.hash && (params.has("feedback") || params.has("noise"))) n=3;
    else if (location.hash==="#control-loops" || n===13 || (!location.hash && policy)) {
      n = classic ? 3 : 2;
    } else {
      const legacy = {6:2,7:3,8:2,9:4,10:5,11:3,12:5};
      n = legacy[n] || (n>5 ? 1 : n);
    }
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

    if (n===2 && classic) describe(policy);
    if (n===3) choose(classic ? policy : method, true);
    if (n===4) showPlan();
    if (n===5) {
      if (params.get("study")==="noise" && !noisy) selectStudy(true);
      else results();
    }
    window.scrollTo(0,0);
  }
  function go(n) {
    if (n<1 || n>5 || n===page) return;
    history.pushState(null,"",location.pathname+"#slide-"+n);
    show();
  }
  all("#pages a").forEach((a,i)=>a.onclick=e=>{
    if (e.ctrlKey || e.metaKey || e.shiftKey) return;
    e.preventDefault(); go(i+1);
  });
  function selectController(key) {
    choose(key,true);
  }
  all("[data-controller]").forEach(b=>b.onclick=()=>selectController(b.dataset.controller));
  // 使用同页导航，以便从预测页回来时保留滑块、外力和控制器参数。
  for (const link of [$("try-method"),$("try-mpc")]) {
    link.onclick=e=>{
      if (e.ctrlKey || e.metaKey || e.shiftKey) return;
      e.preventDefault();
      history.pushState(null,"",link.getAttribute("href"));
      show();
    };
  }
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

    if(page===4) drawPlan();
  });
  window.addEventListener("beforeprint",()=>{
    if (!experiment) choose(method,false); else plotTrace();
    showPlan();
    results();
  });
  show();
})();
