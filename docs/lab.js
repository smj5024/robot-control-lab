/* 演示导航、交互参数及逐拍回放。不从网络获取数据。 */
(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const all = selector => [...document.querySelectorAll(selector)];
  const policies = {
    pid: ["串级 PID","先根据车位偏差给出目标倾角，再让角度环驱动小车追上摆杆。"],
    lqr: ["离散 LQR","把车位、车速、杆角和角速度一起反馈。提高用力代价后，控制器会更节制地施力。"],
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
    const available = key === "pid" || key === "lqr";
    all("[data-method]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.method===key));
    $("method-title").textContent = policies[key][0];
    $("tested").textContent = available ? "已接入仿真" : "方法示意";
    $("loop").innerHTML = LabArt.classic(key);
    $("loop").setAttribute("aria-label",policies[key].join("。"));
    $("method-caption").textContent = policies[key][1];
    $("try-method").hidden = !available;
    if (available) $("try-method").href = "?policy="+key+"#slide-3";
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
  let setup = {angleDeg:12,forceLimit:10};
  const selected = {pid:"base", lqr:"base"};
  const gain = {pid:{...LabSim.defaults.pid},lqr:{...LabSim.defaults.lqr}};
  let experiment, elapsed = 0, animation = 0, last, trace = "angleDeg", line;
  const statusText = {success:"达标",timeout:"超时",failure:"越界"};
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
        if (config !== setup) selected[method] = $("preset").value = "custom";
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

  function choose(key, auto = false) {
    method = key;
    all("[data-controller]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.controller === method));
    const ids = method === "pid" ? ["PID 2","PID 7"] : ["LQR 8","LQR 6"];
    $("preset").innerHTML = `<option value="base">基线 · ${ids[0]}</option>
      <option value="extra">12/17 复调 · ${ids[1]}</option><option value="custom" disabled>自定义参数</option>`;
    $("preset").value = selected[method];
    settings($("initial"),specs.shared,setup);
    settings($("gains"),specs[method],gain[method]);
    run(auto);
  }
  $("preset").onchange = e => {
    selected[method] = e.target.value;
    gain[method] = {...(selected[method]==="base" ? LabSim.defaults : challenger)[method]};
    choose(method,true);
  };
  $("reset").onclick = () => {
    selected[method] = "base";
    gain[method] = {...LabSim.defaults[method]};
    setup = {angleDeg:12,forceLimit:10};
    $("pulse").checked = false;
    $("speed").value = "1";
    choose(method);
  };
  $("pulse").onchange = () => run(true);

  function plotTrace() {
    if (!experiment) return;
    const values = experiment.frames.map(f=>f[trace]);
    const limit = Math.max(...values.map(Math.abs), trace==="x" ? .01 : 1);
    const digits = trace==="x" ? 2 : 1;
    const bound = Math.ceil(limit*(10**digits))/(10**digits);
    const length = experiment.frames.length - 1;
    const graph = $("trace");
    const marks = graph.clientWidth < 400 ? [0,length/2,length] :
      [0,length/4,length/2,3*length/4,length];
    line = LabLearning.graph(graph,values,{
      lo:-bound,hi:bound,count:2,color:"#6ae1ff",format:v=>Number(v.toFixed(digits)),
      hold:trace==="force",marks,xLabel:i=>Number((i/15).toFixed(2))+"s",
    });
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
    $("time").textContent = elapsed.toFixed(2)+" / "+experiment.duration.toFixed(2)+" s";
    $("seek").value = elapsed;
    mark($("seek"));
    const end = elapsed >= experiment.duration;
    const flag = end ? experiment.status : animation ? "running" : "paused";
    $("state").textContent = end ? statusText[flag] : animation ? "运行中" : elapsed ? "暂停" : "待开始";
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
    // 曲线按控制拍连线，光标和动画共用同一个模拟时钟。
    const t = elapsed*15, i = Math.min(Math.floor(t),experiment.frames.length-1);
    const a = experiment.frames[i][trace], b = experiment.frames[i+1]?.[trace] ?? a;
    line.set(t,trace === "force" ? f.force : a+(b-a)*(t-i));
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
    if (elapsed>=experiment.duration) elapsed=0;
    animation=requestAnimationFrame(tick);
    draw();
  }
  function run(auto) {
    stop();
    elapsed=0;
    try {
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
  $("seek").oninput = e => {stop();elapsed=+e.target.value;draw();};
  $("trace").onclick = e => {
    if (!experiment) return;
    stop(); elapsed=line.index(e.clientX)*experiment.duration; draw();
  };
  all("[data-trace]").forEach(b=>b.onclick=()=>{trace=b.dataset.trace;plotTrace();});
  document.addEventListener("visibilitychange",()=>{if (document.hidden) {stop();draw();}});

  let shownUrl;
  function show() {
    shownUrl = location.href;
    const policy = new URLSearchParams(location.search).get("policy");
    const classic = ["lqr","pid"].includes(policy), learning = ["ppo","sac"].includes(policy);
    const old = location.hash==="#control-loops" || location.hash==="#slide-13";
    let n = Number(location.hash.match(/^#slide-(\d+)$/)?.[1]) || 1;
    const legacy = {6:2,7:3,8:2,9:4,10:5,11:3,12:5};
    if (old || (!location.hash && policy)) n = learning ? 4 : classic ? 3 : 2;
    else n = legacy[n] || (n>5 ? 1 : n);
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
    if ((n===4 || n===5) && learning) LabLearning.setMethod(policy);
    if (n===5) LabLearning.renderPlot();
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
