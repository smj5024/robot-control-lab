/* 训练数据与展示逻辑，仅使用经检查的公开摘要，不读取本地运行记录。 */
(() => {
  "use strict";
  const el = id => document.getElementById(id);
  // success 为 balance_weights 中 11、22、33 三次训练在 24 例开发组上的达标数之和。
  // value、actor 来自 tools/check_lab_learning.py 按原训练配置复跑的分段均值。
  // 正式组各种子的成功数、均分取自 servo-v1 同一批 96 个工况。
  const history = {
    ppo: {
      success: [42,20,16,10,9,15,13,11,16,18,18,18,18,19,19,18],
      value: [159.9134,147.99361,106.53967,100.41401,129.59238,127.27993,
        115.10807,114.58585,97.11568,155.51647,143.25901,129.95687,
        155.5076,171.46333,141.26976,149.69189],
      actor: [-.003083,-.002580,-.004811,-.004451,-.002781,-.004042,
        -.003747,-.001975,-.003172,-.001898,-.002113,-.002257,-.002333,
        -.002617,-.002009,-.004371],
      official: {11:[76,63.95,61.63],22:[56,54.06,61.78],33:[39,47.64,61.34]},
      selected: {11:26624,22:2048,33:2048},
      color: "#6ae1ff",
      captions: {
        success:"每个检查点合计 3 次训练、每次 24 例。首个检查点达标 42 次，末次只剩 18 次。",
        value:"价值损失衡量回报预测与目标之间的均方误差。它会反复升降，选策略时仍要看达标数。",
        actor:"策略损失反映限制更新幅度后的优化目标。数值可以为负，不能当作控制得分。",
      },
    },
    sac: {
      success: [51,42,37,36,36,36,25,19,18,15,1,1,0,0,0,0],
      value: [14.77536,4.48917,2.91829,2.28334,.95916,.97519,1.30418,
        2.0812,2.43373,2.43398,2.07063,1.99688,2.21207,2.46036,2.5241,2.56369],
      actor: [.942579,.085631,-.904544,-1.994804,-3.106727,-3.899137,
        -4.502217,-4.956916,-4.844495,-3.739051,-1.650836,1.220723,
        4.930524,9.233396,13.84085,18.815687],
      official: {11:[67,57.52,61.79],22:[76,64.13,61.84],33:[75,63.56,61.85]},
      selected: {11:2048,22:6144,33:6144},
      color: "#b7a0ff",
      captions: {
        success:"每个检查点合计 3 次训练、每次 24 例。首个检查点达标 51 次，最后四次都没有达标。",
        value:"双 Q 损失是两套价值预测的平均平方误差。它从 14.78 降到 2.56，末次开发验证却没有一例达标。",
        actor:"策略损失兼顾动作的预期价值与探索。后期上升时，开发组达标数已经接近零。",
      },
    },
  };
  let method = "ppo";
  let metric = "success";
  let seed = 11;
  let point = 0;
  const steps = i => ((i+1)*2048).toLocaleString("en-US");

  // 同一个画线函数也用于调参页。图宽按浏览器实际布局计算，窄屏下保留刻度字号。
  function graph(host, values, options) {
    const {color, lo, hi, format, marks, xLabel, count, xlabelAt, rawX} = options;
    const w = Math.round(host.clientWidth || 520);
    const h = Math.round(host.clientHeight || 180);
    const left = options.left || 45, right = 9, top = 10, base = h-24;
    const x = i => left + (w-left-right) * i/(rawX || values.length-1);
    const y = v => top + (base-top) * (hi-v)/(hi-lo);
    const fill = host.id+"-fill";
    const path = values.map((v,i) => {
      if (!i) return "M"+x(i)+" "+y(v);
      // 电机在两次控制间保持上次施加的推力。
      return options.hold ? "H"+x(i)+"V"+y(v) : "L"+x(i)+" "+y(v);
    }).join(" ");
    let lines = "";
    for (let j=0;j<=count;j++) {
      const v = lo+(hi-lo)*j/count;
      lines += `<path d="M${left} ${y(v)}H${w-right}" stroke="#314559" stroke-dasharray="3 4"/>
        <text x="${left-8}" y="${y(v)+4}" text-anchor="end">${format(v)}</text>`;
    }
    for (const i of marks) {
      const anchor = i===0 ? "start" : i===marks.at(-1) ? "end" : "middle";
      lines += `<text x="${x(i)}" y="${h-3}" text-anchor="${anchor}">${xLabel(i)}</text>`;
    }
    if (lo<0 && hi>0) lines += `<path d="M${left} ${y(0)}H${w-right}" stroke="#537085"/>`;
    const dots = xlabelAt ? values.map((v,i) =>
      `<circle cx="${x(i)}" cy="${y(v)}" r="3" fill="${color}"/>`).join("") : "";
    const foot = y(Math.max(lo,Math.min(hi,0)));
    host.innerHTML = `<svg width="100%" height="100%" viewBox="0 0 ${w} ${h}" aria-hidden="true">
      <defs><linearGradient id="${fill}" x1="0" y1="0" x2="0" y2="1">
        <stop stop-color="${color}" stop-opacity=".22"/><stop offset="1" stop-color="${color}" stop-opacity=".015"/>
      </linearGradient></defs>
      <g fill="#96afc4" font-size="12" font-family="Consolas,monospace">${lines}</g>
      <path d="${path}V${foot}H${left}Z" fill="url(#${fill})"/>
      <path d="${path}" fill="none" stroke="${color}" stroke-width="2.4" stroke-linejoin="round"/>
      ${dots}<g class="cursor" stroke="${color}">
        <path d="M0 ${top}V${base}" stroke-dasharray="4 3" stroke-opacity=".86"/>
        <circle r="5" stroke-width="2.5" fill="#081829"/>
      </g></svg>`;
    const cursor = host.querySelector(".cursor");
    return {
      set(i,v) {
        cursor.setAttribute("transform", "translate("+x(i)+" 0)");
        cursor.querySelector("circle").setAttribute("cy",y(v));
      },
      index(px) {
        return Math.max(0,Math.min(1,(px-host.getBoundingClientRect().left-left)/(w-left-right)));
      },
    };
  }

  let plot;
  function inspect(i) {
    point = i;
    const v = history[method][metric][i];
    const digits = metric === "success" ? 0 : metric === "actor" && method === "ppo" ? 6 : 3;
    el("curve-value").textContent = v.toFixed(digits);
    el("curve-units").textContent = metric === "success" ? "/ 72 次达标" : "损失均值";
    el("checkpoint").textContent = steps(i)+" 步";
    const slider = el("checkpoint-slider");
    slider.value = i;
    slider.style.setProperty("--fill",(100*i/15)+"%");
    slider.setAttribute("aria-valuetext",steps(i)+" 步，"+v.toFixed(digits));
    plot.set(i,v);
  }

  function renderPlot() {
    const item = history[method];
    const ppo = method === "ppo";
    const [lo,hi] = {
      success:[0,72],value:ppo ? [80,180] : [0,16],actor:ppo ? [-.006,0] : [-6,20],
    }[metric];
    const host = el("curve");
    plot = graph(host,item[metric], {
      color:item.color, lo, hi, count:metric === "actor" && ppo ? 3 : 4,
      format:v => ppo && metric === "actor" ? v.toFixed(3) : Number(v.toFixed(1)),
      left: ppo && metric === "actor" ? 58 : 34,
      marks:host.clientWidth<390 ? [0,7,15] : [0,3,7,11,15], xLabel:steps, xlabelAt:true,
    });
    const copy = item.captions[metric];
    host.setAttribute("aria-label",copy);
    el("curve-caption").textContent = copy + (metric === "success" ? "" :
      " 按原配置复跑，每 2,048 步取均值后再对三个种子平均。");
    inspect(point);
  }

  function chooseMetric(value) {
    metric = value;
    el("curve-choices").querySelectorAll("button").forEach(b => {
      b.setAttribute("aria-pressed", b.dataset.metric === metric);
    });
    renderPlot();
  }

  function renderScores() {
    const item = history[method], name = method.toUpperCase();
    const [passed, score, calibrated] = item.official[seed];
    const rows = [
      ["PID 2",77,65.12],["LQR 8",77,65.17],
      ["原始 "+name,passed,score],["校准 "+name,78,calibrated],
    ];
    el("scores").querySelector("tbody").innerHTML = rows.map(([label,n,total]) =>
      `<tr><td>${label}</td><td>${n} / 96</td><td>${total.toFixed(2)}</td></tr>`).join("");
    el("seeds").querySelectorAll("button").forEach(b => b.setAttribute("aria-pressed",+b.dataset.seed===seed));
    el("evaluation").textContent = name+" 选中第 "+item.selected[seed].toLocaleString("en-US")+
      " 步。校准后比 LQR 多通过 1 例，LQR 的综合分仍更高。";
  }

  function setMethod(value) {
    method = value;
    const ppo = value === "ppo";
    document.querySelectorAll(".rl-switch button").forEach(b => {
      b.setAttribute("aria-pressed",b.dataset.rl===method);
    });
    for (const i of [4,5]) el("slide-"+i).style.setProperty("--slider",history[method].color);
    el("learning-mode").textContent = ppo ? "PPO · 近期轨迹" : "SAC · 经验回放";
    el("training-loop").innerHTML = LabArt.training(method);
    el("training-loop").setAttribute("aria-label", "环境提供观测和奖励。策略给出动作，电机施力。"+
      (ppo ? "近期轨迹用于更新策略。" : "从经验池采样，更新两个价值网络和策略。"));
    el("loop-caption").textContent = "策略网络有两层，每层 32 个单元。实测时固定网络权重，电机推力限制在 ±10 N。";
    el("update-title").textContent = ppo ? "PPO 用近期轨迹小步更新" : "SAC 从历史经验里学习";
    el("update-copy").textContent = ppo
      ? "采集近期轨迹，估计哪些动作比预期更好。限制单次策略变化，减少大幅改动。"
      : "从经验池随机抽样，用两套价值估计评价动作。本轮固定策略的隐藏层，只微调输出层。";
    el("curve-choices").innerHTML = [
      ["success","达标数"],["value",ppo ? "价值损失" : "双 Q 损失"],["actor","策略损失"],
    ].map(([key,name]) => `<button data-metric="${key}">${name}</button>`).join("");
    chooseMetric(metric);
    renderScores();
  }

  document.querySelectorAll("[data-rl]").forEach(b => {
    b.addEventListener("click",()=>setMethod(b.dataset.rl));
  });
  el("curve-choices").addEventListener("click", e => {
    if (e.target.dataset.metric) chooseMetric(e.target.dataset.metric);
  });
  el("seeds").addEventListener("click",e => {
    if (e.target.dataset.seed) { seed = +e.target.dataset.seed; renderScores(); }
  });
  el("checkpoint-slider").oninput = e => inspect(+e.target.value);
  el("curve").onpointermove = e => {
    if (e.pointerType === "mouse") inspect(Math.round(15*plot.index(e.clientX)));
  };
  el("curve").onclick = e => inspect(Math.round(15*plot.index(e.clientX)));
  setMethod("ppo");
  window.LabLearning = {graph,renderPlot,setMethod};
})();
