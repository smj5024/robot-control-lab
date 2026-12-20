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
      value: [
        159.91339991, 147.99361019, 106.53967404, 100.41400954,
        129.5923754, 127.27992787, 115.1080659, 114.58584911,
        97.115677764, 155.5164722, 143.25900575, 129.95686835,
        155.50759917, 171.46332953, 141.26976286, 149.69189485,
      ],
      actor: [
        -0.0030835077523, -0.0025797827911, -0.0048113572981, -0.0044512948765,
        -0.0027812523391, -0.004041809773, -0.0037465277661, -0.0019746352506,
        -0.0031715793909, -0.001898163379, -0.0021132916263, -0.0022574801333,
        -0.0023327737599, -0.0026170712141, -0.0020084623454, -0.0043706633781,
      ],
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
      value: [
        14.775356906, 4.4891669088, 2.9182926302, 2.283336968,
        0.95915669944, 0.97519225082, 1.3041850229, 2.0811976373,
        2.4337306447, 2.433978317, 2.0706330325, 1.9968821276,
        2.212074591, 2.4603579569, 2.5240998052, 2.5636943168,
      ],
      actor: [
        0.94257895809, 0.085630875532, -0.90454365377, -1.9948042798,
        -3.1067270769, -3.8991374831, -4.5022166956, -4.956915934,
        -4.8444945199, -3.7390509571, -1.6508364404, 1.2207229312,
        4.9305244659, 9.2333962252, 13.840849956, 18.815686625,
      ],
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
  // 来自 docs/experiments/jitter.md 的独立 1,536 例保留组对照，与左侧 96 例不混算。
  // 原观测器单列、不称 LQG；q22 为标准 LQG 结构，a12/g13 为自适应滤波与推力修正扩展。
  const jitterOfficial = Object.freeze({
    rows: [
      ["原观测器", "524 (34.11%)", "164", "0.3282", "4.01"],
      ["标准 LQG (q22)", "533 (34.70%)", "135", "0.2625", "3.69"],
      ["自适应滤波 (a12)", "548 (35.68%)", "165", "0.2446", "3.71"],
      ["自适应+修正 (g13)", "604 (39.32%)", "188", "0.2282", "3.85"],
    ],
    summary:
      "固定 LQR 8；原观测器单列。相对 a12，g13 通过率 +3.65 百分点（95% 区间 +2.08 至 +5.34），" +
      "恢复 +8.98 百分点（+5.47 至 +12.89），抖动 −6.70%，摆角/角速度估计仅增 0.0015%/0.0297%。",
    tradeoff:
      "代价：末 30 拍车速 RMS +3.62%，95 分位峰值 12.05 → 12.43 cm/s，" +
      "位置/摆角/角速度超限增 49/17/39 例；保留原默认观测器。",
  });
  let method = "ppo";
  let metric = "success";
  let seed = 11;
  let point = 0;
  let bench = "servo";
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
    // 可选限值参考带（仅绘虚线，不叠重复图内文字）与次级对照曲线，兼容原有调用。
    let bands = "";
    if (options.bands) {
      for (const b of options.bands) {
        const val = typeof b === "number" ? b : b.value;
        if (val < lo || val > hi) continue;
        const bc = typeof b === "number" ? "#70e5be" : (b.color || "#70e5be");
        bands += `<path d="M${left} ${y(val)}H${w-right}" stroke="${bc}" stroke-dasharray="6 4" stroke-width="1.35" opacity=".82"/>`;
      }
    }
    let compareLine = "";
    const compare = options.compare;
    const compareColor = options.compareColor || "#ffa969";
    if (compare && compare.length) {
      const cpath = compare.map((v, i) => {
        if (!i) return "M" + x(i) + " " + y(v);
        return options.hold ? "H" + x(i) + "V" + y(v) : "L" + x(i) + " " + y(v);
      }).join(" ");
      compareLine = `<path d="${cpath}" fill="none" stroke="${compareColor}" stroke-width="1.75" stroke-dasharray="5 4" stroke-linejoin="round" opacity=".88"/>`;
    }
    const dots = xlabelAt ? values.map((v,i) =>
      `<circle cx="${x(i)}" cy="${y(v)}" r="3" fill="${color}"/>`).join("") : "";
    const foot = y(Math.max(lo,Math.min(hi,0)));
    const clipId = host.id + "-clip";
    const clampY = v => y(Math.max(lo, Math.min(hi, v)));
    host.innerHTML = `<svg width="100%" height="100%" viewBox="0 0 ${w} ${h}" aria-hidden="true">
      <defs>
        <linearGradient id="${fill}" x1="0" y1="0" x2="0" y2="1">
          <stop stop-color="${color}" stop-opacity=".22"/><stop offset="1" stop-color="${color}" stop-opacity=".015"/>
        </linearGradient>
        <clipPath id="${clipId}"><rect x="${left}" y="${top - 2}" width="${Math.max(1, w - left - right)}" height="${Math.max(1, base - top + 4)}"/></clipPath>
      </defs>
      <g fill="#96afc4" font-size="12" font-family="Consolas,monospace">${lines}</g>
      <g clip-path="url(#${clipId})">
        ${bands}
        <path d="${path}V${foot}H${left}Z" fill="url(#${fill})"/>
        ${compareLine}
        <path d="${path}" fill="none" stroke="${color}" stroke-width="2.4" stroke-linejoin="round"/>
        ${dots}
      </g>
      <g class="cursor" stroke="${color}">
        <path d="M0 ${top}V${base}" stroke-dasharray="4 3" stroke-opacity=".86"/>
        ${compare ? `<circle class="cursor-ref" r="4" stroke="${compareColor}" stroke-width="2" fill="#081829"/>` : ""}
        <circle class="cursor-main" r="5" stroke-width="2.5" fill="#081829"/>
      </g></svg>`;
    const cursor = host.querySelector(".cursor");
    const mainDot = cursor.querySelector(".cursor-main");
    const refDot = cursor.querySelector(".cursor-ref");
    return {
      set(i,v,cv) {
        cursor.setAttribute("transform", "translate("+x(i)+" 0)");
        mainDot.setAttribute("cy",clampY(v));
        if (refDot) {
          if (cv === undefined || !Number.isFinite(cv)) {
            refDot.setAttribute("visibility", "hidden");
          } else {
            refDot.setAttribute("visibility", "visible");
            refDot.setAttribute("cy", clampY(cv));
          }
        }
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
    const jitter = bench === "jitter";
    document.querySelectorAll("[data-bench]").forEach(b => {
      b.setAttribute("aria-pressed", b.dataset.bench === bench);
    });
    const badge = el("bench-badge");
    if (badge) badge.textContent = jitter ? "1,536 个工况 · 独立协议" : "96 个工况";
    const seedRow = el("seed-row");
    if (seedRow) seedRow.hidden = jitter;
    const rubric = el("rubric-servo");
    if (rubric) rubric.hidden = jitter;
    const jitterFoot = el("jitter-foot");
    if (jitterFoot) jitterFoot.hidden = !jitter;

    const head = el("scores").querySelector("thead");
    const body = el("scores").querySelector("tbody");
    if (jitter) {
      head.innerHTML = "<tr><th>方案</th><th>通过 /1536</th><th>恢复 /256</th><th>抖动 N</th><th>车速 cm/s</th></tr>";
      body.innerHTML = jitterOfficial.rows.map(([label, pass, rec, du, spd]) =>
        `<tr><td>${label}</td><td>${pass}</td><td>${rec}</td><td>${du}</td><td>${spd}</td></tr>`).join("");
      el("evaluation").textContent = jitterOfficial.summary;
      const tradeoff = el("jitter-tradeoff");
      if (tradeoff) tradeoff.textContent = jitterOfficial.tradeoff;
      return;
    }

    const item = history[method], name = method.toUpperCase();
    const [passed, score, calibrated] = item.official[seed];
    const rows = [
      ["PID 2",77,65.12],["LQR 8",77,65.17],
      ["原始 "+name,passed,score],["校准 "+name,78,calibrated],
    ];
    head.innerHTML = "<tr><th>控制器</th><th>达标数</th><th>综合分</th></tr>";
    body.innerHTML = rows.map(([label,n,total]) =>
      `<tr><td>${label}</td><td>${n} / 96</td><td>${total.toFixed(2)}</td></tr>`).join("");
    el("seeds").querySelectorAll("button").forEach(b => b.setAttribute("aria-pressed",+b.dataset.seed===seed));
    el("evaluation").textContent = name+" 选中第 "+item.selected[seed].toLocaleString("en-US")+
      " 步。校准后比 LQR 多通过 1 例，LQR 的综合分仍更高。";
  }

  function setBench(value) {
    bench = value === "jitter" ? "jitter" : "servo";
    renderScores();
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
  document.querySelectorAll("[data-bench]").forEach(b => {
    b.addEventListener("click", () => setBench(b.dataset.bench));
  });
  el("checkpoint-slider").oninput = e => inspect(+e.target.value);
  el("curve").onpointermove = e => {
    if (e.pointerType === "mouse") inspect(Math.round(15*plot.index(e.clientX)));
  };
  el("curve").onclick = e => inspect(Math.round(15*plot.index(e.clientX)));
  setMethod("ppo");
  window.LabLearning = {graph,renderPlot,setMethod,setBench};
})();
