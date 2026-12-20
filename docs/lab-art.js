/* 自绘机械示意图，展示与仿真共用车体、转轴和摆杆。 */
(() => {
  "use strict";
  const cyan = "#6ae1ff";
  const amber = "#ffa969";
  const pale = "#e4effa";
  const muted = "#9bb3c8";

  function gradient(id, vertical, colors) {
    const axis = vertical ? 'x2="0" y2="1"' : 'x2="1" y2="0"';
    const stops = colors.map((c, i) =>
      `<stop offset="${i / (colors.length - 1)}" stop-color="${c}"/>`);
    return `<linearGradient id="${id}" ${axis}>${stops.join("")}</linearGradient>`;
  }

  function defs(id) {
    return `<defs>
      ${gradient(id+"rail",true,["#c1d3ed","#516880","#182f47","#2e475d","#0d1926"])}
      ${gradient(id+"blue",true,["#53718d","#294560","#182f44","#112032"])}
      ${gradient(id+"body",true,["#edf6ff","#c2d4e5","#90a7bd","#7590aa"])}
      ${gradient(id+"rodColor",false,["#b94f22","#fa8039","#ffc28c","#ff9b4b","#db5320"])}
      ${gradient(id+"rim",true,["#edf6ff","#7891aa","#20384c","#9fade0"])}
      <radialGradient id="${id}cap" cx="34%" cy="22%" r="80%">
        <stop stop-color="#ffefd9"/><stop offset=".28" stop-color="#ffc180"/>
        <stop offset=".75" stop-color="#f87b34"/><stop offset="1" stop-color="#b9491b"/>
      </radialGradient>
      <pattern id="${id}grid" width="36" height="36" patternUnits="userSpaceOnUse">
        <path d="M0 36V0H36" fill="none" stroke="#75a4ce" opacity=".14"/>
      </pattern>
      <radialGradient id="${id}mask"><stop offset=".6" stop-color="white"/><stop offset="1" stop-color="black"/></radialGradient>
      <mask id="${id}fade"><rect width="100%" height="100%" fill="url(#${id}mask)"/></mask>
      <marker id="${id}a" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
        <path d="M0 0 10 5 0 10 2 5Z" fill="${cyan}"/>
      </marker>
    </defs>`;
  }

  function wheel(id, offset) {
    const spokes = Array.from({length:8}, (_,i) =>
      `<rect x="-2" y="-16" width="4" height="8" fill="#4c667b" transform="rotate(${i*45})"/>`).join("");
    return `<g transform="translate(${offset} 55)">
      <circle r="24" fill="#050e16" stroke="#46627b" stroke-width="2"/>
      <circle r="19" fill="url(#${id}rim)"/><circle r="16.5" fill="#132638"/>
      ${spokes}<circle r="9" fill="url(#${id}rim)"/><circle r="5" fill="#1e364a"/>
      <circle r="2.5" fill="#8ea8be"/></g>`;
  }

  function cart(id, angle) {
    return `<g id="${id}cart">
      <path d="M-104 10 -89 -2H91L104 10Z" fill="#e8f3ff"/>
      <rect x="-105" y="9" width="210" height="44" rx="9" fill="url(#${id}body)" stroke="#afc7dc"/>
      <path d="M-104 37H104V50Q104 60 94 60H-94Q-104 60-104 50Z" fill="url(#${id}blue)"/>
      <rect x="-37" y="37" width="74" height="13" rx="5" fill="#07121a"/>
      <path d="M-23 43.5H23" stroke="${cyan}" stroke-linecap="round" stroke-width="4"/>
      <g fill="#3d5870">${[-91,-84,-77,-70,68,75,82,89].map(x =>
        `<rect x="${x}" y="17" width="3" height="12" rx="1.5"/>`).join("")}</g>
      ${wheel(id,-64)}${wheel(id,64)}
      <path d="M-39 13 -25 -10Q0 -47 25 -10L39 13 35 27H-35Z" fill="url(#${id}blue)" stroke="#7393ae"/>
      <g id="${id}pole" transform="rotate(${angle})">
        <rect x="-9" y="-282" width="18" height="286" rx="7" fill="url(#${id}rodColor)"/>
        <path d="M-9 -241H9M-9 -249H9M-9 -257H9" stroke="#813412" stroke-width="2"/>
        <rect x="-11" y="-43" width="22" height="36" rx="3" fill="url(#${id}body)"/>
        <circle cy="-280" r="16" fill="url(#${id}cap)" stroke="#ffad72" stroke-width="1.4"/>
      </g>
      <circle r="24" fill="url(#${id}rim)" stroke="#223748" stroke-width="2"/>
      <circle r="20" fill="#142739"/><circle r="15" fill="url(#${id}body)"/>
      <circle r="10" fill="#1d3548"/><circle r="6" fill="${cyan}"/>
    </g>`;
  }

  function rail(id, y, length, step) {
    const ticks = Array.from({length:Math.floor(length/step)+1}, (_,i) => {
      const x = (i-Math.floor(length/step/2))*step;
      return `M${x} 24v${i%5 === 0 ? 12 : 5}`;
    }).join(" ");
    const end = length / 2;
    return `<g transform="translate(0 ${y})">
      <rect x="${-end}" y="0" width="${length}" height="19" rx="3" fill="url(#${id}rail)"/>
      <path d="M${-end} 2H${end}" stroke="#d4eeff"/>
      <path d="${ticks}" stroke="#6f93b2" stroke-width="1.3"/>
      ${[-end,end-12].map(x =>
        `<rect x="${x}" y="-14" width="12" height="34" rx="3" fill="url(#${id}blue)" stroke="#728faa"/>`
      ).join("")}
    </g>`;
  }

  function hero() {
    return `<svg viewBox="0 0 740 510" aria-hidden="true">
      ${defs("h")}
      <rect width="740" height="510" fill="url(#hgrid)" mask="url(#hfade)"/>
      <g transform="translate(370 325)">
        <g stroke="#335875" fill="none">
          <path d="M-251 -135A285 285 0 0 1 251 -135" stroke-dasharray="4 7"/>
          <path d="M-208 -121A240 240 0 0 1 208 -121" opacity=".55"/>
          <path d="M-280 0H280" stroke-dasharray="3 9"/>
        </g>
        <path d="M0 -310V-30" stroke="#7b9fb8" stroke-width="1.8" stroke-dasharray="7 7"/>
        <path d="M0 0V-161A161 161 0 0 1 65.5 -147Z" fill="#ff964d" opacity=".09"/>
        <path d="M0 -161A161 161 0 0 1 65.5 -147" fill="none" stroke="${amber}" stroke-width="2.8"/>
        ${rail("h",80,680,13.6)}
        ${cart("h",24)}
        <path d="M122 22H265" stroke="${cyan}" stroke-width="4" marker-end="url(#ha)"/>
        <path d="M-155 -127H-46L-1 -82M219 -199H149L90 -161M-226 -45H-157L-100 9" stroke="#7393ac" stroke-width="1.5" fill="none"/>
        <g fill="#90b4cd"><circle cx="0" cy="-82" r="4"/><circle cx="90" cy="-161" r="4"/><circle cx="-100" cy="9" r="4"/></g>
        <g font-size="20" fill="${pale}">
          <text x="-166" y="-121" text-anchor="end">直立目标</text>
          <text x="229" y="-192">摆杆</text>
          <text x="-237" y="-39" text-anchor="end">小车</text>
          <text x="171" y="5" fill="${cyan}">推力 <tspan font-family="Cambria,serif" font-style="italic" font-size="28">F</tspan></text>
          <text x="39" y="-181" font-size="35" fill="${amber}" font-family="Cambria,serif" font-style="italic">θ</text>
          <path d="M0 129V146M0 138H295" stroke="${cyan}" stroke-width="1.8" marker-end="url(#ha)"/>
          <text x="0" y="169" text-anchor="middle" fill="${muted}">0</text>
          <text x="305" y="146" font-family="Cambria,serif" font-style="italic" font-size="29" fill="${cyan}">x</text>
        </g>
      </g></svg>`;
  }

  function stage() {
    return `<svg viewBox="0 0 840 268" aria-hidden="true">
      ${defs("m")}<rect width="840" height="268" fill="url(#mgrid)" mask="url(#mfade)"/>
      <g transform="translate(420 157)">
        <path d="M0 -150V65" stroke="#58788d" stroke-dasharray="5 5"/>
        ${rail("m",40,800,14)}
        <g font-size="16" fill="${muted}" text-anchor="middle">
          <text x="-336" y="100">−2.4 m</text><text x="0" y="100">0</text><text x="336" y="100">+2.4 m</text>
        </g>
        <g id="rig"><g transform="scale(.5)">${cart("m",0)}</g>
          <path id="rawmotor" stroke="${amber}" stroke-width="2.5" stroke-dasharray="5 4" stroke-linecap="round" opacity=".82"/>
          <path id="motor" stroke="${cyan}" stroke-width="4" stroke-linecap="round" marker-end="url(#ma)"/>
        </g>
        <text id="kick" fill="${amber}" x="395" y="-125" font-size="18" text-anchor="end">外力 +2.4 N</text>
      </g></svg>`;
  }

  function drawFrame(f) {
    const el = id => document.getElementById(id);
    el("rig").setAttribute("transform", `translate(${140 * f.x} 0)`);
    el("mpole").setAttribute("transform", `rotate(${f.angleDeg})`);
    const rawEl = el("rawmotor");
    // 仅在纯 g13 修正生效时显示修正前原请求虚线，不把执行器限幅混成 g13 修正。
    const showRaw = Boolean(
      rawEl && Number.isFinite(f.guardDelta) && Math.abs(f.guardDelta) > 0.015 &&
      Number.isFinite(f.rawForce) && Math.abs(f.rawForce) > 1e-6,
    );
    const dir = Math.sign(f.force);
    const showMotor = Math.abs(f.force) >= 0.4 || (showRaw && Math.abs(f.force) > 1e-6);
    el("motor").setAttribute("d", showMotor && dir
      ? `M${dir * 58} 10h${dir * 14 + f.force * 6}`
      : "");
    if (rawEl) {
      const rdir = Math.sign(f.rawForce || 0);
      rawEl.setAttribute("d", showRaw && rdir
        ? `M${rdir * 58} 20h${rdir * 14 + f.rawForce * 6}`
        : "");
    }
    const kick = el("kick");
    kick.style.visibility = f.pulse ? "visible" : "hidden";
    if (f.pulse) kick.textContent = `外力 ${f.pulse > 0 ? "+" : ""}${f.pulse.toFixed(1)} N`;
  }
  // 控制器方框图采用短标签，信号路径按箭头方向读取。
  function drawing(body, height = 270) {
    return `<svg viewBox="0 0 640 ${height}" aria-hidden="true">
      <defs>
        ${[cyan,muted,amber,"#b7a0ff"].map((c,i) =>
          `<marker id="arr${height}-${i}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto">
          <path d="M0 0L10 5L0 10Z" fill="${c}"/></marker>`).join("")}
      </defs>
      <g text-anchor="middle" font-size="19" fill="${pale}">${body}</g></svg>`;
  }

  function wire(d, index = 0, height = 270) {
    const tint = [cyan, muted, amber, "#b7a0ff"][index];
    return `<path d="${d}" fill="none" stroke="${tint}" stroke-width="2.2" stroke-linejoin="round" marker-end="url(#arr${height}-${index})"/>`;
  }

  function label(x, y, name, color = muted, size = 18) {
    return `<text x="${x}" y="${y}" fill="${color}" font-size="${size}">${name}</text>`;
  }

  function box(x, y, width, name, color = cyan) {
    return `<rect x="${x}" y="${y - 32}" width="${width}" height="64" rx="9" fill="${color}" fill-opacity=".08" stroke="${color}" stroke-opacity=".8"/>
      ${label(x + width/2,y+7,name,color,20)}`;
  }

  function classic(method) {
    if (method === "lqg" || method === "guard") {
      // 明确标注为 LQG 扩展示意（固定 LQR 8 + 自适应滤波 a12 + 推力修正 g13），复用原色板与字号。
      const s = label(320,24,"扩展示意：固定 LQR 8 + 自适应滤波 a12 + 推力修正 g13",cyan,15)
        + label(38,68,"目标",muted,17)
        + wire("M12 84H73")
        + box(74,84,126,"固定 LQR 8",cyan)
        + wire("M200 84H253") + label(227,68,"原请求",cyan,15)
        + box(254,84,134,"推力修正 g13",cyan)
        + wire("M388 84H487",2) + label(438,68,"实加力",amber,16)
        + box(488,84,118,"车与摆杆",amber)
        + wire("M606 84H634",1) + '<circle cx="619" cy="84" r="4" fill="#a8c3d6"/>'
        + '<circle cx="438" cy="84" r="4" fill="#ffa969"/>'
        + wire("M619 84V204H441",1) + label(530,192,"带噪测量",muted,16)
        + box(262,204,178,"自适应 KF a12",cyan)
        + wire("M438 84V144H388V171",2) + label(494,149,"上拍实加力",amber,15)
        + wire("M312 172V117",0) + label(248,149,"先验与概率",cyan,15)
        + wire("M262 204H137V117",1) + label(198,225,"四维估计",muted,16);
      return drawing(s);
    }
    const pid = method === "pid";
    const name = {lqr:"最优状态反馈",poles:"指定极点的状态反馈",mpc:"滚动优化"}[method];
    let s = label(46,76,"目标位置") + box(474,101,124,"车与摆杆",amber)
      + wire("M385 101H473",2) + label(429,85,"推力",amber)
      + wire("M598 101H634",1) + '<circle cx="616" cy="101" r="4" fill="#a8c3d6"/>';
    if (pid) {
      s += wire("M12 101H89") + box(90,101,110,"位置环")
        + wire("M200 101H274") + label(237,52,"目标倾角",cyan)
        + box(275,101,110,"角度环")
        + wire("M616 101V175H330V134",1) + label(448,166,"杆角、角速度")
        + wire("M616 175V229H145V134",1) + label(322,219,"车位、车速")
        + '<circle cx="616" cy="175" r="4" fill="#a8c3d6"/>';
    } else {
      s += wire("M12 101H142") + box(143,101,242,name)
        + wire("M616 101V212H264V134",1) + label(439,200,"四个状态的估计值")
        + label(264,26, {lqr:"状态权重与用力代价",poles:"期望闭环极点",mpc:"预测模型与约束"}[method], cyan)
        + wire("M264 35V68");
    }
    return drawing(s);
  }

  function training(method) {
    const ppo = method === "ppo";
    const col = ppo ? cyan : "#b7a0ff";
    const policy = ppo ? 0 : 3;
    let s = box(22,84,142,"仿真环境",amber) + wire("M164 84H284",1,310)
      + label(224,68,"状态与目标") + box(285,84,148,"策略网络",col)
      + wire("M433 84H519",policy,310) + label(476,68,"动作",col)
      + box(520,84,100,"电机",amber)
      + wire("M570 52V15H93V51",2,310)
      + label(315,36,"实际推力  ±10 N",amber,16)
      + wire("M93 116V239H188",1,310)
      + label(145,174,"奖励与",muted) + label(145,199,"新状态",muted)
      + box(189,239,144,ppo ? "近期轨迹" : "经验回放",muted)
      + wire("M333 239H402",1,310) + box(403,239,200,ppo ? "价值估计与更新" : "双 Q 估计与更新",col)
      + wire("M503 207V165H359V117",policy,310)
      + label(431,155,"更新策略",col);
    return drawing(s,310);
  }
  window.LabArt = {hero,stage,drawFrame,classic,training};
})();
