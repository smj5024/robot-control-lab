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
          <path id="motor" stroke="${cyan}" stroke-width="4" stroke-linecap="round" marker-end="url(#ma)"/>
        </g>
        <text id="kick" fill="${amber}" x="395" y="-125" font-size="18" text-anchor="end">外力 +2.4 N</text>
      </g></svg>`;
  }

  function drawFrame(f) {
    const el = id => document.getElementById(id);
    el("rig").setAttribute("transform", `translate(${140 * f.x} 0)`);
    el("mpole").setAttribute("transform", `rotate(${f.angleDeg})`);
    const dir = Math.sign(f.force);
    el("motor").setAttribute("d", Math.abs(f.force) >= 0.4
      ? `M${dir * 58} 10h${dir * 14 + f.force * 6}`
      : "");
    const kick = el("kick");
    kick.style.visibility = f.pulse ? "visible" : "hidden";
    if (f.pulse) kick.textContent = `外力 ${f.pulse > 0 ? "+" : ""}${f.pulse.toFixed(1)} N`;
  }
  // 两种版式共用符号。紫色表示两处噪声，橙色表示电机施力，灰色表示测量反馈。
  const violet = "#b7a0ff";
  const colors = {drive:cyan, sense:muted, force:amber, noise:violet};

  function drawing(size, viewBox, body) {
    const markers = Object.entries(colors).map(([key, color]) =>
      `<marker id="loop-${size}-${key}" viewBox="0 0 10 10" refX="9" refY="5"
        markerWidth="5" markerHeight="5" orient="auto">
        <path d="M0 0L10 5L0 10Z" fill="${color}"/></marker>`);
    const wire = (d, key = "drive") =>
      `<path d="${d}" fill="none" stroke="${colors[key]}" stroke-width="2"
        stroke-linejoin="round" marker-end="url(#loop-${size}-${key})"/>`;
    return `<svg class="loop-${size}" viewBox="0 0 ${viewBox}" aria-hidden="true">
      <defs>${markers.join("")}</defs>
      <g text-anchor="middle">${body(wire)}</g></svg>`;
  }

  function label(x, y, text, color = muted, size = 18) {
    return `<text x="${x}" y="${y}" fill="${color}" font-size="${size}">${text}</text>`;
  }

  function box(x, y, width, text, color = cyan) {
    return `<rect x="${x}" y="${y - 23}" width="${width}" height="46" rx="8"
      fill="${color}" fill-opacity=".08" stroke="${color}" stroke-opacity=".8"/>`
      + label(x + width / 2, y + 7, text, color, 20);
  }

  function estimator(x, y) {
    return '<g stroke-dasharray="5 3">' + box(x, y, 96, "可选 KF", "#70e5be") + "</g>";
  }

  function sum(x, y, color = violet, symbol = "+") {
    return `<circle cx="${x}" cy="${y}" r="15" stroke="${color}" fill="#101f30"/>`
      + label(x, y + 7, symbol, color, 22);
  }

  function dot(x, y, color = muted) {
    return `<circle cx="${x}" cy="${y}" r="4" fill="${color}"/>`;
  }

  function wideLoop(method, wire) {
    // 请求叠加电机噪声后才限幅、限差。传感器噪声只进入反馈端。
    const plant = sum(333, 119) + label(333, 54, "电机噪声", violet)
      + wire("M333 65V103", "noise") + wire("M348 119H367", "force")
      + box(368, 119, 96, "限幅限差", amber) + wire("M464 119H496", "force")
      + label(480, 84, "推力", amber) + box(497, 119, 104, "车与摆杆", amber)
      + wire("M601 119H637", "sense") + dot(619, 119)
      + wire("M619 119V234H556", "sense") + label(558, 190, "真实状态")
      + box(466, 234, 89, "传感器", muted) + wire("M466 234H430", "sense")
      + sum(414, 234) + label(414, 188, "测量噪声", violet)
      + wire("M414 196V218", "noise") + wire("M399 234H378", "sense")
      + estimator(281, 234) + dot(480, 119, amber)
      + (method==="mpc" ? dot(329, 160, amber) : "")
      + wire((method==="mpc" ? "M329 160" : "M480 119V160H329")+"V210", "force")
      + (method==="mpc" ? "" : label(282, 190, "上拍力", amber));
    if (method === "pid") {
      return plant + label(43, 88, "目标位置") + wire("M4 119H65")
        + box(66, 119, 86, "位置环") + wire("M152 119H202")
        + label(177, 73, "目标倾角", cyan) + box(203, 119, 86, "角度环")
        + wire("M289 119H317") + wire("M281 234H109V143", "sense")
        + label(177, 222, "车位、车速") + dot(246, 234)
        + wire("M246 234V143", "sense") + label(178, 185, "杆角、角速度");
    }
    if (method === "lqr") {
      // e = 目标 − 测量，在线推力为 K e，等价于零目标下的 −K x。
      return plant + label(23, 89, "目标") + wire("M4 119H55")
        + sum(71, 119, cyan, "Σ") + label(42, 112, "+", cyan)
        + label(53, 150, "−") + wire("M86 119H135")
        + label(111, 96, "偏差", cyan) + box(136, 119, 115, "反馈 K")
        + label(48, 42, "A, B · Q, R", cyan) + wire("M99 36H135")
        + box(136, 36, 115, "离线求 K") + wire("M194 59V95")
        + wire("M251 119H317") + label(281, 99, "指令", cyan)
        + wire("M281 234H71V135", "sense") + label(175, 222, "四状态反馈");
    }
    return plant + label(22, 92, "目标") + wire("M3 119H51")
      + box(52, 119, 105, "在线优化") + label(104, 28, "线性模型 · 代价 · 约束", cyan)
      + wire("M104 40V95") + wire("M157 119H212")
      + label(183, 86, "N 拍推力", cyan) + box(213, 119, 82, "取首拍")
      + wire("M295 119H317") + wire("M480 119V160H133V143", "force")
      + label(193, 190, "上拍实加力", amber)
      + wire("M281 234H84V143", "sense") + label(183, 222, "四状态反馈");
  }

  function phoneLoop(method, wire) {
    // 窄屏将控制器和小车竖排，右侧自下而上读取反馈，避免缩小字号。
    const plant = sum(70, 211) + label(123, 198, "电机噪声", violet)
      + wire("M157 211H86", "noise") + wire("M70 226V245", "force")
      + box(10, 269, 120, "限幅限差", amber) + wire("M70 292V325", "force")
      + label(35, 315, "推力", amber) + box(10, 349, 120, "车与摆杆", amber)
      + wire("M70 372V409", "sense") + dot(70, 392)
      + wire("M70 392H295V373", "sense") + label(184, 380, "真实状态")
      + box(242, 349, 106, "传感器", muted) + wire("M295 326V281", "sense")
      + sum(295, 265) + label(236, 252, "测量噪声", violet)
      + wire("M193 265H279", "noise") + wire("M295 250V232", "sense")
      + estimator(247, 208) + dot(70, 308, amber)
      + (method==="mpc" ? dot(172, 208, amber) : "")
      + wire((method==="mpc" ? "M172 208" : "M70 308H172V208")+"H246", "force")
      + (method==="mpc" ? "" : label(209, 198, "上拍力", amber));
    if (method === "pid") {
      return plant + label(43, 19, "目标位置") + wire("M70 25V40")
        + box(10, 64, 120, "位置环") + wire("M70 87V120")
        + label(120, 110, "目标倾角", cyan) + box(10, 144, 120, "角度环")
        + wire("M70 167V195") + wire("M295 185V64H131", "sense")
        + label(213, 52, "车位、车速") + dot(295, 144)
        + wire("M295 144H131", "sense") + label(214, 132, "杆角、角速度");
    }
    if (method === "lqr") {
      return plant + label(23, 27, "目标") + wire("M4 51H54")
        + sum(70, 51, cyan, "Σ") + label(43, 45, "+", cyan)
        + label(97, 44, "−") + wire("M70 66V120")
        + label(98, 101, "偏差", cyan) + box(10, 144, 120, "反馈 K")
        + label(214, 88, "A、B、Q、R", cyan) + wire("M214 96V120")
        + box(162, 144, 104, "离线求 K") + wire("M162 144H131")
        + wire("M70 167V195") + wire("M295 185V51H86", "sense")
        + label(224, 35, "车位、车速、杆角、角速度");
    }
    return plant + label(26, 26, "目标") + wire("M33 33V48")
      + box(10, 72, 120, "在线优化") + label(183, 18, "线性模型 · 代价 · 约束", cyan)
      + wire("M104 27V48") + wire("M70 95V120")
      + label(120, 114, "N 拍推力", cyan) + box(10, 144, 120, "取首拍")
      + wire("M70 167V195")
      + wire("M70 308H172V84H131", "force") + label(230, 158, "上拍实加力", amber)
      + wire("M295 185V60H131", "sense") + label(230, 51, "四状态反馈");
  }

  function classic(method) {
    return drawing("wide", "640 268", wire => wideLoop(method, wire))
      + drawing("phone", "360 414", wire => phoneLoop(method, wire));
  }

  window.LabArt = {hero,stage,drawFrame,classic};
})();
