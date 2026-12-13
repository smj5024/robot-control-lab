"use strict";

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
  // 页面末尾两个入口可能共享同一滚动位置，优先保留访客点击的目标。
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

const photos = [...document.querySelectorAll(".panorama img")];
const scenes = [...document.querySelectorAll(".frames button")];
const heading = document.querySelector("h1");
const caption = document.querySelector(".caption");
const stories = [
  [heading.textContent, caption.textContent],
  [
    "摔倒自己爬起，遇障轻盈飞起",
    "跟拍磕碰摔倒时，轻巧的魔方机身借弹簧轮足反撑地面即可像 Beni 一样瞬间爬起恢复平衡；遇到台阶或沟壑，顶面磁吸扣上一体式超轻双翼配件即可直接腾空飞越。",
  ],
  [
    "多面体互吸，像魔方一样组合",
    "无需任何变形结构：每颗魔方多面体的六个面都能吸附轮足、飞行翼、摄像头或显示屏，也能面贴面直接吸附其他魔方核心，拼成四轮足或六轮足小列车协同越障。",
  ],
];
let scene = 0;

function showScene(index) {
  scene = (index + scenes.length) % scenes.length;
  scenes.forEach((button, i) => {
    button.setAttribute("aria-pressed", String(i === scene));
    photos[i].classList.toggle("shown", i === scene);
    photos[i].setAttribute("aria-hidden", String(i !== scene));
  });
  [heading.textContent, caption.textContent] = stories[scene];
}

scenes.forEach((button, index) => button.addEventListener("click", () => showScene(index)));
for (const button of document.querySelectorAll(".arrows button")) {
  button.addEventListener("click", () => showScene(scene + Number(button.dataset.step)));
}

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
    // 本地文件或没有剪贴板权限时，选中文本供手动复制。
    if (text !== command.textContent) return;
    const range = document.createRange();
    range.selectNodeContents(command);
    const selection = window.getSelection();
    selection.removeAllRanges();
    selection.addRange(range);
    copy.textContent = "请手动复制";
  }
});

/* 野外山径跟拍 → 绊石摔倒 → 轮腿反撑自己爬起 → 顶面磁吸双翼飞起 连续动作演示器 */
const canvas = document.querySelector("#field-canvas");
if (canvas) {
  const ctx = canvas.getContext("2d");
  const toggleBtn = document.querySelector("#video-toggle");
  const rateBtn = document.querySelector("#video-rate");
  const scrub = document.querySelector("#video-scrub");
  const pills = [...document.querySelectorAll(".stage-pills button")];
  const hudPhase = document.querySelector("#hud-phase");
  const hudPitch = document.querySelector("#hud-pitch");
  const hudTorque = document.querySelector("#hud-torque");
  const hudLift = document.querySelector("#hud-lift");

  const DURATION = 9.0;
  const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  let playing = !reducedMotion;
  let rate = 1.0;
  let simTime = 0.0;
  let lastStamp = performance.now();

  if (!playing) toggleBtn.textContent = "播放";

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const lerp = (a, b, u) => a + (b - a) * clamp(u, 0, 1);
  const smooth = u => {
    const x = clamp(u, 0, 1);
    return x * x * (3 - 2 * x);
  };

  // 野外山径地形高度函数（左侧碎石山坡，x=445 处有绊脚岩石，x=790..970 为溪谷断崖，右侧对岸高台）
  function trailY(x) {
    if (x < 785) {
      const slope = 432 - 0.045 * x + Math.sin(x * 0.025) * 4;
      const rock = 22 * Math.exp(-((x - 445) ** 2) / 340);
      return slope - rock;
    }
    if (x <= 975) {
      return 548; // 溪谷沟底
    }
    return 378 - 0.02 * (x - 975) + Math.sin(x * 0.03) * 3;
  }

  function computeState(t) {
    let x, y, pitch, legExt, armAngle, rotorSpin, liftN, torqueNm, phaseIdx, expr;
    // 0..2.35s: 野外轮足敏捷跟拍
    if (t < 2.35) {
      const u = t / 2.35;
      x = lerp(120, 438, u);
      const gY = trailY(x);
      const bounce = Math.sin(t * 13) * 2.5;
      legExt = 34 + bounce;
      y = gY - 22 - legExt;
      pitch = 0.11 + Math.sin(t * 9) * 0.03;
      armAngle = 0.35;
      rotorSpin = 0.15;
      liftN = 0.0;
      torqueNm = 0.65 + Math.abs(Math.sin(t * 10)) * 0.25;
      phaseIdx = 0;
      expr = "track";
    } else if (t < 4.15) {
      // 2.35..4.15s: 撞上凸石 → 向前抛起侧翻摔倒卸力
      const u = (t - 2.35) / 1.8;
      if (u < 0.42) {
        const k = u / 0.42;
        x = lerp(438, 512, k);
        const arc = Math.sin(k * Math.PI) * 42;
        y = lerp(trailY(438) - 54, trailY(512) - 24, k) - arc;
        pitch = lerp(0.14, 1.62, smooth(k));
        legExt = lerp(34, 20, k);
        armAngle = lerp(0.35, -0.55, k);
        torqueNm = 0.2;
      } else {
        const k = (u - 0.42) / 0.58;
        x = lerp(512, 534, smooth(k));
        const settle = Math.exp(-k * 5) * Math.abs(Math.sin(k * 9)) * 10;
        y = trailY(x) - 23 - settle;
        pitch = 1.56 - Math.exp(-k * 4) * Math.sin(k * 10) * 0.14;
        legExt = 22;
        armAngle = lerp(-0.55, 0.95, smooth(k)); // 轮腿前探准备撑地
        torqueNm = 0.15;
      }
      rotorSpin = 0.05;
      liftN = 0.0;
      phaseIdx = 1;
      expr = "dizzy";
    } else if (t < 6.3) {
      // 4.15..6.3s: Beni 式轮腿反撑地面自己爬起恢复自平衡！
      const u = (t - 4.15) / 2.15;
      if (u < 0.52) {
        const k = smooth(u / 0.52);
        x = lerp(534, 560, k);
        const pop = Math.sin(k * Math.PI) * 26;
        legExt = lerp(22, 42, Math.sin(k * Math.PI * 0.85));
        y = lerp(trailY(534) - 23, trailY(560) - 22 - 34, k) - pop;
        pitch = lerp(1.56, -0.18, k);
        armAngle = lerp(0.95, 0.25, k);
        torqueNm = lerp(1.2, 2.8, Math.sin(k * Math.PI));
        expr = "effort";
      } else {
        const k = (u - 0.52) / 0.48;
        x = lerp(560, 735, smooth(k));
        legExt = 34 + Math.sin(k * 10) * 2;
        y = trailY(x) - 22 - legExt;
        pitch = lerp(-0.18, 0.09, smooth(k));
        armAngle = 0.32;
        torqueNm = lerp(1.4, 0.7, k);
        expr = "track";
      }
      rotorSpin = u > 0.75 ? lerp(0.1, 0.7, (u - 0.75) / 0.25) : 0.08;
      liftN = 0.0;
      phaseIdx = 2;
    } else {
      // 6.3..9.0s: 顶面磁吸超轻双翼拉满升力，飞越野外溪谷断崖
      const u = (t - 6.3) / 2.7;
      x = lerp(735, 1105, smooth(u));
      const startY = trailY(735) - 56;
      const endY = trailY(1105) - 54;
      const flightArc = Math.sin(clamp(u / 0.88, 0, 1) * Math.PI) * 112;
      if (u < 0.88) {
        const k = u / 0.88;
        y = lerp(startY, endY, smooth(k)) - flightArc;
        legExt = lerp(34, 19, Math.sin(k * Math.PI)); // 空中自然收短小轮腿
        pitch = 0.16 * Math.cos(k * Math.PI);
        liftN = lerp(6.8, 9.4, Math.sin(k * Math.PI));
        rotorSpin = 1.0;
      } else {
        const k = (u - 0.88) / 0.12;
        legExt = lerp(26, 33, k);
        y = trailY(x) - 22 - legExt;
        pitch = lerp(-0.06, 0.04, k);
        liftN = lerp(4.2, 0.5, k);
        rotorSpin = lerp(0.9, 0.3, k);
      }
      armAngle = 0.22;
      torqueNm = u < 0.88 ? 0.1 : 0.75;
      phaseIdx = 3;
      expr = "fly";
    }
    return { x, y, pitch, legExt, armAngle, rotorSpin, liftN, torqueNm, phaseIdx, expr };
  }

  function drawScene(t) {
    const W = canvas.width;
    const H = canvas.height;
    const st = computeState(t);

    // 1. 野外暮色山林天空渐变
    const sky = ctx.createLinearGradient(0, 0, 0, H);
    sky.addColorStop(0, "#0b1929");
    sky.addColorStop(0.52, "#193247");
    sky.addColorStop(0.82, "#2f4752");
    sky.addColorStop(1, "#101b24");
    ctx.fillStyle = sky;
    ctx.fillRect(0, 0, W, H);

    // 远方暖霞微光
    const sun = ctx.createRadialGradient(1020, 170, 10, 1020, 170, 360);
    sun.addColorStop(0, "#ffb47838");
    sun.addColorStop(1, "#ffb47800");
    ctx.fillStyle = sun;
    ctx.fillRect(0, 0, W, H);

    // 2. 远山与松林剪影（野外场景）
    ctx.fillStyle = "#112232";
    ctx.beginPath();
    ctx.moveTo(0, 360);
    for (let px = 0; px <= W; px += 40) {
      const py = 250 - Math.sin(px * 0.0055) * 58 - Math.cos(px * 0.013) * 26;
      ctx.lineTo(px, py);
    }
    ctx.lineTo(W, H);
    ctx.lineTo(0, H);
    ctx.closePath();
    ctx.fill();

    // 溪谷瀑布雾气（断崖下方 x=790..975）
    const mist = ctx.createLinearGradient(880, 360, 880, H);
    mist.addColorStop(0, "#8ad4ee12");
    mist.addColorStop(1, "#64d2ff36");
    ctx.fillStyle = mist;
    ctx.fillRect(785, 360, 190, 220);

    // 3. 被跟拍的远足目标信标（沿野外路径与栈桥前进）
    const hikerX = clamp(lerp(310, 1210, t / DURATION), 260, 1230);
    const hikerGround = hikerX > 780 && hikerX < 980 ? 384 : trailY(hikerX);
    // 木栈桥横跨溪谷供行人通过（机器人从旁侧断崖飞越）
    ctx.strokeStyle = "#5b4a3e88";
    ctx.lineWidth = 4;
    ctx.setLineDash([10, 6]);
    ctx.beginPath();
    ctx.moveTo(775, trailY(775) - 2);
    ctx.lineTo(985, trailY(985) - 2);
    ctx.stroke();
    ctx.setLineDash([]);

    // 行人剪影 + 跟拍锁定框
    ctx.save();
    ctx.translate(hikerX, hikerGround);
    ctx.fillStyle = "#cbd8e466";
    ctx.beginPath();
    ctx.arc(0, -64, 8, 0, Math.PI * 2);
    ctx.fill();
    ctx.lineWidth = 5;
    ctx.strokeStyle = "#cbd8e466";
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(0, -54);
    ctx.lineTo(-2, -28);
    const stride = Math.sin(t * 8) * 11;
    ctx.moveTo(-2, -28);
    ctx.lineTo(-stride, -2);
    ctx.moveTo(-2, -28);
    ctx.lineTo(stride, -2);
    ctx.stroke();
    // 绿色/青色跟拍取景锁定框
    ctx.strokeStyle = st.expr === "dizzy" ? "#ff9e5d66" : "#64d2ff88";
    ctx.lineWidth = 1.5;
    ctx.strokeRect(-22, -78, 44, 78);
    ctx.restore();

    // 4. 绘制左岸野外碎石山径与绊脚凸石、右岸高台岩石
    ctx.fillStyle = "#18242e";
    ctx.strokeStyle = "#50677a";
    ctx.lineWidth = 2.5;
    // 左岸地形
    ctx.beginPath();
    ctx.moveTo(0, H);
    for (let px = 0; px <= 785; px += 6) {
      ctx.lineTo(px, trailY(px));
    }
    ctx.lineTo(802, H);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // 高亮绊脚凸石 (x=445)
    ctx.fillStyle = "#2b3d4d";
    ctx.strokeStyle = "#ff9e5daa";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(422, trailY(422) + 3);
    ctx.lineTo(444, trailY(445) - 3);
    ctx.lineTo(466, trailY(466) + 3);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // 右岸对岸高台
    ctx.fillStyle = "#18242e";
    ctx.strokeStyle = "#50677a";
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(960, H);
    ctx.lineTo(975, trailY(975));
    for (let px = 975; px <= W; px += 8) {
      ctx.lineTo(px, trailY(px));
    }
    ctx.lineTo(W, H);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // 5. 广角跟拍视锥光束（正常跟拍与飞行态开启）
    if (st.expr !== "dizzy") {
      const cone = ctx.createLinearGradient(st.x, st.y, hikerX, hikerGround - 45);
      cone.addColorStop(0, "#64d2ff30");
      cone.addColorStop(1, "#64d2ff03");
      ctx.fillStyle = cone;
      ctx.beginPath();
      ctx.moveTo(st.x + 14, st.y - 4);
      ctx.lineTo(hikerX - 16, hikerGround - 80);
      ctx.lineTo(hikerX - 16, hikerGround - 8);
      ctx.closePath();
      ctx.fill();
    }

    // 6. 飞行下洗气流与自爬起反撑力矩弧特效
    if (st.liftN > 0.8) {
      ctx.strokeStyle = "#64d2ff66";
      ctx.lineWidth = 1.8;
      for (let i = -1; i <= 1; i += 2) {
        ctx.beginPath();
        ctx.moveTo(st.x + i * 24, st.y - 16);
        ctx.lineTo(st.x + i * 32 - 8, st.y + 42 + Math.sin(t * 28 + i) * 6);
        ctx.stroke();
      }
    }
    if (st.phaseIdx === 2 && t < 5.25) {
      ctx.strokeStyle = "#ff9e5dcc";
      ctx.lineWidth = 2.5;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      ctx.arc(st.x, st.y + 12, 38, Math.PI * 0.9, Math.PI * 1.75);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 7. 绘制小巧轻盈的“魔方多面体”双轮足小精灵（Beni 比例：小魔方机身 + 弹簧连杆大轮径 + 顶面磁吸超轻双翼）
    ctx.save();
    ctx.translate(st.x, st.y);
    ctx.rotate(st.pitch);

    // 7a. 顶面磁吸的一体式超轻飞行翼配件（无变形铰链，直接磁吸在顶面环上）
    ctx.fillStyle = "#ff9e5d";
    ctx.fillRect(-7, -23, 14, 4); // 顶面磁吸快拆底座
    ctx.fillStyle = "#243b52";
    ctx.strokeStyle = "#7fd4e6";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.roundRect(-36, -28, 72, 6, 3);
    ctx.fill();
    ctx.stroke();
    // 左右微型涵道旋翼与旋转桨影
    for (const side of [-23, 23]) {
      ctx.fillStyle = "#101e2c";
      ctx.fillRect(side - 10, -32, 20, 5);
      const bladeW = 11 * (0.35 + 0.65 * Math.abs(Math.cos(t * (6 + st.rotorSpin * 46) + side)));
      ctx.strokeStyle = st.liftN > 0.5 ? "#64d2ffdd" : "#9fb4c777";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(side - bladeW, -34);
      ctx.lineTo(side + bladeW, -34);
      ctx.stroke();
    }

    // 7b. 切角多面体魔方主机 (小巧珍珠白/钛银切角立方体 36x36 px)
    ctx.fillStyle = "#e6eef6";
    ctx.strokeStyle = "#7aa7c7";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-13, -19);
    ctx.lineTo(13, -19);
    ctx.lineTo(19, -13);
    ctx.lineTo(19, 13);
    ctx.lineTo(13, 19);
    ctx.lineTo(-13, 19);
    ctx.lineTo(-19, 13);
    ctx.lineTo(-19, -13);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // 前后空闲磁吸接口环暗示
    ctx.fillStyle = "#ff9e5d";
    ctx.fillRect(-21, -4, 2.5, 8);

    // 7c. 正面磁吸圆角黑晶面板（广角微镜头 + 灵动 OLED 表情眼神）
    ctx.fillStyle = "#0a1420";
    ctx.beginPath();
    ctx.roundRect(-12, -13, 26, 19, 5);
    ctx.fill();
    // 光学镜头
    ctx.strokeStyle = "#64d2ff";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(-4, -3.5, 3.5, 0, Math.PI * 2);
    ctx.stroke();
    // 表情屏眼神随状态变化
    ctx.fillStyle = st.expr === "dizzy" ? "#ff9e5d" : "#64d2ff";
    ctx.strokeStyle = ctx.fillStyle;
    ctx.lineWidth = 2;
    if (st.expr === "dizzy") {
      // 摔倒时的 > < 眩晕微表情
      ctx.beginPath();
      ctx.moveTo(3, -6.5); ctx.lineTo(6.5, -3.5); ctx.lineTo(3, -0.5);
      ctx.moveTo(11.5, -6.5); ctx.lineTo(8, -3.5); ctx.lineTo(11.5, -0.5);
      ctx.stroke();
    } else if (st.expr === "effort") {
      // 奋力撑地爬起眼神
      ctx.fillRect(3, -5, 4, 3);
      ctx.fillRect(8.5, -5, 4, 3);
    } else {
      // 灵动专注竖椭圆眼神
      ctx.beginPath();
      ctx.roundRect(3, -7.5, 3.6, 8, 1.8);
      ctx.roundRect(8.5, -7.5, 3.6, 8, 1.8);
      ctx.fill();
    }

    // 7d. 侧面磁吸弹簧连杆双轮足（Beni 同款高机动大轮径比例）
    const kneeX = -10 * Math.cos(st.armAngle) - 6;
    const kneeY = 8 + st.legExt * 0.48;
    const wheelX = Math.sin(st.armAngle) * 14;
    const wheelY = 6 + st.legExt;

    // 髋部磁吸圆座
    ctx.fillStyle = "#263a4e";
    ctx.beginPath();
    ctx.arc(0, 6, 6.5, 0, Math.PI * 2);
    ctx.fill();

    // 大腿与小腿轻质银灰连杆
    ctx.strokeStyle = "#cad8e6";
    ctx.lineWidth = 4.2;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(0, 6);
    ctx.lineTo(kneeX, kneeY);
    ctx.lineTo(wheelX, wheelY);
    ctx.stroke();

    // 弹簧减振器（橙色螺旋虚线）
    ctx.strokeStyle = "#ff9e5d";
    ctx.lineWidth = 2.4;
    ctx.setLineDash([3, 2.5]);
    ctx.beginPath();
    ctx.moveTo(5, 8);
    ctx.lineTo(kneeX + 4, kneeY + 2);
    ctx.stroke();
    ctx.setLineDash([]);

    // 轻巧防滑橡胶轮（带轮辐旋转动画）
    ctx.save();
    ctx.translate(wheelX, wheelY);
    ctx.rotate((st.x * 0.06));
    ctx.fillStyle = "#0e1720";
    ctx.strokeStyle = "#dfe8f2";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(0, 0, 17, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.strokeStyle = "#64d2ff";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(0, 0, 7, 0, Math.PI * 2);
    ctx.moveTo(-7, 0); ctx.lineTo(7, 0);
    ctx.moveTo(0, -7); ctx.lineTo(0, 7);
    ctx.stroke();
    ctx.restore();

    ctx.restore();

    // 8. 更新 HUD 遥测与阶段药丸高亮
    const phaseLabels = [
      "01 · 野外碎石路轮足跟拍",
      "02 · 绊石摔倒（无变形机构零损伤）",
      "03 · 弹簧轮腿反撑地面自己爬起",
      "04 · 顶面磁吸双翼接力飞越断崖",
    ];
    hudPhase.textContent = phaseLabels[st.phaseIdx];
    const deg = Math.round((st.pitch * 180) / Math.PI);
    hudPitch.textContent = (deg >= 0 ? "+" : "") + deg + "°";
    hudTorque.textContent = st.torqueNm.toFixed(1) + " N·m";
    hudLift.textContent = st.liftN.toFixed(1) + " N";
    pills.forEach((btn, idx) => btn.setAttribute("aria-pressed", String(idx === st.phaseIdx)));
  }

  function frame(now) {
    const dt = Math.min(0.05, Math.max(0, (now - lastStamp) / 1000));
    lastStamp = now;
    if (playing) {
      simTime = (simTime + dt * rate) % DURATION;
      scrub.value = simTime.toFixed(2);
    }
    drawScene(simTime);
    requestAnimationFrame(frame);
  }

  toggleBtn.addEventListener("click", () => {
    playing = !playing;
    toggleBtn.textContent = playing ? "暂停" : "播放";
  });

  rateBtn.addEventListener("click", () => {
    rate = rate === 1.0 ? 0.5 : 1.0;
    rateBtn.textContent = rate.toFixed(1) + "×";
  });

  scrub.addEventListener("input", () => {
    simTime = Number(scrub.value);
    drawScene(simTime);
  });

  pills.forEach(btn => {
    btn.addEventListener("click", () => {
      simTime = Number(btn.dataset.jump);
      scrub.value = simTime.toFixed(2);
      drawScene(simTime);
    });
  });

  drawScene(0);
  requestAnimationFrame(frame);
}
