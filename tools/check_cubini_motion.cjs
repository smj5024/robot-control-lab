// 从项目根目录显式指定运动脚本运行：node tools/check_cubini_motion.cjs docs/cubini-motion.js
// 不读取页面、图片、网络或旧轨迹。下列距离以 80 mm 机身边长为单位，角度为弧度。
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

if (process.argv.length !== 3) throw Error("请显式传入 Cubini 运动脚本的路径");
const file = path.resolve(process.argv[2]);
const context = vm.createContext({});
vm.runInContext(fs.readFileSync(file, "utf8"), context, { filename: file });
const { sample, surface, R, Z, D } = context.CubiniMotion;
const names = ["越野", "磁吸组装", "悬拍"];
const hz = 240; // 同时覆盖 120 Hz 物理采样点和两个采样点之间的回放插值。
const eps = 1e-8;
const pitch = 1.038; // 两机吸合后沿行进方向的中心距。
let maxError = 0;

function near(actual, goal, tolerance, where) {
  assert.ok(Math.abs(actual - goal) <= tolerance,
    where + " 实测 " + actual + "，应为 " + goal + " ± " + tolerance);
}

// 越野轮轴保持水平，胎面覆盖中心线两侧各 0.118。只缓存地形网格的顶点，
// 不依赖运动脚本挑选的接触截面。在固定 x 下，三角面沿 z 分段线性，
// 因此检查每行网格的两个裁剪边界与对角线，即可覆盖整个胎宽。
const halfWidth = .118;
const rows = new Map();
function groundAcross(x, z) {
  const i = Math.floor(x * 10);
  const u = 10 * x - i;
  const low = 10 * (z - halfWidth), high = 10 * (z + halfWidth);
  let top = -Infinity;
  for (let j = Math.floor(low); j <= high; j++) {
    if (!rows.has(j)) rows.set(j, new Map());
    const row = rows.get(j);
    if (!row.has(i)) {
      row.set(i, [
        surface(0, i / 10, j / 10), surface(0, (i + 1) / 10, j / 10),
        surface(0, i / 10, (j + 1) / 10), surface(0, (i + 1) / 10, (j + 1) / 10),
      ]);
    }
    const [a, b, c, d] = row.get(i);
    const first = Math.max(0, low - j), end = Math.min(1, high - j);
    const at = v => (u + v <= 1)
      ? a * (1 - u - v) + b * u + c * v
      : d * (u + v - 1) + b * (1 - v) + c * (1 - u);
    top = Math.max(top, at(first), at(end));
    if (first <= 1 - u && 1 - u <= end) top = Math.max(top, at(1 - u));
  }
  return top;
}

// 用独立的圆弧细分检查下半轮廓，并覆盖网格棱线与胎面两侧相交的位置。
function support(x, z) {
  let top = -Infinity;
  function probe(dx) {
    if (Math.abs(dx) > R) return;
    const y = groundAcross(x + dx, z) + Math.sqrt(R * R - dx * dx);
    top = Math.max(top, y);
  }
  for (let i = -72; i <= 72; i++) probe(R * Math.sin(i * Math.PI / 144));
  for (const edge of [z - halfWidth, z + halfWidth]) {
    const v = edge * 10 - Math.floor(edge * 10);
    for (let i = Math.floor((x - R) * 10); i <= (x + R) * 10; i++) {
      probe(i / 10 - x);
      probe((i + 1 - v) / 10 - x);
    }
  }
  return top;
}

// 手机拖动时间轴时也可能直接跳至末帧。比较相邻帧时标明具体部件、字段和时间。
function continuous(now, before, fields, limit, where) {
  for (const key of fields) {
    assert.ok(Number.isFinite(now[key]), where + "." + key + " 非有限值");
    if (before) near(now[key], before[key], limit / hz, where + "." + key + " 跳帧");
  }
}

function checkWheels(mode, core, last, frame, where) {
  assert.equal(core.wheels.length, 2, where + " 轮数");
  for (const [i, w] of core.wheels.entries()) {
    const label = where + (i ? " 右轮" : " 左轮");
    const prev = last?.wheels[i];
    continuous(w, prev, ["x", "y", "z", "air"], 9, label);
    continuous(w, prev, ["spin"], 18, label);
    assert.ok(w.air >= -eps, label + " 离地量为负");
    const side = i ? 1 : -1;
    if (mode !== 2) {
      near(w.z, core.z + side * (Z + (mode === 1 ? core.span * .56 : 0)), eps, label + " 轮距");
    }
    if (mode === 0) {
      const gap = w.y - support(w.x, w.z);
      // 留出 0.8 mm 的离散误差，同时拦截地面穿透、浮空及离地量不符。
      assert.ok(Math.abs(gap - w.air) * 80 < .8,
        label + " 全胎宽最小净空偏差 " + ((gap - w.air) * 80).toFixed(3) + " mm");
      near(w.touchZ, w.z, halfWidth + eps, label + " 接触点超出胎宽");
      maxError = Math.max(maxError, Math.abs(gap - w.air));
      if (frame % 2 === 0) {
        const dx = w.touch - w.x;
        near(w.y - surface(0, w.touch, w.touchZ) - w.air,
          Math.sqrt(R * R - dx * dx), eps, label + " 接触点");
      }
      if (frame < 2.9 * hz || frame > 4.2 * hz) near(w.air, 0, eps, label + " 应贴地");
    } else {
      const ground = surface(mode, w.x, w.z);
      near(w.y - ground - R, w.air, eps, label + " 离地量");
      if (mode === 1) {
        near(ground, 0, eps, label + " 台面");
        if (core.span === 0) near(w.air, 0, eps, label + " 应落在台面");
        if (prev) near(w.spin - prev.spin, -(w.x - prev.x) / R, eps, label + " 滚动");
      }
    }
  }
}

function checkAssembly(state, last, where) {
  continuous(state, last, ["wing", "camera", "rpm"], 2, where);
  continuous(state, last, ["cameraSlide", "wingSlide"], 4, where);
  for (const key of ["cameraSlide", "wingSlide"]) {
    assert.ok(state[key] >= 0 && state[key] <= 1, where + " " + key + " 行程越界");
  }
  assert.equal(state.cores.length, 3, where + " 核心数");
  for (const [i, core] of state.cores.entries()) {
    continuous(core, last?.cores[i], ["attach", "span", "screen"], 2, where + " 核心" + i);
    assert.ok(core.attach >= 0 && core.attach <= 1, where + " 吸合进度越界");
    if (i === 0) continue;
    const gap = state.cores[i - 1].x - core.x;
    assert.ok(gap >= pitch - eps, where + " 核心" + i + " 与前一节重叠");
    if (core.attach === 1) near(gap, pitch, eps, where + " 核心" + i + " 吸合中心距");
  }
}

// 真实外玻璃在屏幕座前 0.049，前缘倒角后八边形半宽 0.378、切角 0.08。
// 独立按机身 ZXY 旋转，把整块玻璃映射到地表。不能只选外壳四角做碰撞检查。
function checkScreen() {
  const u = .542 + .049;
  const points = [[-.056, .376]]; // 原版 7.00833 s 时石峰穿过屏幕的位置。
  for (let i = -12; i <= 12; i++) {
    const v = .378 * i / 12;
    const half = Math.min(.378, .676 - Math.abs(v));
    for (let j = -12; j <= 12; j++) points.push([v, half * j / 12]);
  }
  let worst = { mm: -Infinity };
  for (let k = Math.floor(5.55 * hz); k <= 8.2 * hz; k++) {
    const t = k / hz;
    const body = sample(0, t);
    const s = Math.sin(body.pitch), c = Math.cos(body.pitch);
    const a = Math.sin(body.roll), b = Math.cos(body.roll);
    for (const [v, z] of points) {
      const localY = v * b - z * a;
      const x = body.x + u * c - localY * s;
      const y = body.y + u * s + localY * c;
      const ground = surface(0, x, body.z + v * a + z * b);
      const mm = (ground - y) * 80;
      assert.ok(Number.isFinite(mm), "前屏到地面距离无效");
      if (mm > worst.mm) worst = { mm, t, v, z };
    }
  }
  const location = worst.t.toFixed(5) + "s，局部坐标 " + [u, worst.v, worst.z].join(", ");
  assert.ok(worst.mm <= .8, location + " 前玻璃穿透地面 " + worst.mm.toFixed(3) + " mm");
  console.log("跌倒至爬起，前玻璃最大穿透量 " + Math.max(0, worst.mm).toFixed(3) + " mm");
}

// 用相邻帧的相位差独立估计角速度，与区间首尾的平均推力比例核对。
function checkPhase(state, last, where) {
  assert.ok(Number.isFinite(state.phase), where + " 缺少旋翼相位");
  assert.ok(state.thrust >= 0 && state.thrust <= 1, where + " 推力比例越界");
  if (!last) return;
  const speed = (state.phase - last.phase) * hz;
  assert.ok(speed >= -eps, where + " 旋翼突然倒转");
  near(speed, 51 * (state.thrust + last.thrust) / 2, .03, where + " 旋翼角速度 rad/s");
}

assert.equal(D, 12);
checkScreen();
assert.ok(R > 0 && R < .5 && Z > .5 && Z < 1);
for (const args of [[-1, 0], [3, 0], ["0", 0], [0, NaN], [1, Infinity], [2, "3"]]) {
  assert.throws(() => sample(...args), undefined, "非法场景或时间 " + args);
}

for (const mode of [0, 1, 2]) {
  assert.deepEqual(sample(mode, -1), sample(mode, 0), names[mode] + " 起点");
  assert.deepEqual(sample(mode, D + 1), sample(mode, D), names[mode] + " 末帧");
  const seek = [11.999, 3.123, 6.77, 0, 8.845, D, 4.008];
  const saved = seek.map(t => JSON.stringify(sample(mode, t)));
  let last;
  for (let k = 0; k <= D * hz; k++) {
    const t = k / hz;
    const where = names[mode] + " 第" + k + "帧 " + t.toFixed(5) + "s";
    const state = sample(mode, t);
    if (mode === 0) continuous(state, last, ["fall", "compression", "speed"], 18, where);
    if (mode === 1) checkAssembly(state, last, where);
    if (mode === 2) {
      continuous(state, last, ["up", "fold", "thrust", "wind"], 5, where);
      checkPhase(state, last, where);
    }
    for (const [i, core] of (state.cores || [state]).entries()) {
      const prev = mode === 1 ? last?.cores[i] : last;
      const label = where + " 核心" + i;
      continuous(core, prev, ["x", "y", "z"], 7, label);
      continuous(core, prev, ["pitch", "roll"], 4, label);
      checkWheels(mode, core, prev, k, label);
    }
    last = state;
  }
  for (let i = seek.length - 1; i >= 0; i--) {
    assert.equal(JSON.stringify(sample(mode, seek[i])), saved[i], names[mode] + " 回跳 " + seek[i]);
  }
}

// 关键阶段要真的发生，静止或把离地量全部清零不能通过。
assert.ok(sample(0, 3.4).wheels.every(w => w.air > .4), "3.4s 双轮未越过树根腾空");
assert.ok(sample(0, 4.1).wheels.every(w => w.air === 0), "4.1s 双轮未落地");
assert.ok(Math.abs(sample(0, 5.6).pitch) < .2, "5.6s 碰撞前姿态异常");
assert.ok(sample(0, 6.8).pitch < -1.3, "6.8s 未跌倒");
assert.ok(Math.abs(sample(0, 8.5).pitch) < .2 && sample(0, 9).speed > 0, "爬起后未正立前进");
assert.ok(sample(1, 0).cores.every(c => c.attach === 0), "装配开始时已经吸合");
assert.ok(sample(1, 7.2).cores.every(c => c.attach === 1), "7.2s 三核未吸合");
for (const key of ["cameraSlide", "wingSlide"]) {
  near(sample(1, 0)[key], 1, eps, key + " 起点应在远处");
  near(sample(1, D)[key], 0, eps, key + " 末帧应归位");
}
assert.equal(sample(1, 11).wing, 0, "11s 飞翼未就位");
for (const t of [0, .9, 11.5, D]) {
  const flight = sample(2, t);
  assert.equal(flight.fold, 0, t + "s 起落时轮腿未放下");
  for (const w of flight.wheels) near(w.air, 0, eps, t + "s 轮胎未接地");
}
near(sample(2, 0).thrust, 0, eps, "初始静止");
near(sample(2, 3).thrust, 1, eps, "升空后达到转速");
near(sample(2, D).thrust, 0, eps, "着陆停转");
near((sample(2, D).phase - sample(2, D - 1 / hz).phase) * hz, 0, .03, "末帧旋翼停转");
assert.ok(sample(2, 0).x < 0 && sample(2, D).x > 0, "飞行未跨越两岸");
for (const t of [3, 6.5, 9]) {
  assert.ok(sample(2, t).wheels.every(w => w.air > 2), t + "s 悬拍离地不足");
}
console.log("三场景 " + (D * hz + 1) * 3 + " 帧通过，全胎宽最小净空最大误差 " +
  (maxError * 80).toFixed(3) + " mm");
