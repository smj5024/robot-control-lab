// 在项目根目录运行 node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js
// 必须显式指定要测试的文件，参考轨迹由当前 Python 源码现场生成。
"use strict";

const assert = require("node:assert/strict");
const { execFileSync } = require("node:child_process");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const root = path.resolve(__dirname, "..");
if (![3, 4].includes(process.argv.length)) throw Error("请传入仿真脚本和可选的绘图脚本路径");
const engine = path.resolve(process.argv[2]);
const context = vm.createContext({});
vm.runInContext(fs.readFileSync(engine, "utf8"), context, { filename: engine });
const sim = context.LabSim;
const local = path.join(root, ".venv", process.platform === "win32"
  ? "Scripts/python.exe" : "bin/python");
const python = process.env.PYTHON || (fs.existsSync(local) ? local : "python");

// 只用无噪声教学初态，不读历史轨迹或正式组。临时电机量程只覆盖执行器。
const reference = `
import json
import math
import sys
from harness.servo_cases import Start
from harness.servo_tune import load
from robot_control_lab.cases import Scenario
from robot_control_lab.core import Channel
from robot_control_lab.observer import CartObserver
from robot_control_lab.regulators import regulator
from robot_control_lab.simulation import Actuator, Simulator
from robot_control_lab.study import episode

selected = load()["selected"]
defaults = {name: item["params"] for name, item in selected.items()}
results = []
for config in json.load(sys.stdin):
    method = config["method"]
    params = defaults[method] | config.get("params", {})
    angle = math.radians(config["angleDeg"])
    pulse = config.get("pulseN", 0.0) / 4
    case = Scenario(
        "cartpole", 1, "disturbance" if pulse else "nominal", pulse=pulse
    )
    plant = Start(state=(0, 0, angle, 0))
    sim = Simulator(case, plant=plant, estimator=CartObserver())
    if "forceLimit" in config:
        bound = config["forceLimit"]
        sim.actuator = Actuator((Channel("force", "N", -bound, bound),))
    result = episode(sim, regulator(method, params), method)
    results.append(result)
print(json.dumps({"defaults": defaults, "results": results}, allow_nan=False))
`;

const cases = [];
for (const method of ["pid", "lqr"]) {
  for (const angleDeg of [5, 15, 30, 45, -10, 0]) cases.push({ method, angleDeg });
  cases.push(
    { method, angleDeg: -8, pulseN: 2.4 },
    { method, angleDeg: 5, pulseN: -1.8, forceLimit: 6 },
    { method, angleDeg: 25, forceLimit: 4 },
  );
}
cases.push(
  { method: "pid", angleDeg: 12, pulseN: 3.0, params: {
    position_kp: 0.14, position_ki: 0.004, position_kd: 0.16,
    angle_kp: 48, angle_kd: 12, tilt_limit_rad: 0.16,
  } },
  { method: "pid", angleDeg: 15, params: { position_ki: 0, angle_kp: 42 } },
  { method: "lqr", angleDeg: 10, pulseN: 2.4, params: {
    q_position: 0.8, q_velocity: 0.02, q_angle: 2.2, q_omega: 0.01, r_force: 0.008,
  } },
  { method: "lqr", angleDeg: -10, params: { q_angle: 6, r_force: 0.0025 } },
);
// 逐一对照调参面板五个权重的上下界组合，覆盖最慢收敛的配置。
const limits = Object.entries({
  q_position: [.01, 25], q_velocity: [.00001, 10], q_angle: [.01, 100],
  q_omega: [.000001, 10], r_force: [.0001, 1],
});
for (let mask = 0; mask < 2 ** limits.length; mask++) {
  const params = Object.fromEntries(limits.map(([key, ends], j) => [key, ends[(mask >> j) & 1]]));
  cases.push({method: "lqr", angleDeg: 12, params});
}
const truth = JSON.parse(execFileSync(python, ["-B", "-c", reference], {
  cwd: root, input: JSON.stringify(cases), encoding: "utf8", maxBuffer: 8 * 1024 ** 2,
  env: { ...process.env, OPENBLAS_NUM_THREADS: "1" },
}));
assert.deepEqual(JSON.parse(JSON.stringify(sim.defaults)), truth.defaults);
assert.ok(Object.isFrozen(sim.defaults) && Object.isFrozen(sim.defaults.pid));
assert.ok(Object.isFrozen(sim.defaults.lqr));

let checked = 0;
let maximum = 0;

/** 比较两个实数，在误差超限时指出工况与采样点。 */
function close(value, target, label) {
  const error = Math.abs(value - target);
  assert.ok(error < 1e-8, label + ": " + value + " ≠ " + target);
  maximum = Math.max(maximum, error);
}

for (const [index, config] of cases.entries()) {
  const result = sim.run(config);
  const { frames } = result;
  const expected = truth.results[index];
  const place = config.method + " #" + index;
  assert.equal(result.status, expected.status, place);
  assert.equal(frames.length, expected.trace.length + 1, place);
  assert.equal(result.duration, expected.trace.length / 15, place);
  assert.equal(frames[0].t, 0);
  close(frames[0].angleDeg, config.angleDeg, place);
  close(result.effort, expected.metrics.effort, place);
  close(result.rmseDeg, expected.metrics.rmse * 180 / Math.PI, place);
  if (expected.metrics.settling_s == null) assert.equal(result.settling, null);
  else close(result.settling, expected.metrics.settling_s, place);
  let peak = 0;
  for (const [k, step] of expected.trace.entries()) {
    const label = place + " t=" + step.time_s;
    const next = frames[k + 1];
    close(frames[k].force, step.applied[0], label);
    close(frames[k].pulse, step.pulse * 4, label);
    close(next.t, step.time_s, label);
    peak = Math.max(peak, Math.abs(step.applied[0]));
    assert.equal(next.stable, step.stable, label);
    assert.equal(sim.sample(result, step.time_s), next, label);
    const middle = sim.sample(result, (k + 0.5) / 15);
    assert.equal(middle.force, frames[k].force, label);
    close(middle.t, (k + 0.5) / 15, label);
    for (const [j, key] of ["x", "v", "theta", "omega"].entries()) {
      close(next[key], step.state_after[j], label + " " + key);
      assert.ok(Number.isFinite(middle[key]), label);
    }
    checked++;
  }
  close(result.peakForce, peak, place);
  assert.equal(sim.sample(result, -1), frames[0]);
  assert.equal(sim.sample(result, 6), frames.at(-1));
  assert.equal(sim.sample(result, 8), frames.at(-1));
}

// 自选外扰时刻不会影响之前的轨迹，且扰动与电机限幅分别处理。
const plain = sim.run({ angleDeg: 0 });
const pushed = sim.run({ angleDeg: 0, pulseAt: 1, pulseN: 3 });
assert.deepEqual(pushed.frames.slice(0, 15), plain.frames.slice(0, 15));
assert.equal(pushed.frames[15].force, 0);
assert.ok(pushed.frames[16].v > 0);
assert.equal(pushed.frames.filter(f => f.pulse !== 0).length, 4);
assert.throws(() => sim.run({ method: "lqr", params: { r_force: 0 } }));
assert.throws(() => sim.run({ method: "pid", params: { angle_kp: NaN } }));
assert.deepEqual(JSON.parse(JSON.stringify(sim.defaults)), truth.defaults);
console.log("已对照 Python", cases.length, "个工况，", checked, "拍，最大误差", maximum);

// 核对固定 LQR 8、q22、a12、g13 的锁定参数、可复现噪声、因果性与逐拍数值对齐。
const noisyReference = `
import json
import math
import sys
from harness.estimation_cases import fixed_lqr
from harness.jitter_probe import jitter
from harness.servo_cases import Start
from robot_control_lab.cases import Scenario
from robot_control_lab.core import Channel
from robot_control_lab.innovation import InnovationConfig, InnovationKalman
from robot_control_lab.kalman_noise import CartNoise, TunedKalman
from robot_control_lab.observer import CartObserver
from robot_control_lab.simulation import Actuator, Sensor, Simulator
from robot_control_lab.speed_guard import FeedbackEstimate, GuardConfig, SpeedGuard
from robot_control_lab.study import episode

class TableSensor(Sensor):
    def __init__(self, channels, case, table):
        super().__init__(channels, case)
        self._table = table
        self._index = 0
    def read(self, state):
        delta = self._table[self._index]
        self._index += 1
        return tuple(x + d for x, d in zip(state, delta, strict=True))

class TableSimulator(Simulator):
    def __init__(self, case, plant, estimator, table, force_limit):
        super().__init__(case, plant=plant, estimator=estimator)
        self._table = table
        self.actuator = Actuator((Channel("force", "N", -force_limit, force_limit),))
    def _sample(self, applied=None):
        if self.index == 0:
            self.sensor = TableSensor(self.plant.states, self.case, self._table)
        return super()._sample(applied)

policy = fixed_lqr()
q22_raw = json.loads(open("configs/kalman-qr-selected.json", encoding="utf8").read())["parameters"]["q22"]
a12_raw = json.loads(open("configs/innovation-selected.json", encoding="utf8").read())["parameters"]
g13_raw = json.loads(open("configs/jitter-selected.json", encoding="utf8").read())["parameters"]["g13"]
q22 = CartNoise(**q22_raw)
a12 = InnovationConfig(**a12_raw)
g13 = GuardConfig(**g13_raw)

results = []
for cfg in json.load(sys.stdin):
    variant = cfg["variant"]
    pulse = cfg.get("pulseN", 0.0) / 4.0
    case = Scenario(
        "cartpole", 1, "disturbance" if pulse else "noise",
        noise=cfg["noise"], pulse=pulse,
    )
    plant = Start(state=(0.0, 0.0, math.radians(cfg["angleDeg"]), 0.0))
    if variant == "q22":
        est, ctrl = TunedKalman(q22), policy
    elif variant == "a12":
        est, ctrl = InnovationKalman(a12), policy
    elif variant == "current":
        est, ctrl = CartObserver(), policy
    else:
        est = FeedbackEstimate(a12)
        ctrl = SpeedGuard(policy, est, g13)
    probs = []
    orig_update = est.update
    def tracked_update(m, a=None, _orig=orig_update, _est=est, _probs=probs):
        out = _orig(m, a)
        _probs.append(float(getattr(_est, "probability", 0.0)))
        return out
    est.update = tracked_update
    s = TableSimulator(case, plant, est, cfg["noiseTable"], cfg["forceLimit"])
    ep = episode(s, ctrl, variant)
    ep["jitter"] = jitter(ep)
    ep["probs"] = probs
    ep["final_measurement"] = list(s.measurement)
    ep["final_observation"] = list(est._state)
    results.append(ep)

print(json.dumps({
    "locked": {
        "lqr8": list(policy.gain),
        "q22": q22_raw,
        "a12": a12_raw,
        "g13": g13_raw,
    },
    "results": results,
}, allow_nan=False))
`;

// 锁定参数不可被外部修改，噪声序列完全可复现。
assert.ok(Object.isFrozen(sim.frozen));
for (const key of ["lqr8", "q22", "a12", "g13", "ranges", "noiseLevels", "demoSeeds", "demo"]) {
  assert.ok(Object.isFrozen(sim.frozen[key]), "未锁定：" + key);
}
assert.ok(Object.isFrozen(sim.frozen.lqr8.gain));
const zeroNoise = sim.noiseSequence({ seed: 20261225, noise: 0 });
assert.equal(zeroNoise.length, 91);
assert.ok(zeroNoise.every(row => row.every(v => v === 0)));
const seqA = sim.noiseSequence({ seed: 20261225, noise: 0.0015 });
const seqB = sim.noiseSequence({ seed: 20261225, noise: 0.0015 });
const seqC = sim.noiseSequence({ seed: 20261257, noise: 0.0015 });
assert.deepEqual(seqA, seqB);
assert.notDeepEqual(seqA, seqC);

const noisyCases = [];
for (const variant of ["g13", "a12", "q22", "current"]) {
  for (const [angleDeg, noise, forceLimit, pulseN, seed] of [
    [10, 0, 10, 0, 20261225],
    [10, 0.001, 10, 0, 20261225],
    [10, 0.0015, 10, 0, 20261225],
    [12, 0.0015, 10, 2.4, 20261225],
    [-12, 0.002, 4, -2.5, 20261257],
    [45, 0.0015, 1, 0, 20261225],
  ]) {
    const noiseTable = sim.noiseSequence({ seed, noise });
    noisyCases.push({ variant, angleDeg, noise, forceLimit, pulseN, seed, noiseTable });
  }
}

const noisyTruth = JSON.parse(execFileSync(python, ["-B", "-c", noisyReference], {
  cwd: root, input: JSON.stringify(noisyCases), encoding: "utf8", maxBuffer: 32 * 1024 ** 2,
  env: { ...process.env, OPENBLAS_NUM_THREADS: "1" },
}));
for (let j = 0; j < 4; j++) close(sim.frozen.lqr8.gain[j], noisyTruth.locked.lqr8[j], "LQR8 K" + j);
assert.deepEqual(JSON.parse(JSON.stringify(sim.frozen.q22)), noisyTruth.locked.q22);
assert.deepEqual(JSON.parse(JSON.stringify(sim.frozen.a12)), noisyTruth.locked.a12);
assert.deepEqual(JSON.parse(JSON.stringify(sim.frozen.g13)), noisyTruth.locked.g13);

let noisySteps = 0;
let noisyMax = 0;
function closeNoisy(value, target, label) {
  const err = Math.abs(value - target);
  assert.ok(err < 1e-8, label + ": " + value + " ≠ " + target);
  noisyMax = Math.max(noisyMax, err);
}

for (const [idx, cfg] of noisyCases.entries()) {
  const actual = sim.runNoisy(cfg);
  const expected = noisyTruth.results[idx];
  const tag = cfg.variant + " #" + idx;
  assert.equal(actual.status, expected.status, tag);
  assert.equal(actual.frames.length, expected.trace.length + 1, tag);
  closeNoisy(actual.duN, expected.jitter.du_N, tag + " du_N");
  closeNoisy(actual.speedRmsCm, expected.jitter.speed_m_s * 100, tag + " speed_m_s");
  if (expected.metrics.recovery_s == null) assert.equal(actual.recoveryS, null, tag);
  else closeNoisy(actual.recoveryS, expected.metrics.recovery_s, tag + " recovery_s");
  for (const [k, step] of expected.trace.entries()) {
    const f = actual.frames[k];
    const nxt = actual.frames[k + 1];
    const label = tag + " k=" + k;
    closeNoisy(f.force, step.applied[0], label + " applied");
    closeNoisy(f.requestedForce, step.requested[0], label + " requested");
    closeNoisy(f.guardDelta, f.requestedForce - f.rawForce, label + " guardDelta");
    closeNoisy(f.shockProb, expected.probs[k], label + " shockProb");
    for (let j = 0; j < 4; j++) {
      closeNoisy(f.measurement[j], step.measurement[j], label + " meas" + j);
      closeNoisy(f.estimate[j], step.observation[j], label + " est" + j);
      closeNoisy(nxt[["x", "v", "theta", "omega"][j]], step.state_after[j], label + " s" + j);
    }
    const mid = sim.sample(actual, (k + 0.5) / 15);
    assert.equal(mid.force, f.force, label + " mid force");
    assert.equal(mid.rawForce, f.rawForce, label + " mid rawForce");
    assert.equal(mid.guardDelta, f.guardDelta, label + " mid guardDelta");
    noisySteps++;
  }
  // 末帧测量和估计须更新到退出拍（含提前越界），且沿用最后持有的 modified 标志。
  const finalFrame = actual.frames.at(-1);
  const prevFrame = actual.frames.at(-2);
  assert.equal(finalFrame.modified, prevFrame.modified, tag + " final modified");
  for (let j = 0; j < 4; j++) {
    closeNoisy(finalFrame.measurement[j], expected.final_measurement[j], tag + " final meas" + j);
    closeNoisy(finalFrame.estimate[j], expected.final_observation[j], tag + " final est" + j);
  }
  if (expected.status === "failure") {
    assert.equal(actual.tailOutside, null, tag + " failure tailOutside");
    assert.equal(actual.tailOverspeed, null, tag + " failure tailOverspeed");
    assert.equal(actual.tailPeakSpeedCm, null, tag + " failure tailPeakSpeedCm");
  } else {
    assert.ok(Array.isArray(actual.tailOutside) && actual.tailOutside.length === 4, tag);
    assert.equal(typeof actual.tailOverspeed, "boolean", tag);
    assert.ok(Number.isFinite(actual.tailPeakSpeedCm), tag);
  }
}

// 1) 首拍电机限幅但 g13 未启用时，guardDelta 与 maxGuardDelta 不得混入限幅。
const satA12 = sim.runNoisy({ variant: "a12", angleDeg: 12, forceLimit: 10, noise: 0.0015, seed: 20261225 });
assert.ok(Math.abs(satA12.frames[0].rawForce) > 10 && Math.abs(satA12.frames[0].force) === 10);
assert.equal(satA12.frames[0].guardDelta, 0);
assert.equal(satA12.maxGuardDelta, 0);
const satG13 = sim.runNoisy({ variant: "g13", angleDeg: 12, forceLimit: 10, noise: 0.0015, seed: 20261225 });
assert.equal(satG13.frames[0].guardDelta, 0);
assert.ok(satG13.maxGuardDelta <= 0.32 + 1e-12);

// 2) 提前越界（45°/1 N）无末窗指标，且末帧测量等于末状态加同拍噪声。
const failRun = sim.runNoisy({ variant: "g13", angleDeg: 45, forceLimit: 1, noise: 0.0015, seed: 20261225 });
assert.equal(failRun.status, "failure");
assert.equal(failRun.tailOutside, null);
assert.equal(failRun.tailOverspeed, null);
assert.equal(failRun.tailPeakSpeedCm, null);
const lastFail = failRun.frames.at(-1);
const failStep = failRun.frames.length - 1;
for (let j = 0; j < 4; j++) {
  const trueVal = [lastFail.x, lastFail.v, lastFail.theta, lastFail.omega][j];
  closeNoisy(lastFail.measurement[j], trueVal + failRun.noiseTable[failStep][j], "fail meas" + j);
}

// 3) 拒绝缺通道、非有限值或长度不足的注入 noiseTable，防止静默 NaN。
const goodTable = sim.noiseSequence({ seed: 20261225, noise: 0.0015 });
const shortRow = goodTable.map((r, i) => i === 5 ? r.slice(0, 3) : r);
const nanRow = goodTable.map((r, i) => i === 3 ? [0, NaN, 0, 0] : r);
const infRow = goodTable.map((r, i) => i === 2 ? [0, 0, Infinity, 0] : r);
const strRow = goodTable.map((r, i) => i === 1 ? ["0", 0, 0, 0] : r);
for (const badTable of [shortRow, nanRow, infRow, strRow, goodTable.slice(0, 50), "bad"]) {
  assert.throws(() => sim.runNoisy({ variant: "g13", noiseTable: badTable }), { name: "RangeError" });
  assert.throws(() => sim.compareNoisy({ noiseTable: badTable }), { name: "RangeError" });
}

// 验证因果性：第 2 秒未知外力在施加前不得影响估计或状态；同噪对比共享完全相同的测量噪声。
const noPulse = sim.runNoisy({ ...sim.frozen.demo, pulseN: 0 });
const withPulse = sim.runNoisy({ ...sim.frozen.demo, pulseN: 2.4, pulseAt: 2 });
for (let k = 0; k <= 30; k++) {
  assert.deepEqual(withPulse.frames[k].estimate, noPulse.frames[k].estimate);
  assert.equal(withPulse.frames[k].force, noPulse.frames[k].force);
}
assert.ok(withPulse.frames[31].shockProb > 0.5, "脉冲后 a12 应提高受扰概率");

const bundle = sim.compareNoisy(sim.frozen.demo);
assert.deepEqual(bundle.g13.noiseTable, bundle.a12.noiseTable);
assert.deepEqual(bundle.g13.noiseTable, bundle.q22.noiseTable);
assert.equal(bundle.g13.status, "success", "默认教学示例 g13 应达标");
assert.equal(bundle.a12.tailOverspeed, true, "默认教学示例原 a12 应展示车速超限");
assert.equal(bundle.g13.tailOverspeed, false, "默认教学示例 g13 应将车速控在 ±5 cm/s 内");
assert.ok(bundle.g13.duN < bundle.a12.duN && bundle.g13.guardSteps > 0);
assert.throws(() => sim.runNoisy({ variant: "unknown" }));
assert.throws(() => sim.noiseSequence({ seed: 1, noise: -0.01 }));
console.log("已对照 Python 带噪 LQR 8 / q22 / a12 / g13", noisyCases.length, "个工况，", noisySteps, "拍，最大误差", noisyMax);

// 读数对得上时，SVG 标识冲突仍可能让错误的元素旋转。检查真实图形与每帧姿态。
if (process.argv[3]) {
  const elements = new Map();
  const view = vm.createContext({
    window: {}, document: { getElementById: id => elements.get(id) },
  });
  const file = path.resolve(process.argv[3]);
  vm.runInContext(fs.readFileSync(file, "utf8"), view, { filename: file });
  const art = view.window.LabArt;
  for (const match of (art.hero() + art.stage()).matchAll(/<([\w-]+)\b[^>]*?\bid="([^"]+)"/g)) {
    const [, tag, id] = match;
    assert.ok(!elements.has(id), "SVG 标识重复：" + id);
    elements.set(id, { tag, style: {}, setAttribute(k, v) { this[k] = v; } });
  }
  const guardSvg = art.classic("guard");
  const lqgSvg = art.classic("lqg");
  assert.equal(lqgSvg, guardSvg, "lqg 与 guard 入口应共用扩展闭环示意图");
  assert.ok(
    lqgSvg.includes("扩展示意") && lqgSvg.includes("固定 LQR 8") &&
    lqgSvg.includes("自适应 KF a12") && lqgSvg.includes("推力修正 g13"),
  );
  const pole = elements.get("mpole");
  assert.equal(pole.tag, "g");
  const rigid = elements.get("rig");
  const rawMotor = elements.get("rawmotor");
  assert.ok(rawMotor && rawMotor.tag === "path");
  for (const config of cases) {
    for (const frame of sim.run(config).frames) {
      art.drawFrame(frame);
      assert.equal(pole.transform, "rotate(" + frame.angleDeg + ")");
      assert.equal(rigid.transform, "translate(" + 140 * frame.x + " 0)");
      assert.equal(rawMotor.d, "");
    }
  }
  const motorEl = elements.get("motor");
  assert.ok(motorEl && motorEl.tag === "path");
  let sawRawOverlay = false;
  let sawSmallGuarded = false;
  for (const frame of bundle.g13.frames) {
    art.drawFrame(frame);
    if (rawMotor.d) {
      sawRawOverlay = true;
      if (Math.abs(frame.force) > 1e-6) {
        assert.ok(motorEl.d.length > 0, "显示原请求虚线时非零实加力实线也须可见");
        if (Math.abs(frame.force) < 0.4) sawSmallGuarded = true;
      }
    }
  }
  assert.ok(sawRawOverlay && sawSmallGuarded, "带噪 g13 修正拍应同时绘制非零实加力与原请求虚线");
  // 纯电机限幅（guardDelta = 0）不应触发 g13 原请求虚线。
  art.drawFrame(satA12.frames[0]);
  assert.equal(rawMotor.d, "", "纯限幅拍不应绘制 g13 修正虚线");
  console.log("动画的车位、摆杆角度与推力修正指示逐拍一致");
}
