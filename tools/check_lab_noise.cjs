// node tools/check_lab_noise.cjs docs/lab-sim.js
// 可追加 --check docs/noise-results.js 校验网页数据。默认将 JSON 输出到标准输出。
// 只做离线教学对照。固定默认参数，不调参，不读写历史数据或正式实验集。
"use strict";

const assert = require("node:assert/strict");
const path = require("node:path");
const { readFileSync } = require("node:fs");

const [engine, flag, report] = process.argv.slice(2);
if (!(process.argv.length === 3 || (process.argv.length === 5 && flag === "--check"))) {
  throw Error("用法：node tools/check_lab_noise.cjs 仿真脚本 [--check 结果脚本]");
}
const sim = require(path.resolve(engine));
const methods = ["pid", "lqr", "mpc"];
const cases = Array.from({ length: 64 }, (_, i) => ({
  angleDeg: (Math.floor(i / 8) % 2 ? -1 : 1) * (4 + 2 * (i % 8)),
  seed: 82461000 + i,
}));
const settings = [
  { id: "quiet", name: "关闭噪声", noiseScale: 0, motorSigma: 0 },
  { id: "sensor", name: "仅传感器", noiseScale: 1, motorSigma: 0 },
  { id: "motor", name: "仅电机", noiseScale: 0, motorSigma: 0.15 },
  { id: "both", name: "两者叠加", noiseScale: 1, motorSigma: 0.15 },
];

/** 同一初态与随机种子供三种控制器使用。异常时中止，不漏报困难样本。 */
function simulate(options) {
  return Object.fromEntries(methods.map(method => [method, sim.run({ ...options, method })]));
}

/** 先算每个回合的指标，再在共同样本上求均值。空组不冒充零误差。 */
function mean(values, metric) {
  if (!values.length) return null;
  const total = values.reduce((sum, item) => sum + metric(item), 0);
  assert.ok(Number.isFinite(total), "统计量出现非有限数值");
  return total / values.length;
}

/** 取第 61–90 拍结束时的真实状态，时间范围 (4, 6] 秒。 */
function tail(run) {
  const { frames } = run;
  assert.equal(frames.length, 91);
  const last = frames.slice(61);
  const rms = read => Math.sqrt(mean(last, (f) => read(f) ** 2));
  // 第 i 帧记录第 i+1 拍的实加力。末帧只保留上一拍推力，不参与力差统计。
  const differences = frames.slice(60, 90).map((f, i) => f.force - frames[59 + i].force);
  return {
    tailDelta: Math.sqrt(mean(differences, v => v ** 2)),
    tailVelocity: rms(f => f.v * 100),
    tailPosition: rms(f => f.x * 100),
    tailAngle: rms(f => f.angleDeg),
  };
}

/** 计入全部成功、超时和越界。全程与末段指标分别使用各自的共同分母。 */
function summarize(id, name, rows) {
  const success = rows.filter(row => methods.every(m => row[m].status === "success"));
  const complete = r => r.duration === 6 && r.status !== "failure";
  const full = rows.filter(row => methods.every(m => complete(row[m])));
  const group = { id, name, n: rows.length, common: success.length, commonFull: full.length };
  for (const method of methods) {
    const count = status => rows.filter(row => row[method].status === status).length;
    const avg = metric => mean(success, row => metric(row[method]));
    const ends = full.map(row => tail(row[method]));
    const stats = {
      n: rows.length,
      success: count("success"),
      failed: count("failure"),
      timeout: count("timeout"),
      full: rows.filter(row => complete(row[method])).length,
      position_cm: avg(run => run.positionRmse * 100),
      angle_deg: avg(run => run.rmseDeg),
      settle_s: avg(run => run.settling),
      energy: avg(run => run.effort),
      delta_n: avg(run => run.deltaRms),
      peak_n: avg(run => run.peakForce),
    };
    assert.equal(stats.success + stats.timeout, stats.full);
    assert.equal(stats.full + stats.failed, rows.length);
    for (const key of ["tailDelta", "tailVelocity", "tailPosition", "tailAngle"]) {
      stats[key] = mean(ends, item => item[key]);
    }
    // 按回合计超限，同一项多次越线只计一次，多个状态可以同时超限。
    stats.exceeded = {};
    for (const key of ["x","v","theta","omega"]) {
      stats.exceeded[key] = rows.filter(row => row[method].missed.includes(key)).length;
    }
    group[method] = stats;
  }
  return group;
}

/** 在不同轨迹上减去当拍真值，只比较四路测量误差。 */
function errors(frame) {
  const state = [frame.x, frame.v, frame.theta, frame.omega];
  assert.equal(frame.measurement.length, state.length);
  return state.map((v, j) => frame.measurement[j] - v);
}

/** 检查 32 位种子上下界、非有限值和负标准差。 */
function checkInputs() {
  for (const seed of [0, 0xffffffff]) {
    const config = { seed, noiseScale: 1, motorSigma: 0.15 };
    const run = sim.run(config);
    assert.deepEqual(run, sim.run(config));
    assert.ok(run.frames.every(f => Number.isFinite(f.force)));
  }
  for (const seed of [-1, 0x100000000, 1.5, NaN, "42"]) {
    assert.throws(() => sim.run({ seed }), RangeError);
  }
  for (const value of [-0.1, Infinity, NaN, "1"]) {
    assert.throws(() => sim.run({ noiseScale: value }), RangeError);
    assert.throws(() => sim.run({ motorSigma: value }), RangeError);
  }
}

/** 检查种子、噪声通道和首拍因果关系，以及真实执行器边界。 */
function checkNoise() {
  const options = { ...cases[0], noiseScale: 1, motorSigma: 0.15 };
  const both = simulate(options);
  const next = simulate({ ...options, seed: options.seed + 1 });
  const sensor = simulate({ ...options, motorSigma: 0 });
  const motor = simulate({ ...options, noiseScale: 0 });
  const quiet = simulate({ ...options, noiseScale: 0, motorSigma: 0 });
  assert.deepEqual(both, simulate(options));
  assert.deepEqual(quiet, simulate(cases[0]));
  const truth = both.pid.frames;
  for (const method of methods) {
    const frames = both[method].frames;
    assert.notDeepEqual(errors(frames[0]), errors(next[method].frames[0]));
    assert.notEqual(frames[0].motorNoise, next[method].frames[0].motorNoise);
    // 电机误差在本拍请求之后产生。控制器只能读到本拍测量和上拍实加力。
    assert.equal(frames[0].request, sensor[method].frames[0].request);
    assert.equal(motor[method].frames[0].request, quiet[method].frames[0].request);
    assert.notEqual(frames[0].request, quiet[method].frames[0].request);
    assert.notEqual(frames[1].v, sensor[method].frames[1].v);
    for (let i = 0; i < 90; i++) {
      const m = motor[method].frames[i];
      const s = sensor[method].frames[i];
      assert.ok(errors(m).every(x => x === 0));
      assert.ok(s.motorNoise === 0);
      assert.equal(frames[i].motorNoise, m.motorNoise);
      assert.equal(frames[i].motorNoise, truth[i].motorNoise);
      const reference = errors(truth[i]);
      for (const f of [frames[i], s]) {
        assert.ok(errors(f).every((e, j) => Math.abs(e - reference[j]) < 1e-12));
      }
    }
    // 特设限差与限幅，让噪声即使出现在饱和区域也无法越过硬件边界。
    const limited = sim.run({ ...options, method, forceLimit: 3, slewLimit: 1 });
    let previous = 0;
    for (const f of limited.frames.slice(0, -1)) {
      const min = Math.max(-3, previous - 1);
      const max = Math.min(3, previous + 1);
      const expected = Math.max(min, Math.min(max, f.request + f.motorNoise));
      assert.ok(Math.abs(f.force - expected) < 1e-12);
      previous = f.force;
    }
  }
}

/** 提前终止后不能补帧。超时样本保留末段代价，越界样本保留失败计数。 */
function checkDenominators() {
  const fail = simulate({ angleDeg: 45, forceLimit: 1, noiseScale: 1, motorSigma: 0.15 });
  for (const run of Object.values(fail)) {
    assert.equal(run.status, "failure");
    assert.ok(run.duration < 6);
    assert.deepEqual(sim.sample(run, 6), run.frames.at(-1));
  }
  const ok = simulate(cases[0]);
  const timeout = { ...ok, lqr: { ...ok.lqr, status: "timeout", settling: null } };
  const result = summarize("test", "分母测试", [fail, timeout]);
  assert.equal(result.n, 2);
  assert.equal(result.common, 0);
  assert.equal(result.commonFull, 1);
  assert.equal(result.lqr.failed, 1);
  assert.equal(result.lqr.timeout, 1);
  assert.equal(result.pid.success, 1);
  assert.equal(result.mpc.energy, null);
  assert.ok(result.lqr.tailDelta > 0);
  assert.equal(summarize("none", "全部越界", [fail]).pid.tailDelta, null);
}

/** 检查四路测量和一路电机误差的量纲与相关性。只使用固定教学样本。 */
function checkSamples(rows) {
  const sigma = [0.002, 0.01, 0.15 * Math.PI / 180, Math.PI / 180, 0.15];
  // 三种方法共享误差，用其中一种提取一次，避免重复计数。
  const samples = rows.flatMap(({ pid }) => pid.frames.slice(0, -1)
    .map(f => [...errors(f), f.motorNoise].map((v, i) => v / sigma[i])));
  for (let i = 0; i < sigma.length; i++) {
    assert.ok(Math.abs(mean(samples, x => x[i])) < 0.08, "样本均值偏离零");
    assert.ok(Math.abs(mean(samples, x => x[i] ** 2) - 1) < 0.08, "噪声尺度异常");
    for (let j = 0; j < i; j++) {
      assert.ok(Math.abs(mean(samples, x => x[i] * x[j])) < 0.08, "噪声通道相关性偏高");
    }
  }
}

/** 仅解析网页声明的 JSON，不运行被测脚本，也不读取其他文件。 */
function readReport(file) {
  const source = readFileSync(file, "utf8").trim().replace(/^\/\/[^\n]*\n/, "");
  const match = /^\s*window\.NoiseResults\s*=\s*(\{[\s\S]*\})\s*;?\s*$/.exec(source);
  assert.ok(match, "网页数据应声明 window.NoiseResults");
  return JSON.parse(match[1]);
}

/** 保持分组顺序、字段名和类型，允许跨平台浮点计算产生微小绝对误差。 */
function compare(actual, expected, name = "NoiseResults") {
  if (typeof expected === "number") {
    assert.ok(Number.isFinite(actual) && Math.abs(actual - expected) <= 1e-7,
      name + " 与复算值不符，网页为 " + actual + "，复算为 " + expected);
  } else if (expected && typeof expected === "object") {
    assert.ok(actual && typeof actual === "object", name);
    assert.equal(Array.isArray(actual), Array.isArray(expected), name);
    assert.deepEqual(Object.keys(actual).sort(), Object.keys(expected).sort(), name);
    for (const key of Object.keys(expected)) {
      compare(actual[key], expected[key], name + "." + key);
    }
  } else {
    assert.equal(actual, expected, name);
  }
}

/** 从真实轨迹独立判定稳定窗口，不能用测量或估计替代。 */
function checkScore(run) {
  const keys = ["x", "v", "theta", "omega"];
  const limits = [0.02, 0.05, Math.PI / 180, Math.PI / 36];
  const { frames } = run;
  assert.equal(frames.length - 1, Math.round(run.duration * 15));
  assert.deepEqual(sim.sample(run, 6), frames.at(-1));
  let streak = 0;
  for (const f of frames.slice(1)) {
    const stable = keys.every((key, j) => Math.abs(f[key]) <= limits[j]);
    assert.equal(f.stable, stable);
    streak = stable ? streak + 1 : 0;
  }
  const end = frames.at(-1);
  const failed = Math.abs(end.x) > 2.4 || Math.abs(end.theta) > Math.PI / 2;
  if (!failed) assert.equal(frames.length, 91);
  const status = failed ? "failure" : streak >= 8 ? "success" : "timeout";
  assert.equal(run.status, status);
  assert.equal(run.settling, status === "success" ? (frames.length - streak) / 15 : null);
  const missed = status === "timeout" ? keys.filter((key, j) =>
    frames.slice(-8).some(f => Math.abs(f[key]) > limits[j])) : [];
  assert.deepEqual(run.missed, missed);
}

/** 原始与滤波回合可以走上不同轨迹，只比较同一拍的测量误差和电机噪声。 */
function checkPair(raw, kf, scale) {
  checkScore(raw);
  checkScore(kf);
  const steps = Math.min(raw.frames.length, kf.frames.length) - 1;
  for (let i = 0; i < steps; i++) {
    const a = raw.frames[i], b = kf.frames[i];
    assert.deepEqual(a.estimate, a.measurement);
    assert.equal(b.estimate.length, 4);
    assert.ok(b.estimate.every(Number.isFinite));
    assert.equal(a.motorNoise, b.motorNoise);
    const e = errors(a);
    assert.ok(errors(b).every((v, j) => Math.abs(v - e[j]) < 1e-12));
  }
  // 即使电机有噪声，完美测量也必须直通，控制指令与真实轨迹逐拍一致。
  if (!scale) assert.deepEqual(kf.frames, raw.frames);
}

/** 从滤波器输出重新计算每拍控制量，隔离真值、外力和即将施加的电机误差。 */
function checkFeedback(feedback) {
  const options = { ...cases[2], noiseScale: 1, motorSigma: 0.15, feedback };
  for (const method of methods) {
    const run = sim.run({ ...options, method });
    const act = sim.controller(method, {}, 10, 20);
    const first = run.frames[0];
    assert.deepEqual(first.estimate, first.measurement);
    assert.notEqual(first.estimate[2], first.theta);
    let previous = 0;
    let changed = false;
    for (const f of run.frames.slice(0, -1)) {
      const output = act(f.estimate, previous);
      assert.equal(f.request, method === "mpc" ? output[0] : output);
      if (f.estimate.some((v, j) => v !== f.measurement[j])) changed = true;
      previous = f.force;
    }
    assert.ok(changed, "开启滤波后估计未更新");
    // 外力从第 30 拍起施加。该拍测量、反馈和请求均在扰动发生前产生。
    const pulse = sim.run({ ...options, method, pulseN: 2.4 });
    assert.deepEqual(run.frames.slice(0, 30), pulse.frames.slice(0, 30));
    assert.deepEqual(run.frames[30].estimate, pulse.frames[30].estimate);
    assert.equal(run.frames[30].request, pulse.frames[30].request);
    assert.notEqual(run.frames[31].v, pulse.frames[31].v);
    // 交错运行两个边界工况，再从相同种子重放，验证跨回合清空滤波和控制器记忆。
    for (const config of [
      { seed: 0, noiseScale: 3, motorSigma: 0.6, angleDeg: -45 },
      { seed: 0xffffffff, noiseScale: 0.05, motorSigma: 0, angleDeg: 45 },
    ]) {
      const trial = sim.run({ ...config, method, feedback, forceLimit: 1, slewLimit: 1 });
      checkScore(trial);
      let last = 0;
      for (const f of trial.frames.slice(0, -1)) {
        assert.ok(f.estimate.every(Number.isFinite));
        assert.ok(Math.abs(f.force) <= 1 && Math.abs(f.force - last) <= 1 + 1e-12);
        last = f.force;
      }
    }
    assert.deepEqual(run, sim.run({ ...options, method }));
  }
}

checkInputs();
checkNoise();
checkDenominators();
assert.throws(() => sim.run({ feedback: "unknown" }), RangeError);
checkFeedback("kf");
checkFeedback("fast");
// 两种滤波共用每个控制拍的测量。75 Hz 组每拍额外读取 4 次，单独列出。
const groups = [], filtered = [], fast = [];
for (const { id, name, ...noise } of settings) {
  const rows = cases.map(c => simulate({ ...c, ...noise, feedback: "raw" }));
  const estimates = cases.map(c => simulate({ ...c, ...noise, feedback: "kf" }));
  const dense = cases.map(c => simulate({ ...c, ...noise, feedback: "fast" }));
  for (const [i, row] of rows.entries()) {
    for (const method of methods) {
      const regular = estimates[i][method], extra = dense[i][method];
      checkPair(row[method], regular, noise.noiseScale);
      checkPair(row[method], extra, noise.noiseScale);
      assert.deepEqual(extra.frames[0], regular.frames[0]);
      // 首拍只有当前测量。下一拍之前才会获得额外的观测，不能提前使用。
      if (noise.noiseScale > 0 && extra.frames.length > 2 && regular.frames.length > 2) {
        assert.notDeepEqual(extra.frames[1].estimate, regular.frames[1].estimate);
      }
    }
  }
  if (id === "both") checkSamples(rows);
  groups.push(summarize(id, name, rows));
  filtered.push(summarize(id, name, estimates));
  fast.push(summarize(id, name, dense));
}
if (report) {
  compare(readReport(report), { groups, filtered, fast });
  console.log("原始、15 Hz 滤波与 75 Hz 滤波各四组，共 2,304 回合，网页数据与复算一致。");
} else {
  console.log(JSON.stringify({ groups, filtered, fast }, null, 2));
}
