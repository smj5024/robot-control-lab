// node tools/check_feedback_sim.cjs docs/lab-sim.js
// 现场生成轨迹，检查教学页面和 Python 的状态反馈，另复现单拍测量误差诊断。
"use strict";

const assert = require("node:assert/strict");
const { execFileSync } = require("node:child_process");
const { existsSync } = require("node:fs");
const path = require("node:path");

if (process.argv.length !== 3) throw Error("请显式传入网页仿真脚本路径");
const sim = require(path.resolve(process.argv[2]));
const root = path.resolve(__dirname, "..");
const local = path.join(root, ".venv", process.platform === "win32"
  ? "Scripts/python.exe" : "bin/python");
const system = process.platform === "win32" ? "python" : "python3";
const python = process.env.PYTHON || (existsSync(local) ? local : system);
const methods = ["pid", "lqr", "mpc"];
const state = f => [f.x, f.v, f.theta, f.omega];

// 每种工况使用完全相同的种子、初始角与硬件参数，外力固定从第 2 秒开始。
const trials = [
  { seed: 0, angleDeg: 0, noiseScale: 0, motorSigma: 0 },
  { seed: 42, angleDeg: 12, noiseScale: 0, motorSigma: 0.15 },
  { seed: 0xffffffff, angleDeg: -8, motorSigma: 0 },
  { seed: 82461000, angleDeg: 4 },
  { seed: 82461015, angleDeg: -18, pulseN: 2.4 },
  { seed: 17, angleDeg: 7, pulseN: -1.8, forceLimit: 6 },
  { seed: 31, angleDeg: 12, slewLimit: 1 },
  { seed: 8, angleDeg: 45, forceLimit: 1, slewLimit: 1 },
  { seed: 93, angleDeg: -9, noiseScale: 3, motorSigma: 0.6 },
  { seed: 22, angleDeg: 6, noiseScale: 0.05, pulseN: 2.4 },
  { seed: 6, angleDeg: 12, noiseScale: 1e-12, pulseN: -2.4 },
];
const cases = [];
for (const trial of trials) {
  for (const method of methods) {
    for (const feedback of ["raw", "kf", "fast"]) {
      cases.push({
        method, feedback, noiseScale: 1, motorSigma: 0.15,
        forceLimit: 10, slewLimit: 20, pulseN: 0, ...trial,
      });
    }
  }
}

const reference = `
import json
import sys
from harness.feedback_cases import NoiseCase
from harness.cartpole_default import policies, simulate
from robot_control_lab.cart_filter import CartKalman
from robot_control_lab.impact_filter import ImpactKalman

specs = policies()
results = []
for c in json.load(sys.stdin):
    case = NoiseCase(
        seed=c["seed"], angle_deg=c["angleDeg"], scale=c["noiseScale"],
        motor=c["motorSigma"], pulse=c["pulseN"], limit=c["forceLimit"],
        slew=c["slewLimit"],
    )
    spec = specs[c["method"]]
    if c["feedback"] == "fast":
        row, trace = simulate(case, spec, ImpactKalman(case.scale))
    else:
        estimator = CartKalman(case.scale) if c["feedback"] == "kf" else None
        row, trace = simulate(case, spec, estimator)
    if row["status"] == "error":
        raise RuntimeError((c, row))
    results.append([row["status"], trace])
print(json.dumps(results, allow_nan=False))
`;

/** 比较当拍真值、测量、估计、请求、实加力和下一拍真值，含失败终点。 */
function comparePython() {
  const results = JSON.parse(execFileSync(python, ["-B", "-c", reference], {
    cwd: root, input: JSON.stringify(cases), encoding: "utf8", maxBuffer: 8 * 1024 ** 2,
    env: { ...process.env, OPENBLAS_NUM_THREADS: "1", PYTHONUTF8: "1" },
  }));
  assert.equal(results.length, cases.length);
  const counts = { success: 0, timeout: 0, failure: 0 };
  let maximum = 0, steps = 0;
  for (const [index, config] of cases.entries()) {
    const [status, trace] = results[index];
    const run = sim.run(config);
    const label = config.method + "/" + config.feedback + " seed=" + config.seed;
    assert.equal(run.status, status === "failed" ? "failure" : status, label);
    assert.equal(run.frames.length, trace.length + 1, label);
    assert.equal(run.duration, trace.length / 15, label);
    counts[run.status]++;
    for (const [i, row] of trace.entries()) {
      const f = run.frames[i];
      const values = [...state(f), ...f.measurement, ...f.estimate,
        f.request, f.force, ...state(run.frames[i + 1])];
      assert.equal(row.length, 18);
      assert.equal(values.length, row.length);
      for (const [j, value] of values.entries()) {
        const diff = Math.abs(value - row[j]);
        assert.ok(diff < 1e-8, label + " 拍 " + i + " 列 " + j + " 误差 " + diff);
        maximum = Math.max(maximum, diff);
      }
      steps++;
    }
  }
  assert.ok(Object.values(counts).every(n => n > 0), "须覆盖成功、超时与越界");
  console.log("网页和 Python 已对照", cases.length, "回合", steps, "拍，最大误差", maximum, counts);
}

/** 在双噪声的 64 条教学轨迹上，每次只移除本拍一项测量误差，不让干预影响下一拍。 */
function diagnose(method) {
  const make = () => sim.controller(method, {}, 10, 20);
  const count = 64;
  const sums = [0, 0, 0, 0, 0];
  const tail = sums.slice();
  for (let i = 0; i < count; i++) {
    const { frames } = sim.run({
      method, feedback: "raw", seed: 82461000 + i, noiseScale: 1, motorSigma: 0.15,
      angleDeg: (Math.floor(i / 8) % 2 ? -1 : 1) * (4 + 2 * (i % 8)),
    });
    assert.equal(frames.length, 91);
    const baseline = make();
    const previous = t => t ? frames[t - 1].force : 0;
    const request = result => method === "mpc" ? result[0] : result;
    for (const [t, f] of frames.slice(0, -1).entries()) {
      assert.equal(request(baseline(f.measurement, previous(t))), f.request);
      const actual = state(f);
      for (let j = 0; j < sums.length; j++) {
        // LQR 和 MPC 的本拍求解没有内部历史，PID 需用原测量逐拍重建积分。
        let act = baseline;
        if (method === "pid") {
          act = make();
          for (let k = 0; k < t; k++) act(frames[k].measurement, previous(k));
        }
        const z = f.measurement.map((v, k) => k === j || j === 4 ? actual[k] : v);
        const diff = f.request - request(act(z, previous(t)));
        sums[j] += diff ** 2;
        if (t >= 60) tail[j] += diff ** 2;
      }
    }
  }
  const rms = (sum, n) => sum.map(s => Math.sqrt(s / (n * count)));
  console.log(method, "全程", rms(sums, 90), "末两秒", rms(tail, 30));
}

comparePython();
console.log("单拍请求推力差 RMS（N），依次去掉车位、车速、摆角、角速度、全部测量误差");
for (const method of methods) diagnose(method);
