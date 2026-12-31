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
const report = path.join(path.dirname(engine), "clean-results.js");
if (fs.existsSync(report)) {
  context.window = context;
  vm.runInContext(fs.readFileSync(report, "utf8"), context, { filename: report });
}
vm.runInContext(fs.readFileSync(engine, "utf8"), context, { filename: engine });
const sim = context.LabSim;
const archived = JSON.parse(fs.readFileSync(
  path.join(root, "configs", "clean-selected.json"), "utf8",
)).winner.params;
if (fs.existsSync(report)) {
  assert.deepEqual(JSON.parse(JSON.stringify(context.CleanResults.mpc)), archived);
  // 即使演示数据脚本缺失，控制器的离线默认值也必须和实验冻结值相同。
  const standalone = vm.createContext({});
  vm.runInContext(fs.readFileSync(engine, "utf8"), standalone, { filename: engine });
  assert.deepEqual(JSON.parse(JSON.stringify(standalone.LabSim.defaults)),
    JSON.parse(JSON.stringify(sim.defaults)));
}
const local = path.join(root, ".venv", process.platform === "win32"
  ? "Scripts/python.exe" : "bin/python");
const python = process.env.PYTHON || (fs.existsSync(local) ? local : "python");

// 只用无噪声教学初态，不读历史轨迹或正式组。电机量程与力差限制同时交给物理模型和 MPC。
const reference = `
import json
import math
import sys
from dataclasses import replace
from harness.clean_cases import plan
from harness.cartpole_default import LOCAL, controller, episode
from harness.servo_tune import load
from robot_control_lab.core import Channel
from robot_control_lab.mpc import Tuning

selected = load()["selected"]
defaults = {name: item["params"] for name, item in selected.items()}
inputs = json.load(sys.stdin)
q_keys = ["q_position", "q_velocity", "q_angle", "q_omega"]
defaults["mpc"] = dict(
    zip(q_keys, LOCAL.q, strict=True),
    horizon=LOCAL.horizon, s_delta=LOCAL.slew_cost, r_force=LOCAL.r,
)
# 沿用无噪声实验的物理模型、执行器和计分，只替换为教学初态与用户参数。
sample = plan("smoke")[0]
results = []
for config in inputs["cases"]:
    method = config["method"]
    params = defaults[method] | config.get("params", {})
    angle = math.radians(config["angleDeg"])
    pulse = config.get("pulseN", 0.0) / 4
    limit = config.get("forceLimit", 10.0)
    slew = config.get("slewLimit", 20.0)
    plant = replace(
        sample.trial.plant, state=(0, 0, angle, 0),
        actions=(Channel("force", "N", -limit, limit),),
    )
    case = replace(sample.trial.case, pulse=pulse)
    trial = replace(sample.trial, plant=plant, case=case)
    row = replace(sample, trial=trial, limit=limit, slew=slew)
    first_plan = []
    if method == "mpc":
        spec = Tuning(
            params["horizon"], tuple(params[k] for k in q_keys),
            params["r_force"], params["s_delta"],
        )
        first_plan = controller(row, spec).solve(plant.state).tolist()
    else:
        spec = selected[method] | {"params": params}
    metrics, trace, _ = episode(row, spec)
    results.append({"metrics": metrics, "trace": trace, "plan": first_plan})
print(json.dumps({"defaults": defaults, "results": results}, allow_nan=False))
`;

const cases = [];
for (const method of ["pid", "lqr", "mpc"]) {
  for (const angleDeg of [5, 15, 30, 45, -10, 0]) cases.push({ method, angleDeg });
  cases.push(
    { method, angleDeg: -8, pulseN: 2.4 },
    { method, angleDeg: 5, pulseN: -1.8, forceLimit: 6 },
    { method, angleDeg: 25, forceLimit: 4 },
    { method, angleDeg: -5, slewLimit: 1.75, pulseN: 2.4 },
    { method, angleDeg: 12, forceLimit: 10, slewLimit: 1 },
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
for (const horizon of [6, 12, 18]) {
  cases.push(
    { method: "mpc", angleDeg: 14, forceLimit: 5, params: { horizon } },
    { method: "mpc", angleDeg: 10, slewLimit: 2.5, params: {
      horizon, q_position: 170, q_velocity: 1.5, q_angle: 600, q_omega: .2,
      r_force: 1.5, s_delta: .4,
    } },
  );
}
const truth = JSON.parse(execFileSync(python, ["-B", "-c", reference], {
  cwd: root, input: JSON.stringify({cases}),
  encoding: "utf8", maxBuffer: 8 * 1024 ** 2,
  env: { ...process.env, OPENBLAS_NUM_THREADS: "1" },
}));
assert.deepEqual(JSON.parse(JSON.stringify(sim.defaults)), truth.defaults);
for (const config of Object.values(sim.defaults)) assert.ok(Object.isFrozen(config));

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
  const { metrics } = expected;
  assert.notEqual(metrics.status, "error", place + " " + metrics.error);
  const status = metrics.status === "failed" ? "failure" : metrics.status;
  assert.equal(result.status, status, place);
  assert.equal(frames.length, expected.trace.length + 1, place);
  assert.equal(result.duration, expected.trace.length / 15, place);
  assert.equal(frames[0].t, 0);
  close(frames[0].angleDeg, config.angleDeg, place);
  if (status === "success") {
    close(result.settling, metrics.settle_s, place);
    close(result.positionRmse * 100, metrics.position_cm, place);
    close(result.rmseDeg, metrics.angle_deg, place);
    close(result.deltaRms, metrics.delta_n, place);
    close(result.effort, metrics.energy, place);
    close(result.peakForce, metrics.peak_n, place);
  } else {
    assert.equal(result.settling, null);
  }
  if (config.method === "mpc") {
    assert.equal(result.plan, result.plans[0]);
    assert.equal(result.plan.length, expected.plan.length);
    for (const [i, u] of result.plan.entries()) {
      close(u, expected.plan[i], place + " 规划第 " + (i + 1) + " 拍");
    }
    assert.equal(result.plans.length, frames.length - 1);
    for (const [k, plan] of result.plans.entries()) {
      const slewLimit = config.slewLimit ?? 20;
      const forceLimit = config.forceLimit ?? 10;
      assert.equal(plan.length, config.params?.horizon ?? sim.defaults.mpc.horizon);
      close(plan[0], frames[k].force, place);
      let previous = frames[k - 1]?.force ?? 0;
      for (const force of plan) {
        assert.ok(Math.abs(force) <= forceLimit + 1e-8);
        assert.ok(Math.abs(force - previous) <= slewLimit + 1e-8);
        previous = force;
      }
    }
  }
  for (const [k, step] of expected.trace.entries()) {
    const time = (k + 1) / 15;
    const label = place + " t=" + time;
    const next = frames[k + 1];
    close(frames[k].force, step[5], label);
    close(frames[k].pulse, step[6] * 4, label);
    close(next.t, time, label);
    assert.equal(next.stable, step[7] > 0, label);
    assert.equal(sim.sample(result, time), next, label);
    const middle = sim.sample(result, (k + 0.5) / 15);
    assert.equal(middle.force, frames[k].force, label);
    close(middle.t, (k + 0.5) / 15, label);
    for (const [j, key] of ["x", "v", "theta", "omega"].entries()) {
      close(next[key], step[j], label + " " + key);
      assert.ok(Number.isFinite(middle[key]), label);
    }
    checked++;
  }
  assert.equal(sim.sample(result, -1), frames[0]);
  assert.equal(sim.sample(result, 6), frames.at(-1));
  assert.equal(sim.sample(result, 8), frames.at(-1));
}

// 未来扰动不得影响当下的优化。检查计划的大小、实加首拍和滚动重算。
for (const method of ["pid", "lqr", "mpc"]) {
  const plain = sim.run({ method, angleDeg: 0 });
  const pushed = sim.run({ method, angleDeg: 0, pulseAt: 1, pulseN: 3 });
  assert.deepEqual(pushed.frames.slice(0, 15), plain.frames.slice(0, 15));
  assert.equal(pushed.frames[15].force, 0);
  assert.ok(pushed.frames[16].v > 0);
  assert.equal(pushed.frames.filter(f => f.pulse !== 0).length, 4);
  if (method === "mpc") {
    assert.deepEqual(pushed.plans.slice(0, 16), plain.plans.slice(0, 16));
    assert.notDeepEqual(pushed.plans[16], plain.plans[16]);
  }
}
for (const horizon of [6, 12, 18]) {
  // 在近直立区内使用相同权重，核对无约束首拍等价性。大偏差阶段不使用调参区的权重。
  const lqr = sim.run({ method:"lqr", angleDeg:.1 });
  const mpc = sim.run({ method:"mpc", angleDeg:.1,
    params:{ ...sim.defaults.lqr, s_delta:0, horizon } });
  assert.ok(mpc.frames.slice(0,-1).every(f => f.fine));
  for (const [i, point] of mpc.frames.entries()) {
    close(point.force, lqr.frames[i].force, "未触限的等价 MPC");
  }
}
// 只调近直立权重。起步请求不变，切换当拍就使用新权重。
const start = sim.run({ method:"mpc", angleDeg:12 });
const edited = sim.run({ method:"mpc", angleDeg:12, params:{q_velocity:1} });
const entry = start.frames.findIndex(f => f.fine);
assert.ok(entry > 0);
assert.deepEqual(start.frames.slice(0,entry), edited.frames.slice(0,entry));
assert.notEqual(start.frames[entry].request, edited.frames[entry].request);
assert.throws(() => sim.run({ method: "lqr", params: { r_force: 0 } }));
assert.throws(() => sim.run({ method: "pid", params: { angle_kp: NaN } }));
assert.throws(() => sim.run({ method: "mpc", params: { horizon: 6.5 } }));
assert.throws(() => sim.run({ method: "mpc", slewLimit: 0 }));
assert.throws(() => sim.run({ method: "unknown" }));
assert.deepEqual(JSON.parse(JSON.stringify(sim.defaults)), truth.defaults);
console.log("已对照 Python", cases.length, "个工况，", checked, "拍，最大误差", maximum);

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
  const pole = elements.get("mpole");
  const rigid = elements.get("rig");
  assert.equal(pole.tag, "g");
  assert.equal(elements.get("motor").tag, "path");
  for (const config of cases) {
    for (const frame of sim.run(config).frames) {
      art.drawFrame(frame);
      assert.equal(pole.transform, "rotate(" + frame.angleDeg + ")");
      assert.equal(rigid.transform, "translate(" + 140 * frame.x + " 0)");
      assert.equal(elements.get("kick").style.visibility, frame.pulse ? "visible" : "hidden");
    }
  }
  console.log("动画的车位、摆杆角度与扰动显示逐拍一致");
}
