// 显式传入五页演示的 HTML 与脚本路径，核对 LQG/扩展措辞、精简参数与 URL 路由。
// 用法：node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/lab-learning.js docs/lab.js
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

if (process.argv.length !== 7) {
  throw Error("请依次传入 lab.html、lab-sim.js、lab-art.js、lab-learning.js、lab.js 路径");
}
const [htmlFile, simFile, artFile, learnFile, labFile] = process.argv.slice(2).map(p => path.resolve(p));
const html = fs.readFileSync(htmlFile, "utf8");
const labSrc = fs.readFileSync(labFile, "utf8");
const learnSrc = fs.readFileSync(learnFile, "utf8");

// 1) 静态检查：旧措辞与已删复调死代码不得残留，LQG 与扩展术语及单列原观测器须一致。
assert.ok(html.includes('data-method="lqg"') && html.includes("<b>LQG</b>"));
assert.ok(!html.includes("LQR+") && !html.includes("带噪修正") && !html.includes("带噪 LQR 8"));
assert.ok(html.includes("LQG 与扩展") && html.includes("1,536 例抗扰"));
assert.ok(!html.includes("动画对象") && !labSrc.includes("动画对象"));
assert.ok(!labSrc.includes("challenger") && !labSrc.includes("PID 7") && !labSrc.includes("LQR 6"));
assert.ok(!labSrc.includes("复调") && !labSrc.includes("自定义参数"));
assert.ok(html.includes('aria-label="选择控制方案"') && html.includes('id="panel-title">控制参数<'));
assert.ok(learnSrc.includes('"原观测器"') && learnSrc.includes('"标准 LQG (q22)"'));
assert.ok(learnSrc.includes('"自适应滤波 (a12)"') && learnSrc.includes('"自适应+修正 (g13)"'));
assert.ok(!learnSrc.includes("原观测器 LQG") && !labSrc.includes("不宣称理论最优"));
assert.ok(!labSrc.includes("限幅 ±10 N"));

// 2) 轻量 DOM 沙箱执行 lab.js，核对 PID/LQR 唯一默认参数、重置与多 URL 路由。
function makeEl(tag, attrs = {}) {
  const el = {
    tagName: tag.toUpperCase(),
    id: attrs.id || "",
    className: attrs.class || "",
    dataset: { ...(attrs.dataset || {}) },
    attrs: { ...attrs },
    hidden: Boolean(attrs.hidden),
    disabled: false,
    checked: false,
    value: attrs.value ?? "",
    min: "0",
    max: "6",
    step: "1",
    textContent: attrs.text || "",
    innerHTML: "",
    children: [],
    clientWidth: 520,
    clientHeight: 160,
    style: { props: {}, setProperty(k, v) { this.props[k] = v; } },
    setAttribute(k, v) {
      this.attrs[k] = String(v);
      if (k === "aria-label") this.ariaLabel = String(v);
      if (k.startsWith("data-")) this.dataset[k.slice(5)] = String(v);
    },
    getAttribute(k) { return this.attrs[k]; },
    removeAttribute(k) { delete this.attrs[k]; },
    append(...nodes) { this.children.push(...nodes); },
    replaceChildren(...nodes) { this.children = [...nodes]; },
    addEventListener(type, fn) { (this._ev[type] ||= []).push(fn); },
    _ev: {},
    click() {
      if (this.onclick) this.onclick({ target: this, preventDefault() {} });
      for (const fn of this._ev.click || []) fn({ target: this, preventDefault() {} });
    },
    matches() { return false; },
    closest() { return null; },
    getBoundingClientRect() { return { left: 0 }; },
    querySelector(sel) { return this.querySelectorAll(sel)[0] || makeEl("div"); },
    querySelectorAll(sel) {
      if (sel === "input" && this.className === "setting") {
        if (!this._inputs) {
          this._inputs = [makeEl("input"), makeEl("input")];
        }
        return this._inputs;
      }
      if (sel === "tr" && this.id === "guard-compare") return this._rows || [];
      if (sel === "[data-noise]" || sel === "[data-demo-seed]") return [];
      return [];
    },
  };
  return el;
}

function boot(search, hash) {
  const byId = new Map();
  const ids = [
    "illustration", "stage", "matrices", "close", "matrix", "method-title", "tested",
    "loop", "method-caption", "try-method", "panel-title", "preset-label", "preset",
    "reset", "initial", "gains", "pulse", "x", "speed-read", "vcm", "angle",
    "force-label", "force", "delta-tag", "state", "play", "seek", "time", "speed",
    "zoom-trace", "summary", "trace", "lab-footnote", "number", "prev", "next",
    "fullscreen", "title1", "title2", "title3", "title4", "title5",
    "learning-mode", "training-loop", "loop-caption", "update-title", "update-copy",
    "curve-choices", "curve-value", "curve-units", "checkpoint", "curve",
    "checkpoint-slider", "curve-caption", "bench-badge", "seed-row", "seeds",
    "scores", "evaluation", "rubric-servo", "jitter-foot", "jitter-tradeoff",
  ];
  for (const id of ids) byId.set(id, makeEl("div", { id }));
  byId.get("speed").value = "1";
  byId.get("title3").textContent = "调参，看小车如何回中";
  byId.get("scores")._thead = makeEl("thead");
  byId.get("scores")._tbody = makeEl("tbody");
  byId.get("scores").querySelector = sel => sel === "thead" ? byId.get("scores")._thead : byId.get("scores")._tbody;

  const methodBtns = ["pid", "lqr", "lqg", "poles", "mpc"].map(m => makeEl("button", { dataset: { method: m } }));
  const ctrlBtns = ["pid", "lqr", "guard"].map(c => makeEl("button", { dataset: { controller: c } }));
  const traceBtns = ["vCm", "angleDeg", "x", "force"].map(t => makeEl("button", { dataset: { trace: t } }));
  const rlBtns = ["ppo", "sac"].map(r => makeEl("button", { dataset: { rl: r } }));
  const benchBtns = ["servo", "jitter"].map(b => makeEl("button", { dataset: { bench: b } }));
  const slides = [1, 2, 3, 4, 5].map(i => makeEl("section", { id: "slide-" + i }));
  for (const s of slides) byId.set(s.id, s);
  const navLinks = [1, 2, 3, 4, 5].map(i => makeEl("a", { href: "#slide-" + i }));
  const readings = makeEl("div", { class: "readings" });
  const progressBar = makeEl("i");
  const artIds = ["rig", "mpole", "motor", "rawmotor", "kick"];
  for (const id of artIds) byId.set(id, makeEl("g", { id }));

  const loc = { pathname: "/lab.html", search, hash, get href() { return "file:///lab.html" + this.search + this.hash; } };
  const doc = {
    title: "",
    hidden: false,
    fullscreenEnabled: false,
    getElementById: id => byId.get(id) || null,
    createElement: tag => makeEl(tag),
    querySelector: sel => {
      if (sel === ".readings") return readings;
      if (sel === ".progress i") return progressBar;
      if (sel === '[data-trace="vCm"]') return traceBtns[0];
      return makeEl("div");
    },
    querySelectorAll: sel => ({
      "[data-method]": methodBtns,
      "[data-controller]": ctrlBtns,
      "[data-trace]": traceBtns,
      "[data-rl]": rlBtns,
      ".rl-switch button": rlBtns,
      "[data-bench]": benchBtns,
      ".slide": slides,
      "#pages a": navLinks,
    }[sel] || []),
    addEventListener() {},
  };
  const win = {
    document: doc,
    location: loc,
    history: {
      pushState(_s, _t, url) { const [p, h = ""] = url.split("#"); loc.search = p.includes("?") ? "?" + p.split("?")[1] : ""; loc.hash = h ? "#" + h : ""; },
      replaceState(_s, _t, url) { const [p, h = ""] = url.split("#"); loc.search = p.includes("?") ? "?" + p.split("?")[1] : ""; loc.hash = h ? "#" + h : ""; },
    },
    URLSearchParams,
    matchMedia: () => ({ matches: true }),
    requestAnimationFrame: () => 1,
    cancelAnimationFrame() {},
    scrollTo() {},
    addEventListener() {},
  };
  win.window = win;
  win.globalThis = win;
  const ctx = vm.createContext(win);
  for (const file of [simFile, artFile, learnFile, labFile]) {
    vm.runInContext(fs.readFileSync(file, "utf8"), ctx, { filename: file });
  }
  return { byId, methodBtns, ctrlBtns, benchBtns, slides, ctx };
}

// A) policy=lqg#slide-3 直达固定 KF 标准 LQG（q22）
{
  const app = boot("?policy=lqg", "#slide-3");
  assert.equal(app.byId.get("slide-3").hidden, false);
  assert.equal(app.byId.get("preset").hidden, false);
  assert.equal(app.byId.get("preset-label").textContent, "控制方案");
  assert.equal(app.byId.get("preset").getAttribute("aria-label"), "选择控制方案");
  assert.equal(app.byId.get("preset").value, "q22");
  assert.ok(app.byId.get("preset").innerHTML.includes("标准 LQG（q22）"));
  assert.ok(app.byId.get("preset").innerHTML.includes("自适应 + 修正（g13）"));
  assert.ok(app.byId.get("preset").innerHTML.includes("自适应滤波（a12）"));
  assert.ok(app.byId.get("summary").textContent.includes("实线 标准 LQG"));
}

// B) 旧 URL policy=guard#slide-3、g13、a12、q22 保持兼容，guard 默认指向 g13
for (const [policy, expected] of [["guard", "g13"], ["g13", "g13"], ["a12", "a12"], ["q22", "q22"]]) {
  const app = boot("?policy=" + policy, "#slide-3");
  assert.equal(app.byId.get("preset").value, expected, "policy=" + policy);
}

// C) PID 与 LQR 隐藏方案下拉，显示静态“控制参数”，改滑块保留并可重置到唯一默认
{
  const app = boot("?policy=pid", "#slide-3");
  assert.equal(app.byId.get("preset").hidden, true);
  assert.equal(app.byId.get("panel-title").hidden, false);
  assert.equal(app.byId.get("panel-title").textContent, "控制参数");
  const pidRow0 = app.byId.get("gains").children[0];
  const [, pidNum] = pidRow0.querySelectorAll("input");
  const defaultKp = Number(app.ctx.LabSim.defaults.pid.position_kp.toPrecision(5));
  assert.equal(pidNum.value, defaultKp);
  pidNum.valueAsNumber = 0.25;
  pidNum.onchange();
  assert.equal(pidNum.value, 0.25);

  // 切到 LQR 再切回 PID，各自参数保留
  app.ctrlBtns[1].click();
  assert.equal(app.byId.get("preset").hidden, true);
  assert.equal(app.byId.get("panel-title").textContent, "控制参数");
  app.ctrlBtns[0].click();
  assert.equal(app.byId.get("gains").children[0].querySelectorAll("input")[1].value, 0.25);

  // 点击重置回到唯一默认 LabSim.defaults.pid
  app.byId.get("reset").click();
  assert.equal(app.byId.get("gains").children[0].querySelectorAll("input")[1].value, defaultKp);
}

// D) 第 2 页 LQG 入口与第 5 页默认 96 例 / 1,536 例抗扰切换
{
  const app = boot("?policy=lqg", "#slide-2");
  assert.equal(app.byId.get("method-title").textContent, "LQG 及其扩展");
  assert.ok(app.byId.get("loop").innerHTML.includes("扩展示意"));
  assert.equal(app.byId.get("try-method").href, "?policy=guard#slide-3");
}
{
  const app = boot("", "#slide-5");
  const tbody = app.byId.get("scores")._tbody;
  assert.ok(tbody.innerHTML.includes("PID 2") && tbody.innerHTML.includes("77 / 96") && tbody.innerHTML.includes("65.17"));
  app.benchBtns[1].click();
  assert.ok(tbody.innerHTML.includes("原观测器") && tbody.innerHTML.includes("标准 LQG (q22)"));
  assert.ok(tbody.innerHTML.includes("自适应滤波 (a12)") && tbody.innerHTML.includes("自适应+修正 (g13)"));
  assert.ok(tbody.innerHTML.includes("604 (39.32%)"));
}

console.log("五页演示 LQG 与扩展命名、参数精简及 URL 路由回归通过");
