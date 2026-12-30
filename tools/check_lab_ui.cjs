// 检查五页离线演示的脚本、三种控制器、调参、同场回放和工况复验。
// node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/clean-results.js docs/lab.js
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

if (process.argv.length !== 7) {
  throw Error("请依次传入 lab.html、lab-sim.js、lab-art.js、clean-results.js、lab.js 路径");
}
const [htmlFile, simFile, artFile, resultsFile, labFile] = process.argv.slice(2).map(p => path.resolve(p));
const html = fs.readFileSync(htmlFile, "utf8");
const noiseFile = path.join(path.dirname(resultsFile),"noise-results.js");
const labSrc = fs.readFileSync(labFile, "utf8");

const sources = [...html.matchAll(/<script defer src="([^"]+)"><\/script>/g)].map(m=>m[1]);
assert.deepEqual(sources, [resultsFile, noiseFile, simFile, artFile, labFile].map(p=>path.basename(p)));
assert.doesNotMatch(html + labSrc + fs.readFileSync(artFile,"utf8"), /LQG|PPO|SAC|强化学习|LabLearning|极点配置/);
assert.ok(html.includes('href="index.html"'));
const methods = ["pid","lqr","mpc"];
assert.deepEqual([...html.matchAll(/data-controller="(\w+)"/g)].map(m=>m[1]),methods);
assert.deepEqual([...html.matchAll(/data-method="(\w+)"/g)].map(m=>m[1]),methods);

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
    focus() {},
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
      return [];
    },
  };
  return el;
}

function boot(search, hash) {
  // 除 SVG 动态构建的图元外，引用不存在的 HTML id 必须立即失败。
  const byId = new Map();
  for (const [,id] of html.matchAll(/ id="([^"]+)"/g)) {
    assert.ok(!byId.has(id), "重复 id " + id);
    byId.set(id, makeEl("div", {id}));
  }
  byId.get("speed").value = "1";
  const methodBtns = methods.map(method=>makeEl("button",{dataset:{method}}));
  const ctrlBtns = methods.map(controller=>makeEl("button",{dataset:{controller}}));
  const traceBtns = ["vCm","angleDeg","x","force"].map(trace=>makeEl("button",{dataset:{trace}}));
  const metrics = ["success","position_cm","angle_deg","settle_s","energy","delta_n"];
  const counts = ["success","timeout","tailPosition","tailAngle","tailVelocity","tailDelta"];
  const buttons = ids => ids.map(metric=>makeEl("button",{dataset:{metric}}));
  const metricBtns = buttons(metrics);
  const noiseBtns = buttons(counts);
  const slides = [1,2,3,4,5].map(i=>byId.get("slide-"+i));
  const navLinks = slides.map((_,i)=>makeEl("a", {href:"#slide-"+(i+1)}));
  const progressBar = makeEl("i");
  for (const id of ["rig","mpole","motor","kick","cursor"]) byId.set(id,makeEl("g",{id}));
  const loc = { pathname: "/lab.html", search, hash, get href() { return "file:///lab.html" + this.search + this.hash; } };
  const doc = {
    title: "",
    hidden: false,
    fullscreenEnabled: false,
    getElementById: id => byId.get(id) || null,
    createElement: tag => makeEl(tag),
    querySelector: sel => {

      if (sel === ".progress i") return progressBar;
      if (sel === '[data-trace="vCm"]') return traceBtns[0];
      return makeEl("div");
    },
    querySelectorAll: sel => ({
      "[data-method]": methodBtns,
      "[data-controller]": ctrlBtns,
      "[data-trace]": traceBtns,
      "[data-metric]": byId.get("clean-shortcuts").hidden ? noiseBtns : metricBtns,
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

  for (const file of [resultsFile,noiseFile,simFile,artFile,labFile]) {
    vm.runInContext(fs.readFileSync(file, "utf8"), ctx, {filename:file});
  }
  return {el:id=>byId.get(id), ctrlBtns, methodBtns, traceBtns, metricBtns, noiseBtns, ctx};
}

for (const key of methods) {
  const app=boot("?policy="+key,"#slide-2");
  assert.equal(app.el("try-method").href,"?policy="+key+"#slide-3");
  const labels = {pid:[],lqr:["离线求 K","反馈 K"],mpc:["在线优化","取首拍","上拍实加力"]};
  for (const name of ["车与摆杆","电机噪声","测量噪声", ...labels[key]]) {
    assert.ok(app.el("loop").innerHTML.includes(name), key+" 缺少 "+name);
  }
  app.el("next").click();
  assert.equal(app.el("slide-3").hidden,false);
}

const app=boot("?policy=pid","#slide-3");
const {el,ctrlBtns,traceBtns}=app;
const input=(panel,idx)=>el(panel).children[idx].querySelectorAll("input")[1];
function change(panel,idx,value) {
  const field=input(panel,idx);
  field.valueAsNumber=value;
  field.onchange();
}

assert.equal(input("gains",0).value,Number(app.ctx.LabSim.defaults.pid.position_kp.toPrecision(5)));
change("gains",0,.25);
ctrlBtns[1].click();
assert.equal(el("gains").children.length,5);
ctrlBtns[0].click();
assert.equal(input("gains",0).value,.25);
ctrlBtns[2].click();
assert.equal(el("gains").children.length,7);
assert.equal(input("gains",0).value,app.ctx.LabSim.defaults.mpc.horizon);
change("gains",0,8.4);
assert.equal(input("gains",0).value,8);
change("initial",2,3.5);
el("pulse").checked=true;
el("pulse").onchange();
for (const b of traceBtns) {
  b.click();
  const graph=el("trace").innerHTML;
  assert.doesNotMatch(graph,/NaN|undefined/);
  for(const k of methods)assert.ok(graph.includes('data-series="'+k+'"'));
}
el("seek").oninput({target:{value:2}});
assert.equal(el("kick").style.visibility,"visible");
assert.ok(el("time").textContent.startsWith("2.00"));
el("limited").click();
assert.equal(input("initial",2).value,1);
assert.equal(el("pulse").checked,false);
assert.equal(el("limited").getAttribute("aria-pressed"),"true");
el("disturbed").click();
assert.equal(input("initial",2).value,20);
assert.equal(el("pulse").checked,true);
el("standard").click();
assert.equal(el("pulse").checked,false);
el("next").click();
assert.match(el("plan-size").textContent,/^8 拍/);
el("plan-next").click();
assert.match(el("plan-time").textContent,/第 2 拍/);
el("plan-back").click();
assert.match(el("plan-time").textContent,/第 1 拍/);
el("prev").click();
change("initial",0,45);
el("seek").oninput({target:{value:el("seek").max - 1e-12}});
assert.equal(el("state").textContent,"提前越界");
assert.equal(el("play").getAttribute("aria-label"),"重播");
el("seek").oninput({target:{value:6}});
assert.equal(el("state").textContent,"提前越界");
el("reset").click();
assert.equal(input("initial",0).value,12);
assert.equal(input("initial",2).value,20);
assert.equal(input("gains",0).value,app.ctx.LabSim.defaults.mpc.horizon);
assert.equal(el("pulse").checked,false);

el("edit-noise").click();
assert.equal(el("noise-panel").hidden,false);
const original = el("trace").innerHTML;
el("both").click();
assert.equal(input("noise-inputs",0).value,1);
assert.equal(input("noise-inputs",1).value,.15);
const noisy = el("trace").innerHTML;
assert.notEqual(noisy,original);
assert.match(el("motor-readout").textContent,/实加/);
el("resample").click();
assert.notEqual(el("trace").innerHTML,noisy);
el("seed").valueAsNumber=42;
el("seed").onchange();
assert.equal(el("trace").innerHTML,noisy);
ctrlBtns[0].click();
assert.equal(el("both").getAttribute("aria-pressed"),"true");
ctrlBtns[2].click();
el("tail").click();
assert.equal(el("tail").getAttribute("aria-pressed"),"true");
assert.match(el("trace").innerHTML,/>4s</);
el("seek").oninput({target:{value:1}});
assert.equal(el("tail").getAttribute("aria-pressed"),"false");
el("next").click();
assert.match(el("plan-caption").textContent,/种子 42.*实加/);
el("prev").click();
el("quiet").click();
assert.equal(el("trace").innerHTML,original);
el("motor-only").click();
change("noise-inputs",1,.3);
assert.equal(input("noise-inputs",0).value,0);
el("reset").click();
assert.equal(el("trace").innerHTML,original);

const final=boot("","#slide-5");
const groups=final.ctx.CleanResults.groups;
assert.equal(groups.length,11);
assert.equal(groups[0].id,"all");
assert.equal(groups.reduce((sum,g)=>sum+(g.id==="all"?0:g.n),0),groups[0].n);
for(const [id,key] of [["rail-scenario","rail"],["slew-scenario","slew"],["all-scenarios","all"]]) {
  final.el(id).click();
  assert.equal(final.el("scene").value,key);
  assert.equal(final.el(id).getAttribute("aria-pressed"),"true");
}
for(const g of groups) {
  final.el("scene").value=g.id;
  final.el("scene").onchange();
  assert.ok(final.el("sample-size").textContent.includes(g.name));
  for(const key of methods) {
    assert.ok(g.common<=g[key].success);
    assert.ok(Number.isInteger(g[key].success) && g[key].success>=0 && g[key].success<=g.n);
    assert.ok(final.el("score-body").innerHTML.includes(g[key].success+" / "+g.n));
  }
  for(const b of final.metricBtns) {
    b.click();
    assert.doesNotMatch(final.el("bars").innerHTML,/NaN|undefined|Infinity/);
    assert.match(final.el("bars").innerHTML,/PID.*LQR.*MPC/);
  }
}
final.el("noise-study").click();
assert.equal(final.el("scene").value,"both");
for (const g of final.ctx.NoiseResults.groups) {
  final.el("view-"+g.id).click();
  assert.equal(final.el("scene").value,g.id);
  for (const k of methods) assert.ok(final.el("score-body").innerHTML.includes(g[k].success+" / "+g.n));
  for (const button of final.noiseBtns) {
    button.click();
    assert.doesNotMatch(final.el("bars").innerHTML,/NaN|undefined|Infinity/);
  }
}
final.el("view-both").click();
final.el("diagnose").click();
assert.match(final.el("score-body").innerHTML,/车速超限/);
for(const m of methods) {
  const group=final.ctx.NoiseResults.groups.find(g=>g.id==="both");
  assert.ok(final.el("score-body").innerHTML.includes(group[m].exceeded.v+" / 64"));
}
final.el("diagnose").click();
assert.match(final.el("score-body").innerHTML,/推力变化/);
const linked=boot("?policy=mpc&noise=both&window=tail&trace=vCm","#slide-3");
assert.equal(linked.el("noise-panel").hidden,false);
assert.equal(linked.el("tail").getAttribute("aria-pressed"),"true");
assert.equal(linked.el("both").getAttribute("aria-pressed"),"true");
assert.match(linked.el("summary").textContent,/超限/);
assert.match(linked.el("trace").innerHTML,/data-band/);
assert.equal(linked.el("trace").innerHTML.match(/<circle /g).length,8);
linked.traceBtns[3].click();
assert.doesNotMatch(linked.el("trace").innerHTML,/data-band/);
assert.equal(linked.el("band-key").hidden,true);
final.el("clean-study").click();
assert.match(final.el("sample-size").textContent,/640/);
console.log("控制环路、调参、噪声、回放、滚动预测与两批对照检查通过。");
