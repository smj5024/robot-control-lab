// Run from any directory: node animation-check.cjs animation.html [run-directory]
// Optional pairs: --reference-out reference.json --report-out alignment.json
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const crypto = require('node:crypto');
const assert = require('node:assert/strict');

const args = process.argv.slice(2);
const htmlPath = args.shift();
if (!htmlPath) throw Error('Usage: node animation-check.cjs animation.html [run-directory] [--reference-out path] [--report-out path]');
const runDir = args[0] && !args[0].startsWith('--') ? args.shift() : null;
const options = {};
while (args.length) {
  const key = args.shift();
  assert(['--reference-out', '--report-out'].includes(key) && args.length, 'invalid output option');
  options[key] = args.shift();
}

const bytes = fs.readFileSync(htmlPath);
const html = bytes.toString('utf8');
const src = html.match(/<script>([\s\S]*?)<\/script>/)[1];
const sha = crypto.createHash('sha256').update(bytes).digest('hex');
function extract(begin, end) {
  const first = src.indexOf(begin), last = src.indexOf(end, first + begin.length);
  assert(first >= 0 && last > first, 'source block not found: ' + begin);
  return src.slice(first, last);
}
function defaultValue(name) {
  const tag = html.match(new RegExp('<input[^>]*id="cp-' + name + '"[^>]*>'))[0];
  return Number(tag.match(/\bvalue="([^"]+)"/)[1]);
}
const weights = [defaultValue('q'), defaultValue('r')];
const source = [
  extract('// Teaching coordinates:', '  const root = document.'),
  extract('  const rad =', '  const inputs ='),
  extract('  function stopReason()', '  function buildTrack()'),
  extract('  function tick(now)', '  function rewind()'),
].join('\n');

// These hooks observe the actual animation loop. The control law, nonlinear plant,
// clock, termination tests and ZOH cadence above all execute unchanged from HTML.
const harness = [
  'let state = defaultState.slice(); state[2] = startDeg * rad;',
  'let steps = 0, running = true, frame = 0, clock = null, carry = 0, held;',
  'const gain = designLqr(...weights);',
  'const requestAnimationFrame = () => 0;',
  'const pause = () => { running = false; };',
  'const draw = () => {}, save = () => {};',
  'const originalAdvance = advance, originalControl = control;',
  'control = (x, k) => {',
  '  const u = originalControl(x, k); captureAction(steps, x, u); return u;',
  '};',
  'advance = (x, u, dt) => {',
  '  const next = originalAdvance(x, u, dt); captureSubstep(steps + 1, next, dt); return next;',
  '};',
  'for (let ms = 0; running && ms <= 20000; ms += 5) tick(ms);',
  'if (running) throw Error("animation did not stop");',
  '({gain, stepSize, lastStep, controlEvery, steps, stop:stopReason()})',
].join('\n');
const physicalKeys = ['x','v','theta','omega'];
const stateValues = state => Object.fromEntries(physicalKeys.map((name,i) => [name,state[i]]));
const angleList = [5,15,30,45];
const radians = Math.PI / 180;
const stable = ([x,v,theta,omega]) => Math.abs(x) <= .02 && Math.abs(v) <= .05
  && Math.abs(theta) <= radians && Math.abs(omega) <= 5*radians;
function reference(startDeg) {
  const trace = [];
  let dwell = 0, saturations = 0, peakX = 0, peakAngle = startDeg * radians;
  const hooks = {
    startDeg, weights,
    captureAction(step, state, action) {
      if (Math.abs(action.request) > 10) saturations++;
      trace.push({physical_step:step, observation:stateValues(state),
        requested_action:action.request, applied_action:action.force});
    },
    captureSubstep(step,state,dt) {
      dwell = stable(state) ? dwell + 1 : 0;
      peakX = Math.max(peakX, Math.abs(state[0]));
      peakAngle = Math.max(peakAngle, Math.abs(state[2]));
      trace[trace.length-1].state_after = {...stateValues(state), time_s:step*dt, stable_dwell_s:dwell*dt};
    }
  };
  const meta = vm.runInNewContext(source + '\n' + harness, hooks, {timeout:8000});
  const final = trace.at(-1).state_after;
  const cause = {'小车超出 ±2.4 m':'cart_out_of_bounds', '摆杆超过 ±90°':'pole_out_of_bounds',
    '6 秒演示结束':dwell >= 375 ? 'stable_at_horizon' : 'step_limit'}[meta.stop];
  assert(cause, 'unsupported animation stop reason: '+meta.stop);
  const status = cause === 'stable_at_horizon' ? 'success' : cause === 'step_limit' ? 'timeout' : 'failure';
  return {start_deg:startDeg,trace,meta,expected:{status,reason:cause,saturated_control_steps:saturations,
    duration_s:final.time_s,final_state:final,control_steps:trace.length,physical_steps:meta.steps,
    initial_request_n:trace[0].requested_action,initial_force_n:trace[0].applied_action,
    peak_abs_position_m:peakX,peak_abs_angle_deg:peakAngle/radians}};
}
const ref = angleList.map(reference);
const std = {physical_state:1e-9,force:1e-9,time:1e-12};
const common = {animation_sha256:sha,q_angle:weights[0],r_force:weights[1],gain:Array.from(ref[0].meta.gain),
  physics_dt:ref[0].meta.stepSize,substeps_per_control:ref[0].meta.controlEvery,horizon_substeps:ref[0].meta.lastStep,
  dwell_scoring:{max_x_m:.02,max_v_m_s:.05,max_theta_deg:1,max_omega_deg_s:5,required_substeps:375},
  absolute_tolerances:std};
if (options['--reference-out']) fs.writeFileSync(options['--reference-out'],JSON.stringify({ ...common,
  cases:ref.map(e=>({angle_deg:e.start_deg,...e.expected,trace:e.trace}))},null,2)+'\n');
const report = {...common, mode:runDir?'python-replay':'reference',cases:[],passed:true,errors:[]};
function check(ok, message) {
  if (!ok) {report.passed=false; if(report.errors.length<30) report.errors.push(message);}
}
const episodeBytes = runDir ? fs.readFileSync(path.join(runDir,'episodes.jsonl')) : null;
if (runDir) {
  report.episodes_sha256 = crypto.createHash('sha256').update(episodeBytes).digest('hex');
  report.checker_sha256 = crypto.createHash('sha256').update(fs.readFileSync(__filename)).digest('hex');
}
const rows = runDir ? episodeBytes.toString('utf8').trim().split(/\r?\n/).map(line=>JSON.parse(line)) : [];
if (runDir) check(rows.length===angleList.length,'expected exactly four episodes, got '+rows.length);
for (const item of ref) {
  const summary = {angle_deg:item.start_deg,...item.expected};
  report.cases.push(summary);
  if (!runDir) continue;
  const matches = rows.filter(row => Math.abs(row.initial_state.theta/radians - item.start_deg)<1e-9);
  check(matches.length===1, item.start_deg+'°: expected one episode, got '+matches.length);
  if (matches.length!==1) continue;
  const actual = matches[0], max = {}, expected = item.trace;
  const prefix = item.start_deg+'° ';
  function near(field, found, want, tolerance, where) {
    const delta = typeof found==="number" && Number.isFinite(found) ? Math.abs(found-want) : Infinity;
    if (Number.isFinite(delta)) max[field] = Math.max(max[field] || 0,delta);
    check(delta <= tolerance,prefix+where+' '+field+': actual='+String(found)+' expected='+want+' abs_error='+delta);
  }
  for (const key of physicalKeys) near('state.'+key,actual.initial_state[key],expected[0].observation[key],std.physical_state,'initial');
  near('time_s',actual.initial_state.time_s,0,std.time,'initial');
  near('stable_dwell_s',actual.initial_state.stable_dwell_s,0,std.time,'initial');
  near('dt',actual.dt,item.meta.stepSize*item.meta.controlEvery,std.time,'episode');
  check(JSON.stringify(actual.action_limits)===JSON.stringify([-10,10]),prefix+'action limits');
  check(actual.status===item.expected.status && actual.reason===item.expected.reason,prefix+'status/reason '+actual.status+' '+actual.reason);
  check(Array.isArray(actual.trace)&&actual.trace.length===expected.length,prefix+'trace length');
  let saturated = 0, mismatchedSaturations = 0;
  for (const [i,row] of (actual.trace||[]).entries()) {
    if (i >= expected.length) continue;
    const refRow = expected[i], loc = 'step '+i;
    check(row.step===i,prefix+loc+' step index');
    near('requested_action',row.requested_action,refRow.requested_action,std.force,loc);
    near('applied_action',row.applied_action,refRow.applied_action,std.force,loc);
    const sat = Math.abs(row.requested_action)>10;
    if (sat) saturated++;
    if (sat !== (Math.abs(refRow.requested_action)>10)) mismatchedSaturations++;
    check(row.state_after && row.observation, prefix+loc+' missing observation/state');
    if (!row.state_after || !row.observation) continue;
    for (const key of physicalKeys) {
      near('observation.'+key,row.observation[key],refRow.observation[key],std.physical_state,loc);
      near('state.'+key,row.state_after[key],refRow.state_after[key],std.physical_state,loc);
    }
    for (const key of ['time_s','stable_dwell_s']) near(key,row.state_after[key],refRow.state_after[key],std.time,loc);
  }
  check(saturated===item.expected.saturated_control_steps && !mismatchedSaturations,prefix+'saturation events');
  summary.python_saturated_control_steps=saturated;
  summary.checked_control_steps=actual.trace.length;
  summary.max_abs_errors=max;
}
if (runDir) {
  report.total_checked_control_steps = report.cases.reduce((n,c)=>n+(c.checked_control_steps||0),0);
  report.max_abs_errors = {};
  for (const c of report.cases) {
    for (const [field,value] of Object.entries(c.max_abs_errors||{})) {
      report.max_abs_errors[field] = Math.max(value,report.max_abs_errors[field]||0);
    }
  }
}
const result=JSON.stringify(report,null,2)+'\n';
if(options['--report-out']) fs.writeFileSync(options['--report-out'],result);
process.stdout.write(result);
if(!report.passed) process.exitCode=1;
