// 灵伴 · 倒立摆演示。反馈使用估计状态，显示、评分与越界判断使用真值。
(function () {
  "use strict";

  const HZ = 15;
  const STEPS = 6 * HZ;
  const SUBSTEPS = 50;
  const DT = 1 / (HZ * SUBSTEPS);
  const RAD = Math.PI / 180;
  const LIMITS = [0.02, 0.05, RAD, 5 * RAD];

  // 来自 configs/servo-v1.json 中的 PID 2 和 LQR 8，离线打开页面无需请求数据。
  const defaults = Object.freeze({
    pid: Object.freeze({
      position_kp: 0.14944305429878665,
      position_ki: 0.00019999999999999985,
      position_kd: 0.15466791387705475,
      angle_kp: 51.88333584009208,
      angle_kd: 12.481400050017122,
      tilt_limit_rad: 0.20943951023931956,
    }),
    lqr: Object.freeze({
      q_position: 1.0201144162241174,
      q_velocity: 0.0004982930604553699,
      q_angle: 2.9793374614093824,
      q_omega: 4.9829306045537e-5,
      r_force: 0.004982930604553698,
    }),
  });

  /** 返回两个四维实数数组的内积。 */
  function dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  }

  /** 截取到 [-limit, limit]，单位与输入相同。 */
  function clip(value, limit) {
    return Math.max(-limit, Math.min(limit, value));
  }

  // harness.servo_design.model() 的 1/15 s 零阶保持矩阵。固定标称模型，
  // 用 A 的列向量与 B 在线重算增益，避免为调参界面引入矩阵运算依赖。
  const A_COLS = [
    [1, 0, 0, 0],
    [1 / HZ, 1, 0, 0],
    [-0.00160282822948035, -0.048365470151845336, 1.0352622210485678,
      1.0640403433405972],
    [-3.553536831425211e-5, -0.0016028282294803498, 0.0674484447695802,
      1.0352622210485678],
  ];
  const B = [0.0021688873847178227, 0.06509265338452493,
    -0.003271078019347652, -0.09870504112621496];

  /** 按四项正状态权重及力权重迭代离散 Riccati 方程，返回状态到推力的函数。 */
  function lqr(p) {
    const q = [p.q_position, p.q_velocity, p.q_angle, p.q_omega];
    let P = q.map((v, i) => q.map((_, j) => i === j ? v : 0));
    // 位置权重 0.01、速度权重 10 时收敛较慢，边界组合实测最多需要约 5550 步。
    for (let n = 0; n < 8000; n++) {
      const pb = P.map(row => dot(row, B));
      const cost = p.r_force + dot(B, pb);
      const cross = A_COLS.map(col => dot(col, pb));
      const gain = cross.map(x => x / cost);
      let change = 0;
      let scale = 1;
      // 利用 P 的对称性只算上三角，同时填入两侧，避免浮点误差累积。
      const next = [[], [], [], []];
      for (let i = 0; i < 4; i++) {
        const pa = P.map(row => dot(row, A_COLS[i]));
        for (let j = i; j < 4; j++) {
          const value = dot(A_COLS[j], pa) - cross[i] * gain[j] + (i === j ? q[i] : 0);
          next[i][j] = next[j][i] = value;
          change = Math.max(change, Math.abs(value - P[i][j]));
          scale = Math.max(scale, Math.abs(value));
        }
      }
      if (change < 1e-14 * scale) return state => -dot(gain, state);
      P = next;
    }
    throw new RangeError("当前权重下 LQR 迭代未收敛");
  }

  /** 每回合新建串级控制器。位置环输出目标倾角（rad），角度环输出推力（N）。 */
  function pid(p) {
    let integral = 0;
    return ([x, v, theta, omega]) => {
      const base = -p.position_kp * x - p.position_kd * v;
      const next = integral - x / HZ;
      const tilt = base + p.position_ki * next;
      const increment = -p.position_ki * x / HZ;
      const force = target =>
        p.angle_kp * (theta - clip(target, p.tilt_limit_rad)) + p.angle_kd * omega;
      const request = force(tilt);
      // 与 Python PID 相同，抗积分饱和阈值固定为 10 N。额外执行器限幅在下游。
      if ((Math.abs(tilt) > p.tilt_limit_rad && tilt * increment > 0) ||
          (Math.abs(request) > 10 && request * increment < 0)) {
        return force(base + p.position_ki * integral);
      }
      if (p.position_ki) integral = next;
      return request;
    };
  }

  // 直立为零，杆向右倾为正；质量单位 kg，半杆长 m，重力加速度 m/s²。
  const POLE = 0.1;
  const MASS = 1 + POLE;
  const HALF = 0.5;
  const MOMENT = POLE * HALF;
  const INERTIA = 4 * POLE * HALF ** 2 / 3;
  const G = 9.8;

  /** 输入 [x, v, θ, ω]（国际单位制）与水平合力（N），返回四维导数。 */
  function motion([, v, theta, omega], force) {
    const sine = Math.sin(theta);
    const cross = MOMENT * Math.cos(theta);
    const det = MASS * INERTIA - cross ** 2;
    const horizontal = force + MOMENT * sine * omega ** 2;
    const torque = MOMENT * G * sine;
    return [v, (INERTIA * horizontal - cross * torque) / det,
      omega, (MASS * torque - cross * horizontal) / det];
  }

  /** 从当前四维状态出发，以恒力 force（N）积分 dt 秒，返回新状态。 */
  function rk4(state, force, dt) {
    const offset = (k, h) => state.map((x, i) => x + h * k[i]);
    const a = motion(state, force);
    const b = motion(offset(a, dt / 2), force);
    const c = motion(offset(b, dt / 2), force);
    const d = motion(offset(c, dt), force);
    return state.map((x, i) => x + dt * (a[i] + 2 * b[i] + 2 * c[i] + d[i]) / 6);
  }

  /** 越过 2.4 m 或偏离直立超过 90° 即停止。 */
  function failed(state) {
    return Math.abs(state[0]) > 2.4 || Math.abs(state[2]) > Math.PI / 2;
  }

  /** 以 750 Hz 推进至给定物理步，遇到越界保留首次失败真值。 */
  function advance(state, force, steps) {
    for (let i = 0; i < steps; i++) {
      state = rk4(state, force, DT);
      if (failed(state)) break;
    }
    return state;
  }

  // 与 robot_control_lab.observer.CartObserver 的稳态增益与测量标准差一致。
  const SIGMA = [0.0072, 0.015, 0.0015 * Math.PI, 0.03];
  const CORRECTION = [
    [0.11062974708131644, 0.029134467154784262, -0.0019164086630387898,
      -7.567611656365833e-5],
    [0.12645168035930673, 0.1065712298111004, -0.03167224866496884,
      -0.002319600210511961],
    [-0.0008209286187071793, -0.0031259256481617286, 0.3000484091787014,
      0.030506350069427653],
    [-0.0013138214681190671, -0.009278400842047837, 1.2363757990567685,
      0.18484233298929426],
  ];

  /** 用上拍估计、实际电机力及本拍测量生成估计，不向观测器透露外力。 */
  function observe(previous, motor, measurement) {
    const prior = rk4(previous, motor, 1 / HZ);
    const diff = measurement.map((value, i) => value - prior[i]);
    if (diff.some((value, i) => Math.abs(value) > 4 * SIGMA[i])) return measurement;
    return prior.map((x, i) => x + dot(CORRECTION[i], diff));
  }

  /** 返回 t 秒处的轨迹帧。力按当前拍保持，角度同时提供弧度和度数。 */
  function frame(t, state, force, pulse) {
    const [x, v, theta, omega] = state;
    const stable = state.every((value, i) => Math.abs(value) <= LIMITS[i]);
    return { t, x, v, theta, omega, angleDeg: theta / RAD, force, pulse, stable };
  }

  /** 根据方法名及其可选参数覆盖，创建每回合独立的控制器。 */
  function controller(method, params) {
    if (!["pid", "lqr"].includes(method)) throw new RangeError("未知控制器");
    const allowed = defaults[method];
    const p = { ...allowed, ...params };
    for (const [key, value] of Object.entries(p)) {
      const positive = method === "lqr" || ["tilt_limit_rad", "angle_kp"].includes(key);
      if (!Object.hasOwn(allowed, key) || !Number.isFinite(value) ||
          value < 0 || (positive && !value)) {
        throw new RangeError("控制器参数无效：" + key);
      }
    }
    return method === "lqr" ? lqr(p) : pid(p);
  }

  /** 输入初始角度（度）、限幅与外力（N）、扰动开始秒数和控制参数，返回轨迹及指标。 */
  function run({
    method = "lqr", params = {}, angleDeg = 10, forceLimit = 10,
    pulseN = 0, pulseAt = 2,
  } = {}) {
    if (![angleDeg, forceLimit, pulseN, pulseAt].every(Number.isFinite) ||
        Math.abs(angleDeg) > 90 || forceLimit < 0 || pulseAt < 0) {
      throw new RangeError("初始角度、外力或执行器设置无效");
    }
    const act = controller(method, params);
    const start = Math.round(pulseAt * HZ);
    let state = [0, 0, angleDeg * RAD, 0];
    let estimate = state;
    let lastOut = 0;
    let effort = 0;
    let peakForce = 0;
    let angleSq = 0;
    const frames = [];
    for (let i = 0; i < STEPS; i++) {
      const force = clip(act(estimate), forceLimit);
      const pulse = i >= start && i < start + 4 ? pulseN : 0;
      frames.push(frame(i / HZ, state, force, pulse));
      // 外力在限幅之后叠加，控制开销只计电机实际推力。
      state = advance(state, force + pulse, SUBSTEPS);
      estimate = observe(estimate, force, state);
      effort += force ** 2;
      peakForce = Math.max(peakForce, Math.abs(force));
      angleSq += state[2] ** 2;
      if (!state.every((v, j) => Math.abs(v) <= LIMITS[j])) lastOut = i + 1;
      if (failed(state)) break;
    }
    const n = frames.length;
    const last = frames[n - 1];
    const duration = n / HZ;
    frames.push(frame(duration, state, last.force, last.pulse));
    // 必须在截止时刻连续 8 个控制采样点满足全部四个稳定条件。
    const settling = n - lastOut >= 8 ? lastOut / HZ : null;
    const status = failed(state) ? "failure" : settling === null ? "timeout" : "success";
    return {
      frames, status, duration, settling, effort: effort / HZ, peakForce,
      rmseDeg: Math.sqrt(angleSq / n) / RAD,
    };
  }

  /** 在给定秒数获取物理动画帧，越界回合停在自身末帧，避免补造后续运动。 */
  function sample(result, seconds) {
    const { frames, duration } = result;
    if (!Number.isFinite(seconds)) throw new RangeError("播放时间必须是有限数");
    if (seconds <= 0) return frames[0];
    if (seconds >= duration) return frames[frames.length - 1];
    const i = Math.floor(seconds * HZ + 1e-12);
    const start = frames[i];
    const steps = Math.floor((seconds - start.t) / DT + 1e-10);
    if (steps <= 0) return start;
    const { x, v, theta, omega, force, pulse } = start;
    const state = advance([x, v, theta, omega], force + pulse, steps);
    return frame(start.t + steps * DT, state, force, pulse);
  }

  const api = Object.freeze({ defaults, run, sample });
  if (typeof module === "object" && module.exports) module.exports = api;
  else globalThis.LabSim = api;
})();
