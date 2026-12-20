// 灵伴 · 倒立摆演示。反馈使用估计状态，显示、评分与越界判断使用真值。
(function () {
  "use strict";

  const HZ = 15;
  const STEPS = 6 * HZ;
  const SUBSTEPS = 50;
  const DT = 1 / (HZ * SUBSTEPS);
  const STEP_DT = 1 / HZ;
  const RAD = Math.PI / 180;
  const LIMITS = [0.02, 0.05, RAD, 5 * RAD];
  // 与 robot_control_lab.models.cartpole.CartPole.states 的通道量程严格一致。
  const RANGES = Object.freeze([4.8, 10, Math.PI, 20]);
  const EYE4 = [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ];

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

  // 锁定实验冻结参数：LQR 8（servo-v1）、q22（kalman-qr-v1）、a12（innovation-v1）、g13（jitter-v1）。
  const frozen = Object.freeze({
    lqr8: Object.freeze({
      gain: Object.freeze([
        -8.955110165503008,
        -9.062317797856604,
        -55.6955295478866,
        -13.787849355962873,
      ]),
      weights: defaults.lqr,
    }),
    q22: Object.freeze({
      acceleration: 0.003,
      angular: 0.009,
      force: 0.035,
      velocity_ratio: 0.44028775152185456,
      angle_ratio: 0.40181948587021554,
      omega_ratio: 0.4,
    }),
    a12: Object.freeze({
      quiet_force: 0.005,
      arrival: 0.001,
      persistence: 0.65,
      shock_std: 2.0,
    }),
    g13: Object.freeze({
      attenuation: 0.12,
      speed: 0.044,
      margin: 0.32,
      preview: false,
    }),
    ranges: RANGES,
    noiseLevels: Object.freeze([0, 0.001, 0.0015, 0.002]),
    demoSeeds: Object.freeze([20261225, 20261257, 20261229]),
    demo: Object.freeze({
      variant: "g13",
      angleDeg: 10,
      forceLimit: 10,
      noise: 0.0015,
      pulseN: 0,
      pulseAt: 2,
      seed: 20261225,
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
    const base = frame(start.t + steps * DT, state, force, pulse);
    if (!Object.hasOwn(start, "rawForce")) return base;
    return {
      ...base,
      vCm: state[1] * 100,
      rawForce: start.rawForce,
      requestedForce: start.requestedForce,
      guardDelta: start.guardDelta,
      shockProb: start.shockProb,
      modified: start.modified,
      forecastCm: start.forecastCm,
      estimate: start.estimate,
      measurement: start.measurement,
    };
  }

  // 按行排布的 4×4 标称离散转移矩阵 A，与 robot_control_lab.cart_filters.CartKalman 一致。
  const A_ROWS = Array.from({ length: 4 }, (_, i) =>
    Array.from({ length: 4 }, (_, j) => A_COLS[j][i]),
  );

  /** 返回 4×4 矩阵与四维向量的乘积。 */
  function matVec(m, v) {
    return [dot(m[0], v), dot(m[1], v), dot(m[2], v), dot(m[3], v)];
  }

  /** 返回两个 4×4 矩阵的乘积 A @ B。 */
  function matMul(a, b) {
    const out = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] +
          a[i][2] * b[2][j] + a[i][3] * b[3][j];
      }
    }
    return out;
  }

  /** 返回 A @ B^T，用于协方差传播与 Joseph 形式更新。 */
  function matMulT(a, b) {
    const out = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) out[i][j] = dot(a[i], b[j]);
    }
    return out;
  }

  /** 返回 4×4 矩阵转置。 */
  function transpose4(m) {
    return Array.from({ length: 4 }, (_, i) =>
      Array.from({ length: 4 }, (_, j) => m[j][i]),
    );
  }

  /** 返回两个 4×4 矩阵之和。 */
  function addMat(a, b) {
    return a.map((row, i) => row.map((v, j) => v + b[i][j]));
  }

  /** 返回两个 4×4 矩阵之差。 */
  function subMat(a, b) {
    return a.map((row, i) => row.map((v, j) => v - b[i][j]));
  }

  /** 强制对称化 4×4 协方差矩阵，消除浮点微差。 */
  function sym4(m) {
    return Array.from({ length: 4 }, (_, i) =>
      Array.from({ length: 4 }, (_, j) => 0.5 * (m[i][j] + m[j][i])),
    );
  }

  /** 按列主元高斯消元求解 4×4 线性方程组 M @ X = RHS（RHS 可为向量或 4×k 矩阵）。 */
  function solve4(m, rhs, isMatrix) {
    const cols = isMatrix ? rhs[0].length : 1;
    const aug = m.map((row, i) =>
      row.concat(isMatrix ? rhs[i].slice() : [rhs[i]]),
    );
    for (let p = 0; p < 4; p++) {
      let best = p;
      let peak = Math.abs(aug[p][p]);
      for (let r = p + 1; r < 4; r++) {
        const val = Math.abs(aug[r][p]);
        if (val > peak) { peak = val; best = r; }
      }
      if (peak === 0) throw new RangeError("协方差矩阵奇异，无法求解卡尔曼增益");
      if (best !== p) [aug[p], aug[best]] = [aug[best], aug[p]];
      const diag = aug[p][p];
      for (let c = p; c < 4 + cols; c++) aug[p][c] /= diag;
      for (let r = 0; r < 4; r++) {
        if (r === p) continue;
        const factor = aug[r][p];
        if (factor === 0) continue;
        for (let c = p; c < 4 + cols; c++) aug[r][c] -= factor * aug[p][c];
      }
    }
    return isMatrix ? aug.map(row => row.slice(4)) : aug.map(row => row[4]);
  }

  /** 与 robot_control_lab.kalman_noise.CartNoise.matrices 完全一致地构造 Q、R。 */
  function cartNoiseMatrices(cfg) {
    const g0 = [0.5 * STEP_DT * STEP_DT, STEP_DT, 0, 0];
    const g1 = [0, 0, 0.5 * STEP_DT * STEP_DT, STEP_DT];
    const a2 = cfg.acceleration ** 2;
    const w2 = cfg.angular ** 2;
    const f2 = cfg.force ** 2;
    const q = Array.from({ length: 4 }, (_, i) =>
      Array.from({ length: 4 }, (_, j) =>
        g0[i] * g0[j] * a2 + g1[i] * g1[j] * w2 + f2 * B[i] * B[j],
      ),
    );
    const ratios = [1, cfg.velocity_ratio, cfg.angle_ratio, cfg.omega_ratio];
    const r = Array.from({ length: 4 }, (_, i) =>
      Array.from({ length: 4 }, (_, j) =>
        i === j ? (SIGMA[i] * ratios[i]) ** 2 : 0,
      ),
    );
    return { q, r };
  }

  /** 固定协方差线性卡尔曼滤波（对应 TunedKalman，含 q22）。首拍直接使用测量、P0=R。 */
  function createTunedKalman(noiseCfg) {
    const { q, r } = cartNoiseMatrices(noiseCfg);
    let state = null;
    let cov = r.map(row => row.slice());
    return {
      get probability() { return 0; },
      get prior() { return null; },
      update(measurement, action) {
        if (state === null) {
          if (action !== null) throw new RangeError("首拍还没有上拍推力");
          state = measurement.slice();
          cov = r.map(row => row.slice());
          return state.slice();
        }
        if (action === null) throw new RangeError("预测需要上拍实际施加的推力");
        const pred = matVec(A_ROWS, state).map((v, i) => v + B[i] * action);
        const priorP = addMat(matMulT(matMul(A_ROWS, cov), A_ROWS), q);
        const sMat = addMat(priorP, r);
        const gain = transpose4(solve4(transpose4(sMat), transpose4(priorP), true));
        const innov = measurement.map((v, i) => v - pred[i]);
        const corr = matVec(gain, innov).map((v, i) => pred[i] + v);
        const res = subMat(EYE4, gain);
        const post = addMat(matMulT(matMul(res, priorP), res), matMulT(matMul(gain, r), gain));
        state = corr;
        cov = sym4(post);
        return state.slice();
      },
    };
  }

  /** 双模式新息自适应卡尔曼滤波（对应 InnovationKalman + FeedbackEstimate，含 a12）。 */
  function createInnovationKalman(cfg) {
    const quietCfg = {
      acceleration: 0.003,
      angular: 0.009,
      force: cfg.quiet_force,
      velocity_ratio: 1,
      angle_ratio: 1,
      omega_ratio: 1,
    };
    const { q, r } = cartNoiseMatrices(quietCfg);
    let state = null;
    let cov = r.map(row => row.slice());
    let prior = null;
    let probability = 0;
    let zScore = 0;
    return {
      get probability() { return probability; },
      get z() { return zScore; },
      get prior() { return prior; },
      update(measurement, action) {
        if (state === null) {
          if (action !== null) throw new RangeError("首拍还没有上拍推力");
          prior = null;
          state = measurement.slice();
          cov = r.map(row => row.slice());
          probability = 0;
          zScore = 0;
          return state.slice();
        }
        if (action === null) throw new RangeError("预测需要上拍实加力");
        // 先用上拍后验与上拍限幅后实加力计算预测 prior，再更新状态，不泄露真值与外力。
        const pred = matVec(A_ROWS, state).map((v, i) => v + B[i] * action);
        prior = pred.slice();
        const priorP = addMat(matMulT(matMul(A_ROWS, cov), A_ROWS), q);
        const innov = measurement.map((v, i) => v - pred[i]);
        const s0 = addMat(priorP, r);
        const weighted = solve4(s0, B, false);
        const s = dot(B, weighted);
        const t = dot(innov, weighted);
        zScore = t / Math.sqrt(s);

        const predP = (1 - probability) * cfg.arrival + probability * cfg.persistence;
        const vShock = cfg.shock_std ** 2;
        const m = vShock / (1 + vShock * s);
        const odds = Math.log(predP) - Math.log1p(-predP) +
          0.5 * (m * t * t - Math.log1p(vShock * s));
        const w = Math.exp(-Math.abs(odds));
        const p = (odds >= 0 ? 1 : w) / (1 + w);

        // 平静分支 Joseph 形式更新，再用秩一后验差值与均值分歧合并受扰分支。
        const gain = transpose4(solve4(transpose4(s0), transpose4(priorP), true));
        const quiet = matVec(gain, innov).map((v, i) => pred[i] + v);
        const res = subMat(EYE4, gain);
        const quietCov = sym4(
          addMat(matMulT(matMul(res, priorP), res), matMulT(matMul(gain, r), gain)),
        );
        const direction = matVec(r, weighted);
        const shift = m * t;
        state = quiet.map((v, i) => v + p * shift * direction[i]);
        const spread = p * m + p * (1 - p) * shift * shift;
        cov = quietCov.map((row, i) =>
          row.map((val, j) => val + spread * direction[i] * direction[j]),
        );
        probability = p;
        return state.slice();
      },
    };
  }

  /** 原稳态观测器 CartObserver（与 robot_control_lab.observer.CartObserver 一致）。 */
  function createCurrentObserver() {
    let state = null;
    return {
      get probability() { return 0; },
      get prior() { return null; },
      update(measurement, action) {
        if (state === null) {
          state = measurement.slice();
          return state.slice();
        }
        state = observe(state, action, measurement);
        return state.slice();
      },
    };
  }

  /** 四拍标称回稳预测检查，对应 SpeedGuard._room。只用标称线性模型，不读取真值。 */
  function hasRecoveryRoom(state, force, gain) {
    let predicted = matVec(A_ROWS, state).map((v, i) => v + B[i] * force);
    for (let k = 0; k < 4; k++) {
      const cmd = -dot(gain, predicted);
      predicted = matVec(A_ROWS, predicted).map((v, i) => v + B[i] * cmd);
      if (Math.abs(predicted[1]) >= 0.07 || Math.abs(predicted[2]) >= 0.018) return false;
    }
    return true;
  }

  /** 推力修正器（对应 robot_control_lab.speed_guard.SpeedGuard，锁定 LQR 8 增益）。 */
  function actWithGuard(observation, observer, cfg) {
    const gain = frozen.lqr8.gain;
    const raw = -dot(gain, observation);
    const b = B[1];
    const forecast = dot(A_ROWS[1], observation) + b * raw;
    const delta = observer.prior === null ? 0 : raw - (-dot(gain, observer.prior));
    const [x, v, theta, omega] = observation;
    if (
      observer.prior === null ||
      observer.probability >= 0.1 ||
      Math.abs(raw) >= 0.8 ||
      Math.abs(x) >= 0.04 ||
      Math.abs(v) >= 0.07 ||
      Math.abs(theta) >= 0.018 ||
      Math.abs(omega) >= 0.08
    ) {
      return { request: raw, raw, delta, forecast, modified: false };
    }
    let change = -cfg.attenuation * delta;
    const predicted = forecast + b * change;
    if (cfg.margin && Math.abs(predicted) > cfg.speed && Math.abs(predicted) > Math.abs(v)) {
      const clipped = clip(predicted, cfg.speed);
      change += (clipped - predicted) / b;
      if (Math.abs(change) > cfg.margin) {
        return { request: raw, raw, delta, forecast, modified: false };
      }
      if (cfg.preview && !hasRecoveryRoom(observation, raw + change, gain)) {
        return { request: raw, raw, delta, forecast, modified: false };
      }
    }
    const request = raw + change;
    return { request, raw, delta, forecast, modified: Math.abs(change) > 1e-12 };
  }

  /** 确定性 32 位伪随机数发生器（Mulberry32），仅用于前端可复现教学噪声演示。 */
  function mulberry32(seed) {
    let s = seed >>> 0;
    return () => {
      s = (s + 0x6d2b79f5) >>> 0;
      let t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  /** 生成可复现的逐拍四通道测量噪声序列（单位 SI），支持零噪声与全量程比例噪声。 */
  function noiseSequence({ seed = frozen.demo.seed, noise = 0.0015, steps = STEPS + 1 } = {}) {
    if (!Number.isInteger(seed) || !Number.isInteger(steps) || steps < 1) {
      throw new RangeError("噪声种子与步数须为有效整数");
    }
    if (!Number.isFinite(noise) || noise < 0 || noise > 0.05) {
      throw new RangeError("传感器噪声比例超出允许范围");
    }
    if (noise === 0) return Array.from({ length: steps }, () => [0, 0, 0, 0]);
    const rand = mulberry32(seed);
    const nextGauss = () => {
      const u1 = Math.max(1e-12, rand());
      const u2 = rand();
      const mag = Math.sqrt(-2 * Math.log(u1));
      const ang = 2 * Math.PI * u2;
      return [mag * Math.cos(ang), mag * Math.sin(ang)];
    };
    const table = [];
    for (let i = 0; i < steps; i++) {
      const [z0, z1] = nextGauss();
      const [z2, z3] = nextGauss();
      table.push([
        RANGES[0] * noise * z0,
        RANGES[1] * noise * z1,
        RANGES[2] * noise * z2,
        RANGES[3] * noise * z3,
      ]);
    }
    return table;
  }

  /** 校验外部注入的逐拍四通道测量噪声表，拒绝缺通道、长度不足或非有限数。 */
  function validateNoiseTable(noiseTable) {
    if (!Array.isArray(noiseTable) || noiseTable.length < STEPS + 1) {
      throw new RangeError("测量噪声序列长度不足");
    }
    return noiseTable.slice(0, STEPS + 1).map((row, idx) => {
      if (!Array.isArray(row) || row.length !== 4) {
        throw new RangeError("测量噪声通道数无效：第 " + idx + " 拍");
      }
      return row.map((v, j) => {
        if (typeof v !== "number" || !Number.isFinite(v)) {
          throw new RangeError("测量噪声含非有限值：第 " + idx + " 拍通道 " + j);
        }
        return v;
      });
    });
  }

  /** 固定 LQR 8 带噪闭环仿真：支持 g13（a12+g13）、a12、q22 与 current，严格因果。 */
  function runNoisy({
    variant = "g13",
    angleDeg = frozen.demo.angleDeg,
    forceLimit = 10,
    pulseN = 0,
    pulseAt = 2,
    noise = frozen.demo.noise,
    seed = frozen.demo.seed,
    noiseTable = null,
  } = {}) {
    if (!["g13", "a12", "q22", "current"].includes(variant)) {
      throw new RangeError("未知带噪方案：" + variant);
    }
    if (![angleDeg, forceLimit, pulseN, pulseAt].every(Number.isFinite) ||
        Math.abs(angleDeg) > 90 || forceLimit < 0 || pulseAt < 0) {
      throw new RangeError("初始角度、外力或执行器设置无效");
    }
    const table = noiseTable !== null
      ? validateNoiseTable(noiseTable)
      : noiseSequence({ seed, noise, steps: STEPS + 1 });

    const observer = variant === "q22"
      ? createTunedKalman(frozen.q22)
      : variant === "current"
        ? createCurrentObserver()
        : createInnovationKalman(frozen.a12);
    const useGuard = variant === "g13";
    const gain = frozen.lqr8.gain;
    const start = Math.round(pulseAt * HZ);
    const pulseEnd = pulseN !== 0 ? start + 4 : 0;

    let state = [0, 0, angleDeg * RAD, 0];
    let measurement = state.map((v, j) => v + table[0][j]);
    let estimate = observer.update(measurement, null);
    let lastOut = 0;
    let effort = 0;
    let peakForce = 0;
    let angleSq = 0;
    let guardSteps = 0;
    let recoveryS = null;
    let recoveryCount = 0;
    const frames = [];
    const appliedForces = [];
    const afterStates = [];

    for (let i = 0; i < STEPS; i++) {
      const action = useGuard
        ? actWithGuard(estimate, observer, frozen.g13)
        : {
          request: -dot(gain, estimate),
          raw: -dot(gain, estimate),
          delta: 0,
          forecast: dot(A_ROWS[1], estimate) + B[1] * (-dot(gain, estimate)),
          modified: false,
        };
      const applied = clip(action.request, forceLimit);
      const pulse = i >= start && i < start + 4 ? pulseN : 0;
      if (action.modified) guardSteps++;
      const base = frame(i / HZ, state, applied, pulse);
      // guardDelta 仅表示纯 g13 修正（requestedForce - rawForce），不混入下游电机限幅。
      frames.push({
        ...base,
        vCm: state[1] * 100,
        rawForce: action.raw,
        requestedForce: action.request,
        guardDelta: action.request - action.raw,
        shockProb: observer.probability,
        modified: action.modified,
        forecastCm: action.forecast * 100,
        estimate: estimate.slice(),
        measurement: measurement.slice(),
      });
      appliedForces.push(applied);

      // 物理真值受实加电机力与未知外力共同驱动；无论是否越界，均先采样并更新估计器再退出。
      state = advance(state, applied + pulse, SUBSTEPS);
      afterStates.push(state.slice());
      effort += applied ** 2;
      peakForce = Math.max(peakForce, Math.abs(applied));
      angleSq += state[2] ** 2;
      const isStable = state.every((val, j) => Math.abs(val) <= LIMITS[j]);
      if (!isStable) lastOut = i + 1;
      if (pulseEnd && i + 1 > pulseEnd && recoveryS === null) {
        recoveryCount = isStable ? recoveryCount + 1 : 0;
        if (recoveryCount >= 8) recoveryS = (i + 1 - pulseEnd) / HZ;
      }
      measurement = state.map((v, j) => v + table[i + 1][j]);
      estimate = observer.update(measurement, applied);
      if (failed(state)) break;
    }

    const n = frames.length;
    const last = frames[n - 1];
    const duration = n / HZ;
    frames.push({
      ...frame(duration, state, last.force, last.pulse),
      vCm: state[1] * 100,
      rawForce: last.rawForce,
      requestedForce: last.requestedForce,
      guardDelta: last.guardDelta,
      shockProb: observer.probability,
      modified: last.modified,
      forecastCm: last.forecastCm,
      estimate: estimate.slice(),
      measurement: measurement.slice(),
    });

    const settling = n - lastOut >= 8 ? lastOut / HZ : null;
    const status = failed(state) ? "failure" : settling === null ? "timeout" : "success";
    // 与 harness/estimation_score.terminal 一致：提前越界回合无末窗指标，均返回 null。
    let tailOutside = null;
    let tailOverspeed = null;
    let tailPeakSpeedCm = null;
    if (status !== "failure") {
      const tailStates = afterStates.slice(-8);
      tailOutside = [0, 1, 2, 3].map(j =>
        tailStates.some(s => Math.abs(s[j]) > LIMITS[j]),
      );
      tailOverspeed = tailOutside[1];
      tailPeakSpeedCm = Math.max(...tailStates.map(s => Math.abs(s[1]) * 100));
    }
    const forceDiffs = [];
    for (let i = 1; i < appliedForces.length; i++) {
      forceDiffs.push((appliedForces[i] - appliedForces[i - 1]) ** 2);
    }
    const tailDiffs = forceDiffs.slice(-30);
    const duN = tailDiffs.length
      ? Math.sqrt(tailDiffs.reduce((a, b) => a + b, 0) / tailDiffs.length)
      : 0;
    const tailSpeedWindow = afterStates.slice(-30);
    const speedRmsCm = tailSpeedWindow.length
      ? Math.sqrt(
        tailSpeedWindow.reduce((a, s) => a + s[1] ** 2, 0) / tailSpeedWindow.length,
      ) * 100
      : 0;
    let maxGuardDelta = 0;
    for (const f of frames) maxGuardDelta = Math.max(maxGuardDelta, Math.abs(f.guardDelta));

    return {
      variant,
      seed,
      noise,
      frames,
      noiseTable: table,
      status,
      duration,
      settling,
      recoveryS,
      effort: effort / HZ,
      peakForce,
      rmseDeg: Math.sqrt(angleSq / n) / RAD,
      tailPeakSpeedCm,
      tailOverspeed,
      tailOutside,
      duN,
      speedRmsCm,
      guardSteps,
      maxGuardDelta,
    };
  }

  /** 在相同初态与同一串可复现测量噪声下，同步对比 g13、a12 与 q22（固定 LQR 8）。 */
  function compareNoisy({
    angleDeg = frozen.demo.angleDeg,
    forceLimit = 10,
    pulseN = 0,
    pulseAt = 2,
    noise = frozen.demo.noise,
    seed = frozen.demo.seed,
    noiseTable = null,
  } = {}) {
    const table = noiseTable !== null
      ? validateNoiseTable(noiseTable)
      : noiseSequence({ seed, noise, steps: STEPS + 1 });
    const shared = { angleDeg, forceLimit, pulseN, pulseAt, noise, seed, noiseTable: table };
    return {
      seed,
      noise,
      noiseTable: table,
      g13: runNoisy({ ...shared, variant: "g13" }),
      a12: runNoisy({ ...shared, variant: "a12" }),
      q22: runNoisy({ ...shared, variant: "q22" }),
    };
  }

  const api = Object.freeze({
    defaults,
    frozen,
    run,
    sample,
    noiseSequence,
    runNoisy,
    compareNoisy,
  });
  if (typeof module === "object" && module.exports) module.exports = api;
  else globalThis.LabSim = api;
})();
