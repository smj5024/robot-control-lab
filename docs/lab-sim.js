// 倒立摆教学仿真。三种控制器共用可复现的传感器误差、电机扰动和非线性物理步进。
(function () {
  "use strict";

  const HZ = 15;
  const STEPS = 6 * HZ;
  const SUBSTEPS = 50;
  const DT = 1 / (HZ * SUBSTEPS);
  const RAD = Math.PI / 180;
  const LIMITS = [0.02, 0.05, RAD, 5 * RAD];
  // 起步、较大偏差与强扰动共用一组固定权重，历史结果文件不参与本次控制。
  const largeError = Object.freeze({
    q_position: 145, q_velocity: 4, q_angle: 590, q_omega: .1,
    r_force: 1, s_delta: 1.5,
  });

  // 来自 configs/servo-v1.json 中的 PID 2 和 LQR 8，离线打开页面无需请求数据。
  const defaults = Object.freeze({
    // mpc-kf75-v1 的近直立权重。预测步数对两个阶段同时生效。
    mpc: Object.freeze({
      q_position: 380, q_velocity: 50, q_angle: 2000, q_omega: .09,
      r_force: 1, s_delta: 3.05, horizon: 12,
    }),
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

  /** 按四项正状态权重及力权重迭代离散 Riccati 方程，返回终端代价 P 和反馈增益。 */
  function riccati(p) {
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
      if (change < 1e-14 * scale) return { P: next, gain };
      P = next;
    }
    throw new RangeError("当前权重下 LQR 迭代未收敛");
  }


  /** 对向量 a、b（相同长度实数组）求内积。 */
  function inner(a, b) {
    let sum = 0;
    for (let i = 0; i < a.length; i++) sum += a[i] * b[i];
    return sum;
  }

  /** 将对称正定代价 H 分解为 L Lᵀ，返回下三角 L。 */
  function cholesky(H) {
    const L = H.map(row => row.map(() => 0));
    for (let i = 0; i < H.length; i++) {
      for (let j = 0; j <= i; j++) {
        const d = H[i][j] - inner(L[i], L[j]);
        if (i === j && !(d > 0)) throw new RangeError("MPC 二次项不正定");
        L[i][j] = i === j ? Math.sqrt(d) : d / L[j][j];
      }
    }
    return L;
  }

  /** 前代求解 L x = b，返回同维向量 x。 */
  function forward(L, b) {
    const x = Array(b.length).fill(0);
    for (let i = 0; i < x.length; i++) x[i] = (b[i] - inner(L[i], x)) / L[i][i];
    return x;
  }

  /** 回代求解 Lᵀ x = b，返回同维向量 x。 */
  function backward(L, b) {
    const x = b.slice();
    for (let i = x.length - 1; i >= 0; i--) {
      x[i] /= L[i][i];
      for (let j = 0; j < i; j++) x[j] -= L[i][j] * x[i];
    }
    return x;
  }

  /** 用正交化对当前紧约束 G z = h 求最小范数点和对应乘子。 */
  function onFace(rows, bounds, active) {
    // 将紧约束行正交化为 G = L Q。两遍正交化避免长时域导致的精度损失。
    const basis = [];
    const L = [];
    for (const index of active) {
      const row = rows[index].slice();
      const factors = Array(active.length).fill(0);
      for (let pass = 0; pass < 2; pass++) {
        for (const [i, q] of basis.entries()) {
          const c = inner(row, q);
          factors[i] += c;
          for (let j = 0; j < row.length; j++) row[j] -= c * q[j];
        }
      }
      const d = Math.sqrt(inner(row, row));
      if (d < 1e-13) throw new RangeError("MPC 约束行相关");
      factors[basis.length] = d;
      basis.push(row.map(x => x / d));
      L.push(factors);
    }
    const coeff = forward(L, active.map(i => bounds[i]));
    const point = Array(rows[0].length).fill(0);
    for (const [i, q] of basis.entries()) {
      for (let j = 0; j < point.length; j++) point[j] += q[j] * coeff[i];
    }
    return { point, multipliers: backward(L, coeff.map(x => -x)) };
  }

  /** 在所有半空间 rows·z ≤ bounds 内求距离原点最近的向量，从可行点 z 启动。 */
  function project(rows, bounds, z) {
    const active = [];
    for (let step = 0; step < rows.length * 6; step++) {
      const { point, multipliers } = onFace(rows, bounds, active);
      // 从当前可行点走向该面上的最优点，遇到新的约束就停下来。
      let alpha = 1;
      let stop = -1;
      for (const [i, row] of rows.entries()) {
        const excess = inner(row, point) - bounds[i];
        if (excess <= 1e-9 || active.includes(i)) continue;
        const room = Math.max(0, bounds[i] - inner(row, z));
        const fraction = room / (room + excess);
        if (fraction < alpha) {
          stop = i;
          alpha = fraction;
        }
      }
      if (stop >= 0) {
        z = z.map((v, j) => v + alpha * (point[j] - v));
        active.push(stop);
        continue;
      }
      // 只有非负乘子才能证明已找到全局最优点，否则撤去相应约束。
      const low = Math.min(0, ...multipliers);
      if (low >= -1e-9) return point;
      active.splice(multipliers.indexOf(low), 1);
      z = point;
    }
    throw new RangeError("MPC 在迭代上限内未收敛");
  }

  /** 拼装离散预测和二次代价。每列依次对应未来 N 拍推力、当前四状态和上拍推力。 */
  function prediction(p) {
    const n = p.horizon;
    const m = n + 5;
    const terminal = riccati(p).P;
    const q = [p.q_position, p.q_velocity, p.q_angle, p.q_omega];
    const A = A_COLS.map((_, j) => A_COLS.map(col => col[j]));
    const H = Array.from({ length: n }, () => Array(m).fill(0));
    const unit = i => Array.from({ length: m }, (_, j) => Number(j === i));
    let X = A.map((_, j) => unit(n + j));
    let last = unit(n + 4);
    const limits = [];
    for (let k = 0; k < n; k++) {
      const u = unit(k);
      const delta = u.map((v, j) => v - last[j]);
      // x(k + 1) = A x(k) + B u(k)，预测器只知道标称模型和实测初值。
      X = A.map((row, i) => u.map((v, j) => row[0] * X[0][j] + row[1] * X[1][j]
        + row[2] * X[2][j] + row[3] * X[3][j] + B[i] * v));
      const weighted = k + 1 === n
        ? terminal.map(row => u.map((_, j) => dot(row, X.map(x => x[j]))))
        : X.map((x, i) => x.map(v => q[i] * v));
      for (let i = 0; i <= k; i++) {
        for (let j = 0; j < m; j++) {
          H[i][j] += p.r_force * u[i] * u[j] + p.s_delta * delta[i] * delta[j];
          for (let s = 0; s < 4; s++) H[i][j] += X[s][i] * weighted[s][j];
        }
      }
      limits.push({ u, delta, position: X[0] });
      last = u;
    }
    return {
      limits,
      L: cholesky(H.map(row => row.slice(0, n))),
      F: H.map(row => row.slice(n)),
    };
  }

  /** 生成独立 MPC。输入权重 p、限力 forceLimit（N）和相邻限差 slewLimit（N/拍）。 */
  function mpc(p, forceLimit, slewLimit) {
    const n = p.horizon;
    const { limits, L, F } = prediction(p);
    const penalty = Math.sqrt(50000);
    const rows = [];
    const constraints = [];
    // 令 z = Lᵀ (U − U₀)，目标等价于 ||z||²。位置超限按平方惩罚，
    // 每个预测时刻使用一个独立松弛量，真实非线性模型的越界检测仍是硬限制。
    /** 将系数数组 c 与标量上限 bound 展开成两行约束。step 非负时加入该拍松弛量。 */
    function append(c, bound, step = -1) {
      const row = forward(L, c.slice(0, n));
      const offset = c.slice(n);
      for (const sign of [1, -1]) {
        const normal = row.map(x => sign * x).concat(Array(n).fill(0));
        if (step >= 0) normal[n + step] = -1 / penalty;
        rows.push(normal);
      }
      constraints.push({ bound, row: c.slice(0, n), offset });
    }

    for (const [k, item] of limits.entries()) {
      append(item.u, forceLimit);
      if (slewLimit < 2 * forceLimit) append(item.delta, slewLimit);
      append(item.position, 2.4, k);
    }

    /** 由当前四状态 state 和上一拍实加力 previous（N）返回 N 拍推力数组。 */
    return (state, previous) => {
      const initial = [...state, previous];
      const u0 = backward(L, forward(L, F.map(row => -inner(row, initial))));
      const bounds = [];
      for (const { bound, row, offset } of constraints) {
        const value = inner(row, u0) + inner(offset, initial);
        bounds.push(bound - value, bound + value);
      }
      if (bounds.every(v => v >= 0)) return u0;
      // 每拍先构造一条满足真实电机关联限制的可行推力序列。
      let last = previous;
      const start = u0.map(force => {
        last = clip(last + clip(force - last, slewLimit), forceLimit);
        return last;
      });
      const diff = start.map((value, i) => value - u0[i]);
      const z = diff.map((_, i) => {
        let value = 0;
        for (let j = i; j < n; j++) value += L[j][i] * diff[j];
        return value;
      });
      const extended = start.concat(initial);
      for (const { position } of limits) {
        z.push(penalty * Math.max(0, Math.abs(inner(position, extended)) - 2.4));
      }
      const optimum = project(rows, bounds, z);
      const correction = backward(L, optimum.slice(0, n));
      return u0.map((u, i) => u + correction[i]);
    };
  }

  /** 每回合新建串级控制器。位置环输出目标倾角（rad），角度环输出推力（N）。 */
  function pid(p) {
    let integral = 0;
    /** 用车位、车速、摆角和角速度（SI 制）计算本拍推力（N）。 */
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
  function advance(state, force, steps, sampleBetween = null) {
    for (let i = 0; i < steps; i++) {
      state = rk4(state, force, DT);
      if (failed(state)) break;
      // 75 Hz 额外采样落在真实物理子步上，末步留给下一个控制时刻。
      if (sampleBetween && (i+1)%10===0 && i+1<SUBSTEPS) sampleBetween(state);
    }
    return state;
  }

  /** 返回 t 秒处的轨迹帧。力按当前拍保持，角度同时提供弧度和度数。 */
  function frame(t, state, force, pulse) {
    const [x, v, theta, omega] = state;
    const stable = state.every((value, i) => Math.abs(value) <= LIMITS[i]);
    return { t, x, v, theta, omega, angleDeg: theta / RAD, force, pulse, stable };
  }

  /** 当前反馈在直立点附近、上拍实加力较小时，启用精细纠偏权重。 */
  function nearUpright(state, previous) {
    return Math.abs(state[0]) <= .06 && Math.abs(state[1]) <= .15 &&
      Math.abs(state[2]) <= 2 * RAD && Math.abs(state[3]) <= 10 * RAD &&
      Math.abs(previous) <= 1.2;
  }

  /** 根据方法名及其可选参数覆盖，创建每回合独立的控制器。 */
  function controller(method, params, forceLimit, slewLimit) {
    if (!["pid", "lqr", "mpc"].includes(method)) throw new RangeError("未知控制器");
    const allowed = defaults[method];
    const p = { ...allowed, ...params };
    for (const [key, value] of Object.entries(p)) {
      const positive = (method === "mpc" && key !== "s_delta") ||
        method === "lqr" || ["tilt_limit_rad", "angle_kp"].includes(key);
      if (!Object.hasOwn(allowed, key) || !Number.isFinite(value) ||
          value < 0 || (positive && !value)) {
        throw new RangeError("控制器参数无效：" + key);
      }
    }
    if (method === "mpc") {
      if (!Number.isInteger(p.horizon) || p.horizon < 6 || p.horizon > 18) {
        throw new RangeError("预测步数须为 6 至 18 之间的整数");
      }
      // 两组矩阵预先计算，每拍只解一次，切换时保留真实执行器回读。
      const outer = mpc({ ...largeError, horizon: p.horizon }, forceLimit, slewLimit);
      const inner = mpc(p, forceLimit, slewLimit);
      return (state, previous) => {
        const solve = nearUpright(state, previous) ? inner : outer;
        return solve(state, previous);
      };
    }
    if (method === "pid") return pid(p);
    const { gain } = riccati(p);
    return state => -dot(gain, state);
  }

  // 教学用标称标准差，测量顺序为车位、车速、杆角、角速度。内部使用 SI 制。
  const sensorSigma = Object.freeze([0.002, 0.01, 0.15 * RAD, RAD]);

  /** 用 32 位种子生成标准正态样本。每拍固定取五个值，不因关闭某通道改变其余噪声。 */
  function gaussian(seed) {
    // Mulberry32 取开区间均匀数，再用 Box–Muller 变换，避免 log(0)。
    function uniform() {
      seed = (seed + 0x6d2b79f5) >>> 0;
      let x = Math.imul(seed ^ (seed >>> 15), seed | 1);
      x ^= x + Math.imul(x ^ (x >>> 7), x | 61);
      return ((x ^ (x >>> 14)) >>> 0) / 4294967296 + 0.5 / 4294967296;
    }
    return () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
  }

  /** 根据传感器倍数构造本回合的四状态卡尔曼估计器。只接收本拍测量和上拍力。 */
  function cartKalman(scale, samples = 1) {
    // 开发组按未知外力恢复优先选定。电机实加力已回读，不重复计入过程方差。
    const forceStd = 0.08;
    const A = A_COLS.map((_,i) => A_COLS.map(col => col[i]));
    const matrix = fn => A.map((row,i) => row.map((_,j) => fn(i,j)));
    const R = matrix((i,j) => i===j ? (scale*sensorSigma[i])**2 : 0);
    // 五次采样的前端也只能用第一条测量启动，不能令初始方差过小。
    const singleR = matrix((i,j) => R[i][j]*samples);
    let P = singleR, state;

    // 以下矩阵均为 4×4。求线性方程时用三角回代，避免显式求逆。
    const transpose = m => matrix((i,j) => m[j][i]);
    const sandwich = (m,p) => {
      const cols = transpose(p);
      const mp = matrix((i,j) => dot(m[i],cols[j]));
      return matrix((i,j) => dot(mp[i],m[j]));
    };
    const factor = (p,noise) => cholesky(matrix((i,j) => p[i][j] + noise[i][j]));
    const solve = (l,v) => backward(l,forward(l,v));
    return (measurement,previous,latest) => {
      if (!state || scale===0) {
        state = measurement.slice();
        return state;
      }
      // 一拍非线性预测，协方差使用直立点的固定线性化。
      const prior = rk4(state,previous,1/HZ);
      const projected = sandwich(A,P);
      const predict = variance => matrix((i,j) => projected[i][j]+variance*B[i]*B[j]);
      let p = predict(forceStd**2);
      // 只试算沿推力方向的新息，不能在挑选测量时提前更新后验。
      const assess = (reading,noise) => {
        const residual = reading.map((z,i) => z-prior[i]);
        const L = factor(p,noise);
        const weights = solve(L,B);
        const score = dot(weights,residual), info = dot(weights,B);
        return { residual, L, score, info, hit: score**2 > 16*info };
      };
      let noise = R;
      let trial = assess(measurement,noise);
      if (samples===5 && trial.hit) {
        // 冲击期间，历史读数可能低估当前变化。用同一先验和单次测量方差重新判断。
        noise = singleR;
        trial = assess(latest,noise);
      }
      const { residual, score, info } = trial;
      let L = trial.L;
      if (trial.hit) {
        const extra = Math.max(0,(score/info)**2-1/info);
        p = predict(forceStd**2+extra);
        L = factor(p,noise);
      }
      const K = p.map(row => solve(L,row));
      state = prior.map((x,i) => x+dot(K[i],residual));
      const left = matrix((i,j) => Number(i===j)-K[i][j]);
      const model = sandwich(left,p), measured = sandwich(K,noise);
      P = matrix((i,j) => (model[i][j]+model[j][i]+measured[i][j]+measured[j][i])/2);
      return state;
    };
  }

  /** 输入初始角度（度）、执行器限制（N）、控制参数及噪声设置，返回真实轨迹和指标。
   * feedback 为 raw（测量）、kf（15 Hz）或 fast（75 Hz 测量，15 Hz 校正）。
   * noiseScale 是四个测量标准差的共同比例，motorSigma 是电机力误差标准差（N）。
   * seed 是无符号 32 位整数，每回合重置，三种控制器共享同一批样本。
   */
  function run({
    method = "lqr", params = {}, angleDeg = 10, forceLimit = 10,
    pulseN = 0, pulseAt = 2, slewLimit = 20,
    noiseScale = 0, motorSigma = 0, seed = 42, feedback = "raw",
  } = {}) {
    if (![angleDeg, forceLimit, pulseN, pulseAt, slewLimit].every(Number.isFinite) ||
        Math.abs(angleDeg) > 90 || forceLimit <= 0 || slewLimit <= 0 || pulseAt < 0) {
      throw new RangeError("初始角度、外力或执行器设置无效");
    }
    if (!Number.isInteger(seed) || seed < 0 || seed > 0xffffffff ||
        !Number.isFinite(noiseScale) || noiseScale < 0 ||
        !Number.isFinite(motorSigma) || motorSigma < 0) {
      throw new RangeError("噪声标准差须为非负有限数，种子须为 32 位无符号整数");
    }
    if (!["raw","kf","fast"].includes(feedback)) throw new RangeError("未知反馈方式");
    // 极小倍率下测量协方差近似奇异。保留测量误差，直接反馈本拍测量。
    const dense = feedback==="fast" && noiseScale>=minFilterScale;
    const count = dense ? 5 : 1;
    const estimateState = feedback!=="raw" && noiseScale>=minFilterScale
      ? cartKalman(noiseScale/Math.sqrt(count),count) : null;
    // 额外测量用独立随机流，保持每个控制时刻的测量与电机样本完全一致。
    const extra = gaussian((seed ^ 0xA511E9B3) >>> 0);
    const history = [];
    const sampleBetween = dense ? truth => {
      history.push(truth.map((x,j) => x+noiseScale*sensorSigma[j]*extra()));
      extra(); // 跳过第五路，电机只在控制拍更新。
    } : null;
    const normal = gaussian(seed);
    const act = controller(method, params, forceLimit, slewLimit);
    const start = Math.round(pulseAt * HZ);
    let state = [0, 0, angleDeg * RAD, 0];
    let previous = 0;
    let xSq = 0;
    let deltaSq = 0;
    const plans = [];
    let lastOut = 0;
    let effort = 0;
    let peakForce = 0;
    let angleSq = 0;
    const frames = [];
    for (let i = 0; i < STEPS; i++) {
      // 控制器只读带误差的测量与上拍电机回读。真值用于物理步进、动画和评分。
      const measurement = state.map((x, j) => x + noiseScale * sensorSigma[j] * normal());
      let aligned = measurement;
      if (dense && i>0) {
        if (history.length!==4) throw new RangeError("中间采样不完整");
        // 用已回读的力向前推到当前时刻，避免直接平均造成滞后。
        const batch = history.map((past,j) => rk4(past,previous,(4-j)/(5*HZ)));
        aligned = measurement.map((z,j) => batch.reduce((sum,x) => sum+x[j],z)/5);
        history.length = 0;
      }
      const estimate = estimateState ? estimateState(aligned,previous,measurement) : measurement.slice();
      const output = act(estimate, previous);
      const fine = method === "mpc" && nearUpright(estimate, previous);
      if (method === "mpc") plans.push(output);
      const request = method === "mpc" ? output[0] : output;
      // 电机误差是进入动力学的输入扰动。先叠加误差，再执行硬件限幅和限差。
      const motorNoise = motorSigma * normal();
      const force = Math.max(previous - slewLimit,
        Math.min(previous + slewLimit, clip(request + motorNoise, forceLimit)));
      if (i > 0) deltaSq += (force - previous) ** 2;
      previous = force;
      const pulse = i >= start && i < start + 4 ? pulseN : 0;
      frames.push({ ...frame(i / HZ, state, force, pulse), measurement, estimate, request, motorNoise, fine });
      // 外力在限幅之后叠加，控制开销只计电机实际推力。
      state = advance(state, force + pulse, SUBSTEPS, sampleBetween);
      xSq += state[0] ** 2;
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
    // 与 harness.clean_trials 一致，稳定时间为最后一段持续达标的首个采样时刻。
    const settling = n - lastOut >= 8 ? (lastOut + 1) / HZ : null;
    const status = failed(state) ? "failure" : settling === null ? "timeout" : "success";
    // 同一回合可有多个越线项。提前终止的轨迹不填充末窗。
    const missed = status==="timeout" ? ["x","v","theta","omega"].filter((key,j) =>
      frames.slice(-8).some(f=>Math.abs(f[key])>LIMITS[j])) : [];
    return {
      missed,
      plan: plans[0] ?? [], plans,
      positionRmse: Math.sqrt(xSq / n),
      deltaRms: Math.sqrt(deltaSq / Math.max(1, n - 1)),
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

  const minFilterScale = 1e-4;
  const api = Object.freeze({ defaults, run, sample, sensorSigma, controller, minFilterScale });
  if (typeof module === "object" && module.exports) module.exports = api;
  else globalThis.LabSim = api;
})();
