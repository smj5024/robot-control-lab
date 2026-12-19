"use strict";

/*
 * 魔方多面体机器人 3D 宣传引导动画引擎（零外部依赖 · 原生 WebGL + 2D 影视合成）
 * 涵盖三组 12 秒电影级分镜短片：
 *   01 offroad  — 轮式越野地行进（碎石坡独立悬架 / 冲坡跃障 / 磕碰反撑自爬起 / 压弯巡航）
 *   02 assembly — 魔方变形组装（六面磁吸爆炸分解 / 单机轮足快扣 / 三核六轮列车 / 快换双涵道飞翼）
 *   03 hovercam — 空中悬浮拍摄（涵道垂直升空 / 侧风差动稳姿 / 360°环绕跟拍+画中画 / 拉升渐远）
 *
 * 右手坐标系：+X 向右（前进主方向），+Y 向上，+Z 朝向观众。
 * 所有矩阵按 OpenGL 列主序（Float32Array(16)）存储。
 */
(function initSpiritReels(global) {
  const DURATION = 12.0;

  /* -------------------- 数学与矩阵工具 -------------------- */
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const lerp = (a, b, u) => a + (b - a) * clamp(u, 0, 1);
  const smooth = u => {
    const x = clamp(u, 0, 1);
    return x * x * (3 - 2 * x);
  };
  const smoother = u => {
    const x = clamp(u, 0, 1);
    return x * x * x * (x * (x * 6 - 15) + 10);
  };
  const easeOutBack = u => {
    const x = clamp(u, 0, 1);
    const c1 = 1.70158;
    const c3 = c1 + 1;
    return 1 + c3 * Math.pow(x - 1, 3) + c1 * Math.pow(x - 1, 2);
  };

  function v3Sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function v3Cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }
  function v3Norm(v) {
    const l = Math.hypot(v[0], v[1], v[2]) || 1;
    return [v[0] / l, v[1] / l, v[2] / l];
  }
  function v3Lerp(a, b, u) {
    const k = clamp(u, 0, 1);
    return [a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k];
  }

  function mat4Identity() {
    const m = new Float32Array(16);
    m[0] = m[5] = m[10] = m[15] = 1;
    return m;
  }

  function mat4Mul(a, b) {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
      o[c * 4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
      o[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
      o[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      o[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return o;
  }

  function mat4Translate(x, y, z) {
    const m = mat4Identity();
    m[12] = x; m[13] = y; m[14] = z;
    return m;
  }

  function mat4Scale(x, y, z) {
    const m = mat4Identity();
    m[0] = x; m[5] = y; m[10] = z;
    return m;
  }

  function mat4RotX(a) {
    const m = mat4Identity();
    const c = Math.cos(a), s = Math.sin(a);
    m[5] = c; m[6] = s; m[9] = -s; m[10] = c;
    return m;
  }

  function mat4RotY(a) {
    const m = mat4Identity();
    const c = Math.cos(a), s = Math.sin(a);
    m[0] = c; m[2] = -s; m[8] = s; m[10] = c;
    return m;
  }

  function mat4RotZ(a) {
    const m = mat4Identity();
    const c = Math.cos(a), s = Math.sin(a);
    m[0] = c; m[1] = s; m[4] = -s; m[5] = c;
    return m;
  }

  function mat4Perspective(fovyRad, aspect, near, far) {
    const f = 1 / Math.tan(fovyRad * 0.5);
    const nf = 1 / (near - far);
    const m = new Float32Array(16);
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (far + near) * nf;
    m[11] = -1;
    m[14] = 2 * far * near * nf;
    return m;
  }

  function mat4LookAt(eye, target, up) {
    const z = v3Norm(v3Sub(eye, target));
    const x = v3Norm(v3Cross(up, z));
    const y = v3Cross(z, x);
    const m = new Float32Array(16);
    m[0] = x[0]; m[1] = y[0]; m[2] = z[0]; m[3] = 0;
    m[4] = x[1]; m[5] = y[1]; m[6] = z[1]; m[7] = 0;
    m[8] = x[2]; m[9] = y[2]; m[10] = z[2]; m[11] = 0;
    m[12] = -(x[0] * eye[0] + x[1] * eye[1] + x[2] * eye[2]);
    m[13] = -(y[0] * eye[0] + y[1] * eye[1] + y[2] * eye[2]);
    m[14] = -(z[0] * eye[0] + z[1] * eye[1] + z[2] * eye[2]);
    m[15] = 1;
    return m;
  }

  // 计算 4x4 矩阵左上 3x3 的逆转置矩阵（用于精确变换非均匀缩放物体的法线）
  function mat3NormalFromMat4(m) {
    const a00 = m[0], a01 = m[1], a02 = m[2];
    const a10 = m[4], a11 = m[5], a12 = m[6];
    const a20 = m[8], a21 = m[9], a22 = m[10];
    const b01 = a22 * a11 - a12 * a21;
    const b11 = -a22 * a10 + a12 * a20;
    const b21 = a21 * a10 - a11 * a20;
    let det = a00 * b01 + a01 * b11 + a02 * b21;
    if (Math.abs(det) < 1e-8) det = 1;
    const inv = 1 / det;
    // 逆矩阵的转置（列主序输出）
    return new Float32Array([
      b01 * inv,
      b11 * inv,
      b21 * inv,
      (-a22 * a01 + a02 * a21) * inv,
      (a22 * a00 - a02 * a20) * inv,
      (-a21 * a00 + a01 * a20) * inv,
      (a12 * a01 - a02 * a11) * inv,
      (-a12 * a00 + a02 * a10) * inv,
      (a11 * a00 - a01 * a10) * inv,
    ]);
  }

  // 由欧拉角与平移构造局部变换矩阵（先旋转 Y->X->Z 再平移）
  function composeTRS(pos, rot, scl) {
    let m = mat4Translate(pos[0], pos[1], pos[2]);
    if (rot) {
      if (rot[1]) m = mat4Mul(m, mat4RotY(rot[1]));
      if (rot[0]) m = mat4Mul(m, mat4RotX(rot[0]));
      if (rot[2]) m = mat4Mul(m, mat4RotZ(rot[2]));
    }
    if (scl) m = mat4Mul(m, mat4Scale(scl[0], scl[1], scl[2]));
    return m;
  }

  /* -------------------- 程序化精密 3D 几何体构建 -------------------- */
  function createMeshBuilder() {
    const pos = [];
    const norm = [];
    const uv = [];
    const idx = [];
    let vCount = 0;

    function addVert(x, y, z, nx, ny, nz, u, v) {
      pos.push(x, y, z);
      norm.push(nx, ny, nz);
      uv.push(u, v);
      return vCount++;
    }

    function addTri(a, b, c) {
      idx.push(a, b, c);
    }

    function addFlatPoly(pts, uvFn) {
      if (pts.length < 3) return;
      const e1 = v3Sub(pts[1], pts[0]);
      const e2 = v3Sub(pts[2], pts[0]);
      const n = v3Norm(v3Cross(e1, e2));
      const base = vCount;
      for (let i = 0; i < pts.length; i++) {
        const p = pts[i];
        const t = uvFn ? uvFn(p, i) : [0.5, 0.5];
        addVert(p[0], p[1], p[2], n[0], n[1], n[2], t[0], t[1]);
      }
      for (let i = 1; i < pts.length - 1; i++) {
        addTri(base, base + i, base + i + 1);
      }
    }

    function addQuadFlat(p0, p1, p2, p3) {
      addFlatPoly([p0, p1, p2, p3], (_, i) => [[0, 0], [1, 0], [1, 1], [0, 1]][i]);
    }

    // 添加经过平移/旋转的盒子（用于胎块、翼架、细节件）
    function addBox(cx, cy, cz, sx, sy, sz, rotY = 0, rotX = 0, rotZ = 0) {
      const m = composeTRS([cx, cy, cz], [rotX, rotY, rotZ]);
      const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
      const xf = p => [
        m[0] * p[0] + m[4] * p[1] + m[8]  * p[2] + m[12],
        m[1] * p[0] + m[5] * p[1] + m[9]  * p[2] + m[13],
        m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
      ];
      const v = [
        [-hx, -hy,  hz], [ hx, -hy,  hz], [ hx,  hy,  hz], [-hx,  hy,  hz],
        [ hx, -hy, -hz], [-hx, -hy, -hz], [-hx,  hy, -hz], [ hx,  hy, -hz],
      ].map(xf);
      addQuadFlat(v[0], v[1], v[2], v[3]); // +Z
      addQuadFlat(v[4], v[5], v[6], v[7]); // -Z
      addQuadFlat(v[1], v[4], v[7], v[2]); // +X
      addQuadFlat(v[5], v[0], v[3], v[6]); // -X
      addQuadFlat(v[3], v[2], v[7], v[6]); // +Y
      addQuadFlat(v[5], v[4], v[1], v[0]); // -Y
    }

    return {
      addVert, addTri, addFlatPoly, addQuadFlat, addBox,
      finish() {
        return {
          positions: new Float32Array(pos),
          normals: new Float32Array(norm),
          uvs: new Float32Array(uv),
          indices: new Uint16Array(idx),
        };
      },
    };
  }

  // 26 面精密倒角切角魔方多面体（核心标志造型：6 主面 + 12 斜棱 + 8 三角切角）
  function buildChamferCube(w, h, d, b) {
    const mb = createMeshBuilder();
    const x = w * 0.5, y = h * 0.5, z = d * 0.5;
    const xi = x - b, yi = y - b, zi = z - b;

    // 6 个缩进主平面
    mb.addQuadFlat([-xi, -yi,  z], [ xi, -yi,  z], [ xi,  yi,  z], [-xi,  yi,  z]); // +Z
    mb.addQuadFlat([ xi, -yi, -z], [-xi, -yi, -z], [-xi,  yi, -z], [ xi,  yi, -z]); // -Z
    mb.addQuadFlat([ x, -yi,  zi], [ x, -yi, -zi], [ x,  yi, -zi], [ x,  yi,  zi]); // +X
    mb.addQuadFlat([-x, -yi, -zi], [-x, -yi,  zi], [-x,  yi,  zi], [-x,  yi, -zi]); // -X
    mb.addQuadFlat([-xi,  y,  zi], [ xi,  y,  zi], [ xi,  y, -zi], [-xi,  y, -zi]); // +Y
    mb.addQuadFlat([-xi, -y, -zi], [ xi, -y, -zi], [ xi, -y,  zi], [-xi, -y,  zi]); // -Y

    // 12 个 45° 斜切棱面
    // 顶部 4 棱
    mb.addQuadFlat([-xi,  yi,  z], [ xi,  yi,  z], [ xi,  y,  zi], [-xi,  y,  zi]);
    mb.addQuadFlat([ xi,  yi, -z], [-xi,  yi, -z], [-xi,  y, -zi], [ xi,  y, -zi]);
    mb.addQuadFlat([ x,  yi,  zi], [ x,  yi, -zi], [ xi,  y, -zi], [ xi,  y,  zi]);
    mb.addQuadFlat([-x,  yi, -zi], [-x,  yi,  zi], [-xi,  y,  zi], [-xi,  y, -zi]);
    // 底部 4 棱
    mb.addQuadFlat([ xi, -yi,  z], [-xi, -yi,  z], [-xi, -y,  zi], [ xi, -y,  zi]);
    mb.addQuadFlat([-xi, -yi, -z], [ xi, -yi, -z], [ xi, -y, -zi], [-xi, -y, -zi]);
    mb.addQuadFlat([ x, -yi, -zi], [ x, -yi,  zi], [ xi, -y,  zi], [ xi, -y, -zi]);
    mb.addQuadFlat([-x, -yi,  zi], [-x, -yi, -zi], [-xi, -y, -zi], [-xi, -y,  zi]);
    // 竖直 4 棱
    mb.addQuadFlat([ xi, -yi,  z], [ x, -yi,  zi], [ x,  yi,  zi], [ xi,  yi,  z]);
    mb.addQuadFlat([-x, -yi,  zi], [-xi, -yi,  z], [-xi,  yi,  z], [-x,  yi,  zi]);
    mb.addQuadFlat([ x, -yi, -zi], [ xi, -yi, -z], [ xi,  yi, -z], [ x,  yi, -zi]);
    mb.addQuadFlat([-xi, -yi, -z], [-x, -yi, -zi], [-x,  yi, -zi], [-xi,  yi, -z]);

    // 8 个 45° 三角切角面
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        for (const sz of [-1, 1]) {
          const pA = [sx * xi, sy * yi, sz * z];
          const pB = [sx * x,  sy * yi, sz * zi];
          const pC = [sx * xi, sy * y,  sz * zi];
          // 依据象限奇偶确保外法线朝外
          if (sx * sy * sz > 0) mb.addFlatPoly([pA, pB, pC]);
          else mb.addFlatPoly([pA, pC, pB]);
        }
      }
    }
    return mb.finish();
  }

  function buildCylinder(rTop, rBot, h, segs = 24, capped = true) {
    const mb = createMeshBuilder();
    const hh = h * 0.5;
    const slope = (rBot - rTop) / h;
    const base = 0;
    for (let i = 0; i <= segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const ca = Math.cos(a), sa = Math.sin(a);
      const n = v3Norm([ca, slope, sa]);
      mb.addVert(ca * rTop, hh, sa * rTop, n[0], n[1], n[2], i / segs, 1);
      mb.addVert(ca * rBot, -hh, sa * rBot, n[0], n[1], n[2], i / segs, 0);
    }
    for (let i = 0; i < segs; i++) {
      const i0 = base + i * 2;
      mb.addTri(i0, i0 + 1, i0 + 2);
      mb.addTri(i0 + 2, i0 + 1, i0 + 3);
    }
    if (capped) {
      if (rTop > 1e-4) {
        const cTop = mb.addVert(0, hh, 0, 0, 1, 0, 0.5, 0.5);
        for (let i = 0; i <= segs; i++) {
          const a = (i / segs) * Math.PI * 2;
          mb.addVert(Math.cos(a) * rTop, hh, Math.sin(a) * rTop, 0, 1, 0, 0.5 + 0.5 * Math.cos(a), 0.5 + 0.5 * Math.sin(a));
        }
        for (let i = 0; i < segs; i++) mb.addTri(cTop, cTop + 1 + i + 1, cTop + 1 + i);
      }
      if (rBot > 1e-4) {
        const cBot = mb.addVert(0, -hh, 0, 0, -1, 0, 0.5, 0.5);
        for (let i = 0; i <= segs; i++) {
          const a = (i / segs) * Math.PI * 2;
          mb.addVert(Math.cos(a) * rBot, -hh, Math.sin(a) * rBot, 0, -1, 0, 0.5 + 0.5 * Math.cos(a), 0.5 + 0.5 * Math.sin(a));
        }
        for (let i = 0; i < segs; i++) mb.addTri(cBot, cBot + 1 + i, cBot + 1 + i + 1);
      }
    }
    return mb.finish();
  }

  function buildTorus(majorR, minorR, segU = 28, segV = 12) {
    const mb = createMeshBuilder();
    for (let u = 0; u <= segU; u++) {
      const au = (u / segU) * Math.PI * 2;
      const cu = Math.cos(au), su = Math.sin(au);
      for (let v = 0; v <= segV; v++) {
        const av = (v / segV) * Math.PI * 2;
        const cv = Math.cos(av), sv = Math.sin(av);
        const r = majorR + minorR * cv;
        mb.addVert(r * cu, minorR * sv, r * su, cv * cu, sv, cv * su, u / segU, v / segV);
      }
    }
    const stride = segV + 1;
    for (let u = 0; u < segU; u++) {
      for (let v = 0; v < segV; v++) {
        const i0 = u * stride + v;
        const i1 = (u + 1) * stride + v;
        mb.addTri(i0, i1, i0 + 1);
        mb.addTri(i0 + 1, i1, i1 + 1);
      }
    }
    return mb.finish();
  }

  // 真实 3D 螺旋减震弹簧几何体（沿 Y 轴从 -h/2 到 +h/2 盘旋）
  function buildHelixSpring(coilR, wireR, height, turns = 5.5, segU = 84, segV = 7) {
    const mb = createMeshBuilder();
    for (let i = 0; i <= segU; i++) {
      const t = i / segU;
      const ang = t * turns * Math.PI * 2;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      const cx = ca * coilR;
      const cy = (t - 0.5) * height;
      const cz = sa * coilR;
      // 切向量与径向基
      const tx = -sa * coilR * turns * Math.PI * 2;
      const ty = height;
      const tz = ca * coilR * turns * Math.PI * 2;
      const T = v3Norm([tx, ty, tz]);
      const R = [ca, 0, sa];
      const B = v3Norm(v3Cross(T, R));
      const N = v3Cross(B, T);
      for (let j = 0; j <= segV; j++) {
        const phi = (j / segV) * Math.PI * 2;
        const cp = Math.cos(phi), sp = Math.sin(phi);
        const nx = N[0] * cp + B[0] * sp;
        const ny = N[1] * cp + B[1] * sp;
        const nz = N[2] * cp + B[2] * sp;
        mb.addVert(cx + nx * wireR, cy + ny * wireR, cz + nz * wireR, nx, ny, nz, t, j / segV);
      }
    }
    const stride = segV + 1;
    for (let i = 0; i < segU; i++) {
      for (let j = 0; j < segV; j++) {
        const i0 = i * stride + j;
        const i1 = (i + 1) * stride + j;
        mb.addTri(i0, i1, i0 + 1);
        mb.addTri(i0 + 1, i1, i1 + 1);
      }
    }
    return mb.finish();
  }

  // 立体越野轮胎胎块组合（绕 Z 轴为车轴，轮胎在 XY 平面滚动）
  function buildTireTreads(radius, width, count = 18) {
    const mb = createMeshBuilder();
    for (let i = 0; i < count; i++) {
      const a = (i / count) * Math.PI * 2;
      const side = (i % 2 === 0 ? 1 : -1) * width * 0.22;
      const cx = Math.cos(a) * (radius + 0.014);
      const cy = Math.sin(a) * (radius + 0.014);
      // 外胎块顺着圆周切线排列
      mb.addBox(cx, cy, side, 0.036, 0.056, width * 0.44, 0, 0, a);
    }
    return mb.finish();
  }

  // 5 辐合金轮毂
  function buildWheelSpokes(radius, depth) {
    const mb = createMeshBuilder();
    for (let i = 0; i < 5; i++) {
      const a = (i / 5) * Math.PI * 2;
      const cx = Math.cos(a) * radius * 0.46;
      const cy = Math.sin(a) * radius * 0.46;
      mb.addBox(cx, cy, 0, radius * 0.88, radius * 0.19, depth, 0, 0, a);
    }
    return mb.finish();
  }

  // 12 颗圆形排布的镀金 Pogo-Pin 触点（贴在 Y=0 平面上）
  function buildPogoPins(ringR, pinR = 0.018, pinH = 0.018, count = 12) {
    const mb = createMeshBuilder();
    for (let i = 0; i < count; i++) {
      const a = (i / count) * Math.PI * 2;
      mb.addBox(Math.cos(a) * ringR, 0, Math.sin(a) * ringR, pinR * 1.6, pinH, pinR * 1.6, a);
    }
    return mb.finish();
  }

  function buildQuadXY(w, h) {
    const mb = createMeshBuilder();
    const hw = w * 0.5, hh = h * 0.5;
    mb.addVert(-hw, -hh, 0, 0, 0, 1, 0, 0);
    mb.addVert( hw, -hh, 0, 0, 0, 1, 1, 0);
    mb.addVert( hw,  hh, 0, 0, 0, 1, 1, 1);
    mb.addVert(-hw,  hh, 0, 0, 0, 1, 0, 1);
    mb.addTri(0, 1, 2);
    mb.addTri(0, 2, 3);
    return mb.finish();
  }

  function buildPlaneXZ(w, d) {
    const mb = createMeshBuilder();
    const hw = w * 0.5, hd = d * 0.5;
    mb.addVert(-hw, 0,  hd, 0, 1, 0, 0, 0);
    mb.addVert( hw, 0,  hd, 0, 1, 0, 1, 0);
    mb.addVert( hw, 0, -hd, 0, 1, 0, 1, 1);
    mb.addVert(-hw, 0, -hd, 0, 1, 0, 0, 1);
    mb.addTri(0, 1, 2);
    mb.addTri(0, 2, 3);
    return mb.finish();
  }

  function buildSphere(r, segU = 18, segV = 12) {
    const mb = createMeshBuilder();
    for (let v = 0; v <= segV; v++) {
      const phi = (v / segV) * Math.PI;
      const cp = Math.cos(phi), sp = Math.sin(phi);
      for (let u = 0; u <= segU; u++) {
        const theta = (u / segU) * Math.PI * 2;
        const nx = sp * Math.cos(theta), ny = cp, nz = sp * Math.sin(theta);
        mb.addVert(nx * r, ny * r, nz * r, nx, ny, nz, u / segU, v / segV);
      }
    }
    const stride = segU + 1;
    for (let v = 0; v < segV; v++) {
      for (let u = 0; u < segU; u++) {
        const i0 = v * stride + u;
        const i1 = (v + 1) * stride + u;
        mb.addTri(i0, i1, i0 + 1);
        mb.addTri(i0 + 1, i1, i1 + 1);
      }
    }
    return mb.finish();
  }

  // 多面体岩石（通过确定性三角函数扰动球面，并生成硬朗平面法线）
  function buildRock(seed) {
    const mb = createMeshBuilder();
    const segU = 10, segV = 7;
    const grid = [];
    for (let v = 0; v <= segV; v++) {
      const row = [];
      const phi = (v / segV) * Math.PI;
      const cp = Math.cos(phi), sp = Math.sin(phi);
      for (let u = 0; u <= segU; u++) {
        const theta = (u / segU) * Math.PI * 2;
        const nx = sp * Math.cos(theta), ny = cp, nz = sp * Math.sin(theta);
        const jag = 1
          + 0.24 * Math.sin(nx * 4.1 + seed * 1.7) * Math.cos(nz * 3.8 + seed)
          + 0.16 * Math.cos(ny * 5.2 - seed * 2.3);
        const rr = jag * (ny < 0 ? 0.72 : 1.0);
        row.push([nx * rr, ny * rr * 0.74, nz * rr]);
      }
      grid.push(row);
    }
    for (let v = 0; v < segV; v++) {
      for (let u = 0; u < segU; u++) {
        const p0 = grid[v][u];
        const p1 = grid[v + 1][u];
        const p2 = grid[v + 1][u + 1];
        const p3 = grid[v][u + 1];
        mb.addFlatPoly([p0, p1, p2]);
        mb.addFlatPoly([p0, p2, p3]);
      }
    }
    return mb.finish();
  }

  // 程序化起伏 3D 地形网格
  function buildTerrainMesh(minX, maxX, minZ, maxZ, segX, segZ, heightFn) {
    const mb = createMeshBuilder();
    const eps = 0.08;
    for (let iz = 0; iz <= segZ; iz++) {
      const vz = iz / segZ;
      const z = lerp(minZ, maxZ, vz);
      for (let ix = 0; ix <= segX; ix++) {
        const ux = ix / segX;
        const x = lerp(minX, maxX, ux);
        const y = heightFn(x, z);
        const hx = heightFn(x + eps, z) - heightFn(x - eps, z);
        const hz = heightFn(x, z + eps) - heightFn(x, z - eps);
        const n = v3Norm([-hx / (2 * eps), 1, -hz / (2 * eps)]);
        mb.addVert(x, y, z, n[0], n[1], n[2], ux, vz);
      }
    }
    const stride = segX + 1;
    for (let iz = 0; iz < segZ; iz++) {
      for (let ix = 0; ix < segX; ix++) {
        const i0 = iz * stride + ix;
        const i1 = (iz + 1) * stride + ix;
        mb.addTri(i0, i1, i0 + 1);
        mb.addTri(i0 + 1, i1, i1 + 1);
      }
    }
    return mb.finish();
  }

  // 半透明立体取景视锥（从原点指向 +Z 长度 1，末端张角由宽高缩放控制）
  function buildFrustumCone() {
    const mb = createMeshBuilder();
    const o = [0, 0, 0];
    const p0 = [-0.5, -0.34, 1.0];
    const p1 = [ 0.5, -0.34, 1.0];
    const p2 = [ 0.5,  0.34, 1.0];
    const p3 = [-0.5,  0.34, 1.0];
    mb.addFlatPoly([o, p0, p1], (_, i) => [[0.5, 0], [0, 1], [1, 1]][i]);
    mb.addFlatPoly([o, p1, p2], (_, i) => [[0.5, 0], [0, 1], [1, 1]][i]);
    mb.addFlatPoly([o, p2, p3], (_, i) => [[0.5, 0], [0, 1], [1, 1]][i]);
    mb.addFlatPoly([o, p3, p0], (_, i) => [[0.5, 0], [0, 1], [1, 1]][i]);
    return mb.finish();
  }

  /* -------------------- 越野与航拍高度场 -------------------- */
  function offroadTerrainY(x, z) {
    // 沿 X 方向的起伏越野山径：碎石坡 + 交错搓板坑 + x=3.1 处跃障坡台 + x=5.6 绊脚石坎
    const trailDist = Math.abs(z - Math.sin(x * 0.24) * 0.65);
    const valleyWall = Math.min(2.4, Math.max(0, trailDist - 2.6) * Math.max(0, trailDist - 2.6) * 0.055);
    const baseSlope = 0.08 * Math.sin(x * 0.45) + 0.14 * Math.sin(x * 0.22 - 0.5);
    const mogul = 0.14 * Math.sin(x * 2.1) * Math.sin(z * 1.9 + 0.7) * Math.exp(-trailDist * 0.35);
    const ramp = 0.68 * Math.exp(-Math.pow((x - 3.25) / 0.92, 2)) * Math.exp(-Math.pow(z * 0.52, 2));
    const rockBump = 0.38 * Math.exp(-Math.pow((x - 5.55) / 0.42, 2)) * Math.exp(-Math.pow((z - 0.26) / 0.55, 2));
    // 远景山脊温和起伏并有高度上限，自然融入远雾不形成硬边墙
    const backRidge = z < -4.2 ? Math.min(3.8, Math.pow(-4.2 - z, 1.18) * (0.28 + 0.14 * Math.sin(x * 0.42))) : 0;
    return baseSlope + mogul + ramp + rockBump + valleyWall + backRidge - 0.18;
  }

  function canyonTerrainY(x, z) {
    const path = Math.exp(-Math.pow((z - Math.sin(x * 0.26) * 0.85) / 1.55, 2));
    const ridgeLeft = z < -3.0 ? Math.min(3.6, Math.pow(-3.0 - z, 1.16) * (0.28 + 0.14 * Math.sin(x * 0.44 + 1.1))) : 0;
    const coveRight = z > 2.3 ? -0.45 * smooth((z - 2.3) / 2.2) : 0;
    const gentle = 0.16 * Math.sin(x * 0.28) * (1 - 0.5 * path);
    return gentle + ridgeLeft + coveRight;
  }

  /* -------------------- GLSL 着色器 -------------------- */
  const VERT_SRC = `
    attribute vec3 aPos;
    attribute vec3 aNorm;
    attribute vec2 aUv;
    uniform mat4 uProj;
    uniform mat4 uView;
    uniform mat4 uModel;
    uniform mat3 uNormalMat;
    varying vec3 vWorldPos;
    varying vec3 vNormal;
    varying vec2 vUv;
    void main() {
      vec4 wp = uModel * vec4(aPos, 1.0);
      vWorldPos = wp.xyz;
      vNormal = normalize(uNormalMat * aNorm);
      vUv = aUv;
      gl_Position = uProj * uView * wp;
    }
  `;

  const FRAG_SRC = `
    precision highp float;
    varying vec3 vWorldPos;
    varying vec3 vNormal;
    varying vec2 vUv;

    uniform vec3 uCamPos;
    uniform vec3 uKeyDir;
    uniform vec3 uBaseColor;
    uniform vec3 uEmissive;
    uniform float uMetal;
    uniform float uRough;
    uniform float uAlpha;
    uniform float uMode;
    uniform float uTime;
    uniform vec4 uEyeState; // x: blink(0..1), y: lookX, z: lookY, w: expr(0 normal,1 focus,2 dizzy,3 charge,4 track)
    uniform vec3 uFogColor;
    uniform float uFogDensity;

    // 圆角矩形距离场（用于 OLED 像素眼和圆角黑晶屏边框）
    float sdRoundBox(vec2 p, vec2 b, float r) {
      vec2 q = abs(p) - b + r;
      return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
    }

    void main() {
      vec3 N = normalize(vNormal);
      if (!gl_FrontFacing) N = -N;
      vec3 V = normalize(uCamPos - vWorldPos);
      vec3 L = normalize(uKeyDir);
      vec3 R = normalize(vec3(-0.62, 0.42, -0.66)); // 背侧冷青轮廓补光

      // 模式 5：发光粒子 / 能量环 / 视锥光束 / 接触软阴影
      if (uMode > 4.5 && uMode < 5.5) {
        vec2 c = vUv * 2.0 - 1.0;
        float dist = length(c);
        float a = uAlpha;
        if (uRough > 0.5) {
          // 径向柔边光斑或阴影圆盘
          a *= smoothstep(1.0, 0.08, dist);
        } else if (uRough > 0.15) {
          // 视锥光束：由尖端向远端渐淡
          float fade = pow(1.0 - clamp(vUv.y, 0.0, 1.0), 1.35);
          float edge = 1.0 - abs(vUv.x - 0.5) * 1.45;
          a *= fade * clamp(edge, 0.15, 1.0);
        }
        vec3 col = uBaseColor + uEmissive;
        gl_FragColor = vec4(col, clamp(a, 0.0, 1.0));
        return;
      }

      // 模式 3：正面黑晶圆角镜面屏 + 微镜头 + 动态发光像素点阵双眸
      if (uMode > 2.5 && uMode < 3.5) {
        vec2 p = vUv - 0.5;
        float rimMask = smoothstep(0.49, 0.455, max(abs(p.x), abs(p.y)));
        vec3 glass = vec3(0.015, 0.032, 0.055);
        // 玻璃镜面微弱倾斜反光条
        float sheen = smoothstep(0.08, 0.0, abs((p.x * 0.7 + p.y) - 0.22)) * 0.14;
        float fres = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.22;
        vec3 col = glass + vec3(0.32, 0.62, 0.85) * (sheen + fres);

        // 上方居中微型广角镜头
        vec2 camP = p - vec2(0.0, 0.34);
        float camD = length(camP);
        if (camD < 0.068) {
          float lensGlow = smoothstep(0.055, 0.012, length(camP - vec2(-0.014, 0.014)));
          col = mix(vec3(0.02, 0.05, 0.1), vec3(0.28, 0.72, 1.0), lensGlow * 0.7);
          col += vec3(0.4, 0.85, 1.0) * smoothstep(0.068, 0.056, camD) * smoothstep(0.044, 0.056, camD) * 0.8;
        }

        // 动态像素点阵双眸
        float blink = clamp(uEyeState.x, 0.0, 0.92);
        vec2 look = uEyeState.yz;
        float expr = uEyeState.w;
        vec2 eyeCenterL = vec2(-0.17, -0.02) + look;
        vec2 eyeCenterR = vec2( 0.17, -0.02) + look;
        vec2 pL = p - eyeCenterL;
        vec2 pR = p - eyeCenterR;

        float eyeH = mix(0.145, 0.016, blink);
        float eyeW = 0.088;
        if (expr > 0.5 && expr < 1.5) { // 越野专注微眯
          eyeH *= 0.84;
          eyeW *= 1.06;
        } else if (expr > 2.5 && expr < 3.5) { // 磁吸充能大眼
          eyeH *= 1.12;
          eyeW *= 1.12;
        }

        float eyeMask = 0.0;
        vec3 eyeColor = vec3(0.40, 0.86, 1.0);

        if (expr > 1.5 && expr < 2.5) {
          // 摔倒时的 > < 惊讶微表情（暖琥珀色）
          eyeColor = vec3(1.0, 0.62, 0.34);
          float d1 = abs((pL.y) - (pL.x * 0.9)) + step(0.08, abs(pL.x));
          float d2 = abs((pL.y) + (pL.x * 0.9)) + step(0.08, abs(pL.x));
          float d3 = abs((pR.y) - (pR.x * 0.9)) + step(0.08, abs(pR.x));
          float d4 = abs((pR.y) + (pR.x * 0.9)) + step(0.08, abs(pR.x));
          eyeMask = max(
            max(smoothstep(0.032, 0.012, d1), smoothstep(0.032, 0.012, d2)),
            max(smoothstep(0.032, 0.012, d3), smoothstep(0.032, 0.012, d4))
          );
        } else {
          float dL = sdRoundBox(pL, vec2(eyeW, eyeH), min(eyeW, eyeH) * 0.72);
          float dR = sdRoundBox(pR, vec2(eyeW, eyeH), min(eyeW, eyeH) * 0.72);
          eyeMask = max(smoothstep(0.015, -0.01, dL), smoothstep(0.015, -0.01, dR));
          if (expr > 3.5) {
            // 航拍取景锁定青绿光感
            eyeColor = vec3(0.45, 0.96, 0.88);
          }
          // 精致点阵 LED 像素网格（还原原图标志性发光点阵！）
          vec2 cell = fract(vUv * 42.0) - 0.5;
          float dotLed = smoothstep(0.42, 0.16, length(cell));
          float halo = max(smoothstep(0.11, -0.02, dL), smoothstep(0.11, -0.02, dR)) * 0.32;
          col += eyeColor * (eyeMask * (0.42 + 0.92 * dotLed) + halo);
          eyeMask = 0.0;
        }
        col += eyeColor * eyeMask * 1.25;
        col *= rimMask;
        gl_FragColor = vec4(col, uAlpha);
        return;
      }

      // 基础色计算（支持网格地面、越野地形、碳纤编织与金属漆）
      vec3 base = uBaseColor;
      vec3 emit = uEmissive;
      float rough = clamp(uRough, 0.06, 0.98);
      float metal = clamp(uMetal, 0.0, 1.0);

      if (uMode > 0.5 && uMode < 1.5) {
        // 模式 1：科幻精密数字孪生装配网格平台
        vec2 g1 = abs(fract(vWorldPos.xz * 1.0 - 0.5) - 0.5);
        vec2 g2 = abs(fract(vWorldPos.xz * 4.0 - 0.5) - 0.5);
        float lineMajor = 1.0 - smoothstep(0.0, 0.028, min(g1.x, g1.y));
        float lineMinor = 1.0 - smoothstep(0.0, 0.04, min(g2.x, g2.y));
        float rDist = length(vWorldPos.xz);
        float fade = exp(-rDist * 0.13);
        float ring = smoothstep(0.04, 0.0, abs(fract(rDist * 0.25 - uTime * 0.18) - 0.5)) * 0.36 * fade;
        // 平台中心精密转盘光圈
        float turntable = smoothstep(0.055, 0.0, abs(rDist - 2.35)) * 0.55;
        emit += vec3(0.22, 0.70, 0.95) * (lineMajor * 0.36 + lineMinor * 0.08 + ring + turntable) * fade;
        base = mix(vec3(0.018, 0.036, 0.062), vec3(0.04, 0.072, 0.115), fade * 0.72);
      } else if (uMode > 1.5 && uMode < 2.5) {
        // 模式 2：深邃暗夜科幻越野/峡谷地形（深玄武岩 + 柔和全息等高线扫描纹）
        float slope = 1.0 - clamp(N.y, 0.0, 1.0);
        vec3 soil = mix(uBaseColor, uBaseColor * 1.55 + vec3(0.015, 0.022, 0.032), smoothstep(0.12, 0.62, slope));
        float rockBand = smoothstep(0.55, 2.2, vWorldPos.y);
        base = mix(soil, soil * 0.78 + vec3(0.02, 0.032, 0.048), rockBand);
        // 精致克制的全息地形等高扫描线
        float contour = 1.0 - smoothstep(0.0, 0.042, abs(fract(vWorldPos.y * 2.8) - 0.5));
        float scan = smoothstep(0.45, 0.0, abs(mod(vWorldPos.x - uTime * 2.1, 14.0) - 7.0));
        float gridX = 1.0 - smoothstep(0.0, 0.022, abs(fract(vWorldPos.x * 0.5) - 0.5));
        float gridZ = 1.0 - smoothstep(0.0, 0.022, abs(fract(vWorldPos.z * 0.5) - 0.5));
        float farFade = exp(-length(uCamPos - vWorldPos) * 0.09);
        emit += vec3(0.18, 0.68, 0.94) * (contour * 0.09 + contour * scan * 0.24 + max(gridX, gridZ) * 0.045) * farFade;
      } else if (uMode > 3.5 && uMode < 4.5) {
        // 模式 4：深黑高光碳纤维斜纹编织质感（一体式双涵道飞行翼）
        vec2 wv = floor(vUv * 56.0);
        float weave = mod(wv.x + wv.y, 2.0);
        base = mix(vec3(0.022, 0.028, 0.036), vec3(0.068, 0.082, 0.102), weave * 0.72);
        rough = mix(0.22, 0.36, weave);
        metal = 0.42;
      }

      // 物理风格三点布光（压暗环境底光让橡胶与碳纤维深邃高级，金属与切角高光锐利！）
      float ndl = max(dot(N, L), 0.0);
      float ndr = max(dot(N, R), 0.0);
      vec3 H1 = normalize(L + V);
      vec3 H2 = normalize(R + V);
      float specPow = mix(112.0, 10.0, rough * rough);
      float specScale = mix(1.45, 0.12, rough);
      float spec1 = pow(max(dot(N, H1), 0.0), specPow) * specScale;
      float spec2 = pow(max(dot(N, H2), 0.0), specPow * 0.5) * specScale * 0.45;

      // 半球环境光（暗靛地面反光 vs 柔和冷蓝顶光）
      vec3 hemi = mix(vec3(0.022, 0.040, 0.068), vec3(0.15, 0.23, 0.33), N.y * 0.5 + 0.5);
      vec3 refl = reflect(-V, N);
      float envBand = smoothstep(0.12, 0.85, refl.y) * 0.58 + pow(max(dot(refl, L), 0.0), 7.0) * 0.42;
      vec3 envCol = mix(vec3(0.025, 0.048, 0.082), vec3(0.62, 0.78, 0.94), envBand);

      // 哑光橡胶几乎不叠加冷青 Fresnel，防止黑轮胎被洗成蓝色！
      float fres = pow(1.0 - max(dot(N, V), 0.0), 3.6);
      float gloss = 1.0 - rough;
      vec3 diffCol = base * (1.0 - metal * 0.76);
      vec3 specTint = mix(vec3(1.0), base, metal);

      vec3 col = diffCol * (hemi * 0.75 + vec3(1.0, 0.97, 0.94) * ndl * 1.12 + vec3(0.26, 0.70, 0.98) * ndr * (0.14 + 0.34 * gloss));
      col += specTint * (vec3(1.0, 0.98, 0.95) * spec1 + vec3(0.32, 0.80, 1.0) * spec2);
      col += mix(vec3(0.18, 0.62, 0.92) * fres * (0.04 + 0.32 * gloss), envCol * specTint * (0.20 + 0.58 * fres) * (0.35 + 0.65 * gloss), metal);
      col += emit;

      // 指数距离雾柔和融合远山与深海夜幕
      float camDist = length(uCamPos - vWorldPos);
      float fogF = 1.0 - exp(-camDist * uFogDensity);
      col = mix(col, uFogColor, clamp(fogF, 0.0, 0.97));

      // ACES 电影色调映射（保留深暗部沉稳对比）
      col = (col * (2.51 * col + 0.03)) / (col * (2.43 * col + 0.59) + 0.14);
      col = pow(clamp(col, 0.0, 1.0), vec3(1.0 / 2.05));

      gl_FragColor = vec4(col, uAlpha);
    }
  `;

  /* -------------------- 三组宣传引导视频元信息与分镜字幕 -------------------- */
  const REELS = [
    {
      id: "offroad",
      code: "REEL 01",
      fileName: "cube-reel-01-offroad.webm",
      title: "轮式越野地行进",
      shortLabel: "轮式越野行进",
      tagline: "碎石坡主动悬架 · 冲坡跃障缓冲 · 磕碰反撑自爬起 · 压弯自平衡",
      poster: "art/lakeside.webp",
      heroHeading: "轮式越野，崎岖如履平地",
      heroCaption: "掌上 8 cm 切角魔方核心磁吸轻质弹簧连杆轮足，在碎石坡与岩坎上高速压弯疾行；无笨重折叠铰链，偶遇磕碰跌倒也能一撑即起、敏捷恢复自平衡。",
      metricLabels: ["机身俯仰", "悬架压缩", "轮毂扭矩"],
      acts: [
        {
          jump: 0.2,
          label: "① 碎石疾行",
          badge: "01 · 轮式越野 · 主动弹簧悬架",
          subtitle: "双弹簧连杆轮足自适应起伏碎石路面，左右独立吸振保持车身稳定前倾推进。",
        },
        {
          jump: 3.1,
          label: "② 冲坡跃障",
          badge: "02 · 陡坡腾跃 · 凌空缓冲着陆",
          subtitle: "冲上越野坡台凌空跃过岩坎，落地瞬间高阻尼弹簧迅速回弹并抑制机身俯仰抖动。",
        },
        {
          jump: 6.1,
          label: "③ 磕碰自爬起",
          badge: "03 · 零铰链抗摔 · 轮腿反撑复位",
          subtitle: "舍弃脆弱变形机构，被凸石绊倒也不易受损；弹簧轮腿脉冲反撑地面瞬间弹起平衡。",
        },
        {
          jump: 9.3,
          label: "④ 压弯巡航",
          badge: "04 · 弯道跟拍 · 倒立摆自稳巡航",
          subtitle: "压低重心切入弯道优雅巡航，广角镜头持续锁稳前方视野，流畅衔接户外全场景跟拍。",
        },
      ],
    },
    {
      id: "assembly",
      code: "REEL 02",
      fileName: "cube-reel-02-assembly.webm",
      title: "魔方变形组装",
      shortLabel: "魔方变形组装",
      tagline: "六面磁吸爆炸分解 · 单机快扣成型 · 三核合体六轮列车 · 顶面换装飞行翼",
      poster: "art/team.webp",
      heroHeading: "六面皆可吸，像拧魔方一样百变组装",
      heroCaption: "砍掉沉重易损的折叠变形机构，每颗魔方六个切角平面均集成环形强磁与镀金总线触点——单核轮足、三核六轮越障列车、磁吸飞翼随需秒切。",
      metricLabels: ["已吸合模块", "磁吸总线", "当前构型"],
      acts: [
        {
          jump: 0.2,
          label: "① 六面分解",
          badge: "01 · 核心解剖 · 六面统一磁吸环",
          subtitle: "电池、IMU 与算力浓缩进 80 mm 切角多面体核心，六面镀金 Pogo-Pin 接口即扣即用。",
        },
        {
          jump: 3.1,
          label: "② 单机快扣",
          badge: "02 · 磁吸成型 · 双轮足精灵就位",
          subtitle: "正面表情屏镜头与左右弹簧轮足沿磁力线高速锁紧，毫秒级供电通联，唤醒灵动双眸。",
        },
        {
          jump: 6.0,
          label: "③ 六轮合体",
          badge: "03 · 多核级联 · 六轮全地形列车",
          subtitle: "三颗魔方核心面贴面直接吸附级联，顶置云台相机与扩展电池协同接入，拓展强力越障。",
        },
        {
          jump: 9.3,
          label: "④ 换装飞翼",
          badge: "04 · 形态跃迁 · 磁吸一体双涵道翼",
          subtitle: "前核敏捷脱扣，一体式超轻碳纤维双涵道飞行翼垂直磁吸锁顶，纯地行态零死重负担。",
        },
      ],
    },
    {
      id: "hovercam",
      code: "REEL 03",
      fileName: "cube-reel-03-hovercam.webm",
      title: "空中悬浮拍摄",
      shortLabel: "空中悬浮拍摄",
      tagline: "双涵道垂直升空 · 侧风差动抗扰 · 360° 智能环绕跟拍 · 实时取景画中画",
      poster: "art/sky.webp",
      heroHeading: "一键腾空悬停，随身智能航拍精灵",
      heroCaption: "顶面磁吸双涵道飞行翼瞬间提供充沛升力，在侧风中通过差动推力稳住空中机位，以电影级低空环绕与渐远运镜精准锁定每一帧精彩。",
      metricLabels: ["悬停高度", "双翼总升力", "追踪锁焦"],
      acts: [
        {
          jump: 0.2,
          label: "① 涵道升空",
          badge: "01 · 垂直起飞 · 双涵道涡流聚焦",
          subtitle: "碳纤维双涵道旋翼骤然拉升，青色下洗涡流推离地面，双轮腿自然微收减少气动阻力。",
        },
        {
          jump: 2.9,
          label: "② 抗风稳姿",
          badge: "02 · 侧风扰动 · 左右差动推力稳姿",
          subtitle: "面对峡谷突发横风，双旋翼毫秒级差动配平抵抗偏航，确保机载画面纹丝不动。",
        },
        {
          jump: 6.1,
          label: "③ 环绕跟拍",
          badge: "03 · 低空环绕 · 视觉锁定动态主体",
          subtitle: "沿低空弧线 360° 丝滑环绕移动中的探索者，实时取景框牢牢锁稳焦点居中构图。",
        },
        {
          jump: 9.3,
          label: "④ 拉升渐远",
          badge: "04 · 电影拉升 · 暮色山海悬停定格",
          subtitle: "以经典斜后方渐远拉升运镜收束全片，在暮色峡谷上空轻盈悬停致意。",
        },
      ],
    },
  ];

  /* -------------------- 共享 WebGL 3D 渲染核心 -------------------- */
  class SharedCubeRenderer {
    constructor(width = 1280, height = 720) {
      this.width = width;
      this.height = height;
      this.canvas = document.createElement("canvas");
      this.canvas.width = width;
      this.canvas.height = height;
      const opts = {
        alpha: false,
        antialias: true,
        depth: true,
        powerPreference: "high-performance",
        preserveDrawingBuffer: true,
      };
      this.gl = this.canvas.getContext("webgl2", opts)
        || this.canvas.getContext("webgl", opts)
        || this.canvas.getContext("experimental-webgl", opts);
      this.ready = Boolean(this.gl);
      if (!this.ready) return;

      this._initProgram();
      this._initMeshes();
      this._initSceneProps();
    }

    _compile(type, src) {
      const gl = this.gl;
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
        const err = gl.getShaderInfoLog(sh);
        gl.deleteShader(sh);
        throw new Error("Shader compile failed: " + err);
      }
      return sh;
    }

    _initProgram() {
      const gl = this.gl;
      const vs = this._compile(gl.VERTEX_SHADER, VERT_SRC);
      const fs = this._compile(gl.FRAGMENT_SHADER, FRAG_SRC);
      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        throw new Error("Program link failed: " + gl.getProgramInfoLog(prog));
      }
      this.prog = prog;
      gl.useProgram(prog);
      this.loc = {
        aPos: gl.getAttribLocation(prog, "aPos"),
        aNorm: gl.getAttribLocation(prog, "aNorm"),
        aUv: gl.getAttribLocation(prog, "aUv"),
        uProj: gl.getUniformLocation(prog, "uProj"),
        uView: gl.getUniformLocation(prog, "uView"),
        uModel: gl.getUniformLocation(prog, "uModel"),
        uNormalMat: gl.getUniformLocation(prog, "uNormalMat"),
        uCamPos: gl.getUniformLocation(prog, "uCamPos"),
        uKeyDir: gl.getUniformLocation(prog, "uKeyDir"),
        uBaseColor: gl.getUniformLocation(prog, "uBaseColor"),
        uEmissive: gl.getUniformLocation(prog, "uEmissive"),
        uMetal: gl.getUniformLocation(prog, "uMetal"),
        uRough: gl.getUniformLocation(prog, "uRough"),
        uAlpha: gl.getUniformLocation(prog, "uAlpha"),
        uMode: gl.getUniformLocation(prog, "uMode"),
        uTime: gl.getUniformLocation(prog, "uTime"),
        uEyeState: gl.getUniformLocation(prog, "uEyeState"),
        uFogColor: gl.getUniformLocation(prog, "uFogColor"),
        uFogDensity: gl.getUniformLocation(prog, "uFogDensity"),
      };
    }

    _uploadMesh(data) {
      const gl = this.gl;
      const makeBuf = (target, arr) => {
        const b = gl.createBuffer();
        gl.bindBuffer(target, b);
        gl.bufferData(target, arr, gl.STATIC_DRAW);
        return b;
      };
      return {
        posBuf: makeBuf(gl.ARRAY_BUFFER, data.positions),
        normBuf: makeBuf(gl.ARRAY_BUFFER, data.normals),
        uvBuf: makeBuf(gl.ARRAY_BUFFER, data.uvs),
        idxBuf: makeBuf(gl.ELEMENT_ARRAY_BUFFER, data.indices),
        count: data.indices.length,
      };
    }

    _initMeshes() {
      this.mesh = {
        cubeCore: this._uploadMesh(buildChamferCube(0.84, 0.84, 0.84, 0.14)),
        box: this._uploadMesh(buildChamferCube(1.0, 1.0, 1.0, 0.08)),
        cyl: this._uploadMesh(buildCylinder(0.5, 0.5, 1.0, 24, true)),
        cylOpen: this._uploadMesh(buildCylinder(0.5, 0.5, 1.0, 24, false)),
        ringThin: this._uploadMesh(buildTorus(0.27, 0.032, 28, 12)),
        ringDuct: this._uploadMesh(buildTorus(0.39, 0.056, 30, 14)),
        ringWave: this._uploadMesh(buildTorus(0.5, 0.012, 32, 8)),
        tireBody: this._uploadMesh(buildTorus(0.24, 0.098, 28, 14)),
        tireTread: this._uploadMesh(buildTireTreads(0.32, 0.20, 18)),
        spokes: this._uploadMesh(buildWheelSpokes(0.19, 0.052)),
        spring: this._uploadMesh(buildHelixSpring(0.065, 0.017, 0.42, 5.5, 76, 6)),
        pogoPins: this._uploadMesh(buildPogoPins(0.27, 0.019, 0.02, 12)),
        quadXY: this._uploadMesh(buildQuadXY(1.0, 1.0)),
        planeXZ: this._uploadMesh(buildPlaneXZ(1.0, 1.0)),
        sphere: this._uploadMesh(buildSphere(0.5, 16, 12)),
        frustum: this._uploadMesh(buildFrustumCone()),
        rockA: this._uploadMesh(buildRock(1.3)),
        rockB: this._uploadMesh(buildRock(4.7)),
        rockC: this._uploadMesh(buildRock(9.2)),
        offroadTerrain: this._uploadMesh(buildTerrainMesh(-20, 30, -22, 16, 112, 76, offroadTerrainY)),
        canyonTerrain: this._uploadMesh(buildTerrainMesh(-22, 28, -22, 16, 98, 72, canyonTerrainY)),
        assemblyFloor: this._uploadMesh(buildPlaneXZ(46, 46)),
      };
    }

    _initSceneProps() {
      // 越野碎石与岩石点缀列表（确定性分布，避免视觉遮挡镜头）
      this.offroadRocks = [
        { x: 0.7, z: -1.45, s: [0.55, 0.36, 0.48], m: "rockA", ry: 0.4 },
        { x: 1.5, z: 1.55, s: [0.42, 0.28, 0.36], m: "rockB", ry: 1.2 },
        { x: 2.3, z: -1.9, s: [0.85, 0.62, 0.72], m: "rockC", ry: 2.1 },
        { x: 3.3, z: -1.55, s: [0.72, 0.48, 0.58], m: "rockA", ry: 0.9 },
        { x: 4.4, z: 1.45, s: [0.5, 0.32, 0.44], m: "rockB", ry: 2.6 },
        { x: 5.55, z: 0.32, s: [0.44, 0.36, 0.46], m: "rockC", ry: 0.3, highlight: true }, // 触发磕碰的标志性凸石
        { x: 6.8, z: -1.7, s: [0.95, 0.65, 0.8], m: "rockA", ry: 1.7 },
        { x: 8.1, z: 1.8, s: [0.62, 0.4, 0.52], m: "rockB", ry: 0.5 },
        { x: 9.4, z: -1.95, s: [1.1, 0.78, 0.9], m: "rockC", ry: 2.3 },
        { x: 11.1, z: -1.6, s: [0.85, 0.55, 0.75], m: "rockA", ry: 1.1 },
        { x: -1.2, z: -2.2, s: [0.9, 0.58, 0.7], m: "rockB", ry: 0.8 },
        { x: 4.9, z: -2.8, s: [1.25, 0.92, 1.0], m: "rockC", ry: 1.9 },
        { x: 8.9, z: -3.2, s: [1.4, 1.05, 1.1], m: "rockA", ry: 0.2 },
      ];
      // 越野路面细碎小石子
      for (let i = 0; i < 24; i++) {
        const rx = -1.5 + i * 0.58 + Math.sin(i * 3.1) * 0.22;
        const rz = (i % 2 === 0 ? 1 : -1) * (0.95 + (i % 5) * 0.26);
        const rs = 0.11 + (i % 3) * 0.05;
        this.offroadRocks.push({
          x: rx, z: rz, s: [rs * 1.3, rs * 0.8, rs], m: i % 2 ? "rockA" : "rockB", ry: i * 0.9,
        });
      }

      // 悬停拍摄场景的背景岩峰与远山灯塔柱
      this.canyonProps = [
        { x: -4.2, z: -4.2, s: [1.8, 1.5, 1.5], m: "rockC", ry: 0.5 },
        { x: 1.6, z: -4.6, s: [2.2, 1.8, 1.7], m: "rockA", ry: 1.4 },
        { x: 7.4, z: -4.4, s: [2.1, 1.65, 1.6], m: "rockB", ry: 2.3 },
        { x: 11.2, z: -3.9, s: [1.7, 1.4, 1.3], m: "rockC", ry: 0.8 },
      ];
    }

    _drawMesh(mesh, modelMat, matProps) {
      const gl = this.gl;
      const loc = this.loc;
      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.posBuf);
      gl.enableVertexAttribArray(loc.aPos);
      gl.vertexAttribPointer(loc.aPos, 3, gl.FLOAT, false, 0, 0);

      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.normBuf);
      gl.enableVertexAttribArray(loc.aNorm);
      gl.vertexAttribPointer(loc.aNorm, 3, gl.FLOAT, false, 0, 0);

      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.uvBuf);
      gl.enableVertexAttribArray(loc.aUv);
      gl.vertexAttribPointer(loc.aUv, 2, gl.FLOAT, false, 0, 0);

      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, mesh.idxBuf);

      gl.uniformMatrix4fv(loc.uModel, false, modelMat);
      gl.uniformMatrix3fv(loc.uNormalMat, false, mat3NormalFromMat4(modelMat));
      const base = matProps.base || [0.82, 0.86, 0.91];
      const emit = matProps.emit || [0, 0, 0];
      gl.uniform3f(loc.uBaseColor, base[0], base[1], base[2]);
      gl.uniform3f(loc.uEmissive, emit[0], emit[1], emit[2]);
      gl.uniform1f(loc.uMetal, matProps.metal ?? 0.35);
      gl.uniform1f(loc.uRough, matProps.rough ?? 0.38);
      gl.uniform1f(loc.uAlpha, matProps.alpha ?? 1.0);
      gl.uniform1f(loc.uMode, matProps.mode ?? 0.0);
      if (matProps.eyeState) {
        const e = matProps.eyeState;
        gl.uniform4f(loc.uEyeState, e[0], e[1], e[2], e[3]);
      }

      if (matProps.transparent) {
        gl.enable(gl.BLEND);
        if (matProps.additive) gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
        else gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
        gl.depthMask(true);
        gl.disable(gl.BLEND);
      } else {
        gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
      }
    }

    /* ---------- 精密 3D 组件绘制（核心 / 弹簧轮足 / 碳纤双涵道翼 / 云台 / 雷达） ---------- */
    _drawMagneticInterface(parentMat, localPos, localRot) {
      const m = mat4Mul(parentMat, composeTRS(localPos, localRot));
      // 凹陷深灰磁吸环座
      this._drawMesh(this.mesh.cyl, mat4Mul(m, mat4Scale(0.56, 0.032, 0.56)), {
        base: [0.18, 0.23, 0.29], metal: 0.72, rough: 0.34,
      });
      // 银色防呆外圈
      this._drawMesh(this.mesh.ringThin, mat4Mul(m, mat4Translate(0, 0.012, 0)), {
        base: [0.76, 0.82, 0.88], metal: 0.85, rough: 0.22,
      });
      // 12 颗镀金 Pogo-Pin 触点
      this._drawMesh(this.mesh.pogoPins, mat4Mul(m, mat4Translate(0, 0.02, 0)), {
        base: [0.95, 0.74, 0.32], emit: [0.16, 0.10, 0.02], metal: 0.92, rough: 0.18,
      });
    }

    _drawWheelLeg(parentMat, sideSign, cfg) {
      // sideSign: -1 左面(-Z 或 -X，在机器人局部坐标中我们统一：+X 前进、+Y 向上、+Z 朝右轮、-Z 朝左轮！)
      // 机器人局部坐标系定义（非常重要！）：
      //   +X = 机身正前方（镜头与表情屏朝 +X！）
      //   +Y = 机身正上方（飞行翼/云台装在 +Y 顶面！）
      //   +Z = 机身右侧（右轮足装在 +Z 面），-Z = 机身左侧（左轮足装在 -Z 面）
      const attach = cfg.attachOffset || 0;
      const comp = clamp(cfg.compression ?? 0.25, 0, 1);
      const hipAng = cfg.hipAngle ?? 0.24; // 正值代表腿向后斜摆
      const spin = cfg.wheelSpin ?? 0;

      // 髋部磁吸圆座法兰
      const zFace = sideSign * (0.43 + attach);
      const hipBase = mat4Mul(parentMat, composeTRS([0, -0.02, zFace], [sideSign * Math.PI * 0.5, 0, 0]));
      this._drawMesh(this.mesh.cyl, mat4Mul(hipBase, mat4Scale(0.46, 0.075, 0.46)), {
        base: [0.22, 0.28, 0.35], metal: 0.76, rough: 0.3,
      });
      this._drawMesh(this.mesh.ringThin, mat4Mul(hipBase, mat4Translate(0, 0.02, 0)), {
        base: [0.85, 0.68, 0.35], metal: 0.9, rough: 0.22,
      });

      // 外伸旋转关节轴毂
      const hubMat = mat4Mul(parentMat, composeTRS([0, -0.02, sideSign * (0.50 + attach)], [0, 0, hipAng]));
      this._drawMesh(this.mesh.cyl, mat4Mul(hubMat, composeTRS([0, 0, sideSign * 0.05], [Math.PI * 0.5, 0, 0], [0.22, 0.14, 0.22])), {
        base: [0.68, 0.74, 0.80], metal: 0.84, rough: 0.25,
      });

      // 连杆与弹簧减震器长度随压缩动态变化
      const legLen = lerp(0.62, 0.39, comp);
      const wheelLocalY = -legLen;
      const wheelLocalZ = sideSign * 0.16;

      // 主金属斜支撑杆（双侧护杆）
      const strutMidY = wheelLocalY * 0.5;
      this._drawMesh(this.mesh.cyl, mat4Mul(hubMat, composeTRS([-0.055, strutMidY, sideSign * 0.06], [0, 0, 0.08], [0.062, legLen, 0.062])), {
        base: [0.76, 0.82, 0.88], metal: 0.86, rough: 0.24,
      });
      // 减震芯轴（橙金阳极氧化细轴）
      this._drawMesh(this.mesh.cyl, mat4Mul(hubMat, composeTRS([0.045, strutMidY, sideSign * 0.07], [0, 0, -0.06], [0.045, legLen * 0.92, 0.045])), {
        base: [0.95, 0.56, 0.28], metal: 0.82, rough: 0.26,
      });
      // 真实 3D 螺旋减震弹簧（随压缩动态压扁！）
      this._drawMesh(this.mesh.spring, mat4Mul(hubMat, composeTRS([0.045, strutMidY, sideSign * 0.07], [0, 0, -0.06], [1.0, legLen / 0.44, 1.0])), {
        base: [0.85, 0.90, 0.95], metal: 0.9, rough: 0.18,
      });

      // 下端转向叉与轮轴座
      const axleMat = mat4Mul(hubMat, composeTRS([0, wheelLocalY, wheelLocalZ], [0, 0, -spin]));
      // 深炭黑越野橡胶轮胎本体（高粗糙度杜绝泛蓝）
      const tireRot = mat4Mul(axleMat, mat4RotX(Math.PI * 0.5));
      this._drawMesh(this.mesh.tireBody, tireRot, {
        base: [0.026, 0.032, 0.040], metal: 0.02, rough: 0.92,
      });
      // 18 组立体交错炭黑越野胎纹块
      this._drawMesh(this.mesh.tireTread, axleMat, {
        base: [0.018, 0.022, 0.028], metal: 0.02, rough: 0.95,
      });
      // 深钛灰金属轮辋与清晰外露的 5 辐合金轮毂
      this._drawMesh(this.mesh.cyl, mat4Mul(tireRot, mat4Scale(0.32, 0.10, 0.32)), {
        base: [0.09, 0.12, 0.16], metal: 0.78, rough: 0.32,
      });
      this._drawMesh(this.mesh.ringThin, mat4Mul(tireRot, composeTRS([0, sideSign * 0.055, 0], null, [0.64, 0.65, 0.64])), {
        base: [0.58, 0.64, 0.72], metal: 0.88, rough: 0.22,
      });
      this._drawMesh(this.mesh.spokes, mat4Mul(axleMat, mat4Translate(0, 0, sideSign * 0.055)), {
        base: [0.76, 0.82, 0.88], metal: 0.9, rough: 0.18,
      });
      // 轮轴中心青色光环饰盖
      this._drawMesh(this.mesh.cyl, mat4Mul(tireRot, composeTRS([0, sideSign * 0.075, 0], null, [0.10, 0.03, 0.10])), {
        base: [0.22, 0.78, 0.98], emit: [0.16, 0.54, 0.76], metal: 0.5, rough: 0.2,
      });
    }

    _drawDuctedWing(parentMat, wingCfg, t) {
      const attach = wingCfg.attachOffset || 0;
      const spin = wingCfg.rotorAngle ?? (t * 28);
      const power = clamp(wingCfg.power ?? 0, 0, 1);
      const tilt = wingCfg.tilt ?? 0;

      const wm = mat4Mul(parentMat, composeTRS([0, 0.50 + attach, 0], [0, 0, tilt]));

      // 中央快拆磁吸颈座
      this._drawMesh(this.mesh.cyl, mat4Mul(wm, composeTRS([0, -0.04, 0], null, [0.44, 0.11, 0.44])), {
        base: [0.2, 0.26, 0.33], metal: 0.78, rough: 0.3,
      });
      // 顶部状态灯环
      this._drawMesh(this.mesh.ringThin, mat4Mul(wm, composeTRS([0, 0.05, 0], null, [0.78, 0.7, 0.78])), {
        base: [0.35, 0.85, 1.0], emit: [0.25 + 0.45 * power, 0.65 + 0.3 * power, 0.95], metal: 0.4, rough: 0.2,
      });

      // 一体式碳纤维双翼桥架（沿 ±Z 伸出左右双涵道）
      this._drawMesh(this.mesh.box, mat4Mul(wm, composeTRS([0, 0.06, 0], null, [0.34, 0.085, 1.16])), {
        mode: 4.0, base: [0.14, 0.17, 0.2], metal: 0.45, rough: 0.28,
      });
      // 中央空气动力导流罩
      this._drawMesh(this.mesh.box, mat4Mul(wm, composeTRS([0.04, 0.09, 0], [0, 0, -0.08], [0.46, 0.11, 0.36])), {
        mode: 4.0, base: [0.16, 0.19, 0.23], metal: 0.45, rough: 0.25,
      });

      // 左右碳纤维涵道保护罩与高速旋转双桨
      for (const s of [-1, 1]) {
        const dz = s * 0.76;
        const ductMat = mat4Mul(wm, composeTRS([0, 0.075, dz], [s * 0.06, 0, 0]));
        // 碳纤维圆环涵道
        this._drawMesh(this.mesh.ringDuct, ductMat, {
          mode: 4.0, base: [0.14, 0.17, 0.21], metal: 0.46, rough: 0.24,
        });
        // 涵道外缘微发光青色边圈
        this._drawMesh(this.mesh.ringWave, mat4Mul(ductMat, composeTRS([0, 0.045, 0], null, [0.77, 0.85, 0.77])), {
          base: [0.32, 0.84, 1.0], emit: [0.14 + 0.45 * power, 0.48 + 0.42 * power, 0.7 + 0.3 * power],
          metal: 0.2, rough: 0.2,
        });
        // 中心电机毂
        this._drawMesh(this.mesh.cyl, mat4Mul(ductMat, mat4Scale(0.14, 0.12, 0.14)), {
          base: [0.72, 0.78, 0.85], metal: 0.88, rough: 0.2,
        });
        // 4 叶螺旋桨
        const rotSign = s > 0 ? 1 : -1;
        for (let b = 0; b < 4; b++) {
          const ba = spin * rotSign + b * Math.PI * 0.5;
          this._drawMesh(this.mesh.box, mat4Mul(ductMat, composeTRS([0, 0.02, 0], [0, ba, 0.18], [0.62, 0.015, 0.072])), {
            base: [0.22, 0.28, 0.35], metal: 0.65, rough: 0.3,
          });
        }
        // 高速动态模糊桨盘光环 & 向下青色涡流气流环
        if (power > 0.08) {
          this._drawMesh(this.mesh.planeXZ, mat4Mul(ductMat, composeTRS([0, 0.022, 0], null, [0.72, 1, 0.72])), {
            mode: 5.0, base: [0.35, 0.86, 1.0], emit: [0.25, 0.7, 0.95],
            rough: 0.8, alpha: 0.26 * power, transparent: true, additive: true,
          });
          // 3 层滚动向下的青色下洗涡流环
          for (let k = 0; k < 3; k++) {
            const prog = (t * 2.4 + k / 3 + (s > 0 ? 0.17 : 0)) % 1.0;
            const wy = -0.14 - prog * 1.15;
            const wr = 0.64 + prog * 0.46;
            const wa = Math.sin(prog * Math.PI) * 0.48 * power;
            this._drawMesh(this.mesh.ringWave, mat4Mul(ductMat, composeTRS([0, wy, 0], null, [wr, 0.7, wr])), {
              mode: 5.0, base: [0.36, 0.88, 1.0], emit: [0.3, 0.8, 1.0],
              rough: 0.0, alpha: wa, transparent: true, additive: true,
            });
          }
        }
      }
    }

    _drawTopAccessory(parentMat, type, attachOffset = 0, yaw = 0, t = 0) {
      const m = mat4Mul(parentMat, composeTRS([0, 0.46 + attachOffset, 0], [0, yaw, 0]));
      if (type === "gimbal") {
        // 磁吸两轴微云台跟拍相机（还原 team.webp 头部顶置云台）
        this._drawMesh(this.mesh.cyl, mat4Mul(m, mat4Scale(0.32, 0.08, 0.32)), {
          base: [0.2, 0.25, 0.31], metal: 0.76, rough: 0.3,
        });
        this._drawMesh(this.mesh.box, mat4Mul(m, composeTRS([-0.03, 0.14, 0], null, [0.09, 0.22, 0.26])), {
          base: [0.24, 0.3, 0.37], metal: 0.7, rough: 0.32,
        });
        this._drawMesh(this.mesh.box, mat4Mul(m, composeTRS([0.05, 0.23, 0], null, [0.24, 0.22, 0.22])), {
          base: [0.12, 0.15, 0.19], metal: 0.45, rough: 0.35,
        });
        // 镜头圆筒与蓝紫镀膜
        this._drawMesh(this.mesh.cyl, mat4Mul(m, composeTRS([0.18, 0.23, 0], [0, 0, Math.PI * 0.5], [0.15, 0.08, 0.15])), {
          base: [0.08, 0.14, 0.24], emit: [0.12, 0.45, 0.75], metal: 0.9, rough: 0.15,
        });
        // 红色 REC 状态指示点
        const blink = 0.5 + 0.5 * Math.sin(t * 7);
        this._drawMesh(this.mesh.sphere, mat4Mul(m, composeTRS([0.14, 0.32, 0.07], null, [0.04, 0.04, 0.04])), {
          base: [1, 0.25, 0.2], emit: [0.95 * blink, 0.16 * blink, 0.12 * blink],
        });
      } else if (type === "lidar") {
        // 顶部扩展电池 / 激光雷达圆盘模块（还原 team.webp 尾部顶置圆盘）
        this._drawMesh(this.mesh.cyl, mat4Mul(m, composeTRS([0, 0.05, 0], null, [0.54, 0.14, 0.54])), {
          base: [0.14, 0.18, 0.23], metal: 0.52, rough: 0.34,
        });
        this._drawMesh(this.mesh.ringThin, mat4Mul(m, composeTRS([0, 0.12, 0], null, [0.82, 0.6, 0.82])), {
          base: [0.4, 0.85, 1.0], emit: [0.18, 0.56, 0.75],
        });
      }
    }

    // 统一绘制一颗完整（或局部拆解）的魔方机器人
    _drawCubeRobot(cfg, t) {
      const rootMat = composeTRS(cfg.pos, cfg.rot, cfg.scale);
      const blinkAuto = Math.pow(Math.max(0, Math.sin(t * 0.95 + (cfg.blinkPhase || 0))), 38);
      const eyeState = [
        Math.max(blinkAuto, cfg.blink || 0),
        cfg.lookX || 0,
        cfg.lookY || 0,
        cfg.expr ?? 0,
      ];

      // 1. 切角多面体魔方主体（珍珠白/拉丝钛银外壳，26 面无穿模完整倒角）
      this._drawMesh(this.mesh.cubeCore, rootMat, {
        base: cfg.bodyTint || [0.85, 0.89, 0.93],
        metal: 0.64,
        rough: 0.24,
      });

      // 2. 六面标准化磁吸接口环（顶、底、后、左右，正面按需显示表情屏）
      this._drawMagneticInterface(rootMat, [0, 0.42, 0], [0, 0, 0]);                    // +Y 顶面
      this._drawMagneticInterface(rootMat, [0, -0.42, 0], [Math.PI, 0, 0]);             // -Y 底面
      this._drawMagneticInterface(rootMat, [-0.42, 0, 0], [0, 0, Math.PI * 0.5]);       // -X 背面
      if (cfg.showSideInterfaces) {
        this._drawMagneticInterface(rootMat, [0, 0, 0.42], [Math.PI * 0.5, 0, 0]);      // +Z 右面
        this._drawMagneticInterface(rootMat, [0, 0, -0.42], [-Math.PI * 0.5, 0, 0]);    // -Z 左面
        this._drawMagneticInterface(rootMat, [0.42, 0, 0], [0, 0, -Math.PI * 0.5]);     // +X 正面底槽
      }

      // 3. 正面磁吸黑晶表情屏 + 光学镜头模块（朝向 +X）
      if (cfg.hasFace !== false) {
        const faceOff = cfg.faceOffset || 0;
        const faceMat = mat4Mul(rootMat, composeTRS([0.428 + faceOff, 0, 0], [0, Math.PI * 0.5, 0]));
        // 屏幕外框厚度
        this._drawMesh(this.mesh.box, mat4Mul(faceMat, composeTRS([0, 0, -0.022], null, [0.64, 0.64, 0.045])), {
          base: [0.06, 0.09, 0.13], metal: 0.62, rough: 0.25,
        });
        // 发光像素点阵 OLED 屏面
        this._drawMesh(this.mesh.quadXY, mat4Mul(faceMat, composeTRS([0, 0, 0.005], null, [0.60, 0.60, 1.0])), {
          mode: 3.0, eyeState, alpha: 1.0,
        });
      }

      // 4. 左右弹簧连杆越野轮足
      if (cfg.leftLeg) this._drawWheelLeg(rootMat, -1, cfg.leftLeg);
      if (cfg.rightLeg) this._drawWheelLeg(rootMat, 1, cfg.rightLeg);

      // 5. 顶面磁吸双涵道飞行翼
      if (cfg.wing) this._drawDuctedWing(rootMat, cfg.wing, t);

      // 6. 顶面磁吸扩展配件（云台相机 / 雷达）
      if (cfg.topAcc) {
        this._drawTopAccessory(rootMat, cfg.topAcc.type, cfg.topAcc.offset || 0, cfg.topAcc.yaw || 0, t);
      }

      // 7. 磁吸对接脉冲波纹环
      if (cfg.snapPulse && cfg.snapPulse.alpha > 0.02) {
        const sp = cfg.snapPulse;
        const pm = mat4Mul(rootMat, composeTRS(sp.pos || [0, 0, 0], sp.rot || [0, 0, 0], [sp.scale, sp.scale, sp.scale]));
        this._drawMesh(this.mesh.ringWave, pm, {
          mode: 5.0,
          base: sp.color || [0.36, 0.88, 1.0],
          emit: sp.color || [0.36, 0.88, 1.0],
          rough: 0.0,
          alpha: sp.alpha,
          transparent: true,
          additive: true,
        });
      }

      // 8. 地面接触软阴影圆盘
      if (cfg.shadowY !== undefined) {
        const hAbove = Math.max(0, cfg.pos[1] - cfg.shadowY);
        const sSize = lerp(1.65, 2.55, clamp(hAbove / 3.5, 0, 1));
        const sAlpha = lerp(0.56, 0.14, clamp(hAbove / 4.2, 0, 1));
        this._drawMesh(
          this.mesh.planeXZ,
          composeTRS([cfg.pos[0], cfg.shadowY + 0.03, cfg.pos[2]], null, [sSize, 1, sSize]),
          { mode: 5.0, base: [0.01, 0.02, 0.04], emit: [0, 0, 0], rough: 0.9, alpha: sAlpha, transparent: true },
        );
      }
    }

    // 绘制被跟拍的 3D 发光轮廓探索者（奔跑/徒步动态步态）
    _drawHiker(pos, yaw, t) {
      const m = composeTRS(pos, [0, yaw, 0]);
      const matBody = {
        base: [0.22, 0.34, 0.46],
        emit: [0.12, 0.38, 0.56],
        metal: 0.3,
        rough: 0.42,
      };
      const accent = {
        base: [0.45, 0.88, 1.0],
        emit: [0.32, 0.78, 0.98],
      };
      const stride = Math.sin(t * 7.2);
      const bob = Math.abs(Math.cos(t * 7.2)) * 0.07;
      // 头部 + 发光头环
      this._drawMesh(this.mesh.sphere, mat4Mul(m, composeTRS([0, 1.56 + bob, 0], null, [0.24, 0.26, 0.24])), matBody);
      this._drawMesh(this.mesh.ringThin, mat4Mul(m, composeTRS([0, 1.58 + bob, 0], null, [0.5, 0.5, 0.5])), accent);
      // 躯干与双肩背包
      this._drawMesh(this.mesh.box, mat4Mul(m, composeTRS([0, 1.12 + bob, 0], [0, 0, -0.08], [0.24, 0.54, 0.36])), matBody);
      this._drawMesh(this.mesh.box, mat4Mul(m, composeTRS([-0.17, 1.18 + bob, 0], null, [0.16, 0.38, 0.28])), {
        base: [0.95, 0.58, 0.3], emit: [0.22, 0.12, 0.04],
      });
      // 四肢动态摆动
      for (const s of [-1, 1]) {
        const legAng = stride * 0.52 * s;
        const armAng = -stride * 0.56 * s;
        const legM = mat4Mul(m, composeTRS([0, 0.82 + bob, s * 0.11], [0, 0, legAng]));
        this._drawMesh(this.mesh.cyl, mat4Mul(legM, composeTRS([0, -0.39, 0], null, [0.11, 0.78, 0.11])), matBody);
        const armM = mat4Mul(m, composeTRS([0, 1.32 + bob, s * 0.23], [0, 0, armAng]));
        this._drawMesh(this.mesh.cyl, mat4Mul(armM, composeTRS([0, -0.26, 0], null, [0.09, 0.54, 0.09])), matBody);
      }
      // 脚下智能追踪锁定环
      this._drawMesh(this.mesh.ringWave, mat4Mul(m, composeTRS([0, 0.06, 0], [0, t * 1.4, 0], [1.28, 0.8, 1.28])), {
        mode: 5.0, base: [0.35, 0.92, 0.88], emit: [0.3, 0.85, 0.8], rough: 0.0, alpha: 0.62, transparent: true, additive: true,
      });
    }

    // 绘制两点之间的全息引导连接线
    _drawBeam(pA, pB, radius, color, alpha) {
      const d = v3Sub(pB, pA);
      const len = Math.hypot(d[0], d[1], d[2]);
      if (len < 0.01) return;
      const mid = [(pA[0] + pB[0]) * 0.5, (pA[1] + pB[1]) * 0.5, (pA[2] + pB[2]) * 0.5];
      const yaw = Math.atan2(d[0], d[2]);
      const horiz = Math.hypot(d[0], d[2]);
      const pitch = Math.atan2(horiz, d[1]);
      let m = mat4Translate(mid[0], mid[1], mid[2]);
      m = mat4Mul(m, mat4RotY(yaw));
      m = mat4Mul(m, mat4RotX(pitch));
      m = mat4Mul(m, mat4Scale(radius, len, radius));
      this._drawMesh(this.mesh.cylOpen, m, {
        mode: 5.0, base: color, emit: color, rough: 0.0, alpha, transparent: true, additive: true,
      });
    }

    /* ==================== 主渲染入口：按片号渲染单帧 ==================== */
    renderReel(reelId, t, orbit = { yaw: 0, pitch: 0, zoom: 1 }) {
      if (!this.ready) return null;
      const gl = this.gl;
      gl.viewport(0, 0, this.width, this.height);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.disable(gl.CULL_FACE);

      const aspect = this.width / this.height;
      const proj = mat4Perspective((38 * Math.PI) / 180, aspect, 0.1, 80.0);
      gl.useProgram(this.prog);
      gl.uniformMatrix4fv(this.loc.uProj, false, proj);
      gl.uniform1f(this.loc.uTime, t);

      let frameInfo;
      if (reelId === "offroad") frameInfo = this._renderOffroad(t, orbit);
      else if (reelId === "assembly") frameInfo = this._renderAssembly(t, orbit);
      else frameInfo = this._renderHovercam(t, orbit);

      return frameInfo;
    }

    _applyCamera(eye, target, orbit, fogCol, fogDens, clearCol, keyDir) {
      const gl = this.gl;
      let finalEye = eye;
      let finalTarget = target;
      if (orbit) {
        // 支持水平构图偏移（如首屏将主体移到右侧 65% 黄金位置，给左侧标题留出呼吸空间）
        if (Math.abs(orbit.panX || 0) > 1e-4) {
          const fwd = v3Norm(v3Sub(target, eye));
          const right = v3Norm(v3Cross(fwd, [0, 1, 0]));
          const shift = orbit.panX;
          finalEye = [eye[0] + right[0] * shift, eye[1] + right[1] * shift, eye[2] + right[2] * shift];
          finalTarget = [target[0] + right[0] * shift, target[1] + right[1] * shift, target[2] + right[2] * shift];
        }
        if (Math.abs(orbit.yaw || 0) > 1e-4 || Math.abs(orbit.pitch || 0) > 1e-4 || Math.abs((orbit.zoom ?? 1) - 1) > 1e-4) {
          const off = v3Sub(finalEye, finalTarget);
          const r = Math.hypot(off[0], off[1], off[2]) * clamp(orbit.zoom ?? 1, 0.65, 1.55);
          const theta = Math.atan2(off[2], off[0]) + (orbit.yaw || 0);
          let phi = Math.acos(clamp(off[1] / (Math.hypot(off[0], off[1], off[2]) || 1), -0.98, 0.98)) + (orbit.pitch || 0);
          phi = clamp(phi, 0.25, 1.48);
          finalEye = [
            finalTarget[0] + r * Math.sin(phi) * Math.cos(theta),
            finalTarget[1] + r * Math.cos(phi),
            finalTarget[2] + r * Math.sin(phi) * Math.sin(theta),
          ];
        }
      }

      gl.clearColor(clearCol[0], clearCol[1], clearCol[2], 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const view = mat4LookAt(finalEye, finalTarget, [0, 1, 0]);
      gl.uniformMatrix4fv(this.loc.uView, false, view);
      gl.uniform3f(this.loc.uCamPos, finalEye[0], finalEye[1], finalEye[2]);
      gl.uniform3f(this.loc.uKeyDir, keyDir[0], keyDir[1], keyDir[2]);
      gl.uniform3f(this.loc.uFogColor, fogCol[0], fogCol[1], fogCol[2]);
      gl.uniform1f(this.loc.uFogDensity, fogDens);
      return { eye: finalEye, target: finalTarget };
    }

    /* ---------- 短片 01：轮式越野地行进 ---------- */
    _renderOffroad(t, orbit) {
      let rx, rz, ry, pitch, roll, yaw, compL, compR, hipL, hipR, wheelSpin, expr, torque, actIdx;
      let forceArc = 0;

      if (t < 3.0) {
        // 第 1 幕：碎石坡高速压弯疾行，左右弹簧随地面起伏独立伸缩
        const u = t / 3.0;
        rx = lerp(-0.6, 2.35, u);
        rz = Math.sin(rx * 0.65) * 0.42;
        const gL = offroadTerrainY(rx, rz - 0.56);
        const gR = offroadTerrainY(rx, rz + 0.56);
        const gC = (gL + gR) * 0.5;
        compL = clamp(0.28 + (gL - gC) * 1.45 + Math.sin(t * 14) * 0.08, 0.05, 0.92);
        compR = clamp(0.28 + (gR - gC) * 1.45 + Math.cos(t * 14) * 0.08, 0.05, 0.92);
        ry = gC + 0.88 - (compL + compR) * 0.1;
        pitch = -0.14 - Math.sin(t * 9) * 0.03; // 倒立摆前倾加速（绕 Z 轴负角前倾）
        roll = (gL - gR) * 0.42;
        yaw = -Math.atan2(Math.cos(rx * 0.65) * 0.65 * 0.42, 1);
        hipL = 0.25 + compL * 0.25;
        hipR = 0.25 + compR * 0.25;
        wheelSpin = rx * 3.1;
        expr = 1;
        torque = 0.82 + Math.abs(Math.sin(t * 9)) * 0.35;
        actIdx = 0;
      } else if (t < 6.0) {
        // 第 2 幕：冲上斜坡跳台腾空跃障 → 落地高阻尼弹簧深压缓冲
        const u = (t - 3.0) / 3.0;
        rx = lerp(2.35, 5.45, u);
        rz = lerp(Math.sin(2.35 * 0.65) * 0.42, 0.16, smooth(u));
        const gC = offroadTerrainY(rx, rz);
        const jumpWindow = clamp((u - 0.26) / 0.46, 0, 1);
        const airArc = u > 0.26 && u < 0.72 ? Math.sin(jumpWindow * Math.PI) * 1.15 : 0;
        const landImpact = u >= 0.72 ? Math.exp(-(u - 0.72) * 11) * Math.sin((u - 0.72) * 26) : 0;
        compL = airArc > 0.05 ? 0.55 : clamp(0.32 + Math.max(0, landImpact) * 0.62, 0.08, 0.96);
        compR = compL;
        ry = gC + 0.86 + airArc - Math.max(0, landImpact) * 0.22;
        pitch = airArc > 0.05 ? lerp(0.28, -0.22, jumpWindow) : -0.15 + landImpact * 0.22;
        roll = Math.sin(u * Math.PI * 2) * 0.06;
        yaw = -0.05;
        hipL = airArc > 0.05 ? 0.55 : 0.28 + Math.max(0, landImpact) * 0.35;
        hipR = hipL;
        wheelSpin = rx * 3.2;
        expr = airArc > 0.2 ? 3 : 1;
        torque = airArc > 0.05 ? 0.25 : 1.15 + Math.abs(landImpact) * 1.3;
        actIdx = 1;
      } else if (t < 9.2) {
        // 第 3 幕：磕碰凸石向前侧翻卸力 → 弹簧轮腿脉冲反撑地面弹起自平衡！
        const u = (t - 6.0) / 3.2;
        if (u < 0.38) {
          // 绊石翻滚落地
          const k = u / 0.38;
          rx = lerp(5.45, 6.28, smooth(k));
          rz = lerp(0.16, 0.05, k);
          const gC = offroadTerrainY(rx, rz);
          const hop = Math.sin(k * Math.PI) * 0.52;
          ry = lerp(gC + 0.84, gC + 0.44, smooth(k)) + hop;
          pitch = lerp(-0.15, -1.52, smoother(k)); // 向前扣翻
          roll = Math.sin(k * Math.PI) * 0.35;
          yaw = lerp(-0.05, 0.14, k);
          compL = lerp(0.3, 0.65, k);
          compR = lerp(0.3, 0.52, k);
          hipL = lerp(0.25, -0.65, k);
          hipR = lerp(0.25, -0.55, k);
          wheelSpin = 5.45 * 3.2 + k * 2.2;
          expr = 2; // > < 惊讶微表情
          torque = 0.2;
        } else if (u < 0.52) {
          // 触地蓄力准备反撑
          const k = (u - 0.38) / 0.14;
          rx = 6.28;
          rz = 0.05;
          const gC = offroadTerrainY(rx, rz);
          ry = gC + 0.44;
          pitch = -1.52 + Math.sin(k * Math.PI) * 0.08;
          roll = 0.06;
          yaw = 0.14;
          compL = compR = lerp(0.62, 0.88, smooth(k));
          hipL = hipR = lerp(-0.62, 0.88, smooth(k)); // 轮腿收向身前准备发力撑地
          wheelSpin = 5.45 * 3.2 + 2.2;
          expr = 2;
          torque = lerp(0.3, 1.4, k);
        } else {
          // 轮腿瞬间强力反撑弹起恢复直立！
          const k = (u - 0.52) / 0.48;
          rx = lerp(6.28, 7.25, smoother(k));
          rz = lerp(0.05, -0.08, k);
          const gC = offroadTerrainY(rx, rz);
          const pop = Math.sin(clamp(k / 0.62, 0, 1) * Math.PI) * 0.56;
          ry = lerp(gC + 0.44, gC + 0.87, smooth(clamp(k / 0.62, 0, 1))) + pop;
          pitch = lerp(-1.52, -0.1, easeOutBack(clamp(k / 0.72, 0, 1)));
          roll = lerp(0.06, 0, k);
          yaw = lerp(0.14, 0.0, k);
          compL = compR = lerp(0.88, 0.24, smooth(k));
          hipL = hipR = lerp(0.88, 0.26, smooth(k));
          wheelSpin = 5.45 * 3.2 + 2.2 + k * 4.5;
          expr = k < 0.45 ? 1 : 0;
          torque = lerp(2.85, 0.75, k);
          forceArc = k < 0.62 ? Math.sin((k / 0.62) * Math.PI) : 0;
        }
        actIdx = 2;
      } else {
        // 第 4 幕：恢复高速压弯巡航冲刺
        const u = (t - 9.2) / 2.8;
        rx = lerp(7.25, 11.4, smooth(u));
        rz = Math.sin((rx - 7.25) * 0.72) * 0.68;
        const gL = offroadTerrainY(rx, rz - 0.56);
        const gR = offroadTerrainY(rx, rz + 0.56);
        const gC = (gL + gR) * 0.5;
        compL = clamp(0.26 + (gL - gC) * 1.2 + Math.sin(t * 15) * 0.07, 0.08, 0.85);
        compR = clamp(0.26 + (gR - gC) * 1.2 + Math.cos(t * 15) * 0.07, 0.08, 0.85);
        ry = gC + 0.88 - (compL + compR) * 0.08;
        pitch = -0.17;
        roll = -Math.cos((rx - 7.25) * 0.72) * 0.16; // 主动向弯心压弯！
        yaw = -Math.atan2(Math.cos((rx - 7.25) * 0.72) * 0.72 * 0.68, 1);
        hipL = 0.28;
        hipR = 0.28;
        wheelSpin = rx * 3.4;
        expr = 0;
        torque = 0.92 + Math.abs(Math.sin(t * 8)) * 0.28;
        actIdx = 3;
      }

      // 电影动态分镜相机（4 幕平滑推拉切换）
      let camEye, camTarget;
      if (t < 3.0) {
        const u = t / 3.0;
        camEye = [rx + lerp(2.55, 2.05, u), ry + lerp(0.55, 0.92, u), rz + lerp(2.65, 3.0, u)];
        camTarget = [rx + 0.25, ry - 0.08, rz];
      } else if (t < 6.0) {
        const u = smooth((t - 3.0) / 3.0);
        camEye = [rx + lerp(2.05, 1.4, u), ry + lerp(0.92, 1.35, u), rz + lerp(3.0, 3.85, u)];
        camTarget = [rx + 0.15, ry - 0.05, rz];
      } else if (t < 9.2) {
        const u = smooth((t - 6.0) / 3.2);
        camEye = [rx + lerp(1.4, 2.25, u), ry + lerp(1.35, 0.85, u), rz + lerp(3.85, 2.85, u)];
        camTarget = [rx + 0.1, ry - 0.06, rz];
      } else {
        const u = smooth((t - 9.2) / 2.8);
        camEye = [rx + lerp(2.25, -1.85, u), ry + lerp(0.85, 1.55, u), rz + lerp(2.85, 3.5, u)];
        camTarget = [rx + 0.4, ry - 0.04, rz];
      }

      this._applyCamera(camEye, camTarget, orbit, [0.022, 0.044, 0.075], 0.068, [0.018, 0.036, 0.064], [0.55, 0.82, 0.45]);

      // 1. 深邃暗夜起伏 3D 越野山地地形
      this._drawMesh(this.mesh.offroadTerrain, mat4Identity(), {
        mode: 2.0, base: [0.032, 0.052, 0.078], metal: 0.14, rough: 0.84,
      });

      // 2. 散落岩石与绊脚凸石
      for (const rk of this.offroadRocks) {
        const gy = offroadTerrainY(rk.x, rk.z);
        this._drawMesh(this.mesh[rk.m], composeTRS([rk.x, gy + rk.s[1] * 0.22, rk.z], [0, rk.ry, 0], rk.s), {
          base: rk.highlight ? [0.16, 0.18, 0.22] : [0.058, 0.078, 0.105],
          emit: rk.highlight ? [0.22, 0.11, 0.03] : [0, 0, 0],
          metal: 0.16,
          rough: 0.82,
        });
      }

      // 3. 越野魔方精灵主体
      const shadowY = offroadTerrainY(rx, rz);
      this._drawCubeRobot({
        pos: [rx, ry, rz],
        rot: [roll, yaw, pitch],
        expr,
        lookX: 0.04,
        leftLeg: { compression: compL, hipAngle: hipL, wheelSpin },
        rightLeg: { compression: compR, hipAngle: hipR, wheelSpin },
        shadowY,
        snapPulse: forceArc > 0.05 ? {
          pos: [0, -0.32, 0],
          rot: [Math.PI * 0.5, 0, 0],
          scale: 0.95 + forceArc * 1.15,
          alpha: forceArc * 0.48,
          color: [1.0, 0.56, 0.22],
        } : null,
      }, t);

      // 4. 车轮后方扬尘光粒与车辙轨迹点
      const speedActive = actIdx !== 2 || t > 8.1;
      if (speedActive) {
        for (let i = 0; i < 10; i++) {
          const age = (t * 2.1 + i * 0.19) % 1.0;
          const px = rx - 0.35 - age * 1.65;
          const pz = rz + (i % 2 === 0 ? 0.56 : -0.56) + Math.sin(i * 4.3) * 0.15;
          const py = offroadTerrainY(px, pz) + 0.08 + age * 0.45;
          const ps = (0.045 + age * 0.09) * (1 - age * 0.4);
          this._drawMesh(this.mesh.sphere, composeTRS([px, py, pz], null, [ps, ps, ps]), {
            mode: 5.0,
            base: [0.42, 0.78, 0.96],
            emit: [0.22, 0.55, 0.72],
            rough: 0.85,
            alpha: (1 - age) * 0.38,
            transparent: true,
            additive: true,
          });
        }
      }

      const pitchDeg = Math.round((-pitch * 180) / Math.PI);
      const compPct = Math.round(((compL + compR) * 0.5) * 100);
      return {
        actIdx,
        metrics: [
          `${pitchDeg >= 0 ? "+" : ""}${pitchDeg}°`,
          `${compPct}%`,
          `${torque.toFixed(2)} N·m`,
        ],
      };
    }

    /* ---------- 短片 02：魔方变形组装 ---------- */
    _renderAssembly(t, orbit) {
      let actIdx, modCount, busText, modeLabel;
      let camEye, camTarget;

      if (t < 3.0) {
        // 第 1 幕：六面魔方核心悬浮自转 + 精密爆炸分解视图
        const u = t / 3.0;
        const exp = lerp(0.95, 0.58, smooth(u));
        const rotY = -0.55 + u * 1.45;
        camEye = [Math.cos(rotY) * 3.55, 1.75 + Math.sin(u * Math.PI) * 0.25, Math.sin(rotY) * 3.55];
        camTarget = [0, 1.05, 0];
        this._applyCamera(camEye, camTarget, orbit, [0.024, 0.052, 0.092], 0.036, [0.02, 0.042, 0.075], [0.5, 0.88, 0.55]);
        this._drawMesh(this.mesh.assemblyFloor, mat4Identity(), { mode: 1.0, metal: 0.5, rough: 0.3 });

        const hoverY = 1.18 + Math.sin(t * 2.8) * 0.06;
        // 主核心悬浮 + 四大配件同步展开
        this._drawCubeRobot({
          pos: [0, hoverY, 0],
          rot: [0.08 * Math.sin(t * 1.8), u * 0.55, 0],
          showSideInterfaces: true,
          faceOffset: exp * 0.82,
          expr: 3,
          leftLeg: { attachOffset: exp * 0.88, compression: 0.22, hipAngle: 0.16, wheelSpin: t * 0.7 },
          rightLeg: { attachOffset: exp * 0.88, compression: 0.22, hipAngle: 0.16, wheelSpin: t * 0.7 },
          wing: { attachOffset: exp * 0.92, power: 0.04, rotorAngle: t * 2.5 },
          shadowY: 0,
        }, t);

        // 全息磁力对接引导线
        const cPos = [0, hoverY, 0];
        const alphaL = 0.55 + 0.25 * Math.sin(t * 8);
        this._drawBeam(cPos, [0, hoverY + 0.62 + exp * 0.88, 0], 0.016, [0.38, 0.86, 1.0], alphaL);
        this._drawBeam(cPos, [0, hoverY, 0.5 + exp * 0.88], 0.016, [0.38, 0.86, 1.0], alphaL);
        this._drawBeam(cPos, [0, hoverY, -(0.5 + exp * 0.88)], 0.016, [0.38, 0.86, 1.0], alphaL);
        this._drawBeam(cPos, [0.46 + exp * 0.82, hoverY, 0], 0.016, [1.0, 0.64, 0.34], alphaL);

        actIdx = 0; modCount = "1 核心 + 4 待吸"; busText = "待对位"; modeLabel = "爆炸分解态";
      } else if (t < 5.8) {
        // 第 2 幕：咔嗒磁吸！正面屏与左右轮足飞速锁紧，触地激活双轮足精灵
        const u = (t - 3.0) / 2.8;
        const snapFace = 1 - smooth(clamp(u / 0.32, 0, 1));
        const snapLegs = 1 - smooth(clamp((u - 0.18) / 0.36, 0, 1));
        const drop = smooth(clamp((u - 0.56) / 0.32, 0, 1));
        const bounce = u > 0.82 ? Math.exp(-(u - 0.82) * 16) * Math.sin((u - 0.82) * 34) * 0.22 : 0;
        const pulseA = u > 0.45 && u < 0.78 ? Math.sin(((u - 0.45) / 0.33) * Math.PI) : 0;

        camEye = [lerp(2.75, 2.55, u), lerp(1.65, 1.38, u), lerp(2.45, 2.7, u)];
        camTarget = [0, lerp(1.05, 0.86, drop), 0];
        this._applyCamera(camEye, camTarget, orbit, [0.024, 0.052, 0.092], 0.036, [0.02, 0.042, 0.075], [0.52, 0.86, 0.55]);
        this._drawMesh(this.mesh.assemblyFloor, mat4Identity(), { mode: 1.0, metal: 0.5, rough: 0.3 });

        const ry = lerp(1.18, 0.87, drop) - Math.max(0, bounce) * 0.22;
        this._drawCubeRobot({
          pos: [0, ry, 0],
          rot: [0, lerp(0.55, -0.12, smooth(u)), Math.sin(drop * Math.PI) * -0.1],
          showSideInterfaces: snapLegs > 0.05,
          faceOffset: snapFace * 0.72,
          expr: u > 0.52 ? 0 : 3,
          leftLeg: { attachOffset: snapLegs * 0.75, compression: 0.22 + Math.max(0, bounce) * 0.65, hipAngle: 0.22 },
          rightLeg: { attachOffset: snapLegs * 0.75, compression: 0.22 + Math.max(0, bounce) * 0.65, hipAngle: 0.22 },
          shadowY: 0,
          snapPulse: pulseA > 0.02 ? {
            pos: [0, 0, 0],
            rot: [0, 0, Math.PI * 0.5],
            scale: 0.9 + (1 - pulseA) * 1.4,
            alpha: pulseA * 0.85,
            color: [0.36, 0.88, 1.0],
          } : null,
        }, t);

        if (snapLegs > 0.04) {
          this._drawBeam([0, ry, 0], [0, ry, 0.55 + snapLegs * 0.72], 0.018, [0.38, 0.88, 1.0], 0.6);
          this._drawBeam([0, ry, 0], [0, ry, -(0.55 + snapLegs * 0.72)], 0.018, [0.38, 0.88, 1.0], 0.6);
        }

        actIdx = 1;
        modCount = snapLegs < 0.05 ? "4 / 4 已锁紧" : "磁吸合体中…";
        busText = snapLegs < 0.05 ? "24V · CAN 联通" : "握手校准";
        modeLabel = "单机双轮足";
      } else if (t < 9.2) {
        // 第 3 幕：多核面贴面级联，拼成三节六轮越野列车 + 顶置云台相机与扩展雷达
        const u = (t - 5.8) / 3.4;
        const dock2 = smooth(clamp(u / 0.28, 0, 1));
        const dock3 = smooth(clamp((u - 0.16) / 0.28, 0, 1));
        const accDrop = 1 - smooth(clamp((u - 0.34) / 0.22, 0, 1));
        const cruise = smooth(clamp((u - 0.62) / 0.38, 0, 1)) * 0.85;

        const ang = lerp(0.58, 0.96, smooth(u));
        camEye = [cruise + Math.cos(ang) * 4.55, lerp(1.65, 2.35, smooth(u)), Math.sin(ang) * 4.65];
        camTarget = [cruise - 0.35, 0.86, 0];
        this._applyCamera(camEye, camTarget, orbit, [0.018, 0.036, 0.064], 0.045, [0.015, 0.030, 0.054], [0.55, 0.85, 0.5]);
        this._drawMesh(this.mesh.assemblyFloor, mat4Identity(), { mode: 1.0, metal: 0.5, rough: 0.3 });

        const x1 = 0.86 + cruise;
        const x2 = lerp(-1.35, 0.0, dock2) + cruise;
        const x3 = lerp(-2.95, -0.86, dock3) + cruise;
        const spin = cruise * 3.0;
        const p2 = u > 0.24 && u < 0.44 ? Math.sin(((u - 0.24) / 0.20) * Math.PI) : 0;
        const p3 = u > 0.40 && u < 0.60 ? Math.sin(((u - 0.40) / 0.20) * Math.PI) : 0;

        // 前节核心（带表情屏 + 顶置两轴云台相机）
        this._drawCubeRobot({
          pos: [x1, 0.86, 0],
          rot: [0, 0, 0],
          expr: 3,
          leftLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          rightLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          topAcc: { type: "gimbal", offset: accDrop * 0.72, yaw: Math.sin(t * 2.5) * 0.35 },
          shadowY: 0,
          snapPulse: p2 > 0.02 ? {
            pos: [-0.43, 0, 0], rot: [0, 0, Math.PI * 0.5], scale: 0.78 + (1 - p2) * 0.95, alpha: p2 * 0.55, color: [1.0, 0.62, 0.25],
          } : null,
        }, t);

        // 中节核心（动力接力）
        this._drawCubeRobot({
          pos: [x2, 0.86, 0],
          rot: [0, 0, 0],
          hasFace: false,
          bodyTint: [0.80, 0.85, 0.90],
          leftLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          rightLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          shadowY: 0,
          snapPulse: p3 > 0.02 ? {
            pos: [-0.43, 0, 0], rot: [0, 0, Math.PI * 0.5], scale: 0.78 + (1 - p3) * 0.95, alpha: p3 * 0.55, color: [1.0, 0.62, 0.25],
          } : null,
        }, t);

        // 后节核心（带顶置扩展电池/雷达圆盘）
        this._drawCubeRobot({
          pos: [x3, 0.86, 0],
          rot: [0, 0, 0],
          hasFace: false,
          bodyTint: [0.78, 0.83, 0.89],
          leftLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          rightLeg: { compression: 0.26, hipAngle: 0.22, wheelSpin: spin },
          topAcc: { type: "lidar", offset: accDrop * 0.85 },
          shadowY: 0,
        }, t);

        // 对接引导磁力线
        if (dock2 < 0.95) this._drawBeam([x1 - 0.43, 0.86, 0], [x2 + 0.43, 0.86, 0], 0.022, [1.0, 0.66, 0.3], 0.72);
        if (dock3 < 0.95) this._drawBeam([x2 - 0.43, 0.86, 0], [x3 + 0.43, 0.86, 0], 0.022, [1.0, 0.66, 0.3], 0.72);

        actIdx = 2;
        modCount = dock3 > 0.9 ? "3 核心 · 6 轮足" : "多机磁吸级联中";
        busText = dock3 > 0.9 ? "三机总线同步" : "自动对位锁紧";
        modeLabel = "六轮越障列车";
      } else {
        // 第 4 幕：前节单核脱扣分离，顶面垂直磁吸扣上一体式双涵道飞行翼，预热准备升空！
        const u = (t - 9.2) / 2.8;
        const sep = smooth(clamp(u / 0.36, 0, 1));
        const wingDrop = 1 - smooth(clamp((u - 0.22) / 0.42, 0, 1));
        const spool = smooth(clamp((u - 0.66) / 0.34, 0, 1));
        const pulseW = u > 0.58 && u < 0.86 ? Math.sin(((u - 0.58) / 0.28) * Math.PI) : 0;

        const leadX = lerp(1.71, 2.38, sep);
        camEye = [leadX + lerp(2.1, 2.35, u), lerp(1.75, 1.55, u), lerp(2.9, 2.55, u)];
        camTarget = [leadX - 0.1, 1.05 + spool * 0.25, 0];
        this._applyCamera(camEye, camTarget, orbit, [0.024, 0.052, 0.092], 0.036, [0.02, 0.042, 0.075], [0.52, 0.88, 0.5]);
        this._drawMesh(this.mesh.assemblyFloor, mat4Identity(), { mode: 1.0, metal: 0.5, rough: 0.3 });

        // 后方保留待命的两颗魔方核心
        for (const bx of [0.85 - sep * 0.45, -0.01 - sep * 0.45]) {
          this._drawCubeRobot({
            pos: [bx, 0.86, 0],
            rot: [0, 0, 0],
            hasFace: false,
            bodyTint: [0.76, 0.82, 0.88],
            leftLeg: { compression: 0.26, hipAngle: 0.22 },
            rightLeg: { compression: 0.26, hipAngle: 0.22 },
            shadowY: 0,
          }, t);
        }

        // 前节主机吸上双涵道飞翼并微微浮起预热
        const liftY = 0.86 + spool * 0.32;
        this._drawCubeRobot({
          pos: [leadX, liftY, 0],
          rot: [0, lerp(0, -0.22, u), 0],
          expr: spool > 0.2 ? 4 : 3,
          leftLeg: { compression: lerp(0.26, 0.58, spool), hipAngle: 0.22 },
          rightLeg: { compression: lerp(0.26, 0.58, spool), hipAngle: 0.22 },
          wing: {
            attachOffset: wingDrop * 1.15,
            power: 0.1 + spool * 0.82,
            rotorAngle: t * (10 + spool * 36),
          },
          shadowY: 0,
          snapPulse: pulseW > 0.02 ? {
            pos: [0, 0.45, 0], rot: [0, 0, 0], scale: 0.9 + (1 - pulseW) * 1.3, alpha: pulseW * 0.92, color: [0.36, 0.92, 1.0],
          } : null,
        }, t);

        if (wingDrop > 0.05) {
          this._drawBeam([leadX, liftY + 0.42, 0], [leadX, liftY + 0.55 + wingDrop * 1.1, 0], 0.022, [0.36, 0.9, 1.0], 0.72);
        }

        actIdx = 3;
        modCount = wingDrop < 0.05 ? "顶面飞翼已锁紧" : "双涵道飞翼快装";
        busText = spool > 0.2 ? "飞控接管 · 就绪" : "快拆供电握手";
        modeLabel = "空地切换态";
      }

      return { actIdx, metrics: [modCount, busText, modeLabel] };
    }

    /* ---------- 短片 03：空中悬浮拍摄 ---------- */
    _renderHovercam(t, orbit) {
      // 探索者沿暮色滨水步道匀速奔跑
      const hikerX = lerp(-2.2, 6.2, t / DURATION);
      const hikerZ = Math.sin(hikerX * 0.26) * 0.85;
      const hikerY = canyonTerrainY(hikerX, hikerZ);
      const hikerYaw = -Math.atan2(Math.cos(hikerX * 0.26) * 0.26 * 0.85, 1);

      let rx, ry, rz, yaw, pitch, roll, power, wingTilt, legComp, actIdx;
      let windStrength = 0;
      let camEye, camTarget;

      if (t < 2.8) {
        // 第 1 幕：涵道旋翼骤然加速，双轮足自然微收，垂直轻盈升空
        const u = t / 2.8;
        const lift = smoother(clamp((u - 0.14) / 0.86, 0, 1));
        rx = hikerX - 1.55;
        rz = hikerZ + 1.35;
        const g0 = canyonTerrainY(rx, rz);
        ry = lerp(g0 + 0.84, g0 + 2.55, lift);
        power = lerp(0.18, 0.92, smooth(clamp(u / 0.4, 0, 1)));
        legComp = lerp(0.24, 0.78, lift);
        yaw = Math.atan2(-(hikerZ - rz), hikerX - rx);
        pitch = 0.05 * Math.sin(u * Math.PI);
        roll = 0;
        wingTilt = 0;
        camEye = [rx + lerp(2.2, 2.85, u), lerp(g0 + 1.15, ry + 0.35, u), rz + lerp(2.4, 2.9, u)];
        camTarget = [lerp(rx, (rx + hikerX) * 0.5, u * 0.5), lerp(ry, ry - 0.2, u), lerp(rz, (rz + hikerZ) * 0.5, u * 0.5)];
        actIdx = 0;
      } else if (t < 6.0) {
        // 第 2 幕：高空悬停抗侧风——可视侧风线斜掠过机身，双涵道差动倾角稳住机身！
        const u = (t - 2.8) / 3.2;
        windStrength = Math.sin(clamp(u / 0.88, 0, 1) * Math.PI);
        rx = hikerX - lerp(1.55, 1.0, smooth(u));
        rz = hikerZ + lerp(1.35, 1.75, smooth(u));
        const gC = canyonTerrainY(rx, rz);
        ry = gC + 2.55 + Math.sin(t * 3.8) * 0.06;
        power = 0.88 + windStrength * 0.12;
        legComp = 0.78;
        yaw = Math.atan2(-(hikerZ - rz), hikerX - rx);
        // 逆侧风主动倾斜机身（抗风差动控制姿态）
        roll = -windStrength * 0.24 + Math.sin(t * 11) * 0.025 * windStrength;
        pitch = -0.08;
        wingTilt = windStrength * 0.12;
        camEye = [rx + 2.8, ry + 0.45, rz + 2.85];
        camTarget = [(rx + hikerX) * 0.52, (ry + hikerY + 1.0) * 0.5, (rz + hikerZ) * 0.52];
        actIdx = 1;
      } else if (t < 9.2) {
        // 第 3 幕：低空 360° 电影级环绕刷锅跟拍（宽银幕安全构图，完整囊括探索者与环绕飞行精灵）
        const u = (t - 6.0) / 3.2;
        const orbAng = lerp(2.25, -2.55, smoother(u));
        const orbR = 2.25;
        rx = hikerX + Math.cos(orbAng) * orbR;
        rz = hikerZ + Math.sin(orbAng) * orbR;
        ry = hikerY + 2.15 + Math.sin(u * Math.PI) * 0.28;
        power = 0.94;
        legComp = 0.82;
        yaw = Math.atan2(-(hikerZ - rz), hikerX - rx);
        roll = 0.19;
        pitch = -0.14;
        wingTilt = 0.06;
        // 动态跟踪探索者与精灵的黄金中点，保证两者始终在画面安全区不被裁切
        const midX = hikerX * 0.58 + rx * 0.42;
        const midY = (hikerY + 1.1) * 0.52 + ry * 0.48;
        const midZ = hikerZ * 0.58 + rz * 0.42;
        camEye = [midX + 2.65, midY + 1.55, midZ + 5.75];
        camTarget = [midX, midY - 0.12, midZ];
        actIdx = 2;
      } else {
        // 第 4 幕：经典斜后方渐远拉升运镜，暮色山海悬停定格
        const u = (t - 9.2) / 2.8;
        const pull = smoother(u);
        rx = hikerX + lerp(-2.3, -2.9, pull);
        rz = hikerZ + lerp(0.75, 1.95, pull);
        ry = hikerY + lerp(2.4, 3.65, pull) + Math.sin(t * 3.2) * 0.05;
        power = 0.9;
        legComp = 0.78;
        yaw = Math.atan2(-(hikerZ - rz), hikerX - rx);
        roll = 0.04 * Math.sin(t * 2.5);
        pitch = lerp(-0.14, -0.22, pull);
        wingTilt = 0;
        camEye = [rx - lerp(2.1, 3.8, pull), ry + lerp(0.65, 1.45, pull), rz + lerp(2.6, 4.4, pull)];
        camTarget = [lerp(rx, hikerX, 0.35), lerp(ry, hikerY + 1.2, 0.35), lerp(rz, hikerZ, 0.35)];
        actIdx = 3;
      }

      this._applyCamera(camEye, camTarget, orbit, [0.022, 0.044, 0.078], 0.065, [0.018, 0.036, 0.066], [0.45, 0.78, 0.42]);

      // 1. 深邃暮色滨海峡谷地形与远山岩峰
      this._drawMesh(this.mesh.canyonTerrain, mat4Identity(), {
        mode: 2.0, base: [0.030, 0.050, 0.076], metal: 0.16, rough: 0.82,
      });
      for (const rk of this.canyonProps) {
        const gy = canyonTerrainY(rk.x, rk.z);
        this._drawMesh(this.mesh[rk.m], composeTRS([rk.x, gy + rk.s[1] * 0.28, rk.z], [0, rk.ry, 0], rk.s), {
          base: [0.052, 0.074, 0.104], metal: 0.14, rough: 0.84,
        });
      }
      // 右侧海湾微光水面
      this._drawMesh(this.mesh.planeXZ, composeTRS([3, -0.28, 6.2], null, [34, 1, 10]), {
        mode: 1.0, base: [0.04, 0.11, 0.18], metal: 0.75, rough: 0.18,
      });

      // 2. 被跟拍的探索者主体
      this._drawHiker([hikerX, hikerY, hikerZ], hikerYaw, t);

      // 3. 空中悬浮拍摄的魔方精灵（带碳纤双涵道翼与下洗涡流）
      const shadowY = canyonTerrainY(rx, rz);
      this._drawCubeRobot({
        pos: [rx, ry, rz],
        rot: [roll, yaw, pitch],
        expr: 4,
        leftLeg: { compression: legComp, hipAngle: 0.38 },
        rightLeg: { compression: legComp, hipAngle: 0.38 },
        wing: { attachOffset: 0, power, rotorAngle: t * (16 + power * 36), tilt: wingTilt },
        shadowY,
      }, t);

      // 4. 机载镜头投射向探索者的三维青色取景视锥光束
      const camOrigin = [rx + Math.cos(yaw) * 0.46, ry - 0.04, rz - Math.sin(yaw) * 0.46];
      const aimTarget = [hikerX, hikerY + 1.05, hikerZ];
      const dAim = v3Sub(aimTarget, camOrigin);
      const aimLen = Math.hypot(dAim[0], dAim[1], dAim[2]);
      const aimYaw = Math.atan2(dAim[0], dAim[2]);
      const aimPitch = -Math.atan2(dAim[1], Math.hypot(dAim[0], dAim[2]));
      let fMat = mat4Translate(camOrigin[0], camOrigin[1], camOrigin[2]);
      fMat = mat4Mul(fMat, mat4RotY(aimYaw));
      fMat = mat4Mul(fMat, mat4RotX(aimPitch));
      fMat = mat4Mul(fMat, mat4Scale(aimLen * 0.36, aimLen * 0.36, aimLen));
      this._drawMesh(this.mesh.frustum, fMat, {
        mode: 5.0,
        base: [0.34, 0.90, 0.96],
        emit: [0.22, 0.72, 0.85],
        rough: 0.3, // 触发视锥轴向渐淡模式
        alpha: 0.24,
        transparent: true,
        additive: true,
      });

      // 5. 第 2 幕抗风测试时的可视化青白侧风气流线
      if (windStrength > 0.06) {
        for (let i = 0; i < 6; i++) {
          const prog = (t * 2.1 + i * 0.17) % 1.0;
          const wy = ry - 0.55 + (i % 3) * 0.55;
          const wz = rz + lerp(-2.6, 2.6, prog);
          const wx = rx + (i - 2.5) * 0.32;
          this._drawBeam([wx, wy, wz - 0.55], [wx + 0.14, wy + 0.04, wz + 0.55], 0.015, [0.75, 0.93, 1.0], windStrength * 0.55 * Math.sin(prog * Math.PI));
        }
      }

      const altM = Math.max(0.1, ry - shadowY - 0.65);
      const liftN = (power * 9.8).toFixed(1);
      return {
        actIdx,
        metrics: [`${altM.toFixed(1)} m`, `${liftN} N`, "LOCK 99.4%"],
        pip: {
          t,
          altM,
          roll,
          windStrength,
          actIdx,
          aimLen,
          hikerRel: Math.sin(t * 2.4) * 0.06,
        },
      };
    }
  }

  /* -------------------- 2D 影视合成叠层（渐晕 / 画中画 / 引导字幕 / 水印） -------------------- */
  function drawCinematicOverlay(ctx, w, h, reel, info, t, options = {}) {
    const clean = Boolean(options.clean);
    const isHero = Boolean(options.isHero);

    // 1. 电影级柔和四周暗角（增强画面立体景深感）
    const vig = ctx.createRadialGradient(w * 0.52, h * 0.48, w * 0.24, w * 0.5, h * 0.5, w * 0.72);
    vig.addColorStop(0, "rgba(0,0,0,0)");
    vig.addColorStop(1, isHero ? "rgba(4,10,18,0.62)" : "rgba(4,10,18,0.44)");
    ctx.fillStyle = vig;
    ctx.fillRect(0, 0, w, h);

    if (isHero) return;

    // 2. 短片 03 专属：右上角「机载镜头 LIVE CAM 4K 取景画中画 PIP」（即便是纯净模式也属于拍摄宣传核心亮点，仅在极简时微缩）
    if (reel.id === "hovercam" && info && info.pip) {
      drawDroneViewfinderPIP(ctx, w, h, info.pip);
    }

    if (clean) return;

    // 3. 顶部微电影分镜栏（左：片号与分镜名；右：实时工程遥测）
    const act = reel.acts[info ? info.actIdx : 0] || reel.acts[0];
    ctx.save();
    const padX = Math.round(w * 0.022);
    const padY = Math.round(h * 0.032);

    // 左侧分镜胶囊
    ctx.font = `600 ${Math.round(h * 0.023)}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
    const badgeText = `${reel.code} · ${act.badge}`;
    const bw = ctx.measureText(badgeText).width + 36;
    const bh = Math.round(h * 0.052);
    ctx.fillStyle = "rgba(7, 17, 29, 0.78)";
    ctx.strokeStyle = "rgba(100, 210, 255, 0.52)";
    ctx.lineWidth = 1.25;
    roundRectPath(ctx, padX, padY, bw, bh, bh * 0.5);
    ctx.fill();
    ctx.stroke();

    // 呼吸录制小圆点
    const recAlpha = 0.5 + 0.5 * Math.sin(t * 6.5);
    ctx.fillStyle = `rgba(255, 158, 93, ${recAlpha.toFixed(2)})`;
    ctx.beginPath();
    ctx.arc(padX + 16, padY + bh * 0.5, 4.5, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#eaf4ff";
    ctx.textBaseline = "middle";
    ctx.fillText(badgeText, padX + 28, padY + bh * 0.5 + 0.5);

    // 底部电影引导字幕条（含轻微暗底确保任何背景可读性 100%）
    const subGrad = ctx.createLinearGradient(0, h * 0.74, 0, h);
    subGrad.addColorStop(0, "rgba(4, 10, 18, 0)");
    subGrad.addColorStop(1, "rgba(4, 10, 18, 0.84)");
    ctx.fillStyle = subGrad;
    ctx.fillRect(0, h * 0.74, w, h * 0.26);

    const fontSize = Math.round(h * 0.029);
    ctx.font = `500 ${fontSize}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "alphabetic";
    ctx.fillStyle = "rgba(244, 249, 255, 0.96)";
    ctx.shadowColor = "rgba(0, 0, 0, 0.85)";
    ctx.shadowBlur = 10;
    ctx.fillText(act.subtitle, w * 0.5, h - Math.round(h * 0.052));
    ctx.shadowBlur = 0;

    // 底部微细时间进度光条
    const prog = clamp(t / DURATION, 0, 1);
    ctx.fillStyle = "rgba(255, 255, 255, 0.14)";
    ctx.fillRect(0, h - 4, w, 4);
    const barGrad = ctx.createLinearGradient(0, 0, w * prog, 0);
    barGrad.addColorStop(0, "#64d2ff");
    barGrad.addColorStop(1, "#ff9e5d");
    ctx.fillStyle = barGrad;
    ctx.fillRect(0, h - 4, w * prog, 4);
    ctx.restore();
  }

  function drawDroneViewfinderPIP(ctx, w, h, pip) {
    // 放置在右下角字幕上方安全区，彻底避让右上角遥测 HUD 与中央空中主体！
    const pw = Math.round(w * 0.225);
    const ph = Math.round(pw * 0.58);
    const px = w - pw - Math.round(w * 0.022);
    const py = h - ph - Math.round(h * 0.135);

    ctx.save();
    roundRectPath(ctx, px, py, pw, ph, 10);
    ctx.fillStyle = "rgba(6, 16, 28, 0.84)";
    ctx.fill();
    ctx.strokeStyle = "rgba(100, 210, 255, 0.55)";
    ctx.lineWidth = 1.4;
    ctx.stroke();

    ctx.clip();
    // 机载相机看到的暮色山海与地平线（电子防抖稳如泰山，几乎不随风抖动）
    const skyG = ctx.createLinearGradient(px, py, px, py + ph);
    skyG.addColorStop(0, "#0b1a2c");
    skyG.addColorStop(0.55, "#19354d");
    skyG.addColorStop(1, "#0d1a24");
    ctx.fillStyle = skyG;
    ctx.fillRect(px, py, pw, ph);

    // 远山剪影（随环绕角度水平平移）
    const pan = (pip.t * 24) % pw;
    ctx.fillStyle = "#102334";
    ctx.beginPath();
    ctx.moveTo(px, py + ph);
    for (let x = 0; x <= pw; x += 12) {
      const mY = py + ph * 0.58 - Math.sin((x + pan) * 0.045) * 14 - Math.cos((x + pan) * 0.09) * 7;
      ctx.lineTo(px + x, mY);
    }
    ctx.lineTo(px + pw, py + ph);
    ctx.closePath();
    ctx.fill();

    // 屏幕居中稳定锁定的探索者剪影（体现 EIS+云台超级防抖）
    const cx = px + pw * (0.5 + pip.hikerRel * 0.35);
    const cy = py + ph * 0.62;
    const sc = clamp(2.8 / (pip.aimLen || 2.8), 0.65, 1.25);
    ctx.fillStyle = "#8ce9ff";
    ctx.beginPath();
    ctx.arc(cx, cy - 18 * sc, 4.2 * sc, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#8ce9ff";
    ctx.lineWidth = 2.6 * sc;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(cx, cy - 13 * sc);
    ctx.lineTo(cx, cy + 2 * sc);
    const step = Math.sin(pip.t * 7.2) * 6 * sc;
    ctx.moveTo(cx, cy + 2 * sc); ctx.lineTo(cx - step, cy + 16 * sc);
    ctx.moveTo(cx, cy + 2 * sc); ctx.lineTo(cx + step, cy + 16 * sc);
    ctx.stroke();

    // 自动追踪绿色/青色四角对焦框
    const fw = 36 * sc, fh = 48 * sc;
    const fx = cx - fw * 0.5, fy = cy - 24 * sc;
    ctx.strokeStyle = "#5ef2d6";
    ctx.lineWidth = 1.6;
    const cLen = 8;
    ctx.beginPath();
    ctx.moveTo(fx, fy + cLen); ctx.lineTo(fx, fy); ctx.lineTo(fx + cLen, fy);
    ctx.moveTo(fx + fw - cLen, fy); ctx.lineTo(fx + fw, fy); ctx.lineTo(fx + fw, fy + cLen);
    ctx.moveTo(fx, fy + fh - cLen); ctx.lineTo(fx, fy + fh); ctx.lineTo(fx + cLen, fy + fh);
    ctx.moveTo(fx + fw - cLen, fy + fh); ctx.lineTo(fx + fw, fy + fh); ctx.lineTo(fx + fw, fy + fh - cLen);
    ctx.stroke();

    // 九宫格构图淡线
    ctx.strokeStyle = "rgba(255,255,255,0.1)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(px + pw / 3, py); ctx.lineTo(px + pw / 3, py + ph);
    ctx.moveTo(px + pw * 2 / 3, py); ctx.lineTo(px + pw * 2 / 3, py + ph);
    ctx.moveTo(px, py + ph / 3); ctx.lineTo(px + pw, py + ph / 3);
    ctx.moveTo(px, py + ph * 2 / 3); ctx.lineTo(px + pw, py + ph * 2 / 3);
    ctx.stroke();

    // 左上角 REC 4K 标识
    const pulse = 0.45 + 0.55 * Math.sin(pip.t * 7);
    ctx.fillStyle = `rgba(255, 76, 76, ${pulse.toFixed(2)})`;
    ctx.beginPath();
    ctx.arc(px + 13, py + 14, 3.8, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '600 11px "IBM Plex Mono", Consolas, monospace';
    ctx.fillStyle = "#eef6ff";
    ctx.textBaseline = "middle";
    ctx.fillText("LIVE CAM · 4K 60", px + 22, py + 14.5);

    ctx.fillStyle = "#8ce9ff";
    ctx.fillText(`EIS ON · H ${pip.altM.toFixed(1)}m`, px + 10, py + ph - 11);
    ctx.restore();
  }

  function roundRectPath(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  /* -------------------- 导出 WebM 视频辅助工具 -------------------- */
  function pickVideoMime() {
    if (typeof MediaRecorder === "undefined") return "";
    const candidates = [
      "video/webm;codecs=vp9",
      "video/webm;codecs=vp8",
      "video/webm",
    ];
    for (const mime of candidates) {
      if (MediaRecorder.isTypeSupported(mime)) return mime;
    }
    return "";
  }

  /* -------------------- 对外暴露简洁接口 -------------------- */
  global.SpiritReels = {
    DURATION,
    REELS,
    SharedCubeRenderer,
    drawCinematicOverlay,
    pickVideoMime,
  };
})(window);
