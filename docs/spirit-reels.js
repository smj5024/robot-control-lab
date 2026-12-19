"use strict";

/*
 * Cubini 骨骼与刚体驱动 · 实景融合真运动动画引擎（零外部依赖 · 1280×720 60fps）
 *
 * 采用「纯净实拍级自然/工作室空镜 + 透明去绿边高精度 CNC 零件贴图 + 刚体与连杆正向运动学」：
 *   01 offroad  — 草地灌木林轮式越野（车轮实转、弹簧吸振、树根抛物线跃障、撞石翻倒 90° 后轮腿反撑爬起）
 *   02 assembly — 固定三脚架工作台磁吸变形组装（零背景晃动！配件真实飞入咔嗒吸合、三核滚入六轮列车、飞翼降落悬浮预热）
 *   03 hovercam — 黄金山谷空中悬浮拍摄（涵道高速旋转卷起气流草叶、垂直离地收腿、阵风逆风稳姿、跨谷低空跟拍 + 4K 机载画中画）
 */
(function initCubiniRigReels(global) {
  const DURATION = 12.0;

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
    const c1 = 1.65;
    const c3 = c1 + 1;
    return 1 + c3 * Math.pow(x - 1, 3) + c1 * Math.pow(x - 1, 2);
  };

  /* -------------------- 资产清单（全部位于 docs/art/rig/） -------------------- */
  const ASSET_MAP = {
    bgForest: "art/rig/bg-forest.webp",
    bgStudio: "art/rig/bg-studio.webp",
    bgValley: "art/rig/bg-valley.webp",
    coreFront: "art/rig/part-core-front.webp",
    corePlain: "art/rig/part-core-plain.webp",
    screen: "art/rig/part-screen.webp",
    wheel: "art/rig/part-wheel.webp",
    leg: "art/rig/part-leg.webp",
    wing: "art/rig/part-wing.webp",
    gimbal: "art/rig/part-gimbal.webp",
    lidar: "art/rig/part-lidar.webp",
    rock: "art/rig/part-rock.webp",
  };

  /* -------------------- 三组全场景演示元信息 -------------------- */
  const REELS = [
    {
      id: "offroad",
      code: "01",
      fileName: "cubini-offroad.webm",
      title: "草地灌木林 · 轮式越野",
      shortLabel: "草地越野",
      poster: "art/rig/bg-forest.webp",
      heroHeading: "草地灌木，崎岖如履平地",
      heroCaption: "掌上 8 cm 钛银切角魔方 Cubini 磁吸高阻尼弹簧越野轮足，在真实的森林草地、树根与灌木碎石小径间敏捷疾行；舍弃笨重折叠铰链，磕碰摔倒也能一撑即起。",
      metricLabels: ["机身俯仰", "悬架压缩", "轮毂扭矩"],
      acts: [
        { jump: 0.4, label: "① 草径疾行", badge: "草径疾行 · 主动弹簧悬架", subtitle: "双弹簧越野轮足紧咬林间泥土与碎石高速滚转，随地面起伏实时吸振。" },
        { jump: 3.4, label: "② 树根跃障", badge: "树根跃障 · 抛物线凌空缓冲", subtitle: "冲上青苔树根土坡凌空跃起，落地瞬间螺旋弹簧深压缓冲并稳住车身。" },
        { jump: 6.3, label: "③ 磕碰自爬起", badge: "零铰链抗摔 · 轮腿反撑复位", subtitle: "撞石侧翻也不怕受损：双弹簧轮腿前探撑地爆发脉冲扭矩，一跃翻正恢复平衡。" },
        { jump: 9.6, label: "④ 林间冲刺", badge: "平衡恢复 · 林间草径巡航", subtitle: "重回倒立摆直立平衡，前倾加速穿行于阳光草地灌木小径。" },
      ],
    },
    {
      id: "assembly",
      code: "02",
      fileName: "cubini-assembly.webm",
      title: "工作台实景 · 魔方磁吸组装",
      shortLabel: "磁吸组装",
      poster: "art/rig/bg-studio.webp",
      heroHeading: "六面皆可吸，像魔方一样自由组装",
      heroCaption: "告别沉重易损的折叠变形机构，Cubini 六个切角面均内置环形强磁与镀金总线——轮足与镜头屏咔嗒即装，多核面贴面合体六轮越野列车，顶面一键吸装双涵道飞翼。",
      metricLabels: ["已吸合模块", "磁吸总线", "当前构型"],
      acts: [
        { jump: 0.4, label: "① 六面分解", badge: "核心解剖 · 六面镀金磁吸环", subtitle: "正面黑晶屏、双弹簧越野轮足与碳纤维飞行翼依次浮入对位，展示六面统一磁吸架构。" },
        { jump: 3.2, label: "② 咔嗒成型", badge: "磁吸快扣 · 单机轮足唤醒", subtitle: "屏幕与左右弹簧轮足沿磁力线高速吸合锁紧，毫秒供电通联，点阵双眸亮起并稳稳立起。" },
        { jump: 6.2, label: "③ 六轮合体", badge: "多核级联 · 六轮越野列车", subtitle: "两颗扩展魔方核心滚轮驶入面贴面锁紧，顶置云台与雷达降落吸合，六轮同步驱动前行。" },
        { jump: 9.5, label: "④ 换装飞翼", badge: "形态跃迁 · 吸装双涵道飞翼", subtitle: "后核脱扣退开，碳纤维双涵道翼垂直降落锁紧顶面，双桨加速带动机身轻盈离地悬浮。" },
      ],
    },
    {
      id: "hovercam",
      code: "03",
      fileName: "cubini-hovercam.webm",
      title: "林间山谷 · 空中悬浮拍摄",
      shortLabel: "空中悬拍",
      poster: "art/rig/bg-valley.webp",
      heroHeading: "一键腾空悬停，随身智能航拍精灵",
      heroCaption: "顶面一体式碳纤维双涵道飞行翼瞬间卷起聚焦气流垂直起飞，在林间山谷逆风稳姿、低空巡航跟拍，实时回传电影级 4K 防抖视野。",
      metricLabels: ["悬停高度", "双翼升力", "追踪状态"],
      acts: [
        { jump: 0.4, label: "① 草地升空", badge: "垂直起飞 · 双涵道气流升腾", subtitle: "双涵道螺旋桨骤然提速吹动野花青草，Cubini 平稳垂直离地并收拢双轮足。" },
        { jump: 3.2, label: "② 阵风稳姿", badge: "山谷阵风 · 差动推力抗扰", subtitle: "面对林间阵风斜袭，车身迅速逆风压倾并差动补偿推力，毫秒级拉回悬停原位。" },
        { jump: 6.3, label: "③ 跨谷跟拍", badge: "低空巡航 · 4K 智能跟拍", subtitle: "沿平滑低空航线飞越林间草甸锁定目标路径，右下角同步回传防抖 4K 机载视野。" },
        { jump: 9.6, label: "④ 暮色悬停", badge: "拉升定格 · 晚霞山谷悬停", subtitle: "轻盈爬升至暮色山湖上空回正悬停，点阵蓝眼微亮眨眼致意。" },
      ],
    },
  ];

  /* -------------------- 确定性粒子池与草叶前景 -------------------- */
  const PARTICLES = Array.from({ length: 44 }, (_, i) => {
    const h = n => {
      const s = Math.sin(n * 127.1 + 311.7) * 43758.5453;
      return s - Math.floor(s);
    };
    return {
      seed: h(i * 5 + 1),
      x: h(i * 5 + 2),
      y: h(i * 5 + 3),
      size: 1.5 + h(i * 5 + 4) * 3.8,
      phase: h(i * 5 + 5) * Math.PI * 2,
    };
  });

  // 越野小径最前景草叶（让 Cubini 真实穿过草丛产生前景自然遮挡）
  const GRASS_BLADES = Array.from({ length: 34 }, (_, i) => {
    const h = n => {
      const s = Math.sin(n * 91.7 + 17.3) * 43758.5453;
      return s - Math.floor(s);
    };
    return {
      x: (i / 33) * 1.04 - 0.02 + (h(i * 3 + 1) - 0.5) * 0.03,
      height: 36 + h(i * 3 + 2) * 68,
      lean: (h(i * 3 + 3) - 0.5) * 34,
      width: 3.5 + h(i * 7 + 4) * 5.2,
      hue: 78 + h(i * 9 + 5) * 32,
      light: 16 + h(i * 11 + 6) * 14,
      phase: h(i * 13 + 7) * Math.PI * 2,
    };
  });

  function roundRectPath(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  /* -------------------- 骨骼驱动实景融合动画引擎 -------------------- */
  class CubiniRigEngine {
    constructor() {
      this.assets = {};
      this.onAssetLoaded = null;
      for (const [key, src] of Object.entries(ASSET_MAP)) {
        const img = new Image();
        img.decoding = "async";
        img.onload = () => {
          if (typeof this.onAssetLoaded === "function") this.onAssetLoaded();
        };
        img.src = src;
        this.assets[key] = img;
      }
    }

    _img(key) {
      const im = this.assets[key];
      return im && im.complete && im.naturalWidth > 0 ? im : null;
    }

    /* ---------- 精密绘制正面透视贴合的发光像素点阵双眸 ---------- */
    _drawPixelEyes(ctx, S, eyeCfg, t) {
      if (!eyeCfg || eyeCfg.power <= 0.02) return;
      const blinkAuto = Math.pow(Math.max(0, Math.sin(t * 0.9 + (eyeCfg.phase || 0))), 42);
      const blink = clamp(Math.max(blinkAuto, eyeCfg.blink || 0), 0, 0.92);
      const expr = eyeCfg.expr || "normal"; // normal | focus | dizzy | happy | track
      const power = clamp(eyeCfg.power ?? 1, 0, 1);

      ctx.save();
      // 严丝合缝对齐 part-core-front.webp 正面黑晶玻璃屏的 3D 微透视平面
      ctx.translate(S * 0.235, S * 0.095);
      ctx.transform(0.84, -0.22, 0.0, 0.94, 0, 0);
      ctx.globalAlpha = power;

      const color = expr === "dizzy" ? "#ff9e5d" : expr === "track" ? "#5ef2d6" : "#6ce0ff";
      const glow = expr === "dizzy" ? "rgba(255,158,93,0.48)" : "rgba(108,224,255,0.52)";

      if (expr === "dizzy") {
        // 摔倒时的 > < 惊讶微表情
        ctx.strokeStyle = color;
        ctx.shadowColor = glow;
        ctx.shadowBlur = 10;
        ctx.lineWidth = Math.max(2.6, S * 0.022);
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        const ex = S * 0.095, eh = S * 0.068, ew = S * 0.055;
        ctx.beginPath();
        ctx.moveTo(-ex - ew * 0.5, -eh * 0.65); ctx.lineTo(-ex + ew * 0.5, 0); ctx.lineTo(-ex - ew * 0.5, eh * 0.65);
        ctx.moveTo(ex + ew * 0.5, -eh * 0.65); ctx.lineTo(ex - ew * 0.5, 0); ctx.lineTo(ex + ew * 0.5, eh * 0.65);
        ctx.stroke();
      } else {
        const lookX = (eyeCfg.lookX || 0) * S * 0.04;
        const lookY = (eyeCfg.lookY || 0) * S * 0.03;
        const eyeW = S * 0.082;
        const eyeH = S * (expr === "focus" ? 0.11 : 0.14) * (1 - blink * 0.88);
        const gap = S * 0.092;

        // 柔和像素光晕底
        ctx.fillStyle = glow;
        for (const side of [-1, 1]) {
          ctx.beginPath();
          ctx.ellipse(side * gap + lookX, lookY, eyeW * 0.72, Math.max(3, eyeH * 0.7), 0, 0, Math.PI * 2);
          ctx.fill();
        }

        // 精细像素点阵 LED 双眸（还原原图点阵质感）
        ctx.fillStyle = color;
        const cols = 6, rows = Math.max(2, Math.round(9 * (1 - blink * 0.82)));
        const stepX = eyeW / cols;
        const stepY = Math.max(2.2, eyeH / rows);
        const dotR = Math.max(1.0, Math.min(stepX, stepY) * 0.34);

        for (const side of [-1, 1]) {
          const cx = side * gap + lookX;
          const cy = lookY;
          for (let r = 0; r < rows; r++) {
            const ny = ((r + 0.5) / rows) * 2 - 1;
            for (let c = 0; c < cols; c++) {
              const nx = ((c + 0.5) / cols) * 2 - 1;
              // 圆角超椭圆裁切点阵
              if (Math.pow(Math.abs(nx), 2.8) + Math.pow(Math.abs(ny), 2.8) > 1.02) continue;
              // focus 用力微眯眼斜切顶角
              if (expr === "focus" && ny < -0.25 && side * nx < 0.25 && ny < -0.25 - side * nx * 0.6) continue;
              const px = cx + nx * (eyeW * 0.48);
              const py = cy + ny * (eyeH * 0.48);
              ctx.beginPath();
              ctx.arc(px, py, dotR, 0, Math.PI * 2);
              ctx.fill();
            }
          }
        }
      }
      ctx.restore();
    }

    /* ---------- 精密绘制单侧弹簧连杆 + 真实 360° 旋转越野车轮 ---------- */
    _drawWheelLegUnit(ctx, hipX, hipY, S, cfg, isFar) {
      const legImg = this._img("leg");
      const wheelImg = this._img("wheel");
      if (!legImg || !wheelImg) return;

      const comp = clamp(cfg.comp ?? 0.22, 0, 1); // 0 伸展 .. 1 深压缩
      const swing = cfg.swing ?? 0;               // 髋部摆角（弧度）
      const spin = cfg.spin ?? 0;                 // 车轮转角（弧度，正值顺时针向右滚！）
      const detachX = (cfg.detachX || 0) * S;
      const detachY = (cfg.detachY || 0) * S;
      const scaleK = isFar ? 0.90 : 1.0;

      // 连杆视觉尺寸
      const legW = S * 0.62 * scaleK;
      const legH = legW * (legImg.naturalHeight / legImg.naturalWidth);
      // 髋座在 legImg 中的归一化锚点 (0.24, 0.22)，轮轴头在 (0.84, 0.84)
      const pivX = legW * 0.24;
      const pivY = legH * 0.22;
      const rawDx = legW * (0.84 - 0.24);
      const rawDy = legH * (0.84 - 0.22);

      // 弹簧压缩时腿沿轴向真实缩短；基准顺时针偏置 +0.62 rad 抵消原图 46° 前倾，让轮胎稳落侧面正下方绝不挡脸！
      const lenScale = lerp(1.04, 0.78, comp);
      const effAngle = 0.62 + swing + comp * 0.14;

      // 轮轴在父坐标系中的精确位置
      const lx = rawDx * lenScale;
      const ly = rawDy * lenScale;
      const ca = Math.cos(effAngle), sa = Math.sin(effAngle);
      const axleX = hipX + detachX + (lx * ca - ly * sa);
      const axleY = hipY + detachY + (lx * sa + ly * ca);

      const wheelD = S * 0.68 * scaleK;

      ctx.save();
      if (isFar) ctx.filter = "brightness(0.76)";

      // 远侧轮先画轮胎再画连杆；近侧轮先画连杆再画轮胎（真实遮挡关系）
      const drawWheel = () => {
        ctx.save();
        ctx.translate(axleX, axleY);
        ctx.rotate(spin);
        ctx.drawImage(wheelImg, -wheelD * 0.5, -wheelD * 0.5, wheelD, wheelD);
        ctx.restore();
      };

      const drawLeg = () => {
        ctx.save();
        ctx.translate(hipX + detachX, hipY + detachY);
        ctx.rotate(effAngle);
        ctx.scale(lenScale, lenScale);
        ctx.drawImage(legImg, -pivX, -pivY, legW, legH);
        ctx.restore();
      };

      if (isFar) {
        drawWheel();
        drawLeg();
      } else {
        drawLeg();
        drawWheel();
      }
      ctx.restore();

      return { axleX, axleY, wheelR: wheelD * 0.5 };
    }

    /* ---------- 精密绘制顶面碳纤维双涵道飞行翼 + 真实高速旋转双桨 ---------- */
    _drawDuctedWing(ctx, topX, topY, S, cfg, t) {
      const wingImg = this._img("wing");
      if (!wingImg) return;
      const liftOff = (cfg.offsetY || 0) * S;
      const power = clamp(cfg.power ?? 0, 0, 1);
      const tilt = cfg.tilt || 0;
      const wingW = S * 1.48;
      const wingH = wingW * (wingImg.naturalHeight / wingImg.naturalWidth);

      ctx.save();
      ctx.translate(topX, topY + liftOff);
      ctx.rotate(tilt);

      // 碳纤维双涵道翼实体（磁吸底座中心位于 (0.50, 0.72)）
      ctx.drawImage(wingImg, -wingW * 0.50, -wingH * 0.72, wingW, wingH);

      // 左右涵道内高速旋转的动态桨影 + 下洗空气气流波纹
      const ducts = [
        { x: -wingW * 0.325, y: -wingH * 0.24, rx: wingW * 0.145, ry: wingH * 0.17, rot: 0.08 },
        { x:  wingW * 0.345, y: -wingH * 0.12, rx: wingW * 0.145, ry: wingH * 0.17, rot: -0.05 },
      ];

      if (power > 0.04) {
        for (let di = 0; di < ducts.length; di++) {
          const d = ducts[di];
          const dir = di === 0 ? 1 : -1;
          // 高速旋转半透明动态模糊桨叶光盘
          ctx.save();
          ctx.translate(d.x, d.y);
          ctx.rotate(d.rot);
          const blurG = ctx.createRadialGradient(0, 0, 2, 0, 0, d.rx);
          blurG.addColorStop(0, `rgba(170, 235, 255, ${(0.28 * power).toFixed(2)})`);
          blurG.addColorStop(0.65, `rgba(110, 210, 245, ${(0.24 * power).toFixed(2)})`);
          blurG.addColorStop(1, "rgba(110, 210, 245, 0)");
          ctx.fillStyle = blurG;
          ctx.beginPath();
          ctx.ellipse(0, 0, d.rx, d.ry, 0, 0, Math.PI * 2);
          ctx.fill();

          // 动态旋转闪动高光桨条（清晰肉眼可见在飞速旋转！）
          const ang = t * (14 + power * 36) * dir;
          ctx.strokeStyle = `rgba(220, 246, 255, ${(0.62 * power).toFixed(2)})`;
          ctx.lineWidth = 2.0;
          for (let b = 0; b < 3; b++) {
            const a = ang + (b * Math.PI * 2) / 3;
            ctx.beginPath();
            ctx.moveTo(Math.cos(a) * d.rx * 0.18, Math.sin(a) * d.ry * 0.18);
            ctx.lineTo(Math.cos(a) * d.rx * 0.92, Math.sin(a) * d.ry * 0.92);
            ctx.stroke();
          }
          ctx.restore();

          // 柔和向下流动的气流涡流环
          for (let k = 0; k < 3; k++) {
            const p = (t * (1.6 + power * 1.4) + k / 3 + di * 0.18) % 1.0;
            const wy = d.y + 16 + p * S * 1.05;
            const wrx = d.rx * lerp(0.85, 1.45, p);
            const wry = d.ry * lerp(0.75, 1.15, p);
            const wa = Math.sin(p * Math.PI) * 0.42 * power;
            ctx.strokeStyle = `rgba(190, 242, 255, ${wa.toFixed(2)})`;
            ctx.lineWidth = 1.7;
            ctx.beginPath();
            ctx.ellipse(d.x, wy, wrx, wry, 0, 0, Math.PI * 2);
            ctx.stroke();
          }
        }
      }
      ctx.restore();
    }

    /* ---------- 绘制一整台（或部分组装）具备真实关节运动学的 Cubini ---------- */
    _drawCubini(ctx, cfg, t) {
      const S = cfg.size || 195;
      const coreKey = cfg.hasFrontScreen ? "coreFront" : "corePlain";
      const coreImg = this._img(coreKey);
      if (!coreImg) return;
      const coreW = S;
      const coreH = coreW * (coreImg.naturalHeight / coreImg.naturalWidth);

      // 1. 地面 / 桌面真实接触软阴影（与机身离地高度物理联动！）
      if (cfg.groundY !== undefined) {
        const dist = Math.max(0, cfg.groundY - cfg.y);
        const hNorm = clamp((dist - S * 0.6) / (S * 2.2), 0, 1);
        const shW = S * lerp(0.92, 1.48, hNorm);
        const shH = S * lerp(0.19, 0.28, hNorm);
        const shA = lerp(0.56, 0.14, hNorm);
        ctx.save();
        const sg = ctx.createRadialGradient(cfg.x, cfg.groundY, 4, cfg.x, cfg.groundY, shW);
        sg.addColorStop(0, `rgba(6, 10, 14, ${shA.toFixed(2)})`);
        sg.addColorStop(0.65, `rgba(6, 10, 14, ${(shA * 0.45).toFixed(2)})`);
        sg.addColorStop(1, "rgba(6, 10, 14, 0)");
        ctx.fillStyle = sg;
        ctx.beginPath();
        ctx.ellipse(cfg.x, cfg.groundY, shW, shH, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }

      ctx.save();
      ctx.translate(cfg.x, cfg.y);
      ctx.rotate(cfg.rot || 0);

      // 2. 远侧弹簧轮足（位于机身背后，带轻微景深压暗）
      if (cfg.farLeg) {
        this._drawWheelLegUnit(ctx, S * 0.14, -S * 0.04, S, cfg.farLeg, true);
      }

      // 3. 切角多面体魔方机身核心
      ctx.drawImage(coreImg, -coreW * 0.5, -coreH * 0.5, coreW, coreH);

      // 4. 独立拆下的黑晶表情屏（组装动画飞入贴合阶段）
      if (cfg.detachedScreen) {
        const scImg = this._img("screen");
        if (scImg) {
          const scW = S * 0.58;
          const scH = scW * (scImg.naturalHeight / scImg.naturalWidth);
          const dx = S * 0.21 + (cfg.detachedScreen.offsetX || 0) * S;
          const dy = S * 0.09 + (cfg.detachedScreen.offsetY || 0) * S;
          ctx.drawImage(scImg, dx - scW * 0.5, dy - scH * 0.5, scW, scH);
        }
      }

      // 5. 正面动态发光像素点阵双眸（会眨眼、看方向、随摔倒/唤醒变表情！）
      if (cfg.hasFrontScreen && cfg.eyes) {
        this._drawPixelEyes(ctx, S, cfg.eyes, t);
      }

      // 6. 顶面扩展配件（云台相机 / 扩展雷达 / 双涵道飞行翼）
      if (cfg.gimbal) {
        const gImg = this._img("gimbal");
        if (gImg) {
          const gw = S * 0.46;
          const gh = gw * (gImg.naturalHeight / gImg.naturalWidth);
          ctx.save();
          ctx.translate(0, -S * 0.29 + (cfg.gimbal.offsetY || 0) * S);
          ctx.rotate(cfg.gimbal.nod || 0);
          ctx.drawImage(gImg, -gw * 0.48, -gh * 0.88, gw, gh);
          ctx.restore();
        }
      }
      if (cfg.lidar) {
        const lImg = this._img("lidar");
        if (lImg) {
          const lw = S * 0.52;
          const lh = lw * (lImg.naturalHeight / lImg.naturalWidth);
          ctx.drawImage(lImg, -lw * 0.5, -S * 0.29 + (cfg.lidar.offsetY || 0) * S - lh * 0.82, lw, lh);
        }
      }
      if (cfg.wing) {
        this._drawDuctedWing(ctx, 0, -S * 0.29, S, cfg.wing, t);
      }

      // 7. 近侧弹簧连杆 + 360° 旋转越野车轮（位于机身最前方）
      if (cfg.nearLeg) {
        this._drawWheelLegUnit(ctx, -S * 0.25, S * 0.055, S, cfg.nearLeg, false);
      }

      // 8. 磁吸锁紧 / 脉冲反撑科技光环特效
      if (cfg.pulse && cfg.pulse.alpha > 0.02) {
        const p = cfg.pulse;
        ctx.save();
        ctx.translate((p.x || 0) * S, (p.y || 0) * S);
        ctx.strokeStyle = p.color || "#64d2ff";
        ctx.globalAlpha = clamp(p.alpha, 0, 1);
        ctx.lineWidth = p.width || 2.6;
        if (p.dashed) ctx.setLineDash([7, 5]);
        ctx.beginPath();
        ctx.ellipse(0, 0, p.rx * S, p.ry * S, p.rot || 0, p.a0 ?? 0, p.a1 ?? Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();
      }

      ctx.restore();
    }

    /* ---------- 真实感前景草叶层（随微风摇摆并响应机器人经过的物理压弯！） ---------- */
    _drawForegroundGrass(ctx, w, h, robotX, robotY, windBoost, t) {
      ctx.save();
      for (const b of GRASS_BLADES) {
        const bx = b.x * w;
        const by = h + 8;
        // 机器人靠近或涵道下洗气流吹过时，草叶产生真实物理倒伏！
        const dx = bx - robotX;
        const proximity = Math.exp(-(dx * dx) / (150 * 150)) * clamp(1 - Math.max(0, h * 0.72 - robotY) / 260, 0, 1);
        const push = proximity * Math.sign(dx || 1) * (42 + windBoost * 55);
        const sway = Math.sin(t * (2.6 + windBoost * 5.0) + b.phase) * (8 + windBoost * 18);
        const tipX = bx + b.lean + sway + push;
        const tipY = by - b.height * (1 - proximity * 0.26);

        ctx.strokeStyle = `hsla(${b.hue}, 38%, ${b.light}%, 0.78)`;
        ctx.lineWidth = b.width;
        ctx.lineCap = "round";
        ctx.beginPath();
        ctx.moveTo(bx, by);
        ctx.quadraticCurveTo(bx + (tipX - bx) * 0.45, by - b.height * 0.55, tipX, tipY);
        ctx.stroke();
      }
      ctx.restore();
    }

    /* ==================== 短片 01：草地灌木林 · 轮式越野行进 ==================== */
    _renderOffroad(ctx, w, h, t, options) {
      const bg = this._img("bgForest");
      const rockImg = this._img("rock");
      const isHero = Boolean(options.isHero);
      const orbit = options.orbit;

      // 地面高度函数（贴合 bg-forest.webp 底部真实泥土碎石树根小径 y ≈ 0.79*h）
      const groundAt = x => {
        const bump = Math.sin(x * 0.015) * 7 + Math.cos(x * 0.031) * 4;
        const rootRamp = -22 * Math.exp(-Math.pow((x - w * 0.46) / 70, 2));
        return h * 0.805 + bump + rootRamp;
      };

      // 1. 绘制森林草地灌木林背景（仅随机器人极柔和缓慢横移，绝不生硬乱抖）
      const bgPan = clamp(lerp(18, -28, t / DURATION) + (orbit ? -orbit.yaw * 36 : 0), -44, 44);
      const bgScale = 1.07 * (orbit ? clamp(orbit.zoom ?? 1, 0.96, 1.28) : 1.0);
      if (bg) {
        const bw = w * bgScale, bh = h * bgScale;
        ctx.drawImage(bg, (w - bw) * 0.5 + bgPan, (h - bh) * 0.5, bw, bh);
      }

      // 2. 放置第 3 幕绊脚凸石（融入泥土路面并带真实接触阴影）
      const rockX = w * 0.58 + bgPan;
      const rockGround = groundAt(rockX);
      if (rockImg) {
        const rw = 112, rh = rw * (rockImg.naturalHeight / rockImg.naturalWidth);
        ctx.save();
        const rsg = ctx.createRadialGradient(rockX, rockGround + 4, 6, rockX, rockGround + 4, rw * 0.58);
        rsg.addColorStop(0, "rgba(8,10,8,0.62)");
        rsg.addColorStop(1, "rgba(8,10,8,0)");
        ctx.fillStyle = rsg;
        ctx.beginPath();
        ctx.ellipse(rockX, rockGround + 4, rw * 0.56, 15, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.drawImage(rockImg, rockX - rw * 0.5, rockGround - rh * 0.74, rw, rh);
        ctx.restore();
      }

      // 3. 计算 Cubini 真实越野物理状态（12 秒完整连续动作）
      const S = isHero ? 196 : 176;
      const wheelOffsetBase = S * 0.74;
      let rx, ry, rot, compN, compF, swingN, swingF, spin, expr, torque, actIdx;
      let pulse = null;
      let dirtKick = 0;

      if (t < 3.2) {
        // 第 1 幕：林间泥土草径高速疾行，轮子真转，弹簧随颠簸高频吸振
        const u = t / 3.2;
        rx = lerp(w * 0.14, w * 0.42, smooth(u));
        const gY = groundAt(rx);
        compN = clamp(0.28 + Math.sin(t * 17) * 0.16, 0.05, 0.85);
        compF = clamp(0.28 + Math.cos(t * 17) * 0.16, 0.05, 0.85);
        ry = gY - wheelOffsetBase + (compN + compF) * 14;
        rot = 0.10 + Math.sin(t * 11) * 0.03;
        swingN = 0.02; swingF = 0.02;
        spin = rx * 0.042;
        expr = "focus";
        torque = 0.95 + Math.abs(Math.sin(t * 10)) * 0.35;
        dirtKick = 1.0;
        actIdx = 0;
      } else if (t < 6.0) {
        // 第 2 幕：青苔树根坡坎真实抛物线腾空跃障 → 落地高阻尼深压缓冲！
        const u = (t - 3.2) / 2.8;
        rx = lerp(w * 0.42, rockX - 58, u);
        const gY = groundAt(rx);
        if (u < 0.18) {
          const k = u / 0.18;
          compN = compF = lerp(0.3, 0.82, Math.sin(k * Math.PI));
          ry = gY - wheelOffsetBase + compN * 20;
          rot = lerp(0.10, -0.18, k);
          swingN = swingF = lerp(0.02, 0.28, k);
          torque = 1.85;
          dirtKick = 1.2;
        } else if (u < 0.72) {
          const k = (u - 0.18) / 0.54;
          const arc = Math.sin(k * Math.PI) * 148;
          ry = gY - wheelOffsetBase - arc;
          rot = lerp(-0.22, 0.14, smooth(k));
          compN = compF = lerp(0.08, 0.52, Math.sin(k * Math.PI));
          swingN = swingF = lerp(0.22, 0.42, Math.sin(k * Math.PI)); // 空中微向后收腿
          torque = 0.28;
          dirtKick = 0.2;
        } else {
          const k = (u - 0.72) / 0.28;
          const damp = Math.exp(-k * 5.2) * Math.sin(k * 10);
          compN = compF = clamp(0.32 + Math.max(0, damp) * 0.68, 0.1, 0.98);
          ry = gY - wheelOffsetBase + compN * 22;
          rot = 0.11 - damp * 0.14;
          swingN = swingF = 0.02;
          torque = 1.45;
          dirtKick = 1.3 * (1 - k);
        }
        spin = rx * 0.044;
        expr = u > 0.18 && u < 0.72 ? "normal" : "focus";
        actIdx = 1;
      } else if (t < 9.2) {
        // 第 3 幕：撞上林间凸石 → 越过石块向前翻滚 85° 摔倒在石块前方 → 轮腿撑地脉冲反撑爬起！
        const u = (t - 6.0) / 3.2;
        const fallX = rockX + 138; // 落在石块右前方空地，石块完整保留在身后清晰可见
        const riseX = rockX + 215; // 弹起落点彻底远离石块不踩穿
        if (u < 0.34) {
          const k = u / 0.34;
          rx = lerp(rockX - 58, fallX, smooth(k));
          const gY = groundAt(rx);
          const hop = Math.sin(k * Math.PI) * 82;
          ry = lerp(gY - wheelOffsetBase, gY - S * 0.44, smooth(k)) - hop;
          rot = lerp(0.11, 1.44, smoother(k));
          compN = compF = lerp(0.3, 0.65, k);
          swingN = swingF = lerp(0.02, 0.45, k);
          spin = (rockX - 58) * 0.044 + k * 2.8;
          expr = "dizzy";
          torque = 0.20;
          dirtKick = k > 0.7 ? 1.4 : 0.4;
        } else if (u < 0.50) {
          const k = (u - 0.34) / 0.16;
          rx = fallX;
          const gY = groundAt(rx);
          ry = gY - S * 0.44;
          rot = 1.44 - Math.sin(k * Math.PI) * 0.05;
          compN = compF = lerp(0.65, 0.88, smooth(k));
          swingN = swingF = lerp(0.45, -0.45, smooth(k)); // 轮腿真实向前下摆抵住泥土
          spin = (rockX - 58) * 0.044 + 2.8;
          expr = "dizzy";
          torque = lerp(0.3, 1.6, k);
        } else {
          const k = (u - 0.50) / 0.50;
          const popK = clamp(k / 0.65, 0, 1);
          rx = lerp(fallX, riseX, smooth(k));
          const gY = groundAt(rx);
          const pop = Math.sin(popK * Math.PI) * 76;
          ry = lerp(gY - S * 0.44, gY - wheelOffsetBase, smooth(popK)) - pop;
          rot = lerp(1.44, 0.06, easeOutBack(clamp(k / 0.72, 0, 1)));
          compN = compF = lerp(0.88, 0.26, smooth(k));
          swingN = swingF = lerp(-0.45, 0.02, smooth(k));
          spin = (rockX - 58) * 0.044 + 2.8 + k * 4.4;
          expr = k < 0.45 ? "focus" : "normal";
          torque = lerp(2.85, 0.80, k);
          dirtKick = k < 0.4 ? 1.5 : 0.4;
          if (k < 0.62) {
            pulse = {
              x: 0, y: 0.05, rx: 0.65 + k * 0.55, ry: 0.65 + k * 0.55,
              a0: -Math.PI * 0.85, a1: -Math.PI * 0.12,
              alpha: Math.sin((k / 0.62) * Math.PI) * 0.88,
              color: "#ff9e5d", width: 3.0, dashed: true,
            };
          }
        }
        actIdx = 2;
      } else {
        // 第 4 幕：恢复平衡，加速冲刺驶出林间阳光小径
        const u = (t - 9.2) / 2.8;
        rx = lerp(rockX + 215, w * 0.94, smooth(u));
        const gY = groundAt(rx);
        compN = clamp(0.26 + Math.sin(t * 18) * 0.14, 0.06, 0.82);
        compF = clamp(0.26 + Math.cos(t * 18) * 0.14, 0.06, 0.82);
        ry = gY - wheelOffsetBase + compN * 14;
        rot = 0.12 + Math.sin(t * 12) * 0.025;
        swingN = swingF = 0.02;
        spin = (rockX - 58) * 0.044 + 7.2 + u * 12;
        expr = "normal";
        torque = 1.05;
        dirtKick = 1.1;
        actIdx = 3;
      }

      // 首屏自动右移构图，彻底避让左侧大标题
      const heroShiftX = isHero ? clamp(w * 0.66 - rx, -60, 260) : 0;
      const drawX = rx + heroShiftX;
      const gYDraw = groundAt(rx);

      // 4. 车轮后方甩起的真实泥土碎屑与林间阳光微尘
      if (dirtKick > 0.1) {
        ctx.save();
        for (let i = 0; i < 16; i++) {
          const p = PARTICLES[i];
          const age = (t * 2.2 + p.seed) % 1.0;
          const dx = drawX - S * 0.25 - age * (95 + p.seed * 65);
          const dy = gYDraw - 6 - Math.sin(age * Math.PI) * (36 + p.seed * 38);
          ctx.fillStyle = i % 3 === 0
            ? `rgba(116, 152, 74, ${(0.55 * (1 - age) * dirtKick).toFixed(2)})`
            : `rgba(132, 102, 72, ${(0.62 * (1 - age) * dirtKick).toFixed(2)})`;
          ctx.beginPath();
          ctx.ellipse(dx, dy, p.size * 1.1, p.size * 0.7, age * 6, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.restore();
      }

      // 5. 第 1 幕泥土路面激光雷达地形扫描细波
      if (!isHero && actIdx === 0) {
        const sp = (t * 0.65) % 1.0;
        const sx = drawX + S * 0.45 + sp * 220;
        const sy = gYDraw - 4;
        ctx.save();
        ctx.strokeStyle = `rgba(100, 214, 255, ${(Math.sin(sp * Math.PI) * 0.58).toFixed(2)})`;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.ellipse(sx, sy, 32 + sp * 55, 8 + sp * 10, 0, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }

      // 6. 绘制骨骼驱动的真运动 Cubini 机器人！
      this._drawCubini(ctx, {
        x: drawX,
        y: ry,
        rot,
        size: S,
        hasFrontScreen: true,
        groundY: gYDraw + 6,
        eyes: { power: 1, expr, lookX: 0.45, lookY: 0 },
        nearLeg: { comp: compN, swing: swingN, spin },
        farLeg: { comp: compF, swing: swingF, spin },
        pulse,
      }, t);

      // 7. 最前景真实感风吹青草遮挡层（Cubini 从草叶后方真实穿过，草叶遇车轮自然倒伏！）
      this._drawForegroundGrass(ctx, w, h, drawX, ry, 0.25, t);

      const deg = Math.round((rot * 180) / Math.PI);
      return {
        actIdx,
        metrics: [
          `${deg >= 0 ? "+" : ""}${deg}°`,
          `${Math.round(((compN + compF) * 0.5) * 100)}%`,
          `${torque.toFixed(2)} N·m`,
        ],
      };
    }

    /* ==================== 短片 02：固定工作台 · 魔方磁吸变形组装（零背景晃动！） ==================== */
    _renderAssembly(ctx, w, h, t, options) {
      const bg = this._img("bgStudio");
      const isHero = Boolean(options.isHero);
      const orbit = options.orbit;

      // 1. 100% 沉稳固定的真实研发工作室岩板工作台（三脚架固定机位，绝不晃动！）
      const panX = orbit ? clamp(-orbit.yaw * 32, -45, 45) : 0;
      const panY = orbit ? clamp(-orbit.pitch * 22, -28, 28) : 0;
      const zoom = orbit ? clamp(orbit.zoom ?? 1, 0.96, 1.28) : 1.0;
      if (bg) {
        const bw = w * zoom, bh = h * zoom;
        ctx.drawImage(bg, (w - bw) * 0.5 + panX, (h - bh) * 0.5 + panY, bw, bh);
      }

      const deskY = h * 0.78 + panY;
      const cx = (isHero ? w * 0.65 : w * 0.52) + panX;
      const S = isHero ? 192 : 176;
      let actIdx, m0, m1, m2;

      if (t < 2.8) {
        // 第 1 幕：六面磁吸核心居中悬浮，屏/左右轮足/碳纤双涵道翼从四周真实平滑飞入爆炸对位！
        const u = t / 2.8;
        const enter = smooth(clamp(u / 0.55, 0, 1));
        const exp = lerp(1.55, 0.85, enter);
        const hoverY = deskY - S * 1.12 + Math.sin(t * 3.0) * 6;

        // 精致磁力引导虚线（零件与核心之间实时相连）
        ctx.save();
        ctx.strokeStyle = "rgba(100, 214, 255, 0.52)";
        ctx.lineWidth = 1.6;
        ctx.setLineDash([6, 6]);
        ctx.lineDashOffset = -(t * 42) % 24;
        ctx.beginPath();
        ctx.moveTo(cx, hoverY - S * 0.28); ctx.lineTo(cx, hoverY - S * (0.28 + exp * 0.68));
        ctx.moveTo(cx - S * 0.25, hoverY + S * 0.05); ctx.lineTo(cx - S * (0.25 + exp * 0.82), hoverY + S * 0.05);
        ctx.moveTo(cx + S * 0.18, hoverY + S * 0.08); ctx.lineTo(cx + S * (0.18 + exp * 0.82), hoverY + S * 0.08);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();

        this._drawCubini(ctx, {
          x: cx,
          y: hoverY,
          size: S,
          hasFrontScreen: false,
          groundY: deskY,
          detachedScreen: { offsetX: exp * 0.92, offsetY: 0.16 },
          nearLeg: { comp: 0.2, swing: 0.02, spin: t * 1.2, detachX: -exp * 0.92, detachY: 0.06 },
          farLeg: { comp: 0.2, swing: 0.02, spin: t * 1.2, detachX: exp * 0.95, detachY: -0.26 },
          wing: { offsetY: -exp * 0.72, power: 0.0 },
        }, t);

        actIdx = 0; m0 = "1 核心 + 4 配件"; m1 = "磁力对位中"; m2 = "爆炸分解态";
      } else if (t < 5.8) {
        // 第 2 幕：屏幕与左右弹簧轮足真实高速飞向核心“咔嗒”磁吸锁紧 → 点阵蓝眼亮起 → 落地站立自平衡！
        const u = (t - 2.8) / 3.0;
        const wingOut = smooth(clamp(u / 0.26, 0, 1));
        const scrSnap = 1 - smooth(clamp((u - 0.05) / 0.28, 0, 1));
        const legSnap = 1 - smooth(clamp((u - 0.22) / 0.30, 0, 1));
        const locked = u >= 0.52;
        const standDrop = smooth(clamp((u - 0.56) / 0.26, 0, 1));
        const landBounce = u > 0.78 ? Math.exp(-(u - 0.78) * 14) * Math.sin((u - 0.78) * 32) : 0;
        const balanceWiggle = u > 0.84 ? Math.sin((u - 0.84) * 24) * 0.07 : 0;

        const hoverY = deskY - S * 1.12;
        const standY = deskY - S * 0.75;
        const ry = lerp(hoverY, standY, standDrop) + Math.max(0, landBounce) * 16;
        const snapPulse = u > 0.48 && u < 0.74 ? Math.sin(((u - 0.48) / 0.26) * Math.PI) : 0;
        const eyeWake = smooth(clamp((u - 0.50) / 0.20, 0, 1));

        this._drawCubini(ctx, {
          x: cx + balanceWiggle * 35,
          y: ry,
          rot: balanceWiggle * 0.8,
          size: S,
          hasFrontScreen: scrSnap < 0.05,
          groundY: deskY,
          detachedScreen: scrSnap >= 0.05 ? { offsetX: scrSnap * 0.88, offsetY: 0.12 * scrSnap } : null,
          eyes: { power: eyeWake, expr: "normal", blink: u > 0.66 && u < 0.74 ? 0.9 : 0 },
          nearLeg: { comp: 0.22 + Math.max(0, landBounce) * 0.55, swing: 0.02, spin: balanceWiggle * 2.5, detachX: -legSnap * 0.88, detachY: legSnap * 0.06 },
          farLeg: { comp: 0.22 + Math.max(0, landBounce) * 0.55, swing: 0.02, spin: balanceWiggle * 2.5, detachX: legSnap * 0.88, detachY: -legSnap * 0.22 },
          wing: wingOut < 0.98 ? { offsetY: -0.72 - wingOut * 2.2, power: 0.0 } : null,
          pulse: snapPulse > 0.02 ? {
            x: -0.25, y: 0.05, rx: 0.18 + (1 - snapPulse) * 0.42, ry: 0.26 + (1 - snapPulse) * 0.5,
            alpha: snapPulse * 0.92, color: "#64d2ff", width: 2.8,
          } : null,
        }, t);

        actIdx = 1;
        m0 = locked ? "4 / 4 已锁紧" : "配件吸合中…";
        m1 = locked ? "24V · CAN 联通" : "握手检测";
        m2 = "单机双轮足";
      } else if (t < 9.2) {
        // 第 3 幕：单机滚轮右移让位，第 2、3 颗带轮魔方核心从左侧真实滚动驶入桌面，面贴面无缝咬合 + 云台/雷达降落吸合 + 六轮齐转前行！
        const u = (t - 5.8) / 3.4;
        const spread = smooth(clamp(u / 0.25, 0, 1));
        const dock2 = smooth(clamp((u - 0.12) / 0.30, 0, 1));
        const dock3 = smooth(clamp((u - 0.28) / 0.30, 0, 1));
        const topDrop = 1 - smooth(clamp((u - 0.55) / 0.20, 0, 1));
        const drive = smooth(clamp((u - 0.74) / 0.26, 0, 1)) * 100;

        const TSize = S * 0.86;
        const spacing = TSize * 0.76; // 严丝合缝面贴面咬合！
        const leadBaseX = cx + lerp(0, TSize * 0.78, spread) + drive;
        const x1 = leadBaseX;
        const x2 = lerp(-TSize * 1.1, x1 - spacing, dock2);
        const x3 = lerp(-TSize * 2.2, x1 - spacing * 2, dock3);
        const trainY = deskY - TSize * 0.74;

        const spin1 = (x1 - cx) * 0.045;
        const spin2 = x2 * 0.045;
        const spin3 = x3 * 0.045;
        const p2 = u > 0.38 && u < 0.56 ? Math.sin(((u - 0.38) / 0.18) * Math.PI) : 0;
        const p3 = u > 0.54 && u < 0.72 ? Math.sin(((u - 0.54) / 0.18) * Math.PI) : 0;

        this._drawCubini(ctx, {
          x: x3, y: trainY - 6, size: TSize, hasFrontScreen: false, groundY: deskY - 6,
          nearLeg: { comp: 0.24, swing: 0.02, spin: spin3 },
          farLeg: { comp: 0.24, swing: 0.02, spin: spin3 },
          lidar: u > 0.45 ? { offsetY: -topDrop * 1.8 } : null,
        }, t);

        this._drawCubini(ctx, {
          x: x2, y: trainY - 3, size: TSize, hasFrontScreen: false, groundY: deskY - 3,
          nearLeg: { comp: 0.24, swing: 0.02, spin: spin2 },
          farLeg: { comp: 0.24, swing: 0.02, spin: spin2 },
          pulse: p3 > 0.02 ? {
            x: -0.38, y: 0.04, rx: 0.16 + (1 - p3) * 0.32, ry: 0.32 + (1 - p3) * 0.36,
            alpha: p3 * 0.9, color: "#ff9e5d", width: 2.8,
          } : null,
        }, t);

        this._drawCubini(ctx, {
          x: x1, y: trainY, size: TSize, hasFrontScreen: true, groundY: deskY,
          eyes: { power: 1, expr: "focus", lookX: 0.35 },
          nearLeg: { comp: 0.24, swing: 0.02, spin: spin1 },
          farLeg: { comp: 0.24, swing: 0.02, spin: spin1 },
          gimbal: u > 0.45 ? { offsetY: -topDrop * 1.8, nod: Math.sin(t * 3) * 0.06 } : null,
          pulse: p2 > 0.02 ? {
            x: -0.38, y: 0.04, rx: 0.16 + (1 - p2) * 0.32, ry: 0.32 + (1 - p2) * 0.36,
            alpha: p2 * 0.9, color: "#ff9e5d", width: 2.8,
          } : null,
        }, t);

        actIdx = 2;
        m0 = dock3 > 0.9 ? "3 核心 · 6 轮足" : "多核滚入级联中";
        m1 = dock3 > 0.9 ? "三机总线同步" : "自动对位锁紧";
        m2 = "六轮越野列车";
      } else {
        // 第 4 幕：后两核脱扣滑退，单核居中；碳纤维双涵道飞行翼从正上方垂直降落咔嗒锁顶，双桨提速将 Cubini 轻盈拉离桌面悬浮！
        const u = (t - 9.2) / 2.8;
        const backOut = smooth(clamp(u / 0.34, 0, 1));
        const wingDrop = 1 - smooth(clamp((u - 0.16) / 0.34, 0, 1));
        const spool = smooth(clamp((u - 0.52) / 0.44, 0, 1));
        const pulseW = u > 0.46 && u < 0.72 ? Math.sin(((u - 0.46) / 0.26) * Math.PI) : 0;

        if (backOut < 0.96) {
          const TSize = S * 0.86;
          const bx2 = lerp(cx + TSize * 0.1, -TSize * 1.4, backOut);
          const bx3 = bx2 - TSize * 0.76;
          for (const bx of [bx3, bx2]) {
            this._drawCubini(ctx, {
              x: bx, y: deskY - TSize * 0.74, size: TSize, hasFrontScreen: false, groundY: deskY,
              nearLeg: { comp: 0.24, swing: 0.02, spin: bx * 0.045 },
              farLeg: { comp: 0.24, swing: 0.02, spin: bx * 0.045 },
            }, t);
          }
        }

        const leadX = lerp(cx + S * 0.72, cx, smooth(clamp(u / 0.36, 0, 1)));
        const hoverLift = spool * 66 + (spool > 0.3 ? Math.sin(t * 5) * 4 * spool : 0);
        const leadY = deskY - S * 0.75 - hoverLift;

        this._drawCubini(ctx, {
          x: leadX,
          y: leadY,
          rot: Math.sin(t * 4) * 0.025 * spool,
          size: S,
          hasFrontScreen: true,
          groundY: deskY,
          eyes: { power: 1, expr: spool > 0.25 ? "track" : "normal" },
          // 空中优雅向后下方收拢轮腿（正值向后折收，彻底露出黑晶屏和蓝眼！）
          nearLeg: { comp: lerp(0.24, 0.72, spool), swing: lerp(0.02, 0.46, spool), spin: leadX * 0.04 },
          farLeg: { comp: lerp(0.24, 0.72, spool), swing: lerp(0.02, 0.46, spool), spin: leadX * 0.04 },
          wing: { offsetY: -wingDrop * 1.9, power: spool * 0.92 },
          pulse: pulseW > 0.02 ? {
            x: 0, y: -0.28, rx: 0.28 + (1 - pulseW) * 0.45, ry: 0.09 + (1 - pulseW) * 0.14,
            alpha: pulseW * 0.95, color: "#5ef2d6", width: 2.8,
          } : null,
        }, t);

        actIdx = 3;
        m0 = wingDrop < 0.05 ? "双涵道翼已锁紧" : "飞翼垂直对位";
        m1 = spool > 0.2 ? "飞控接管 · 预热" : "顶面快拆通电";
        m2 = "空地切换态";
      }

      return { actIdx, metrics: [m0, m1, m2] };
    }

    /* ==================== 短片 03：林间山谷 · 空中悬浮拍摄 ==================== */
    _renderHovercam(ctx, w, h, t, options) {
      const bg = this._img("bgValley");
      const isHero = Boolean(options.isHero);
      const orbit = options.orbit;

      // 1. 黄金时刻山谷森林背景（平缓呼吸级宽银幕微移）
      const bgScale = 1.05 * (orbit ? clamp(orbit.zoom ?? 1, 0.96, 1.26) : 1.0);
      const bgPanX = lerp(12, -16, t / DURATION) + (orbit ? -orbit.yaw * 34 : 0);
      const bgPanY = orbit ? clamp(-orbit.pitch * 22, -26, 26) : 0;
      if (bg) {
        const bw = w * bgScale, bh = h * bgScale;
        ctx.drawImage(bg, (w - bw) * 0.5 + bgPanX, (h - bh) * 0.5 + bgPanY, bw, bh);
      }

      const grassY = h * 0.855;
      const baseS = isHero ? 174 : 162;
      let rx, ry, rot, scaleF, power, legComp, wingTilt, actIdx, altM;
      let windForce = 0;
      let showBeam = false;
      let targetPt = null;

      if (t < 2.8) {
        // 第 1 幕：停在下方野花草地 → 双桨加速吹动草叶 → 真实平稳垂直离地并收拢轮腿！
        const u = t / 2.8;
        const lift = smoother(clamp((u - 0.15) / 0.85, 0, 1));
        rx = isHero ? w * 0.66 : w * 0.34;
        ry = lerp(grassY - baseS * 0.65, h * 0.42, lift);
        rot = Math.sin(u * Math.PI) * -0.04;
        scaleF = 1.0;
        power = lerp(0.15, 0.95, smooth(clamp(u / 0.35, 0, 1)));
        legComp = lerp(0.22, 0.82, lift);
        wingTilt = 0;
        altM = lerp(0.0, 2.2, lift);
        actIdx = 0;
      } else if (t < 5.8) {
        // 第 2 幕：高空悬停遭遇阵风斜袭 → 机身先略微偏右，随即逆风向左压倾稳稳顶回原位！
        const u = (t - 2.8) / 3.0;
        windForce = Math.sin(clamp(u / 0.9, 0, 1) * Math.PI);
        const gustDrift = Math.sin(u * Math.PI * 1.4) * Math.exp(-u * 1.8) * 52;
        rx = (isHero ? w * 0.66 : w * 0.38) + gustDrift;
        ry = h * 0.40 + Math.sin(t * 4.2) * 8;
        rot = -windForce * 0.22 + Math.sin(t * 11) * 0.02 * windForce; // 逆风压倾抗扰！
        scaleF = 1.02;
        power = 0.90 + windForce * 0.1;
        legComp = 0.84;
        wingTilt = windForce * 0.08;
        altM = 2.4 + Math.sin(t * 3.5) * 0.06;
        actIdx = 1;
      } else if (t < 9.2) {
        // 第 3 幕：跨谷低空真实飞行跟拍！沿丝滑曲线从山谷左侧加速掠过草甸指向林间小径！
        const u = (t - 5.8) / 3.4;
        const su = smoother(u);
        rx = lerp(isHero ? w * 0.56 : w * 0.26, isHero ? w * 0.74 : w * 0.68, su);
        ry = lerp(h * 0.41, h * 0.31, su) - Math.sin(u * Math.PI) * 34;
        rot = 0.15 * Math.sin(u * Math.PI); // 向前倾角推进飞行！
        scaleF = lerp(1.02, 0.86, Math.sin(u * Math.PI * 0.65)); // 真实远近透视缩放
        power = 0.96;
        legComp = 0.88;
        wingTilt = 0.05;
        altM = lerp(2.5, 3.6, Math.sin(u * Math.PI * 0.8));
        showBeam = true;
        // 锁定下方真实草径移动目标点（沿右下草径向山谷延伸）
        targetPt = [lerp(w * 0.74, w * 0.81, su), lerp(h * 0.86, h * 0.74, su)];
        actIdx = 2;
      } else {
        // 第 4 幕：回正机身爬升至日落山湖晚霞黄金位轻盈悬停眨眼！
        const u = (t - 9.2) / 2.8;
        const su = smoother(u);
        rx = lerp(isHero ? w * 0.74 : w * 0.68, isHero ? w * 0.68 : w * 0.62, su);
        ry = lerp(h * 0.31, h * 0.38, su) + Math.sin(t * 3.2) * 7;
        rot = Math.sin(t * 2.4) * 0.025;
        scaleF = lerp(0.88, 0.96, su);
        power = 0.88;
        legComp = 0.84;
        wingTilt = 0;
        altM = lerp(3.4, 5.2, su);
        actIdx = 3;
      }

      const S = baseS * scaleF;

      // 2. 第 2 幕可视阵风流线
      if (windForce > 0.05) {
        ctx.save();
        for (let i = 0; i < 6; i++) {
          const p = (t * 1.45 + i * 0.17) % 1.0;
          const wx = lerp(-90, w + 90, p);
          const wy = h * (0.22 + i * 0.085) + Math.sin(p * 7 + i) * 12;
          const g = ctx.createLinearGradient(wx - 110, wy, wx + 110, wy);
          g.addColorStop(0, "rgba(210,242,255,0)");
          g.addColorStop(0.5, `rgba(210,242,255,${(0.34 * windForce).toFixed(2)})`);
          g.addColorStop(1, "rgba(210,242,255,0)");
          ctx.strokeStyle = g;
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.moveTo(wx - 110, wy + 8);
          ctx.quadraticCurveTo(wx, wy - 8, wx + 110, wy + 4);
          ctx.stroke();
        }
        ctx.restore();
      }

      // 3. 第 3 幕柔和半透明光学取景视锥 + 草径锁定对焦框
      if (!isHero && showBeam && targetPt) {
        const ox = rx + S * 0.22;
        const oy = ry + S * 0.06;
        const [tx, ty] = targetPt;
        ctx.save();
        ctx.globalCompositeOperation = "screen";
        const cg = ctx.createLinearGradient(ox, oy, tx, ty);
        cg.addColorStop(0, "rgba(100, 224, 255, 0.30)");
        cg.addColorStop(1, "rgba(100, 224, 255, 0.03)");
        ctx.fillStyle = cg;
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(tx - 58, ty - 28);
        ctx.lineTo(tx + 58, ty + 28);
        ctx.closePath();
        ctx.fill();
        ctx.restore();

        // 目标四角锁定框
        ctx.save();
        const fw = 74, fh = 52, c = 11;
        const fx = tx - fw * 0.5, fy = ty - fh * 0.5;
        ctx.strokeStyle = "#5ef2d6";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.moveTo(fx, fy + c); ctx.lineTo(fx, fy); ctx.lineTo(fx + c, fy);
        ctx.moveTo(fx + fw - c, fy); ctx.lineTo(fx + fw, fy); ctx.lineTo(fx + fw, fy + c);
        ctx.moveTo(fx, fy + fh - c); ctx.lineTo(fx, fy + fh); ctx.lineTo(fx + c, fy + fh);
        ctx.moveTo(fx + fw - c, fy + fh); ctx.lineTo(fx + fw, fy + fh); ctx.lineTo(fx + fw, fy + fh - c);
        ctx.stroke();
        ctx.restore();
      }

      // 4. 蒲公英与林间浮光微粒
      ctx.save();
      for (let i = 0; i < 22; i++) {
        const p = PARTICLES[i + 16];
        const px = ((p.x + t * (0.08 + windForce * 0.22) + 2) % 1) * w;
        const py = ((p.y - t * 0.04 + Math.sin(t * 2.2 + p.phase) * 0.025 + 2) % 1) * h;
        ctx.fillStyle = `rgba(255, 245, 220, ${(0.24 + 0.2 * Math.sin(t * 3 + p.phase)).toFixed(2)})`;
        ctx.beginPath();
        ctx.arc(px, py, p.size * 0.72, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();

      // 5. 绘制真正飞行的 Cubini（双桨高速转动 + 优雅向后下方折收弹簧轮腿，正面点阵双眸 100% 完整！）
      this._drawCubini(ctx, {
        x: rx,
        y: ry,
        rot,
        size: S,
        hasFrontScreen: true,
        groundY: grassY,
        eyes: { power: 1, expr: showBeam ? "track" : "normal", lookX: 0.35, lookY: showBeam ? 0.3 : 0 },
        nearLeg: { comp: legComp * 0.8, swing: 0.48 * legComp, spin: 0 },
        farLeg: { comp: legComp * 0.8, swing: 0.48 * legComp, spin: 0 },
        wing: { offsetY: 0, power, tilt: wingTilt },
      }, t);

      // 6. 草地起飞时的前景青草受下洗气流剧烈摇曳
      this._drawForegroundGrass(ctx, w, h, rx, ry, actIdx === 0 ? 1.15 : 0.2, t);

      // 7. 第 3 幕右下角机载 4K 防抖监控画中画（精准实时裁切下方山谷草径画面，第 4 幕优雅隐藏！）
      if (!isHero && actIdx === 2 && bg) {
        const pipA = smooth(clamp((t - 5.8) / 0.45, 0, 1)) * (1 - smooth(clamp((t - 8.75) / 0.45, 0, 1)));
        if (pipA > 0.02) {
          this._drawValleyCamPIP(ctx, w, h, bg, (t - 5.8) / 3.4, t, pipA);
        }
      }

      // 8. 第 4 幕晚霞定格品牌微落版
      if (!isHero && actIdx === 3) {
        const ba = smooth(clamp((t - 9.8) / 0.9, 0, 1));
        ctx.save();
        ctx.globalAlpha = ba;
        ctx.font = `700 ${Math.round(h * 0.056)}px "DM Sans", system-ui, sans-serif`;
        ctx.fillStyle = "rgba(246, 251, 255, 0.95)";
        ctx.shadowColor = "rgba(0,0,0,0.65)";
        ctx.shadowBlur = 16;
        ctx.fillText("Cubini", w * 0.052, h * 0.71);
        ctx.font = `500 ${Math.round(h * 0.020)}px "IBM Plex Mono", Consolas, monospace`;
        ctx.fillStyle = "rgba(155, 224, 255, 0.92)";
        ctx.fillText("MODULAR POCKET ROBOT · OFF-ROAD · MAGNETIC · AERIAL", w * 0.053, h * 0.752);
        ctx.restore();
      }

      const liftN = (power * 9.6).toFixed(1);
      return {
        actIdx,
        metrics: [`${altM.toFixed(1)} m`, `${liftN} N`, showBeam ? "TRACK 4K60" : "HOVER STABLE"],
      };
    }

    _drawValleyCamPIP(ctx, w, h, bg, u, t, alpha) {
      const pw = Math.round(w * 0.235);
      const ph = Math.round(pw * 0.5625);
      const px = w - pw - Math.round(w * 0.022);
      const py = h - ph - Math.round(h * 0.138);

      ctx.save();
      ctx.globalAlpha = alpha;
      roundRectPath(ctx, px, py, pw, ph, 10);
      ctx.fillStyle = "rgba(6, 15, 26, 0.9)";
      ctx.fill();
      ctx.strokeStyle = "rgba(100, 214, 255, 0.65)";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.clip();

      // 机载 4K 摄像头沿山谷草径平滑推进俯拍画面
      const iw = bg.naturalWidth, ih = bg.naturalHeight;
      const zoom = lerp(2.15, 2.65, smooth(u));
      const sw = iw / zoom, sh = ih / zoom;
      const sx = clamp(lerp(iw * 0.45, iw * 0.62, smooth(u)) - sw * 0.5, 0, iw - sw);
      const sy = clamp(lerp(ih * 0.76, ih * 0.66, smooth(u)) - sh * 0.5, 0, ih - sh);
      ctx.drawImage(bg, sx, sy, sw, sh, px, py, pw, ph);

      // 九宫格与防抖锁定框
      ctx.strokeStyle = "rgba(255,255,255,0.16)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(px + pw / 3, py); ctx.lineTo(px + pw / 3, py + ph);
      ctx.moveTo(px + pw * 2 / 3, py); ctx.lineTo(px + pw * 2 / 3, py + ph);
      ctx.moveTo(px, py + ph / 3); ctx.lineTo(px + pw, py + ph / 3);
      ctx.moveTo(px, py + ph * 2 / 3); ctx.lineTo(px + pw, py + ph * 2 / 3);
      ctx.stroke();

      const fw = pw * 0.34, fh = ph * 0.46, c = 8;
      const fx = px + (pw - fw) * 0.5, fy = py + (ph - fh) * 0.52;
      ctx.strokeStyle = "#5ef2d6";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(fx, fy + c); ctx.lineTo(fx, fy); ctx.lineTo(fx + c, fy);
      ctx.moveTo(fx + fw - c, fy); ctx.lineTo(fx + fw, fy); ctx.lineTo(fx + fw, fy + c);
      ctx.moveTo(fx, fy + fh - c); ctx.lineTo(fx, fy + fh); ctx.lineTo(fx + c, fy + fh);
      ctx.moveTo(fx + fw - c, fy + fh); ctx.lineTo(fx + fw, fy + fh); ctx.lineTo(fx + fw, fy + fh - c);
      ctx.stroke();

      const topG = ctx.createLinearGradient(px, py, px, py + 30);
      topG.addColorStop(0, "rgba(4,10,18,0.82)");
      topG.addColorStop(1, "rgba(4,10,18,0)");
      ctx.fillStyle = topG;
      ctx.fillRect(px, py, pw, 30);

      const pulse = 0.45 + 0.55 * Math.sin(t * 7);
      ctx.fillStyle = `rgba(255, 76, 76, ${pulse.toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(px + 13, py + 14, 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.font = '600 11px "IBM Plex Mono", Consolas, monospace';
      ctx.fillStyle = "#eef6ff";
      ctx.textBaseline = "middle";
      ctx.fillText("CUBINI CAM · 4K 60", px + 22, py + 14.5);

      const botG = ctx.createLinearGradient(px, py + ph - 24, px, py + ph);
      botG.addColorStop(0, "rgba(4,10,18,0)");
      botG.addColorStop(1, "rgba(4,10,18,0.82)");
      ctx.fillStyle = botG;
      ctx.fillRect(px, py + ph - 24, pw, 24);
      ctx.fillStyle = "#8ce9ff";
      ctx.fillText("EIS ON · ACTIVE TRACK", px + 10, py + ph - 10);
      ctx.restore();
    }

    /* ==================== 统一主渲染与字幕合成入口 ==================== */
    renderToCanvas(ctx, w, h, reelIndex, t, options = {}) {
      const reel = REELS[reelIndex] || REELS[0];
      const isHero = Boolean(options.isHero);
      const clean = Boolean(options.clean);
      const time = ((t % DURATION) + DURATION) % DURATION;

      ctx.fillStyle = "#060e18";
      ctx.fillRect(0, 0, w, h);

      let info;
      if (reel.id === "offroad") info = this._renderOffroad(ctx, w, h, time, options);
      else if (reel.id === "assembly") info = this._renderAssembly(ctx, w, h, time, options);
      else info = this._renderHovercam(ctx, w, h, time, options);

      // 电影柔和暗角
      const vig = ctx.createRadialGradient(w * 0.52, h * 0.48, w * 0.28, w * 0.5, h * 0.5, w * 0.72);
      vig.addColorStop(0, "rgba(0,0,0,0)");
      vig.addColorStop(1, isHero ? "rgba(4,10,18,0.56)" : "rgba(4,10,18,0.38)");
      ctx.fillStyle = vig;
      ctx.fillRect(0, 0, w, h);

      if (isHero || clean) return info;

      // 左上角分镜标签 + 底部电影引导字幕 + 底部微细进度条
      const act = reel.acts[info ? info.actIdx : 0] || reel.acts[0];
      ctx.save();
      const padX = Math.round(w * 0.022);
      const padY = Math.round(h * 0.032);
      ctx.font = `600 ${Math.round(h * 0.022)}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
      const badgeText = `${reel.code} · ${act.badge}`;
      const bw = ctx.measureText(badgeText).width + 36;
      const bh = Math.round(h * 0.052);
      ctx.fillStyle = "rgba(6, 15, 26, 0.78)";
      ctx.strokeStyle = "rgba(100, 210, 255, 0.52)";
      ctx.lineWidth = 1.25;
      roundRectPath(ctx, padX, padY, bw, bh, bh * 0.5);
      ctx.fill();
      ctx.stroke();

      const recA = 0.5 + 0.5 * Math.sin(time * 6.5);
      ctx.fillStyle = `rgba(255, 158, 93, ${recA.toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(padX + 16, padY + bh * 0.5, 4.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#eef6ff";
      ctx.textBaseline = "middle";
      ctx.fillText(badgeText, padX + 28, padY + bh * 0.5 + 0.5);

      const subG = ctx.createLinearGradient(0, h * 0.78, 0, h);
      subG.addColorStop(0, "rgba(4, 10, 18, 0)");
      subG.addColorStop(1, "rgba(4, 10, 18, 0.84)");
      ctx.fillStyle = subG;
      ctx.fillRect(0, h * 0.78, w, h * 0.22);

      ctx.font = `500 ${Math.round(h * 0.027)}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "alphabetic";
      ctx.fillStyle = "rgba(246, 250, 255, 0.97)";
      ctx.shadowColor = "rgba(0, 0, 0, 0.9)";
      ctx.shadowBlur = 12;
      ctx.fillText(act.subtitle, w * 0.5, h - Math.round(h * 0.046));
      ctx.shadowBlur = 0;

      const prog = clamp(time / DURATION, 0, 1);
      ctx.fillStyle = "rgba(255, 255, 255, 0.16)";
      ctx.fillRect(0, h - 4, w, 4);
      const barG = ctx.createLinearGradient(0, 0, w * prog, 0);
      barG.addColorStop(0, "#64d2ff");
      barG.addColorStop(1, "#ff9e5d");
      ctx.fillStyle = barG;
      ctx.fillRect(0, h - 4, w * prog, 4);
      ctx.restore();

      return info;
    }
  }

  function pickVideoMime() {
    if (typeof MediaRecorder === "undefined") return "";
    for (const mime of ["video/webm;codecs=vp9", "video/webm;codecs=vp8", "video/webm"]) {
      if (MediaRecorder.isTypeSupported(mime)) return mime;
    }
    return "";
  }

  global.SpiritReels = {
    DURATION,
    REELS,
    CubiniRigEngine,
    pickVideoMime,
  };
})(window);
