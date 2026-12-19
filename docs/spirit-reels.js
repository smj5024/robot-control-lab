"use strict";

/*
 * Cubini 电影级实景融合宣传动画引擎（零外部依赖 · 1280×720 60fps 影视后期合成）
 *
 * 将三组共 12 张照片级实景分镜（草地灌木林越野、实景工业桌面/户外磁吸组装、山谷草地悬浮拍摄）
 * 与真实电影运镜、胶片转场、环境粒子（草屑/浮尘/丁达尔光晕/下洗气流）、克制的 AR 科技叠层
 * （LiDAR 地形扫描、反撑力矩矢量、磁吸总线电光、实景裁切机载 4K 防抖取景画中画）实时合成，
 * 并支持一键录制导出高清 .webm 宣传短片。
 */
(function initCubiniReels(global) {
  const DURATION = 12.0;
  const SHOT_DUR = 3.0;
  const XFADE = 0.45; // 镜头间电影级柔和光晕转场时长（秒）

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const lerp = (a, b, u) => a + (b - a) * clamp(u, 0, 1);
  const smooth = u => {
    const x = clamp(u, 0, 1);
    return x * x * (3 - 2 * x);
  };
  const easeOut = u => {
    const x = clamp(u, 0, 1);
    return 1 - Math.pow(1 - x, 3);
  };

  /* -------------------- 三组宣传片完整导演分镜剧本 -------------------- */
  const REELS = [
    {
      id: "offroad",
      code: "REEL 01",
      fileName: "cubini-reel-01-offroad.webm",
      title: "草地灌木林 · 轮式越野行进",
      shortLabel: "草地越野行进",
      tagline: "林间草径主动悬架 · 树根坡坎腾跃 · 灌木自爬起 · 夕阳草坡跟拍",
      poster: "art/reels/offroad-1.webp",
      heroHeading: "草地灌木，崎岖如履平地",
      heroCaption: "掌上 8 cm 钛银切角魔方 Cubini 磁吸高阻尼弹簧越野轮足，在真实的森林草地、碎石小径与灌木坡坎间敏捷疾行；舍弃沉重变形铰链，磕碰摔倒也能一撑即起。",
      metricLabels: ["机身俯仰", "悬架压缩", "轮毂扭矩"],
      shots: [
        {
          src: "art/reels/offroad-1.webp",
          jump: 0.25,
          label: "① 草径疾行",
          badge: "01 · 森林草径 · 主动弹簧悬架",
          subtitle: "Cubini 双弹簧连杆轮足紧咬林间泥土与碎石，左右独立吸振疾驰穿越灌木草径。",
          cam: { s0: 1.04, s1: 1.14, x0: 0.015, x1: -0.02, y0: 0.01, y1: -0.01, shake: 1.0, rot: -0.006 },
          metrics: u => [`+${Math.round(7 + Math.sin(u * 12) * 3)}°`, `${Math.round(28 + Math.sin(u * 16) * 14)}%`, `${(0.95 + Math.abs(Math.sin(u * 10)) * 0.35).toFixed(2)} N·m`],
        },
        {
          src: "art/reels/offroad-2.webp",
          jump: 3.35,
          label: "② 树根跃障",
          badge: "02 · 树根坡坎 · 凌空缓冲飞跃",
          subtitle: "冲上青苔树根坡坎轻盈腾空，空中实时微调轮腿姿态，准备以高阻尼弹簧稳稳着陆。",
          cam: { s0: 1.02, s1: 1.13, x0: -0.02, x1: 0.015, y0: 0.015, y1: -0.015, shake: 0.35, rot: 0.008 },
          metrics: u => [`+${Math.round(14 - u * 10)}°`, `${Math.round(52 - Math.sin(u * Math.PI) * 28)}%`, `${(0.32 + u * 0.9).toFixed(2)} N·m`],
        },
        {
          src: "art/reels/offroad-3.webp",
          jump: 6.35,
          label: "③ 灌木自爬起",
          badge: "03 · 零铰链抗摔 · 轮腿反撑复位",
          subtitle: "紧凑刚性魔方不怕摔倒；草丛磕碰倾倒后，轮腿瞬间发力反撑地面弹起恢复自平衡。",
          cam: { s0: 1.12, s1: 1.03, x0: 0.01, x1: -0.01, y0: 0.02, y1: -0.01, shake: 0.6, rot: -0.012 },
          metrics: u => [`+${Math.round(lerp(38, 6, smooth(u)))}°`, `${Math.round(lerp(84, 30, smooth(u)))}%`, `${lerp(2.75, 0.85, smooth(u)).toFixed(2)} N·m`],
        },
        {
          src: "art/reels/offroad-4.webp",
          jump: 9.35,
          label: "④ 夕阳跟拍",
          badge: "04 · 夕阳草坡 · 智能视觉随行",
          subtitle: "重回金色林间小道压弯巡航，前置广角镜头持续锁稳前方徒步者，输出丝滑跟拍画面。",
          cam: { s0: 1.03, s1: 1.13, x0: -0.015, x1: 0.02, y0: 0.01, y1: -0.01, shake: 0.55, rot: 0.004 },
          metrics: u => [`+${Math.round(5 + Math.cos(u * 9) * 2)}°`, `${Math.round(24 + Math.sin(u * 12) * 8)}%`, `${(0.88 + Math.sin(u * 8) * 0.16).toFixed(2)} N·m`],
        },
      ],
    },
    {
      id: "assembly",
      code: "REEL 02",
      fileName: "cubini-reel-02-assembly.webm",
      title: "精密磁吸 · 魔方变形组装",
      shortLabel: "魔方变形组装",
      tagline: "六面磁吸分解 · 咔嗒单机苏醒 · 户外六轮列车 · 草地快装双涵道飞翼",
      poster: "art/reels/assembly-3.webp",
      heroHeading: "六面皆可吸，像魔方一样自由组装",
      heroCaption: "告别沉重易损的折叠变形机构，Cubini 六个切角面均集成环形强磁与镀金 Pogo-Pin 总线——桌面即扣成单机，户外三核秒拼六轮越野列车，顶面一键吸装碳纤维飞行翼。",
      metricLabels: ["已吸合模块", "磁吸总线", "当前构型"],
      shots: [
        {
          src: "art/reels/assembly-1.webp",
          jump: 0.25,
          label: "① 六面分解",
          badge: "01 · 核心解剖 · 六面镀金磁吸环",
          subtitle: "电池、IMU 与算力浓缩于 80 mm 切角魔方核心，六面标准磁吸与镀金触点按需拓展配件。",
          cam: { s0: 1.03, s1: 1.12, x0: -0.012, x1: 0.015, y0: 0.01, y1: -0.01, shake: 0.0, rot: 0.004 },
          metrics: () => ["1 核心 + 4 配件", "Pogo 12-Pin", "精密分解态"],
        },
        {
          src: "art/reels/assembly-2.webp",
          jump: 3.35,
          label: "② 咔嗒成型",
          badge: "02 · 磁吸快扣 · 毫秒供电唤醒",
          subtitle: "弹簧轮足与正面黑晶屏精准吸合锁紧，24V 供电与高速总线瞬间联通，像素双眸点亮苏醒。",
          cam: { s0: 1.12, s1: 1.03, x0: 0.018, x1: -0.012, y0: 0.0, y1: 0.0, shake: 0.15, rot: -0.005 },
          metrics: u => [u > 0.35 ? "4 / 4 已锁紧" : "磁吸对位中…", "24V · CAN OK", "单机双轮足"],
        },
        {
          src: "art/reels/assembly-3.webp",
          jump: 6.35,
          label: "③ 六轮合体",
          badge: "03 · 三核级联 · 户外六轮越野列车",
          subtitle: "三颗 Cubini 面贴面直接磁吸拼接，云台相机与扩展雷达自动级联，秒变六轮越障列车。",
          cam: { s0: 1.02, s1: 1.12, x0: -0.02, x1: 0.018, y0: 0.01, y1: -0.01, shake: 0.0, rot: 0.004 },
          metrics: () => ["3 核心 · 6 轮足", "三机总线同步", "六轮越障列车"],
        },
        {
          src: "art/reels/assembly-4.webp",
          jump: 9.35,
          label: "④ 换装飞翼",
          badge: "04 · 形态跃迁 · 顶面快装双涵道翼",
          subtitle: "户外草地随时吸上一体式碳纤维双涵道飞行翼，纯地面行进时一秒取下、零死重负担。",
          cam: { s0: 1.04, s1: 1.13, x0: 0.01, x1: -0.01, y0: 0.018, y1: -0.016, shake: 0.08, rot: -0.004 },
          metrics: u => [u > 0.45 ? "双涵道翼已锁紧" : "顶面磁吸对接", "飞控已接管", "空地切换态"],
        },
      ],
    },
    {
      id: "hovercam",
      code: "REEL 03",
      fileName: "cubini-reel-03-hovercam.webm",
      title: "林间山谷 · 空中悬浮拍摄",
      shortLabel: "空中悬浮拍摄",
      tagline: "草地涵道垂直升空 · 林间抗风稳姿 · 山谷环绕跟拍 + 4K 图传 · 晚霞定格",
      poster: "art/reels/hovercam-4.webp",
      heroHeading: "一键腾空悬停，随身智能航拍精灵",
      heroCaption: "顶面碳纤维双涵道飞行翼瞬间卷起聚焦气流垂直升空，在林间山谷稳健抗风、低空环绕跟拍真实户外探索者，实时输出电影级 4K 防抖画面。",
      metricLabels: ["悬停高度", "双翼总升力", "追踪锁焦"],
      shots: [
        {
          src: "art/reels/hovercam-1.webp",
          jump: 0.25,
          label: "① 草地升空",
          badge: "01 · 垂直起飞 · 野花草地气流升腾",
          subtitle: "碳纤维双涵道旋翼骤然拉升，强劲下洗气流拂动野花青草与蒲公英，双轮足优雅收拢离地。",
          cam: { s0: 1.08, s1: 1.02, x0: 0.0, x1: 0.0, y0: 0.025, y1: -0.02, shake: 0.35, rot: 0.005 },
          metrics: u => [`${lerp(0.2, 1.4, smooth(u)).toFixed(1)} m`, `${lerp(6.4, 9.6, smooth(u)).toFixed(1)} N`, "TAKEOFF"],
        },
        {
          src: "art/reels/hovercam-2.webp",
          jump: 3.35,
          label: "② 林间抗风",
          badge: "02 · 微风悬停 · 双涵道差动稳姿",
          subtitle: "悬停于树冠与林间草坡之上，左右旋翼毫秒级差动配平抵抗林间阵风，机载视野纹丝不动。",
          cam: { s0: 1.03, s1: 1.12, x0: -0.015, x1: 0.015, y0: 0.008, y1: -0.008, shake: 0.12, rot: -0.005 },
          metrics: u => [`${(2.1 + Math.sin(u * 5) * 0.08).toFixed(1)} m`, `${(8.9 + Math.sin(u * 8) * 0.4).toFixed(1)} N`, "EIS LOCK"],
        },
        {
          src: "art/reels/hovercam-3.webp",
          jump: 6.35,
          label: "③ 环绕跟拍",
          badge: "03 · 低空环绕 · 4K 智能构图跟拍",
          subtitle: "黄金时刻低空侧倾环绕跟拍山谷跑者，右下角同步回传防抖 4K 实时取景锁定画面。",
          cam: { s0: 1.02, s1: 1.12, x0: 0.018, x1: -0.018, y0: -0.008, y1: 0.01, shake: 0.1, rot: 0.005 },
          metrics: u => [`${(2.6 + Math.sin(u * 4) * 0.12).toFixed(1)} m`, `${(9.3 + Math.cos(u * 7) * 0.25).toFixed(1)} N`, "LOCK 99.6%"],
        },
        {
          src: "art/reels/hovercam-4.webp",
          jump: 9.35,
          label: "④ 晚霞定格",
          badge: "04 · 拉升渐远 · 日落山海悬停致意",
          subtitle: "拉升至暮色森林山脊与远湖晚霞之上定格悬停，Cubini 随身智能精灵随时准备下一程出发。",
          cam: { s0: 1.12, s1: 1.01, x0: 0.02, x1: -0.012, y0: -0.012, y1: 0.01, shake: 0.06, rot: 0.0 },
          metrics: u => [`${lerp(3.2, 6.8, smooth(u)).toFixed(1)} m`, "9.0 N", "HOLD · 4K60"],
        },
      ],
    },
  ];

  /* -------------------- 确定性环境粒子池（浮尘 / 草屑 / 蒲公英 / 电磁微粒） -------------------- */
  const PARTICLES = Array.from({ length: 46 }, (_, i) => {
    const hash = n => {
      const s = Math.sin(n * 127.1 + 311.7) * 43758.5453;
      return s - Math.floor(s);
    };
    return {
      x: hash(i * 3 + 1),
      y: hash(i * 3 + 2),
      size: 1.4 + hash(i * 3 + 3) * 3.4,
      speed: 0.12 + hash(i * 7 + 4) * 0.34,
      phase: hash(i * 11 + 5) * Math.PI * 2,
      drift: (hash(i * 13 + 6) - 0.5) * 0.25,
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

  /* -------------------- 电影级实景融合合成引擎 -------------------- */
  class CinematicReelEngine {
    constructor() {
      this.images = new Map();
      this.ready = true;
      this.onAssetLoaded = null;
      this._preloadAll();
    }

    _preloadAll() {
      for (const reel of REELS) {
        for (const shot of reel.shots) {
          if (this.images.has(shot.src)) continue;
          const img = new Image();
          img.decoding = "async";
          img.onload = () => {
            if (typeof this.onAssetLoaded === "function") this.onAssetLoaded();
          };
          img.src = shot.src;
          this.images.set(shot.src, img);
        }
      }
    }

    _getImage(src) {
      const img = this.images.get(src);
      return img && img.complete && img.naturalWidth > 0 ? img : null;
    }

    // 按电影机参数绘制单张高精实景底片（支持平滑缩放、平移、微倾与用户视差微调）
    _drawPlate(ctx, w, h, img, shot, u, t, alpha, orbit, isHero) {
      if (!img || alpha <= 0.005) return;
      const c = shot.cam;
      const su = smooth(u);
      const userZoom = orbit ? clamp(orbit.zoom ?? 1, 0.9, 1.38) : 1.0;
      const scale = lerp(c.s0, c.s1, su) * userZoom * (isHero ? 1.03 : 1.0);

      // 物理拟真追拍微震（越野路面微颠簸 / 航拍柔和空气呼吸）
      const shk = (c.shake || 0) * (isHero ? 0.55 : 1.0);
      const vibX = shk * (Math.sin(t * 21) * 1.4 + Math.cos(t * 37) * 0.8);
      const vibY = shk * (Math.cos(t * 25) * 1.9 + Math.sin(t * 43) * 1.0);

      // 镜头平移 + 首屏偏右微构图 + 用户拖拽视差
      const basePanX = lerp(c.x0, c.x1, su) + (isHero ? 0.045 : 0);
      const basePanY = lerp(c.y0, c.y1, su);
      const dragX = orbit ? clamp(-(orbit.yaw || 0) * 0.08, -0.09, 0.09) : 0;
      const dragY = orbit ? clamp(-(orbit.pitch || 0) * 0.08, -0.07, 0.07) : 0;

      const drawW = w * scale;
      const drawH = h * scale;
      const maxShiftX = Math.max(0, (drawW - w) * 0.5);
      const maxShiftY = Math.max(0, (drawH - h) * 0.5);
      const tx = clamp((basePanX + dragX) * w, -maxShiftX, maxShiftX) + vibX;
      const ty = clamp((basePanY + dragY) * h, -maxShiftY, maxShiftY) + vibY;
      const rot = (c.rot || 0) * (su - 0.5);

      ctx.save();
      ctx.globalAlpha = alpha;
      ctx.translate(w * 0.5 + tx, h * 0.5 + ty);
      if (Math.abs(rot) > 1e-4) ctx.rotate(rot);
      ctx.drawImage(img, -drawW * 0.5, -drawH * 0.5, drawW, drawH);
      ctx.restore();
    }

    // 针对每个分镜精准融合的环境动态粒子 + 克制高级的 AR 科技视觉层
    _drawShotFX(ctx, w, h, reelId, shotIdx, u, t, alpha, isHero) {
      if (alpha <= 0.04) return;
      ctx.save();
      ctx.globalAlpha = alpha;

      /* ----- 1. 自然环境光斑 / 丁达尔微尘 / 草屑 / 扬尘 ----- */
      if (reelId === "offroad") {
        // 林间金色阳光尘粒与草屑飘飞
        for (let i = 0; i < 28; i++) {
          const p = PARTICLES[i];
          const px = ((p.x - t * p.speed * 0.42 + 2) % 1) * w;
          const py = ((p.y + Math.sin(t * 2.2 + p.phase) * 0.04 + t * 0.05) % 1) * h;
          const isDust = i < 14;
          ctx.fillStyle = isDust
            ? `rgba(255, 224, 168, ${(0.22 + 0.25 * Math.sin(t * 3 + p.phase)).toFixed(2)})`
            : `rgba(176, 152, 114, 0.38)`;
          ctx.beginPath();
          ctx.ellipse(px, py, p.size * (isDust ? 1.0 : 1.5), p.size * 0.65, t * 2 + p.phase, 0, Math.PI * 2);
          ctx.fill();
        }
        // 林间温暖丁达尔斜射阳光（柔光叠加）
        ctx.save();
        ctx.globalCompositeOperation = "screen";
        const sunX = lerp(w * 0.28, w * 0.42, smooth(u));
        const ray = ctx.createLinearGradient(sunX, 0, sunX + w * 0.25, h * 0.85);
        ray.addColorStop(0, "rgba(255, 222, 158, 0.16)");
        ray.addColorStop(0.55, "rgba(255, 210, 140, 0.05)");
        ray.addColorStop(1, "rgba(255, 210, 140, 0)");
        ctx.fillStyle = ray;
        ctx.beginPath();
        ctx.moveTo(sunX - w * 0.12, 0);
        ctx.lineTo(sunX + w * 0.14, 0);
        ctx.lineTo(sunX + w * 0.36, h);
        ctx.lineTo(sunX - w * 0.02, h);
        ctx.closePath();
        ctx.fill();
        ctx.restore();

        // 克制科技叠层（非 Hero 时增强宣传技术表达）
        if (!isHero) {
          if (shotIdx === 0) {
            // Shot 1：前方泥土碎石路上的激光雷达地形扫描波
            const scanP = (t * 0.48) % 1.0;
            const sy = lerp(h * 0.92, h * 0.42, scanP);
            const sw = lerp(w * 0.72, w * 0.22, scanP);
            const sx = lerp(w * 0.44, w * 0.22, scanP);
            const sa = Math.sin(scanP * Math.PI) * 0.62;
            ctx.strokeStyle = `rgba(100, 214, 255, ${sa.toFixed(2)})`;
            ctx.lineWidth = 1.6;
            ctx.beginPath();
            ctx.ellipse(sx, sy, sw * 0.5, sw * 0.09, -0.06, 0, Math.PI * 2);
            ctx.stroke();
            this._drawCallout(ctx, w * 0.29, h * 0.56, w * 0.14, h * 0.42, "TERRAIN LIDAR · ACTIVE", "#64d2ff");
          } else if (shotIdx === 1) {
            // Shot 2：凌空跃障高度标尺
            const ay = h * 0.61;
            const by = h * 0.77;
            const x = w * 0.54;
            ctx.strokeStyle = "rgba(100, 214, 255, 0.75)";
            ctx.lineWidth = 1.4;
            ctx.setLineDash([4, 4]);
            ctx.beginPath(); ctx.moveTo(x, ay); ctx.lineTo(x, by); ctx.stroke();
            ctx.setLineDash([]);
            this._drawCallout(ctx, x, (ay + by) * 0.5, w * 0.73, h * 0.71, "AIRBORNE · DAMPING READY", "#64d2ff");
          } else if (shotIdx === 2) {
            // Shot 3：灌木草丛磕碰自爬起力矩弧
            const pulse = 0.55 + 0.45 * Math.sin(t * 7.5);
            const cx = w * 0.53, cy = h * 0.50;
            ctx.strokeStyle = `rgba(255, 166, 94, ${(0.72 * pulse).toFixed(2)})`;
            ctx.lineWidth = 2.6;
            ctx.setLineDash([7, 5]);
            ctx.beginPath();
            ctx.arc(cx, cy, h * 0.29, -Math.PI * 0.85, -Math.PI * 0.18);
            ctx.stroke();
            ctx.setLineDash([]);
            this._drawCallout(ctx, cx + h * 0.24, cy - h * 0.16, w * 0.75, h * 0.28, "SELF-RIGHTING · 2.6 N·m", "#ff9e5d");
          } else if (shotIdx === 3) {
            // Shot 4：远方徒步者跟拍视觉锁定框（精确锚定 offroad-4 徒步者位置）
            const tx = w * 0.682, ty = h * 0.245, fw = w * 0.088, fh = h * 0.34;
            this._drawTrackBox(ctx, tx - fw * 0.5, ty - fh * 0.45, fw, fh, "#5ef2d6", "SUBJECT LOCK · 4.8m");
          }
        }
      } else if (reelId === "assembly") {
        // 科技光尘（极淡冷青浮光点）
        for (let i = 0; i < 18; i++) {
          const p = PARTICLES[i + 15];
          const px = ((p.x + Math.sin(t * 0.7 + p.phase) * 0.04 + 1) % 1) * w;
          const py = ((p.y - t * p.speed * 0.16 + 2) % 1) * h;
          ctx.fillStyle = `rgba(120, 220, 255, ${(0.18 + 0.22 * Math.sin(t * 2.5 + p.phase)).toFixed(2)})`;
          ctx.beginPath();
          ctx.arc(px, py, p.size * 0.75, 0, Math.PI * 2);
          ctx.fill();
        }
        if (!isHero) {
          if (shotIdx === 0) {
            // Shot 1：精密磁吸爆炸对齐虚线与工业标注
            const flow = -(t * 36) % 24;
            ctx.strokeStyle = "rgba(100, 214, 255, 0.58)";
            ctx.lineWidth = 1.5;
            ctx.setLineDash([6, 6]);
            ctx.lineDashOffset = flow;
            ctx.beginPath();
            ctx.moveTo(w * 0.50, h * 0.31); ctx.lineTo(w * 0.50, h * 0.39); // 飞翼→顶面
            ctx.moveTo(w * 0.33, h * 0.53); ctx.lineTo(w * 0.41, h * 0.56); // 左轮→左面
            ctx.moveTo(w * 0.68, h * 0.55); ctx.lineTo(w * 0.61, h * 0.57); // 右轮→右面
            ctx.stroke();
            ctx.setLineDash([]);
            this._drawCallout(ctx, w * 0.66, h * 0.22, w * 0.79, h * 0.22, "CARBON DUCT WING", "#64d2ff");
            this._drawCallout(ctx, w * 0.47, h * 0.43, w * 0.14, h * 0.31, "6-FACE POGO BUS · 24V", "#ffba75");
            this._drawCallout(ctx, w * 0.24, h * 0.66, w * 0.12, h * 0.75, "MAG-SPRING WHEEL", "#64d2ff");
          } else if (shotIdx === 1) {
            // Shot 2：左右磁吸接缝呼吸电弧光环
            const pulse = (t * 1.4) % 1.0;
            for (const pt of [[0.388, 0.465], [0.702, 0.415]]) {
              const r = 18 + pulse * 48;
              ctx.strokeStyle = `rgba(100, 224, 255, ${(Math.sin(pulse * Math.PI) * 0.72).toFixed(2)})`;
              ctx.lineWidth = 2.0;
              ctx.beginPath();
              ctx.ellipse(w * pt[0], h * pt[1], r * 0.62, r, 0.08, 0, Math.PI * 2);
              ctx.stroke();
            }
            this._drawCallout(ctx, w * 0.388, h * 0.465, w * 0.15, h * 0.33, "MAGNETIC SNAP · LOCKED", "#5ef2d6");
          } else if (shotIdx === 2) {
            // Shot 3：三核级联脉冲光条与标注
            const wave = (t * 1.2) % 1.0;
            const px = lerp(w * 0.37, w * 0.72, wave);
            const py = lerp(h * 0.52, h * 0.40, wave);
            const g = ctx.createRadialGradient(px, py, 2, px, py, 46);
            g.addColorStop(0, "rgba(100, 225, 255, 0.45)");
            g.addColorStop(1, "rgba(100, 225, 255, 0)");
            ctx.fillStyle = g;
            ctx.beginPath(); ctx.arc(px, py, 46, 0, Math.PI * 2); ctx.fill();
            this._drawCallout(ctx, w * 0.37, h * 0.27, w * 0.17, h * 0.25, "GIMBAL CAM MODULE", "#64d2ff");
            this._drawCallout(ctx, w * 0.65, h * 0.25, w * 0.79, h * 0.23, "EXT BATTERY / LIDAR", "#ffba75");
          } else if (shotIdx === 3) {
            // Shot 4：顶面双涵道垂直锁紧能量光环
            const pulse = (t * 1.6) % 1.0;
            const ry = lerp(h * 0.35, h * 0.42, pulse);
            ctx.strokeStyle = `rgba(100, 228, 255, ${(Math.sin(pulse * Math.PI) * 0.8).toFixed(2)})`;
            ctx.lineWidth = 2.0;
            ctx.beginPath();
            ctx.ellipse(w * 0.506, ry, 58, 12, 0, 0, Math.PI * 2);
            ctx.stroke();
            this._drawCallout(ctx, w * 0.506, h * 0.385, w * 0.75, h * 0.36, "QUICK-MOUNT · FLIGHT MODE", "#5ef2d6");
          }
        }
      } else if (reelId === "hovercam") {
        // 蒲公英绒毛 / 林间气流浮光粒子
        for (let i = 0; i < 30; i++) {
          const p = PARTICLES[i + 10];
          const vx = shotIdx === 1 ? 0.55 : 0.22;
          const vy = shotIdx === 0 ? -0.18 : 0.04;
          const px = ((p.x + t * p.speed * vx + 2) % 1) * w;
          const py = ((p.y + t * p.speed * vy + Math.sin(t * 2 + p.phase) * 0.03 + 2) % 1) * h;
          ctx.fillStyle = `rgba(255, 246, 224, ${(0.24 + 0.25 * Math.sin(t * 3.5 + p.phase)).toFixed(2)})`;
          ctx.beginPath();
          ctx.arc(px, py, p.size * 0.85, 0, Math.PI * 2);
          ctx.fill();
        }
        // Shot 1：双涵道向下柔光气流涟漪
        if (shotIdx === 0) {
          for (const dx of [0.32, 0.65]) {
            for (let k = 0; k < 2; k++) {
              const pr = (t * 1.8 + k * 0.5) % 1.0;
              const wy = lerp(h * 0.32, h * 0.68, pr);
              const wr = lerp(38, 92, pr);
              ctx.strokeStyle = `rgba(190, 242, 255, ${(Math.sin(pr * Math.PI) * 0.34).toFixed(2)})`;
              ctx.lineWidth = 1.8;
              ctx.beginPath();
              ctx.ellipse(w * dx, wy, wr, wr * 0.22, 0, 0, Math.PI * 2);
              ctx.stroke();
            }
          }
        } else if (shotIdx === 1 && !isHero) {
          // Shot 2：林间阵风微流线 + 抗风补偿标注
          for (let i = 0; i < 5; i++) {
            const pr = (t * 0.9 + i * 0.21) % 1.0;
            const wx = lerp(-80, w + 80, pr);
            const wy = h * (0.24 + i * 0.11) + Math.sin(pr * 8 + i) * 10;
            const g = ctx.createLinearGradient(wx - 90, wy, wx + 90, wy);
            g.addColorStop(0, "rgba(180,235,255,0)");
            g.addColorStop(0.5, "rgba(180,235,255,0.28)");
            g.addColorStop(1, "rgba(180,235,255,0)");
            ctx.strokeStyle = g;
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            ctx.moveTo(wx - 90, wy + 8);
            ctx.quadraticCurveTo(wx, wy - 6, wx + 90, wy + 4);
            ctx.stroke();
          }
          this._drawCallout(ctx, w * 0.68, h * 0.30, w * 0.79, h * 0.24, "WIND COMP · DIFF THRUST", "#64d2ff");
        } else if (shotIdx === 2 && !isHero) {
          // Shot 3：从空中 Cubini 指向奔跑者的极淡光学取景视锥 + 探索者自动锁定框
          const ox = w * 0.655, oy = h * 0.295;
          const tx = w * 0.365, ty = h * 0.56;
          ctx.save();
          ctx.globalCompositeOperation = "screen";
          const coneG = ctx.createLinearGradient(ox, oy, tx, ty);
          coneG.addColorStop(0, "rgba(100, 224, 255, 0.26)");
          coneG.addColorStop(1, "rgba(100, 224, 255, 0.02)");
          ctx.fillStyle = coneG;
          ctx.beginPath();
          ctx.moveTo(ox, oy);
          ctx.lineTo(tx - w * 0.075, ty - h * 0.26);
          ctx.lineTo(tx + w * 0.075, ty + h * 0.28);
          ctx.closePath();
          ctx.fill();
          ctx.restore();
          this._drawTrackBox(ctx, tx - w * 0.072, ty - h * 0.295, w * 0.144, h * 0.58, "#5ef2d6", "TRACK LOCK · 4K 60");
        } else if (shotIdx === 3) {
          // Shot 4：晚霞太阳横条电影光学眩光 + 结尾克制 Cubini 品牌微落版
          ctx.save();
          ctx.globalCompositeOperation = "screen";
          const fl = ctx.createRadialGradient(w * 0.14, h * 0.26, 4, w * 0.14, h * 0.26, w * 0.28);
          fl.addColorStop(0, "rgba(255, 214, 152, 0.28)");
          fl.addColorStop(1, "rgba(255, 180, 100, 0)");
          ctx.fillStyle = fl;
          ctx.fillRect(0, 0, w, h);
          ctx.restore();
          if (!isHero && u > 0.38) {
            const ba = smooth((u - 0.38) / 0.35);
            ctx.save();
            ctx.globalAlpha = alpha * ba;
            ctx.font = `700 ${Math.round(h * 0.054)}px "DM Sans", system-ui, sans-serif`;
            ctx.fillStyle = "rgba(246, 251, 255, 0.94)";
            ctx.shadowColor = "rgba(0,0,0,0.65)";
            ctx.shadowBlur = 16;
            ctx.fillText("Cubini", w * 0.055, h * 0.72);
            ctx.font = `500 ${Math.round(h * 0.020)}px "IBM Plex Mono", Consolas, monospace`;
            ctx.fillStyle = "rgba(160, 224, 255, 0.9)";
            ctx.fillText("MODULAR POCKET ROBOT · PROTOTYPE FILM", w * 0.056, h * 0.76);
            ctx.restore();
          }
        }
      }

      ctx.restore();
    }

    _drawCallout(ctx, ax, ay, lx, ly, text, color) {
      ctx.save();
      ctx.strokeStyle = color;
      ctx.fillStyle = color;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(ax, ay, 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.beginPath();
      ctx.arc(ax, ay, 8.5, 0, Math.PI * 2);
      ctx.globalAlpha *= 0.45;
      ctx.stroke();
      ctx.globalAlpha = 1;

      const midX = (ax + lx) * 0.5;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(midX, ly);
      ctx.lineTo(lx, ly);
      ctx.stroke();

      ctx.font = '600 12px "IBM Plex Mono", Consolas, monospace';
      const tw = ctx.measureText(text).width;
      const pad = 10;
      const boxW = tw + pad * 2;
      const boxH = 24;
      const bx = lx >= ax ? lx : lx - boxW;
      const by = ly - boxH * 0.5;
      ctx.fillStyle = "rgba(6, 15, 26, 0.78)";
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.1;
      roundRectPath(ctx, bx, by, boxW, boxH, 6);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#eef7ff";
      ctx.textBaseline = "middle";
      ctx.fillText(text, bx + pad, ly + 0.5);
      ctx.restore();
    }

    _drawTrackBox(ctx, x, y, w, h, color, label) {
      ctx.save();
      const c = Math.min(18, w * 0.24, h * 0.16);
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.moveTo(x, y + c); ctx.lineTo(x, y); ctx.lineTo(x + c, y);
      ctx.moveTo(x + w - c, y); ctx.lineTo(x + w, y); ctx.lineTo(x + w, y + c);
      ctx.moveTo(x, y + h - c); ctx.lineTo(x, y + h); ctx.lineTo(x + c, y + h);
      ctx.moveTo(x + w - c, y + h); ctx.lineTo(x + w, y + h); ctx.lineTo(x + w, y + h - c);
      ctx.stroke();

      ctx.font = '600 11.5px "IBM Plex Mono", Consolas, monospace';
      const tw = ctx.measureText(label).width + 14;
      ctx.fillStyle = "rgba(6, 16, 26, 0.8)";
      roundRectPath(ctx, x, y - 24, tw, 20, 5);
      ctx.fill();
      ctx.fillStyle = color;
      ctx.textBaseline = "middle";
      ctx.fillText(label, x + 7, y - 13.5);
      ctx.restore();
    }

    // 右下角「实时机载 4K 防抖取景画中画」：直接裁切真实探索者镜头，呈现逼真图传监控感！
    _drawLiveViewfinderPIP(ctx, w, h, reel, shotIdx, t) {
      const pw = Math.round(w * 0.235);
      const ph = Math.round(pw * 0.5625);
      const px = w - pw - Math.round(w * 0.022);
      const py = h - ph - Math.round(h * 0.138);

      // 优先从 hovercam-3 实拍探索者画面实时裁切稳定构图，未加载时降级当前镜头
      const runnerImg = this._getImage(reel.shots[2].src) || this._getImage(reel.shots[shotIdx].src);

      ctx.save();
      roundRectPath(ctx, px, py, pw, ph, 10);
      ctx.fillStyle = "rgba(6, 15, 26, 0.9)";
      ctx.fill();
      ctx.strokeStyle = "rgba(100, 214, 255, 0.65)";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.clip();

      if (runnerImg) {
        // 围绕探索者（hovercam-3 中 x≈0.365, y≈0.48）进行平滑电子防抖变焦裁切
        const iw = runnerImg.naturalWidth;
        const ih = runnerImg.naturalHeight;
        const zoom = 2.05 + Math.sin(t * 0.85) * 0.14;
        const sw = iw / zoom;
        const sh = ih / zoom;
        const sx = clamp(iw * 0.365 - sw * 0.5 + Math.sin(t * 1.7) * 14, 0, iw - sw);
        const sy = clamp(ih * 0.48 - sh * 0.5 + Math.cos(t * 1.4) * 8, 0, ih - sh);
        ctx.drawImage(runnerImg, sx, sy, sw, sh, px, py, pw, ph);
        // 轻微机载色彩微调
        ctx.fillStyle = "rgba(8, 22, 34, 0.18)";
        ctx.fillRect(px, py, pw, ph);
      }

      // 构图九宫格与中央绿色追踪框
      ctx.strokeStyle = "rgba(255,255,255,0.16)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(px + pw / 3, py); ctx.lineTo(px + pw / 3, py + ph);
      ctx.moveTo(px + pw * 2 / 3, py); ctx.lineTo(px + pw * 2 / 3, py + ph);
      ctx.moveTo(px, py + ph / 3); ctx.lineTo(px + pw, py + ph / 3);
      ctx.moveTo(px, py + ph * 2 / 3); ctx.lineTo(px + pw, py + ph * 2 / 3);
      ctx.stroke();

      const fw = pw * 0.34, fh = ph * 0.58;
      const fx = px + (pw - fw) * 0.5 + Math.sin(t * 2.1) * 3;
      const fy = py + (ph - fh) * 0.52;
      const c = 9;
      ctx.strokeStyle = "#5ef2d6";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(fx, fy + c); ctx.lineTo(fx, fy); ctx.lineTo(fx + c, fy);
      ctx.moveTo(fx + fw - c, fy); ctx.lineTo(fx + fw, fy); ctx.lineTo(fx + fw, fy + c);
      ctx.moveTo(fx, fy + fh - c); ctx.lineTo(fx, fy + fh); ctx.lineTo(fx + c, fy + fh);
      ctx.moveTo(fx + fw - c, fy + fh); ctx.lineTo(fx + fw, fy + fh); ctx.lineTo(fx + fw, fy + fh - c);
      ctx.stroke();

      // 顶部深色微渐变压底确保图传字清晰
      const topG = ctx.createLinearGradient(px, py, px, py + 32);
      topG.addColorStop(0, "rgba(4,10,18,0.82)");
      topG.addColorStop(1, "rgba(4,10,18,0)");
      ctx.fillStyle = topG;
      ctx.fillRect(px, py, pw, 32);

      const pulse = 0.45 + 0.55 * Math.sin(t * 7);
      ctx.fillStyle = `rgba(255, 76, 76, ${pulse.toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(px + 13, py + 14, 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.font = '600 11px "IBM Plex Mono", Consolas, monospace';
      ctx.fillStyle = "#eef6ff";
      ctx.textBaseline = "middle";
      ctx.fillText("CUBINI CAM · 4K 60", px + 22, py + 14.5);

      const botG = ctx.createLinearGradient(px, py + ph - 26, px, py + ph);
      botG.addColorStop(0, "rgba(4,10,18,0)");
      botG.addColorStop(1, "rgba(4,10,18,0.82)");
      ctx.fillStyle = botG;
      ctx.fillRect(px, py + ph - 26, pw, 26);
      ctx.fillStyle = "#8ce9ff";
      ctx.fillText("EIS ON · ACTIVE TRACK", px + 10, py + ph - 11);
      ctx.restore();
    }

    /* ==================== 主合成渲染入口 ==================== */
    renderToCanvas(ctx, w, h, reelIndex, t, options = {}) {
      const reel = REELS[reelIndex] || REELS[0];
      const isHero = Boolean(options.isHero);
      const clean = Boolean(options.clean);
      const orbit = options.orbit || null;

      const time = ((t % DURATION) + DURATION) % DURATION;
      const shotIdx = Math.min(3, Math.floor(time / SHOT_DUR));
      const localT = time - shotIdx * SHOT_DUR;
      const u = clamp(localT / SHOT_DUR, 0, 1);
      const shot = reel.shots[shotIdx];

      // 暗夜影院底色
      ctx.fillStyle = "#060e18";
      ctx.fillRect(0, 0, w, h);

      // 计算与下一镜头的平滑胶片柔光叠化转场
      let blend = 0;
      const nextIdx = (shotIdx + 1) % reel.shots.length;
      if (localT > SHOT_DUR - XFADE) {
        blend = smooth((localT - (SHOT_DUR - XFADE)) / XFADE);
      }

      const curImg = this._getImage(shot.src);
      const nextImg = blend > 0.005 ? this._getImage(reel.shots[nextIdx].src) : null;

      // 1. 绘制当前实景电影底片与动态特效
      this._drawPlate(ctx, w, h, curImg, shot, u, time, 1.0, orbit, isHero);
      this._drawShotFX(ctx, w, h, reel.id, shotIdx, u, time, 1.0 - blend, isHero);

      // 2. 转场叠化下一镜头 + 极轻微胶片闪切光晕
      if (blend > 0.005 && nextImg) {
        const nextU = (localT - (SHOT_DUR - XFADE)) / SHOT_DUR;
        this._drawPlate(ctx, w, h, nextImg, reel.shots[nextIdx], Math.max(0, nextU), time, blend, orbit, isHero);
        this._drawShotFX(ctx, w, h, reel.id, nextIdx, Math.max(0, nextU), time, blend, isHero);
        const flash = Math.sin(blend * Math.PI) * 0.14;
        ctx.fillStyle = `rgba(220, 242, 255, ${flash.toFixed(3)})`;
        ctx.fillRect(0, 0, w, h);
      }

      // 3. 电影级四周柔和暗角（强化画面纵深）
      const vig = ctx.createRadialGradient(w * 0.52, h * 0.48, w * 0.28, w * 0.5, h * 0.5, w * 0.72);
      vig.addColorStop(0, "rgba(0,0,0,0)");
      vig.addColorStop(1, isHero ? "rgba(4,10,18,0.58)" : "rgba(4,10,18,0.42)");
      ctx.fillStyle = vig;
      ctx.fillRect(0, 0, w, h);

      const metrics = shot.metrics(u);
      if (isHero) return { actIdx: shotIdx, metrics };

      // 4. REEL 03 专属右下角实时机载 4K 取景画中画（第 2 幕渐显、第 3 幕全程显示、第 4 幕晚霞落版平滑淡出不遮挡主体）
      if (reel.id === "hovercam" && shotIdx >= 1) {
        let pipAlpha = 1.0;
        if (shotIdx === 1) pipAlpha = smooth(u * 2.2);
        else if (shotIdx === 3) pipAlpha = 1.0 - smooth(u * 3.8);
        if (pipAlpha > 0.02) {
          ctx.save();
          ctx.globalAlpha = pipAlpha;
          this._drawLiveViewfinderPIP(ctx, w, h, reel, shotIdx, time);
          ctx.restore();
        }
      }

      if (clean) return { actIdx: shotIdx, metrics };

      // 5. 左上角分镜胶囊 + 底部电影字幕 + 双色时间进度细条
      ctx.save();
      const padX = Math.round(w * 0.022);
      const padY = Math.round(h * 0.032);
      ctx.font = `600 ${Math.round(h * 0.022)}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
      const badgeText = `${reel.code} · ${shot.badge}`;
      const bw = ctx.measureText(badgeText).width + 36;
      const bh = Math.round(h * 0.052);
      ctx.fillStyle = "rgba(6, 15, 26, 0.78)";
      ctx.strokeStyle = "rgba(100, 210, 255, 0.52)";
      ctx.lineWidth = 1.25;
      roundRectPath(ctx, padX, padY, bw, bh, bh * 0.5);
      ctx.fill();
      ctx.stroke();

      const recAlpha = 0.5 + 0.5 * Math.sin(time * 6.5);
      ctx.fillStyle = `rgba(255, 158, 93, ${recAlpha.toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(padX + 16, padY + bh * 0.5, 4.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#eef6ff";
      ctx.textBaseline = "middle";
      ctx.fillText(badgeText, padX + 28, padY + bh * 0.5 + 0.5);

      // 底部深色渐变衬底 + 电影中文引导字幕
      const subGrad = ctx.createLinearGradient(0, h * 0.76, 0, h);
      subGrad.addColorStop(0, "rgba(4, 10, 18, 0)");
      subGrad.addColorStop(1, "rgba(4, 10, 18, 0.86)");
      ctx.fillStyle = subGrad;
      ctx.fillRect(0, h * 0.76, w, h * 0.24);

      const fontSize = Math.round(h * 0.028);
      ctx.font = `500 ${fontSize}px "DM Sans", "PingFang SC", "Microsoft YaHei", sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "alphabetic";
      ctx.fillStyle = "rgba(246, 250, 255, 0.97)";
      ctx.shadowColor = "rgba(0, 0, 0, 0.9)";
      ctx.shadowBlur = 12;
      ctx.fillText(shot.subtitle, w * 0.5, h - Math.round(h * 0.05));
      ctx.shadowBlur = 0;

      // 底部双色微细进度条 + 四幕分段刻度点
      const prog = clamp(time / DURATION, 0, 1);
      ctx.fillStyle = "rgba(255, 255, 255, 0.16)";
      ctx.fillRect(0, h - 4, w, 4);
      const barG = ctx.createLinearGradient(0, 0, w * prog, 0);
      barG.addColorStop(0, "#64d2ff");
      barG.addColorStop(1, "#ff9e5d");
      ctx.fillStyle = barG;
      ctx.fillRect(0, h - 4, w * prog, 4);
      for (let i = 1; i < 4; i++) {
        ctx.fillStyle = "rgba(6, 14, 24, 0.85)";
        ctx.fillRect((w * i) / 4 - 1, h - 4, 2, 4);
      }
      ctx.restore();

      return { actIdx: shotIdx, metrics };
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
    CinematicReelEngine,
    pickVideoMime,
  };
})(window);
