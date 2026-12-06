/**
 * High-DPI Canvas renderers for:
 * 1. Shared-scale cart-pole physical stage (overlay mode and stacked dual-track mode).
 * 2. Synchronized time-series charts: x(t), theta(t) in degrees, and step-held force u(t).
 */

import { formatSigned } from "./parser.js";

export const COLORS = {
  lqr: "#0284c7",
  lqrDark: "#0369a1",
  lqrSoft: "rgba(2, 132, 199, 0.14)",
  lqrReq: "rgba(2, 132, 199, 0.50)",
  pid: "#ea580c",
  pidDark: "#c2410c",
  pidSoft: "rgba(234, 88, 12, 0.14)",
  pidReq: "rgba(234, 88, 12, 0.55)",
  grid: "#e2e8f0",
  axis: "#94a3b8",
  text: "#0f172a",
  muted: "#475569",
  limit: "#dc2626",
  limitSoft: "rgba(220, 38, 38, 0.08)",
  stableBand: "rgba(22, 163, 74, 0.14)",
  stableBorder: "#16a34a",
  cursor: "#0f172a",
};

const POLE_LENGTH_M = 1.0;

function prepareCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const width = Math.max(320, Math.round(rect.width));
  const height = Math.max(120, Math.round(rect.height));
  const dpr = Math.min(window.devicePixelRatio || 1, 2.5);
  const targetW = Math.round(width * dpr);
  const targetH = Math.round(height * dpr);
  if (canvas.width !== targetW || canvas.height !== targetH) {
    canvas.width = targetW;
    canvas.height = targetH;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width, height };
}

function drawFrozenBadge(ctx, { originX, color, label, endTime_s, placementY }) {
  ctx.save();
  const text = `${label} 已于 ${endTime_s.toFixed(6)} s 冻结`;
  ctx.font = '600 11px "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif';
  const tw = ctx.measureText(text).width;
  const padX = 6;
  const badgeW = tw + padX * 2;
  const badgeH = 19;
  const canvasW = ctx.canvas.width / (ctx.getTransform().a || 1);
  let bx = originX - badgeW / 2;
  bx = Math.max(10, Math.min(canvasW - badgeW - 10, bx));

  ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.2;
  ctx.setLineDash([3, 2]);
  ctx.beginPath();
  ctx.roundRect(bx, placementY, badgeW, badgeH, 4);
  ctx.fill();
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.fillStyle = color;
  ctx.textBaseline = "middle";
  ctx.fillText(text, bx + padX, placementY + badgeH / 2 + 0.5);
  ctx.restore();
}

function drawForceVector(ctx, { originX, originY, requested, applied, limitN, color, label, placementY }) {
  if (applied === null || applied === undefined) {
    return;
  }
  const maxArrowPx = 88;
  const scale = maxArrowPx / Math.max(limitN, 1);
  const appLen = Math.max(-maxArrowPx, Math.min(maxArrowPx, applied * scale));
  const saturated = Math.abs(requested - applied) > 1e-12;

  ctx.save();

  // Draw requested force ghost arrow if different from applied
  if (saturated && requested !== null && requested !== undefined) {
    const reqSign = Math.sign(requested) || 1;
    const rawReqLen = requested * scale;
    const clippedReqLen =
      Math.abs(rawReqLen) > maxArrowPx * 1.48 ? reqSign * maxArrowPx * 1.48 : rawReqLen;
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.42;
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(originX, originY);
    ctx.lineTo(originX + clippedReqLen, originY);
    ctx.stroke();
    ctx.setLineDash([]);

    // Small open chevron at tip of requested vector
    const tipX = originX + clippedReqLen;
    ctx.beginPath();
    ctx.moveTo(tipX - reqSign * 6, originY - 4);
    ctx.lineTo(tipX, originY);
    ctx.lineTo(tipX - reqSign * 6, originY + 4);
    ctx.stroke();
  }

  // Draw solid applied force arrow
  ctx.globalAlpha = 1;
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 3.2;

  if (Math.abs(appLen) >= 2) {
    const endX = originX + appLen;
    const dir = Math.sign(appLen);
    ctx.beginPath();
    ctx.moveTo(originX, originY);
    ctx.lineTo(endX - dir * 5, originY);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(endX, originY);
    ctx.lineTo(endX - dir * 9, originY - 4.5);
    ctx.lineTo(endX - dir * 9, originY + 4.5);
    ctx.closePath();
    ctx.fill();
  } else {
    ctx.beginPath();
    ctx.arc(originX, originY, 2.5, 0, Math.PI * 2);
    ctx.fill();
  }

  // Compact callout badge
  const text = saturated
    ? `${label} 实 ${formatSigned(applied, 2)} N（请 ${formatSigned(requested, 2)} N · 限幅）`
    : `${label} ${formatSigned(applied, 2)} N`;
  ctx.font = '600 11px "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif';
  const tw = ctx.measureText(text).width;
  const padX = 6;
  const badgeW = tw + padX * 2;
  const badgeH = 19;
  const dir = Math.sign(applied) || 1;
  let bx = originX + (dir > 0 ? 10 : -badgeW - 10);
  const canvasW = ctx.canvas.width / (ctx.getTransform().a || 1);
  bx = Math.max(10, Math.min(canvasW - badgeW - 10, bx));
  const by = placementY;

  ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
  ctx.strokeStyle = saturated ? COLORS.limit : color;
  ctx.lineWidth = saturated ? 1.4 : 1;
  ctx.beginPath();
  ctx.roundRect(bx, by, badgeW, badgeH, 4);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = saturated ? "#991b1b" : color;
  ctx.textBaseline = "middle";
  ctx.fillText(text, bx + padX, by + badgeH / 2 + 0.5);

  ctx.restore();
}

function drawCartAndPole(ctx, sample, {
  trackY,
  xToPx,
  pxPerMeter,
  color,
  darkColor,
  isOverlaySecondary,
  tag,
  limitM,
}) {
  const cartX = xToPx(sample.x);
  const cartW = Math.max(36, Math.min(54, pxPerMeter * 0.38));
  const cartH = Math.max(20, Math.min(28, pxPerMeter * 0.21));
  const wheelR = 4.5;
  const cartTop = trackY - wheelR * 2 - cartH;
  const pivotX = cartX;
  const pivotY = cartTop + cartH * 0.45;
  const polePx = POLE_LENGTH_M * pxPerMeter;
  const tipX = pivotX + polePx * Math.sin(sample.theta_rad);
  const tipY = pivotY - polePx * Math.cos(sample.theta_rad);
  const outOfBounds = Math.abs(sample.x) > limitM;

  ctx.save();

  // Subtle drop shadow for primary cart
  if (!isOverlaySecondary) {
    ctx.fillStyle = "rgba(15, 23, 42, 0.08)";
    ctx.beginPath();
    ctx.ellipse(cartX, trackY + 2, cartW * 0.52, 4, 0, 0, Math.PI * 2);
    ctx.fill();
  }

  // Cart body
  ctx.beginPath();
  ctx.roundRect(cartX - cartW / 2, cartTop, cartW, cartH, 5);
  if (isOverlaySecondary) {
    ctx.fillStyle = "rgba(234, 88, 12, 0.22)";
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.4;
    ctx.setLineDash([5, 3]);
    ctx.stroke();
    ctx.setLineDash([]);
  } else {
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = darkColor;
    ctx.lineWidth = 1.6;
    ctx.stroke();
  }

  // Wheels
  const wheelOffsets = [-cartW * 0.28, cartW * 0.28];
  for (const dx of wheelOffsets) {
    ctx.beginPath();
    ctx.arc(cartX + dx, trackY - wheelR, wheelR, 0, Math.PI * 2);
    ctx.fillStyle = isOverlaySecondary ? "rgba(234, 88, 12, 0.35)" : "#1e293b";
    ctx.fill();
    ctx.strokeStyle = isOverlaySecondary ? color : "#0f172a";
    ctx.lineWidth = 1.2;
    ctx.stroke();
  }

  // Upright 0-degree reference hairline from pivot
  ctx.save();
  ctx.strokeStyle = "rgba(148, 163, 184, 0.45)";
  ctx.lineWidth = 1;
  ctx.setLineDash([2, 3]);
  ctx.beginPath();
  ctx.moveTo(pivotX, pivotY);
  ctx.lineTo(pivotX, pivotY - polePx * 0.92);
  ctx.stroke();
  ctx.restore();

  // Pole rod (strictly 1.0 m at current pxPerMeter, angle clockwise from upright)
  ctx.lineCap = "round";
  if (isOverlaySecondary) {
    // High-contrast dashed overlay stroke so overlapping poles show clear dual-color striping
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 7.5;
    ctx.globalAlpha = 0.5;
    ctx.beginPath();
    ctx.moveTo(pivotX, pivotY);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    ctx.globalAlpha = 0.95;
    ctx.strokeStyle = color;
    ctx.lineWidth = 4.5;
    ctx.setLineDash([8, 6]);
    ctx.beginPath();
    ctx.moveTo(pivotX, pivotY);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();
    ctx.setLineDash([]);
  } else {
    ctx.strokeStyle = darkColor;
    ctx.lineWidth = 7.5;
    ctx.beginPath();
    ctx.moveTo(pivotX, pivotY);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    ctx.strokeStyle = color;
    ctx.lineWidth = 4.5;
    ctx.beginPath();
    ctx.moveTo(pivotX, pivotY);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();
  }

  // Pivot joint
  ctx.beginPath();
  ctx.arc(pivotX, pivotY, isOverlaySecondary ? 3.5 : 5.5, 0, Math.PI * 2);
  ctx.fillStyle = isOverlaySecondary ? color : "#ffffff";
  ctx.fill();
  ctx.strokeStyle = darkColor;
  ctx.lineWidth = 1.8;
  ctx.stroke();

  // Pole tip marker
  ctx.beginPath();
  ctx.arc(tipX, tipY, isOverlaySecondary ? 5.5 : 4.2, 0, Math.PI * 2);
  if (isOverlaySecondary) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.4;
    ctx.stroke();
  } else {
    ctx.fillStyle = darkColor;
    ctx.fill();
  }

  // Out-of-bounds warning halo around cart
  if (outOfBounds) {
    ctx.strokeStyle = COLORS.limit;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(cartX - cartW / 2 - 4, cartTop - 4, cartW + 8, cartH + 8, 7);
    ctx.stroke();
  }

  // Subtle label on cart when not secondary
  if (!isOverlaySecondary && tag) {
    ctx.fillStyle = "#ffffff";
    ctx.font = '700 9.5px "Segoe UI", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    const shortTag = tag.length > 7 ? tag.slice(0, 7) : tag;
    ctx.fillText(shortTag, cartX, cartTop + cartH / 2 + 0.5);
  }

  ctx.restore();

  return { cartX, cartTop, cartH, pivotX, pivotY, tipX, tipY };
}

function drawTrackLane(ctx, {
  width,
  laneTop,
  laneBottom,
  trackY,
  xToPx,
  pxPerMeter,
  limitM,
  laneLabel,
  laneColor,
  showRuler,
}) {
  const leftBoundPx = xToPx(-limitM);
  const rightBoundPx = xToPx(limitM);
  const zeroPx = xToPx(0);

  ctx.save();

  // Out-of-bounds shaded zones
  ctx.fillStyle = COLORS.limitSoft;
  ctx.fillRect(0, laneTop, Math.max(0, leftBoundPx), laneBottom - laneTop);
  ctx.fillRect(rightBoundPx, laneTop, Math.max(0, width - rightBoundPx), laneBottom - laneTop);

  // Subtle center ±0.02 m target band (widened minimally to 4px so visible as target)
  const stableHalfPx = Math.max(2, 0.02 * pxPerMeter);
  ctx.fillStyle = COLORS.stableBand;
  ctx.fillRect(zeroPx - stableHalfPx, laneTop + 16, stableHalfPx * 2, trackY - laneTop - 16);

  // Vertical reference lines (0 m and ±2.4 m)
  ctx.strokeStyle = "rgba(22, 163, 74, 0.55)";
  ctx.lineWidth = 1.2;
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.moveTo(zeroPx, laneTop + 14);
  ctx.lineTo(zeroPx, trackY + 6);
  ctx.stroke();
  ctx.setLineDash([]);

  // Boundary walls at ±2.4 m (labels placed neatly on the inner side to avoid lane badge collisions)
  for (const [bx, align, text] of [
    [leftBoundPx, "left", `-${limitM.toFixed(1)} m 越界`],
    [rightBoundPx, "right", `+${limitM.toFixed(1)} m 越界`],
  ]) {
    ctx.strokeStyle = COLORS.limit;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(bx, laneTop + 10);
    ctx.lineTo(bx, trackY + 8);
    ctx.stroke();

    // Small hazard bumper block on track
    ctx.fillStyle = COLORS.limit;
    ctx.fillRect(bx - 3, trackY - 12, 6, 12);

    ctx.fillStyle = "#b91c1c";
    ctx.font = '600 10.5px "Segoe UI", "PingFang SC", sans-serif';
    ctx.textAlign = align;
    ctx.textBaseline = "top";
    ctx.fillText(text, align === "left" ? bx + 6 : bx - 6, laneTop + 10);
  }

  // Rail line
  ctx.strokeStyle = "#475569";
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(18, trackY);
  ctx.lineTo(width - 18, trackY);
  ctx.stroke();

  // Lane badge (in stacked mode)
  if (laneLabel) {
    ctx.fillStyle = laneColor || COLORS.text;
    ctx.font = '700 12px "Segoe UI", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(laneLabel, 14, laneTop + 8);
  }

  // Metric ticks
  if (showRuler) {
    const ticks = [-2.4, -2.0, -1.5, -1.0, -0.5, 0, 0.5, 1.0, 1.5, 2.0, 2.4];
    ctx.font = '500 10.5px ui-monospace, "Cascadia Mono", Consolas, monospace';
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const m of ticks) {
      const px = xToPx(m);
      if (px < 18 || px > width - 18) continue;
      const isMajor = m === 0 || Math.abs(m) === 2.4 || Number.isInteger(m);
      ctx.strokeStyle = Math.abs(m) === 2.4 ? COLORS.limit : "#64748b";
      ctx.lineWidth = isMajor ? 1.5 : 1;
      ctx.beginPath();
      ctx.moveTo(px, trackY);
      ctx.lineTo(px, trackY + (isMajor ? 8 : 5));
      ctx.stroke();

      ctx.fillStyle = Math.abs(m) === 2.4 ? "#b91c1c" : m === 0 ? "#15803d" : "#475569";
      const label = m === 0 ? "0 m" : `${m > 0 ? "+" : ""}${m.toFixed(1)}`;
      ctx.fillText(label, px, trackY + 10);
    }
  }

  ctx.restore();
}

export function renderStageCanvas(canvas, { pair, sampleA, sampleB, viewMode, currentTime }) {
  const { ctx, width, height } = prepareCanvas(canvas);
  ctx.clearRect(0, 0, width, height);

  // Clean subtle engineering grid background
  ctx.fillStyle = "#ffffff";
  ctx.fillRect(0, 0, width, height);

  if (!pair) {
    ctx.fillStyle = COLORS.muted;
    ctx.font = '500 14px "Segoe UI", "PingFang SC", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("请选择或加载 episodes.jsonl 文件以开始回放", width / 2, height / 2);
    return;
  }

  const labelA = (pair.controllerAId || "方法 A").toUpperCase();
  const labelB = (pair.controllerBId || "方法 B").toUpperCase();

  const limitM = pair.trackLimit_m;
  let maxTipReachM = pair.maxAbsX;
  for (const ep of [pair.epA, pair.epB]) {
    if (!ep) continue;
    for (const f of ep.frames) {
      const tipReach = Math.abs(f.x + POLE_LENGTH_M * Math.sin(f.theta_rad));
      if (tipReach > maxTipReachM) maxTipReachM = tipReach;
    }
  }
  const maxReachM = Math.max(limitM + 0.95, maxTipReachM + 0.35);
  const padX = 28;
  const usableW = Math.max(200, width - padX * 2);
  const horizScale = usableW / (maxReachM * 2);

  const isStacked = viewMode === "stacked";
  const topHeaderH = 30;
  const bottomRulerH = 28;
  const laneAreaH = height - topHeaderH - bottomRulerH;
  const maxPoleRoom = isStacked ? laneAreaH * 0.5 - 48 : laneAreaH - 62;
  const vertScale = Math.max(50, maxPoleRoom / (POLE_LENGTH_M * 1.12));
  const pxPerMeter = Math.min(horizScale, vertScale);

  const centerX = width / 2;
  const xToPx = (m) => centerX + m * pxPerMeter;

  // Faint background vertical grid every 0.5 m
  ctx.save();
  ctx.strokeStyle = "#f1f5f9";
  ctx.lineWidth = 1;
  for (let m = -Math.ceil(maxReachM * 2) / 2; m <= Math.ceil(maxReachM * 2) / 2; m += 0.5) {
    const px = xToPx(m);
    if (px < 12 || px > width - 12) continue;
    ctx.beginPath();
    ctx.moveTo(px, topHeaderH);
    ctx.lineTo(px, height - bottomRulerH);
    ctx.stroke();
  }
  ctx.restore();

  // Top coordinate legend bar
  ctx.save();
  ctx.fillStyle = "#f8fafc";
  ctx.fillRect(0, 0, width, topHeaderH);
  ctx.strokeStyle = COLORS.grid;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, topHeaderH);
  ctx.lineTo(width, topHeaderH);
  ctx.stroke();

  ctx.font = '600 11.5px "Segoe UI", "PingFang SC", sans-serif';
  ctx.textBaseline = "middle";
  ctx.fillStyle = COLORS.muted;
  ctx.textAlign = "left";
  ctx.fillText(
    `共用比例尺：1 m = ${pxPerMeter.toFixed(1)} px · 杆长 1.0 m · 向右为正 (x+, θ+ 右倾, F+ 向右)`,
    12,
    topHeaderH / 2,
  );

  // Live overlap / delta indicator on right of top bar (strictly within shared observed window)
  const overlapEnd = pair.diagnostics?.overlapEnd_s ?? pair.duration_s;
  const beyondOverlap =
    Boolean(pair.diagnostics?.unequalDuration) && currentTime > overlapEnd + 1e-9;
  const frozenPastEndA = Boolean(pair.epA) && currentTime > pair.epA.endTime_s + 1e-9;
  const frozenPastEndB = Boolean(pair.epB) && currentTime > pair.epB.endTime_s + 1e-9;

  if (sampleA && sampleB) {
    let statusText;
    let statusColor;
    if (beyondOverlap) {
      const endedLabel = frozenPastEndA ? labelA : labelB;
      statusText = `超出共同观测时段 · ${endedLabel} 已于 ${overlapEnd.toFixed(6)} s 冻结`;
      statusColor = "#92400e";
    } else {
      const dx = Math.abs(sampleB.x - sampleA.x);
      const dTheta = Math.abs(sampleB.theta_deg - sampleA.theta_deg);
      const identicalNow = dx < 1e-9 && dTheta < 1e-7;
      statusText = identicalNow
        ? `姿态重合 · Δx = 0.00000 m · Δθ = 0.0000°`
        : `同刻差值 · |Δx| = ${dx.toFixed(5)} m · |Δθ| = ${dTheta.toFixed(3)}°`;
      statusColor = identicalNow ? "#0f766e" : COLORS.text;
    }
    ctx.textAlign = "right";
    ctx.fillStyle = statusColor;
    ctx.font = '600 11.5px ui-monospace, "Cascadia Mono", Consolas, sans-serif';
    ctx.fillText(statusText, width - 12, topHeaderH / 2);
  }
  ctx.restore();

  const limitN = Math.max(Math.abs(pair.actionLimits[0]), Math.abs(pair.actionLimits[1]), 10);

  if (!isStacked) {
    const laneTop = topHeaderH;
    const laneBottom = height - bottomRulerH;
    const trackY = laneBottom - 34;

    drawTrackLane(ctx, {
      width,
      laneTop,
      laneBottom,
      trackY,
      xToPx,
      pxPerMeter,
      limitM,
      laneLabel: null,
      laneColor: null,
      showRuler: true,
    });

    if (sampleA) {
      const geom = drawCartAndPole(ctx, sampleA, {
        trackY,
        xToPx,
        pxPerMeter,
        color: COLORS.lqr,
        darkColor: COLORS.lqrDark,
        isOverlaySecondary: false,
        tag: labelA,
        limitM,
      });
      if (frozenPastEndA) {
        drawFrozenBadge(ctx, {
          originX: geom.cartX,
          color: COLORS.lqrDark,
          label: labelA,
          endTime_s: pair.epA.endTime_s,
          placementY: laneTop + 30,
        });
      } else {
        drawForceVector(ctx, {
          originX: geom.cartX,
          originY: geom.cartTop + geom.cartH * 0.35,
          requested: sampleA.requested_action,
          applied: sampleA.applied_action,
          limitN,
          color: COLORS.lqr,
          label: labelA,
          placementY: laneTop + 30,
        });
      }
    }

    if (sampleB) {
      const geom = drawCartAndPole(ctx, sampleB, {
        trackY,
        xToPx,
        pxPerMeter,
        color: COLORS.pid,
        darkColor: COLORS.pidDark,
        isOverlaySecondary: Boolean(sampleA),
        tag: labelB,
        limitM,
      });
      if (frozenPastEndB) {
        drawFrozenBadge(ctx, {
          originX: geom.cartX,
          color: COLORS.pidDark,
          label: labelB,
          endTime_s: pair.epB.endTime_s,
          placementY: laneTop + 53,
        });
      } else {
        drawForceVector(ctx, {
          originX: geom.cartX,
          originY: geom.cartTop + geom.cartH * 0.72,
          requested: sampleB.requested_action,
          applied: sampleB.applied_action,
          limitN,
          color: COLORS.pid,
          label: labelB,
          placementY: laneTop + 53,
        });
      }
    }
  } else {
    const midY = topHeaderH + laneAreaH / 2;

    ctx.save();
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(0, midY);
    ctx.lineTo(width, midY);
    ctx.stroke();
    ctx.restore();

    const laneAY = midY - 22;
    drawTrackLane(ctx, {
      width,
      laneTop: topHeaderH,
      laneBottom: midY,
      trackY: laneAY,
      xToPx,
      pxPerMeter,
      limitM,
      laneLabel: `${labelA} 轨道`,
      laneColor: COLORS.lqrDark,
      showRuler: false,
    });
    if (sampleA) {
      const geom = drawCartAndPole(ctx, sampleA, {
        trackY: laneAY,
        xToPx,
        pxPerMeter,
        color: COLORS.lqr,
        darkColor: COLORS.lqrDark,
        isOverlaySecondary: false,
        tag: labelA,
        limitM,
      });
      if (frozenPastEndA) {
        drawFrozenBadge(ctx, {
          originX: geom.cartX,
          color: COLORS.lqrDark,
          label: labelA,
          endTime_s: pair.epA.endTime_s,
          placementY: topHeaderH + 28,
        });
      } else {
        drawForceVector(ctx, {
          originX: geom.cartX,
          originY: geom.cartTop + geom.cartH / 2,
          requested: sampleA.requested_action,
          applied: sampleA.applied_action,
          limitN,
          color: COLORS.lqr,
          label: labelA,
          placementY: topHeaderH + 28,
        });
      }
    }

    const laneBY = height - bottomRulerH - 22;
    drawTrackLane(ctx, {
      width,
      laneTop: midY,
      laneBottom: height - bottomRulerH,
      trackY: laneBY,
      xToPx,
      pxPerMeter,
      limitM,
      laneLabel: `${labelB} 轨道`,
      laneColor: COLORS.pidDark,
      showRuler: true,
    });
    if (sampleB) {
      const geom = drawCartAndPole(ctx, sampleB, {
        trackY: laneBY,
        xToPx,
        pxPerMeter,
        color: COLORS.pid,
        darkColor: COLORS.pidDark,
        isOverlaySecondary: false,
        tag: labelB,
        limitM,
      });
      if (frozenPastEndB) {
        drawFrozenBadge(ctx, {
          originX: geom.cartX,
          color: COLORS.pidDark,
          label: labelB,
          endTime_s: pair.epB.endTime_s,
          placementY: midY + 28,
        });
      } else {
        drawForceVector(ctx, {
          originX: geom.cartX,
          originY: geom.cartTop + geom.cartH / 2,
          requested: sampleB.requested_action,
          applied: sampleB.applied_action,
          limitN,
          color: COLORS.pid,
          label: labelB,
          placementY: midY + 28,
        });
      }
    }
  }

  // Active external disturbance pulse badge (if present at currentTime)
  const activeDist =
    (sampleA && sampleA.disturbance_n) || (sampleB && sampleB.disturbance_n) || 0;
  ctx.save();
  ctx.fillStyle = "rgba(15, 23, 42, 0.55)";
  ctx.font = '600 11px ui-monospace, "Cascadia Mono", Consolas, monospace';
  ctx.textAlign = "left";
  ctx.textBaseline = "bottom";
  const footerText = activeDist
    ? `t = ${currentTime.toFixed(6)} s · 外力脉冲 ${formatSigned(activeDist, 2)} N`
    : `t = ${currentTime.toFixed(6)} s`;
  ctx.fillText(footerText, 12, height - 6);
  ctx.restore();
}

function niceBounds(minVal, maxVal, padRatio = 0.12, minSpan = 0.2) {
  let lo = minVal;
  let hi = maxVal;
  if (hi - lo < minSpan) {
    const mid = (hi + lo) / 2;
    lo = mid - minSpan / 2;
    hi = mid + minSpan / 2;
  }
  const pad = (hi - lo) * padRatio;
  return [lo - pad, hi + pad];
}

function renderTimeSeriesBase(canvas, {
  duration,
  currentTime,
  yMin,
  yMax,
  unit,
  referenceLines = [],
  shadedBand = null,
  drawData,
}) {
  const { ctx, width, height } = prepareCanvas(canvas);
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = "#ffffff";
  ctx.fillRect(0, 0, width, height);

  const margin = { top: 14, right: 16, bottom: 26, left: 54 };
  const plotW = Math.max(80, width - margin.left - margin.right);
  const plotH = Math.max(50, height - margin.top - margin.bottom);
  const safeDuration = Math.max(duration, 1e-6);

  const tToX = (t) => margin.left + (Math.max(0, Math.min(safeDuration, t)) / safeDuration) * plotW;
  const vToY = (v) => margin.top + (1 - (v - yMin) / Math.max(yMax - yMin, 1e-9)) * plotH;

  // Store plot bounds on canvas for interactive click/drag scrubbing
  canvas.__plotGeom = { left: margin.left, width: plotW, duration: safeDuration };

  // Optional shaded operating band (e.g. ±10 N actuator limits)
  if (shadedBand) {
    const yTop = vToY(Math.min(yMax, shadedBand.max));
    const yBot = vToY(Math.max(yMin, shadedBand.min));
    ctx.fillStyle = shadedBand.color;
    ctx.fillRect(margin.left, yTop, plotW, Math.max(0, yBot - yTop));
  }

  // Horizontal grid lines & Y ticks
  const yTicks = 4;
  ctx.save();
  ctx.font = '500 10.5px ui-monospace, "Cascadia Mono", Consolas, monospace';
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  for (let i = 0; i <= yTicks; i += 1) {
    const frac = i / yTicks;
    const val = yMax - frac * (yMax - yMin);
    const py = margin.top + frac * plotH;
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(margin.left, py);
    ctx.lineTo(margin.left + plotW, py);
    ctx.stroke();

    ctx.fillStyle = COLORS.muted;
    const digits = Math.abs(yMax - yMin) >= 20 ? 0 : Math.abs(yMax - yMin) >= 2 ? 1 : 2;
    ctx.fillText(val.toFixed(digits), margin.left - 7, py);
  }

  // Vertical X grid lines & ticks
  const xTicks = 5;
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (let i = 0; i <= xTicks; i += 1) {
    const t = (i / xTicks) * safeDuration;
    const px = tToX(t);
    ctx.strokeStyle = "#f1f5f9";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(px, margin.top);
    ctx.lineTo(px, margin.top + plotH);
    ctx.stroke();

    ctx.fillStyle = COLORS.muted;
    const digits = safeDuration < 1.5 ? 2 : 1;
    ctx.fillText(`${t.toFixed(digits)}s`, px, margin.top + plotH + 6);
  }

  // Reference lines (0, ±2.4 m, ±10 N, etc.)
  for (const ref of referenceLines) {
    if (ref.value < yMin || ref.value > yMax) continue;
    const py = vToY(ref.value);
    ctx.strokeStyle = ref.color;
    ctx.lineWidth = ref.width || 1.1;
    ctx.setLineDash(ref.dash || [4, 4]);
    ctx.beginPath();
    ctx.moveTo(margin.left, py);
    ctx.lineTo(margin.left + plotW, py);
    ctx.stroke();
    ctx.setLineDash([]);

    if (ref.label) {
      ctx.fillStyle = ref.color;
      ctx.font = '600 10px "Segoe UI", sans-serif';
      ctx.textAlign = "right";
      if (ref.labelBelow) {
        ctx.textBaseline = "top";
        ctx.fillText(ref.label, margin.left + plotW - 4, py + 2);
      } else {
        ctx.textBaseline = "bottom";
        ctx.fillText(ref.label, margin.left + plotW - 4, py - 2);
      }
    }
  }

  // Clip plot region and draw series
  ctx.save();
  ctx.beginPath();
  ctx.rect(margin.left, margin.top, plotW, plotH);
  ctx.clip();
  drawData(ctx, { tToX, vToY });
  ctx.restore();

  // Plot frame border
  ctx.strokeStyle = "#cbd5e1";
  ctx.lineWidth = 1;
  ctx.strokeRect(margin.left, margin.top, plotW, plotH);

  // Unit tag
  ctx.fillStyle = COLORS.muted;
  ctx.font = '600 10px "Segoe UI", sans-serif';
  ctx.textAlign = "left";
  ctx.textBaseline = "top";
  ctx.fillText(unit, 6, 3);

  // Synchronized time cursor
  const cursorX = tToX(currentTime);
  ctx.strokeStyle = COLORS.cursor;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cursorX, margin.top);
  ctx.lineTo(cursorX, margin.top + plotH);
  ctx.stroke();

  // Cursor cap triangle
  ctx.fillStyle = COLORS.cursor;
  ctx.beginPath();
  ctx.moveTo(cursorX, margin.top);
  ctx.lineTo(cursorX - 4.5, margin.top - 6);
  ctx.lineTo(cursorX + 4.5, margin.top - 6);
  ctx.closePath();
  ctx.fill();

  ctx.restore();
}

function drawLineSeries(ctx, frames, getValue, { tToX, vToY, color, width = 2, dash = [] }) {
  if (!frames || frames.length === 0) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  for (let i = 0; i < frames.length; i += 1) {
    const px = tToX(frames[i].time_s);
    const py = vToY(getValue(frames[i]));
    if (i === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  }
  ctx.stroke();
  ctx.restore();
}

function drawStepSeries(ctx, frames, getValue, { tToX, vToY, color, width = 2, dash = [] }) {
  // Control interval i (frames[i], i >= 1) holds constant force over [intervalStart_s, time_s]
  if (!frames || frames.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  let started = false;
  for (let i = 1; i < frames.length; i += 1) {
    const f = frames[i];
    const val = getValue(f);
    if (val === null || val === undefined) continue;
    const x0 = tToX(f.intervalStart_s);
    const x1 = tToX(f.time_s);
    const py = vToY(val);
    if (!started) {
      ctx.moveTo(x0, py);
      started = true;
    } else {
      ctx.lineTo(x0, py);
    }
    ctx.lineTo(x1, py);
  }
  ctx.stroke();
  ctx.restore();
}

function drawSampleDot(ctx, sample, value, { tToX, vToY, color }) {
  if (!sample || value === null || value === undefined) return;
  const px = tToX(sample.time_s);
  const py = vToY(value);
  ctx.save();
  ctx.fillStyle = color;
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.arc(px, py, 4, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

export function renderCharts({ positionCanvas, angleCanvas, forceCanvas }, {
  pair,
  sampleA,
  sampleB,
  currentTime,
  showRequestedForce,
}) {
  if (!pair) return;

  const drawPulseWindows = (ctx, { tToX }) => {
    if (pair.disturbanceWindows && pair.disturbanceWindows.length > 0) {
      ctx.save();
      ctx.fillStyle = "rgba(100, 116, 139, 0.16)";
      for (const win of pair.disturbanceWindows) {
        const x0 = tToX(win.start_s);
        const x1 = tToX(win.end_s);
        ctx.fillRect(x0, 0, Math.max(2, x1 - x0), ctx.canvas.height);
      }
      ctx.restore();
    }
    if (pair.diagnostics?.unequalDuration) {
      const xEnd = tToX(pair.diagnostics.overlapEnd_s);
      ctx.save();
      ctx.strokeStyle = "#b45309";
      ctx.lineWidth = 1.1;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(xEnd, 0);
      ctx.lineTo(xEnd, ctx.canvas.height);
      ctx.stroke();
      ctx.restore();
    }
  };

  // 1. Position x(t) chart
  const xs = [];
  if (pair.epA) xs.push(pair.epA.bounds.minX, pair.epA.bounds.maxX);
  if (pair.epB) xs.push(pair.epB.bounds.minX, pair.epB.bounds.maxX);
  const rawMinX = Math.min(0, ...xs);
  const rawMaxX = Math.max(0, ...xs);
  const boundMinX = rawMinX < -1.4 ? Math.min(rawMinX, -pair.trackLimit_m) : rawMinX;
  const boundMaxX = rawMaxX > 1.4 ? Math.max(rawMaxX, pair.trackLimit_m) : rawMaxX;
  const [xMin, xMax] = niceBounds(boundMinX, boundMaxX, 0.14, 0.25);

  renderTimeSeriesBase(positionCanvas, {
    duration: pair.duration_s,
    currentTime,
    yMin: xMin,
    yMax: xMax,
    unit: "m",
    referenceLines: [
      { value: 0, color: "#94a3b8", dash: [3, 3] },
      { value: pair.trackLimit_m, color: COLORS.limit, dash: [5, 4], label: "+2.4 m" },
      { value: -pair.trackLimit_m, color: COLORS.limit, dash: [5, 4], label: "-2.4 m" },
    ],
    drawData: (ctx, helpers) => {
      drawPulseWindows(ctx, helpers);
      if (pair.epA) {
        drawLineSeries(ctx, pair.epA.frames, (f) => f.x, {
          ...helpers,
          color: COLORS.lqr,
          width: 2.3,
        });
      }
      if (pair.epB) {
        drawLineSeries(ctx, pair.epB.frames, (f) => f.x, {
          ...helpers,
          color: COLORS.pid,
          width: 2.2,
          dash: pair.diagnostics.allPosesIdentical ? [6, 4] : [],
        });
      }
      drawSampleDot(ctx, sampleA, sampleA?.x, { ...helpers, color: COLORS.lqr });
      drawSampleDot(ctx, sampleB, sampleB?.x, { ...helpers, color: COLORS.pid });
    },
  });

  // 2. Angle theta(t) chart (in degrees)
  const [thMin, thMax] = niceBounds(pair.thetaRangeDeg[0], pair.thetaRangeDeg[1], 0.14, 4);
  renderTimeSeriesBase(angleCanvas, {
    duration: pair.duration_s,
    currentTime,
    yMin: thMin,
    yMax: thMax,
    unit: "deg",
    referenceLines: [
      { value: 0, color: "#94a3b8", dash: [3, 3], label: "0°" },
      { value: 90, color: COLORS.limit, dash: [5, 4], label: "+90°" },
      { value: -90, color: COLORS.limit, dash: [5, 4], label: "-90°" },
    ],
    drawData: (ctx, helpers) => {
      drawPulseWindows(ctx, helpers);
      if (pair.epA) {
        drawLineSeries(ctx, pair.epA.frames, (f) => f.theta_deg, {
          ...helpers,
          color: COLORS.lqr,
          width: 2.3,
        });
      }
      if (pair.epB) {
        drawLineSeries(ctx, pair.epB.frames, (f) => f.theta_deg, {
          ...helpers,
          color: COLORS.pid,
          width: 2.2,
          dash: pair.diagnostics.allPosesIdentical ? [6, 4] : [],
        });
      }
      drawSampleDot(ctx, sampleA, sampleA?.theta_deg, { ...helpers, color: COLORS.lqr });
      drawSampleDot(ctx, sampleB, sampleB?.theta_deg, { ...helpers, color: COLORS.pid });
    },
  });

  // 3. Control force u(t) step chart (applied solid, requested dashed)
  const [limLow, limHigh] = pair.actionLimits;
  let fLo = limLow;
  let fHi = limHigh;
  if (showRequestedForce) {
    fLo = Math.min(fLo, pair.forceRangeN[0]);
    fHi = Math.max(fHi, pair.forceRangeN[1]);
  }
  const [uMin, uMax] = niceBounds(fLo, fHi, 0.12, 4);

  renderTimeSeriesBase(forceCanvas, {
    duration: pair.duration_s,
    currentTime,
    yMin: uMin,
    yMax: uMax,
    unit: "N",
    shadedBand: { min: limLow, max: limHigh, color: "rgba(15, 118, 110, 0.06)" },
    referenceLines: [
      { value: 0, color: "#94a3b8", dash: [3, 3] },
      { value: limHigh, color: COLORS.limit, dash: [5, 3], label: `+${limHigh} N 限幅` },
      {
        value: limLow,
        color: COLORS.limit,
        dash: [5, 3],
        label: `${limLow} N 限幅`,
        labelBelow: true,
      },
    ],
    drawData: (ctx, helpers) => {
      drawPulseWindows(ctx, helpers);
      if (showRequestedForce) {
        if (pair.epA) {
          drawStepSeries(ctx, pair.epA.frames, (f) => f.requested_action, {
            ...helpers,
            color: COLORS.lqrReq,
            width: 1.6,
            dash: [4, 3],
          });
        }
        if (pair.epB) {
          drawStepSeries(ctx, pair.epB.frames, (f) => f.requested_action, {
            ...helpers,
            color: COLORS.pidReq,
            width: 1.6,
            dash: [2, 3],
          });
        }
      }
      if (pair.epA) {
        drawStepSeries(ctx, pair.epA.frames, (f) => f.applied_action, {
          ...helpers,
          color: COLORS.lqr,
          width: 2.5,
        });
      }
      if (pair.epB) {
        drawStepSeries(ctx, pair.epB.frames, (f) => f.applied_action, {
          ...helpers,
          color: COLORS.pid,
          width: 2.3,
          dash: pair.diagnostics.allAppliedIdentical ? [6, 4] : [],
        });
      }
      drawSampleDot(ctx, sampleA, sampleA?.applied_action, { ...helpers, color: COLORS.lqr });
      drawSampleDot(ctx, sampleB, sampleB?.applied_action, { ...helpers, color: COLORS.pid });
    },
  });
}
