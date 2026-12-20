// ==================== 2D Top-Down Radar Pad & Z-Height Rail ====================
const plan2DCanvas = document.getElementById('plan2DCanvas');
const plan2DCtx = plan2DCanvas.getContext('2d');
const zRailCanvas = document.getElementById('zRailCanvas');
const zRailCtx = zRailCanvas.getContext('2d');

function getPlan2DXform(W, H) {
  const s = Math.min((W - 14) / 530, (H - 14) / 430);
  const ox = W * 0.5, oy = H * 0.74;
  return {
    s, ox, oy,
    toPx: (wx, wy) => [ox - wy * s, oy - wx * s],
    toWorld: (px, py) => ({ x: (oy - py) / s, y: (ox - px) / s }),
  };
}

function clampPlan2DXY(wx, wy, curZ) {
  let x = Math.max(-260, Math.min(285, wx));
  let y = Math.max(-260, Math.min(260, wy));
  const r = Math.hypot(x, y);
  if (r > 282) {
    x *= 282 / r;
    y *= 282 / r;
  } else if (curZ < 75 && r < 92) {
    if (r < 1e-3) { x = 92; y = 0; }
    else { x *= 92 / r; y *= 92 / r; }
  }
  return [x, y];
}

function sendPlan2DXY(wx, wy) {
  const curZ = (latestState && latestState.cart_target) ? Number(latestState.cart_target[2]) : 120;
  const [cx, cy] = clampPlan2DXY(wx, wy, curZ);
  plan2DDragCmdXY = [cx, cy];
  wsSend({ type: 'drag_target', x: cx, y: cy, z: curZ, speed: 1050 });
}

function quickSetZ(targetZ) {
  const ct = (latestState && latestState.cart_target) || (latestState && latestState.fk && latestState.fk.tip_xyz) || [172, 0, 120];
  const physOn = latestState && latestState.physics && latestState.physics.enabled;
  const zCmd = (targetZ === 0 && physOn && (!latestState || latestState.tool === 'gripper')) ? -1.5 : Number(targetZ);
  wsSend({ type: 'drag_target', x: Number(ct[0]), y: Number(ct[1]), z: zCmd, speed: 850 });
}

function drawPlan2DPad() {
  const rect = plan2DCanvas.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;
  const dpr = window.devicePixelRatio || 1;
  const pw = Math.round(rect.width * dpr), ph = Math.round(rect.height * dpr);
  if (plan2DCanvas.width !== pw || plan2DCanvas.height !== ph) {
    plan2DCanvas.width = pw; plan2DCanvas.height = ph;
  }
  const W = rect.width, H = rect.height;
  const ctx = plan2DCtx;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#f7f8fa';
  ctx.fillRect(0, 0, W, H);

  const xf = getPlan2DXform(W, H);
  const toPx = xf.toPx;

  // Desk outline & 50mm workspace grid
  const [dx0, dy0] = toPx(360, 320);
  const [dx1, dy1] = toPx(-320, -320);
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(dx0, dy0, dx1 - dx0, dy1 - dy0);
  ctx.strokeStyle = '#d1d5db';
  ctx.lineWidth = 1;
  ctx.strokeRect(dx0, dy0, dx1 - dx0, dy1 - dy0);

  ctx.strokeStyle = '#eceff3';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let gx = -100; gx <= 300; gx += 50) {
    const [a0, b0] = toPx(gx, -265), [a1, b1] = toPx(gx, 265);
    ctx.moveTo(a0, b0); ctx.lineTo(a1, b1);
  }
  for (let gy = -250; gy <= 250; gy += 50) {
    const [a0, b0] = toPx(-110, gy), [a1, b1] = toPx(320, gy);
    ctx.moveTo(a0, b0); ctx.lineTo(a1, b1);
  }
  ctx.stroke();

  // Origin datum axes
  ctx.strokeStyle = '#d6dbe3';
  ctx.beginPath();
  let [ox0, oy0] = toPx(-110, 0), [ox1, oy1] = toPx(310, 0);
  ctx.moveTo(ox0, oy0); ctx.lineTo(ox1, oy1);
  [ox0, oy0] = toPx(0, -260); [ox1, oy1] = toPx(0, 260);
  ctx.moveTo(ox0, oy0); ctx.lineTo(ox1, oy1);
  ctx.stroke();

  // Writing paper
  const [p0x, p0y] = toPx(215, 88), [p1x, p1y] = toPx(125, -88);
  ctx.fillStyle = '#fcfcfd';
  ctx.fillRect(p0x, p0y, p1x - p0x, p1y - p0y);
  ctx.strokeStyle = '#cbd5e1';
  ctx.lineWidth = 1;
  ctx.strokeRect(p0x, p0y, p1x - p0x, p1y - p0y);

  // Outer reach boundary (R = 282mm)
  const [bx, by] = toPx(0, 0);
  ctx.save();
  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = '#9ca3af';
  ctx.lineWidth = 1.1;
  ctx.beginPath();
  ctx.arc(bx, by, 282 * xf.s, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();

  // Drop zone target
  const phys = latestState && latestState.physics;
  if (phys && phys.enabled && phys.drop_zone) {
    const dz = phys.drop_zone;
    const [dzx, dzy] = toPx(dz.x, dz.y);
    ctx.save();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = '#e84c1e';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.arc(dzx, dzy, dz.radius * xf.s, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  }

  // Robot pedestal base
  ctx.fillStyle = '#e2e5ea';
  ctx.beginPath();
  ctx.arc(bx, by, 76 * xf.s, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#64748b';
  ctx.lineWidth = 1.2;
  ctx.stroke();
  ctx.fillStyle = '#475569';
  ctx.font = '600 9px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(tr('mapBase'), bx, by);

  // Physics rigid-body blocks
  if (phys && phys.enabled && phys.blocks) {
    for (const b of phys.blocks) {
      const [cx, cy] = toPx(b.pos[0], b.pos[1]);
      const q = b.quat || [1, 0, 0, 0];
      const yaw = Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
      const sw = Math.max(8, (b.size_mm ? b.size_mm[1] : 22) * xf.s);
      const sh = Math.max(8, (b.size_mm ? b.size_mm[0] : 22) * xf.s);
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(-yaw);
      ctx.fillStyle = b.color || '#c89763';
      ctx.fillRect(-sw * 0.5, -sh * 0.5, sw, sh);
      const isHi = b.grasped || plan2DHoverBlock === b.id;
      ctx.strokeStyle = isHi ? '#e84c1e' : '#27272a';
      ctx.lineWidth = isHi ? 1.8 : 1.0;
      ctx.strokeRect(-sw * 0.5, -sh * 0.5, sw, sh);
      ctx.restore();
    }
  }

  // Arm top-down skeleton projection
  const fk = latestState && latestState.fk;
  if (fk && fk.joints_xyz) {
    const j = fk.joints_xyz;
    const pts = [j.base, j.j3, j.j5, j.tip].map(p => toPx(p[0], p[1]));
    ctx.strokeStyle = 'rgba(24, 24, 27, 0.36)';
    ctx.lineWidth = 3.2;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
    ctx.stroke();
    ctx.fillStyle = '#3f3f46';
    for (let idx = 1; idx < pts.length - 1; idx++) {
      ctx.beginPath();
      ctx.arc(pts[idx][0], pts[idx][1], 2.5, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // Active desk contact ripple
  const dc = phys && phys.desk_contact;
  if (dc && dc.active && dc.pos) {
    const [rx, ry] = toPx(dc.pos[0], dc.pos[1]);
    const pulse = 8 + 7 * Math.sin(performance.now() * 0.012);
    ctx.strokeStyle = 'rgba(232, 76, 30, 0.85)';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(rx, ry, pulse, 0, Math.PI * 2);
    ctx.stroke();
  }

  // Current tip & drag target
  const tip = (fk && fk.tip_xyz) || latestTipWorld;
  const [tx, ty] = toPx(tip[0], tip[1]);
  if (plan2DDragCmdXY) {
    const [cx, cy] = toPx(plan2DDragCmdXY[0], plan2DDragCmdXY[1]);
    ctx.save();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = 'rgba(232, 76, 30, 0.6)';
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.moveTo(tx, ty); ctx.lineTo(cx, cy);
    ctx.stroke();
    ctx.restore();
    ctx.strokeStyle = '#e84c1e';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(cx, cy, 4.5, 0, Math.PI * 2);
    ctx.stroke();
  }

  ctx.fillStyle = '#e84c1e';
  ctx.beginPath();
  ctx.arc(tx, ty, 5.2, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.6;
  ctx.stroke();

  // Compass edge labels
  ctx.fillStyle = '#6b7280';
  ctx.font = '600 9.5px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  ctx.fillText(tr('mapFwd'), W * 0.5, 4);
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillText(tr('mapLeft'), 5, H * 0.5);
  ctx.textAlign = 'right';
  ctx.fillText(tr('mapRight'), W - 5, H * 0.5);
}

function drawZRail() {
  const rect = zRailCanvas.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;
  const dpr = window.devicePixelRatio || 1;
  const pw = Math.round(rect.width * dpr), ph = Math.round(rect.height * dpr);
  if (zRailCanvas.width !== pw || zRailCanvas.height !== ph) {
    zRailCanvas.width = pw; zRailCanvas.height = ph;
  }
  const W = rect.width, H = rect.height;
  const ctx = zRailCtx;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#f7f8fa';
  ctx.fillRect(0, 0, W, H);

  const Z_MAX = 320, Z_MIN = -18;
  const padY = 12, spanH = H - padY * 2;
  const zToY = z => padY + ((Z_MAX - Math.max(Z_MIN, Math.min(Z_MAX, z))) / (Z_MAX - Z_MIN)) * spanH;
  const yDesk = zToY(0);

  const phys = latestState && latestState.physics;
  const dc = phys && phys.desk_contact;
  const pressing = Boolean(dc && dc.active);

  // Desk press zone below Z=0
  ctx.fillStyle = pressing ? 'rgba(220, 38, 38, 0.24)' : 'rgba(232, 76, 30, 0.11)';
  ctx.fillRect(0, yDesk, W, H - yDesk);

  // Reference height ticks
  ctx.font = '500 9px "SF Mono", Menlo, monospace';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  for (const zTick of [300, 200, 100, 50, 14]) {
    const yy = zToY(zTick);
    ctx.strokeStyle = '#e5e7eb';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(4, yy); ctx.lineTo(W - 4, yy);
    ctx.stroke();
    ctx.fillStyle = '#9ca3af';
    ctx.fillText(String(zTick), 5, yy);
  }

  // Height bar from Z=0 to actual tip Z
  const tipZ = (latestState && latestState.fk && latestState.fk.tip_xyz) ? Number(latestState.fk.tip_xyz[2]) : 126.7;
  const yTip = zToY(tipZ);
  const barX = W * 0.56, barW = 14;
  ctx.fillStyle = '#e5e7eb';
  ctx.fillRect(barX, padY, barW, yDesk - padY);
  ctx.fillStyle = pressing ? '#e84c1e' : '#3b82f6';
  const topY = Math.min(yTip, yDesk), botY = Math.max(yTip, yDesk);
  ctx.fillRect(barX, topY, barW, Math.max(2, botY - topY));

  // Bold solid desk boundary line at Z=0
  ctx.strokeStyle = pressing ? '#dc2626' : '#18181b';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(3, yDesk); ctx.lineTo(W - 3, yDesk);
  ctx.stroke();
  ctx.fillStyle = pressing ? '#dc2626' : '#52525b';
  ctx.font = '700 8.5px system-ui, sans-serif';
  ctx.textAlign = 'left';
  ctx.fillText(tr('railDesk'), 3, Math.min(H - 7, yDesk + 9));

  // Downward target ghost marker when pushing into desk
  if (zRailDragging && zRailTargetZ !== null && zRailTargetZ < 0) {
    const yCmd = zToY(zRailTargetZ);
    ctx.strokeStyle = '#dc2626';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(barX - 4, yCmd); ctx.lineTo(barX + barW + 4, yCmd);
    ctx.stroke();
  }

  // Draggable current-Z handle pill
  const hy = Math.max(11, Math.min(H - 11, yTip));
  ctx.fillStyle = pressing ? '#dc2626' : '#18181b';
  ctx.beginPath();
  ctx.roundRect(W - 30, hy - 8, 27, 16, 4);
  ctx.fill();
  ctx.fillStyle = '#ffffff';
  ctx.font = '700 9.5px "SF Mono", Menlo, monospace';
  ctx.textAlign = 'center';
  ctx.fillText(Math.round(tipZ), W - 16.5, hy + 0.5);
}

plan2DCanvas.addEventListener('pointerdown', e => {
  e.preventDefault();
  plan2DCanvas.setPointerCapture(e.pointerId);
  plan2DDragging = true;
  const r = plan2DCanvas.getBoundingClientRect();
  const xf = getPlan2DXform(r.width, r.height);
  const w = xf.toWorld(e.clientX - r.left, e.clientY - r.top);
  sendPlan2DXY(w.x, w.y);
});
plan2DCanvas.addEventListener('pointermove', e => {
  const r = plan2DCanvas.getBoundingClientRect();
  const px = e.clientX - r.left, py = e.clientY - r.top;
  const xf = getPlan2DXform(r.width, r.height);
  const blocks = (latestState && latestState.physics && latestState.physics.blocks) || [];
  let hov = null;
  for (const b of blocks) {
    const [bx, by] = xf.toPx(b.pos[0], b.pos[1]);
    if (Math.hypot(px - bx, py - by) <= 13) { hov = b.id; break; }
  }
  plan2DHoverBlock = hov;
  plan2DCanvas.style.cursor = hov ? 'pointer' : 'crosshair';
  if (!plan2DDragging) return;
  const now = performance.now();
  if (now - lastPlan2DSend < 33) return;
  lastPlan2DSend = now;
  const w = xf.toWorld(px, py);
  sendPlan2DXY(w.x, w.y);
});
const endPlan2DDrag = () => { plan2DDragging = false; plan2DDragCmdXY = null; };
plan2DCanvas.addEventListener('pointerup', endPlan2DDrag);
plan2DCanvas.addEventListener('pointercancel', endPlan2DDrag);
plan2DCanvas.addEventListener('dblclick', e => {
  const r = plan2DCanvas.getBoundingClientRect();
  const px = e.clientX - r.left, py = e.clientY - r.top;
  const xf = getPlan2DXform(r.width, r.height);
  const blocks = (latestState && latestState.physics && latestState.physics.blocks) || [];
  for (const b of blocks) {
    const [bx, by] = xf.toPx(b.pos[0], b.pos[1]);
    if (Math.hypot(px - bx, py - by) <= 16) {
      wsSend({ type: 'drag_target', x: Number(b.pos[0]), y: Number(b.pos[1]), z: Math.max(38, Number(b.pos[2]) + 34), speed: 900 });
      return;
    }
  }
  const w = xf.toWorld(px, py);
  const curZ = (latestState && latestState.cart_target) ? Number(latestState.cart_target[2]) : 120;
  const [cx, cy] = clampPlan2DXY(w.x, w.y, curZ);
  wsSend({ type: 'drag_target', x: cx, y: cy, z: curZ, speed: 900 });
});

function handleZRailPointer(e) {
  const r = zRailCanvas.getBoundingClientRect();
  const py = e.clientY - r.top;
  const padY = 12, spanH = Math.max(10, r.height - padY * 2);
  const Z_MAX = 320, Z_MIN = -18;
  const rawZ = Z_MAX - ((py - padY) / spanH) * (Z_MAX - Z_MIN);
  const physOn = latestState && latestState.physics && latestState.physics.enabled;
  const minAllow = (physOn && (!latestState || latestState.tool === 'gripper')) ? -18 : 2;
  const zCmd = Math.max(minAllow, Math.min(Z_MAX, rawZ));
  zRailTargetZ = zCmd;
  const ct = (latestState && latestState.cart_target) || (latestState && latestState.fk && latestState.fk.tip_xyz) || [172, 0, 120];
  wsSend({ type: 'drag_target', x: Number(ct[0]), y: Number(ct[1]), z: zCmd, speed: 1050 });
}
zRailCanvas.addEventListener('pointerdown', e => {
  e.preventDefault();
  zRailCanvas.setPointerCapture(e.pointerId);
  zRailDragging = true;
  handleZRailPointer(e);
  if (!zPressTimer) {
    zPressTimer = setInterval(() => {
      if (zRailDragging && zRailTargetZ !== null && zRailTargetZ < 0) {
        const ct = (latestState && latestState.cart_target) || (latestState && latestState.fk && latestState.fk.tip_xyz) || [172, 0, 0];
        wsSend({ type: 'drag_target', x: Number(ct[0]), y: Number(ct[1]), z: zRailTargetZ, speed: 1050 });
      }
    }, 60);
  }
});
zRailCanvas.addEventListener('pointermove', e => {
  if (!zRailDragging) return;
  const now = performance.now();
  if (now - lastPlan2DSend < 33) return;
  lastPlan2DSend = now;
  handleZRailPointer(e);
});
const endZRailDrag = () => {
  if (zPressTimer) { clearInterval(zPressTimer); zPressTimer = null; }
  const wasPressing = zRailTargetZ !== null && zRailTargetZ < 0;
  zRailDragging = false;
  zRailTargetZ = null;
  if (wasPressing) wsSend({ type: 'vel_cart', vx: 0, vy: 0, vz: 0, v_pitch: 0, v_roll: 0, v_grip: 0 });
};
zRailCanvas.addEventListener('pointerup', endZRailDrag);
zRailCanvas.addEventListener('pointercancel', endZRailDrag);
zRailCanvas.addEventListener('wheel', e => {
  e.preventDefault();
  const ct = (latestState && latestState.cart_target) || (latestState && latestState.fk && latestState.fk.tip_xyz) || [172, 0, 120];
  const stepZ = (e.deltaY < 0 ? 1 : -1) * (e.shiftKey ? 1 : 4);
  const physOn = latestState && latestState.physics && latestState.physics.enabled;
  const minAllow = (physOn && (!latestState || latestState.tool === 'gripper')) ? -3 : 2;
  const zNext = Math.max(minAllow, Math.min(320, Number(ct[2]) + stepZ));
  wsSend({ type: 'drag_target', x: Number(ct[0]), y: Number(ct[1]), z: zNext, speed: 950 });
}, { passive: false });

function drawPlotPreview(strokes) {
  const W = plotCanvas.width, H = plotCanvas.height;
  pctx.clearRect(0, 0, W, H);
  pctx.strokeStyle = '#d1d5db';
  pctx.lineWidth = 1;
  pctx.strokeRect(16, 10, W - 32, H - 20);
  const toC = (wx, wy) => [
    W * 0.5 - (wy / 88) * (W * 0.44),
    H - 12 - ((wx - 125) / 90) * (H - 24)
  ];
  pctx.strokeStyle = '#e84c1e';
  pctx.lineWidth = 1.8;
  for (const poly of strokes) {
    if (poly.length < 2) continue;
    pctx.beginPath();
    poly.forEach(([wx, wy], i) => {
      const [cx, cy] = toC(wx, wy);
      i === 0 ? pctx.moveTo(cx, cy) : pctx.lineTo(cx, cy);
    });
    pctx.stroke();
  }
}

