// ==================== UI Mode & Teach Controls ====================

function switchTab(idx, btn) {
  activeTabIdx = idx;
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
  document.querySelectorAll('.pane').forEach(p => p.classList.remove('active'));
  btn.classList.add('active');
  document.getElementById(`tab${idx}`).classList.add('active');
  if (idx === 3 && latestState) updateTelemetryDOM(latestState);
}

function syncJointRows(st) {
  if (!st) return;
  const now = performance.now();
  const isHw = st.mode === 'hardware';
  const hwBar = document.getElementById('jointHwBar');
  if (hwBar) hwBar.style.display = isHw ? 'flex' : 'none';
  const tels = st.telemetry || [];
  const goals = st.goal_angles || st.angles || [];
  for (let i = 0; i < 7; i++) {
    const row = document.getElementById(`jrow${i}`);
    const t = tels[i];
    const online = !isHw || (t ? Boolean(t.online) : true);
    if (row) {
      row.classList.toggle('hw', isHw);
      row.classList.toggle('offline', !online);
    }
    const zb = document.getElementById(`zbtn${i}`);
    if (zb) zb.disabled = !(isHw && online);

    const ang = Number((st.angles && st.angles[i] !== undefined) ? st.angles[i] : 0);
    const goal = Number(goals[i] !== undefined ? goals[i] : ang);
    if (draggingSlider !== i && now > sliderHoldUntil[i]) {
      const sl = document.getElementById(`s${i}`);
      if (sl) sl.value = goal;
    }
    if (draggingSlider !== i) {
      const vEl = document.getElementById(`v${i}`);
      if (vEl) {
        vEl.textContent = (st.torque_enabled && Math.abs(goal - ang) > 1.5)
          ? `${ang.toFixed(1)}→${Math.round(goal)}°`
          : `${ang.toFixed(1)}°`;
      }
    }
  }
}

function setCtrlMode(mode) {
  stopAllHolds();
  ctrlMode = mode;
  const isJoint = mode === 'joint';
  document.getElementById('modeCartBtn').classList.toggle('active', mode === 'cart');
  document.getElementById('mode2DBtn').classList.toggle('active', mode === 'plan2d');
  document.getElementById('modeJointBtn').classList.toggle('active', isJoint);
  document.getElementById('ctrlCartPane').style.display = isJoint ? 'none' : 'flex';
  document.getElementById('cartCrossSec').style.display = mode === 'cart' ? 'flex' : 'none';
  document.getElementById('plan2DSec').style.display = mode === 'plan2d' ? 'flex' : 'none';
  document.getElementById('ctrlJointPane').style.display = isJoint ? 'flex' : 'none';
  document.getElementById('stepBtn1').textContent = isJoint ? '1°' : '1mm';
  document.getElementById('stepBtn2').textContent = isJoint ? '5°' : '5mm';
  document.getElementById('stepBtn3').textContent = isJoint ? '15°' : '20mm';
  if (isJoint && latestState) {
    for (let i = 0; i < 7; i++) sliderHoldUntil[i] = 0;
    syncJointRows(latestState);
  }
  if (mode === 'plan2d') {
    drawPlan2DPad();
    drawZRail();
  }
}

function updateControlModeLabels() {
  const isVert = (wasdLayout === 'vertical');
  const isEn = (uiLang === 'en');
  const dTitle = document.getElementById('dirModeTitle');
  if (dTitle) {
    if (isEn) {
      dTitle.textContent = (isVert ? 'Up/Dn/L/R Mode' : 'Planar XY Mode') + (followCamDir ? ' (Camera)' : ` (${controlFacingDeg}°)`);
    } else {
      dTitle.textContent = (isVert ? '上下左右模式' : '桌面前后模式') + (followCamDir ? '（跟随视角）' : `（固定 ${controlFacingDeg}°）`);
    }
  }
  const btnLay = document.getElementById('btnWasdLayout');
  if (btnLay) {
    btnLay.classList.toggle('active', isVert);
    btnLay.textContent = isEn ? (isVert ? 'WASD: Up/Dn/L/R' : 'WASD: Fwd/Bk/L/R') : (isVert ? 'WASD 上下左右' : 'WASD 前后左右');
  }
  const sel = document.getElementById('facingSel');
  if (sel) {
    sel.value = followCamDir ? 'cam' : String(Math.round(controlFacingDeg));
  }
  const labels = isVert
    ? (isEn
        ? { W: ['W Up', 'ax-z'], S: ['S Dn', 'ax-z'], A: ['A Left', 'ax-y'], D: ['D Rgt', 'ax-y'], E: ['E Fwd', 'ax-x'], Q: ['Q Back', 'ax-x'] }
        : { W: ['W 上', 'ax-z'], S: ['S 下', 'ax-z'], A: ['A 左', 'ax-y'], D: ['D 右', 'ax-y'], E: ['E 前', 'ax-x'], Q: ['Q 后', 'ax-x'] })
    : (isEn
        ? { W: ['W Fwd', 'ax-x'], S: ['S Back', 'ax-x'], A: ['A Left', 'ax-y'], D: ['D Rgt', 'ax-y'], E: ['E Up', 'ax-z'], Q: ['Q Dn', 'ax-z'] }
        : { W: ['W 前', 'ax-x'], S: ['S 后', 'ax-x'], A: ['A 左', 'ax-y'], D: ['D 右', 'ax-y'], E: ['E 上', 'ax-z'], Q: ['Q 下', 'ax-z'] });
  for (const k of ['W', 'A', 'D', 'S', 'E', 'Q']) {
    const lblEl = document.getElementById(`padLbl${k}`);
    const dotEl = document.getElementById(`padDot${k}`);
    if (lblEl) lblEl.textContent = labels[k][0];
    if (dotEl) dotEl.className = `ax-dot ${labels[k][1]}`;
  }
  const kbEl = document.getElementById('kbHint');
  if (kbEl) {
    if (isVert) {
      kbEl.textContent = tr('kbHint');
    } else {
      kbEl.textContent = isEn
        ? 'Keys: W/S Fwd/Bk · A/D L/R · E/Q Up/Dn · Shift fine'
        : '快捷键: W/S 前后 · A/D 左右 · E/Q 上下 · Shift 精调';
    }
  }
}

async function persistControlPrefs() {
  try {
    await postJSON('/api/config', {
      control_facing_deg: controlFacingDeg,
      wasd_layout: wasdLayout,
      follow_cam_dir: followCamDir,
    });
  } catch (e) {}
}

function toggleWasdLayout() {
  wasdLayout = (wasdLayout === 'vertical') ? 'planar' : 'vertical';
  updateControlModeLabels();
  persistControlPrefs();
  if (heldKeys.size > 0 || (btnHoldSpec && btnHoldSpec.kind === 'pad')) dispatchContinuousVelocity();
}

function onFacingChange() {
  const sel = document.getElementById('facingSel');
  if (!sel) return;
  if (sel.value === 'cam') {
    followCamDir = true;
  } else {
    followCamDir = false;
    controlFacingDeg = Number(sel.value) || 0;
  }
  updateControlModeLabels();
  persistControlPrefs();
  if (heldKeys.size > 0 || (btnHoldSpec && btnHoldSpec.kind === 'pad')) dispatchContinuousVelocity();
}

function mapScreenXYToWorld(fwdInput, leftInput) {
  const yaw = followCamDir ? camYaw : (controlFacingDeg * Math.PI / 180.0);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return {
    vx: fwdInput * cy - leftInput * sy,
    vy: fwdInput * sy + leftInput * cy,
  };
}

function mapPadKeyToAxes(padKey, amt) {
  let inFwd = 0, inLeft = 0, vz = 0;
  const isVert = (wasdLayout === 'vertical');
  if (padKey === 'W') { if (isVert) vz += amt; else inFwd += amt; }
  else if (padKey === 'S') { if (isVert) vz -= amt; else inFwd -= amt; }
  else if (padKey === 'A') { inLeft += amt; }
  else if (padKey === 'D') { inLeft -= amt; }
  else if (padKey === 'E') { if (isVert) inFwd += amt; else vz += amt; }
  else if (padKey === 'Q') { if (isVert) inFwd -= amt; else vz -= amt; }
  return { inFwd, inLeft, vz };
}

function setStepTier(tier, btn) {
  stopAllHolds();
  stepTier = tier;
  btn.parentElement.querySelectorAll('.btn').forEach(b => b.classList.remove('active'));
  btn.classList.add('active');
}

function cycleContSpeed() {
  contSpeedIdx = (contSpeedIdx + 1) % CONT_SPEEDS.length;
  document.getElementById('spdToggleBtn').textContent = CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh;
  if (heldKeys.size > 0 || (btnHoldSpec && btnHoldSpec.kind === 'cart')) dispatchContinuousVelocity();
}

function lockOrientation(pitchDeg) {
  stopAllHolds();
  wsSend({ type: 'set_orientation', pitch_deg: pitchDeg });
}

function toggleGizmo() {
  gizmoEnabled = !gizmoEnabled;
  document.getElementById('btnGizmo').classList.toggle('active', gizmoEnabled);
  if (!gizmoEnabled) { hoveredAxis = null; armCanvas.style.cursor = 'grab'; }
}

function setCamera(yaw, pitch, dist, tx, ty, tz) {
  camYaw = yaw; camPitch = pitch; camDist = dist;
  if (tx !== undefined && ty !== undefined && tz !== undefined) camTarget = [tx, ty, tz];
}

// Joint sliders & Gripper slider
for (let i = 0; i < 7; i++) {
  const sl = document.getElementById(`s${i}`);
  sl.addEventListener('pointerdown', () => { draggingSlider = i; });
  sl.addEventListener('input', () => {
    const val = +sl.value;
    sliderHoldUntil[i] = performance.now() + 1200;
    document.getElementById(`v${i}`).textContent = val.toFixed(1) + '°';
    wsSend({ type: 'joint', index: i, angle: val, speed: 450 });
  });
}
window.addEventListener('pointerup', () => {
  if (draggingSlider >= 0) sliderHoldUntil[draggingSlider] = performance.now() + 1200;
  draggingSlider = -1;
});

const gripSlider = document.getElementById('gripSlider');
gripSlider.addEventListener('pointerdown', () => { draggingGripSlider = true; });
window.addEventListener('pointerup', () => { draggingGripSlider = false; });
gripSlider.addEventListener('input', () => {
  const pct = +gripSlider.value;
  document.getElementById('gripPctLabel').textContent = `${Math.round(pct)}%`;
  wsSend({ type: 'jog', grip_pct: pct, speed: 850 });
});

