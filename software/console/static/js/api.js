// ==================== API & WS ====================

let wsConnected = false;
let wsBannerActive = false;
let lastSyncedPort = null;
let toastTimer = null;
let lastWsErrToast = 0;
const sliderHoldUntil = [0, 0, 0, 0, 0, 0, 0];

function showToast(message, level = 'info', durationMs = 3400) {
  const box = document.getElementById('toastBox');
  if (!box || !message) return;
  box.textContent = message;
  box.className = `vp-toast ${level} show`;
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    box.classList.remove('show');
  }, durationMs);
}

function handleApiResult(r, errLevel = 'warn') {
  if (r && r.ok === false && r.message) {
    showToast(r.message, errLevel);
    document.getElementById('statusMsg').textContent = trStatusMsg(r.message);
  }
  return r;
}

function wsSend(obj) {
  if (ws && ws.readyState === 1) {
    ws.send(JSON.stringify(obj));
    return true;
  }
  const t = obj && obj.type;
  if (t === 'joint') {
    postJSON('/api/joint', { index: obj.index, angle: obj.angle, speed: obj.speed }).then(r => handleApiResult(r)).catch(() => {});
    return false;
  }
  if (t === 'joints') {
    postJSON('/api/joints', { angles: obj.angles, speed: obj.speed }).then(r => handleApiResult(r)).catch(() => {});
    return false;
  }
  if (t === 'estop') {
    postJSON('/api/estop', {}).catch(() => {});
    return false;
  }
  if (t === 'preset') {
    postJSON(`/api/preset/${encodeURIComponent(obj.name || 'ready')}`, {}).then(r => handleApiResult(r)).catch(() => {});
    return false;
  }
  const now = performance.now();
  if (now - lastWsErrToast > 1500) {
    lastWsErrToast = now;
    showToast(tr('wsDisconnectedToast'), 'warn');
  }
  return false;
}

async function postJSON(url, body) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {})
  });
  return res.json();
}

function updateConnectBtnLabel() {
  const btn = document.getElementById('btnConnect');
  const sel = document.getElementById('portSelect');
  if (!btn || !sel) return;
  const val = sel.value;
  if (latestState && latestState.mode === 'hardware') {
    if (val === latestState.port) btn.textContent = tr('reconnect');
    else if (val === 'sim') btn.textContent = tr('switchSim');
    else btn.textContent = tr('connect');
  } else {
    btn.textContent = tr('connect');
  }
}

document.getElementById('portSelect').addEventListener('change', updateConnectBtnLabel);

async function refreshPorts() {
  const res = await fetch('/api/ports');
  const data = await res.json();
  const sel = document.getElementById('portSelect');
  const prev = sel.value;
  const ports = data.ports || [];
  sel.innerHTML = `<option value="sim">${tr('simOpt')}</option>`;
  ports.forEach(p => {
    const opt = document.createElement('option');
    opt.value = p.device;
    opt.textContent = `${p.recommended ? '★ ' : ''}${p.device} (${p.description || 'USB'})`;
    sel.appendChild(opt);
  });
  const isSimNow = !latestState || latestState.mode === 'sim';
  const recPort = ports.find(p => p.recommended);
  if (isSimNow && (!prev || prev === 'sim') && recPort) {
    sel.value = recPort.device;
  } else if ([...sel.options].some(o => o.value === prev)) {
    sel.value = prev;
  } else if (isSimNow && recPort) {
    sel.value = recPort.device;
  }
  updateConnectBtnLabel();
}

async function connectPort() {
  const sel = document.getElementById('portSelect');
  const btn = document.getElementById('btnConnect');
  const port = sel.value;
  if (latestState && latestState.mode === 'hardware' && port === 'sim') {
    if (!confirm(tr('confirmDisconnectHw'))) return;
  }
  btn.disabled = true;
  btn.textContent = tr('connecting');
  try {
    const r = await postJSON('/api/connect', { port });
    if (r.ok) {
      lastSyncedPort = null;
      showToast(r.message || '已连接', 'ok', 4200);
    } else {
      showToast(r.message || '连接失败', 'err', 4500);
      alert(r.message || '连接失败');
    }
  } catch (e) {
    showToast(`连接请求失败: ${e}`, 'err');
  } finally {
    btn.disabled = false;
    updateConnectBtnLabel();
  }
}

async function toggleTorque() {
  const next = !(latestState && latestState.torque_enabled);
  const r = await postJSON('/api/torque', { enabled: next });
  if (!r.ok) {
    showToast(r.message || '切换上力状态失败', 'err', 4000);
  } else if (r.message) {
    showToast(r.message, r.torque_enabled ? 'ok' : 'info', 2600);
  }
}

async function startStraightenReset() {
  if (latestState && latestState.reset_wizard_active) {
    const bar = document.getElementById('resetWizardBar');
    if (bar) bar.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    return;
  }
  const promptMsg = (uiLang === 'en')
    ? '⚠️ Please hold the arm with your hand first!\nClicking OK will immediately turn OFF torque so you can straighten J1–J6. (ID 7 gripper will be skipped automatically.)'
    : '⚠️ 请先用手扶住机械臂！\n点【确定】后全机将立刻松劲卸力，只需把臂身本体 (J1~J6) 掰直（顶部 ID 7 夹爪将自动跳过，无需硬掰）。';
  if (!confirm(promptMsg)) return;
  stopAllHolds();
  try {
    const r = await postJSON('/api/reset_pose/begin', {});
    showToast(r.message || '已松劲，请掰直后点确认', 'info', 4500);
  } catch (e) {
    showToast(`进入重设失败: ${e}`, 'err');
  }
}

async function confirmStraightenReset() {
  const btn = document.getElementById('btnResetConfirm');
  const chk = document.getElementById('chkBurnEeprom');
  if (btn) btn.disabled = true;
  try {
    const r = await postJSON('/api/reset_pose/confirm', { burn_eeprom: Boolean(chk && chk.checked) });
    if (r.config && latestState) latestState.config = r.config;
    showToast(r.message || (r.ok ? '已设默认 0° 并上力' : '重设异常'), r.ok ? 'ok' : 'err', 5000);
  } catch (e) {
    showToast(`锁定重设失败: ${e}`, 'err');
  } finally {
    if (btn) btn.disabled = false;
  }
}

async function cancelStraightenReset() {
  try {
    const r = await postJSON('/api/reset_pose/cancel', {});
    showToast(r.message || '已取消重设', r.ok ? 'info' : 'err', 3000);
  } catch (e) {
    showToast(`取消重设失败: ${e}`, 'err');
  }
}

async function toggleGripperCal() {
  if (latestState && latestState.gripper_cal && latestState.gripper_cal.active) {
    await cancelGripperCal();
    return;
  }
  stopAllHolds();
  try {
    const r = await postJSON('/api/gripper/cal/begin', {});
    showToast(r.message || '已进入夹爪标定', r.ok ? 'info' : 'err', 4200);
  } catch (e) {
    showToast(`进入夹爪标定失败: ${e}`, 'err');
  }
}

async function nudgeGripperCal(deltaDeg) {
  try {
    const r = await postJSON('/api/gripper/cal/nudge', { delta_deg: deltaDeg });
    showToast(r.message || (r.ok ? '轻力微动完成' : '微动失败'), r.ok ? 'info' : 'warn', 3000);
  } catch (e) {
    showToast(`夹爪微动失败: ${e}`, 'err');
  }
}

async function markGripperCal(point) {
  try {
    const r = await postJSON('/api/gripper/cal/mark', { point });
    showToast(r.message || (r.ok ? '已记录点位' : '记录失败'), r.ok ? 'ok' : 'err', 3200);
  } catch (e) {
    showToast(`记录点位失败: ${e}`, 'err');
  }
}

async function finishGripperCal() {
  try {
    const r = await postJSON('/api/gripper/cal/finish', {});
    if (r.config && latestState) latestState.config = r.config;
    showToast(r.message || (r.ok ? '夹爪标定完成' : '标定失败'), r.ok ? 'ok' : 'warn', 4500);
  } catch (e) {
    showToast(`保存夹爪标定失败: ${e}`, 'err');
  }
}

async function cancelGripperCal() {
  try {
    const r = await postJSON('/api/gripper/cal/cancel', {});
    showToast(r.message || '已取消夹爪标定', r.ok ? 'info' : 'err', 2600);
  } catch (e) {
    showToast(`取消夹爪标定失败: ${e}`, 'err');
  }
}

async function runServoDiagnose() {
  const box = document.getElementById('diagBox');
  try {
    const res = await fetch('/api/servo/diagnose');
    const r = await res.json();
    if (!r.ok) {
      showToast(r.message || '诊断失败', 'warn');
      if (box) { box.style.display = 'block'; box.textContent = r.message || '请先连接真机'; }
      return;
    }
    const lines = (r.servos || []).map(d => {
      if (!d.online) return `ID ${d.id}: 离线`;
      const iss = (d.issues && d.issues.length) ? d.issues.join(', ') : '健康 ✓';
      return `ID ${d.id}: #${d.pos_ticks} (${d.deg}°) | MODE=${d.mode} LIM=[${d.min_angle},${d.max_angle}] MAX_TQ=${d.max_torque} TQ_EN=${d.torque_enable} TQ_LIM=${d.torque_limit} LOCK=${d.lock} ERR=0x${Number(d.error_byte||0).toString(16).padStart(2,'0')} | ${iss}`;
    });
    if (box) {
      box.style.display = 'block';
      box.textContent = `[${r.summary}]\n` + lines.join('\n');
    }
    showToast(r.summary || r.message, 'info', 3500);
  } catch (e) {
    showToast(`诊断失败: ${e}`, 'err');
  }
}

async function runServoRepair(sid = null) {
  try {
    const r = await postJSON('/api/servo/repair', { id: sid });
    showToast(r.message || (r.ok ? '修复完成' : '修复失败'), r.ok ? 'ok' : 'err', 4000);
    if (r.results) await runServoDiagnose();
  } catch (e) {
    showToast(`修复失败: ${e}`, 'err');
  }
}

async function calibrateMiddleServo(sid) {
  const msg = tr('confirmZero').replace('{id}', sid);
  if (!confirm(msg)) return;
  try {
    const r = await postJSON('/api/servo/calibrate_middle', { id: sid });
    showToast(r.message || (r.ok ? `ID ${sid} 设 0° 完成` : '设 0° 失败'), r.ok ? 'ok' : 'err', 4200);
  } catch (e) {
    showToast(`设 0° 失败: ${e}`, 'err');
  }
}

async function testJogServo(sid) {
  try {
    showToast(`ID ${sid} 安全 ±5° 测转中...`, 'info', 2500);
    const r = await postJSON('/api/servo/test_jog', { id: sid, delta_deg: 5.0 });
    showToast(r.message || (r.ok ? '测转通过' : '测转异常'), r.ok ? 'ok' : 'err', 4200);
  } catch (e) {
    showToast(`测转失败: ${e}`, 'err');
  }
}

async function runDirectionCheck(sid) {
  const msgEl = document.getElementById('dirCheckMsg');
  try {
    if (msgEl) { msgEl.style.display = 'block'; msgEl.textContent = `ID ${sid} 正在缓慢微动 +6° 检测方向...`; }
    const r = await postJSON('/api/servo/direction_check', { id: sid });
    if (msgEl) {
      msgEl.style.display = 'block';
      msgEl.textContent = r.message || (r.ok ? '检测完成' : '检测失败');
    }
    showToast(r.message || '方向检测完成', r.ok ? 'info' : 'warn', 5000);
  } catch (e) {
    showToast(`方向检测失败: ${e}`, 'err');
  }
}

async function runFlipSign(sid) {
  const msgEl = document.getElementById('dirCheckMsg');
  try {
    const r = await postJSON('/api/servo/flip_sign', { id: sid });
    if (r.config && latestState) latestState.config = r.config;
    lastDirCheckSig = '';
    if (msgEl) {
      msgEl.style.display = 'block';
      msgEl.textContent = r.message || '方向已反转';
    }
    showToast(r.message || '方向已无跳变反转', r.ok ? 'ok' : 'err', 4200);
  } catch (e) {
    showToast(`反转方向失败: ${e}`, 'err');
  }
}

function updateDynamicHUD(st) {
  const dyn = st.dynamic_ctrl || {};
  const activeSet = new Set(dyn.active_ids || [1, 2, 3, 4, 5, 6]);
  const drivenMap = {};
  (dyn.driven_joints || []).forEach(d => { drivenMap[d.index] = d.dq; });
  const sig = `${uiLang}:${st.mode}:${JSON.stringify(dyn)}`;
  if (sig === lastDynSig) return;
  lastDynSig = sig;

  const sumEl = document.getElementById('dynSummary');
  if (sumEl) {
    const idsTxt = (dyn.active_ids || []).map(id => `J${id}`).join(' ') || '无';
    const tgtTxt = dyn.tip_label || '末端夹爪/笔尖';
    sumEl.textContent = (uiLang === 'en')
      ? `Auto Online: ${idsTxt} · Tip: ${tgtTxt}`
      : `自动检测在线: ${idsTxt} · 控制【${tgtTxt}】`;
  }
  for (let i = 0; i < 6; i++) {
    const el = document.getElementById(`dynB${i}`);
    if (!el) continue;
    const isOn = (st.mode !== 'hardware') || (st.telemetry && st.telemetry[i] && st.telemetry[i].online);
    const inChain = activeSet.has(i + 1);
    const dq = drivenMap[i] || 0;
    el.className = 'dyn-badge';
    if (!isOn) {
      el.classList.add('off');
      el.textContent = `J${i + 1}`;
    } else if (dq > 0.04) {
      el.classList.add('pos');
      el.textContent = `J${i + 1} +`;
    } else if (dq < -0.04) {
      el.classList.add('neg');
      el.textContent = `J${i + 1} -`;
    } else if (inChain) {
      el.classList.add('on');
      el.textContent = `J${i + 1}`;
    } else {
      el.classList.add('off');
      el.textContent = `J${i + 1}`;
    }
  }
  const noteEl = document.getElementById('dynNote');
  if (noteEl) {
    if (dyn.note) {
      noteEl.style.display = 'block';
      noteEl.textContent = dyn.note;
    } else {
      noteEl.style.display = 'none';
      noteEl.textContent = '';
    }
  }
}

function updateDirCheckPanel(st) {
  const listEl = document.getElementById('dirCheckList');
  if (!listEl) return;
  const isHw = (st.mode === 'hardware');
  const signs = (st.config && st.config.servos) ? st.config.servos.map(s => s.sign) : [1, 1, 1, 1, 1, 1, 1];
  const onFlags = (st.telemetry || []).slice(0, 6).map(t => (isHw && t.online) ? 1 : 0);
  const sig = `${uiLang}:${isHw}:${onFlags.join(',')}:${signs.join(',')}`;
  if (sig === lastDirCheckSig) return;
  lastDirCheckSig = sig;

  const sNames = (SERVO_SHORT_NAMES_I18N[uiLang] || SERVO_SHORT_NAMES_I18N.zh);
  const rows = [];
  for (let i = 0; i < 6; i++) {
    const sid = i + 1;
    const online = isHw && st.telemetry && st.telemetry[i] && st.telemetry[i].online;
    const signTxt = signs[i] === -1 ? '反向(-1)' : '正向(+1)';
    rows.push(`
      <div class="dircheck-row" style="opacity:${online || !isHw ? 1 : 0.45};">
        <span><strong>J${sid} ${sNames[i]}</strong> <small class="mono" style="color:var(--ink-muted)">[${signTxt}]</small></span>
        <span style="display:flex;gap:4px;">
          <button class="btn" style="padding:2px 6px;font-size:10.5px;" ${online ? '' : 'disabled'} onclick="runDirectionCheck(${sid})">测+6°</button>
          <button class="btn" style="padding:2px 6px;font-size:10.5px;" onclick="runFlipSign(${sid})">反转</button>
        </span>
      </div>
    `);
  }
  listEl.innerHTML = rows.join('');
}

async function triggerEstop() {
  stopAllHolds();
  wsSend({ type: 'estop' });
  await postJSON('/api/estop', {});
}

async function setTool(tool) { await postJSON('/api/tool', { tool }); }
async function applyPreset(name) { stopAllHolds(); await postJSON(`/api/preset/${name}`, {}); }

async function sendIK() {
  const body = {
    x: +document.getElementById('ikX').value,
    y: +document.getElementById('ikY').value,
    z: +document.getElementById('ikZ').value,
    pitch_deg: +document.getElementById('ikPitch').value,
    roll_deg: +document.getElementById('ikRoll').value,
    move: true
  };
  const r = await postJSON('/api/ik', body);
  if (!r.ok) document.getElementById('statusMsg').textContent = r.reason;
}

async function teachRecord() {
  await postJSON('/api/teach/record', {
    label: document.getElementById('teachLabel').value.trim() || null,
    dwell_s: +document.getElementById('teachDwell').value,
    speed: +document.getElementById('teachSpeed').value,
  });
  document.getElementById('teachLabel').value = '';
}
async function teachDelete(idx) { await fetch(`/api/teach/${idx}`, { method: 'DELETE' }); }
async function teachClear() { await postJSON('/api/teach/clear', {}); }
async function teachPlay() {
  const r = await postJSON('/api/teach/play', { loop: document.getElementById('teachLoop').checked });
  if (!r.ok) alert(r.message);
}
async function stopTraj() { await postJSON('/api/trajectory/stop', {}); }

function getPlotReq(modeOverride, contentOverride) {
  const mode = modeOverride || lastPlotReq.mode;
  const content = contentOverride !== undefined ? contentOverride :
    (mode === 'text' ? document.getElementById('plotText').value : lastPlotReq.content);
  lastPlotReq = { mode, content };
  return {
    mode,
    content,
    origin_x: +document.getElementById('plotX').value,
    origin_y: +document.getElementById('plotY').value,
    paper_z: +document.getElementById('plotZ').value,
    lift_mm: +document.getElementById('plotLift').value,
    char_height: +document.getElementById('plotH').value,
    shape_radius: +document.getElementById('plotR').value,
  };
}

async function previewPlot(mode, shapeName) {
  const req = getPlotReq(mode, shapeName);
  const r = await postJSON('/api/plotter/preview', req);
  document.getElementById('plotStatus').textContent = r.ok
    ? (uiLang === 'en' ? `Reachable ${r.reachable_count} / ${r.total_waypoints} pts` : `可达 ${r.reachable_count} / ${r.total_waypoints} 点`)
    : (uiLang === 'en' ? `Unreachable (${r.reachable_count}/${r.total_waypoints}): ${(r.errors || [])[0] || ''}` : `部分不可达 (${r.reachable_count}/${r.total_waypoints}): ${(r.errors || [])[0] || ''}`);
  drawPlotPreview(r.strokes_2d || []);
}

async function runPlot() {
  const req = getPlotReq();
  const r = await postJSON('/api/plotter/run', req);
  if (!r.ok) alert(r.message);
}
async function clearInk() { await postJSON('/api/plotter/clear_ink', {}); }

async function togglePhysics() {
  const cur = latestState && latestState.physics ? latestState.physics.enabled : true;
  await postJSON('/api/physics/toggle', { enabled: !cur });
}
async function resetPhysics() { await postJSON('/api/physics/reset', {}); }
async function spawnPhysicsBlock(material) { await postJSON('/api/physics/spawn', { material }); }

async function saveConfig() {
  if (!latestState || !latestState.config) return;
  const cfg = JSON.parse(JSON.stringify(latestState.config));
  cfg.pen_protrusion_mm = +document.getElementById('cfgPenLen').value;
  cfg.paper_z_mm = +document.getElementById('cfgPaperZ').value;
  cfg.max_torque = +document.getElementById('cfgMaxTq').value;
  const gTqEl = document.getElementById('cfgGripMaxTq');
  if (gTqEl) cfg.gripper_max_torque = +gTqEl.value;
  const gLoadEl = document.getElementById('cfgGripForceLoad');
  if (gLoadEl) cfg.gripper_force_stop_load_pct = +gLoadEl.value;
  cfg.hw_safe_speed = document.getElementById('cfgHwSafe').checked;
  for (let i = 0; i < 7; i++) {
    cfg.servos[i].sign = +document.getElementById(`cfgSign${i}`).value;
    cfg.servos[i].offset_deg = +document.getElementById(`cfgOff${i}`).value;
  }
  await postJSON('/api/config', cfg);
  document.getElementById('statusMsg').textContent = tr('cfgSaved');
}

function applyLanguage() {
  document.documentElement.lang = uiLang === 'en' ? 'en' : 'zh-CN';
  document.title = tr('pageTitle');
  const langBtn = document.getElementById('btnLang');
  if (langBtn) langBtn.textContent = uiLang === 'en' ? '中文' : 'EN';

  document.querySelectorAll('[data-i18n]').forEach(el => {
    el.textContent = tr(el.dataset.i18n);
  });
  document.querySelectorAll('[data-i18n-placeholder]').forEach(el => {
    el.placeholder = tr(el.dataset.i18nPlaceholder);
  });

  const simOptEl = document.querySelector('#portSelect option[value="sim"]');
  if (simOptEl) simOptEl.textContent = tr('simOpt');

  updateControlModeLabels();

  const spdBtn = document.getElementById('spdToggleBtn');
  if (spdBtn) spdBtn.textContent = CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh;

  const dockBtn = document.getElementById('btnServoDock');
  if (dockBtn) dockBtn.textContent = servoDockCollapsed ? tr('dockShow') : tr('dockHide');

  const sNames = SERVO_SHORT_NAMES_I18N[uiLang] || SERVO_SHORT_NAMES_I18N.zh;
  for (let i = 0; i < 7; i++) {
    const sn = document.getElementById(`svName${i}`);
    if (sn) sn.textContent = sNames[i];
    const sel = document.getElementById(`cfgSign${i}`);
    if (sel && sel.options.length >= 2) {
      sel.options[0].textContent = tr('calNorm');
      sel.options[1].textContent = tr('calInv');
    }
    const jb = document.getElementById(`telJogBtn${i}`);
    if (jb) jb.textContent = tr('testJogBtn');
    const zb = document.getElementById(`telZeroBtn${i}`);
    if (zb) zb.textContent = tr('setZeroBtn');
  }
  updateConnectBtnLabel();

  const cadEl = document.getElementById('cadStatus');
  if (cadEl) {
    cadEl.textContent = stlLoadedCount === STL_IDS.length
      ? (uiLang === 'en' ? `${STL_IDS.length}/${STL_IDS.length} STL CAD Loaded` : `实体 CAD ${STL_IDS.length}/${STL_IDS.length} 已加载`)
      : (stlLoadedCount > 0 ? (uiLang === 'en' ? `CAD Meshes ${stlLoadedCount}/${STL_IDS.length}` : `实体 CAD ${stlLoadedCount}/${STL_IDS.length}`) : tr('cadLoading'));
  }

  lastPhysSig = '';
  lastRecSig = '';
  if (latestState) {
    applyState(latestState);
    updateTelemetryDOM(latestState);
  }
  if (ctrlMode === 'plan2d') {
    drawPlan2DPad();
    drawZRail();
  }
}

function toggleLanguage() {
  uiLang = uiLang === 'zh' ? 'en' : 'zh';
  localStorage.setItem('mk6_lang', uiLang);
  applyLanguage();
}

