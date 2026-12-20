const PS5_PREFS_KEY = 'mk6_ps5_prefs';
const _urlPs5Mode = new URLSearchParams(location.search).get('ps5') === '1';
const gpPrefs = loadPs5Prefs();
let lastGpSend = 0;
let lastGpRumble = 0;
let lastGpHudMs = 0;
let lastGpConnected = false;
let lastGpId = '';
let lastGpSig = '';
let lastNativePs5Conn = false;
let lastNativeCamMs = 0;
let ps5PrefsPushed = false;
let ps5CockpitBannerShown = false;
const gpPrevBtns = {};

function loadPs5Prefs() {
  const def = { layout: 'planar', deadzone: 0.13, expo: true, rumble: true, invFwd: false, invZ: false, bias: [0, 0, 0, 0] };
  try {
    const raw = JSON.parse(localStorage.getItem(PS5_PREFS_KEY) || 'null');
    if (!raw || typeof raw !== 'object') return def;
    const bias = Array.isArray(raw.bias) && raw.bias.length === 4 ? raw.bias.map(v => Math.max(-0.3, Math.min(0.3, Number(v) || 0))) : [0, 0, 0, 0];
    return {
      layout: raw.layout === 'vertical' ? 'vertical' : 'planar',
      deadzone: Math.max(0.06, Math.min(0.25, Number(raw.deadzone) || 0.13)),
      expo: raw.expo !== false,
      rumble: raw.rumble !== false,
      invFwd: Boolean(raw.invFwd),
      invZ: Boolean(raw.invZ),
      bias,
    };
  } catch (e) {
    return def;
  }
}

function savePs5Prefs() {
  try { localStorage.setItem(PS5_PREFS_KEY, JSON.stringify(gpPrefs)); } catch (e) {}
}

function syncPs5PrefUI() {
  const lay = document.getElementById('gpLayoutSel');
  const dzEl = document.getElementById('gpDzSlider');
  const dzVal = document.getElementById('gpDzVal');
  const expoEl = document.getElementById('gpExpoChk');
  const rmbEl = document.getElementById('gpRumbleChk');
  const invF = document.getElementById('gpInvFwdChk');
  const invZ = document.getElementById('gpInvZChk');
  if (lay) lay.value = gpPrefs.layout;
  if (dzEl) dzEl.value = String(gpPrefs.deadzone.toFixed(2));
  if (dzVal) dzVal.textContent = gpPrefs.deadzone.toFixed(2);
  if (expoEl) expoEl.checked = gpPrefs.expo;
  if (rmbEl) rmbEl.checked = gpPrefs.rumble;
  if (invF) invF.checked = gpPrefs.invFwd;
  if (invZ) invZ.checked = gpPrefs.invZ;
  const ringPx = Math.round(gpPrefs.deadzone * 54);
  ['gpDzRingL', 'gpDzRingR'].forEach(id => {
    const el = document.getElementById(id);
    if (el) { el.style.width = `${ringPx}px`; el.style.height = `${ringPx}px`; }
  });
}

function pushPs5PrefsToBackend() {
  if (!wsConnected) return;
  postJSON('/api/ps5/config', {
    layout: gpPrefs.layout,
    deadzone: gpPrefs.deadzone,
    expo: gpPrefs.expo,
    rumble: gpPrefs.rumble,
    inv_fwd: gpPrefs.invFwd,
    inv_z: gpPrefs.invZ,
  }).catch(() => {});
}

function onPs5PrefChange() {
  const lay = document.getElementById('gpLayoutSel');
  const dzEl = document.getElementById('gpDzSlider');
  const expoEl = document.getElementById('gpExpoChk');
  const rmbEl = document.getElementById('gpRumbleChk');
  const invF = document.getElementById('gpInvFwdChk');
  const invZ = document.getElementById('gpInvZChk');
  if (lay) gpPrefs.layout = lay.value === 'vertical' ? 'vertical' : 'planar';
  if (dzEl) gpPrefs.deadzone = Math.max(0.06, Math.min(0.25, Number(dzEl.value) || 0.13));
  if (expoEl) gpPrefs.expo = expoEl.checked;
  if (rmbEl) gpPrefs.rumble = rmbEl.checked;
  if (invF) gpPrefs.invFwd = invF.checked;
  if (invZ) gpPrefs.invZ = invZ.checked;
  savePs5Prefs();
  syncPs5PrefUI();
  pushPs5PrefsToBackend();
}

function focusPs5Panel() {
  if (activeTabIdx !== 0) {
    const t0 = document.querySelectorAll('.tab-btn')[0];
    if (t0) switchTab(0, t0);
  }
  const det = document.getElementById('ps5PanelDetails');
  if (det) {
    det.open = true;
    det.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
  }
}

function pickBestGamepad() {
  if (!navigator.getGamepads) return null;
  const gps = navigator.getGamepads();
  let fallback = null;
  for (const g of gps) {
    if (!g || !g.connected) continue;
    const idLow = String(g.id || '').toLowerCase();
    if (idLow.includes('dualsense') || idLow.includes('054c') || idLow.includes('0ce6') || idLow.includes('wireless controller')) {
      return g;
    }
    if (!fallback) fallback = g;
  }
  return fallback;
}

function triggerGpRumble(gp, durationMs = 70, weak = 0.35, strong = 0.25) {
  if (!gpPrefs.rumble || !gp || !gp.vibrationActuator || !gp.vibrationActuator.playEffect) return;
  gp.vibrationActuator.playEffect('dual-rumble', {
    startDelay: 0,
    duration: durationMs,
    weakMagnitude: Math.max(0, Math.min(1, weak)),
    strongMagnitude: Math.max(0, Math.min(1, strong)),
  }).catch(() => {});
}

async function testPs5Rumble() {
  const nativePs5 = latestState && latestState.ps5_native && latestState.ps5_native.connected ? latestState.ps5_native : null;
  if (nativePs5) {
    const r = await postJSON('/api/ps5/test_rumble', {});
    showToast(r.ok ? (uiLang === 'en' ? 'Native haptic pulse sent!' : '已发送原生震动测试脉冲') : (r.message || '失败'), r.ok ? 'ok' : 'warn', 1800);
    return;
  }
  const gp = pickBestGamepad();
  if (!gp) {
    showToast(uiLang === 'en' ? 'No PS5 controller detected — press any button first' : '未检测到 PS5 手柄，请先连接并按任意键激活', 'warn');
    return;
  }
  const prev = gpPrefs.rumble;
  gpPrefs.rumble = true;
  triggerGpRumble(gp, 180, 0.75, 0.65);
  gpPrefs.rumble = prev;
  showToast(uiLang === 'en' ? 'Haptic pulse sent!' : '已发送震动测试脉冲', 'ok', 1800);
}

function readRawDualSenseAxes(gp) {
  const ax = gp.axes || [];
  const isStd = gp.mapping === 'standard';
  if (isStd || ax.length < 6) {
    const l2b = gp.buttons && gp.buttons[6] ? Number(gp.buttons[6].value || 0) : 0;
    const r2b = gp.buttons && gp.buttons[7] ? Number(gp.buttons[7].value || 0) : 0;
    return {
      lx: ax[0] || 0,
      ly: ax[1] || 0,
      rx: ax[2] || 0,
      ry: ax[3] || 0,
      l2: Math.max(0, Math.min(1, l2b)),
      r2: Math.max(0, Math.min(1, r2b)),
      modeTag: isStd ? 'STD' : 'GEN',
    };
  }
  // Non-standard macOS DualSense raw HID layout: axes[3]/axes[4] are L2/R2 resting at -1.0, RY sits on axes[5]
  return {
    lx: ax[0] || 0,
    ly: ax[1] || 0,
    rx: ax[2] || 0,
    ry: ax[5] || 0,
    l2: Math.max(0, Math.min(1, ((ax[3] ?? -1) + 1) * 0.5)),
    r2: Math.max(0, Math.min(1, ((ax[4] ?? -1) + 1) * 0.5)),
    modeTag: 'RAW-HID',
  };
}

function shapeStickAxis(raw, bias, dz, expo) {
  const c = Math.max(-1, Math.min(1, (raw || 0) - (bias || 0)));
  const mag = Math.abs(c);
  if (mag < dz) return 0;
  const u = Math.min(1, (mag - dz) / Math.max(0.05, 1 - dz));
  const curved = expo ? (0.35 * u + 0.65 * u * u) : u;
  return Math.sign(c) * curved;
}

async function calibratePs5Center() {
  const nativePs5 = latestState && latestState.ps5_native && latestState.ps5_native.connected ? latestState.ps5_native : null;
  if (nativePs5) {
    const r = await postJSON('/api/ps5/calibrate_center', {});
    if (r.ok && Array.isArray(r.bias)) {
      gpPrefs.bias = r.bias.slice(0, 4);
      savePs5Prefs();
      showToast(
        uiLang === 'en'
          ? `Native center drift zeroed (${gpPrefs.bias.map(v => v.toFixed(2)).join(', ')})`
          : `已校准原生摇杆中位 (${gpPrefs.bias.map(v => v.toFixed(2)).join(', ')})`,
        'ok', 2600
      );
    } else {
      showToast(r.message || '校准失败', 'warn');
    }
    return;
  }
  const gp = pickBestGamepad();
  if (!gp) {
    showToast(uiLang === 'en' ? 'Connect PS5 controller first' : '请先连接 PS5 手柄再校准中位', 'warn');
    return;
  }
  const r = readRawDualSenseAxes(gp);
  gpPrefs.bias = [
    Math.max(-0.3, Math.min(0.3, r.lx)),
    Math.max(-0.3, Math.min(0.3, r.ly)),
    Math.max(-0.3, Math.min(0.3, r.rx)),
    Math.max(-0.3, Math.min(0.3, r.ry)),
  ];
  savePs5Prefs();
  triggerGpRumble(gp, 60, 0.4, 0.2);
  showToast(
    uiLang === 'en'
      ? `Center drift zeroed (${gpPrefs.bias.map(v => v.toFixed(2)).join(', ')})`
      : `已记录当前摇杆中位零偏 (${gpPrefs.bias.map(v => v.toFixed(2)).join(', ')})`,
    'ok',
    2600
  );
}

function updatePs5Hud(gp, norm, shaped, fineHeld, camHeld, now) {
  const chip = document.getElementById('ps5Chip');
  const sumEl = document.getElementById('ps5SummaryState');
  const guide = document.getElementById('ps5GuideText');
  const meta = document.getElementById('ps5ConnMeta');
  const devName = document.getElementById('ps5DevName');
  const mapBadge = document.getElementById('ps5MapBadge');
  const modBadge = document.getElementById('ps5ModBadge');
  const isEn = uiLang === 'en';

  if (!gp) {
    const sig = `off:${uiLang}`;
    if (lastGpSig !== sig) {
      lastGpSig = sig;
      if (chip) { chip.className = 'btn ps5-chip'; chip.textContent = '🎮 PS5'; }
      if (sumEl) sumEl.textContent = isEn ? 'Offline' : '未连接';
      if (guide) guide.style.display = '';
      if (meta) meta.style.display = 'none';
      const dotL = document.getElementById('gpDotL');
      const dotR = document.getElementById('gpDotR');
      if (dotL) { dotL.style.left = '50%'; dotL.style.top = '50%'; dotL.classList.remove('active'); }
      if (dotR) { dotR.style.left = '50%'; dotR.style.top = '50%'; dotR.classList.remove('active'); }
      const b2 = document.getElementById('gpBarL2'), b3 = document.getElementById('gpBarR2');
      const v2 = document.getElementById('gpValL2'), v3 = document.getElementById('gpValR2');
      if (b2) b2.style.width = '0%'; if (b3) b3.style.width = '0%';
      if (v2) v2.textContent = '0%'; if (v3) v3.textContent = '0%';
    }
    return;
  }

  const modeKey = camHeld ? 'cam' : (fineHeld ? 'fine' : 'on');
  const sig = `${modeKey}:${gp.id}:${norm.modeTag}:${uiLang}`;
  if (lastGpSig !== sig) {
    lastGpSig = sig;
    if (chip) {
      chip.className = `btn ps5-chip ${modeKey}`;
      chip.textContent = camHeld
        ? (isEn ? '🎮 Cam R1' : '🎮 视角 R1')
        : (fineHeld ? (isEn ? '🎮 Fine L1' : '🎮 精调 L1') : '🎮 PS5');
    }
    if (sumEl) {
      sumEl.textContent = camHeld
        ? (isEn ? 'Cam Orbit' : '视角模式')
        : (fineHeld ? (isEn ? 'Fine 0.3×' : '精调 0.3×') : (isEn ? `Connected (${norm.modeTag})` : `已连接 (${norm.modeTag})`));
    }
    if (guide) guide.style.display = 'none';
    if (meta) meta.style.display = '';
    if (devName) {
      const cleanName = String(gp.id || 'PS5 DualSense').replace(/\(.*\)/g, '').trim();
      devName.textContent = cleanName.slice(0, 26) || 'DualSense';
    }
    if (mapBadge) mapBadge.textContent = norm.modeTag;
    if (modBadge) {
      if (camHeld) {
        modBadge.style.display = '';
        modBadge.className = 'ps5-badge cam';
        modBadge.textContent = isEn ? 'R1 CAM' : 'R1 视角';
      } else if (fineHeld) {
        modBadge.style.display = '';
        modBadge.className = 'ps5-badge fine';
        modBadge.textContent = isEn ? 'L1 0.3×' : 'L1 精调';
      } else {
        modBadge.style.display = 'none';
      }
    }
  }

  if (now - lastGpHudMs < 33) return;
  lastGpHudMs = now;
  const det = document.getElementById('ps5PanelDetails');
  if (!det || !det.open) return;

  const dotL = document.getElementById('gpDotL');
  const dotR = document.getElementById('gpDotR');
  if (dotL) {
    dotL.style.left = `${50 + Math.max(-1, Math.min(1, norm.lx - gpPrefs.bias[0])) * 40}%`;
    dotL.style.top = `${50 + Math.max(-1, Math.min(1, norm.ly - gpPrefs.bias[1])) * 40}%`;
    dotL.classList.toggle('active', Math.abs(shaped.lx) + Math.abs(shaped.ly) > 0.01);
  }
  if (dotR) {
    dotR.style.left = `${50 + Math.max(-1, Math.min(1, norm.rx - gpPrefs.bias[2])) * 40}%`;
    dotR.style.top = `${50 + Math.max(-1, Math.min(1, norm.ry - gpPrefs.bias[3])) * 40}%`;
    dotR.classList.toggle('active', Math.abs(shaped.rx) + Math.abs(shaped.ry) > 0.01);
  }
  const l2Pct = Math.round(norm.l2 * 100);
  const r2Pct = Math.round(norm.r2 * 100);
  const b2 = document.getElementById('gpBarL2'), b3 = document.getElementById('gpBarR2');
  const v2 = document.getElementById('gpValL2'), v3 = document.getElementById('gpValR2');
  if (b2) b2.style.width = `${l2Pct}%`;
  if (b3) b3.style.width = `${r2Pct}%`;
  if (v2) v2.textContent = `${l2Pct}%`;
  if (v3) v3.textContent = `${r2Pct}%`;
}

syncPs5PrefUI();
window.addEventListener('gamepadconnected', (e) => {
  Object.keys(gpPrevBtns).forEach(k => delete gpPrevBtns[k]);
  lastGpSig = '';
  const name = (e.gamepad && e.gamepad.id) ? e.gamepad.id.split('(')[0].trim() : 'DualSense';
  showToast(uiLang === 'en' ? `🎮 Controller connected: ${name}` : `🎮 手柄已连接：${name}`, 'ok', 2800);
  triggerGpRumble(e.gamepad, 85, 0.45, 0.30);
});
window.addEventListener('gamepaddisconnected', () => {
  Object.keys(gpPrevBtns).forEach(k => delete gpPrevBtns[k]);
  lastGpConnected = false;
  lastGpId = '';
  lastGpSig = '';
  showToast(uiLang === 'en' ? '🎮 Controller disconnected' : '🎮 手柄已断开连接', 'warn', 2400);
});

function updatePs5Cockpit(show, title, metaText, rgbArr) {
  const hud = document.getElementById('ps5CockpitHud');
  if (!hud) return;
  hud.classList.toggle('show', Boolean(show));
  if (!show) return;
  const led = document.getElementById('ps5CockpitLed');
  const tEl = document.getElementById('ps5CockpitTitle');
  const mEl = document.getElementById('ps5CockpitMeta');
  if (led && Array.isArray(rgbArr) && rgbArr.length === 3) {
    const css = `rgb(${rgbArr[0]}, ${rgbArr[1]}, ${rgbArr[2]})`;
    led.style.background = css;
    led.style.boxShadow = `0 0 9px ${css}`;
  }
  if (tEl) tEl.textContent = title;
  if (mEl) mEl.textContent = metaText;
}

if (_urlPs5Mode) {
  setTimeout(() => {
    if (activeTabIdx !== 0) {
      const t0 = document.querySelectorAll('.tab-btn')[0];
      if (t0) switchTab(0, t0);
    }
    setCtrlMode('cart');
    updatePs5Cockpit(true, uiLang === 'en' ? 'PS5 Cockpit Ready' : 'PS5 驾驶舱模式', uiLang === 'en' ? 'Waiting for controller...' : '等待连接手柄...', [0, 125, 255]);
    if (!ps5CockpitBannerShown) {
      ps5CockpitBannerShown = true;
      showToast(uiLang === 'en' ? '🎮 PS5 Cockpit Mode activated' : '🎮 已自动进入 PS5 手柄驾驶舱模式', 'ok', 3000);
    }
  }, 150);
}

function pollGamepad(now) {
  // Single-source arbitration: native backend DualSense HID takes full priority (zero double-input!)
  const nativePs5 = latestState && latestState.ps5_native && latestState.ps5_native.connected ? latestState.ps5_native : null;
  if (nativePs5) {
    if (!lastNativePs5Conn) {
      lastNativePs5Conn = true;
      lastGpSig = '';
      if (activeTabIdx !== 0) {
        const t0 = document.querySelectorAll('.tab-btn')[0];
        if (t0) switchTab(0, t0);
      }
      setCtrlMode('cart');
      const trLabel = nativePs5.transport === 'usb' ? 'USB' : 'BT';
      showToast(
        uiLang === 'en' ? `🎮 DualSense Native Connected (${trLabel})` : `🎮 PS5 手柄原生已接管 (${trLabel} 直连)`,
        'ok', 2800
      );
    }
    if (typeof nativePs5.speed_idx === 'number' && nativePs5.speed_idx !== contSpeedIdx && nativePs5.speed_idx >= 0 && nativePs5.speed_idx < CONT_SPEEDS.length) {
      contSpeedIdx = nativePs5.speed_idx;
      const spdBtn = document.getElementById('spdToggleBtn');
      if (spdBtn) spdBtn.textContent = CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh;
    }
    if (nativePs5.cam_held && Array.isArray(nativePs5.cam_orbit)) {
      const cDt = lastNativeCamMs > 0 ? Math.min(0.06, Math.max(0.01, (now - lastNativeCamMs) / 1000)) : 0.016;
      lastNativeCamMs = now;
      camYaw -= Number(nativePs5.cam_orbit[0] || 0) * 2.2 * cDt;
      camPitch = Math.max(-0.45, Math.min(1.48, camPitch + Number(nativePs5.cam_orbit[1] || 0) * 1.6 * cDt));
      camDist = Math.max(180, Math.min(1200, camDist + Number(nativePs5.cam_orbit[2] || 0) * 280 * cDt));
    } else {
      lastNativeCamMs = now;
    }
    const modeTag = nativePs5.transport === 'usb' ? 'NATIVE-USB' : 'NATIVE-BT';
    const norm = {
      lx: Number(nativePs5.lx || 0), ly: Number(nativePs5.ly || 0),
      rx: Number(nativePs5.rx || 0), ry: Number(nativePs5.ry || 0),
      l2: Number(nativePs5.l2 || 0), r2: Number(nativePs5.r2 || 0),
      modeTag,
    };
    const shaped = {
      lx: Math.abs(norm.lx) >= gpPrefs.deadzone ? norm.lx : 0,
      ly: Math.abs(norm.ly) >= gpPrefs.deadzone ? norm.ly : 0,
      rx: Math.abs(norm.rx) >= gpPrefs.deadzone ? norm.rx : 0,
      ry: Math.abs(norm.ry) >= gpPrefs.deadzone ? norm.ry : 0,
    };
    const fakeGp = { id: nativePs5.product || 'DualSense' };
    updatePs5Hud(fakeGp, norm, shaped, Boolean(nativePs5.fine_held), Boolean(nativePs5.cam_held), now);
    const spdLbl = (CONT_SPEEDS[contSpeedIdx] && (CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh)) || '';
    const r2Pct = Math.round(Number(nativePs5.r2_resistance || 0) * 100);
    const modeTxt = nativePs5.cam_held
      ? (uiLang === 'en' ? 'R1 Cam Orbit' : 'R1 视角')
      : (nativePs5.fine_held ? (uiLang === 'en' ? 'L1 0.3× Fine' : 'L1 精调 0.3×') : (uiLang === 'en' ? 'Drive Ready' : '直控中'));
    updatePs5Cockpit(
      true,
      `PS5 · ${nativePs5.transport === 'usb' ? 'USB' : (uiLang === 'en' ? 'Bluetooth' : '蓝牙')}`,
      `${modeTxt} · ${spdLbl} · R2 ${r2Pct}%`,
      nativePs5.lightbar_rgb || [0, 125, 255]
    );
    return;
  } else if (lastNativePs5Conn) {
    lastNativePs5Conn = false;
    lastGpSig = '';
    if (!_urlPs5Mode) updatePs5Cockpit(false, '', '', null);
    showToast(uiLang === 'en' ? '🎮 DualSense disconnected' : '🎮 PS5 手柄已断开', 'warn', 2400);
  }

  const gp = pickBestGamepad();
  if (!gp) {
    if (lastGpConnected) {
      lastGpConnected = false;
      lastGpId = '';
      Object.keys(gpPrevBtns).forEach(k => delete gpPrevBtns[k]);
    }
    updatePs5Hud(null, null, null, false, false, now);
    if (_urlPs5Mode) {
      updatePs5Cockpit(true, uiLang === 'en' ? 'PS5 Cockpit' : 'PS5 驾驶舱模式', uiLang === 'en' ? 'Press any button...' : '等待手柄/按任意键...', [0, 125, 255]);
    } else {
      updatePs5Cockpit(false, '', '', null);
    }
    return;
  }
  if (!lastGpConnected || lastGpId !== gp.id) {
    lastGpConnected = true;
    lastGpId = gp.id;
    Object.keys(gpPrevBtns).forEach(k => delete gpPrevBtns[k]);
  }

  const norm = readRawDualSenseAxes(gp);
  const dzValCfg = gpPrefs.deadzone;
  const expo = gpPrefs.expo;
  const shaped = {
    lx: shapeStickAxis(norm.lx, gpPrefs.bias[0], dzValCfg, expo),
    ly: shapeStickAxis(norm.ly, gpPrefs.bias[1], dzValCfg, expo),
    rx: shapeStickAxis(norm.rx, gpPrefs.bias[2], dzValCfg, expo),
    ry: shapeStickAxis(norm.ry, gpPrefs.bias[3], dzValCfg, expo),
  };
  const btnDown = idx => Boolean(gp.buttons && gp.buttons[idx] && gp.buttons[idx].pressed);
  const btnEdge = (idx, fn) => {
    const down = btnDown(idx);
    if (down && !gpPrevBtns[idx]) fn();
    gpPrevBtns[idx] = down;
  };
  const fineHeld = btnDown(4); // L1
  const camHeld = btnDown(5);  // R1
  const wizActive = Boolean(latestState && latestState.reset_wizard_active);

  updatePs5Hud(gp, norm, shaped, fineHeld, camHeld, now);
  const _spdLbl = (CONT_SPEEDS[contSpeedIdx] && (CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh)) || '';
  const _mTxt = camHeld ? (uiLang === 'en' ? 'R1 Cam' : 'R1 视角') : (fineHeld ? (uiLang === 'en' ? 'L1 0.3×' : 'L1 精调') : (uiLang === 'en' ? 'Browser' : '浏览器模式'));
  const _rgb = camHeld ? [90, 90, 255] : (fineHeld ? [255, 140, 0] : [0, 200, 100]);
  updatePs5Cockpit(true, 'PS5 · Web', `${_mTxt} · ${_spdLbl}`, _rgb);

  // Circle (1): Emergency stop ALWAYS stays live even during reset wizard
  btnEdge(1, () => {
    triggerEstop();
    triggerGpRumble(gp, 160, 1.0, 0.95);
    showToast(uiLang === 'en' ? '🛑 PS5 E-STOP: Torque OFF' : '🛑 PS5 急停已触发（已卸力）', 'err', 2600);
  });

  if (wizActive) return;

  btnEdge(0, () => {
    teachRecord();
    triggerGpRumble(gp, 55, 0.40, 0.20);
  });
  btnEdge(2, () => {
    const curP = latestState ? Number(latestState.cart_pitch || 135) : 135;
    const nextP = Math.abs(curP - 180) < 18 ? 135 : (Math.abs(curP - 135) < 18 ? 90 : 180);
    lockOrientation(nextP);
    triggerGpRumble(gp, 50, 0.32, 0.16);
    showToast(uiLang === 'en' ? `Tool pitch → ${nextP}°` : `爪子朝向 → ${nextP}°`, 'info', 1600);
  });
  btnEdge(3, () => {
    applyPreset('ready');
    triggerGpRumble(gp, 55, 0.35, 0.18);
  });
  btnEdge(14, () => {
    if (contSpeedIdx > 0) {
      contSpeedIdx -= 1;
      const spdBtn = document.getElementById('spdToggleBtn');
      if (spdBtn) spdBtn.textContent = CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh;
      triggerGpRumble(gp, 45, 0.26, 0.12);
      showToast(CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh, 'info', 1200);
    }
  });
  btnEdge(15, () => {
    if (contSpeedIdx < CONT_SPEEDS.length - 1) {
      contSpeedIdx += 1;
      const spdBtn = document.getElementById('spdToggleBtn');
      if (spdBtn) spdBtn.textContent = CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh;
      triggerGpRumble(gp, 45, 0.36, 0.20);
      showToast(CONT_SPEEDS[contSpeedIdx].label[uiLang] || CONT_SPEEDS[contSpeedIdx].label.zh, 'info', 1200);
    }
  });
  // Options (9): Safe torque RE-ENABLE only (never drops torque accidentally while elevated)
  btnEdge(9, () => {
    if (latestState && !latestState.torque_enabled) {
      postJSON('/api/torque', { enabled: true }).then(() => {
        triggerGpRumble(gp, 75, 0.45, 0.35);
        showToast(uiLang === 'en' ? '⚡ PS5 Torque re-enabled' : '⚡ PS5 已恢复上力保持', 'ok', 2000);
      }).catch(() => {});
    }
  });
  // Create (8): Toggle Fixed Facing <-> Follow 3D Camera
  btnEdge(8, () => {
    followCamDir = !followCamDir;
    const sel = document.getElementById('facingSel');
    if (sel) sel.value = followCamDir ? 'cam' : String(Math.round(controlFacingDeg));
    updateControlModeLabels();
    persistControlPrefs();
    triggerGpRumble(gp, 45, 0.30, 0.15);
    showToast(
      followCamDir
        ? (uiLang === 'en' ? 'Direction: Follow Camera' : '摇杆方向：跟随 3D 视角')
        : (uiLang === 'en' ? `Direction: Fixed ${controlFacingDeg}°` : `摇杆方向：固定 ${controlFacingDeg}°`),
      'info',
      1800
    );
  });

  if (latestState && latestState.limit_rumble && now - lastGpRumble > 180) {
    lastGpRumble = now;
    const str = Math.max(0.2, Math.min(1.0, Number(latestState.rumble_strength || 0.45)));
    triggerGpRumble(gp, 95, Math.min(1.0, 0.22 + str * 0.72), Math.min(1.0, 0.12 + str * 0.65));
  }

  if (now - lastGpSend < 33) return;
  const gpDt = lastGpSend > 0 ? Math.min(0.08, Math.max(0.016, (now - lastGpSend) / 1000)) : 0.033;
  lastGpSend = now;

  // Hold R1: 3D Viewport Camera Orbit & Zoom (never moves the robot arm)
  if (camHeld) {
    camYaw -= shaped.rx * 2.2 * gpDt;
    camPitch = Math.max(-0.45, Math.min(1.48, camPitch + shaped.ry * 1.6 * gpDt));
    camDist = Math.max(180, Math.min(1200, camDist + shaped.ly * 280 * gpDt));
    return;
  }

  const spd = CONT_SPEEDS[contSpeedIdx];
  const scale = fineHeld ? 0.30 : 1.0;
  const cmdSrv = fineHeld ? Math.max(160, Math.round(spd.srv * 0.45)) : spd.srv;
  const fwdSign = gpPrefs.invFwd ? -1 : 1;
  const zSign = gpPrefs.invZ ? -1 : 1;

  let inFwd = 0, inLeft = 0, dzVal = 0;
  if (gpPrefs.layout === 'vertical') {
    inLeft = -shaped.lx * spd.pos * scale * gpDt;
    dzVal = (-shaped.ly * zSign) * spd.pos * scale * gpDt;
    inFwd = (-shaped.ry * fwdSign) * spd.pos * scale * gpDt;
  } else {
    inFwd = (-shaped.ly * fwdSign) * spd.pos * scale * gpDt;
    inLeft = -shaped.lx * spd.pos * scale * gpDt;
    dzVal = (-shaped.ry * zSign) * spd.pos * scale * gpDt;
  }

  const xyWorld = mapScreenXYToWorld(inFwd, inLeft);
  const d_roll = shaped.rx * spd.rot * scale * gpDt;
  const d_pitch = ((btnDown(12) ? 1 : 0) - (btnDown(13) ? 1 : 0)) * spd.rot * scale * gpDt;
  const d_grip = Math.abs(norm.l2 - norm.r2) > 0.06 ? (norm.l2 - norm.r2) * spd.grip * scale * gpDt : 0;

  if (Math.abs(xyWorld.vx) + Math.abs(xyWorld.vy) + Math.abs(dzVal) + Math.abs(d_pitch) + Math.abs(d_roll) + Math.abs(d_grip) > 1e-3) {
    wsSend({
      type: 'gamepad_delta',
      dx: xyWorld.vx,
      dy: xyWorld.vy,
      dz: dzVal,
      d_pitch,
      d_roll,
      d_grip: d_grip || null,
      speed: cmdSrv,
    });
  }
}

