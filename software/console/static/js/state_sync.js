// ==================== Dirty-Checked & Tab-Aware State Sync ====================

function updateTelemetryDOM(st) {
  ensureTelRows();
  const tels = st.telemetry || [];
  const isHw = st.mode === 'hardware';
  for (let i = 0; i < 7; i++) {
    const t = tels[i];
    if (!t) continue;
    document.getElementById(`telTr${i}`).style.opacity = t.online ? '1' : '0.45';
    const stEl = document.getElementById(`telStat${i}`);
    stEl.textContent = t.online ? tr('online') : tr('offline');
    stEl.style.color = t.online ? 'var(--ok)' : 'var(--accent)';
    document.getElementById(`telDeg${i}`).textContent = `${t.deg}°`;
    const tmpEl = document.getElementById(`telTemp${i}`);
    tmpEl.textContent = `${t.temp_c}°C`;
    tmpEl.style.color = t.temp_c >= 62 ? 'var(--accent)' : 'var(--ink)';
    document.getElementById(`telLoad${i}`).textContent = `${t.load_pct}%`;
    document.getElementById(`telVolt${i}`).textContent = `${t.voltage_v}V`;
    const jb = document.getElementById(`telJogBtn${i}`);
    const zb = document.getElementById(`telZeroBtn${i}`);
    if (jb) { jb.disabled = !(isHw && t.online); jb.textContent = tr('testJogBtn'); }
    if (zb) { zb.disabled = !(isHw && t.online); zb.textContent = tr('setZeroBtn'); }
  }
}

function applyState(st) {
  // Preserve cached fields across slim WS delta updates
  if (st.config === undefined && latestState) st.config = latestState.config;
  if (st.recordings === undefined && latestState) st.recordings = latestState.recordings;
  if (st.plotter_preview !== undefined) {
    const sig = JSON.stringify(st.plotter_preview);
    if (sig !== cachedPreviewSig) { cachedPreviewSig = sig; dynLinesDirty = true; }
  } else if (latestState) {
    st.plotter_preview = latestState.plotter_preview;
  }
  if (st.ink_strokes !== undefined) {
    const nPts = st.ink_strokes.reduce((a, s) => a + s.length, 0);
    const sig = `${st.ink_strokes.length}:${nPts}`;
    if (sig !== cachedInkSig) { cachedInkSig = sig; dynLinesDirty = true; }
  } else if (latestState) {
    st.ink_strokes = latestState.ink_strokes;
  }

  latestState = st;

  if (st.port && st.port !== lastSyncedPort) {
    const sel = document.getElementById('portSelect');
    if (sel) {
      if (![...sel.options].some(o => o.value === st.port)) {
        const opt = document.createElement('option');
        opt.value = st.port;
        opt.textContent = `${st.port} (HW)`;
        sel.appendChild(opt);
      }
      sel.value = st.port;
    }
    lastSyncedPort = st.port;
  }
  updateConnectBtnLabel();

  const dot = document.getElementById('modeDot');
  const mText = document.getElementById('modeText');
  if (!st.torque_enabled) {
    dot.className = 'dot off';
    mText.textContent = uiLang === 'en'
      ? (st.mode === 'hardware' ? 'HW Limp' : 'Sim Limp')
      : (st.mode === 'hardware' ? '真机已卸力' : '仿真已卸力');
  } else if (st.mode === 'hardware') {
    dot.className = 'dot hw';
    mText.textContent = `${uiLang === 'en' ? 'HW Online' : '真机在线'} (${st.port.split('/').pop()})`;
  } else {
    dot.className = 'dot sim';
    mText.textContent = uiLang === 'en' ? 'Virtual Sim' : '虚拟仿真';
  }

  document.getElementById('statusMsg').textContent = trStatusMsg(st.status_msg || '');

  const aSig = (st.alerts || []).join('  |  ');
  if (aSig !== lastAlertSig) {
    lastAlertSig = aSig;
    const ab = document.getElementById('alertBanner');
    ab.style.display = aSig ? 'block' : 'none';
    ab.textContent = aSig;
  }

  document.getElementById('btnToolGrip').classList.toggle('active', st.tool === 'gripper');
  document.getElementById('btnToolPen').classList.toggle('active', st.tool === 'pen');

  const bt = document.getElementById('btnTorque');
  bt.textContent = st.torque_enabled ? tr('torqueOn') : tr('torqueOff');
  bt.classList.toggle('active', !st.torque_enabled);

  const wizOn = Boolean(st.reset_wizard_active);
  const bWiz = document.getElementById('btnStraightenReset');
  if (bWiz) {
    bWiz.classList.toggle('active', wizOn);
    bWiz.textContent = wizOn ? tr('resetStraightBtnActive') : tr('resetStraightBtn');
  }
  const wizBar = document.getElementById('resetWizardBar');
  if (wizBar) wizBar.style.display = wizOn ? 'flex' : 'none';
  const wizMsg = document.getElementById('resetWizardMsg');
  if (wizMsg) wizMsg.textContent = tr('resetWizardText');

  const tip = st.fk.tip_xyz;
  document.getElementById('tipLine').textContent = uiLang === 'en'
    ? `X ${tip[0].toFixed(1)} · Y ${tip[1].toFixed(1)} · Z ${tip[2].toFixed(1)} mm  |  Pitch ${st.cart_pitch.toFixed(1)}° · Roll ${st.cart_roll.toFixed(1)}°`
    : `X ${tip[0].toFixed(1)} · Y ${tip[1].toFixed(1)} · Z ${tip[2].toFixed(1)} mm  |  倾角 ${st.cart_pitch.toFixed(1)}° · 旋转 ${st.cart_roll.toFixed(1)}°`;
  const p2Coord = document.getElementById('plan2DCoord');
  if (p2Coord) p2Coord.textContent = `X ${Math.round(tip[0])} · Y ${Math.round(tip[1])} · Z ${Math.round(tip[2])}`;
  const phys = st.physics || { enabled: false, held_mass_g: 0, held_label: null, blocks: [] };
  if (phys.enabled !== cachedPhysEnabled) { cachedPhysEnabled = phys.enabled; dynLinesDirty = true; }
  const heldTag = (phys.enabled && phys.held_mass_g > 0)
    ? `  |  ${uiLang === 'en' ? 'Payload' : '载荷'} +${Math.round(phys.held_mass_g)}g`
    : '';
  const tqEl = document.getElementById('torqueLine');
  tqEl.textContent = uiLang === 'en'
    ? `J2 Load ${st.j2_torque_kgcm.toFixed(1)} / 30 kg·cm  |  Gripper ${Math.round(st.gripper_pct)}%${heldTag}`
    : `J2 负载 ${st.j2_torque_kgcm.toFixed(1)} / 30 kg·cm  |  夹爪 ${Math.round(st.gripper_pct)}%${heldTag}`;
  tqEl.className = st.j2_torque_kgcm > 15 ? 'sub warn' : 'sub';

  // Orientation badges & active preset pill
  document.getElementById('pitchBadge').textContent = `${uiLang === 'en' ? 'Pitch' : '倾角'} ${Math.round(st.cart_pitch)}°`;
  document.getElementById('rollBadge').textContent = `${uiLang === 'en' ? 'Roll' : '旋转'} ${Math.round(st.cart_roll)}°`;
  document.getElementById('oriBtn180').classList.toggle('active', Math.abs(st.cart_pitch - 180) < 6);
  document.getElementById('oriBtn135').classList.toggle('active', Math.abs(st.cart_pitch - 135) < 6);
  document.getElementById('oriBtn90').classList.toggle('active', Math.abs(st.cart_pitch - 90) < 6);

  // Gripper slider, safety readout, and independent 2-point calibration panel sync
  const gp = Math.round(st.gripper_pct);
  document.getElementById('gripPctLabel').textContent = st.tool === 'pen' ? tr('gripPenMounted') : `${gp}%`;
  if (!draggingGripSlider) gripSlider.value = gp;

  const gCal = st.gripper_cal || { active: false };
  const gCalBox = document.getElementById('gripCalBox');
  const gCalBtn = document.getElementById('btnGripCalToggle');
  if (gCalBox) gCalBox.style.display = gCal.active ? 'flex' : 'none';
  if (gCalBtn) {
    gCalBtn.classList.toggle('active', Boolean(gCal.active));
    gCalBtn.textContent = gCal.active ? tr('gripCalDone') : tr('gripCalBtn');
  }
  const j7Tel = (st.telemetry && st.telemetry[6]) ? st.telemetry[6] : { load_pct: 0, current_ma: 0, pos_ticks: 2048 };
  const gMeta = document.getElementById('gripSafetyMeta');
  if (gMeta) {
    const gTqPct = Math.round(((st.config && st.config.gripper_max_torque) || 220) / 10);
    const j7Load = Number(j7Tel.load_pct || 0).toFixed(1);
    const j7Curr = Math.round(Number(j7Tel.current_ma || 0));
    if (st.gripper_force_stopped) {
      gMeta.className = 'grip-safety-meta mono force-stopped';
      gMeta.textContent = uiLang === 'en'
        ? `Force soft-stop · TQ cap ${gTqPct}% · Load ${j7Load}% · ${j7Curr}mA`
        : `力反馈软停 · 限扭 ${gTqPct}% · 负载 ${j7Load}% · ${j7Curr}mA`;
    } else {
      gMeta.className = 'grip-safety-meta mono';
      gMeta.textContent = uiLang === 'en'
        ? `TQ cap ${gTqPct}% · Load ${j7Load}% · ${j7Curr}mA`
        : `限扭 ${gTqPct}% · 实时负载 ${j7Load}% · ${j7Curr}mA`;
    }
  }
  if (gCal.active) {
    const liveEl = document.getElementById('gripCalLive');
    if (liveEl) liveEl.textContent = `#${j7Tel.pos_ticks ?? 2048}`;
    const mOpen = document.getElementById('btnGripMarkOpen');
    const mClose = document.getElementById('btnGripMarkClose');
    if (mOpen) {
      mOpen.textContent = gCal.open_ticks != null
        ? (uiLang === 'en' ? `① Open 100% (#${gCal.open_ticks}) ✓` : `① 已记张开 100% (#${gCal.open_ticks})`)
        : (uiLang === 'en' ? '① Mark Open 100%' : '① 设为最大张开 100%');
    }
    if (mClose) {
      mClose.textContent = gCal.close_ticks != null
        ? (uiLang === 'en' ? `② Close 0% (#${gCal.close_ticks}) ✓` : `② 已记闭合 0% (#${gCal.close_ticks})`)
        : (uiLang === 'en' ? '② Mark Close 0%' : '② 设为安全闭合 0%');
    }
  }

  // Physics readout & desk contact force HUD (dirty checked)
  const dc = phys.desk_contact || {};
  const dcKey = dc.active ? `1:${dc.part}:${Number(dc.normal_force_n||0).toFixed(1)}:${Number(dc.friction_force_n||0).toFixed(1)}` : '0';
  const pSig = `${uiLang}:${st.mode}:${phys.enabled}:${(phys.blocks||[]).length}:${phys.held_label||''}:${dcKey}`;
  if (pSig !== lastPhysSig) {
    lastPhysSig = pSig;
    const ptBtn = document.getElementById('btnPhysToggle');
    const pRead = document.getElementById('physReadout');
    const cLine = document.getElementById('contactLine');
    const dfVal = document.getElementById('deskForceVal');
    const dfFill = document.getElementById('deskForceFill');
    const nBlk = (phys.blocks || []).length;
    if (st.mode === 'hardware') {
      ptBtn.textContent = tr('physHw');
      ptBtn.classList.remove('active');
      pRead.textContent = uiLang === 'en' ? 'HW live sync (physics sandbox paused)' : '真机同步中（物理沙盒自动停用）';
      if (cLine) { cLine.textContent = uiLang === 'en' ? 'Desk Contact: HW Mode (bypassed)' : '桌面接触: 真机模式（实体桌面检测已旁路）'; cLine.classList.remove('warn'); }
      if (dfVal) dfVal.textContent = uiLang === 'en' ? '0.0 N · HW' : '0.0 N · 真机';
      if (dfFill) dfFill.style.width = '0%';
    } else if (phys.enabled) {
      ptBtn.textContent = tr('physOn');
      ptBtn.classList.add('active');
      if (uiLang === 'en') {
        pRead.textContent = phys.held_label
          ? `Scene: ${nBlk} blocks · Held: ${trBlockLabel(phys.held_label)}`
          : `Scene: ${nBlk} blocks · Free`;
      } else {
        pRead.textContent = phys.held_label
          ? `场景 ${nBlk} 块 · 已抓: ${phys.held_label}`
          : `场景 ${nBlk} 个配重块 · 未抓取`;
      }
      if (dc.active) {
        const fn = Number(dc.normal_force_n || 0);
        const ff = Number(dc.friction_force_n || 0);
        const pct = Math.min(100, (fn / 35.0) * 100);
        if (cLine) {
          cLine.textContent = uiLang === 'en'
            ? `Desk Block (${dc.part || 'tip'}): Normal ${fn.toFixed(1)} N · Friction ${ff.toFixed(1)} N`
            : `桌面阻挡 (${dc.part || 'tip'}): 法向阻力 ${fn.toFixed(1)} N · 摩擦 ${ff.toFixed(1)} N`;
          cLine.classList.add('warn');
        }
        if (dfVal) dfVal.textContent = uiLang === 'en' ? `${fn.toFixed(1)} N · Fric ${ff.toFixed(1)} N` : `${fn.toFixed(1)} N · 摩擦 ${ff.toFixed(1)} N`;
        const zHint = document.getElementById('zRailHint');
        if (zHint) zHint.textContent = uiLang === 'en' ? `Push ${fn.toFixed(1)} N` : `压桌 ${fn.toFixed(1)} N`;
        if (dfFill) {
          dfFill.style.width = `${pct.toFixed(1)}%`;
          dfFill.style.background = fn > 20 ? '#dc2626' : '#e84c1e';
        }
      } else {
        if (cLine) { cLine.textContent = uiLang === 'en' ? 'Desk Contact: Clear · Free Space' : '桌面接触: 悬空 · Z 净空'; cLine.classList.remove('warn'); }
        if (dfVal) dfVal.textContent = uiLang === 'en' ? '0.0 N · Clear' : '0.0 N · 未接触';
        const zHint = document.getElementById('zRailHint');
        if (zHint) zHint.textContent = uiLang === 'en' ? '0mm=Desk' : '0mm=桌面';
        if (dfFill) dfFill.style.width = '0%';
      }
    } else {
      ptBtn.textContent = tr('physOff');
      ptBtn.classList.remove('active');
      pRead.textContent = uiLang === 'en' ? 'Physics OFF (kinematics only)' : '物理引擎已关闭（纯运动学预览）';
      if (cLine) { cLine.textContent = uiLang === 'en' ? 'Desk Contact: Physics OFF' : '桌面接触: 物理已关闭'; cLine.classList.remove('warn'); }
      if (dfVal) dfVal.textContent = uiLang === 'en' ? '0.0 N · Disabled' : '0.0 N · 已停用';
      const zHint = document.getElementById('zRailHint');
      if (zHint) zHint.textContent = uiLang === 'en' ? 'Phys OFF' : '物理已关';
      if (dfFill) dfFill.style.width = '0%';
    }
  }

  // Always update persistent bottom 7-servo telemetry dock & dynamic router HUD across all tabs
  updateServoDock(st);
  updateDynamicHUD(st);
  updateDirCheckPanel(st);

  // Only update visible tab DOMs!
  if (activeTabIdx === 0 && ctrlMode === 'joint') {
    syncJointRows(st);
  }
  if (activeTabIdx === 2) {
    const pct = st.traj.total > 0 ? Math.round((st.traj.idx / st.traj.total) * 100) : 0;
    document.getElementById('trajProg').style.width = `${pct}%`;
  }
  if (activeTabIdx === 3) {
    updateTelemetryDOM(st);
  }

  if (st.recordings) {
    const rSig = `${uiLang}:${JSON.stringify(st.recordings)}`;
    if (rSig !== lastRecSig) {
      lastRecSig = rSig;
      document.getElementById('recCount').textContent = st.recordings.length;
      document.getElementById('recList').innerHTML = st.recordings.map((r, i) => `
        <div class="list-row">
          <span><strong>${r.label}</strong> <small class="mono" style="color:var(--ink-muted)">[${r.angles.slice(0,6).map(a=>Math.round(a)).join(', ')}]</small></span>
          <button class="btn" style="padding:2px 6px;" onclick="teachDelete(${i})">${tr('delBtn')}</button>
        </div>
      `).join('') || `<div style="padding:10px;color:var(--ink-muted);font-size:11.5px;">${tr('noWp')}</div>`;
    }
  }

  if (st.config) {
    if (!configLoaded) {
      configLoaded = true;
      if (st.config.control_facing_deg !== undefined) controlFacingDeg = Number(st.config.control_facing_deg) || 0;
      if (st.config.wasd_layout === 'vertical' || st.config.wasd_layout === 'planar') wasdLayout = st.config.wasd_layout;
      if (st.config.follow_cam_dir !== undefined) followCamDir = Boolean(st.config.follow_cam_dir);
      updateControlModeLabels();
    }
    const cSig = JSON.stringify(st.config);
    if (window._lastCfgUiSig !== cSig) {
      window._lastCfgUiSig = cSig;
      document.getElementById('cfgPenLen').value = st.config.pen_protrusion_mm;
      document.getElementById('cfgPaperZ').value = st.config.paper_z_mm;
      document.getElementById('cfgMaxTq').value = st.config.max_torque;
      const gTqEl = document.getElementById('cfgGripMaxTq');
      if (gTqEl) gTqEl.value = st.config.gripper_max_torque ?? 220;
      const gLoadEl = document.getElementById('cfgGripForceLoad');
      if (gLoadEl) gLoadEl.value = st.config.gripper_force_stop_load_pct ?? 18;
      const s6El = document.getElementById('s6');
      if (s6El && st.config.servos && st.config.servos[6]) {
        s6El.min = st.config.servos[6].min_deg;
        s6El.max = st.config.servos[6].max_deg;
      }
      document.getElementById('cfgHwSafe').checked = (st.config.hw_safe_speed !== false);
      document.getElementById('calRows').innerHTML = st.config.servos.map((s, i) => `
        <div class="cal-row">
          <span>ID ${s.id}</span>
          <select id="cfgSign${i}">
            <option value="1" ${s.sign===1?'selected':''}>${tr('calNorm')}</option>
            <option value="-1" ${s.sign===-1?'selected':''}>${tr('calInv')}</option>
          </select>
          <input type="number" id="cfgOff${i}" value="${s.offset_deg}" step="0.5">
        </div>
      `).join('');
    }
  }
}

function connectWS() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onopen = () => {
    wsConnected = true;
    if (!ps5PrefsPushed) {
      ps5PrefsPushed = true;
      pushPs5PrefsToBackend();
    }
    if (wsBannerActive) {
      wsBannerActive = false;
      lastAlertSig = '';
      const ab = document.getElementById('alertBanner');
      if (ab) ab.style.display = 'none';
    }
  };
  ws.onmessage = e => {
    const msg = JSON.parse(e.data);
    if (msg && msg.type === 'notice') {
      showToast(msg.message, msg.level || 'warn');
      if (msg.message) document.getElementById('statusMsg').textContent = trStatusMsg(msg.message);
      return;
    }
    applyState(msg);
  };
  ws.onclose = () => {
    wsConnected = false;
    wsBannerActive = true;
    const ab = document.getElementById('alertBanner');
    if (ab) {
      ab.style.display = 'block';
      ab.textContent = tr('wsReconnecting');
    }
    setTimeout(connectWS, 1200);
  };
}

applyLanguage();
refreshPorts();
connectWS();
previewPlot('text', 'MK-VI');
const urlMode = new URLSearchParams(location.search).get('mode');
if (urlMode === 'plan2d' || urlMode === 'joint' || urlMode === 'cart') setCtrlMode(urlMode);
requestAnimationFrame(render3D);
