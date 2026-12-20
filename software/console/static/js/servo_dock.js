// Build fixed 7-row Telemetry table once
function ensureTelRows() {
  if (telRowsReady) return;
  const tbody = document.getElementById('telBody');
  let html = '';
  for (let i = 0; i < 7; i++) {
    const sid = i + 1;
    html += `<tr id="telTr${i}">
      <td>ID ${sid}</td>
      <td id="telStat${i}">-</td>
      <td class="mono" id="telDeg${i}">0.0°</td>
      <td class="mono" id="telTemp${i}">0°C</td>
      <td class="mono" id="telLoad${i}">0%</td>
      <td class="mono" id="telVolt${i}">0V</td>
      <td style="white-space:nowrap;">
        <button class="btn mini-act-btn" id="telJogBtn${i}" onclick="testJogServo(${sid})">${tr('testJogBtn')}</button>
        <button class="btn mini-act-btn" id="telZeroBtn${i}" onclick="calibrateMiddleServo(${sid})">${tr('setZeroBtn')}</button>
      </td>
    </tr>`;
  }
  tbody.innerHTML = html;
  telRowsReady = true;
}
ensureTelRows();

function ensureServoDock() {
  if (servoCardRefs) return;
  const grid = document.getElementById('servoGrid');
  if (!grid) return;
  let html = '';
  for (let i = 0; i < 7; i++) {
    html += `<div class="sv-card" id="svCard${i}">
      <div class="sv-top">
        <div class="sv-title">
          <span class="sv-dot sim" id="svDot${i}"></span>
          <span class="sv-id">ID ${i + 1}</span>
          <span class="sv-name" id="svName${i}">${(SERVO_SHORT_NAMES_I18N[uiLang] || SERVO_SHORT_NAMES_I18N.zh)[i]}</span>
        </div>
        <span class="sv-dir" id="svDir${i}">·</span>
      </div>
      <div class="sv-val">
        <span class="sv-deg" id="svDeg${i}">0.0°</span>
        <span class="sv-ticks" id="svTicks${i}">#2048</span>
      </div>
      <div class="sv-range">
        <div class="sv-zero" id="svZero${i}"></div>
        <div class="sv-goal" id="svGoal${i}"></div>
        <div class="sv-pos" id="svPos${i}"></div>
      </div>
      <div class="sv-load-track"><div class="sv-load-fill" id="svLoadFill${i}"></div></div>
      <div class="sv-foot">
        <span id="svLoadTxt${i}">负载 0%</span>
        <span id="svTempTxt${i}">28°C</span>
      </div>
    </div>`;
  }
  grid.innerHTML = html;
  servoCardRefs = [];
  for (let i = 0; i < 7; i++) {
    servoCardRefs.push({
      card: document.getElementById(`svCard${i}`),
      dot: document.getElementById(`svDot${i}`),
      dir: document.getElementById(`svDir${i}`),
      deg: document.getElementById(`svDeg${i}`),
      ticks: document.getElementById(`svTicks${i}`),
      zero: document.getElementById(`svZero${i}`),
      goal: document.getElementById(`svGoal${i}`),
      pos: document.getElementById(`svPos${i}`),
      loadFill: document.getElementById(`svLoadFill${i}`),
      loadTxt: document.getElementById(`svLoadTxt${i}`),
      tempTxt: document.getElementById(`svTempTxt${i}`),
    });
  }
}
ensureServoDock();

function toggleServoDock() {
  servoDockCollapsed = !servoDockCollapsed;
  document.getElementById('servoDock').classList.toggle('collapsed', servoDockCollapsed);
  document.getElementById('btnServoDock').textContent = servoDockCollapsed ? tr('dockShow') : tr('dockHide');
  if (!servoDockCollapsed && latestState) updateServoDock(latestState);
}

function updateServoDock(st) {
  if (!st) return;
  ensureServoDock();
  const tels = st.telemetry || [];
  let onlineCount = 0;
  let voltSum = 0;
  let voltCount = 0;
  let totalMa = 0;
  for (let i = 0; i < 7; i++) {
    const t = tels[i];
    if (t && t.online) {
      onlineCount++;
      if (t.voltage_v > 0) { voltSum += t.voltage_v; voltCount++; }
      totalMa += (t.current_ma || 0);
    }
  }
  const voltStr = voltCount > 0 ? `${(voltSum / voltCount).toFixed(1)}V` : '0.0V';
  const ampStr = `${(totalMa / 1000).toFixed(2)}A`;
  const modePrefix = uiLang === 'en'
    ? (st.mode === 'hardware' ? 'HW' : 'Sim')
    : (st.mode === 'hardware' ? '真机' : '虚拟仿真');
  const limpTag = st.torque_enabled ? '' : (uiLang === 'en' ? ' · Limp' : ' · 已卸力');
  const sumEl = document.getElementById('svDockSummary');
  if (sumEl) sumEl.textContent = `${modePrefix} ${onlineCount}/7 · ${voltStr} · ${ampStr}${limpTag}`;

  if (servoDockCollapsed || !servoCardRefs) return;

  const clampPct = v => Math.max(0, Math.min(100, v));
  const cfgServos = st.config && st.config.servos ? st.config.servos : null;

  for (let i = 0; i < 7; i++) {
    const ref = servoCardRefs[i];
    const t = tels[i];
    const online = t ? Boolean(t.online) : true;
    const deg = t ? +t.deg : (st.angles ? +st.angles[i] : 0);
    const goal = st.goal_angles ? +st.goal_angles[i] : deg;
    const ticks = t ? t.pos_ticks : 2048;
    const load = t ? Math.abs(+t.load_pct) : 0;
    const temp = t ? +t.temp_c : 0;
    const volt = t ? +t.voltage_v : 0;
    const curr = t ? +t.current_ma : 0;

    const lim = cfgServos && cfgServos[i]
      ? [+cfgServos[i].min_deg, +cfgServos[i].max_deg]
      : SERVO_DEFAULT_LIMITS[i];
    const lo = lim[0], hi = lim[1];
    const span = Math.max(1, hi - lo);
    const pct = clampPct(((deg - lo) / span) * 100);
    const goalPct = clampPct(((goal - lo) / span) * 100);
    const zeroPct = clampPct(((0 - lo) / span) * 100);

    const margin = Math.min(deg - lo, hi - deg);
    const nearLim = margin <= 5.0;
    const atLim = margin <= 1.5;
    const dGoal = goal - deg;
    const moving = Boolean(st.torque_enabled && online && Math.abs(dGoal) > 0.45);

    let cardCls = 'sv-card';
    if (!online) cardCls += ' offline';
    if (!online || temp >= 65 || load >= 75 || atLim) cardCls += ' danger';
    else if (temp >= 58 || load >= 48 || nearLim) cardCls += ' warn';
    else if (moving) cardCls += ' moving';
    ref.card.className = cardCls;

    let dotCls = 'sv-dot ';
    if (!online) dotCls += 'off';
    else if (!st.torque_enabled) dotCls += 'limp';
    else if (st.mode === 'hardware') dotCls += 'hw';
    else dotCls += 'sim';
    ref.dot.className = dotCls;

    ref.dir.textContent = moving ? (dGoal > 0 ? '▶' : '◀') : '·';
    ref.deg.textContent = `${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°`;
    ref.ticks.textContent = `#${ticks}`;

    ref.zero.style.left = `${zeroPct.toFixed(1)}%`;
    ref.pos.style.left = `${pct.toFixed(1)}%`;
    ref.pos.className = atLim ? 'sv-pos at' : (nearLim ? 'sv-pos near' : 'sv-pos');
    if (moving) {
      ref.goal.style.display = 'block';
      ref.goal.style.left = `${goalPct.toFixed(1)}%`;
    } else {
      ref.goal.style.display = 'none';
    }

    const loadW = clampPct(load);
    ref.loadFill.style.width = `${loadW.toFixed(1)}%`;
    ref.loadFill.style.background = load >= 75 ? 'var(--accent)' : (load >= 48 ? '#f59e0b' : 'var(--ok)');
    ref.loadTxt.textContent = uiLang === 'en' ? `Load ${Math.round(load)}%` : `负载 ${Math.round(load)}%`;
    ref.tempTxt.textContent = `${temp}°C`;
    ref.tempTxt.style.color = temp >= 62 ? 'var(--accent)' : 'var(--ink-muted)';
    const sName = (SERVO_SHORT_NAMES_I18N[uiLang] || SERVO_SHORT_NAMES_I18N.zh)[i];
    ref.card.title = uiLang === 'en'
      ? `ID ${i + 1} ${sName} | Limits [${lo}°, ${hi}°] | Goal ${goal.toFixed(1)}° | ${volt.toFixed(1)}V · ${curr}mA`
      : `ID ${i + 1} ${sName} | 限位 [${lo}°, ${hi}°] | 目标 ${goal.toFixed(1)}° | ${volt.toFixed(1)}V · ${curr}mA`;
  }
}

