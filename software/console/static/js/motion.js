// ==================== Continuous Velocity & Step Dispatch ====================

function parseCartSpec(specStr) {
  const [k, s] = specStr.split(':');
  return { key: k, dir: +s };
}

function dispatchContinuousVelocity() {
  const spd = CONT_SPEEDS[contSpeedIdx];
  const fine = (heldKeys.has('ShiftLeft') || heldKeys.has('ShiftRight')) ? 0.25 : 1.0;

  if (btnHoldSpec && btnHoldSpec.kind === 'joint') {
    const { index, dir } = btnHoldSpec;
    wsSend({ type: 'vel_joint', index, dps: dir * spd.joint * fine });
    return true;
  }

  let inFwd = 0, inLeft = 0, vz = 0, v_pitch = 0, v_roll = 0, v_grip = 0;
  const keyToPad = {
    KeyW: 'W', ArrowUp: 'W',
    KeyS: 'S', ArrowDown: 'S',
    KeyA: 'A', ArrowLeft: 'A',
    KeyD: 'D', ArrowRight: 'D',
    KeyE: 'E', KeyQ: 'Q',
  };
  for (const [kCode, padK] of Object.entries(keyToPad)) {
    if (heldKeys.has(kCode)) {
      const a = mapPadKeyToAxes(padK, spd.pos * fine);
      inFwd += a.inFwd; inLeft += a.inLeft; vz += a.vz;
    }
  }
  if (heldKeys.has('KeyZ')) v_grip += spd.grip * fine;
  if (heldKeys.has('KeyX')) v_grip -= spd.grip * fine;

  if (btnHoldSpec && btnHoldSpec.kind === 'pad') {
    const a = mapPadKeyToAxes(btnHoldSpec.pad, spd.pos * fine);
    inFwd += a.inFwd; inLeft += a.inLeft; vz += a.vz;
  }
  if (btnHoldSpec && btnHoldSpec.kind === 'cart') {
    const { key, dir } = btnHoldSpec;
    if (key === 'vx') inFwd += dir * spd.pos * fine;
    if (key === 'vy') inLeft += dir * spd.pos * fine;
    if (key === 'vz') vz += dir * spd.pos * fine;
    if (key === 'vp') v_pitch += dir * spd.rot * fine;
    if (key === 'vr') v_roll += dir * spd.rot * fine;
    if (key === 'vg') v_grip += dir * spd.grip * fine;
  }

  const { vx, vy } = mapScreenXYToWorld(inFwd, inLeft);
  if (vx || vy || vz || v_pitch || v_roll || v_grip) {
    wsSend({
      type: 'vel_cart',
      vx, vy, vz, v_pitch, v_roll, v_grip,
      speed: Math.round(spd.srv * (fine < 1 ? 0.45 : 1.0)),
    });
    return true;
  }
  return false;
}

function ensureVelHeartbeat(active) {
  if (active) {
    if (!activeVelHeartTimer) {
      activeVelHeartTimer = setInterval(() => {
        if (!dispatchContinuousVelocity()) stopAllHolds();
      }, 140);
    }
  } else {
    if (activeVelHeartTimer) { clearInterval(activeVelHeartTimer); activeVelHeartTimer = null; }
  }
}

function stopAllHolds() {
  heldKeys.clear();
  btnHoldSpec = null;
  if (zPressTimer) { clearInterval(zPressTimer); zPressTimer = null; }
  plan2DDragging = false;
  zRailDragging = false;
  zRailTargetZ = null;
  plan2DDragCmdXY = null;
  ensureVelHeartbeat(false);
  document.querySelectorAll('.holding').forEach(el => el.classList.remove('holding'));
  wsSend({ type: 'vel_cart', vx: 0, vy: 0, vz: 0, v_pitch: 0, v_roll: 0, v_grip: 0 });
}

function triggerPadStep(padKey) {
  const mm = STEP_CARTS[stepTier] || 5.0;
  const { inFwd, inLeft, vz } = mapPadKeyToAxes(padKey, mm);
  const msg = { type: 'jog_step', speed: 780 };
  const w = mapScreenXYToWorld(inFwd, inLeft);
  if (Math.abs(w.vx) > 1e-4) msg.dx = w.vx;
  if (Math.abs(w.vy) > 1e-4) msg.dy = w.vy;
  if (Math.abs(vz) > 1e-4) msg.dz = vz;
  wsSend(msg);
}

function triggerCartStep(key, dir) {
  const mm = STEP_CARTS[stepTier] || 5.0;
  const degStep = STEP_ANGLES[stepTier] || 5.0;
  const msg = { type: 'jog_step', speed: 780 };
  if (key === 'vx' || key === 'vy') {
    const w = mapScreenXYToWorld(key === 'vx' ? dir * mm : 0, key === 'vy' ? dir * mm : 0);
    if (Math.abs(w.vx) > 1e-4) msg.dx = w.vx;
    if (Math.abs(w.vy) > 1e-4) msg.dy = w.vy;
  }
  if (key === 'vz') msg.dz = dir * mm;
  if (key === 'vp') msg.d_pitch = dir * degStep;
  if (key === 'vr') msg.d_roll = dir * degStep;
  if (key === 'vg') msg.d_grip = dir * Math.max(4.0, mm * 2.0);
  wsSend(msg);
}

function triggerJointStep(index, dir, customStep = null) {
  if (!latestState) return;
  const degStep = customStep !== null ? customStep : (STEP_ANGLES[stepTier] || 5.0);
  const base = (latestState.goal_angles && latestState.goal_angles[index] !== undefined)
    ? Number(latestState.goal_angles[index])
    : Number(document.getElementById(`s${index}`).value || 0);
  const sl = document.getElementById(`s${index}`);
  const lo = sl ? Number(sl.min) : -150;
  const hi = sl ? Number(sl.max) : 150;
  const target = Math.max(lo, Math.min(hi, +(base + dir * degStep).toFixed(2)));
  sliderHoldUntil[index] = performance.now() + 1200;
  if (sl) sl.value = target;
  const vEl = document.getElementById(`v${index}`);
  if (vEl) vEl.textContent = target.toFixed(1) + '°';
  wsSend({ type: 'joint', index, angle: target, speed: 450 });
}

// Bind semantic WASD/QE Pad buttons
document.querySelectorAll('[data-pad]').forEach(el => {
  const pad = el.dataset.pad;
  el.addEventListener('pointerdown', e => {
    e.preventDefault();
    if (stepTier === 0) {
      el.classList.add('holding');
      btnHoldSpec = { kind: 'pad', pad };
      ensureVelHeartbeat(dispatchContinuousVelocity());
    } else {
      triggerPadStep(pad);
    }
  });
  const endHold = () => {
    if (btnHoldSpec && btnHoldSpec.kind === 'pad') {
      btnHoldSpec = null;
      el.classList.remove('holding');
      if (!dispatchContinuousVelocity()) {
        ensureVelHeartbeat(false);
        wsSend({ type: 'vel_cart', vx: 0, vy: 0, vz: 0, v_pitch: 0, v_roll: 0, v_grip: 0 });
      }
    }
  };
  el.addEventListener('pointerup', endHold);
  el.addEventListener('pointercancel', endHold);
  el.addEventListener('pointerleave', endHold);
});

// Bind all Cart buttons (Orientation stepper + Gripper open/close)
document.querySelectorAll('[data-cart]').forEach(el => {
  const { key, dir } = parseCartSpec(el.dataset.cart);
  el.addEventListener('pointerdown', e => {
    e.preventDefault();
    if (stepTier === 0) {
      el.classList.add('holding');
      btnHoldSpec = { kind: 'cart', key, dir };
      ensureVelHeartbeat(dispatchContinuousVelocity());
    } else {
      triggerCartStep(key, dir);
    }
  });
  const endHold = () => {
    if (btnHoldSpec && btnHoldSpec.kind === 'cart') {
      btnHoldSpec = null;
      el.classList.remove('holding');
      if (!dispatchContinuousVelocity()) {
        ensureVelHeartbeat(false);
        wsSend({ type: 'vel_cart', vx: 0, vy: 0, vz: 0, v_pitch: 0, v_roll: 0, v_grip: 0 });
      }
    }
  };
  el.addEventListener('pointerup', endHold);
  el.addEventListener('pointercancel', endHold);
  el.addEventListener('pointerleave', endHold);
});

// Bind all Joint +/- buttons
document.querySelectorAll('[data-joint]').forEach(el => {
  const [iStr, dStr] = el.dataset.joint.split(':');
  const index = +iStr, dir = +dStr;
  let holdStartedAt = 0;
  el.addEventListener('pointerdown', e => {
    e.preventDefault();
    if (stepTier === 0) {
      holdStartedAt = performance.now();
      el.classList.add('holding');
      btnHoldSpec = { kind: 'joint', index, dir };
      ensureVelHeartbeat(dispatchContinuousVelocity());
    } else {
      triggerJointStep(index, dir);
    }
  });
  const endHold = () => {
    if (btnHoldSpec && btnHoldSpec.kind === 'joint') {
      const elapsed = performance.now() - holdStartedAt;
      btnHoldSpec = null;
      el.classList.remove('holding');
      ensureVelHeartbeat(false);
      wsSend({ type: 'vel_joint', index: -1, dps: 0 });
      if (stepTier === 0 && elapsed < 180) {
        triggerJointStep(index, dir, 2.0);
      }
    }
  };
  el.addEventListener('pointerup', endHold);
  el.addEventListener('pointercancel', endHold);
  el.addEventListener('pointerleave', endHold);
});

// Silent Background Keyboard Shortcuts (WASD/QE + Arrow keys + Grip Z/X)
const KB_PAD_MAP = {
  KeyW: 'W', ArrowUp: 'W',
  KeyS: 'S', ArrowDown: 'S',
  KeyA: 'A', ArrowLeft: 'A',
  KeyD: 'D', ArrowRight: 'D',
  KeyE: 'E', KeyQ: 'Q',
};
const KB_CART_MAP = {
  KeyZ: ['vg', 1], KeyX: ['vg', -1],
};
function isTypingFocus() {
  const el = document.activeElement;
  return el && ['INPUT', 'TEXTAREA', 'SELECT'].includes(el.tagName);
}
function syncKeyVisuals() {
  const padActive = new Set();
  for (const [kCode, p] of Object.entries(KB_PAD_MAP)) {
    if (heldKeys.has(kCode)) padActive.add(p);
  }
  document.querySelectorAll('[data-key]').forEach(el => {
    const k = el.dataset.key;
    const p = el.dataset.pad;
    el.classList.toggle('holding', heldKeys.has(k) || (p && padActive.has(p)));
  });
}
window.addEventListener('keydown', e => {
  if (isTypingFocus()) return;
  if (e.code === 'Space') { e.preventDefault(); triggerEstop(); return; }
  const presetHotkeys = { Digit1: 'ready', Digit2: 'grab', Digit3: 'pen_ready', Digit4: 'fold', Digit5: 'home' };
  if (!e.repeat && presetHotkeys[e.code]) { e.preventDefault(); applyPreset(presetHotkeys[e.code]); return; }
  if (e.code === 'ShiftLeft' || e.code === 'ShiftRight') {
    heldKeys.add(e.code);
    if (heldKeys.size > 1) dispatchContinuousVelocity();
    return;
  }
  const padK = KB_PAD_MAP[e.code];
  if (padK) {
    e.preventDefault();
    if (stepTier === 0) {
      if (!heldKeys.has(e.code)) {
        heldKeys.add(e.code);
        syncKeyVisuals();
        ensureVelHeartbeat(dispatchContinuousVelocity());
      }
    } else if (!e.repeat) {
      triggerPadStep(padK);
    }
    return;
  }
  const mapped = KB_CART_MAP[e.code];
  if (mapped) {
    e.preventDefault();
    if (stepTier === 0) {
      if (!heldKeys.has(e.code)) {
        heldKeys.add(e.code);
        syncKeyVisuals();
        ensureVelHeartbeat(dispatchContinuousVelocity());
      }
    } else if (!e.repeat) {
      triggerCartStep(mapped[0], mapped[1]);
    }
  }
});
window.addEventListener('keyup', e => {
  if (heldKeys.delete(e.code)) {
    syncKeyVisuals();
    if (!dispatchContinuousVelocity()) {
      ensureVelHeartbeat(false);
      wsSend({ type: 'vel_cart', vx: 0, vy: 0, vz: 0, v_pitch: 0, v_roll: 0, v_grip: 0 });
    }
  }
});
window.addEventListener('blur', stopAllHolds);

