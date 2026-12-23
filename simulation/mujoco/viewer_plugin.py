"""Viewer-side Dear ImGui control panel for MK-VI V3.5 Parallel Gripper in MuJoCo Studio."""

import math
import os
import pathlib

import messages as user_messages
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui

WORKSPACE_DIR = pathlib.Path(os.path.abspath(__file__)).parent

PINION_MAX_DEG = 119.4
GAP_MAX_MM = 50.0


def _gap_to_deg(gap_mm: float) -> float:
  return max(0.0, min(PINION_MAX_DEG, math.degrees(float(gap_mm) / 24.0)))


def _deg_to_gap(deg: float) -> float:
  return max(0.0, min(GAP_MAX_MM, 24.0 * math.radians(float(deg))))


JOINT_SPECS = (
    ('J1 Base', -140.0, 140.0),
    ('J2 Shoulder', -75.0, 80.0),
    ('J3 Elbow', -92.0, 100.0),
    ('J4 Forearm Roll', -150.0, 150.0),
    ('J5 Wrist Pitch', -92.0, 100.0),
    ('J6 Wrist Roll', -150.0, 150.0),
    ('J7 Pinion (0=cls, 119=50mm)', 0.0, PINION_MAX_DEG),
)

PRESETS = (
    ('Ready', 'ready', (0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4)),
    ('Grab', 'grab_hover', (0.0, 31.4, 57.8, 0.0, 90.8, 0.0, 110.0)),
    ('Zero', 'straight', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 76.4)),
    ('Fold', 'fold', (0.0, -55.0, 98.0, 0.0, 75.0, 0.0, 24.0)),
)


class ViewerPlugin(plugin.ViewerPlugin):
  """MK-VI V3.5 Slim Parallel Control Panel: Joint sliders, IK + J6 roll, WASD/QE, Auto-Pick."""

  mode: str = 'joint'  # 'joint' | 'ik'
  targets_deg: list[float] = [0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4]
  ik_xyz_mm: list[float] = [172.0, 0.0, 95.0]
  ik_pitch_deg: float = 175.0
  ik_roll_deg: float = 0.0
  grip_deg: float = 76.4
  wasd_enabled: bool = True
  servo_speed_dps: float = 55.0
  servo_realism_pct: float = 85.0
  gripper_torque_pct: float = 22.0
  enable_blocks: bool = True
  telemetry: user_messages.ArmTelemetrySnapshot = user_messages.ArmTelemetrySnapshot()
  window_open: bool = True
  _any_slider_active: bool = False

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.ArmTelemetrySnapshot) -> None:
    self.telemetry = snapshot
    # Stay synced with Studio's built-in Control panel & 3D mocap drags when not dragging here
    if not self._any_slider_active:
      mode = getattr(snapshot, 'mode', 'joint')
      ctrl_deg = getattr(snapshot, 'ctrl_deg', ())
      ik_xyz = getattr(snapshot, 'ik_xyz_mm', ())
      if mode == 'joint' and len(ctrl_deg) == 7:
        self.targets_deg = list(ctrl_deg)
      elif mode == 'ik' and len(ik_xyz) == 3:
        self.ik_xyz_mm = list(ik_xyz)

  def _send_control(self) -> None:
    self.viewer.send_to_sim(
        user_messages.ArmControlSnapshot(
            mode=self.mode,
            targets_deg=tuple(float(v) for v in self.targets_deg),
            ik_xyz_mm=tuple(float(v) for v in self.ik_xyz_mm),
            ik_pitch_deg=float(self.ik_pitch_deg),
            ik_roll_deg=float(self.ik_roll_deg),
            grip_deg=float(self.grip_deg),
            servo_speed_dps=float(self.servo_speed_dps),
            servo_realism_pct=float(self.servo_realism_pct),
            gripper_torque_pct=float(self.gripper_torque_pct),
            enable_blocks=bool(self.enable_blocks),
        )
    )

  def _poll_wasd_ik(self) -> bool:
    if self.mode != 'ik' or not self.wasd_enabled:
      return False
    demo_phase = getattr(self.telemetry, 'demo_phase', '')
    if demo_phase and not demo_phase.startswith('Done'):
      return False
    io = imgui.GetIO()
    if getattr(io, 'WantCaptureKeyboard', False):
      return False
    dt = max(0.005, min(0.05, float(getattr(io, 'DeltaTime', 0.016))))
    step_mm = 45.0 * dt
    step_grip = 45.0 * dt
    moved = False
    x, y, z = self.ik_xyz_mm
    if imgui.IsKeyDown(imgui.Key.W):
      x += step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.S):
      x -= step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.A):
      y += step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.D):
      y -= step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.E):
      z += step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.Q):
      z -= step_mm
      moved = True
    if imgui.IsKeyDown(imgui.Key.Z):
      self.grip_deg = min(PINION_MAX_DEG, self.grip_deg + step_grip * 1.6)
      moved = True
    if imgui.IsKeyDown(imgui.Key.X):
      self.grip_deg = max(0.0, self.grip_deg - step_grip * 1.6)
      moved = True
    if moved:
      self.ik_xyz_mm = [
          max(90.0, min(270.0, x)),
          max(-180.0, min(180.0, y)),
          max(10.0, min(260.0, z)),
      ]
    return moved

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    imgui.SetNextWindowPos(imgui.Vec2(320.0, 48.0), imgui.Cond.FirstUseEver)
    imgui.SetNextWindowSize(imgui.Vec2(345.0, 520.0), imgui.Cond.FirstUseEver)
    expanded, self.window_open = imgui.Begin(
        'MK-VI V3.5 Slim Parallel###MK6StudioPanel', self.window_open
    )
    try:
      if not expanded:
        return
      t = self.telemetry
      demo_phase = getattr(t, 'demo_phase', '')
      ctrl_deg = getattr(t, 'ctrl_deg', ())
      demo_running = bool(demo_phase) and not demo_phase.startswith('Done')

      # Top mode switch + Auto Pick Demo button
      if imgui.Button('Joint Sliders' if self.mode != 'joint' else '[ Joint Sliders ]'):
        self.mode = 'joint'
        self.targets_deg = list(ctrl_deg) if len(ctrl_deg) == 7 else self.targets_deg
        self._send_control()
      imgui.SameLine()
      if imgui.Button('Cartesian IK' if self.mode != 'ik' else '[ Cartesian IK ]'):
        self.mode = 'ik'
        self.ik_xyz_mm = list(t.tcp_mm) if len(t.tcp_mm) == 3 else self.ik_xyz_mm
        self.grip_deg = float(ctrl_deg[6]) if len(ctrl_deg) == 7 else self.grip_deg
        self._send_control()

      if demo_running:
        if imgui.Button('Stop Demo'):
          self.viewer.send_to_sim(user_messages.StartDemoEvent(name='stop'))
      else:
        if imgui.Button('Auto Pick Wood Demo'):
          self.mode = 'ik'
          self.viewer.send_to_sim(user_messages.StartDemoEvent(name='pick_wood'))
      imgui.SameLine()
      if imgui.Button('Reset Scene'):
        self.mode = 'joint'
        self.targets_deg = [0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4]
        self.grip_deg = 76.4
        self.viewer.send_to_sim(user_messages.ResetBlocksEvent())

      imgui.TextUnformatted('Presets:')
      for label, name, degs in PRESETS:
        imgui.SameLine()
        if imgui.Button(label):
          self.mode = 'joint'
          self.targets_deg = list(degs)
          self.grip_deg = float(degs[6])
          self.viewer.send_to_sim(user_messages.PresetEvent(name=name))
          self._send_control()

      imgui.Separator()
      changed = False
      any_active = False

      if self.mode == 'ik':
        imgui.TextUnformatted('Drag sliders, hold WASD/QE + Z/X, or')
        imgui.TextUnformatted('double-click green ball + Ctrl+Right-Drag!')
        _, self.wasd_enabled = imgui.Checkbox('WASD/QE + Z/X Keyboard Control', self.wasd_enabled)
        if self._poll_wasd_ik():
          changed = True

        cx, vx = imgui.SliderFloat('X Reach (mm)##ikx', float(self.ik_xyz_mm[0]), 90.0, 270.0, '%.1f')
        any_active = any_active or imgui.IsItemActive()
        cy, vy = imgui.SliderFloat('Y Left/Right (mm)##iky', float(self.ik_xyz_mm[1]), -180.0, 180.0, '%.1f')
        any_active = any_active or imgui.IsItemActive()
        cz, vz = imgui.SliderFloat('Z Height (mm)##ikz', float(self.ik_xyz_mm[2]), 10.0, 260.0, '%.1f')
        any_active = any_active or imgui.IsItemActive()
        cp, vp = imgui.SliderFloat('Pitch (deg)##ikp', float(self.ik_pitch_deg), 90.0, 180.0, '%.0f')
        any_active = any_active or imgui.IsItemActive()
        cr, vr = imgui.SliderFloat('Wrist Roll J6 (deg)##ikr', float(self.ik_roll_deg), -150.0, 150.0, '%.0f')
        any_active = any_active or imgui.IsItemActive()
        if imgui.Button('Roll 0°'):
          self.ik_roll_deg = 0.0
          changed = True
        imgui.SameLine()
        if imgui.Button('Roll +90°'):
          self.ik_roll_deg = 90.0
          changed = True
        imgui.SameLine()
        if imgui.Button('Roll -90°'):
          self.ik_roll_deg = -90.0
          changed = True
        cg, vg = imgui.SliderFloat('Parallel Gap (mm)##ikg', _deg_to_gap(self.grip_deg), 0.0, GAP_MAX_MM, '%.1f')
        any_active = any_active or imgui.IsItemActive()
        if cx or cy or cz:
          self.ik_xyz_mm = [float(vx), float(vy), float(vz)]
          changed = True
        if cp:
          self.ik_pitch_deg = float(vp)
          changed = True
        if cr:
          self.ik_roll_deg = float(vr)
          changed = True
        if cg:
          self.grip_deg = _gap_to_deg(float(vg))
          changed = True

        if imgui.Button('Open 50mm'):
          self.grip_deg = _gap_to_deg(50.0)
          changed = True
        imgui.SameLine()
        if imgui.Button('Half 25mm'):
          self.grip_deg = _gap_to_deg(25.0)
          changed = True
        imgui.SameLine()
        if imgui.Button('Close 0mm'):
          self.grip_deg = 0.0
          changed = True
      else:
        imgui.TextUnformatted('Joint Targets (synced with Control tab)')
        for i, (label, lo, hi) in enumerate(JOINT_SPECS):
          c, val = imgui.SliderFloat(f'{label}##j{i}', float(self.targets_deg[i]), lo, hi, '%.1f')
          any_active = any_active or imgui.IsItemActive()
          if c:
            self.targets_deg[i] = float(val)
            changed = True

      imgui.Separator()
      spd_changed, spd_val = imgui.SliderFloat(
          'ST-3215 Speed (deg/s)', float(self.servo_speed_dps), 20.0, 150.0, '%.0f'
      )
      any_active = any_active or imgui.IsItemActive()
      if spd_changed:
        self.servo_speed_dps = float(spd_val)
        changed = True
      imgui.SetItemTooltip(
          'Trapezoidal servo speed limit (45°/s = HW safe mode, 55°/s = realistic ST-3215, 120°/s = fast).'
      )
      rl_changed, rl_val = imgui.SliderFloat(
          'ST-3215 Realism (%)', float(self.servo_realism_pct), 0.0, 100.0, '%.0f%%'
      )
      any_active = any_active or imgui.IsItemActive()
      if rl_changed:
        self.servo_realism_pct = float(rl_val)
        changed = True
      imgui.SetItemTooltip(
          'Simulates real ST-3215 serial latency/jitter, packet drops, 12-bit quantization, gear backlash, deadband wobble, stick-slip friction & 12V sag.'
      )
      if imgui.Button('0% Ideal'):
        self.servo_realism_pct = 0.0
        changed = True
      imgui.SameLine()
      if imgui.Button('85% Real ST-3215'):
        self.servo_realism_pct = 85.0
        changed = True
      imgui.SameLine()
      if imgui.Button('100% Shaky'):
        self.servo_realism_pct = 100.0
        changed = True
      tq_changed, tq_val = imgui.SliderFloat(
          'J7 Torque Cap (%)', float(self.gripper_torque_pct), 10.0, 80.0, '%.0f%%'
      )
      any_active = any_active or imgui.IsItemActive()
      if tq_changed:
        self.gripper_torque_pct = float(tq_val)
        changed = True
      imgui.SetItemTooltip(
          'Caps ST-3215 J7 gripper output torque (22% = 0.65 N·m / ~6.6 kg·cm).'
      )
      blk_changed, blk_val = imgui.Checkbox('Tabletop Blocks (35/85/180g)', bool(self.enable_blocks))
      if blk_changed:
        self.enable_blocks = bool(blk_val)
        changed = True

      self._any_slider_active = any_active
      if changed:
        self._send_control()

      imgui.Separator()
      if demo_phase:
        imgui.TextUnformatted(f'Demo: {demo_phase}')
      j2_kgcm = abs(t.j2_torque_nm) / 0.0980665
      j7_kgcm = abs(t.j7_torque_nm) / 0.0980665
      gap_mm = float(getattr(t, 'gripper_gap_mm', _deg_to_gap(self.grip_deg)))
      q7_deg = float(t.qpos_deg[6]) if len(getattr(t, 'qpos_deg', ())) == 7 else float(self.grip_deg)
      imgui.TextUnformatted(f'Parallel Gap: {gap_mm:.1f} mm  (J7: {q7_deg:.1f}°)')
      imgui.TextUnformatted(f'TCP: X {t.tcp_mm[0]:.1f}  Y {t.tcp_mm[1]:.1f}  Z {t.tcp_mm[2]:.1f} mm')
      imgui.TextUnformatted(f'J2 Torque: {t.j2_torque_nm:+.2f} N·m ({j2_kgcm:.1f} kg·cm)')
      imgui.TextUnformatted(f'J7 Torque: {t.j7_torque_nm:+.2f} N·m ({j7_kgcm:.1f} kg·cm)')
      bus_v = float(getattr(t, 'bus_voltage_v', 12.6))
      bus_d = float(getattr(t, 'bus_delay_ms', 0.0))
      bus_p = int(getattr(t, 'bus_drops', 0))
      imgui.TextUnformatted(f'Bus: {bus_v:.2f}V | Delay: {bus_d:.0f}ms | Drops: {bus_p}')
      imgui.TextUnformatted(f'Contacts: {t.ncon}   t = {t.sim_time:.2f} s')

      imgui.Separator()
      if imgui.Button('Bake to scene.xml'):
        self.viewer.send_to_sim(user_messages.BakeSceneEvent())
      imgui.SetItemTooltip(
          f'Write the assembled scene to {WORKSPACE_DIR / "scene.xml"}.'
      )
    finally:
      imgui.End()
