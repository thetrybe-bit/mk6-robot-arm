"""Simulation-side MuJoCo Studio plugin for Project MK-VI V3.4 tabletop sandbox."""

import math
import os

import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

WORKSPACE_DIR = os.path.dirname(os.path.abspath(__file__))
ROBOT_MODEL_XML = os.path.join(WORKSPACE_DIR, 'mk6_v35', 'model.xml')
SCENE_XML = os.path.join(WORKSPACE_DIR, 'scene.xml')

JOINT_NAMES = (
    'j1_base',
    'j2_shoulder',
    'j3_elbow',
    'j4_forearm_roll',
    'j5_wrist_pitch',
    'j6_wrist_roll',
    'j7_gripper',
)
ACTUATOR_NAMES = (
    'act_j1_base',
    'act_j2_shoulder',
    'act_j3_elbow',
    'act_j4_forearm_roll',
    'act_j5_wrist_pitch',
    'act_j6_wrist_roll',
    'act_j7_gripper',
)

# Slim rack-and-pinion parallel gripper constants (r_p = 12.0 mm -> 2 * r_p = 24.0 mm/rad)
PINION_PITCH_R_M = 0.012
PINION_MAX_DEG = 119.4  # 2.0833 rad -> 50.0 mm parallel gap


def deg_from_gap_mm(gap_mm: float) -> float:
  return max(0.0, min(PINION_MAX_DEG, math.degrees(float(gap_mm) / (2.0 * PINION_PITCH_R_M * 1000.0))))


# Exact MK-VI presets (deg); J7 pinion: 0 deg = closed (0 mm), 119.4 deg = wide open (50 mm)
PRESETS_DEG = {
    'ready': (0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4),
    'grab_hover': (0.0, 31.4, 57.8, 0.0, 90.8, 0.0, 110.0),
    'straight': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 76.4),
    'fold': (0.0, -55.0, 98.0, 0.0, 75.0, 0.0, 24.0),
}

# Tabletop graspable blocks matching the MK-VI Console Physics Sandbox
BLOCKS = (
    ('wood_block', (0.172, 0.000, 0.012), (0.012, 0.012, 0.012), 0.035, (0.76, 0.56, 0.34, 1.0)),
    ('alu_block', (0.165, 0.055, 0.012), (0.012, 0.012, 0.012), 0.085, (0.68, 0.72, 0.77, 1.0)),
    ('steel_block', (0.165, -0.055, 0.010), (0.010, 0.010, 0.010), 0.180, (0.28, 0.31, 0.35, 1.0)),
)

ST3215_PEAK_NM = 2.94  # 30 kg·cm ≈ 2.94 N·m


class SimPlugin(plugin.SimPlugin):
  """Attaches MK-VI V3.4 to a studio workbench with IK, mocap drag, and auto-pick demo."""

  ctrl_mode: str = 'joint'  # 'joint' | 'ik'
  targets_deg: tuple[float, ...] = PRESETS_DEG['ready']
  ik_xyz_mm: tuple[float, float, float] = (172.0, 0.0, 95.0)
  ik_pitch_deg: float = 175.0
  ik_roll_deg: float = 0.0
  grip_deg: float = 76.4
  servo_speed_dps: float = 55.0
  servo_accel_dps2: float = 160.0
  servo_realism_pct: float = 85.0
  gripper_torque_pct: float = 22.0
  enable_blocks: bool = True

  spec: mujoco.MjSpec | None = None
  reset_requested: bool = False
  _ramp_active: bool = False
  _ik_mocap_dirty: bool = False
  _cmd_q: list[float] = []
  _cmd_v: list[float] = []
  _demo_arrived_at: float | None = None
  _bus_rng: np.random.Generator | None = None
  _bus_queue: list[tuple[float, float, list[float]]] = []
  _delivered_q: list[float] = []
  _next_bus_tx: float = 0.0
  _last_bus_delay_ms: float = 0.0
  _bus_drops: int = 0
  _bus_voltage_v: float = 12.6
  _base_arm_forcerange: float = 2.35

  _qpos_ids: list[int] = []
  _dof_ids: list[int] = []
  _act_ids: list[int] = []
  _jaw_l_qadr: int = -1
  _jaw_r_qadr: int = -1
  _tcp_site_id: int = -1
  _mocap_id: int = -1
  _wood_body_id: int = -1
  _j2_frc_id: int = -1
  _j7_frc_id: int = -1
  _last_tx_time: float = -1.0
  _ik_data: mujoco.MjData | None = None
  _ik_model_ref: mujoco.MjModel | None = None

  auto_start_demo: bool = True
  _auto_demo_started: bool = False
  demo_active: bool = False
  demo_stage: int = 0
  demo_stage_t0: float = 0.0
  demo_phase_label: str = ''
  _demo_block_xy: tuple[float, float] = (0.172, 0.0)
  _demo_block_z: float = 0.012

  def build_spec(self) -> mujoco.MjSpec:
    spec = mujoco.MjSpec()
    spec.modelname = 'mk6_v35_studio'
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.solmix = mujoco.mjtSolMix.mjSOLMIX_SERIES
    spec.option.fricmix = mujoco.mjtFricMix.mjFRICMIX_GEOMETRIC

    # Clean light studio viewport framing
    spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.specular = [0.15, 0.15, 0.15]
    spec.visual.global_.azimuth = 135
    spec.visual.global_.elevation = -22
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    spec.stat.center = [0.08, 0.0, 0.14]
    spec.stat.extent = 0.45

    spec.add_texture(
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.93, 0.94, 0.96],
        rgb2=[0.78, 0.81, 0.86],
        width=512,
        height=3072,
    )
    spec.add_texture(
        name='desk_grid',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.92, 0.93, 0.94],
        rgb2=[0.87, 0.89, 0.91],
        markrgb=[0.74, 0.77, 0.81],
        width=300,
        height=300,
    )
    floor_mat = spec.add_material(
        name='desk_mat', texrepeat=[8, 8], texuniform=True, reflectance=0.06
    )
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'desk_grid'

    world = spec.worldbody
    world.add_light(
        name='key_light',
        pos=[0.6, -0.5, 1.4],
        dir=[-0.35, 0.3, -1.0],
        diffuse=[0.75, 0.74, 0.72],
        specular=[0.25, 0.25, 0.25],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )
    world.add_light(
        name='fill_light',
        pos=[-0.6, 0.7, 1.0],
        dir=[0.4, -0.4, -0.8],
        diffuse=[0.32, 0.35, 0.40],
        specular=[0.05, 0.05, 0.05],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )
    world.add_geom(
        name='workbench_floor',
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[0.6, 0.6, 0.05],
        material='desk_mat',
        condim=4,
        friction=[0.9, 0.015, 0.002],
        solref=[0.005, 1.0],
    )

    # Attach standalone MK-VI V3.4 robot asset (empty prefix keeps joint names stable across reloads)
    robot_spec = mujoco.MjSpec.from_file(ROBOT_MODEL_XML)
    arm_frame = world.add_frame(name='mk6_mount', pos=[0.0, 0.0, 0.0])
    spec.attach(robot_spec, frame=arm_frame, prefix='')

    # Draggable green IK target sphere (mocap body — double-click + Ctrl+Right-Drag in Studio)
    tgt = world.add_body(
        name='ik_target',
        mocap=True,
        pos=[0.172, 0.0, 0.095],
    )
    tgt.add_geom(
        name='ik_target_vis',
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[0.011],
        contype=0,
        conaffinity=0,
        group=2,
        rgba=[0.12, 0.85, 0.45, 0.50],
    )

    # Apply live gripper torque cap to attached J7 actuator
    max_nm = max(0.25, min(2.40, ST3215_PEAK_NM * float(self.gripper_torque_pct) / 100.0))
    j7_act = spec.actuator('act_j7_gripper')
    if j7_act is not None:
      j7_act.forcelimited = True
      j7_act.forcerange = [-max_nm, max_nm]

    # Spawn 3 tabletop graspable blocks (declared AFTER robot hub body)
    if self.enable_blocks:
      for name, pos, half_size, mass_kg, rgba in BLOCKS:
        b = world.add_body(name=name, pos=list(pos))
        b.add_freejoint(name=f'{name}_free')
        b.add_geom(
            name=f'{name}_geom',
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=list(half_size),
            mass=mass_kg,
            rgba=list(rgba),
            condim=4,
            friction=[0.95, 0.02, 0.002],
            solref=[0.005, 1.0],
        )

    return spec

  def _cache_ids(self, model: mujoco.MjModel) -> None:
    self._qpos_ids = []
    self._dof_ids = []
    for n in JOINT_NAMES:
      jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
      self._qpos_ids.append(int(model.jnt_qposadr[jid]))
      self._dof_ids.append(int(model.jnt_dofadr[jid]))
    self._act_ids = [
        int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n))
        for n in ACTUATOR_NAMES
    ]
    jl_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'jaw_left_slide')
    jr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'jaw_right_slide')
    self._jaw_l_qadr = int(model.jnt_qposadr[jl_id]) if jl_id >= 0 else -1
    self._jaw_r_qadr = int(model.jnt_qposadr[jr_id]) if jr_id >= 0 else -1
    self._tcp_site_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'gripper_tcp'))
    tgt_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'ik_target')
    self._mocap_id = int(model.body_mocapid[tgt_bid]) if tgt_bid >= 0 else -1
    self._wood_body_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'wood_block'))
    self._j2_frc_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, 'sens_j2_torque'))
    self._j7_frc_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, 'sens_j7_torque'))

  def _apply_targets_to_ctrl(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    if len(self._act_ids) != 7:
      return
    for i, aid in enumerate(self._act_ids):
      if aid < 0:
        continue
      rad = math.radians(float(self.targets_deg[i]))
      lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
      data.ctrl[aid] = max(lo, min(hi, rad))

  def _apply_gripper_torque_cap(self, model: mujoco.MjModel) -> None:
    if len(self._act_ids) != 7 or self._act_ids[6] < 0:
      return
    aid = self._act_ids[6]
    max_nm = max(0.25, min(2.40, ST3215_PEAK_NM * float(self.gripper_torque_pct) / 100.0))
    model.actuator_forcerange[aid, 0] = -max_nm
    model.actuator_forcerange[aid, 1] = max_nm

  def _sync_ik_from_tcp(self, data: mujoco.MjData) -> None:
    if self._tcp_site_id < 0:
      return
    tcp = data.site_xpos[self._tcp_site_id]
    self.ik_xyz_mm = (
        round(float(tcp[0]) * 1000.0, 1),
        round(float(tcp[1]) * 1000.0, 1),
        round(float(tcp[2]) * 1000.0, 1),
    )
    if self._mocap_id >= 0:
      data.mocap_pos[self._mocap_id] = tcp.copy()

  def _slew_ctrl_trapezoid(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      des_q: list[float],
  ) -> bool:
    """Rate-limit all 7 actuator targets using a realistic ST-3215 trapezoidal accel/vel profile."""
    if len(self._act_ids) != 7 or len(des_q) != 7:
      return True
    if len(self._cmd_q) != 7 or len(self._cmd_v) != 7:
      self._cmd_q = [float(data.ctrl[aid]) for aid in self._act_ids]
      self._cmd_v = [0.0] * 7

    dt = float(model.opt.timestep)
    v_scale = max(0.75, min(1.0, float(self._bus_voltage_v) / 12.6))
    v_arm_max = math.radians(max(15.0, min(180.0, float(self.servo_speed_dps)))) * v_scale
    v_grip_max = min(v_arm_max * 2.0, math.radians(120.0) * v_scale)
    a_max = math.radians(max(40.0, min(600.0, float(self.servo_accel_dps2)))) * v_scale
    all_arrived = True

    for i, aid in enumerate(self._act_ids):
      lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
      tgt = max(lo, min(hi, float(des_q[i])))
      err = tgt - self._cmd_q[i]
      v_max = v_grip_max if i == 6 else v_arm_max

      if abs(err) < 0.0015 and abs(self._cmd_v[i]) < 0.03:
        self._cmd_q[i] = tgt
        self._cmd_v[i] = 0.0
      else:
        all_arrived = False
        v_brake = math.sqrt(max(0.0, 2.0 * a_max * abs(err)))
        v_des = math.copysign(min(v_max, v_brake), err)
        dv = max(-a_max * dt, min(a_max * dt, v_des - self._cmd_v[i]))
        self._cmd_v[i] += dv
        nxt = self._cmd_q[i] + self._cmd_v[i] * dt
        # Prevent tiny overshoot across target
        if (err > 0.0 and nxt > tgt) or (err < 0.0 and nxt < tgt):
          nxt = tgt
          self._cmd_v[i] = 0.0
        self._cmd_q[i] = max(lo, min(hi, nxt))

    # Apply realistic ST-3215 bus jitter, backlash, wobble & voltage sag to data.ctrl
    self._apply_st3215_realism(model, data, list(self._cmd_q))
    return all_arrived

  def _reset_bus_state(self, data: mujoco.MjData | None = None) -> None:
    self._bus_rng = np.random.default_rng(42)
    self._bus_queue = []
    self._delivered_q = (
        [float(data.ctrl[aid]) for aid in self._act_ids]
        if (data is not None and len(self._act_ids) == 7)
        else []
    )
    self._next_bus_tx = float(data.time) if data is not None else 0.0
    self._last_bus_delay_ms = 0.0
    self._bus_drops = 0
    self._bus_voltage_v = 12.6

  def _apply_stribeck_friction(self, data: mujoco.MjData, r: float) -> None:
    if len(self._dof_ids) != 7:
      return
    for dof in self._dof_ids:
      data.qfrc_applied[dof] = 0.0
    if r <= 1e-4:
      return
    for i in range(6):
      dof = self._dof_ids[i]
      v = float(data.qvel[dof])
      f_stiction = (0.075 if i < 5 else 0.035) * r
      stribeck = math.exp(-((v / 0.065) ** 2))
      data.qfrc_applied[dof] = -f_stiction * stribeck * math.tanh(v / 0.015)

  def _update_bus_voltage(self, model: mujoco.MjModel, data: mujoco.MjData, r: float) -> None:
    now = float(data.time)
    if r <= 1e-4:
      self._bus_voltage_v = 12.6
      v_scale = 1.0
    else:
      load_nm = sum(abs(float(data.actuator_force[aid])) for aid in self._act_ids)
      v_sag = r * (0.22 * load_nm + 0.08 * math.sin(now * 19.0))
      self._bus_voltage_v = round(max(10.6, min(12.6, 12.6 - v_sag)), 2)
      v_scale = self._bus_voltage_v / 12.6
    for i in range(6):
      aid = self._act_ids[i]
      lim = self._base_arm_forcerange * v_scale
      model.actuator_forcerange[aid, 0] = -lim
      model.actuator_forcerange[aid, 1] = lim
    j7_aid = self._act_ids[6]
    j7_lim = max(0.25, min(2.40, ST3215_PEAK_NM * float(self.gripper_torque_pct) / 100.0)) * v_scale
    model.actuator_forcerange[j7_aid, 0] = -j7_lim
    model.actuator_forcerange[j7_aid, 1] = j7_lim

  def _apply_st3215_realism(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      raw_cmd_q: list[float],
  ) -> None:
    if len(self._act_ids) != 7 or len(self._qpos_ids) != 7:
      return
    r = max(0.0, min(1.0, float(self.servo_realism_pct) / 100.0))
    now = float(data.time)

    # 1) 12V voltage sag & Stribeck stick-slip friction
    self._update_bus_voltage(model, data, r)
    self._apply_stribeck_friction(data, r)

    if r <= 1e-4:
      self._last_bus_delay_ms = 0.0
      self._bus_queue = []
      self._delivered_q = list(raw_cmd_q)
      for i, aid in enumerate(self._act_ids):
        lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
        data.ctrl[aid] = max(lo, min(hi, float(raw_cmd_q[i])))
      return

    # 2) Discrete 50 Hz serial bus with random latency, hiccups, packet drops & 12-bit quantization
    if self._bus_rng is None:
      self._bus_rng = np.random.default_rng(42)
    if len(self._delivered_q) != 7:
      self._delivered_q = list(raw_cmd_q)
    if now < self._next_bus_tx - 1.0:
      self._next_bus_tx = now
      self._bus_queue = []

    if now >= self._next_bus_tx:
      self._next_bus_tx = now + 0.020
      tick_rad = (2.0 * math.pi) / 4096.0
      q_quant = [round(float(q) / tick_rad) * tick_rad for q in raw_cmd_q]
      if float(self._bus_rng.random()) < 0.09 * r:
        self._bus_drops += 1
      else:
        delay = (0.012 + float(self._bus_rng.uniform(0.0, 0.038))) * r
        if float(self._bus_rng.random()) < 0.05 * r:
          delay += 0.055 * r
        self._bus_queue.append((now + delay, delay * 1000.0, q_quant))

    if self._bus_queue:
      ready = [pkt for pkt in self._bus_queue if pkt[0] <= now]
      if ready:
        self._bus_queue = [pkt for pkt in self._bus_queue if pkt[0] > now]
        latest = ready[-1]
        self._last_bus_delay_ms = round(float(latest[1]), 1)
        self._delivered_q = list(latest[2])

    # 3) Gear backlash + PID deadband limit-cycle wobble ("颤颤巍巍")
    for i, aid in enumerate(self._act_ids):
      lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
      q_out = float(data.qpos[self._qpos_ids[i]])
      q_cmd = float(self._delivered_q[i])
      delta = q_cmd - q_out
      bl = math.radians((0.35 if i == 6 else 0.65) * r)
      db = math.radians(0.32 * r)

      if abs(delta) < bl:
        eff_ctrl = q_out + 0.20 * delta
      else:
        eff_ctrl = q_cmd - math.copysign(0.75 * bl, delta)

      if i in (1, 2, 4) and abs(delta) > db and abs(float(data.qvel[self._dof_ids[i]])) < 0.25:
        eff_ctrl += math.radians(0.28 * r) * math.sin(now * (24.0 + 3.7 * i))

      data.ctrl[aid] = max(lo, min(hi, eff_ctrl))

  def _set_ready_pose(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    self.demo_active = False
    self.demo_phase_label = ''
    self._demo_arrived_at = None
    self.targets_deg = PRESETS_DEG['ready']
    self.grip_deg = float(PRESETS_DEG['ready'][6])
    self._ramp_active = False
    self._ik_mocap_dirty = False
    mujoco.mj_resetData(model, data)
    for i, qadr in enumerate(self._qpos_ids):
      data.qpos[qadr] = math.radians(float(self.targets_deg[i]))
    # Keep linear rack slide joints perfectly aligned with pinion angle at frame 0
    if len(self._qpos_ids) == 7:
      j7_rad = float(data.qpos[self._qpos_ids[6]])
      if self._jaw_l_qadr >= 0:
        data.qpos[self._jaw_l_qadr] = PINION_PITCH_R_M * j7_rad
      if self._jaw_r_qadr >= 0:
        data.qpos[self._jaw_r_qadr] = PINION_PITCH_R_M * j7_rad
    self._apply_targets_to_ctrl(model, data)
    self._apply_gripper_torque_cap(model)
    self._cmd_q = [float(data.ctrl[aid]) for aid in self._act_ids]
    self._cmd_v = [0.0] * 7
    self._reset_bus_state(data)
    mujoco.mj_forward(model, data)
    self._sync_ik_from_tcp(data)

  def _step_ik(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      target_m: np.ndarray,
      pitch_deg: float,
      grip_deg: float,
      roll_deg: float | None = None,
  ) -> bool:
    if len(self._dof_ids) != 7 or len(self._act_ids) != 7 or self._tcp_site_id < 0:
      return True
    if self._ik_data is None or self._ik_model_ref is not model:
      self._ik_data = mujoco.MjData(model)
      self._ik_model_ref = model

    ikd = self._ik_data
    ikd.qpos[:] = data.qpos[:]
    # Seed from current ctrl for arm joints so IK stays rock-steady against gravity sag
    for i in range(6):
      ikd.qpos[self._qpos_ids[i]] = float(data.ctrl[self._act_ids[i]])
    if roll_deg is not None:
      aid6 = self._act_ids[5]
      lo6, hi6 = float(model.actuator_ctrlrange[aid6, 0]), float(model.actuator_ctrlrange[aid6, 1])
      ikd.qpos[self._qpos_ids[5]] = max(lo6, min(hi6, math.radians(float(roll_deg))))

    r_xy = math.hypot(float(target_m[0]), float(target_m[1]))
    ux, uy = (float(target_m[0]) / r_xy, float(target_m[1]) / r_xy) if r_xy > 0.01 else (1.0, 0.0)
    pr = math.radians(float(pitch_deg))
    z_des = np.array([math.sin(pr) * ux, math.sin(pr) * uy, math.cos(pr)], dtype=np.float64)
    dof6 = self._dof_ids[:6]
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)
    w_j6 = 0.0 if roll_deg is not None else 0.08
    W = np.array([1.0, 1.0, 1.0, 0.05, 1.0, w_j6], dtype=np.float64)

    # Exact damped-least-squares IK on scratch MjData (zero gravity-leak feedback!)
    for _ in range(8):
      mujoco.mj_kinematics(model, ikd)
      mujoco.mj_comPos(model, ikd)
      p_cur = ikd.site_xpos[self._tcp_site_id]
      e_pos = target_m - p_cur
      z_cur = ikd.site_xmat[self._tcp_site_id].reshape(3, 3)[:, 2]
      e_ori = np.cross(z_cur, z_des)
      if float(np.linalg.norm(e_pos)) < 0.0008 and float(np.linalg.norm(e_ori)) < 0.015:
        break
      ep_norm = float(np.linalg.norm(e_pos))
      if ep_norm > 0.04:
        e_pos = e_pos * (0.04 / ep_norm)
      eo_norm = float(np.linalg.norm(e_ori))
      if eo_norm > 0.4:
        e_ori = e_ori * (0.4 / eo_norm)

      mujoco.mj_jacSite(model, ikd, jacp, jacr, self._tcp_site_id)
      w_ori = 0.045
      J = np.vstack([jacp[:, dof6] * W[None, :], w_ori * jacr[:, dof6] * W[None, :]])
      e = np.concatenate([e_pos, w_ori * e_ori])
      dq = np.linalg.solve(J.T @ J + (0.008 ** 2) * np.eye(6), J.T @ e) * W
      dq = np.clip(dq, -0.18, 0.18)
      for i in range(6):
        if i == 5 and roll_deg is not None:
          continue
        aid = self._act_ids[i]
        lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
        ikd.qpos[self._qpos_ids[i]] = max(lo, min(hi, float(ikd.qpos[self._qpos_ids[i]]) + float(dq[i])))

    des_q = [float(ikd.qpos[self._qpos_ids[i]]) for i in range(6)] + [math.radians(float(grip_deg))]
    return self._slew_ctrl_trapezoid(model, data, des_q)

  def _start_pick_demo(self, data: mujoco.MjData) -> None:
    if self._wood_body_id >= 0:
      bp = data.xpos[self._wood_body_id]
      self._demo_block_xy = (float(bp[0]), float(bp[1]))
      self._demo_block_z = float(bp[2])
    else:
      self._demo_block_xy = (0.172, 0.0)
      self._demo_block_z = 0.012
    self.demo_active = True
    self.demo_stage = 0
    self.demo_stage_t0 = float(data.time)
    self._demo_arrived_at = None
    self._cmd_q = [float(data.ctrl[aid]) for aid in self._act_ids] if len(self._act_ids) == 7 else []
    self._cmd_v = [0.0] * 7
    self.demo_phase_label = '1/8 Hover over wood'
    self.ctrl_mode = 'ik'

  def _step_demo(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    bx, by = self._demo_block_xy
    bz = self._demo_block_z
    # Symmetric parallel jaws grasp dead-center; Stage 5-7 showcase J6 rotating 90 deg mid-air!
    grasp_x = bx
    grasp_y = by
    grasp_z = max(0.014, bz + 0.004)
    drop_x, drop_y = 0.160, 0.105
    open_deg = round(deg_from_gap_mm(46.0), 1)
    pinch_deg = round(deg_from_gap_mm(18.0), 1)
    ready_deg = round(deg_from_gap_mm(32.0), 1)
    stages = (
        ('1/8 Hover over wood', (grasp_x, grasp_y, 0.068), 165.0, 0.0, open_deg, 0.35, 3.8),
        ('2/8 Descend & align', (grasp_x, grasp_y, grasp_z), 180.0, 0.0, open_deg, 0.35, 3.5),
        ('3/8 Parallel pinch (22%)', (grasp_x, grasp_y, grasp_z), 180.0, 0.0, pinch_deg, 0.55, 3.0),
        ('4/8 Lift wood block', (grasp_x, grasp_y, 0.125), 150.0, 0.0, pinch_deg, 0.35, 4.0),
        ('5/8 Rotate J6 90° & move', (drop_x, drop_y, 0.125), 150.0, 90.0, pinch_deg, 0.35, 4.5),
        ('6/8 Lower rotated 90°', (drop_x, drop_y, 0.020), 180.0, 90.0, pinch_deg, 0.35, 3.8),
        ('7/8 Release block', (drop_x, drop_y, 0.020), 180.0, 90.0, open_deg, 0.45, 2.5),
        ('8/8 Return Ready', (0.250, 0.0, 0.145), 135.0, 0.0, ready_deg, 0.35, 4.0),
    )
    now = float(data.time)
    elapsed = now - self.demo_stage_t0
    label, pos, pitch, roll, grip, dwell_s, max_dur = stages[self.demo_stage]
    target_m = np.array(pos, dtype=np.float64)
    self.demo_phase_label = label
    self.ik_xyz_mm = (
        round(pos[0] * 1000.0, 1),
        round(pos[1] * 1000.0, 1),
        round(pos[2] * 1000.0, 1),
    )
    self.ik_pitch_deg = pitch
    self.ik_roll_deg = roll
    self.grip_deg = grip
    if self._mocap_id >= 0:
      data.mocap_pos[self._mocap_id] = target_m
    arrived = self._step_ik(model, data, target_m, pitch, grip, roll_deg=roll)

    if arrived:
      if self._demo_arrived_at is None:
        self._demo_arrived_at = now
    else:
      self._demo_arrived_at = None

    done_dwell = (self._demo_arrived_at is not None) and (now - self._demo_arrived_at >= dwell_s)
    if done_dwell or elapsed >= max_dur:
      self.demo_stage += 1
      self.demo_stage_t0 = now
      self._demo_arrived_at = None
      if self.demo_stage >= len(stages):
        self.demo_active = False
        self.demo_phase_label = 'Done ✓'
        self.ctrl_mode = 'joint'
        self._ramp_active = False
        self._cmd_v = [0.0] * 7
        self.targets_deg = tuple(
            round(math.degrees(float(data.ctrl[aid])), 1) for aid in self._act_ids
        )

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    self.spec = self.build_spec()
    self.handle.set_model(self.spec, watch=[ROBOT_MODEL_XML])
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self._cache_ids(event.model)
    self._apply_gripper_torque_cap(event.model)
    if self.reset_requested or float(event.data.time) < 1e-6:
      self.reset_requested = False
      self._set_ready_pose(event.model, event.data)
    else:
      self._sync_ik_from_tcp(event.data)
    self._last_tx_time = -1.0

  @messages.handler
  def on_reset(self, event: messages.ResetEvent) -> None:
    del event
    if self.handle.model is not None and self.handle.data is not None:
      self._set_ready_pose(self.handle.model, self.handle.data)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_control(self, snapshot: user_messages.ArmControlSnapshot) -> None:
    prev_blocks = self.enable_blocks
    prev_mode = self.ctrl_mode
    self.ctrl_mode = 'ik' if snapshot.mode == 'ik' else 'joint'
    self.servo_speed_dps = max(15.0, min(180.0, float(getattr(snapshot, 'servo_speed_dps', 55.0))))
    self.servo_realism_pct = max(0.0, min(100.0, float(getattr(snapshot, 'servo_realism_pct', 85.0))))
    self.gripper_torque_pct = max(10.0, min(80.0, float(snapshot.gripper_torque_pct)))
    self.enable_blocks = bool(snapshot.enable_blocks)
    if self.enable_blocks != prev_blocks:
      self.reset_requested = True
      self.handle.reload()
      return
    if self.handle.model is not None:
      self._apply_gripper_torque_cap(self.handle.model)

    if self.ctrl_mode == 'ik':
      if self.demo_active:
        self.demo_active = False
        self.demo_phase_label = ''
      if prev_mode != 'ik' and self.handle.data is not None:
        self._sync_ik_from_tcp(self.handle.data)
      if len(snapshot.ik_xyz_mm) == 3:
        self.ik_xyz_mm = tuple(float(v) for v in snapshot.ik_xyz_mm)
        self._ik_mocap_dirty = True
      self.ik_pitch_deg = max(80.0, min(180.0, float(snapshot.ik_pitch_deg)))
      self.ik_roll_deg = max(-150.0, min(150.0, float(getattr(snapshot, 'ik_roll_deg', 0.0))))
      self.grip_deg = max(0.0, min(PINION_MAX_DEG, float(snapshot.grip_deg)))
    else:
      if len(snapshot.targets_deg) == 7:
        self.targets_deg = tuple(float(v) for v in snapshot.targets_deg)
        self.grip_deg = float(self.targets_deg[6])
        self._ramp_active = True
      self.demo_active = False
      self.demo_phase_label = ''

  @messages.handler
  def on_preset(self, event: user_messages.PresetEvent) -> None:
    if event.name in PRESETS_DEG:
      self.demo_active = False
      self.demo_phase_label = ''
      self.ctrl_mode = 'joint'
      self.targets_deg = PRESETS_DEG[event.name]
      self.grip_deg = float(self.targets_deg[6])
      if self.handle.data is not None and len(self._act_ids) == 7:
        self._cmd_q = [float(self.handle.data.ctrl[aid]) for aid in self._act_ids]
        self._cmd_v = [0.0] * 7
      self._ramp_active = True

  @messages.handler
  def on_demo(self, event: user_messages.StartDemoEvent) -> None:
    if event.name == 'stop':
      self.demo_active = False
      self.demo_phase_label = ''
      self.ctrl_mode = 'joint'
      self._ramp_active = False
      return
    if event.name == 'pick_wood' and self.handle.data is not None:
      self._start_pick_demo(self.handle.data)

  @messages.handler
  def on_reset_blocks(self, event: user_messages.ResetBlocksEvent) -> None:
    del event
    self._auto_demo_started = True
    if self.handle.model is not None and self.handle.data is not None:
      self._set_ready_pose(self.handle.model, self.handle.data)

  @messages.handler
  def on_bake(self, event: user_messages.BakeSceneEvent) -> None:
    del event
    if self.spec is None:
      return
    with open(SCENE_XML, 'w', encoding='utf-8') as f:
      f.write(self.spec.to_xml())
    self.handle.dispatch(messages.LoadModelEvent(path=SCENE_XML))

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    model, data = event.model, event.data
    if self.auto_start_demo and not self._auto_demo_started and float(data.time) >= 0.4:
      self._auto_demo_started = True
      self._start_pick_demo(data)
    if self.demo_active:
      self._step_demo(model, data)
    elif self.ctrl_mode == 'ik':
      if self._ik_mocap_dirty and self._mocap_id >= 0:
        data.mocap_pos[self._mocap_id] = [
            self.ik_xyz_mm[0] / 1000.0,
            self.ik_xyz_mm[1] / 1000.0,
            self.ik_xyz_mm[2] / 1000.0,
        ]
        self._ik_mocap_dirty = False
      elif self._mocap_id >= 0:
        p = data.mocap_pos[self._mocap_id]
        self.ik_xyz_mm = (
            round(float(p[0]) * 1000.0, 1),
            round(float(p[1]) * 1000.0, 1),
            round(float(p[2]) * 1000.0, 1),
        )
      target_m = np.array(
          [self.ik_xyz_mm[0] / 1000.0, self.ik_xyz_mm[1] / 1000.0, self.ik_xyz_mm[2] / 1000.0],
          dtype=np.float64,
      )
      self._step_ik(model, data, target_m, self.ik_pitch_deg, self.grip_deg, roll_deg=self.ik_roll_deg)
    elif self._ramp_active:
      # Smoothly slew UI-requested joint targets at ST-3215 speed; auto-releases on arrival!
      des_q = [math.radians(float(v)) for v in self.targets_deg]
      if self._slew_ctrl_trapezoid(model, data, des_q):
        self._ramp_active = False
    elif len(self._act_ids) == 7:
      # Keep profiled state aligned with Studio's built-in Control panel edits
      self._cmd_q = [float(data.ctrl[aid]) for aid in self._act_ids]
      self._cmd_v = [0.0] * 7
      self._delivered_q = list(self._cmd_q)
      r = max(0.0, min(1.0, float(self.servo_realism_pct) / 100.0))
      self._update_bus_voltage(model, data, r)
      self._apply_stribeck_friction(data, r)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    t = float(event.data.time)
    if t - self._last_tx_time < 0.03 and t >= self._last_tx_time:
      return
    self._last_tx_time = t
    data = event.data
    model = event.model
    q_deg = (
        tuple(round(math.degrees(float(data.qpos[qadr])), 1) for qadr in self._qpos_ids)
        if len(self._qpos_ids) == 7
        else self.targets_deg
    )
    c_deg = (
        tuple(round(math.degrees(float(data.ctrl[aid])), 1) for aid in self._act_ids)
        if len(self._act_ids) == 7
        else self.targets_deg
    )
    j2_nm = float(data.sensordata[model.sensor_adr[self._j2_frc_id]]) if self._j2_frc_id >= 0 else 0.0
    j7_nm = float(data.sensordata[model.sensor_adr[self._j7_frc_id]]) if self._j7_frc_id >= 0 else 0.0
    if self._jaw_l_qadr >= 0 and self._jaw_r_qadr >= 0:
      gap_mm = round((float(data.qpos[self._jaw_l_qadr]) + float(data.qpos[self._jaw_r_qadr])) * 1000.0, 1)
    else:
      gap_mm = round(2.0 * PINION_PITCH_R_M * 1000.0 * math.radians(float(q_deg[6])), 1)
    if self._tcp_site_id >= 0:
      tcp = data.site_xpos[self._tcp_site_id]
      tcp_mm = (
          round(float(tcp[0]) * 1000.0, 1),
          round(float(tcp[1]) * 1000.0, 1),
          round(float(tcp[2]) * 1000.0, 1),
      )
    else:
      tcp_mm = (0.0, 0.0, 0.0)
    self.handle.send_to_viewer(
        user_messages.ArmTelemetrySnapshot(
            sim_time=t,
            qpos_deg=q_deg,
            ctrl_deg=c_deg,
            j2_torque_nm=round(j2_nm, 3),
            j7_torque_nm=round(j7_nm, 3),
            gripper_gap_mm=gap_mm,
            tcp_mm=tcp_mm,
            ik_xyz_mm=self.ik_xyz_mm,
            mode=self.ctrl_mode,
            demo_phase=self.demo_phase_label,
            bus_voltage_v=float(self._bus_voltage_v),
            bus_delay_ms=float(self._last_bus_delay_ms),
            bus_drops=int(self._bus_drops),
            ncon=int(data.ncon),
        )
    )
