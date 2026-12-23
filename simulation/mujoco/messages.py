"""Shared Studio message contracts for the MK-VI V3.5 parallel-gripper simulation."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class ArmControlSnapshot(messages.Snapshot):
  """UI -> sim: desired mode, joint/IK targets, and live J7 gripper torque cap."""

  mode: str = 'joint'  # 'joint' | 'ik'
  targets_deg: tuple[float, ...] = (0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4)
  ik_xyz_mm: tuple[float, float, float] = (172.0, 0.0, 95.0)
  ik_pitch_deg: float = 175.0
  ik_roll_deg: float = 0.0
  grip_deg: float = 76.4
  servo_speed_dps: float = 55.0
  servo_realism_pct: float = 85.0
  gripper_torque_pct: float = 22.0
  enable_blocks: bool = True


@dataclasses.dataclass(frozen=True)
class PresetEvent(messages.Event):
  """UI -> sim: move target pose to one of the named MK-VI presets."""

  name: str = 'ready'


@dataclasses.dataclass(frozen=True)
class StartDemoEvent(messages.Event):
  """UI -> sim: start or stop a closed-loop physics manipulation demo."""

  name: str = 'pick_wood'  # 'pick_wood' | 'stop'


@dataclasses.dataclass(frozen=True)
class ResetBlocksEvent(messages.Event):
  """UI -> sim: reset tabletop blocks and arm back to the ready pose."""


@dataclasses.dataclass(frozen=True)
class BakeSceneEvent(messages.Event):
  """UI -> sim: write the assembled scene to scene.xml in the workspace."""


@dataclasses.dataclass(frozen=True)
class ArmTelemetrySnapshot(messages.Snapshot):
  """sim -> UI: live joint angles, ctrl targets, torques, TCP, and demo phase."""

  sim_time: float = 0.0
  qpos_deg: tuple[float, ...] = (0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4)
  ctrl_deg: tuple[float, ...] = (0.0, 15.0, 58.0, 0.0, 62.0, 0.0, 76.4)
  j2_torque_nm: float = 0.0
  j7_torque_nm: float = 0.0
  gripper_gap_mm: float = 32.0
  tcp_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
  ik_xyz_mm: tuple[float, float, float] = (172.0, 0.0, 95.0)
  mode: str = 'joint'
  demo_phase: str = ''
  bus_voltage_v: float = 12.6
  bus_delay_ms: float = 0.0
  bus_drops: int = 0
  ncon: int = 0
