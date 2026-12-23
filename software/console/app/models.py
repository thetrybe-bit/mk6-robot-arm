"""Path constants, STL asset mapping, and Pydantic request schemas for MK-VI console."""

import os
from typing import Dict, List, Optional

from pydantic import BaseModel

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(os.path.dirname(APP_DIR))
ROOT_DIR = REPO_ROOT
STATIC_DIR = os.path.join(APP_DIR, "static")
RECORDINGS_PATH = os.path.join(APP_DIR, "recordings.json")

_STL_ROOT = os.path.join(REPO_ROOT, "cad", "stl")
_STL_ASA = os.path.join(_STL_ROOT, "asa")
_STL_CF = os.path.join(_STL_ROOT, "cf")
_STL_MJ = os.path.join(REPO_ROOT, "simulation", "mujoco", "mk6_v35", "meshes")
STL_PARTS: Dict[str, str] = {
    "01A": os.path.join(_STL_ASA, "01A_Base_Weighted_Shell.stl"),
    "01B": os.path.join(_STL_ASA, "01B_Base_Bottom_Seal_Lid.stl"),
    "01C": os.path.join(_STL_ASA, "01C_Rear_IO_Bezel.stl"),
    "02": os.path.join(_STL_CF, "02_Shoulder_Turntable_Yoke.stl"),
    "03": os.path.join(_STL_CF, "03_Upper_Arm_Hollow_Exoskeleton.stl"),
    "04A": os.path.join(_STL_CF, "04A_Elbow_Pitch_Hub.stl"),
    "04B": os.path.join(_STL_CF, "04B_Forearm_Roll_Clevis.stl"),
    "05A": os.path.join(_STL_CF, "05A_Wrist_Pitch_Housing.stl"),
    "05B": os.path.join(_STL_CF, "05B_Wrist_Dovetail_Rotor.stl"),
    "06P_A": os.path.join(_STL_MJ, "06P_A_Rack_Base.stl"),
    "06P_B": os.path.join(_STL_MJ, "06P_B_Pinion_Gear.stl"),
    "06P_CL": os.path.join(_STL_MJ, "06P_C_Rack_Lower.stl"),
    "06P_CR": os.path.join(_STL_MJ, "06P_C_Rack_Upper.stl"),
    "06P_D": os.path.join(_STL_MJ, "06P_D_Rack_Cover.stl"),
    "06P_EL": os.path.join(_STL_MJ, "06P_E_Finger_L.stl"),
    "06P_ER": os.path.join(_STL_MJ, "06P_E_Finger_R.stl"),
    "07": os.path.join(_STL_ASA, "07_Tool_Spring_Pen_Plotter.stl"),
    "08": os.path.join(_STL_CF, "08_Wrist_Camera_Pod.stl"),
}


class ConnectReq(BaseModel):
    port: str = "sim"


class PhysicsToggleReq(BaseModel):
    enabled: bool


class PhysicsSpawnReq(BaseModel):
    material: str = "wood"


class TorqueReq(BaseModel):
    enabled: bool


class JointsReq(BaseModel):
    angles: List[float]
    speed: Optional[int] = None
    tool: Optional[str] = None


class SingleJointReq(BaseModel):
    index: int
    angle: float
    speed: Optional[int] = None


class ServoIdReq(BaseModel):
    id: Optional[int] = None


class ServoTestJogReq(BaseModel):
    id: int
    delta_deg: float = 5.0


class ResetConfirmReq(BaseModel):
    burn_eeprom: bool = False


class GripperCalNudgeReq(BaseModel):
    delta_deg: float = 3.0


class GripperCalMarkReq(BaseModel):
    point: str


class PS5ConfigReq(BaseModel):
    layout: Optional[str] = None
    deadzone: Optional[float] = None
    expo: Optional[bool] = None
    rumble: Optional[bool] = None
    inv_fwd: Optional[bool] = None
    inv_z: Optional[bool] = None


class IKReq(BaseModel):
    x: float
    y: float
    z: float
    pitch_deg: float = 180.0
    roll_deg: float = 0.0
    j4_deg: float = 0.0
    tool: Optional[str] = None
    move: bool = True
    speed: Optional[int] = None


class ToolReq(BaseModel):
    tool: str


class TeachRecordReq(BaseModel):
    label: Optional[str] = None
    dwell_s: float = 0.35
    speed: int = 500


class TeachPlayReq(BaseModel):
    loop: bool = False


class PlotterReq(BaseModel):
    mode: str = "text"
    content: str = "MK-VI"
    origin_x: float = 182.0
    origin_y: float = 0.0
    paper_z: Optional[float] = None
    lift_mm: Optional[float] = None
    char_height: float = 22.0
    shape_radius: float = 24.0
