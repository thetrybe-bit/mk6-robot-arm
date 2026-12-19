"""Project MK-VI V3.2 core robotics package (Kinematics, STS3215 Driver, Simulator, Pen Plotter)."""

from .config import (
    GEOM,
    JOINT_LIMITS,
    JOINT_NAMES,
    PRESETS,
    load_servo_config,
    save_servo_config,
    clamp_joints,
    gripper_pct_to_j7,
    j7_to_gripper_pct,
)
from .kinematics import (
    detect_active_chain,
    estimate_j2_torque_kgcm,
    forward_kinematics,
    solve_dynamic_velocity_step,
    solve_ik,
)
from .sts3215 import STS3215Bus, list_serial_ports
from .simulator import SimulatedArm
from .plotter import generate_writing_plan, PRESET_SHAPES
from .physics import DESK_BOUNDS, PhysicsWorld, RigidBlock, evaluate_arm_desk_contacts
from .dualsense import DualSenseManager, HAS_HID, build_dualsense_output_report, parse_dualsense_report

__all__ = [
    "GEOM",
    "JOINT_LIMITS",
    "JOINT_NAMES",
    "PRESETS",
    "load_servo_config",
    "save_servo_config",
    "clamp_joints",
    "gripper_pct_to_j7",
    "j7_to_gripper_pct",
    "forward_kinematics",
    "solve_ik",
    "detect_active_chain",
    "solve_dynamic_velocity_step",
    "estimate_j2_torque_kgcm",
    "STS3215Bus",
    "list_serial_ports",
    "SimulatedArm",
    "generate_writing_plan",
    "PRESET_SHAPES",
    "DESK_BOUNDS",
    "PhysicsWorld",
    "RigidBlock",
    "evaluate_arm_desk_contacts",
    "DualSenseManager",
    "HAS_HID",
    "build_dualsense_output_report",
    "parse_dualsense_report",
]
