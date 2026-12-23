# Project MK-VI V3.5 — MuJoCo 4.2.0 & Studio Physics Sandbox

Interactive **MuJoCo Studio** tabletop sandbox featuring the default **V3.5 Slim Rack-and-Pinion Parallel Gripper** (`58 × 115 mm`, `0.4–50.4 mm` symmetric stroke, real `<equality><joint>` gear coupling), **J6 wrist roll (`±150°`)**, and a live **ST-3215 realism simulator** (50 Hz bus jitter/drops, 12-bit quantization, gear backlash, deadband wobble, Stribeck stick-slip friction, and 12V voltage sag).

## Quick Start

```bash
pip install "mujoco>=4.2.0" mujoco-studio mujoco-studio-wasm numpy
python -m mujoco.studio --workspace_dir=simulation/mujoco --trust_workspace_plugins
```

Or inspect the standalone robot asset directly in MuJoCo:

```bash
python -m mujoco.viewer --mjcf=simulation/mujoco/mk6_v35/model.xml
```

## Included Features
- **True Parallel Gear Coupling**: `j7_gripper` (pinion hinge, `r_p = 12.0 mm`) drives `jaw_left_slide` and `jaw_right_slide` linearly via `<equality><joint>` (`polycoef="0 0.012 0 0 0"`, `<0.01 mm` coupling error).
- **Safe Torque Cap**: `act_j7_gripper` defaults to `22%` (`0.65 N·m`, ~`6.6 kg·cm`), protecting 3D-printed jaws and gears.
- **Cartesian IK + Wrist Roll `J6` + Auto-Pick Demo**: Pick the 35g wood block dead-center, rotate `J6` 90° mid-air, lower gently, release, and return ready (also handles the 85g aluminum and 180g steel blocks).
- **ST-3215 Realism Slider (`0%–100%`)**: Tune between ideal simulation (`0%`) and real hobby serial-bus servo behavior (`85%` default).
- **Regenerate Meshes**: Run `python cad/generate_mk6_cad.py` from the repository root to regenerate all 17 assembly-frame meshes in `mk6_v35/meshes/` alongside the 18 printable flat-bed STLs.
