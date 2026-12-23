[English](README.md) | [简体中文](README_CN.md)

# Project MK-VI (V3.5) — Open-Source 6-DOF Desktop Robot Arm

[![CI](https://github.com/thetrybe-bit/mk6-robot-arm/actions/workflows/ci.yml/badge.svg)](https://github.com/thetrybe-bit/mk6-robot-arm/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/thetrybe-bit/mk6-robot-arm?include_prereleases&label=CAD%20%26%20SW)](https://github.com/thetrybe-bit/mk6-robot-arm/releases)
[![Live Docs](https://img.shields.io/badge/Docs-GitHub%20Pages-38bdf8)](https://thetrybe-bit.github.io/mk6-robot-arm/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT%20%2F%20CC%20BY--SA%204.0-orange)](LICENSE)

**A ~$100–$120 open-source 6-DOF + Gripper desktop robot arm built from pure Python Code-CAD (`manifold3d`), 7× Feetech ST-3215-C018 serial bus servos, and a zero-hardware WebGL2 Digital Twin + rigid-body physics sandbox.**

<p align="center">
  <img src="assets/hero-render.png" alt="Project MK-VI V3.4 Pure Black Knight 6-DOF Robot Arm CAD Render" width="100%">
</p>

<p align="center">
  <a href="https://thetrybe-bit.github.io/mk6-robot-arm/#film">
    <img src="assets/film-poster.png" alt="Project MK-VI V3.4 — 45s Launch Film (Click to Watch with Audio)" width="100%">
  </a>
  <br><sub><em>▶ <a href="https://thetrybe-bit.github.io/mk6-robot-arm/#film">Watch the 45s Launch Film in Browser (with Audio)</a> &nbsp;·&nbsp; <a href="https://github.com/thetrybe-bit/mk6-robot-arm/releases/download/v3.3.0/MK6_Film.mp4">Download 1080p Master (36 MB)</a></em></sub>
</p>

<p align="center">
  <img src="assets/grasp-demo.gif" alt="MK-VI V3.4 Digital Twin Grasp, Stack, and Target Delivery Demo" width="100%">
  <br><sub><em>Live WebGL2 Digital Twin + Rigid-Body Physics Sandbox: grasping, stacking (85g aluminum on 35g wood), and delivering (180g steel) into the target zone.</em></sub>
</p>

> [!NOTE]
> **Project Status (`V3.5`):** **Slim Rack-and-Pinion Parallel Gripper is now the DEFAULT end-effector** across Code-CAD, WebGL2 Console, and the new **MuJoCo 4.2.0 + MuJoCo Studio** physics sandbox (`simulation/mujoco/`)! Replaces the old single-pivot side-hinged jaw with a compact **`58 × 115 mm`** dual-symmetric parallel gripper (`0.4–50.4 mm` stroke, `Ø27 mm` `Z=16` involute pinion, `Ø22.6 mm` open spinning-pinion viewport cover, zero nuts, drop-in compatible with existing V3.4 `05B` dovetail rotors). Also ships with **`22%` J7 torque limiting, 50 Hz force-feedback soft-stop clutch, and a 2-point gripper calibration wizard**.

---

## Why MK-VI?

- **Pure Python Code-CAD + Automated Interference Audit:** [`cad/generate_mk6_cad.py`](cad/generate_mk6_cad.py) procedurally builds all **18 watertight printable STLs** (incl. the new 7-piece **V3.5 Slim Parallel Gripper**, snap-in rear I/O bezel `01C_Rear_IO_Bezel.stl` & optional dorsal wrist camera pod `08_Wrist_Camera_Pod.stl`) plus **17 assembly-frame MuJoCo meshes**, verifying 10 extreme poses, full-360° `J6` wrist roll clearance, spinning pinion screw heads, 7 servo slide-in sweeps, and `5264-3P` plug bend envelopes (`0.0000 mm³` overlap).
- **MuJoCo 4.2.0 & Studio Physics Sandbox (`simulation/mujoco/`):** Real `<equality><joint>` rack-and-pinion coupling (`<0.01 mm` error), `J6` 90° mid-air rotation pick-and-place demo, and a tunable **ST-3215 Realism Simulator** (50 Hz bus latency/jitter/packet drops, 12-bit quantization, gear backlash, deadband wobble, Stribeck friction & 12V sag). See [`simulation/mujoco/README.md`](simulation/mujoco/README.md).
- **Zero-Hardware WebGL2 Digital Twin & Physics Sandbox:** Clone and run immediately without any servos. Includes real STL mesh rendering on a solid 3D workbench with arm-vs-desk collision blocking & Coulomb friction resistance, 6-DOF analytical + DLS inverse kinematics, a NumPy 3D rigid-body grasp/stacking sandbox, camera-relative jogging + a `2D Plane` top-down XY radar & Z-height/pressure rail, persistent 7-servo live telemetry dock, PS5 DualSense proportional haptic teleoperation, keyframe teach & replay, and a single-stroke vector pen plotter engine.
- **Real-Hardware Console OS & Safety Diagnostics (`v3.3.1`):** Supports automatic online servo chain detection with weighted DLS Jacobian velocity routing (even when upper joints are disconnected or approaching joint limits), configurable fixed facing + planar WASD (`W/S/A/D` + `E/Q`), slow `+6°` per-servo direction self-check with zero-jump sign flip, a 2-step safe straighten-and-reset wizard, and ST-3215 stall/thermal/EEPROM middle (`2048`) calibration diagnostics.
- **Low-Cost, Zero-Nut Hardware Stack (~$100–$120):** Uses 7× standardized **Feetech ST-3215-C018** (12V 30 kg·cm dual-shaft) servos, 1× **Waveshare Bus Servo Adapter (A)**, only **two screw sizes** (`M2×6` and `M3×6`), a 1.18 kg steel-ball weighted base, and a 60° **dovetail quick-change tool mount** (dual-jaw gripper & coaxial spring pen plotter).
- **Collision-Safe Servo Calibration Wizard:** [`calibrate_servos.py`](software/calibration/calibrate_servos.py) detects bus ID collisions before writing EEPROM, homes to `2048 (0°)`, enforces safe torque limits, and includes a `--sim` dry-run mode.

---

## Live Interactive Documentation (GitHub Pages)

Browse the interactive 3D verification tools directly in your browser:

- **[Documentation Portal](https://thetrybe-bit.github.io/mk6-robot-arm/)**
- **[3D X-Ray & Exploded-View CAD Inspector](https://thetrybe-bit.github.io/mk6-robot-arm/xray-inspector.html)** — toggle X-ray shells, inspect all 76 `M2×6`/`M3×6` fasteners, daisy-chain wiring paths, and exploded kinematics
- **[Interactive Modular Assembly Guide (CN)](https://thetrybe-bit.github.io/mk6-robot-arm/assembly-guide.html)** — step-by-step build checklist with browser progress persistence

<p align="center">
  <img src="assets/console-preview.png" alt="MK-VI V3.4 WebGL2 Digital Twin Console" width="49%">
  <img src="assets/xray-inspector.png" alt="MK-VI V3.4 3D X-Ray CAD Inspector" width="49%">
</p>

---

## Quick Start (Zero Hardware Required!)

Requirements: **Python 3.10+** and a modern browser with WebGL2.

```bash
git clone https://github.com/thetrybe-bit/mk6-robot-arm.git
cd mk6-robot-arm
pip install -r software/requirements.txt

# Launch the 3D Digital Twin Console (auto-selects free port 8765..8785 & opens browser)
python3 software/console/launch.py
```

### Run Offline Calibration Practice & Tests

```bash
# Rehearse the 7-servo ID assignment & homing wizard without hardware
python3 software/calibration/calibrate_servos.py --sim

# Run the calibration self-test
python3 software/calibration/calibrate_servos.py --self-test

# Run all core kinematics, STS3215 protocol, plotter, and physics unit tests
python3 -m unittest discover -s software/console/tests -v
```

### Regenerate Printable STLs from Code-CAD (Optional)

```bash
pip install -r cad/requirements-cad.txt
python3 cad/generate_mk6_cad.py
```

---

## V3.4 CAD Verification Summary

Verified against official Waveshare/Feetech `ST3215.dxf` / `ST3215.step` dual-boss envelopes (`35.00 mm` overall height) plus physical Prototype #1 feedback:

| Check | Result | Details |
| :--- | :---: | :--- |
| **10-Pose Multi-Joint Interference** | `0.0000 mm³` | Ready, Zero, Deep Reach, Extreme Reverse, and J1/J3/J5 limits |
| **7-Servo Insertion Sweeps (0–65 mm)** | `0.0000 mm³` | Bottom-load joints (`ID_1/4/6`) swept **with plugged-in 5264-3P cable bends** |
| **3D 5264-3P Plug Bend Envelopes** | `0.0000 mm³` | `14.5 mm` rear plug + thick cable bend clearance across 10 poses × 7 servos |
| **Wrist Camera Pod 360° `J6` Roll** | `0.0000 mm³` | `08_Wrist_Camera_Pod.stl` + IMX415/AR0234 envelope across 22 `J6`/`J7` sweep poses |
| **Fastener Head & Worst-Case Reach** | `0.0000 mm³` | 32× `M2×6` (fixed `-29.00 mm` holes) + 44× `M3×6` (passive worst-case: `49.60 mm³`) + 2× pod `M3×6` (`53.00 mm³`) |
| **Watertight Single-Component STLs** | `18 / 18 PASS` | 4× Base/Bezel/Pen (`cad/stl/asa/`) + 14× Arm/V3.5 Parallel Gripper/Camera Pod (`cad/stl/cf/`) |
| **Base Steel-Ball Ballast Capacity** | `244.3 cm³` (~`1.18 kg`) | 3 sealed outer chambers + lowered ceiling for `7.0 mm` deep `R=29 mm` raceway |
| **Max Daisy-Chain Cable Span** | `139.2 mm / 200 mm` | Longest span (`ID_2 → ID_3`, including +28 mm bend slack) fits stock cables |

---

## Hardware & Build Documentation

- **[Bill of Materials (`docs/BOM.md`)](docs/BOM.md)** — Complete electronics, fasteners (`32× M2×6`, `44× M3×6`), ballast, and filament breakdown (~$100–$120)
- **[3D Printing Guide (`docs/PRINTING.md`)](docs/PRINTING.md)** — Part-by-part dimensions, Bambu Studio settings, thermal creep notes, and print orientation
- **[Assembly Guide (`docs/ASSEMBLY.md`)](docs/ASSEMBLY.md)** · **[中文拼装指南 (`docs/ASSEMBLY_CN.md`)](docs/ASSEMBLY_CN.md)** — Anti-deadlock assembly order, 4+2 horn screw rule, self-tapping vs clearance holes, and powered testing before sealing the base

Pre-packaged STL releases are also available on the **[Releases Page](https://github.com/thetrybe-bit/mk6-robot-arm/releases)**.

---

## Repository Structure

```text
mk6-robot-arm/
├── .github/                  # CI workflow & issue templates
├── assets/                   # Hero render, console & X-Ray screenshots
├── cad/
│   ├── generate_mk6_cad.py   # Parametric manifold3d Code-CAD + verifier
│   ├── mk6_fit_verification.json
│   ├── requirements-cad.txt
│   └── stl/                  # 13 printable STLs (asa/ + cf/) & full preview/
├── docs/                     # GitHub Pages site, X-Ray inspector, BOM, Printing & Assembly docs
└── software/
    ├── requirements.txt      # FastAPI, Uvicorn, WebSockets, NumPy, SciPy, PySerial
    ├── calibration/          # ST-3215 ID assignment & homing CLI wizard
    └── console/              # WebGL2 Digital Twin, IK, physics sandbox, PS5 teleop & tests
```

---

## Roadmap

- [x] V3.3 dual-boss ST-3215 CAD clearances, 10-pose + 7-servo sweep zero-interference audit
- [x] WebGL2 Digital Twin with real STL rendering, NumPy rigid-body physics sandbox, and PS5 DualSense control
- [x] Dynamic active-chain Jacobian WASD, safe `+6°` direction check, 2-step straighten reset & ST-3215 diagnostics (`v3.3.1`)
- [x] V3.4 physical-build hardware fixes: `-29.00 mm` top M2 holes, Ø20.4 mm clevis seat pads + worst-case passive screw audit, and `≥15 mm` 5264-3P plug & thick cable trunks (`v3.4`)
- [x] V3.5 Slim Rack-and-Pinion Parallel Gripper (`58 × 115 mm`, `0.4–50.4 mm` stroke) as default + MuJoCo 4.2.0 Studio sandbox (`simulation/mujoco/`) with ST-3215 realism simulator (`v3.5`)
- [ ] Physical V3.5 demo videos, payload benchmarks & Camera/Vision module (overhead/wrist camera for chess, object sorting & vision-guided pen plotting)
- [ ] Time-synchronized S-curve trajectory interpolation & `SYNC READ (0x82)` dedicated serial thread
- [ ] Hugging Face LeRobot dataset recording integration

---

## Contributing & Community

Found a clearance issue, printed a build, or added a new dovetail end-effector?
- Share photos and print tolerances in a **[Build Showcase Issue](../../issues/new?template=build_showcase.md)**.
- Report bugs or improvements via **[Bug Report](../../issues/new?template=bug_report.md)** or Pull Requests (CI runs `unittest` and `--self-test` automatically).

---

## License

Dual-licensed for open-source collaboration:
- **Software & Code-CAD Scripts** (`software/`, `cad/*.py`): **[MIT License](LICENSE-CODE)**
- **3D Printable Hardware Models & Docs** (`cad/stl/`, `docs/`, `assets/`): **[CC BY-SA 4.0](LICENSE-HARDWARE)**

See [`LICENSE`](LICENSE) for full details.
