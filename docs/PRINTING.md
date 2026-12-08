# 3D Printing Guide — Project MK-VI V3.3

All 11 printable `.stl` files in [`cad/stl/`](../cad/stl/) are exported at **1:1 millimeter (mm)** scale and verified to be watertight, single-component manifolds (`mk6_fit_verification.json`). Print **1 copy** of each file.

- **Estimated total filament**: **~700–750 g** (with 4 wall loops, 25% Gyroid infill, and tree supports). Prepare a 1 kg spool.

---

## 1. Material Recommendations

- **Base & Pen Plotter** ([`cad/stl/asa/`](../cad/stl/asa/) — 3 parts): **Matte Black ASA** or **PETG** (PLA also works indoors).
- **Arm Skeleton & Gripper** ([`cad/stl/cf/`](../cad/stl/cf/) — 8 parts): **PETG-CF**, **PETG**, or **ASA** for best heat resistance and dimensional stability.
  > [!WARNING]
  > **Thermal creep warning:** PLA and PLA-CF begin softening around **~55°C**. Under sustained high-torque loads, servos `ID 2` and `ID 3` can warm up and cause screw pockets in `02`, `03`, and `04A` to creep. Use PETG, PETG-CF, or ASA for load-bearing arm links if you plan long sessions.

---

## 2. Slicing Parameters (Bambu Studio / OrcaSlicer Reference)

| Parameter | Recommended Setting |
| :--- | :--- |
| **Nozzle** | `0.4 mm` (hardened steel nozzle required for CF filaments) |
| **Layer Height** | `0.20 mm` standard; use **`0.16 mm`** for `05B` and `07` for smooth dovetail fit |
| **Wall Loops** | **`4` loops minimum** (screw holes rely on 4-wall plastic thickness for self-tapping) |
| **Infill** | `25%–30%` **Gyroid** |
| **Supports** | **Tree Supports** (`On build plate only` where possible; avoid generating supports inside M2/M3 screw holes) |

---

## 3. Parts List, Dimensions & Print Orientation

| STL File | Group | Bounding Box (mm) | Vol (cm³) | Orientation & Support Notes |
| :--- | :---: | :---: | :---: | :--- |
| `01A_Base_Weighted_Shell.stl` | `asa/` | `148.0 × 148.0 × 51.4` | `318.6` | **Print UPSIDE-DOWN** (`Z=51.4` flat top face on build plate — zero internal supports!). Use enclosure/glue/Brim for ASA. |
| `01B_Base_Bottom_Seal_Lid.stl` | `asa/` | `136.0 × 136.0 × 6.6` | `71.2` | Flat as-is (`Z=0`). Use Brim if printing in ASA. |
| `07_Tool_Spring_Pen_Plotter.stl` | `asa/` | `40.0 × 40.0 × 52.5` | `19.1` | Flat as-is (`Z=0`); support under upper collar overhang above male dovetail. |
| `02_Shoulder_Turntable_Yoke.stl` | `cf/` | `94.0 × 94.0 × 62.3` | `70.5` | Flat as-is (`Z=0`). |
| `03_Upper_Arm_Hollow_Exoskeleton.stl` | `cf/` | `33.0 × 50.3 × 140.8` | `65.2` | **Lay on side** (outer clevis ear flat on bed) so layer lines run along bending stress. Enable support interface on upper ear inner face. |
| `04A_Elbow_Pitch_Hub.stl` | `cf/` | `61.5 × 50.3 × 74.4` | `55.4` | **Print UPSIDE-DOWN** (flat servo pocket roof on bed) for minimal supports and clean vertical clevis ears. |
| `04B_Forearm_Roll_Clevis.stl` | `cf/` | `43.0 × 43.0 × 70.3` | `33.1` | Flat as-is (`Z=0`). |
| `05A_Wrist_Pitch_Housing.stl` | `cf/` | `60.8 × 50.3 × 73.7` | `53.0` | **Print UPSIDE-DOWN** (same as `04A`). |
| `05B_Wrist_Dovetail_Rotor.stl` | `cf/` | `42.0 × 42.0 × 12.4` | `10.9` | Flat as-is (`Z=0`), `0.16 mm` layer height recommended. |
| `06A_Tool_Gripper_Body.stl` | `cf/` | `44.0 × 40.0 × 102.0` | `43.9` | Flat as-is (`Z=0`); support under overhang above male dovetail. |
| `06B_Tool_Gripper_Jaw.stl` | `cf/` | `33.5 × 50.3 × 59.0` | `16.6` | **Lay on side** (outer clevis ear flat on bed, same as `03`). |

---

## 4. Recommended Test Print Before Full Batch

To avoid wasting filament from printer-specific tolerances:
1. Print **`05B_Wrist_Dovetail_Rotor.stl` + `07_Tool_Spring_Pen_Plotter.stl`** first to verify dovetail sliding fit and M3 lock-screw alignment.
2. Cut a quick 10-minute test slice of the servo pocket from **`02`** or **`03`** (or print `02` first) to test-fit an actual ST-3215 servo and M2×6 / M3×6 wafer-head screws.
3. Once both fit cleanly, batch-print the remaining 9 parts.
