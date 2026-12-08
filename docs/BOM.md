# Bill of Materials (BOM) — Project MK-VI V3.3

Estimated total hardware cost: **~$100–$120 USD** (**~¥720–¥850 RMB**), excluding 3D printer cost.

---

## 1. Electronics & Actuators

| Qty | Item | Key Spec / Notes | Suggested Search Terms (Global / CN) | Est. Cost |
| :---: | :--- | :--- | :--- | :---: |
| **7** | **Feetech ST-3215-C018** Serial Bus Servo | **12V** version, 30 kg·cm, dual-shaft, includes 200 mm 5264-3P daisy-chain cables & metal horns | `Feetech ST-3215-C018 12V` / `飞特 ST3215-C018 12V 双轴` | ~$80–$95 / ¥550–¥630 |
| **1** | **Waveshare Bus Servo Adapter (A)** V1.1 | 42 × 33 mm PCB, USB Type-C + DC 5.5×2.1 mm + 2× 5264-3P headers | `Waveshare Bus Servo Adapter (A)` / `微雪 Bus Servo Adapter A` | ~$5–$8 / ¥35 |
| **1** | **12V 6A Power Supply** | DC 5.5×2.1 mm plug or bare leads to screw terminal (recommended for full 7-axis load) | `12V 6A power adapter 5.5x2.1` / `12V 6A 电源适配器` | ~$5–$8 / ¥32 |

> [!TIP]
> Verify that the yellow jumper cap on the Waveshare Bus Servo Adapter (A) is set to **`B` (USB direct-control mode)** before running calibration or connecting to the console.

---

## 2. Fasteners, Ballast & Mechanical Accessories (Zero-Nut System)

All 76 screw positions use only **two** unified fastener sizes (`M2×6` and `M3×6`), using CM ultra-thin wafer-head black hex screws:

| Qty | Item | Exact Spec & Usage | Est. Cost |
| :---: | :--- | :--- | :---: |
| **100** (32 used) | **M2×6 Wafer-Head Hex Screws** (Black 304/Alloy Steel) | Head Ø4.0–4.6 mm × ≤1.4 mm. 28× servo casing mounts + 4× PCB standoffs (`1.3 mm` hex key) | ~$2 / ¥8 |
| **50–100** (44 used) | **M3×6 Wafer-Head Hex Screws** (Black 304/Alloy Steel) | Head Ø6.0–6.5 mm × ≤1.5 mm. Follow the **4+2 horn rule** (4 on active horn, 2 diagonal on passive horn = 44 total; `2.0 mm` hex key) | ~$2 / ¥8 |
| **1.5 kg** (~1.32 kg used) | **4.0 mm Solid Steel Balls** | Poured into 3 sealed base ballast chambers (`272.4 cm³`) for rock-solid tabletop stability | ~$3 / ¥18 |
| **8 pcs** | **Ø20 × 2 mm Self-Adhesive Black Silicone Pads** | Recessed into the 8 bottom pockets (`R = 48.0 mm`) on `01B_Base_Bottom_Seal_Lid` | ~$1 / ¥5 |
| **1 m** | **6 mm ID Black Nylon Braided Cable Sleeve** | Protects the 3-pin servo bus harness across shoulder/elbow/wrist joints | ~$1 / ¥5 |
| **1 + 1** | **Click-Pen Compression Spring + Gel Pen** | Standard click-pen spring (~Ø4.5 × 22 mm) + standard gel pen barrel (Ø7.0–10.5 mm) for `07_Tool_Spring_Pen_Plotter` | ~$1 |

---

## 3. 3D Printing Filament (~700–750 g total; prepare 1× 1 kg spool)

| Group | Parts | Recommended Filament | Notes |
| :--- | :---: | :--- | :--- |
| **Base & Pen Tool** (`cad/stl/asa/`) | 3 parts (`01A`, `01B`, `07`) | **Matte Black ASA** or **PETG** (PLA works for indoor light use) | `01A` accounts for ~318.6 cm³ volume |
| **Arm Skeleton & Gripper** (`cad/stl/cf/`) | 8 parts (`02`–`06B`) | **PETG-CF**, **PETG**, or **ASA** (PLA / PLA-CF okay for light demos) | **Thermal note:** PLA/PLA-CF softens around ~55°C; use PETG/PETG-CF/ASA for `02`/`03`/`04A` if running heavy sustained holds |

---

## 4. Required Tools
- `1.3 mm` hex driver (for M2×6)
- `2.0 mm` hex driver (for M3×6)
- Small Phillips screwdriver (for servo horn center screws)
- Masking tape (to shield base electronics pockets when pouring steel balls)
- Optional: PS5 DualSense controller (Bluetooth/USB) for 60 Hz Cartesian teleoperation
