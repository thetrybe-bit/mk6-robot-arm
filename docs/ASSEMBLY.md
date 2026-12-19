# Assembly Guide — Project MK-VI V3.4

> **Interactive Docs (GitHub Pages):** [X-Ray CAD Inspector](https://thetrybe-bit.github.io/mk6-robot-arm/xray-inspector.html) · [Interactive Assembly Guide (CN)](https://thetrybe-bit.github.io/mk6-robot-arm/assembly-guide.html)  
> **中文纯文字版：** [ASSEMBLY_CN.md](./ASSEMBLY_CN.md)

---

## Critical Warnings Before Starting

1. **Check the adapter jumper & test before sealing the base:** Set the yellow jumper cap on the Waveshare Bus Servo Adapter (A) to **`B` (USB mode)**. Do **NOT** pour steel-ball ballast or screw down `01B` until all 7 joints pass powered testing!
2. **Never deadlock `02` or `04B`:** You **must** mount the empty shells `02` (onto `ID 1` horn) and `04B` (onto `ID 4` horn) with `4× M3×6` **before** inserting `ID 2` or `ID 5`. Once a servo is seated inside `02`/`04B`, it blocks vertical hex-driver access to the 4 bottom `M3×6` screws.
3. **Single-sided `M2×6` mounting:** Every servo only uses `4× M2×6` screws on its **active horn (`+Y`) side**.

---

## Understanding the Holes (Zero-Nut Design)

- **14 Self-Tapping Plastic Pilot Holes:** `01A` PCB standoffs (`4× M2`, Ø1.76 mm), `01A` bottom lid ring (`8× M3`, Ø2.66 mm), `05B` dovetail lock (`1× M3`), `07` pen clamp (`1× M3`). Pre-thread gently by driving a screw straight in (2 turns forward, 0.5 turn back) before final assembly. Do not over-torque with a power drill.
- **62 Smooth Clearance + Counterbore Holes:** All servo mounting ears (`28× M2`, Ø2.30 mm) and horn clevis ears (`34× M3`, Ø3.30 mm). Screws slide cleanly through the plastic and thread into the **metal threads** of the ST-3215 casing or aluminum horns.

---

## 5 Golden Rules (Read to Avoid Rework)

1. **Assign IDs 1–7 BEFORE assembly:** Factory servos all ship as `ID = 1`. Run `python3 software/calibration/calibrate_servos.py`, choose `[1]`, and plug **only ONE servo at a time** to set IDs `1..7` and center at `2048 (0°)`. Label each servo immediately.
2. **Install all 14 metal horns in an exact `+` cross at `2048`:** Thick splined active horns (3.2 mm) go on the protruding shaft side; thin smooth passive horns (2.05 mm) go on the rear pivot side. Keep all 4 M3 holes aligned along the servo body axes (`+`, never `×`).
3. **Pre-plug axial servos before insertion:** `ID 1`, `ID 4`, and `ID 6` cannot be reached once pushed into their enclosed housings—seat their 3P bus cables firmly before sliding them in.
4. **Empty shell first for `02` and `04B`:** Fasten `4× M3×6` down into the lower horn through the empty servo pocket first, then drop `ID 2` / `ID 5` into the U-slot.
5. **Use the 4+2 horn screw rule:** For dual-ear clevis joints (`03`, `04A`, `05A`, `06B`), install `4× M3×6` on the active horn and **`2` diagonal `M3×6`** on the passive horn (44 `M3×6` total across the whole arm).

---

## Step-by-Step Modular Build

### Stage 0 · Calibration & Pre-Threading
1. Connect 12V 6A power (prefer the green screw terminal for 7-axis operation) + USB-C to the Waveshare adapter (`B` jumper).
2. Run `python3 software/calibration/calibrate_servos.py` (or add `--sim` to rehearse offline) to assign IDs `1..7`, center all servos to `2048`, and apply labels.
3. Attach all 14 metal horns in exact `+` orientation using the servo center screws.
4. Pre-thread the 14 plastic self-tapping pilot holes in `01A`, `05B`, and `07`.

### Stage 1 · Modular Sub-Assemblies (A–F)
- **Module A (`01A` Base + PCB + `ID 1`):** Plug Cable 1 into PCB; mount PCB upside-down (`4× M2×6`, ports aligned to `-X` rear window). Plug Cables 1 & 2 into `ID 1`, push `ID 1` up from underneath (active horn `+Z`, cable bay toward `+X`), fasten `4× M2×6` from the top pocket, and route Cable 2 through the `35°–325°` top raceway. After confirming jumper `B`, snap the optional **`01C_Rear_IO_Bezel.stl`** in from the rear `-X` face (upper/lower tabs clear PCB & DC jack) to hide the green PCB and screw terminal behind a flush curved USB-C + DC 5.5×2.1 trough.
- **Module B (`02` Shoulder + `ID 2`):** Feed Cable 2 through `02`, seat empty `02` onto `ID 1` horn and fasten `4× M3×6` from above. Plug Cable 2 into `ID 2`, slide `ID 2` (active horn `+Y`) into the U-slot, fasten `4× M2×6` on `+Y`.
- **Module C (`03` Upper Arm + `ID 3`):** Slide `ID 3` (active horn `+Y`) into top U-slot, fasten `4× M2×6`, and thread Cable 3 down the hollow arm spine.
- **Module D (`04A` Elbow + `ID 4` + `04B` Forearm + `ID 5`):** Plug Cables 4 & 5 into `ID 4` (Cable 5 exits through the `04A` symmetric rear cable trunk and semi-open tuck-in window), push `ID 4` up into `04A`, fasten `4× M2×6`. Feed Cable 5 into empty `04B`, fasten `04B` onto `ID 4` horn with `4× M3×6` from top pocket, then plug Cable 5 into `ID 5`, slide `ID 5` (`+Y`) in, and fasten `4× M2×6`.
- **Module E (`05A` Wrist + `ID 6` + `05B` Dovetail):** Plug Cables 6 & 7 into `ID 6` (Cable 7 through `05A` rear cable trunk), insert `ID 6`, fasten `4× M2×6`. Mount `05B` onto `ID 6` (`4× M3×6`), start 1× `M3×6` set screw in the flat side pocket.
- **Module F (Tools):**
  - *Gripper (`06A` + `06B` + `ID 7`):* Slide `ID 7` (`+Y`) into `06A`, fasten `4× M2×6`; mount `06B` jaw across `ID 7` horns (`2+2` diagonal `M3×6`).
  - *Spring Pen Plotter (`07`):* Insert click-pen spring (`Ø4.5×22 mm`), insert full gel pen barrel (`Ø7.0–10.5 mm`, ~28 mm protrusion), snug `1× M3×6` side lock screw.

### Stage 2 · Final Vertical Stack
1. Join `03` ears onto `ID 2` (`4+2 M3×6`), connect Cable 3.
2. Join `04A` ears onto `ID 3` (`4+2 M3×6`), connect Cable 4.
3. Join `05A` ears onto `ID 5` (`4+2 M3×6`), connect Cable 6.
4. Slide `06A` or `07` male dovetail into `05B` against the `+X` stop, tighten the `05B` side `M3×6` into the dimple, and plug Cable 7 into `ID 7`.

### Stage 3 & 4 · Power Test First, Ballast & Seal Last
1. **Unsealed power test:** Connect 12V 6A + USB-C. Run `python3 software/calibration/calibrate_servos.py` → `[3]` (verify IDs 1–7 online) and `[6]` (±15° jog check). Then launch `python3 software/console/launch.py`, connect serial port, and verify live telemetry & limp hand-guiding sync.
2. **Fill ballast & seal (POWER OFF!):** Unplug 12V and USB-C. Tape over the central `ID 1` and PCB cavities, pour ~1.18 kg of `4.0 mm` steel balls into the 3 outer chambers (leave 3 mm rabbet margin), remove tape, snap in `01B`, fasten `8× M3×6`, and stick the 8 silicone feet (`Ø20×2 mm`) into the `R=48.0 mm` recesses.

---

## Complete Fastener Ledger (`32× M2×6` + `44× M3×6` = 76 Total)

| Location | Fastener | Threads Into | Notes |
| :--- | :---: | :--- | :--- |
| `01A` PCB Stand-offs | `M2×6 × 4` | ASA/PETG pilot | Inverted PCB, jumper `B` |
| `01A` → `ID 1` Casing | `M2×6 × 4` | Servo M2 metal | Fasten before mounting `02` |
| `01B` → `01A` Base Lid | `M3×6 × 8` | ASA/PETG pilot | Seal only after Stage 3 test |
| `02` → `ID 1` Horn | `M3×6 × 4` | Metal horn M3 | Empty `02` shell first |
| `02` → `ID 2` Casing | `M2×6 × 4` | Servo M2 metal | Active horn `+Y` side |
| `03` → `ID 2` Horns | `M3×6 × 6` | Metal horns M3 | 4 active + 2 diagonal passive |
| `03` → `ID 3` Casing | `M2×6 × 4` | Servo M2 metal | Active horn `+Y` side |
| `04A` → `ID 3` Horns | `M3×6 × 6` | Metal horns M3 | 4 active + 2 diagonal passive |
| `04A` → `ID 4` Casing | `M2×6 × 4` | Servo M2 metal | Plug Cables 4 & 5 first |
| `04B` → `ID 4` Horn | `M3×6 × 4` | Metal horn M3 | Empty `04B` shell first |
| `04B` → `ID 5` Casing | `M2×6 × 4` | Servo M2 metal | Active horn `+Y` side |
| `05A` → `ID 5` Horns | `M3×6 × 6` | Metal horns M3 | 4 active + 2 diagonal passive |
| `05A` → `ID 6` Casing | `M2×6 × 4` | Servo M2 metal | Plug Cables 6 & 7 first |
| `05B` Dovetail Rotor | `M3×6 × 5` | 4 horn + 1 plastic | 1 side lock screw for tool dimple |
| `06A` → `ID 7` Casing | `M2×6 × 4` | Servo M2 metal | Active horn `+Y` side |
| `06B` → `ID 7` Horns | `M3×6 × 4` | Metal horns M3 | 2 diagonal active + 2 diagonal passive |
| `07` Pen Plotter | `M3×6 × 1` | ASA/PETG pilot | Side clamp against pen barrel |
