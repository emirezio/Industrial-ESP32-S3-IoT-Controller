<p align="center">
  <img src="assets/overture.png" alt="Industrial ESP32-S3 IoT Controller — 4-Layer KiCad 10 DIN-Rail Hardware" width="100%" />
</p>

<p align="center">
  <a href="manufacturing/esp32s3_industrial_iot_schematic.pdf">Schematic (PDF)</a>
  &nbsp;·&nbsp;
  <a href="mechanical/din_rail_enclosure_4mod.step">3D Enclosure (STEP)</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/gerbers">Gerbers &amp; Drill</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/esp32s3_industrial_iot_bom.csv">BOM</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/esp32s3_industrial_iot_cpl.csv">CPL</a>
  &nbsp;·&nbsp;
  <a href="README_TR.md">Türkçe</a>
</p>

---

An industrial **ESP32-S3** field controller engineered end-to-end in **KiCad 10** and **Build123d** — combining a wide-input **12–24 V** synchronous buck power stage, **3 kVDC** galvanically isolated **RS485** and **CAN-Bus** transceivers, **4×** bidirectional optocoupled digital inputs, **2× 10 A** relay outputs, multi-stage **TVS** surge protection, and a **4-module EN 60715 / EN 43880 DIN-rail** mechanical housing. Every net is traced from analytical sizing and zero-warning schematic capture down to a zero-violation four-layer copper layout and interference-checked B-Rep enclosure.

<img src="assets/en_I.svg" alt="I — Architecture &amp; Power" width="100%" />

Factory-floor rails rarely stay nominal. The front-end accepts **10.8–30 V DC** (nominal **12–24 V**) through a `1.5 A` resettable PPTC fuse (`F1`), bidirectional `SMBJ33CA` surge clamping (`D1`), and an `SS36` reverse-polarity barrier (`D2`) before feeding a Texas Instruments **`LMR36510ADDA`** (`4.2–65 V`, `400 kHz`) synchronous buck converter coupled to a shielded `22 µH` Bourns `SRN6045TA` inductor (`L1`). Downstream, a dedicated **`AMS1117-3.3`** linear stage (`U2`) filters switching ripple ahead of the **ESP32-S3-WROOM-1** RF domain, while native USB-JTAG/CDC service access enters through a **`PRTR5V0U2X`** ESD-clamped USB Type-C receptacle (`J2`).

<p align="center">
  <a href="manufacturing/esp32s3_industrial_iot_schematic.pdf">
    <img src="assets/schematic_overview.png" alt="A2 Six-Block Industrial Schematic" width="100%" />
  </a>
</p>

| Domain | Topology / Silicon | Analytical & Operating Envelope |
| :--- | :--- | :--- |
| **Primary Field Input** | `F1` (`1.5 A` PPTC) · `D1` (`SMBJ33CA`) · `D2` (`SS36`) | `10.8–30 V DC` continuous (`600 W` IEC surge clamp, reverse-polarity safe) |
| **5 V Main Buck Rail** | `LMR36510ADDA` (`400 kHz`) + `22 µH` `SRN6045TA` | `5.02 V @ 1.0 A` &nbsp;·&nbsp; $\Delta I_L = 0.464\text{ A}_{\text{pp}}$ &nbsp;·&nbsp; `2.11×` $I_{\text{sat}}$ margin &nbsp;·&nbsp; `5.62 mVpp` ripple |
| **3.3 V RF & Logic Rail** | `AMS1117-3.3` + `22 µF` low-ESR MLCC bank | `3.30 V @ 0.40 A` &nbsp;·&nbsp; $P_D = 0.78\text{ W}$ &nbsp;·&nbsp; $T_j = 91.8\text{ }^\circ\text{C}$ at `45 °C` cabinet ambient |
| **Wireless & Compute** | `ESP32-S3-WROOM-1` + `PRTR5V0U2X` USB-C | Dual-core Xtensa LX7 (`240 MHz`), Wi-Fi / BLE 5, native USB-JTAG/CDC, `RESET` & `BOOT` |

<img src="assets/en_II.svg" alt="II — Galvanic Isolation" width="100%" />

Three physical copper-free moats (`3.6–4.0 mm` wide across all four copper layers) partition the board into four galvanic domains so ground loops, contactor arcs, and long-line transients never cross into the MCU core:

- **3 kVDC Isolated RS485 & CAN-Bus (`U5`, `U6`, `U7`)** &nbsp;·&nbsp; An onboard **`CRE1S0505SC`** isolated `5 V → +5VP` converter powers the secondary island (`GND2`), driving an **`ISO3082DW`** half-duplex RS485 transceiver (`J3`, protected by asymmetric **`SM712`** TVS `D5`, `10 Ω` pulse resistors, fail-safe bias, and `120 Ω` termination jumper `J7`) alongside an **`ISO1050DUB`** high-speed CAN transceiver (`J4`, protected by **`PESD1CAN`** `D6` and `120 Ω` jumper `J8`).
- **4× Bidirectional 12–24 V AC/DC Digital Inputs (`U8–U11`)** &nbsp;·&nbsp; Four **`TLP184`** anti-parallel LED optocouplers (`J5`) accept either **PNP (sourcing)** or **NPN (sinking)** industrial sensors without rewiring, guarded by `3.3 kΩ / 0.5 W` `1206` current limiters, back-side **`SMBJ36CA`** surge diodes (`D7–D10`), per-channel status LEDs (`LD4–LD7`), and hardware `1 kΩ / 100 nF` RC debounce filters.
- **2× 10 A / 250 VAC Relay Outputs (`K1`, `K2`)** &nbsp;·&nbsp; Dual **`Omron G5Q-1A`** SPST-NO relays (`J6`) switch inductive AC/DC loads across a dedicated `4.0 mm` creepage trench, with **`AO3400A`** low-$R_{\text{DS(on)}}$ MOSFET coil drivers, `1N4148W` flyback clamps, coil LEDs (`LD8`, `LD9`), and **`SMBJ36CA`** contact arc suppressors (`D13`, `D14`).

<img src="assets/en_III.svg" alt="III — Four-Layer Copper" width="100%" />

Laid out on a **`72.0 × 90.0 mm`** four-layer stackup (`123` footprints, `347` pins, `100` nets, `1,111` octilinear track segments, `218` vias), the board places field terminals along the North (`J5`, `J6`) and South (`J1`, `J3`, `J4`) `5.08 mm` edges to match standard DIN cabinet wiring ducts, while keeping the West edge completely clear of copper across all four layers beneath the `ESP32-S3-WROOM-1` PCB trace antenna.

<p align="center">
  <img src="assets/pcb_showcase.png" alt="4-Layer Front &amp; Back Raytraced PCB Showcase" width="100%" />
</p>

| Layer / Netclass | Assignment & Reference Planes | Width / Clearance Rules |
| :--- | :--- | :--- |
| **`F.Cu`** *(Layer 1)* | High-speed signals, `USB_DIFF` (`90 Ω` routed pair), short buck switching loop | `0.22–1.25 mm` tracks |
| **`In1.Cu`** *(Layer 2)* | Split solid reference planes: logic **`GND`** & isolated fieldbus **`GND2`** | `≥ 3.6 mm` inter-domain moat |
| **`In2.Cu`** *(Layer 3)* | Split power planes: **`+3V3`** (MCU/logic), **`+5V`** (coils/LDO), **`+5VP`** (isolated bus) | `0.30 mm` zone clearance |
| **`B.Cu`** *(Layer 4)* | Secondary octilinear routing, stitched `GND`/`GND2` pours, field **`SMBJ`** TVS array | `0.35 mm` board-edge pullback |
| **Netclasses** | `RELAY_10A` (`1.25 mm` / `0.40 mm`) · `POWER_HV` (`0.60 mm` / `0.30 mm`) · `POWER_5V` (`0.45 mm` / `0.25 mm`) | `0.60 / 0.30 mm` through-vias |

<img src="assets/en_IV.svg" alt="IV — DIN-Rail Mechanics" width="100%" />

To ensure true ECAD-MCAD closure rather than a bare board outline, the repository includes a parametric **Build123d / OpenCASCADE** enclosure assembly ([din_rail_enclosure_4mod.py](mechanical/din_rail_enclosure_4mod.py)) adhering to **EN 60715** (`35 × 7.5 mm` top-hat DIN rail) and **EN 43880** (`4-Module` stepped distribution profile, `76.8 × 99.8 × 49.0 mm` overall envelope). Four integral `Ø7.2 mm` interior bosses align directly with KiCad mounting holes `H1–H4` (`4.5 / 67.5 mm × 14.5 / 75.5 mm`), providing `6.2 mm` under-board clearance for bottom-side `SMBJ` TVS packages and clamping the populated PCB via four **ISO 4762 M3×6** socket-head cap screws.

<p align="center">
  <img src="assets/enclosure_showcase.png" alt="4-Module EN 60715 DIN-Rail Enclosure &amp; Quarter-Section Audit" width="100%" />
</p>

<img src="assets/en_V.svg" alt="V — Verification &amp; Fabrication" width="100%" />

Every deliverable in `manufacturing/` and `mechanical/` is generated deterministically from source scripts and verified against native **KiCad 10** (`kicad-cli`) and **OpenCASCADE** (`BRepCheck_Analyzer`) kernels:

| Verification Gate | Command / Kernel | Result |
| :--- | :--- | :--- |
| **Schematic ERC** | `kicad-cli sch erc --severity-all` | **0 Errors · 0 Warnings** (`erc_clean = true`) |
| **4-Layer PCB DRC** | `kicad-cli pcb drc --refill-zones --schematic-parity --severity-all` | **0 Violations · 0 Unconnected · 0 Parity Issues** |
| **3D B-Rep & Fit Audit** | OpenCASCADE `BRepCheck_Analyzer` + Pairwise Interference Graph | **7 / 7 Valid Solids · `0.0 mm³` Overlap · `0` Floating Parts** |

```text
.
├── esp32s3_industrial_iot.kicad_pro       # KiCad 10 project & netclass constraints
├── esp32s3_industrial_iot.kicad_sch       # A2 6-block schematic (123 components, 0 ERC)
├── esp32s3_industrial_iot.kicad_pcb       # 4-layer 72×90 mm DIN-rail PCB (0 DRC, 0 unconnected)
├── sym-lib-table / fp-lib-table           # Deterministic KiCad 10 library tables
├── scripts/
│   ├── generate_schematic.py              # Programmatic A2 schematic generator
│   └── generate_pcb.py                    # Netclass-aware 4-layer placement & octilinear router
├── manufacturing/
│   ├── esp32s3_industrial_iot_schematic.pdf
│   ├── esp32s3_industrial_iot_bom.csv     # Bill of Materials
│   ├── esp32s3_industrial_iot_cpl.csv     # Pick-and-Place centroid positions (mm)
│   ├── esp32s3_industrial_iot_pcb.step    # 3D ECAD board assembly (ISO 10303-21 STEP)
│   ├── pcb_top_3d.png / pcb_bottom_3d.png / pcb_iso_3d.png
│   └── gerbers/                           # RS-274X Gerbers (F/In1/In2/B.Cu, Mask, Paste, Silk) + Excellon .drl
└── mechanical/
    ├── din_rail_enclosure_4mod.py         # Parametric Build123d EN 60715 / EN 43880 4-module housing
    ├── din_rail_enclosure_4mod.step       # Multi-solid 3D CAD assembly (housing, PCB, lid, 4× M3×6 SHCS)
    └── din_rail_enclosure_4mod.stl        # Mesh export for rapid prototyping
```

```bash
# Re-verify schematic ERC, regenerate PCB, run full DRC + parity check, and export Gerbers
python3 scripts/generate_schematic.py
kicad-cli sch erc --severity-all esp32s3_industrial_iot.kicad_sch

python3 scripts/generate_pcb.py
kicad-cli pcb drc --refill-zones --schematic-parity --severity-all esp32s3_industrial_iot.kicad_pcb
```

---

<sub>
  Designed &amp; engineered by <b><a href="https://github.com/emirezio">Emir Ghasemi</a></b> &nbsp;·&nbsp; <a href="https://emirezio.github.io/CV/">Curriculum Vitae</a> &nbsp;·&nbsp; <a href="https://www.linkedin.com/in/emir-ghasemi-93b742416/">LinkedIn</a> &nbsp;·&nbsp; Released under the <a href="LICENSE">MIT License</a>.
</sub>
