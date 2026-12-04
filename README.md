<div align="center">

<img src="assets/icon/steps_icon_1024.png" width="120" alt="Steps app icon — a BLDC stator cross-section"/>

# STEPS

**The Actuator Design Studio**

Parametric design, simulation, and manufacturing export for Quasi-Direct Drive robotic actuators.

Rust · Bevy · Native desktop app

</div>

---

**Steps** is a native 3D studio for designing **Quasi-Direct Drive (QDD)** actuators — the BLDC outrunner + single-stage gearbox + integrated FOC driver packages used in legged robots and manipulator joints. Describe the actuator parametrically, watch a live physics testbench spin it, and export a complete fabrication package (STEP, DXF, STL, 3MF, drawings, BOM) ready for CNC, wire-EDM, or 3D printing.

Everything runs locally in one window: geometry is generated from exact involute math (not imported meshes), validation runs on every parameter change, and the testbench integrates the real electromechanical ODEs at 1 ms substeps.

![Steps studio: cutaway exploded view of the QDD-48R9 actuator with the live testbench, spec readouts, and component mass breakdown](assets/icon/screenshot.png)

*The studio with the `QDD-48R9` preset: cutaway + exploded view, live testbench controls, and the per-part mass table.*

## Highlights

- **Four reference presets** — `QDD-36R8` (36 V, 8:1 planetary, the default), `QDD-48R9` (48 V, 9:1 heavy joint), `QDD-24R6` (24 V, 6:1 compact arm), and `QDD-36C15` (36 V, 15:1 cycloidal) — plus full parametric editing and dynamic outer-diameter scaling.
- **Two gearbox architectures** — involute **planetary** (module, pressure angle, helix angle, profile shift, backlash, 2–6 planets) and **cycloidal** (epitrochoid profile, eccentricity, pin/roller sizing, dual-disc phasing).
- **Electromagnetic model, not guesswork** — exact star-of-slots winding factor, NEMA MW 35-C AWG wire table, slot fill, mean turn length, phase R (20 °C and hot), inductance, Kt/Kv, flux densities against the 1.85 T silicon-steel knee, and a lumped thermal model that back-solves the continuous current rating.
- **Reverse synthesis** — give it target continuous/peak torque, speed, bus voltage, and an OD envelope; it searches ratio and lamination candidates and returns a complete design.
- **COTS snapping** — parametric dimensions snap to real hardware: DIN 912 screws, ISO 6700/6800 and miniature bearings, DIN 471/472 circlips, DIN 6325 dowel pins, DIN 6799 E-clips, sintered N52SH block magnets, frameless motor kits, and shaft seals.
- **Real-time validation** — center-distance and equal-spacing assembly conditions, planet tip-to-tip clearance, pinion undercut, bore walls, Lewis tooth bending safety factor, bearing L10h life and moment safety factor, carrier pin shear, coupler slip, mass/inertia breakdown, and DFM readiness — recomputed live as you drag sliders.
- **Watertight CAD kernel** — exact involute external *and* internal gear profiles, helical twist, revolved housings/rotors, bearings, fasteners, alternating N/S magnet poles, driver-board PCB, and verified watertight cutaway sections (`verify_watertight`: closed, manifold, finite, positive volume).
- **Interactive testbench** — kinematic preview, PD step response, sine tracking, and stall/torque-pulse modes with reflected rotor inertia, torque saturation, copper temperature coupling, and live Torque-Speed / Scope / Spec-table plots.
- **Manufacturing pack export** — one click produces a ZIP with AP214 STEP per part *and* full assembly, R2010 DXF drawings, print-compensated STLs, SVG part drawings, a multi-material 3MF, COTS BOM / tolerances / winding CSVs, `SPEC_SUMMARY.md`, and `ASSEMBLY_INSTRUCTIONS.md`.

## The Studio

The UI is a single instrument-style faceplate (chalk background, orange accents):

- **Top bar** — preset picker, `OPEN`/`SAVE` project, export buttons (`MFG PACK (.ZIP)`, `3MF`, `STLS`), view toggles (`CUTAWAY`, `X-RAY`, `GRID`), and camera snaps (`ISO`, `FRONT`, `TOP`, `SIDE`, `FIT`).
- **Left faceplate** — tabbed `CONFIG | ADVANCED | PARTS`: gearbox, motor, housing, materials, manufacturing process, per-part fabrication routes, component layers with per-part visibility, and the resolved COTS hardware table.
- **Right faceplate** — testbench controls and the Torque-Speed curve, live scope, and spec table.
- **3D stage** — orbit/pan/zoom camera, exploded views, cutaway sections, X-ray housing, hover picking with a per-part HUD card (role, material/SKU, fab route, mass), and animated magnet/electrical-phase motion.

### Viewport controls

| Input | Action |
|---|---|
| Left-drag | Orbit |
| Right-drag, middle-drag, or Shift + left-drag | Pan |
| Scroll / trackpad | Zoom |
| `F` | Fit view |

## Manufacturing Pack Contents

| Path | Contents |
|---|---|
| `step/` | AP214 STEP per part + `<design>_assembly.step` (manifold B-Rep, mm units) |
| `dxf/` | R2010 DXF 2D drawings incl. PCB mechanical outline |
| `stl/` | Binary STL per part + full assembly; shrinkage/hole-expansion compensation applied for printed processes |
| `drawings/` | SVG part drawings |
| `<design>.3mf` | Multi-material 3MF assembly with per-material base colors |
| `<design>.steps.json` | Parametric project file (re-openable in Steps) |
| `bom/bom_cots_hardware.csv` | Resolved COTS hardware BOM |
| `bom/machining_tolerances.csv` | Machining tolerance sheet |
| `bom/winding_and_performance.csv` | Winding and electromagnetic performance data |
| `SPEC_SUMMARY.md` | Full spec summary |
| `ASSEMBLY_INSTRUCTIONS.md` | Step-by-step assembly guide |

STL/3MF compensation (`xy_contour_comp_mm`, `hole_expansion_comp_mm`) is applied **only** for printed fabrication processes (FDM, SLS/MJF, DMLS) and only to exported meshes — the parametric model stays nominal.

## Getting Started

### Prerequisites

- **Rust 1.85+** (the crate uses edition 2024)
- A GPU/driver supported by `wgpu` (macOS Metal, Vulkan, DX12)
- First-class on **macOS**; other desktop platforms build with the standard Bevy/wgpu requirements

### Run

```bash
cargo run --release
```

The window opens at 1480×920 (minimum 1120×700, landscape enforced) building the `QDD-36R8` preset.

### macOS app bundle

```bash
scripts/package_macos.sh            # → ./Steps.app (release build, Info.plist, icon, ad-hoc codesign)
scripts/package_macos.sh MySteps.app  # custom output path
```

### Tests and lints

```bash
cargo test
cargo clippy --all-targets -- -D warnings
```

The test suite covers export fidelity (STL read-back, 3MF/JSON round-trips, STEP AP214 structure with dangling-reference detection), DXF/manufacturing-pack ZIP contents, geometry invariants, and kinematics.

## Project Files

Designs serialize to `.steps.json` (serde JSON of the full parametric `ActuatorDesign`, including manufacturing params and per-part process matrix). Use `OPEN`/`SAVE` in the top bar, or reuse the format programmatically via `save_project_json` / `load_project_json`.

## Architecture

```
src/
├── design/     # Parametric model: params, presets, electromagnetics (emag), COTS library, validation
├── geometry/   # CAD kernel: involute profiles, gearbox/motor/PCB solids, B-Rep trees, TriMesh + watertight checks
├── sim/        # Kinematics solver, 1 ms-substep testbench dynamics, torque-speed analytics
├── export/     # STEP (AP214), DXF (R2010), STL, 3MF, SVG drawings, BOM CSVs, project JSON, ZIP pack
└── app/        # Bevy app: viewport, camera, picking, materials, egui UI, project I/O
```

Units and conventions: geometry is modeled in **millimeters, Z-up**; the Bevy stage renders in **meters, Y-up**; electrical values are per-phase with the bus voltage and modulation ceiling checked at validation time.

## Status

Steps is an active design/research tool. The physics and validation models are deliberately conservative but simplified (lumped thermal, Lewis bending, quasi-static bearing life) — treat outputs as design guidance and verify critical hardware independently before fabrication. See `docs/audit.md` for the internal technical-audit brief.

---

<div align="center">

Built with Rust, <a href="https://bevy.org">Bevy</a>, and egui.

</div>
