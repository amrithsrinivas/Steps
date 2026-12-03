# Steps — Robotic Actuator Design, Simulation & Export Studio

**Steps** is a native Rust/Bevy 3D parametric CAD, electromechanical simulation, and manufacturing export application for designing **Quasi-Direct Drive (QDD)** robotic actuators (BLDC outrunner + single-stage planetary gearbox + integrated FOC driver board).

## Features

- **Initial Reference Actuator (`QDD-36R8`):** 36 V bus, 8:1 planetary stage (15/45/105 teeth, 3 planets, ~33.3 Nm peak / ~13.3 Nm continuous output, 455 RPM no-load), plus `QDD-48R9` and `QDD-24R6` presets and dynamic outer-diameter scaling.
- **Real-Time Validation:** Checks center-distance ($Z_r = Z_s + 2 Z_p$), equal-spacing assembly condition, planet tip-to-tip clearance, pinion undercut risk, bore walls, and component mass/inertia.
- **Watertight CAD Geometry Kernel:** Exact involute external & internal gear profiles, helical twist, revolved housings/rotors, bearings, fasteners, alternating N/S magnet poles, integrated FOC driver board, and watertight cutaway section views.
- **Interactive Testbench:** 1000 Hz sub-stepped kinematic, step-response (PD), sine-tracking, and stall/torque-pulse thermal simulation with live `egui_plot` Torque-Speed and Scope charts.
- **Export:** Multi-object `.3mf` assemblies, watertight binary `.stl` parts folder + `spec_summary.md`, and `.steps.json` project files.

## Run

```bash
cargo run --release
```

Run tests and lints:

```bash
cargo test
cargo clippy --all-targets -- -D warnings
```
