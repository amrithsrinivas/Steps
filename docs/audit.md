You are conducting a **strictly read-only technical audit** of the **Steps** Rust codebase (a parametric QDD robotic actuator CAD, physics simulation, and manufacturing-pack export application built with Bevy and `bevy_egui`).

**Hard Rules:**
- **Read-only only:** Do NOT edit, create, or delete any files, and do NOT modify workspace state. You may read files, search with `rg`, and run read-only `cargo check` / `cargo test` if helpful to inspect behavior, but report only what you directly verify in code or tool output.
- **Evidence-based:** Every finding MUST cite exact file paths, line ranges, symbol names, and the exact formula, allocation, or control-flow issue observed. Never speculate or cite unverified code.
- **Anti-noise / Anti-overengineering:** Do not recommend stylistic churn, speculative abstractions, or splitting coherent modules into dozens of tiny files. Every recommendation must solve a measurable performance bottleneck, a concrete mathematical/physical error, or a genuine maintainability/extensibility hazard.

---

### Repository Map to Audit
- `Cargo.toml`, `src/lib.rs`, `src/main.rs`
- `src/design/`: `mod.rs`, `params.rs`, `presets.rs`, `cots.rs`, `emag.rs`, `validate.rs`
- `src/geometry/`: `mod.rs`, `tri_mesh.rs`, `extrude.rs`, `brep.rs`, `involute.rs`, `gearbox.rs`, `motor.rs`, `pcb.rs`, `parts.rs`
- `src/sim/`: `mod.rs`, `kinematics.rs`, `testbench.rs`, `analytics.rs`
- `src/export/`: `mod.rs`, `project.rs`, `bom.rs`, `stl.rs`, `threemf_export.rs`, `dxf_export.rs`, `drawing_svg.rs`, `step.rs`, `pack.rs`
- `src/app/`: `mod.rs`, `state.rs`, `material.rs`, `theme.rs`, `widgets.rs`, `io.rs`, `viewport.rs`, `ui.rs`

---

### Audit Scope & Specific Questions

#### 1. Optimizations (CPU, GPU, and Memory)
Inspect rendering, geometry generation, picking, simulation, UI redraws, and export pipelines for wasted work, excess allocations, or GPU bottlenecks:
1. **GPU & Rendering (`src/app/viewport.rs`, `src/app/material.rs`, `src/geometry/tri_mesh.rs`, `src/geometry/parts.rs`):**
   - Check draw-call batching vs unshared `Handle<Mesh>` / `Handle<StandardMaterial>` instances (e.g., individual pole/bolt/gear entities vs mesh/material reuse).
   - Audit X-ray / alpha-blending overdraw, shadow-caster cost on high-poly subassemblies, and whether every opaque/translucent part needs shadows or high tessellation density in the live viewport.
   - Check `to_bevy_mesh` vertex deduplication / index size (`u32` vs `u16`), triangle counts across presets/sizes, and memory footprint of cached `TriMesh` + Bevy `Mesh` + `PartCadSpec` data held simultaneously in RAM.
   - Inspect per-frame material mutations (e.g., winding phase color/emissive updates) and whether Bevy change-detection / GPU buffer uploads trigger unnecessary pipeline work.
2. **Per-Frame CPU Loops (`src/app/viewport.rs`, `src/app/ui.rs`, `src/sim/testbench.rs`, `src/sim/analytics.rs`):**
   - Profile conceptually `hover_part_picking_system` (brute-force per-triangle CPU raycasting over visible meshes on cursor move / idle frames, matrix inversions, `AABB` caching, whether picking runs unnecessarily when the mouse hasn't moved and no parts are moving).
   - Check slider drag behavior: does dragging a UI parameter rebuild the entire CAD assembly (`build_assembly`), `PartCadSpec` B-Rep trees, validation, and Bevy meshes synchronously every frame on the main thread, or is it debounced/incremental/async?
   - Inspect `ui.rs` for per-frame `String` / `Vec` allocations, plot curve recomputations, validation calls, or non-cached derived values in `egui` hot loops.
3. **Export Memory & CPU (`src/export/`):**
   - Check redundant assembly rebuilds (`build_assembly` / `validate_design` called repeatedly across STL/3MF/DXF/STEP/BOM/ZIP pack generation) and peak memory during ZIP packaging (`pack.rs`) and STEP B-Rep generation (`step.rs`).

#### 2. Math & Physical Realism
Verify equations, unit conversions, constants, boundary conditions, and numerical stability across the codebase:
1. **Electromagnetics (`src/design/emag.rs`):**
   - Verify winding factor ($k_w$ via star-of-slots), coil turns, parallel paths, wire gauge / strand bundling, slot fill factor, mean turn length (including end-turns), phase resistance $R_{ph}$ (line-to-line vs per-phase $K_t$, $K_v$, and $I^2R$ consistency!), phase inductance $L_{ph}$, back-EMF / DC bus voltage ceiling ($V_{bus}$ vs modulation limit, e.g., SVPWM vs trapezoidal), $K_t$ formula, core/iron loss assumptions, and reverse synthesis (`synthesize_from_requirements`).
   - Identify any hidden fudge factors, double-counted phase factors ($1.5\times$ / $\sqrt{3}$ / $\frac{3}{2}$), or physically impossible operating points that pass validation unchecked.
2. **Gearbox Geometry & Kinematics (`src/geometry/involute.rs`, `src/geometry/gearbox.rs`, `src/sim/kinematics.rs`, `src/design/validate.rs`):**
   - **Planetary:** Verify center distance vs module & tooth count, profile shift / addendum modification, undercut limits, ring-gear internal involute geometry & tip/root interference, planetary phasing condition $(Z_s + Z_r) / N_p$, planet-to-planet collision checks, and helical gear mesh axial/helix consistency + axial thrust reflection.
   - **Cycloidal:** Verify epitrochoid / equidistant curve parameterization, pin-circle radius, eccentricity $e$, roller pin radius $r_r$ vs profile undercut/cusp condition, dual-disc $180^\circ$ phasing, output pin hole size ($r_{hole} = r_{pin} + e$), kinematics sign & speed ratio ($1 : N_{lobes}$), and absence of geometric penetration throughout $0..2\pi$.
   - Verify coordinate transformations between Z-up CAD (`mm`) and Y-up Bevy (`m`), plus kinematic angular velocity ratios and rolling contact spin signs on planets/cycloidal discs.
3. **Dynamics, Thermal, Structural & COTS Fits (`src/sim/testbench.rs`, `src/sim/analytics.rs`, `src/design/validate.rs`, `src/design/cots.rs`):**
   - Verify testbench ODE integration (timestep clamping, stability at low inertia / high stiffness / high gain, reflected rotor inertia $J_{refl} = J_m N^2$, torque saturation, regenerative power / bus limits).
   - Verify lumped thermal model (thermal resistance $R_{th}$ / capacitance $C_{th}$, copper temperature coefficient $\alpha_{Cu} \approx 0.00393\,\text{K}^{-1}$ coupling back into $R(T)$ and torque/losses).
   - Verify stress/safety calculations (gear tooth bending / contact stress, carrier pin shear/bearing PV or dynamic load rating $C$, rotor back-iron saturation check) and dimensional/tolerance stacks across `cots.rs`, `gearbox.rs`, `motor.rs`, `parts.rs` (axial stack-up, circlip/E-clip grooves, H7/h6/m6 fits, printing shrinkage compensation signs and hole vs contour behavior across STL/STEP/DXF).

#### 3. Refactoring, Extensibility, and Codebase Accessibility
Evaluate how well future engineering/agentic sessions can safely navigate, extend, and verify the codebase **without fracturing cohesive logic**:
1. **Single Source of Truth & Coupling:**
   - Identify duplicated geometric or mechanical derivations where changing one dimension in `design/` requires manually updating matching offsets in `geometry/`, `export/`, or `viewport.rs` (for example, Z-bounds, radial clearances, bearing seats, or cutaway angles).
   - Check coordinate/unit boundaries (`mm` vs `m`, `deg` vs `rad`, Z-up vs Y-up, peak vs RMS vs phase-to-neutral electrical conventions) for implicit assumptions that aren't encoded in types or docstrings.
2. **Cohesion vs Bloat (Balanced Refactoring):**
   - Identify genuinely oversized or mixed-concern files/functions (likely candidates: `ui.rs`, `parts.rs`, `step.rs`, `viewport.rs`, `validate.rs`) and propose **clean, domain-aligned seams** (e.g., separating state/panels, CAD primitive helpers, picking vs render sync, shared envelope structs) that **preserve locality of related logic** rather than scattering small helpers across many files.
   - Explicitly flag any places where an existing abstraction is *already* over-complicated or hard to trace, and where collapsing or unifying variants would improve clarity.
3. **Documentation & Test Gaps:**
   - Pinpoint missing module-level architecture docs, undocumented physical equations/invariants, magic constants with no cited origin, and critical behaviors lacking regression tests (especially kinematic/physics edge cases, extreme OD bounds, or export fidelity).

---

### Required Output Format

Organize your report into four sections:

1. **Executive Summary**
   - Top 5 highest-impact findings across all three pillars (Performance, Math/Physics, Architecture).
2. **Section 1: Performance & Resource Optimization Findings**
   - Ordered `P0` -> `P2` (Impact on FPS, RAM, build/export latency).
   - For each: `[Severity] Title`, `Location` (`file:line` + symbol), `Observed Issue`, `Measured/Estimated Impact`, `Recommended Fix`.
3. **Section 2: Mathematical & Physical Realism Audit**
   - Ordered `Critical` (physically wrong / misleading output or broken geometry) -> `Minor` (approximations worth refining).
   - Show the exact code formula alongside the corrected physical/mathematical derivation and boundary cases.
4. **Section 3: Refactoring & Maintainability Plan**
   - Concrete, phased refactoring blueprint that **avoids over-fragmentation** (specify what should be consolidated or extracted, what should stay together, which invariants need docstrings/shared structs, and what regression tests to add first).
