# Steps — Technical Audit Report

**Scope:** Complete codebase audit across `src/design/`, `src/geometry/`, `src/sim/`, `src/export/`, and `src/app/` (~22,072 LOC across 38 Rust files).  
**Baseline Verification:** `cargo test` passes (`34 passed; 0 failed` in 9.14s debug). No source code was modified during this audit.

---

## Executive Summary

Across all three audit pillars (Performance, Math/Physics Realism, and Architecture/Maintainability), the **5 highest-impact findings** are:

1. **[Critical — Math/Physics] Electromagnetics & Voltage/Loss Convention Mismatch + Uncoupled Thermal Model (`src/design/emag.rs`, `src/design/params.rs`, `src/sim/analytics.rs`, `src/sim/testbench.rs`)**
   - The motor model mixes FOC peak-phase $I_q$ equations ($K_t = \frac{3}{2}\cdot 2 N_{\text{ph}} k_w B R L$, $P_{\text{cu}} = 1.5 I^2 R_{\text{ph}}$) with brushed-DC / 6-step trapezoidal voltage equations ($K_e = K_t$, $I_{\max} = (V_{\text{bus}} - K_e\omega)/(2 R_{\text{ph}})$), introducing a $\frac{2}{\sqrt{3}}$ ($+15.5\%$) speed ceiling error under SVPWM or a $25\%$ copper-loss undercount under 6-step.
   - `analytics.rs:44` double-counts winding factor $k_w$ when `auto_sync_emag` is on (and breaks $K_t = K_e$); `emag.rs:205` double-counts active conductors ($2\times$ $K_t$) on `ToroidalWound` stators; and neither `testbench.rs` nor `analytics.rs` couples copper temperature ($\alpha_{\text{Cu}} = 0.00393\,\text{K}^{-1}$) back into $R(T)$, causing a **~29–41% steady-state loss/temperature discrepancy** against `emag.rs`.
2. **[Critical — CAD/Manufacturing Geometry] Print Compensation Inversion, Twisted Helical Dowel Holes, and Non-Manifold Helical STEP Exports (`src/geometry/brep.rs`, `src/geometry/gearbox.rs`, `src/export/step.rs`, `src/export/stl.rs`, `src/export/threemf_export.rs`)**
   - `ExtrudedCadPart` / `RevolvedCadPart` (`brep.rs:145, 223, 319`) double-count `xy_contour_comp_mm` in `bore_delta = 0.5 * hole_expand_mm - xy_contour_comp_mm` (`+0.32 mm` diametral expansion on FDM instead of `+0.16 mm`), and `RevolvedCadPart::to_tri_mesh` (`brep.rs:221-233`) classifies outer vs. bore surfaces via `r >= r_mid`, **expanding external shaft journals and shrinking internal grooves** on stepped parts.
   - Helical `RingGearInsert` (`gearbox.rs:690-699` + `brep.rs:157-174`) twists straight cylindrical DIN 6325 dowel holes into corkscrews, and `step.rs:528-567` (`emit_tri_brep`) emits unshared `EDGE_CURVE`s per triangle (`T=1, F=0`), producing **invalid non-manifold STEP solids** for all helical gears.
   - `stl.rs:123` applies polymer print compensation to metal CNC/EDM gears in hybrid builds (including built-in preset `Qdd24R6`), while `threemf_export.rs:80,124` never applies compensation at all.
3. **[Critical — Gearbox Kinematics/Geometry] Unshifted Planetary Center Distance with Shifted Teeth & Broken Fastener Kinematics (`src/design/params.rs`, `src/geometry/involute.rs`, `src/geometry/parts.rs`, `src/app/viewport.rs`)**
   - `PlanetaryGearboxParams::carrier_orbit_radius_mm` (`params.rs:188-190`) uses unshifted center distance $a_0 = \frac{m}{2}(Z_s + Z_p)$ while `ring_profile_shift()` (`params.rs:193-195`) uses $x_r = x_s + 2x_p$ (the shifted-center-distance identity). With $x_s > 0$ (all planetary presets and `synthesize_from_requirements`), sun–planet backlash collapses to $0.0035\,\text{mm}$ on `Qdd36R8` and **interpenetrates by $0.046\,\text{mm}$** on synthesized designs.
   - `parts.rs:465-474` bundles rotating rotor-coupler bolts/pins, the rear shaft circlip, front bearing circlip, and ring-insert pins into `endbell_fasteners_mesh` attached to `PartRole::RearEndbell` (`viewport.rs:337`), freezing rotating bolts during animation and exploding front circlips `-56 mm` backward.
4. **[P0 — Performance] Redundant `validate_design` (3× Every Idle Frame, 7× on Slider Drag, 10× per ZIP) + Synchronous Main-Thread CAD Rebuilds & Brute-Force Picking (`src/app/state.rs`, `src/app/ui.rs`, `src/app/viewport.rs`, `src/export/pack.rs`)**
   - `StudioState::assembly_bounds()` (`state.rs:333-335`) caches bounds from `validation.dims` but has **zero callers**; instead `ui.rs:150`, `viewport.rs:551`, and `viewport.rs:620` call `compute_assembly_bounds_m`, running full `validate_design` (including `resolve_cots_bom` + **2×** `analyze_stator_emag`) **3× every frame**.
   - Every slider drag frame synchronously rebuilds all ~65k–102k triangles, unused `PartCadSpec` B-Rep trees, and crease-split Bevy `Mesh`es on the main thread — even for electrical-only parameters (`V_bus`, `I_peak`, `R_ph`) and `X-RAY` toggles — while `hover_part_picking_system` (`viewport.rs:696-844`) brute-force raycasts all AABB-hit triangles with `Mat4::inverse()` every frame without cursor/camera dirty checks.
5. **[Architecture — Maintainability] Split-Brain CAD Representations, Duplicated Axial Stack-Up Formulas, and Monolithic UI/Viewport/STEP Modules (`src/geometry/brep.rs`, `src/app/ui.rs`, `src/app/viewport.rs`, `src/export/step.rs`)**
   - `UnifiedRevolvedPart` (`brep.rs:299-345`) requires two separate descriptions of the same part (one for STEP/cutaway, one for full viewport/STL), causing silent divergence (missing cooling grooves/encoder pocket in STL `RotorBell`; missing holes/standoffs in cutaway).
   - Core Z-stack dimensions (`driver_bay_mm`, `z_endbell_bot`, `z_carrier_top`, mounting/ring/carrier PCDs) are copy-pasted across 4–5 files with active numerical drift, and `ui.rs` contains a single 2,077-line function (`studio_ui_system`, `L81-2158`).

---

## Section 1: Performance & Resource Optimization Findings

### `[P0]` Full `validate_design` Executed 3× Every Frame (7× on Slider Drag, 10× per ZIP Export)
- **Location:** `src/app/state.rs:333-335, 400-403` (`StudioState::assembly_bounds`, `compute_assembly_bounds_m`); `src/app/ui.rs:150` (`studio_ui_system`); `src/app/viewport.rs:551` (`orbit_camera_system`); `src/app/viewport.rs:620` (`draw_reference_grid`); `src/design/validate.rs:423, 788`; `src/design/cots.rs:777`; `src/geometry/parts.rs:234, 478, 487`; `src/geometry/pcb.rs:28`; `src/sim/analytics.rs:37`; `src/export/pack.rs:33-97`.
- **Observed Issue:**
  - `StudioState::assembly_bounds(&self)` (`state.rs:333-335`) already exists to compute bounds from cached `&self.validation.dims`, but has **zero callers**. Instead, `ui.rs:150`, `viewport.rs:551`, and `viewport.rs:620` call `compute_assembly_bounds_m(&studio.design, studio.explode_factor)`, which runs `validate_design(design)` on every frame solely to read `dims.housing_od_mm`.
  - Internally, each `validate_design` call runs `resolve_cots_bom` (which calls `analyze_stator_emag` at `cots.rs:777`) and then calls `analyze_stator_emag` a **second time** at `validate.rs:788`, plus allocates `Vec<ValidationIssue>` with formatted `String`s and drops the entire report.
  - On a single slider-drag tick (`design_changed = true`), `validate_design` runs **7 times** (`state.rs:225`, `analytics.rs:37`, `ui.rs:150`, `parts.rs:234`, `pcb.rs:28` ×2, `viewport.rs:551`, `viewport.rs:620`), executing `analyze_stator_emag` **14+ times** (15× when dragging the Kv bias slider at `ui.rs:676`).
  - During `export_manufacturing_pack_zip` (`pack.rs:23-108`), `validate_design` runs **9–10 times** (`io.rs:157`, `step.rs:1136`, `stl.rs:139`, `drawing_svg.rs:12`, `bom.rs:19, 450, 642, 710`, `project.rs:34`, `analytics.rs:37`) — executing `analyze_stator_emag` up to **20 times**.
- **Measured/Estimated Impact:** Unnecessary per-frame heap allocations (`Vec`/`String`) and repeated O(catalog) + star-of-slots + AWG search loops on every single frame at 60–120 Hz, plus multiplied CPU work during slider interaction and ZIP packaging.
- **Recommended Fix:**
  1. Delete `compute_assembly_bounds_m` and replace all 3 per-frame callers with `studio.assembly_bounds()`.
  2. Compute `let emag = analyze_stator_emag(design);` once in `validate_design` and pass `&emag` into `resolve_cots_bom(design, housing_id, &emag)`.
  3. Pass `&ValidationReport` (and `&PerformanceSummary`) into `analyze_performance_with_report`, `build_assembly_with_report`, `pcb_mechanical_layout`, and all `export/` entry points (`collect_step_entries`, `collect_stl_entries`, `collect_svg_drawing_entries`, `format_*_csv`, `format_spec_markdown`).

---

### `[P0]` Synchronous Main-Thread Full CAD + Unused B-Rep Rebuild on Every Slider Drag Frame & Non-Geometric Edits
- **Location:** `src/app/widgets.rs:496-506` (`thin_track_slider`); `src/app/ui.rs:272-275, 646, 672, 1133, 1145, 1154, 1239, 1248, 1281, 1987-1994` (`studio_ui_system`); `src/app/viewport.rs:106-360` (`rebuild_assembly_meshes`); `src/geometry/parts.rs:233-766` (`build_assembly`).
- **Observed Issue:**
  - Dragging any slider sets `design_changed = true` → `studio.mesh_dirty = true` on every mouse-move frame (`ui.rs:1987-1994`), triggering `rebuild_assembly_meshes` synchronously on the main thread in the same `Update` tick (`src/app/mod.rs:76-86`).
  - `build_assembly(&studio.design, studio.cutaway)` unconditionally generates all **~64,700 tris** (spur `Qdd36R8`) to **~102,200 tris** (helical, `axial_slices = 10`), runs `earcutr::earcut` on every plate/gear, builds all analytic `PartCadSpec` + `DxfDrawingSpec` (`f64`) trees that the viewport **immediately discards**, and runs crease-splitting normal generation (`TriMesh::to_bevy_mesh(34.0)`) for all 13 parts + submeshes.
  - Even **purely non-geometric edits** set `mesh_dirty = true` and trigger a full 3D rebuild: `Supply Voltage`, `Torque <-> Speed Bias`, `Cont Current`, `Peak Current`, `Phase R`, `STL Contour Comp`, `STL Hole Exp`, `Load Moment Arm`, and toggling `X-RAY` (`ui.rs:272-275`, which only changes 4 `StandardMaterial` handles!).
  - Furthermore, despawning old entities via `commands.entity(e).despawn()` defers GPU/CPU `Mesh` release until command flush, so **old Bevy `Mesh`es + full `GeneratedAssembly` (`TriMesh` + `PartCadSpec`) + new Bevy `Mesh`es** all coexist in RAM during every rebuild.
- **Measured/Estimated Impact:** Multi-tens-of-milliseconds main-thread stalls per drag frame (severe FPS drops to <15–25 FPS on helical/high-tooth presets), ~3× peak transient RAM spike during rebuilds, and wasted rebuilds on electrical/material/X-ray changes.
- **Recommended Fix:**
  1. Split dirty flags into `analysis_dirty`, `material_dirty` (materials & X-ray toggle mutate existing `StandardMaterial` assets in place with zero mesh rebuild), and `mesh_dirty` (only set when geometric parameters change).
  2. Add `BuildOptions { include_cad_specs: bool }` to `build_assembly` so viewport rebuilds skip `PartCadSpec` / `DxfDrawingSpec` construction entirely (saving allocations and f64 contour clones).
  3. During continuous slider drags, either debounce full rebuilds (`~32–50 ms` or rebuild off-thread via `AsyncComputeTaskPool` and swap on completion) and/or reduce interactive preview tessellation (e.g., helical `axial_slices = 4` during drag, `10` on release/export).

---

### `[P0]` Brute-Force Per-Triangle CPU Picking Every Frame With No Idle/Dirty Check or Spatial Pruning
- **Location:** `src/app/viewport.rs:696-844` (`hover_part_picking_system`), `src/app/viewport.rs:875-898` (`ray_intersects_aabb`).
- **Observed Issue:**
  - `hover_part_picking_system` executes on **every frame** when not playing, with **zero dirty check** on `(cursor_pos, cam_tf, explode_factor, mesh_rev, hidden_parts)`. Even when the cursor is stationary on an idle window wake/egui repaint, it re-raycasts every visible part and re-allocates 4 `String`s in `describe_hovered_part` (`viewport.rs:990-1114`).
  - Because actuator parts are concentrically nested, a cursor ray near the center intersects nearly every part's AABB, entering a brute-force linear scan over **tens of thousands of triangles** (`for tri in indices.chunks_exact(3)`, `viewport.rs:795-804`) on every mouse move (60–120 Hz).
  - `ray_intersects_aabb` (`viewport.rs:875-898`) returns `bool` instead of `Option<f32>` (`tmin`), so AABB hits are neither sorted front-to-back nor pruned against `best_opaque.t`.
  - Computes a full 4×4 `tf.to_matrix().inverse()` (`viewport.rs:773`) for every part every frame, even though `PartInstance` transforms are strictly rigid (`scale == Vec3::ONE`) and ~half are `Transform::IDENTITY` at `explode == 0`.
- **Measured/Estimated Impact:** At 65k–102k triangles and 120 Hz pointer polling, CPU picking performs up to **~7M–12M Möller–Trumbore ray-triangle tests/sec** on the main thread during hover sweeps, plus unnecessary idle-frame wake CPU load.
- **Recommended Fix:**
  1. Cache `Local<Option<(Vec2, Transform, f32, u64)>>` (`cursor, cam_tf, explode, mesh_rev`) and early-return immediately when unchanged.
  2. Replace `tf.to_matrix().inverse()` with rigid inverse `let inv_rot = tf.rotation.conjugate(); let local_orig = inv_rot * (world_orig - tf.translation); let local_dir = inv_rot * world_dir;` (skipping when `tf == Transform::IDENTITY`).
  3. Return `Option<f32>` (`tmin`) from `ray_intersects_aabb`, sort candidate meshes ascending by `tmin`, and skip any mesh with `tmin >= best_opaque_t`.
  4. For high-poly parts (`CopperWindings`, `DriverBoard`, `RingGearInsert`, helical gears), build a lightweight flat-array BVH or per-submesh AABB cache on mesh load (or pick against simplified bounding hulls/sub-AABBs first).

---

### `[P1]` Export Pipeline Peak RAM Spike, Double B-Rep/Helical Generation, and Unstreamed ZIP Buffering
- **Location:** `src/export/pack.rs:23-118` (`export_manufacturing_pack_zip_bytes`, `export_manufacturing_pack_zip`); `src/export/step.rs:51-151, 339-342, 528-567, 817-823, 1098-1368`; `src/export/stl.rs:11-32, 50-84, 119-166`; `src/export/threemf_export.rs:13-36, 147-173`.
- **Observed Issue:**
  - `export_manufacturing_pack_zip` buffers the **entire ZIP** in `Cursor<Vec<u8>>` (`pack.rs:27`) before `std::fs::write` (`pack.rs:116`). Simultaneously, `collect_step_entries`, `collect_stl_entries`, `collect_dxf_entries`, and `collect_svg_drawing_entries` each materialize a complete `Vec<(String, Vec<u8>|String)>` in RAM before writing a single byte to the ZIP.
  - `stl.rs:163` builds `combined: TriMesh` (cloning every part + submesh), then `encode_stl_bytes` (`stl.rs:11-32`) allocates a parallel `Vec<stl_io::Triangle>` (50 B/tri) and encodes into a third `Vec<u8>` buffer (50 B/tri).
  - `step.rs` emits every custom part's B-Rep **twice** (standalone `L1099-1109` + `_assembly.step` `L1140-1151`), rebuilds helical gear `TriMesh`es twice (`L339-342, 817-823`), calls `format!(...)` on every entity (`StepWriter::emit(&str)` at `L51-56`), never deduplicates unit directions/origins in `axis2` (`L94-99`), and for helical gears emits ~22 entities + ~22 temporary `String` allocations **per triangle** (`~100k–300k+` STEP entities per gear).
  - `pack.rs:29, 61-65` compresses the already-ZIP-compressed `.3mf` buffer (`threemf_export.rs:170-173`) a second time with `CompressionMethod::Deflated`.
- **Measured/Estimated Impact:** Peak RAM during a helical Manufacturing Pack ZIP easily reaches **50–150+ MB** of transient buffers/strings and multi-second export latency on `IoTaskPool` (which also steals I/O worker threads for CPU-bound work instead of `AsyncComputeTaskPool`).
- **Recommended Fix:**
  1. Stream directly to `ZipWriter::new(BufWriter::new(File::create(path)?))` writing one entry at a time and dropping each part buffer immediately; use `CompressionMethod::Stored` for `.3mf`.
  2. Change `StepWriter` to write directly via `fmt::Write` (`writeln!(&mut self.buf, "#{id}={args};")`) with deduplicated axis/direction IDs, and reuse per-part `CLOSED_SHELL`/product definitions or stream directly.
  3. Move CPU-bound export generation off `IoTaskPool` onto `AsyncComputeTaskPool` (`src/app/io.rs:140`).

---

### `[P1]` `TriMesh::to_bevy_mesh` Per-Vertex Heap Allocations, `Indices::U32` Bloat, and Unreserved Appends
- **Location:** `src/geometry/tri_mesh.rs:47-60, 142-201` (`append_translated`, `to_bevy_mesh`); `src/geometry/extrude.rs:471, 692, 816, 1254`; `src/geometry/parts.rs:301-305`; `src/geometry/motor.rs:764-776`; `src/geometry/pcb.rs:267-760`.
- **Observed Issue:**
  - `TriMesh::to_bevy_mesh` (`tri_mesh.rs:145`) allocates `vec![Vec::new(); self.positions.len()]` — **15,000–35,000 individual heap allocations** per assembly rebuild — recomputes `cad_to_bevy` 3× per triangle (`L149-151`) plus once per output vertex (`L183`), and unconditionally writes `Indices::U32` (`L199`) even though every part has `< 65,535` vertices (`u16` fits every part, halving GPU+CPU index memory).
  - `TriMesh::append_translated` (`tri_mesh.rs:47-60`) never calls `reserve()`, causing repeated buffer reallocations inside 36-slot winding, 42-pole magnet, and 100+ PCB component loops.
  - **Wasted geometry work:**
    - In **cutaway mode**, `motor.rs:764-776` builds and merges all 12–48 magnets into `north_poles`/`south_poles`, and `viewport.rs:248-271` immediately **discards them** and spawns 12–48 individual pole entities (without ever culling any pole against `cutaway_rad`, which is discarded with `let _ = cutaway_rad;` at `viewport.rs:532`!).
    - **Planet bearings (`parts.rs:301-305` + `viewport.rs:325-336`)**: Clones identical `proto` $N_p$ times and runs `to_bevy_mesh(34.0)` + `meshes.add(...)` + `materials.add(...)` **$N_p$ separate times** instead of sharing 1 `Handle<Mesh>` and 1 `Handle<StandardMaterial>`.
    - **`DriverBoard` (`pcb.rs:267-760`)**: Spends **~10,704 triangles** (~16% of the entire actuator!) on an enclosed PCB — including **1,920 triangles** solely on 40 sub-millimeter MCU gull-wing leads (`40 × 48` tris, `pcb.rs:416-439`) and **1,280 triangles** on 40 via pads.
- **Measured/Estimated Impact:** Measurable rebuild latency (tens of thousands of small `Vec` allocs + redundant `to_bevy_mesh` passes), 2× GPU/CPU index buffer size, and +12 to +46 unnecessary cutaway draw calls.
- **Recommended Fix:**
  1. Replace `Vec<Vec<usize>>` in `to_bevy_mesh` with a 2-pass flat CSR array (`offsets: Vec<u32>`, `adj: Vec<u32>`), pre-transform `positions` once, and emit `Indices::U16` when `out_positions.len() <= u16::MAX` (update `hover_part_picking_system` to match both `U16` and `U32`).
  2. Add `reserve()` to `TriMesh::append_translated`.
  3. Remove the redundant 12–48 per-pole cutaway spawn branch in `viewport.rs:248-271` (use the 2 batched North/South meshes in both modes since poles are intentionally 360° unclipped), and share 1 `Handle<Mesh>` / 1 `Handle<StandardMaterial>` across identical orbiting planet bearings.
  4. Simplify interior PCB leads/vias (e.g., 4 lead-bank strips instead of 40 chamfered boxes saves ~1,800 tris with identical visual fidelity at viewport distance).

---

### `[P1]` GPU Shadow-Caster Overdraw, Unshared Materials, and Degenerate X-Ray Transparency Sorting
- **Location:** `src/app/viewport.rs:34-61, 136-352` (`setup_scene`, `rebuild_assembly_meshes`); `src/app/material.rs:14-25` (`make_actuator_material`).
- **Observed Issue:**
  - `NotShadowCaster` is **never used anywhere** in `src/app/`. Every spawned `PartInstance` casts shadows into the 512×512 directional shadow map (`viewport.rs:46-55`), including all translucent X-ray shells (`AlphaMode::Blend`), all 7 enclosed `DriverBoard` SMD submeshes (~10.7k tris), `CopperWindings` (~13.8k tris), `Fasteners`, `Bearings`, and `MagnetPoles`.
  - In X-ray mode, 4 concentric `AlphaMode::Blend` shells (`RingHousing` $\alpha{=}0.14$, `RearEndbell` $\alpha{=}0.16$, `RotorBell` $\alpha{=}0.20$, `RingGearInsert` $\alpha{=}0.25$) sit at `Transform::IDENTITY` (`(0, 0, 0)` when `explode == 0`). Because Bevy sorts transparent meshes by entity origin distance to camera, all 4 shells have **tied sort keys**, causing non-deterministic blend order and up to 4× full-silhouette transparent overdraw.
  - `rebuild_assembly_meshes` creates a fresh `materials.add(make_actuator_material(...))` for every part and submesh (`viewport.rs:156, 189, 208, 224, 240, 243, 305, 331`) with zero deduplication across identical PBR tuples (e.g. `RingHousing`/`RearEndbell`, `Fasteners` base + submesh, identical bearing submeshes).
- **Measured/Estimated Impact:** ~2× unnecessary vertex/rasterization load in the shadow depth pass (50k–100k shadowed tris instead of ~12k outer-envelope tris), extra material bind-group switches, and visual X-ray alpha-sorting artifacts.
- **Recommended Fix:**
  1. Attach `NotShadowCaster` to all X-ray translucent shells and all interior occluded subassemblies (`DriverBoard`, `CopperWindings`, `MagnetPoles`, `Fasteners`, orbiting `Bearings`).
  2. Deduplicate `Handle<StandardMaterial>` in `rebuild_assembly_meshes` via a local `HashMap` keyed on quantized `(rgba, metallic, roughness, is_xray)` (keeping only the 3 animated winding phase materials unique).
  3. Offset X-ray shell sort order (or keep `depth_bias` / `AlphaMode::Blend` order deterministic) and stop casting opaque shadows from translucent shells.

---

### `[P2]` Per-Frame Heap Allocations & Spurious Bevy Change Detection in `ui.rs`, `theme.rs`, `widgets.rs`, and `viewport.rs`
- **Location:** `src/app/theme.rs:35-53`; `src/app/ui.rs:119-120, 176, 1822-1823, 1861-1882, 1946-1984, 2013-2018`; `src/app/widgets.rs:142-160, 291, 315, 320`; `src/app/viewport.rs:612, 672-691`.
- **Observed Issue:**
  - `theme.rs:35-53` (`font_sans_medium`, `font_sans_bold`, `font_mono_medium`, `font_mono_semibold`) construct `FontFamily::Name("...".into())` (a fresh `Arc<str>` heap allocation) on **every widget call** (dozens/frame).
  - `ui.rs:1861-1882` runs `decimate_minmax_series(&studio.testbench.history, 120, ...)` **4 times per frame** (even when paused), allocating 4 `Vec<[f64; 2]>` every frame; `ui.rs:1822-1823` clones cached torque-speed `Vec`s every frame; `ui.rs:1946-1984` + `widgets.rs:291,315,320` allocate ~30 `String`s/frame for the hero telemetry strip; `ui.rs:119-120` re-checks font loading every frame despite `studio.theme_installed`.
  - Unconditional `ResMut` / `Mut` writes trigger Bevy change detection every tick even when idle: `orbit_camera_system` writes `*tf = rig.compute_transform();` unconditionally (`viewport.rs:612`), `studio_ui_system` writes `camera.is_active` and `camera.viewport` unconditionally (`ui.rs:2013-2018`), and `manage_power_mode` overwrites `*winit_settings` unconditionally (`viewport.rs:672-691`).
- **Measured/Estimated Impact:** Minor-to-moderate CPU overhead (~0.2–0.8 ms/frame) and unnecessary Bevy ECS change-detection propagation / GPU camera uniform re-uploads on idle frames.
- **Recommended Fix:**
  1. Cache `FontFamily::Name` values in `static LazyLock<FontFamily>` in `theme.rs`.
  2. Guard `*tf`, `camera.viewport`, and `*winit_settings` writes with equality/epsilon checks (`if *tf != next_tf { *tf = next_tf; }`).
  3. Cache decimated `LiveScope` series keyed on `(history.len(), sim_time_s)` so paused frames perform zero decimation.

---

## Section 2: Mathematical & Physical Realism Audit

### `[Critical]` Mutually Inconsistent 3-Phase BLDC/PMSM Electrical Conventions ($K_t$, $K_v$, $V_{\text{bus}}$ Ceiling, $R_{\text{ph}}$, $P_{\text{cu}}$)
- **Location:** `src/design/emag.rs:204-215, 294-296`; `src/design/params.rs:681-693`; `src/sim/analytics.rs:44, 118, 122-139`; `src/sim/testbench.rs:157-159, 186-190, 210`.
- **Code Formulas Observed:**
  ```rust
  // emag.rs:205, 213-214
  let kt_per_turn = kw * 2.0 * series_coils * airgap_flux_b_t * rg_m * l_m * 1.5;
  let derived_kt = (kt_per_turn * turns_per_coil as f32).max(0.01);
  let derived_kv = (60.0 / (std::f32::consts::TAU * derived_kt)).clamp(15.0, 500.0);

  // params.rs:681-693
  pub fn kt_nm_per_a(&self) -> f32 { 60.0 / (2.0 * PI * self.kv_rpm_per_v.max(1.0)) }
  pub fn ke_v_per_rad_s(&self) -> f32 { self.kt_nm_per_a() }
  pub fn line_resistance_ohm(&self) -> f32 { 2.0 * self.phase_resistance_ohm }

  // emag.rs:296, analytics.rs:118, testbench.rs:210
  let p_cu = 1.5 * I * I * R_ph;

  // analytics.rs:130-131, testbench.rs:188
  let v_avail = (V_bus - ke * motor_omega).max(0.0);
  let i_vlim = v_avail / (2.0 * R_ph);
  ```
- **Mathematical / Physical Error:**
  The equations mix **two incompatible 3-phase current/voltage conventions** in the same model:
  - Under **FOC peak-phase (amplitude-invariant $q$-axis) current** $I_q$ (which matches `emag.rs:205` $K_t = \frac{3}{2} \lambda_{\text{pm}} p = \frac{3}{2}(2 N_{\text{ph}} k_w B_{g1} R_g L)$ and $P_{\text{cu}} = \frac{3}{2} I_q^2 R_{\text{ph}}$):
    - Phase peak back-EMF constant is $K_e^{\text{ph,pk}} = \frac{2}{3} K_t$ (not $K_t$).
    - Line-to-line peak back-EMF constant is $K_e^{\text{LL,pk}} = \sqrt{3}\,K_e^{\text{ph,pk}} = \frac{2}{\sqrt{3}} K_t \approx 1.1547\,K_t$.
    - Under linear **SVPWM**, maximum phase peak voltage is $V_{\text{ph,pk,max}} = \frac{V_{\text{bus}}}{\sqrt{3}}$ ($V_{\text{LL,pk,max}} = V_{\text{bus}}$), so the true q-axis voltage equation (even before $\omega L_q I_q$ drop) is:
      $$V_q = R_{\text{ph}} I_q + \frac{2}{3} K_t \omega_m \le \frac{V_{\text{bus}}}{\sqrt{3}} \implies I_{q,\max}(\omega_m) = \frac{V_{\text{bus}}/\sqrt{3} - \frac{2}{3} K_t \omega_m}{R_{\text{ph}}}$$
      $$\omega_{0,\text{SVPWM}} = \frac{\sqrt{3}}{2}\frac{V_{\text{bus}}}{K_t} \approx 0.8660\,\frac{V_{\text{bus}}}{K_t}, \qquad I_{q,\text{stall}} = \frac{V_{\text{bus}}}{\sqrt{3}\,R_{\text{ph}}} \approx 0.5774\,\frac{V_{\text{bus}}}{R_{\text{ph}}}$$
    - Including $q$-axis synchronous reactance $X_q = p\omega_m L_q$ (field-oriented $I_d = 0$):
      $$V_d^2 + V_q^2 = (p\omega_m L_q I_q)^2 + \left(R_{\text{ph}} I_q + \tfrac{2}{3} K_t \omega_m\right)^2 \le \left(\frac{V_{\text{bus}}}{\sqrt{3}}\right)^2$$
  - Conversely, under **6-step trapezoidal** control with line/DC current $I_{\text{line}}$ (where $K_e^{\text{LL}} = K_t$, $V_{\text{bus}} - K_e\omega_m = 2 R_{\text{ph}} I_{\text{line}}$), two phases conduct in series so copper loss is **$P_{\text{cu}} = 2.0\,I_{\text{line}}^2 R_{\text{ph}}$**, NOT $1.5\,I^2 R_{\text{ph}}$!
  - **Consequence:** Under FOC/SVPWM interpretation, `no_load_output_rpm = Kv * V_bus / ratio` **over-predicts maximum speed by $+15.47\%$** ($\frac{2}{\sqrt{3}}$) while under-predicting stall current by $-13.4\%$, and ignores $\omega L_q I_q$ voltage drop completely (making `phase_inductance_uh` unused in performance/simulation!). Under 6-step interpretation, copper loss is under-predicted by **$-25\%$** and thermal continuous current is inflated by $+15.5\%$.
- **Boundary Cases & Fix:** Standardize on one explicit documented convention across the entire crate — recommended **FOC peak-phase $I_q$ with SVPWM** ($V_{\text{ph,max}} = V_{\text{bus}}/\sqrt{3}$, $K_e^{\text{ph,pk}} = \frac{2}{3} K_t$, $K_v^{\text{LL,pk}} = \frac{60}{2\pi \cdot \frac{2}{\sqrt{3}} K_t} = \frac{30\sqrt{3}}{\pi K_t}$, $P_{\text{cu}} = \frac{3}{2} I_q^2 R_{\text{ph}}(T)$, solving the quadratic for $I_{q,\max}(\omega)$ including $p\omega L_{\text{ph}} I_q$).

---

### `[Critical]` Uncoupled Copper Temperature ($\alpha_{\text{Cu}}$) & Hot/Cold Resistance Discrepancy Between `emag.rs`, `analytics.rs`, and `testbench.rs`
- **Location:** `src/design/emag.rs:268-269, 294-296`; `src/design/params.rs:1140`; `src/sim/analytics.rs:118-119, 122`; `src/sim/testbench.rs:158, 210-214`.
- **Code Formulas Observed:**
  ```rust
  // emag.rs:268-269, 294-296 (uses HOT R at winding_max_temp_c and 40 C ambient)
  let temp_scale = 1.0 + 0.00393 * (m.winding_max_temp_c - 20.0).max(0.0);
  let derived_phase_r_hot_ohm = derived_phase_r_20c_ohm * temp_scale;
  let cont_current_thermal_a = ((m.winding_max_temp_c - 40.0) / (1.5 * derived_phase_r_hot_ohm * thermal_r_c_per_w)).sqrt();

  // params.rs:1140 (writes COLD 20 C R into phase_resistance_ohm)
  self.motor.phase_resistance_ohm = (em.derived_phase_r_20c_ohm * 1000.0).round() / 1000.0;

  // analytics.rs:118-119 & testbench.rs:210 (uses COLD 20 C R_ph at ALL temperatures!)
  let cont_copper_loss_w = 1.5 * m.cont_current_a * m.cont_current_a * m.phase_resistance_ohm;
  let steady_state_temp_c = ambient_temp_c + cont_copper_loss_w * m.thermal_resistance_c_per_w;
  ```
- **Mathematical / Physical Error:**
  - Copper resistivity scales as $R(T) = R_{20}\big(1 + \alpha_{\text{Cu}}(T - 20^\circ\text{C})\big)$ with $\alpha_{\text{Cu}} = 0.00393\,\text{K}^{-1}$. At $T = 125^\circ\text{C}$, $R(125^\circ\text{C}) = 1.41265\,R_{20}$.
  - In `testbench.rs:210`, `winding_temp_c` never feeds back into $R(T)$ for either $P_{\text{cu}}(T)$ or voltage-limited current $I_{\max}(T)$, making the thermal model purely diagnostic and hiding positive thermal feedback (thermal runaway).
  - In `analytics.rs:118-119`, steady-state temperature solves $T_{\text{ss}} = T_{\text{amb}} + 1.5 I^2 R_{20} R_{\text{th}}$ instead of the coupled closed-form equilibrium:
    $$T_{\text{ss}} - T_{\text{amb}} = P_{\text{cu}}(T_{\text{ss}}) R_{\text{th}} = P_{20}\big(1 + \alpha_{\text{Cu}}(T_{\text{ss}} - 20)\big) R_{\text{th}} \implies T_{\text{ss}} = \frac{T_{\text{amb}} + P_{20} R_{\text{th}}(1 - 20\alpha_{\text{Cu}})}{1 - \alpha_{\text{Cu}} P_{20} R_{\text{th}}}$$
    (with thermal runaway / unbounded equilibrium whenever $\alpha_{\text{Cu}} P_{20} R_{\text{th}} \ge 1$).
  - At `cont_current_thermal_a` (sized for $125^\circ\text{C}$ at $40^\circ\text{C}$ ambient in `emag.rs`), `analytics.rs` at $25^\circ\text{C}$ reports **$T_{\text{ss}} \approx 85^\circ\text{C}$ instead of $\sim 105\text{--}110^\circ\text{C}$** (a **~29% loss / ~20–25 °C temperature under-prediction**).
- **Fix:** Update `testbench.rs` to compute `r_ph_t = r_ph_20c * (1.0 + 0.00393 * (self.winding_temp_c - 20.0))` inside the substep loop for both voltage clamping and $P_{\text{cu}}$, and use the closed-form coupled $T_{\text{ss}}$ formula in `analytics.rs` (flagging runaway if $1 - \alpha_{\text{Cu}} P_{20} R_{\text{th}} \le 0$).

---

### `[Critical]` Double-Counted $k_w$ in `analytics.rs`, $2\times$ Active-Conductor Error on Toroidal Stators, and Fractional `parallel_paths` in `emag.rs`
- **Location:** `src/sim/analytics.rs:44`; `src/design/emag.rs:148, 151, 175-195, 198-205, 221, 246`.
- **Code Formulas Observed:**
  ```rust
  // analytics.rs:44
  let kt_motor = m.kt_nm_per_a() * (winding_factor / 0.90).clamp(0.92, 1.07);

  // emag.rs:205 (applied identically to ToroidalWound!)
  let kt_per_turn = kw * 2.0 * series_coils * airgap_flux_b_t * rg_m * l_m * 1.5;

  // emag.rs:198-200
  let parallel_paths = m.winding_parallel_paths.max(1).min(q / 3);
  let series_coils = (coils_per_phase as f32 / parallel_paths as f32).max(1.0);

  // emag.rs:175-195
  let flux_derate = if rotor_steel_ok { 1.0 } else { 0.42 };
  let airgap_flux_b_t = (1.44 * permeance / (permeance + 1.08) * 0.72 * flux_derate).clamp(0.20, 0.95);
  let tooth_flux_b_t = (airgap_flux_b_t * effective_flux_span / (tooth_w * k_stack)).clamp(0.1, 3.2);
  ```
- **Mathematical / Physical Errors:**
  1. **Double-counted $k_w$ & broken $K_t = K_e$ (`analytics.rs:44`)**: When `auto_sync_emag == true`, `emag.rs:205, 214` already incorporates `kw` into `m.kv_rpm_per_v`. `analytics.rs:44` multiplies `m.kt_nm_per_a()` by `(kw / 0.90).clamp(0.92, 1.07)` a **second time**, while `ke` (`analytics.rs:123`, `testbench.rs:157`) uses unscaled `m.ke_v_per_rad_s()`, breaking energy conservation ($K_t \ne K_e$ by up to $\pm 8\%$).
  2. **Toroidal active conductors $2\times$ too high (`emag.rs:205`) & Toroidal/Slotless slot fill $2\times$ too high (`emag.rs:221, 246`)**: A toroidal coil wraps around the stator yoke; only **1 side** of each turn faces the outer airgap (the inner return leg is magnetically shielded by the yoke), so `active_sides_per_turn = 1.0` (not `2.0`). Meanwhile `single_slot_area` for `ToroidalWound`/`Slotless` (`L148, L151`) is a single-coil sector (`1/q`), yet `L221` halves it (`0.5 * single_slot_area`) and `L246` doubles copper area (`2.0 * turns * cu_area`), cutting available copper area in half and reporting $2\times$ inflated fill.
  3. **Non-integer parallel paths (`emag.rs:198-200`)**: Does not enforce `(q / 3) % parallel_paths == 0` (nor `gcd(q, p) % parallel_paths == 0` for balanced branches), permitting physically impossible fractional `series_coils` (e.g., `q=24, par=3` → `2.667` series coils).
  4. **Discontinuous rotor back-iron cliff & unvalidated rotor yoke saturation (`emag.rs:175-178, 184-195`, `validate.rs:802`)**: `flux_derate` drops discontinuously from `1.0` to `0.42` at `rotor_back_iron_thickness_mm == 1.5 mm` regardless of actual `rotor_yoke_flux_b_t` (which can exceed `2.5 T` on large-OD low-pole stators at `1.5 mm`), and `validate.rs:802` omits `rotor_yoke_flux_b_t` from `tooth_saturation_ok`. Additionally, `airgap_flux_b_t` multiplies by `0.72` and then `L184, 190, 194` multiply by `pole_arc_alpha = 0.82` again, under-estimating tooth/yoke flux density.
- **Fix:** Remove the `(winding_factor / 0.90)` multiplier in `analytics.rs:44`; set `active_sides = 1.0` and `layers_per_slot = 1.0` for `ToroidalWound` (and `layers_per_slot = 1.0` for `Slotless`); validate that `parallel_paths` divides `gcd(q, p)` (and `coils_per_phase`); replace the `1.5 mm` cliff with a smooth saturation derate based on `rotor_yoke_flux_b_t / B_sat` and include `rotor_yoke_flux_b_t <= 1.85` in `tooth_saturation_ok`.

---

### `[Critical]` Planetary Profile Shift vs. Unshifted Center Distance Mismatch (Tooth Interpenetration)
- **Location:** `src/design/params.rs:188-195` (`carrier_orbit_radius_mm`, `ring_profile_shift`); `src/geometry/involute.rs:41-47, 107-115`; `src/design/presets.rs:42-53, 104-115, 168-179`; `src/design/emag.rs:395-408`.
- **Code Formulas Observed:**
  ```rust
  // params.rs:188-195
  pub fn carrier_orbit_radius_mm(&self) -> f32 {
      0.5 * self.module_mm * (self.sun_teeth + self.planet_teeth) as f32  // unshifted a_0!
  }
  pub fn ring_profile_shift(&self) -> f32 {
      self.profile_shift_sun + 2.0 * self.profile_shift_planet  // shifted-a_w identity!
  }
  ```
- **Mathematical / Physical Error:**
  - For an **unshifted** center distance $a_0 = \frac{m}{2}(Z_s + Z_p)$, zero-sum profile shift requires $x_s + x_p = 0$ and $x_r = x_p = -x_s$ (i.e., $x_p = -x_s$ on planets and $x_r = -x_s$ on ring).
  - The identity $x_r = x_s + 2x_p$ (`params.rs:194`) is derived specifically for an **expanded working center distance** $a_w = a_0 \frac{\cos\alpha}{\cos\alpha_w}$ where $\operatorname{inv}(\alpha_w) = \operatorname{inv}(\alpha) + \frac{2(x_s + x_p)\tan\alpha}{Z_s + Z_p}$, which satisfies $a_{w,sp} = a_{w,pr}$ because $\frac{x_r - x_p}{Z_r - Z_p} = \frac{x_s + x_p}{Z_s + Z_p}$ when $Z_r = Z_s + 2Z_p$.
  - Mixing unshifted $a_0$ with $x_s > 0, x_p = 0, x_r = x_s$:
    - **Sun–planet mesh loses** $\Delta s = 2m(x_s + x_p)\tan\alpha$ of circumferential clearance and $m(x_s + x_p)$ of radial tip-root clearance ($c = m(0.25 - x_s - x_p)$, bottoming out at $x_s + x_p > 0.25$).
    - On `Qdd36R8` ($m{=}0.8, x_s{=}0.20, b{=}0.06$): $\Delta s = 0.1165\,\text{mm}$ vs. $2b = 0.12\,\text{mm}$ → nominal backlash collapses to **$0.0035\,\text{mm}$**.
    - On `synthesize_from_requirements` (`emag.rs:395-408`: $m{\approx}1.0, x_s{=}0.20, b{=}0.05$): $\Delta s = 0.1456\,\text{mm} > 2b = 0.10\,\text{mm}$ → **$0.046\,\text{mm}$ solid tooth flank interpenetration**.
    - **Planet–ring mesh gains** $+2m(x_s + x_p)\tan\alpha$ excess backlash and reduced contact ratio.
- **Fix:** Either (a) compute true working center distance $a_w = a_0 \frac{\cos\alpha}{\cos\alpha_w}$ via Newton-Raphson on $\operatorname{inv}(\alpha_w)$ (and adjust tip diameters with tip-shortening $k \cdot m$ so radial clearance stays $0.25 m$), or (b) enforce zero-sum shift ($x_p = -x_s$, $x_r = -x_s$) when maintaining standard $a_0$. Also add undercut validation on `planet_teeth` (`validate.rs:190-203` currently checks only `sun_teeth`).

---

### `[Critical]` Helical Ring Gear Dowel Holes Twisted Into Corkscrews & Non-Manifold Helical STEP Solids
- **Location:** `src/geometry/gearbox.rs:690-699`; `src/geometry/brep.rs:157-174`; `src/geometry/extrude.rs:143-150`; `src/export/step.rs:339-342, 528-567, 817-823`.
- **Observed Issue:**
  1. `ring_insert_cad_part` (`gearbox.rs:690-699`) places straight axial `DIN 6325` dowel holes (`ring_cad_holes`) inside the same `ExtrudedCadPart` as `twist_rad: ring_twist`. `ExtrudedCadPart::to_tri_mesh` (`brep.rs:157-174`) passes all `circular_holes` into `extrude_multi_hole_region`, which rotates **every 2D point (outer, inner teeth, and dowel holes)** by `twist_rad * t` (`extrude.rs:146-149`), corkscrewing the dowel pin holes away from the straight pins in `parts.rs:453-460`.
  2. In `step.rs:528-567`, `emit_tri_brep` (used whenever `twist_rad.abs() > 1e-4`) calls `self.line_edge(...)` 3 times **per triangle** with zero edge sharing across adjacent triangles. Every `EDGE_CURVE` has half-edge multiplicity `(T=1, F=0)` instead of `(T=1, F=1)` — an **invalid non-manifold STEP B-Rep** (and for helical `SunGear`, `step.rs:817-823` merges two separate closed meshes into one `CLOSED_SHELL` with coplanar internal faces at `z = 0`).
  3. Additionally, `helix_angle_deg` is completely ignored in `analytics.rs:49-77` (Lewis stress, efficiency) and `validate.rs:841-925` (bearing axial thrust $F_a = F_t \tan\beta$ is omitted), and `involute.rs` treats `module_mm` as transverse $m_t$ without documenting or converting normal module $m_n = m_t \cos\beta$.
- **Fix:** Separate twisted inner gear teeth from untwisted axial dowel holes (or boolean/un-rotate hole centers by `-twist * t` per axial slice); in `emit_tri_brep`, deduplicate undirected edges `(min(i,j), max(i,j)) -> edge_id` with orientation bit `i < j` so every shared edge has `(T=1, F=1)`, and emit separate `MANIFOLD_SOLID_BREP`s or boolean-union the hub/gear boundary; add axial thrust $F_a = F_t\tan\beta$ to bearing equivalent load $P = X F_r + Y F_a$.

---

### `[Critical]` Print Shrinkage Compensation Sign Inversion, Double-Counting, Wrong Part Scope, and 3MF Omission
- **Location:** `src/geometry/brep.rs:143-150, 217-240, 317-325`; `src/export/stl.rs:119-166`; `src/export/threemf_export.rs:80, 124`; `src/geometry/gearbox.rs:757, 1272`; `src/design/params.rs:1029-1034, 1186-1207`.
- **Code Formulas Observed:**
  ```rust
  // brep.rs:145, 223, 319
  let bore_delta = 0.5 * hole_expand_mm - xy_contour_comp_mm;
  // brep.rs:221-233 (RevolvedCadPart)
  let r_mid = self.rz_profile_mm.iter().map(|p| p[0]).sum::<f64>() / self.rz_profile_mm.len() as f64;
  let dr = if r >= r_mid { xy_contour_comp_mm } else { bore_delta };
  ```
- **Mathematical / Physical Errors:**
  1. **Double-counted `xy_contour_comp_mm` on holes (`brep.rs:145, 223, 319`)**: On FDM (`xy = -0.08`, `hole = +0.16`), `bore_delta = +0.08 - (-0.08) = +0.16 mm` radius = **`+0.32 mm` diameter expansion** (double the documented `+0.16 mm` hole expansion in `params.rs:1032`). On internal ring gear teeth (`RingGearInsert`), this shaves `0.16 mm` off internal teeth vs `0.08 mm` off external teeth.
  2. **Inverted radial offset on stepped revolved parts (`brep.rs:221-233`)**: Classifying outer vs. bore surfaces via `r >= r_mid` fails on any stepped shaft or housing barrel: external rotor shaft journals with `r < r_mid` (`motor.rs:648-659`) get **`+bore_delta` (+0.32 mm OD expansion)** instead of shrinking, while internal housing circlip grooves with `r >= r_mid` (`gearbox.rs:214-226`) get **`xy_contour_comp_mm` (-0.08 mm inward shrinkage)**, destroying bearing/circlip fits! Correct classification must use the **2D RZ outward polygon normal $n_r$** (positive $n_r \Rightarrow$ outer surface; negative $n_r \Rightarrow$ inner bore).
  3. **Wrong part scope & 3MF omission**: `stl.rs:123` checks global `fabrication_process.is_printed()` instead of per-part `effective_part_processes()`, applying polymer SLS compensation to aluminum/steel parts in hybrid builds like preset `Qdd24R6`. Meanwhile `threemf_export.rs:80, 124` **never applies compensation**, contradicting `params.rs:1029, 1032, 1185`.
  4. **Monolithic (`!split_ring_housing`) printed housings lose internal teeth**: `gearbox.rs:757, 1272` append `ring_insert_mesh` to `barrel_mesh` without updating `barrel_cad`, so `stl.rs:99-109` (`build_compensated_mesh`) and `step.rs` **silently drop all internal ring gear teeth / cycloidal pin pockets**.
  5. **No fractional thermal shrinkage ($1/(1-s)$) or Z compensation**: Only constant additive XY offsets are implemented.
- **Fix:** Define `bore_delta = 0.5 * hole_expand_mm` (or document/apply separate outer/inner rules cleanly); classify `RevolvedCadPart` vertices by RZ segment outward normal sign $n_r$; check `part_process == PartFabMethod::Print3D` per part in both `stl.rs` and `threemf_export.rs`; merge ring-insert CAD geometry into monolithic housings.

---

### `[Major]` Testbench ODE Instability at Low Inertia / High Gain, Overspeed Clamping & Missing Regen/Feedforward
- **Location:** `src/sim/testbench.rs:155-206`.
- **Code Formulas Observed:**
  ```rust
  // testbench.rs:161-165, 182-195
  let j_total = (report.mass.reflected_inertia_kg_m2 + self.load_inertia_kg_m2).max(1e-4);
  let substeps = ((dt_s / 0.001).ceil() as usize).clamp(1, 50);
  let h = dt_s / substeps as f32;
  let cmd_torque = self.kp_nm_per_rad * err - self.kd_nm_per_rad_s * self.output_vel_rad_s;
  let i_pos_max = ((v_bus - back_emf) / r_ll).max(0.0).min(i_peak);
  let i_neg_min = ((-v_bus - back_emf) / r_ll).min(0.0).max(-i_peak);
  let em_torque = actual_i * kt_out; // kt_out = kt_motor * ratio * efficiency
  ```
- **Mathematical / Physical Issues:**
  1. **Symplectic Euler instability**: Stability requires $h \frac{k_d}{J} < 2$ and $h\sqrt{\frac{k_p}{J}} < 2$. With `j_total` allowed down to `1e-4 kg·m²` (`L161`) and default `kd = 2.2` (`L88`), $h k_d / J = 0.001 \times 2.2 / 10^{-4} = \mathbf{22.0 \gg 2}$ → **immediate numerical divergence** on low-inertia/small-ratio configurations or stiff gains.
  2. **Overspeed clamping bug (`L188-189`)**: When `back_emf > v_bus` (backdriven past no-load speed), `(v_bus - back_emf) / r_ll < 0` is clamped to `0.0` via `.max(0.0)`, failing to model passive body-diode regenerative braking (`i_pos_max` should stay negative or enforce $I \le (V_{\text{bus}} - E)/R$).
  3. **No regen/bus power limit & directionless efficiency (`L190, 192`)**: Braking current is uncapped up to $\pm I_{\text{peak}}$ with no bus-voltage/regen-power ceiling, and `em_torque = actual_i * kt_motor * ratio * efficiency` scales braking torque down by $\eta < 1$ instead of $\sim 1/\eta$ (gearbox friction assists deceleration, not opposes it).
  4. **Missing velocity feedforward in `SineTracking` (`L182`)**: Computes `-kd * vel` instead of `kd * (target_vel - vel)`, introducing large phase lag and amplitude error.
  5. **`TorquePulse` (`L199-206`)** ignores `v_bus / r_ll` stall current ceiling and `load_torque_nm`.
- **Fix:** Use adaptive substep count `h <= min(0.001, 0.25 * j_total / (kd + viscous).max(1e-3), 0.25 * sqrt(j_total / kp.max(1e-3)))` (or RK4 / implicit damping); remove `.max(0.0)` / `.min(0.0)` inversion on `i_pos_max`/`i_neg_min` (instead ordering bounds properly for overspeed regen); apply efficiency asymmetrically based on power flow sign $\operatorname{sign}(\tau \cdot \omega)$; add `target_vel` derivative feedforward in `SineTracking`.

---

### `[Major]` Axial Stack-Up, Mechanical Interferences, Fastener Attachment, and COTS Fit Defects
- **Location:** `src/geometry/motor.rs:264-268, 499-503, 554, 640-659`; `src/geometry/gearbox.rs:86-88, 125-128, 297-299, 327-346, 862-863, 1363`; `src/geometry/parts.rs:278-290, 329-346, 439-474`; `src/app/viewport.rs:337, 449-450, 500-507`; `src/design/cots.rs:211, 268-278, 298-322`; `src/export/bom.rs:531, 568`.
- **Verified Mechanical / Dimensional Defects:**
  1. **Rotor coupler shear pins penetrate `SunGear_Teeth` / `EccentricLobe_A` (`motor.rs:554`)**: `d_pin` spans `[floor_z0 + 0.2, floor_z1 + 1.8]`. With `floor_z1 = z_motor_top = -1.2 mm`, `d_pin` ends at **`+0.6 mm`**, protruding `0.6 mm` past `z_gear_bot = 0.0` into solid gear teeth/eccentric lobe (which have no pin holes).
  2. **Rear rotor shaft protrudes past `z_endbell_bot` (`motor.rs:499-503`)**: `shaft_z_tip = z_endbell_bot + 0.1 - clip_w` (`clip_w ∈ [0.8, 2.2]`), so the rotating shaft tip always sticks `0.7–2.1 mm` below the bottom mounting face of the rear endbell.
  3. **Rotor-to-sun overlap when `axial_clearance_mm < 0.6` (`gearbox.rs:86-88` vs `motor.rs:376`)**: `gear_input_drive_z0 = -h.axial_clearance_mm.max(0.6)` overlaps `z_motor_top = -h.axial_clearance_mm`.
  4. **Fastener & bearing kinematic/explode bugs (`parts.rs:278-290, 439-474`, `viewport.rs:337, 449-450`)**: Rotating coupler bolts/pins and rear shaft circlip + stationary front circlip and ring-insert pins are merged into `endbell_fasteners_mesh` attached to `PartRole::RearEndbell` — freezing rotating bolts during animation and exploding front circlips `-56 mm` backward. Main output bearing and rear rotor bearing are merged into one mesh, pulling the rear rotor bearing `+36 mm` forward through the stator during explode.
  5. **Cycloidal silent undercut clamp (`gearbox.rs:862-863`) & COTS pin/cam mismatches (`gearbox.rs:297-299, 1363` vs `validate.rs:275, 327`)**: `cycloidal_disc_outer_profile` clamps `rr` to `0.86 * min_rho` while `validate.rs:327` only errors at `0.96 * min_rho` and ring rollers stay full-size (`gearbox.rs:1193`), causing disc-roller penetration for $0.86\,\rho_{\min} < r_r < 0.96\,\rho_{\min}$. Output pins use DIN 6325 diameter while disc holes use `c.output_pin_dia_mm` (diverging in `CustomUnconstrained` mode) with zero radial pin clearance ($r_{\text{hole}} = r_{\text{pin}} + e$).
  6. **Bearing seat & circlip mismatches**: `gearbox.rs:125` can clamp `out_brg_or` smaller than actual bearing OD; `parts.rs:344-346` vs `gearbox.rs:126-128` diverge on front circlip groove OD; `DIN_471_EXTERNAL_CIRCLIPS` (`cots.rs:298-308`) starts at Ø10 mm (leaving Ø5/6/8 mm `ISO_MINI_BEARINGS` shafts with a loose Ø10 clip); `DIN_472_INTERNAL_CIRCLIPS` (`cots.rs:310-322`) omits bearing ODs `52, 58, 66, 72, 78, 80, 90, 106, 116, 120, 130` (e.g. `RA5008` Ø66 snaps to `DIN472-65`; `RB6013` Ø90 snaps to `DIN472-86`); `DIN_912_SCREWS` (`cots.rs:211`) lists M2.5 `heatset_bore_mm: 4.0` (should be `~3.2–3.5 mm`).
  7. **ISO 286 hole tolerance error (`bom.rs:531, 568`)**: Prints shaft class `m6 (+4/+12 um)` as a **hole** tolerance for dowel/carrier pin bores (making press-fit holes oversized/loose; DIN 6325 pins are `m6` shafts mating with `H7`/`K7`/`M7`/`N7` holes).
  8. **Carrier bolts spawned without holes (`parts.rs:329-341` vs `gearbox.rs:327-346`)**: `parts.rs` places all `out_bolts` heads even where `gearbox.rs` omitted holes colliding with pins.
  9. **Cutaway vs. full-view magnet SKU divergence (`motor.rs:264-268` vs `cots.rs:758-762`)**: Cutaway passes computed `rad_t` to `nearest_n52sh_block_magnet` while `resolve_cots_bom` hardcodes `2.0`.

---

### `[Major]` Fabricated SVG Shop Drawing Dimensions, Missing/Wrong DXF & STEP Features, and BOM Mass/Qty Errors
- **Location:** `src/export/drawing_svg.rs:44-49, 85-95, 117, 158, 193, 284, 293, 374`; `src/geometry/motor.rs:435-472`; `src/export/bom.rs:115-118, 209-399, 441`; `src/export/step.rs:1099-1109, 1188-1207, 1327-1355`.
- **Observed Issues:**
  - `drawing_svg.rs:117` initializes `max_r = 10.0`, clamping any part with OD $< 20\,\text{mm}$ (e.g. `Qdd24R6` `sun_gear` at Ø14.6 mm) to **`Ø20.00 ±0.02`**; `L293` clamps `z_span = (z_max - z_min).max(3.0)` (mislabeling a 2.5 mm cycloidal disc as `3.00 mm`); `L193` fabricates section inner radius as `lr_out * 0.65` for non-circular inner loops (`RingGearInsert`, `PinRingInsert`); `L284` stamps `±0.02 [H7/h6 DATUM -A-]` and `Ra 0.8 um` on every part including 3D-printed PETG and gear tips.
  - `motor.rs:435-472` exports a slotted concentrated star lamination as `dxf/stator_lamination.dxf` even for `ToroidalWound` (preset `Qdd36C15`) and `Slotless` stators; standalone STEP (`step.rs:1099-1109`) and DXF (`gearbox.rs:1078-1104`) omit Cycloidal Disc B; Cycloidal `_assembly.step` (`step.rs:1327-1355`) omits cam bearings and ring roller pins.
  - `bom.rs` omits the 2 rotor coupler shear pins, emits unconditional `Qty = 4` coupler screws and ring-insert dowels even when CAD omits them, double-counts masses for carrier/output pins, cycloidal ring rollers, and frameless motor kits against `validate.rs`, and uses placeholder unit masses disconnected from `ValidationReport.mass`.

---

### `[Minor]` Physical & Synthesis Approximations Worth Refining
- **Location:** `src/design/emag.rs:272-275, 278-291, 385, 460-496`; `src/design/validate.rs:841-925, 1028`; `src/sim/analytics.rs:63-76, 95-103`.
- **Observed Issues:**
  1. **Inductance model (`emag.rs:272-275`)**: Hardcodes `slot_permeance = 2.6e-6 * l_stk` independent of airgap, magnet thickness, slot geometry, and topology (`Slotless` receives the same inductance as slotted).
  2. **Thermal model (`emag.rs:278-291`)**: Approximates `housing_od ≈ stator_od + 20`, `stator_mass_g = 0.5 * cu_mass_g + 45.0` (ignoring actual stator dimensions/mass), treats `Steel4140` ($42\,\text{W/m·K}$) as equal to `Aluminum7075` ($130\,\text{W/m·K}$), and omits speed-dependent core/iron losses ($P_{\text{fe}} \propto f^{1.3\text{--}2}$).
  3. **Structural checks (`validate.rs:876-900`, `analytics.rs:63-103`)**:
     - `pin_shear_sf` checks only hardened steel shear (`320 MPa`), ignoring carrier pin-bore crushing in polymer/Al carriers and cantilevered pin bending stress.
     - `coupler_slip_sf` assumes 4 Class-12.9 steel screws (`3200 N` M3 preload) regardless of `gear_material` and is never validated for warnings/errors.
     - Lewis bending (`analytics.rs:63-74`) uses 20° full-depth constant `(0.154 - 0.912/z_eff)*PI`, ignoring `pressure_angle_deg`, `helix_angle_deg`, and planet tooth stress.
     - Cycloidal Hertzian contact (`analytics.rs:101-103`) uses $1/R_{\text{eff}} \approx 1/r_r$, omitting cycloid lobe curvature radius $\rho_{\text{lobe}}$.
     - Planetary output inertia (`validate.rs:1028`) omits planet spin kinetic energy $\frac{1}{2} m_p r_p^2 (1 - Z_r/Z_p)^2$.
  4. **Synthesis (`emag.rs:363-508`)**: Uses custom lamination `em.cont_current_thermal_a` / `em.derived_kv` even when `FramelessCotsKit` is selected (`L481-483`), hardcodes `0.90` efficiency for cycloidal/polymer gears (`L470, 482`), allows no-load speed down to `0.85 * max_output_rpm` (`L484`), and never verifies peak torque against `V_bus/R` or gear stress SF.
  5. **Preset realism (`presets.rs:123-128`)**: `Qdd48R9` specifies `DistributedWound` with `coil_pitch_slots = 3` on a `36N42P` stator ($q = 2/7$ slots/pole/phase), spanning 3.5 poles with huge end-turns and degraded $k_w \approx 0.683$ vs. `0.933` concentrated.

---

## Section 3: Refactoring & Maintainability Plan

This plan prioritizes **single-source-of-truth consolidation** and **domain-aligned module seams** while keeping related physics/geometry code co-located (avoiding micro-file sprawl).

### Phase 1: Eliminate Duplicated Layout/Physics Truths & Fix Critical Math/Export Bugs (Highest ROI)

1. **Introduce `ActuatorEnvelope` (Single Source of Truth for Axial/Radial Stack-Up)**
   - **Where:** Add a compact `pub struct ActuatorEnvelope` inside `src/design/validate.rs` (computed once inside `validate_design` and stored on `ValidationReport`, replacing scattered ad-hoc math).
   - **Consolidate these currently drifted formulas into `ActuatorEnvelope`:**
     - `driver_bay_mm`, `pcb_thickness_mm`, `z_gear_bot/top`, `z_carrier_bot/top`, `z_out_brg_bot/top`, `z_motor_bot/top`, `z_pcb_bot/top`, `z_endbell_bot/top`, `stator_z0/z1`.
     - `mnt_bolt_pcd_r`, `flange_outer_r`, `ring_pocket_r`, `insert_or`, `carrier_od_r`, `coupler_bolt_pcd_r`, `magnet_envelope (ir, ro, z0, z1)`.
     - `AssemblyBoundsM` (remove duplicated `compute_assembly_bounds_from_dims` / `compute_assembly_bounds_m` from `src/app/state.rs:367-403`).
   - **Eliminates drift across:** `state.rs:375-386`, `validate.rs:96-97, 425-430, 616, 892`, `parts.rs:247-258, 323-325, 439-464, 489-491`, `motor.rs:253-275, 347-353, 380-383, 487-491, 738-763`, `gearbox.rs:290-299, 436-464`, `step.rs:1222-1333`, and `params.rs:1105-1122`.
2. **Thread `&ValidationReport` Through All Downstream Pipelines**
   - Pass `&ValidationReport` into `analyze_performance`, `build_assembly`, `pcb_mechanical_layout`, and every `export/` function (eliminating the 3×–10× redundant `validate_design` and 6×–20× `analyze_stator_emag` calls).
   - Move `ResetTransition::sample_pose` (`src/app/state.rs:91-133`) into `src/sim/kinematics.rs` so planetary/cycloidal orbit math lives in one file.
3. **Unify `PartCadSpec` & Remove `UnifiedRevolvedPart` Split-Brain (`src/geometry/brep.rs`)**
   - **What is over-complicated today:** `UnifiedRevolvedPart` (`brep.rs:299-345`) stores *two* separate geometry representations (`rz_profile_mm` for STEP/cutaway vs. `flange_segments_for_mesh` + `mesh_only_revolutions` for full viewport/STL), and `PartCadSpec` has 4 overlapping optional fields with implicit early-return precedence (`brep.rs:358-398`).
   - **Consolidation:** Replace the 4 optional fields on `PartCadSpec` with an explicit enum `pub enum CadBody { UnifiedRevolved(..), StackedExtrusions(..), Extrusions(Vec<..>), Revolutions(Vec<..>) }` (making precedence impossible to get wrong), add `Option<PartCadSpec>` to `SubMesh` so Cycloidal Disc B carries its own spec (eliminating the 3× Disc B reconstruction in `gearbox.rs`, `stl.rs`, `step.rs`), and fix `RevolvedCadPart::to_tri_mesh` to classify inner/outer surfaces by 2D RZ outward normal sign $n_r$.
   - **Attach kinematics/explode metadata directly to `SubMesh` (`attach_role: Option<PartRole>`, `orbit_index: Option<u32>`)** so `Fasteners` and `Bearings` split cleanly by parent body (fixing frozen coupler bolts and backwards-exploding front circlips) and removing duplicated role/submesh index conventions in `viewport.rs`, `stl.rs`, `threemf_export.rs`, and `step.rs`.

### Phase 2: Cohesive Module Seams (Reduce Bloat Without Over-Fragmentation)

Keep cohesive files intact (`emag.rs`, `cots.rs`, `presets.rs`, `involute.rs`, `tri_mesh.rs`, `kinematics.rs`, `testbench.rs`, `analytics.rs`, `material.rs`, `theme.rs`, `io.rs`, `widgets.rs`, `project.rs`, `dxf_export.rs`, `pack.rs`, `stl.rs`, `threemf_export.rs`). Split **only** the genuinely mixed-concern monoliths along natural domain boundaries:

| Current File (LOC) | Proposed Cohesive Split | Rationale & What Stays Together |
|---|---|---|
| `src/app/ui.rs` (2,596) | `src/app/ui/{mod.rs, header.rs, left_panel.rs, right_panel.rs, stage_hud.rs}` | Breaks up the 2,077-line `studio_ui_system` (`L81-2158`) into 5 panel-aligned files while keeping all widget helpers in `widgets.rs`. |
| `src/app/viewport.rs` (1,164) | `src/app/viewport/{mod.rs, scene.rs, animate.rs, picking.rs}` | Separates GPU scene/mesh sync, simulation animation/camera, and CPU raycasting/picking; move `describe_hovered_part` (`L990-1114`) to `ui/stage_hud.rs` so `viewport` has no BOM/AWG UI formatting. |
| `src/export/step.rs` (1,373) | `src/export/step/{mod.rs, writer.rs, solids.rs, assembly.rs}` | Separates low-level AP214 ASCII writer, analytic/manifold solid builders (deduplicating the copy-pasted counterbore code at `L359-407` & `L653-697`), and assembly export. |
| `src/design/params.rs` (1,982) | `src/design/params.rs` (data types + pure getters) + `src/design/autofix.rs` (`scale_to_outer_diameter`, `snap_to_cots`, `snap_gearbox_to_valid`, `snap_planetary_to_valid`, `snap_cycloidal_to_valid`) | Separates clean serializable schema structs (~1,090 LOC) from multi-hundred-line constraint solver / auto-fix search loops (~890 LOC). |
| `src/geometry/extrude.rs` (1,452) | Keep as 1–2 files; prune dead production helpers (`extrude_annular_cutaway`, `solid_box`, `sector_arc_block`, `extrude_perforated_disc`, `ear_clip_indexed_2d` — only called in tests) and replace `ear_clip_2d` with `earcutr`. | Removes ~350 lines of dead/redundant triangulation code without fragmenting extrusion primitives. |

### Phase 3: Explicit Units, Conventions & Module Documentation

Add concise `//!` module docstrings and explicit convention invariants at every boundary that currently relies on implicit assumptions:
- **Coordinate & Unit Boundary (`src/geometry/mod.rs`, `src/app/viewport/mod.rs`):** Document the rigid transform `(x, y, z)_CAD_mm -> (x, z, -y)_Bevy_m * 0.001` ($\det = +1$, $+Z_{\text{CAD}} \mapsto +Y_{\text{Bevy}}$) and Bevy system ordering invariants in `src/app/mod.rs:75-87` (`rebuild` → `animate` → `camera` → `picking`).
- **Electrical Convention (`src/design/emag.rs`, `src/design/params.rs`, `src/sim/mod.rs`):** Document explicitly whether `cont_current_a` / `peak_current_a` are FOC peak-phase $I_q$, RMS phase, or 6-step line current, the exact $K_t \leftrightarrow K_e \leftrightarrow K_v$ conversion factors, the SVPWM $V_{\text{bus}}/\sqrt{3}$ ceiling, and $R_{\text{ph}}(20^\circ\text{C})$ vs. $R_{\text{ph}}(T)$.
- **Project Schema (`src/export/project.rs`):** Wrap serialized JSON in a versioned envelope `{ "schema_version": 1, "design": ... }` (with fallback for legacy unversioned files) and run `sync_derived()` + `sync_emag_parameters()` + finite/bounds sanitization on load.
- **Clean up dead code & lint suppressions:** Remove dead `cutaway_rad` (`viewport.rs:433, 532`), unused `PartFabMethod::CncMillTurn` (`viewport.rs:1105`, `bom.rs:241`), unused `id_salt` (`widgets.rs:122, 219`), unused `_pole_arc_deg` (`viewport.rs:465`), unused `app_ctx` (`step.rs:998`), and hardcoded `'2026-12-04T00:00:00'` timestamp (`step.rs:29`).

### Phase 4: Prioritized Regression Test Suite to Add First

Currently `src/app/` has only 2 tests (~5,770 LOC), `src/export/` has 3 tests, and `gearbox.rs`, `brep.rs`, `motor.rs`, `pcb.rs`, `analytics.rs` have **zero** local test modules. Add these high-signal tests first (each directly guards a verified bug from this audit):

1. **Electromagnetics & Thermal Consistency (`src/design/emag.rs`, `src/sim/analytics.rs`):**
   - Assert $K_t$ / $K_e$ / $K_v$ / $P_{\text{cu}}$ / $V_{\text{bus}}$ energy conservation across all 4 `StatorTopology` variants (`auto_sync_emag = true` and `false`), verifying no double-counted $k_w$, `ToroidalWound` $1\times$ active side, and `emag.rs` vs `analytics.rs` steady-state temperature agreement at equal ambient temperature.
   - Verify `synthesize_from_requirements` with `FramelessCotsKit` and polymer materials meets both stall torque ($I_{\text{peak}} \le I_{\text{stall}}$) and stress SF invariants.
2. **Planetary Tooth Mesh & Helical Fidelity (`src/geometry/involute.rs`, `src/geometry/gearbox.rs`):**
   - Assert zero sun–planet and planet–ring flank interpenetration across $0..2\pi$ for `profile_shift_sun = 0.20` (all planetary presets + synthesized designs) and `helix_angle_deg = 15.0`.
   - Assert helical `RingGearInsert` anti-rotation dowel pin hole centers remain constant in `(x, y)` from `z0` to `z1` (catching the corkscrew twist bug).
3. **Print Compensation Geometry (`src/geometry/brep.rs`, `src/export/mod.rs`):**
   - Assert `ExtrudedCadPart` and stepped `RevolvedCadPart` with `xy = -0.08, hole = +0.16` shrink outer diameters by `0.16 mm` and expand internal bores by `0.16 mm` (catching both the `bore_delta` double-count and the `r >= r_mid` inversion bug).
   - Assert hybrid `part_processes` (e.g., `Qdd24R6`) compensates only `Print3D` parts across both STL and 3MF, and monolithic `!split_ring_housing` printed STL/STEP preserves ring teeth.
4. **STEP Manifold & SVG Dimension Accuracy (`src/export/mod.rs`):**
   - Expand half-edge `(T=1, F=1)` manifold check to **all** exported STEP files including **helical gears** (`helix_angle_deg = 12.0`), `motor_housing_barrel.step`, `ring_gear_insert.step`, `rotor_bell.step`, and Cycloidal `Qdd36C15` (`EccentricCam`, Disc A & B).
   - Assert SVG shop drawing OD and Z dimensions match actual `PartCadSpec` bounds on sub-20 mm parts (`Qdd24R6` sun gear) and thin 2.5 mm cycloidal discs.
5. **Testbench ODE Stability & Coupled Thermal Feedback (`src/sim/testbench.rs`):**
   - Assert finite, non-divergent step response at minimum inertia (`j_total = 1e-4`, `kd = 2.2`, `kp = 65.0`), overspeed back-EMF regenerative braking, and rising $R(T)$ reducing current / increasing $P_{\text{cu}}$ as `winding_temp_c` climbs.
6. **Axial Non-Interference & Viewport Bounds (`src/geometry/parts.rs`, `src/app/state.rs`):**
   - Fix `parts.rs:876` (`windings_stay_inside_rotor_bell_axial_envelope`) to check against `z_motor_top - 2.4` instead of `z_motor_bot + 2.4`; add assertions that `d_pin` stays `< z_gear_bot` and `shaft_z_tip >= z_endbell_bot`, plus unit tests for `decimate_minmax_series` and `CameraRig`.
