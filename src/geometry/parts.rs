use crate::design::{
    ActuatorDesign, GearboxKind, GearboxSpec, MaterialPreset, PartFabMethod, StatorKind,
    ValidationReport, effective_thread_prep, screw_hole_spec, validate_design,
};

use super::brep::{
    AxialBossSpec, AxialHoleSpec, CadContour2D, ExtrudedCadPart, HoleFeature2D, PartCadSpec,
    RevolvedCadPart, UnifiedRevolvedPart,
};
use super::extrude::{revolve_profile_rz, solid_cylinder, solid_socket_bolt};
use super::gearbox::{GearboxBuildOutput, build_gearbox_subassembly, front_circlip_groove_r};
use super::motor::build_motor_subassembly;
use super::pcb::{
    build_driver_board_part, pcb_mechanical_layout_with_cots, stator_tower_outer_radius_mm,
};
use super::tri_mesh::TriMesh;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PartRole {
    SunGear,
    PlanetGear,
    RingHousing,
    RingGearInsert,
    PlanetCarrier,
    Bearings,
    Fasteners,
    StatorCore,
    CopperWindings,
    RotorBell,
    MagnetPoles,
    DriverBoard,
    RearEndbell,
}

impl PartRole {
    pub const ALL: [Self; 13] = [
        Self::SunGear,
        Self::PlanetGear,
        Self::RingHousing,
        Self::RingGearInsert,
        Self::PlanetCarrier,
        Self::Bearings,
        Self::Fasteners,
        Self::StatorCore,
        Self::CopperWindings,
        Self::RotorBell,
        Self::MagnetPoles,
        Self::DriverBoard,
        Self::RearEndbell,
    ];

    pub fn file_stem(self) -> &'static str {
        match self {
            Self::SunGear => "sun_gear",
            Self::PlanetGear => "planet_gear",
            Self::RingHousing => "motor_housing_barrel",
            Self::RingGearInsert => "ring_gear_insert",
            Self::PlanetCarrier => "planet_carrier",
            Self::Bearings => "bearings",
            Self::Fasteners => "fasteners",
            Self::StatorCore => "stator_core",
            Self::CopperWindings => "copper_windings",
            Self::RotorBell => "rotor_bell",
            Self::MagnetPoles => "magnet_poles",
            Self::DriverBoard => "driver_board",
            Self::RearEndbell => "rear_endbell",
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::SunGear => "Sun Gear & Shaft",
            Self::PlanetGear => "Planet Gears",
            Self::RingHousing => "Housing Barrel",
            Self::RingGearInsert => "Ring Gear Insert",
            Self::PlanetCarrier => "Planet Carrier",
            Self::Bearings => "Bearings (COTS)",
            Self::Fasteners => "Screws, Pins & Circlips",
            Self::StatorCore => "Stator Core",
            Self::CopperWindings => "Copper Windings",
            Self::RotorBell => "Rotor Bell",
            Self::MagnetPoles => "Magnet Poles",
            Self::DriverBoard => "FOC Driver Board",
            Self::RearEndbell => "Rear Endbell",
        }
    }

    /// Context-aware label reflecting the active gearbox and stator architecture.
    pub fn display_name_for(self, design: &ActuatorDesign) -> &'static str {
        match (
            self,
            design.gearbox.kind(),
            design.motor.stator_topology.kind(),
        ) {
            (Self::SunGear, GearboxKind::Cycloidal, _) => "Eccentric Cam & Shaft",
            (Self::PlanetGear, GearboxKind::Cycloidal, _) => "Cycloidal Discs",
            (Self::RingHousing, GearboxKind::Cycloidal, _) => "Housing Barrel",
            (Self::RingGearInsert, GearboxKind::Cycloidal, _) => "Pin Ring Insert",
            (Self::PlanetCarrier, GearboxKind::Cycloidal, _) => "Output Pin Flange",
            (Self::StatorCore, _, StatorKind::ToroidalWound) => "Toroidal Yoke Core",
            (Self::StatorCore, _, StatorKind::Slotless) => "Back-Iron Core",
            (Self::CopperWindings, _, StatorKind::DistributedWound) => "Distributed Windings",
            (Self::CopperWindings, _, StatorKind::ToroidalWound) => "Toroidal Windings",
            (Self::CopperWindings, _, StatorKind::Slotless) => "Airgap Basket Coils",
            _ => self.display_name(),
        }
    }

    /// Category swatch color for UI component list [0..1] RGB.
    pub fn swatch_rgb(self) -> [f32; 3] {
        match self {
            Self::SunGear | Self::PlanetGear => [0.95, 0.78, 0.27],
            Self::RingHousing | Self::RearEndbell => [0.76, 0.75, 0.71],
            Self::RingGearInsert => [0.62, 0.65, 0.70],
            Self::PlanetCarrier => [0.57, 0.71, 0.61],
            Self::Bearings | Self::Fasteners => [0.42, 0.44, 0.47],
            Self::StatorCore => [0.35, 0.37, 0.40],
            Self::CopperWindings => [1.0, 0.36, 0.16],
            Self::RotorBell => [0.27, 0.29, 0.33],
            Self::MagnetPoles => [0.20, 0.47, 0.83],
            Self::DriverBoard => [0.18, 0.45, 0.30],
        }
    }

    /// Exploded-view axial offset in mm at explode = 1.0.
    pub fn explode_z_mm(self) -> f32 {
        match self {
            Self::RearEndbell => -56.0,
            Self::DriverBoard => -38.0,
            Self::StatorCore | Self::CopperWindings => -22.0,
            Self::RotorBell | Self::MagnetPoles => -10.0,
            Self::RingHousing => 0.0,
            Self::RingGearInsert => 10.0,
            Self::SunGear => 18.0,
            Self::PlanetGear => 26.0,
            Self::Bearings => 36.0,
            Self::PlanetCarrier | Self::Fasteners => 48.0,
        }
    }
}

/// Resolve the per-part fabrication route (`Print3D`, `CncMillTurn`, `WireEdm`, `StampedOrLaserSheet`)
/// for any custom manufactured `PartRole`, or `None` for non-custom / COTS / excluded roles.
pub fn part_fab_method_for_role(design: &ActuatorDesign, role: PartRole) -> Option<PartFabMethod> {
    let pm = design.manufacturing.effective_part_processes();
    match role {
        PartRole::RingHousing => Some(pm.ring_housing),
        PartRole::RingGearInsert => Some(pm.ring_insert),
        PartRole::PlanetCarrier => Some(pm.planet_carrier),
        PartRole::SunGear => Some(pm.sun_or_cam),
        PartRole::PlanetGear => Some(pm.planet_or_disc),
        PartRole::RotorBell => Some(pm.rotor_bell),
        PartRole::RearEndbell => Some(pm.rear_endbell),
        _ => None,
    }
}

/// Options controlling CAD assembly generation (viewport preview vs. full manufacturing export).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BuildOptions {
    /// Populate `PartCadSpec` and `DxfDrawingSpec` trees (needed for STEP/DXF/SVG/compensated STL/3MF;
    /// can be skipped during interactive 3D viewport rebuilds).
    pub include_cad_specs: bool,
    /// Axial tessellation slices for helical gears (`10` for exports / full detail; `4` for interactive drag).
    pub helical_slices: usize,
}

impl Default for BuildOptions {
    fn default() -> Self {
        Self {
            include_cad_specs: true,
            helical_slices: 10,
        }
    }
}

impl BuildOptions {
    pub const EXPORT: Self = Self {
        include_cad_specs: true,
        helical_slices: 10,
    };

    pub const VIEWPORT: Self = Self {
        include_cad_specs: false,
        helical_slices: 10,
    };

    pub const VIEWPORT_INTERACTIVE: Self = Self {
        include_cad_specs: false,
        helical_slices: 4,
    };
}

/// RGBA base color [0..1], metallic [0..1], and perceptual roughness [0..1].
pub type PbrSurface = ([f32; 4], f32, f32);

#[derive(Debug, Clone)]
pub struct SubMesh {
    pub label: String,
    pub mesh: TriMesh,
    pub pbr: PbrSurface,
    pub hex_color: String,
    /// Optional analytic CAD spec for standalone-exportable sub-parts (e.g. Cycloidal Disc B).
    pub cad_spec: Option<PartCadSpec>,
    /// Optional kinematic/explode parent body override (e.g. RotorBell for rotating coupler bolts & rear circlip;
    /// RingHousing for front circlip & ring dowels; RearEndbell for rear rotor bearing & endbell bolts).
    pub attach_role: Option<PartRole>,
    /// Optional orbiting element index (`0..N_p` for planet/cam bearings; `1` for Cycloidal Disc B).
    pub orbit_index: Option<u32>,
    /// True only when this submesh is an outer housing/bell shell that should turn translucent in X-ray mode.
    pub xray_shell: bool,
}

impl SubMesh {
    pub fn new(
        label: impl Into<String>,
        mesh: TriMesh,
        pbr: PbrSurface,
        hex_color: impl Into<String>,
    ) -> Self {
        Self {
            label: label.into(),
            mesh,
            pbr,
            hex_color: hex_color.into(),
            cad_spec: None,
            attach_role: None,
            orbit_index: None,
            xray_shell: false,
        }
    }

    pub fn attached(
        label: impl Into<String>,
        mesh: TriMesh,
        pbr: PbrSurface,
        hex_color: impl Into<String>,
        attach_role: PartRole,
    ) -> Self {
        Self {
            label: label.into(),
            mesh,
            pbr,
            hex_color: hex_color.into(),
            cad_spec: None,
            attach_role: Some(attach_role),
            orbit_index: None,
            xray_shell: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct GeneratedPart {
    pub role: PartRole,
    pub name: String,
    pub mesh: TriMesh,
    /// Visual PBR surface appearance.
    pub pbr: PbrSurface,
    /// Hex color for 3MF material table.
    pub hex_color: String,
    /// Whether this part is included in printable STL / CNC STEP exports.
    pub printable_for_stl: bool,
    /// Concise manufacturing method note for UI & BOM tables.
    pub fab_note: &'static str,
    /// Canonical analytic CAD representation for STEP AP214, DXF R2010, and compensated STL export.
    pub cad_spec: Option<PartCadSpec>,
    /// Optional additional sub-meshes with distinct colors.
    pub submeshes: Vec<SubMesh>,
}

#[derive(Debug, Clone)]
pub struct GeneratedAssembly {
    pub parts: Vec<GeneratedPart>,
    pub z_gear_bot: f32,
    pub z_gear_top: f32,
    pub z_carrier_bot: f32,
    pub z_motor_bot: f32,
    pub z_motor_top: f32,
}

pub(super) fn rotate_mesh_z(mesh: &mut TriMesh, angle_rad: f32) {
    let (s, c) = angle_rad.sin_cos();
    for v in &mut mesh.positions {
        let x = v[0] * c - v[1] * s;
        let y = v[0] * s + v[1] * c;
        v[0] = x;
        v[1] = y;
    }
}

pub(super) fn steel_surface() -> (PbrSurface, String) {
    let pbr = ([0.58, 0.60, 0.64, 1.0], 0.85, 0.28);
    (pbr, rgba_to_hex(pbr.0))
}

/// Precision sealed bearing profile with stepped outer/inner races and recessed dust-seal grooves.
fn bearing_race_profile(ir: f32, or: f32, z0: f32, z1: f32) -> Vec<(f32, f32)> {
    let dr = or - ir;
    let dz = z1 - z0;
    if dr < 2.2 || dz < 1.6 {
        let ch = 0.25_f32.min(dr * 0.15).min(dz * 0.2);
        return vec![
            (ir + ch, z0),
            (or - ch, z0),
            (or, z0 + ch),
            (or, z1 - ch),
            (or - ch, z1),
            (ir + ch, z1),
            (ir, z1 - ch),
            (ir, z0 + ch),
        ];
    }
    let ch = (dr * 0.08).clamp(0.18, 0.35);
    let seal_dep = (dz * 0.22).clamp(0.30, 0.65);
    let r_i_lip = ir + dr * 0.26;
    let r_o_lip = or - dr * 0.26;
    vec![
        (ir + ch, z0),
        (r_i_lip, z0),
        (r_i_lip + 0.1, z0 + seal_dep),
        (r_o_lip - 0.1, z0 + seal_dep),
        (r_o_lip, z0),
        (or - ch, z0),
        (or, z0 + ch),
        (or, z1 - ch),
        (or - ch, z1),
        (r_o_lip, z1),
        (r_o_lip - 0.1, z1 - seal_dep),
        (r_i_lip + 0.1, z1 - seal_dep),
        (r_i_lip, z1),
        (ir + ch, z1),
        (ir, z1 - ch),
        (ir, z0 + ch),
    ]
}

/// Generate all CAD components across interchangeable gearbox & stator topologies,
/// computing a fresh `ValidationReport` with full `PartCadSpec` / `DxfDrawingSpec` metadata.
pub fn build_assembly(design: &ActuatorDesign, cutaway: bool) -> GeneratedAssembly {
    let report = validate_design(design);
    build_assembly_with_report(design, &report, cutaway, BuildOptions::EXPORT)
}

/// Generate all CAD components reusing a precomputed `ValidationReport` and `BuildOptions`
/// (zero redundant `validate_design` or `analyze_stator_emag` calls).
pub fn build_assembly_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
    cutaway: bool,
    opts: BuildOptions,
) -> GeneratedAssembly {
    let dims = &report.dims;
    let env = &report.envelope;
    let cots = &report.cots;
    let h = &design.housing;

    let arc_deg = if cutaway {
        h.cutaway_arc_deg.clamp(90.0, 330.0)
    } else {
        360.0
    };

    // Shared radial & axial stack-up from single-source-of-truth ActuatorEnvelope
    let housing_outer_r = env.housing_outer_r;
    let housing_inner_r = env.housing_inner_r;
    let mnt_bolt_pcd_r = env.mnt_bolt_pcd_r;
    let flange_outer_r = env.flange_outer_r;

    // 1. Motor Stator, Copper Windings, Rotor Bell & Magnets
    let motor_out = build_motor_subassembly(
        design,
        dims,
        env,
        cots,
        cutaway,
        arc_deg,
        opts.include_cad_specs,
    );
    let driver_bay_mm = env.driver_bay_mm;
    let z_pcb_top = env.z_pcb_top;
    let z_pcb_bot = env.z_pcb_bot;
    let z_endbell_top = env.z_endbell_top;
    let z_endbell_bot = env.z_endbell_bot;

    // 2. Modular Gearbox Subassembly (split RingGearInsert + MotorHousingBarrel + Carrier + Pins)
    let gb: GearboxBuildOutput = build_gearbox_subassembly(
        design,
        dims,
        env,
        cots,
        cutaway,
        arc_deg,
        z_endbell_top,
        housing_inner_r,
        housing_outer_r,
        mnt_bolt_pcd_r,
        flange_outer_r,
        opts.include_cad_specs,
        opts.helical_slices,
    );

    // 3. COTS Precision Bearings — split cleanly by kinematic/explode parent body:
    //    - Base mesh: Main Output Bearing (explodes +36 mm with Bearings)
    //    - SubMesh "Rear Rotor Bearing": attached to RearEndbell (explodes -56 mm with RearEndbell)
    //    - SubMeshes "Planet/Cam Bearing k": attached to PlanetGear + orbit_index = Some(k)
    let out_brg_ir = 0.5 * cots.main_output_bearing.bore_mm;
    let out_brg_or = (0.5 * cots.main_output_bearing.od_mm).max(out_brg_ir + 1.4);
    let out_brg_rz =
        bearing_race_profile(out_brg_ir, out_brg_or, gb.z_carrier_bot, gb.z_out_brg_top);
    let bearings_mesh = revolve_profile_rz(&out_brg_rz, 64, arc_deg);

    let rear_brg_ir = 0.5 * cots.rotor_bearing.bore_mm;
    let rear_brg_or = 0.5 * cots.rotor_bearing.od_mm;
    let z_rear_brg_0 = env.z_rear_brg_0;
    let z_rear_brg_1 = env.z_rear_brg_1;
    let rear_brg_rz = bearing_race_profile(rear_brg_ir, rear_brg_or, z_rear_brg_0, z_rear_brg_1);
    // Keep Rear Rotor Bearing full 360 deg even in cutaway view so it sits intact inside the central bearing hub
    let rear_brg_mesh = revolve_profile_rz(&rear_brg_rz, 48, 360.0);

    let bearing_pbr = ([0.36, 0.38, 0.42, 1.0], 0.82, 0.32);
    let mut bearing_submeshes: Vec<SubMesh> = vec![SubMesh::attached(
        "Rear Rotor Bearing",
        rear_brg_mesh,
        bearing_pbr,
        "#5C616B",
        PartRole::RearEndbell,
    )];
    let p_brg_ir = 0.5 * cots.planet_or_cam_bearing.bore_mm + 0.02;
    let p_brg_or = 0.5 * cots.planet_or_cam_bearing.od_mm - 0.04;
    match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let np = g.num_planets.max(1);
            let brg_w = cots
                .planet_or_cam_bearing
                .width_mm
                .min(g.face_width_mm)
                .max(2.0);
            let zb0 = 0.5 * (gb.z_gear_bot + gb.z_gear_top - brg_w);
            let zb1 = zb0 + brg_w;
            let proto = revolve_profile_rz(
                &bearing_race_profile(p_brg_ir, p_brg_or, zb0, zb1),
                32,
                360.0,
            );
            for k in 0..np {
                bearing_submeshes.push(SubMesh {
                    label: format!("Planet Bearing {}", k + 1),
                    mesh: proto.clone(),
                    pbr: bearing_pbr,
                    hex_color: "#5C616B".to_string(),
                    cad_spec: None,
                    attach_role: Some(PartRole::PlanetGear),
                    orbit_index: Some(k),
                    xray_shell: false,
                });
            }
        }
        GearboxSpec::Cycloidal(c) => {
            let disc_n = c.disc_count.clamp(1, 2);
            let disc_t = c.disc_thickness_mm.max(2.5);
            let disc_gap = c.disc_spacing_mm();
            let (cam_od_mm, cam_journal_mm, _) = design.resolved_cycloidal_fit(c, cots);
            let cam_brg_ir = 0.5 * cam_journal_mm + 0.02;
            let cam_brg_or = (0.5 * cam_od_mm - 0.04).max(cam_brg_ir + 1.0);
            for k in 0..disc_n {
                let zb0 = gb.z_gear_bot + (k as f32) * (disc_t + disc_gap) + 0.1;
                let zb1 = zb0 + disc_t - 0.1;
                let cam_brg = revolve_profile_rz(
                    &bearing_race_profile(cam_brg_ir, cam_brg_or, zb0, zb1),
                    36,
                    360.0,
                );
                bearing_submeshes.push(SubMesh {
                    label: format!("Cam Bearing {}", k + 1),
                    mesh: cam_brg,
                    pbr: bearing_pbr,
                    hex_color: "#5C616B".to_string(),
                    cad_spec: None,
                    attach_role: Some(PartRole::PlanetGear),
                    orbit_index: Some(k),
                    xray_shell: false,
                });
            }
        }
    }

    // 4. COTS Fasteners split cleanly by parent body (no frozen coupler bolts or backwards-exploding front circlips):
    //    - Base mesh (carrier_fasteners_mesh): Output bolts (only where holes exist!), carrier pins & E-clips -> PlanetCarrier
    //    - SubMesh (rotor_fasteners_mesh): Rotating coupler bolts/shear pins + Rear DIN 471 circlip -> RotorBell
    //    - SubMesh (housing_fasteners_mesh): Front DIN 472 circlip + RingInsert anti-rotation dowels -> RingHousing
    //    - SubMesh (endbell_fasteners_mesh): Rear endbell SHCS + 2x housing/endbell alignment dowels -> RearEndbell
    let mut carrier_fasteners_mesh = TriMesh::empty();
    let bolt_head_r = 0.5 * cots.output_bolt.head_dia_mm;
    let bolt_head_h = cots.output_bolt.head_height_mm.min(3.5);
    for &(bx, by) in &gb.output_bolt_positions {
        let head = solid_socket_bolt(
            bx,
            by,
            bolt_head_r,
            gb.carrier_bolt_z_top - 0.05,
            gb.carrier_bolt_z_top + bolt_head_h,
            true,
            18,
        );
        carrier_fasteners_mesh.append_translated(&head, [0.0, 0.0, 0.0]);
    }
    // Front DIN 472 output bearing retaining circlip inside MotorHousingBarrel groove (exact shared groove radius)
    let clip_front_w = cots.housing_bore_circlip.ring_thickness_mm.clamp(0.8, 2.2);
    let clip_front_out_r = front_circlip_groove_r(cots, housing_outer_r) - 0.05;
    let clip_front_in_r = (out_brg_or - cots.housing_bore_circlip.groove_depth_mm - 0.8)
        .min(clip_front_out_r - 1.2)
        .max(out_brg_ir + 0.25);
    let circlip_front_rz = [
        (clip_front_in_r, gb.z_out_brg_top + 0.15),
        (clip_front_out_r, gb.z_out_brg_top + 0.15),
        (clip_front_out_r, gb.z_out_brg_top + 0.15 + clip_front_w),
        (clip_front_in_r, gb.z_out_brg_top + 0.15 + clip_front_w),
    ];
    let circlip_front_mesh = revolve_profile_rz(&circlip_front_rz, 48, 330.0_f32.min(arc_deg));

    // Rear DIN 471 external circlip on RotorBell shaft behind rotor_bearing
    let clip_rear_w = cots.rotor_shaft_circlip.ring_thickness_mm.clamp(0.6, 1.5);
    let clip_rear_in_r = (0.5 * cots.rotor_shaft_circlip.groove_dia_mm).max(1.5);
    let clip_rear_out_r = (rear_brg_ir + 1.05).min(rear_brg_or - 0.35);
    let z_rear_clip_1 = z_rear_brg_0 - 0.05;
    let z_rear_clip_0 = z_rear_clip_1 - clip_rear_w;
    let circlip_rear_rz = [
        (clip_rear_in_r, z_rear_clip_0),
        (clip_rear_out_r, z_rear_clip_0),
        (clip_rear_out_r, z_rear_clip_1),
        (clip_rear_in_r, z_rear_clip_1),
    ];
    let circlip_rear_mesh = revolve_profile_rz(&circlip_rear_rz, 40, 320.0);

    // Planet pin DIN 6799 spring-steel E-clips on exposed +Z carrier pin tips (clear of PlanetGear faces)
    if let GearboxSpec::Planetary(g) = &design.gearbox {
        let e_in_r = (0.5 * cots.planet_pin_eclip.groove_dia_mm).max(0.8);
        let e_out_r = (0.5 * cots.planet_pin_eclip.outside_dia_mm).max(e_in_r + 1.0);
        let e_t = cots.planet_pin_eclip.thickness_mm.clamp(0.4, 1.3);
        let z_e0 = gb.z_carrier_top + 0.06;
        let e_proto = revolve_profile_rz(
            &[
                (e_in_r, z_e0),
                (e_out_r, z_e0),
                (e_out_r, z_e0 + e_t),
                (e_in_r, z_e0 + e_t),
            ],
            24,
            270.0,
        );
        for k in 0..g.num_planets.max(1) {
            let a = std::f32::consts::TAU * (k as f32) / (g.num_planets.max(1) as f32);
            carrier_fasteners_mesh.append_translated(
                &e_proto,
                [
                    dims.carrier_orbit_radius_mm * a.cos(),
                    dims.carrier_orbit_radius_mm * a.sin(),
                    0.0,
                ],
            );
        }
    }

    let eb_start_deg = 5.0_f32;
    let eb_arc_deg = (arc_deg - 10.0).max(60.0);
    let mut endbell_fasteners_mesh = TriMesh::empty();
    let mnt_bolts = h.mounting_bolt_count.clamp(3, 12);
    let mnt_head_r = 0.5 * cots.housing_bolt.head_dia_mm;
    let mnt_head_h = cots.housing_bolt.head_height_mm.min(3.8);
    let cb_depth_end = (cots.housing_bolt.head_height_mm * 0.65).min(h.flange_thickness_mm * 0.52);
    for k in 0..mnt_bolts {
        let a = std::f32::consts::TAU * (k as f32) / (mnt_bolts as f32);
        let bx = mnt_bolt_pcd_r * a.cos();
        let by = mnt_bolt_pcd_r * a.sin();
        if cutaway
            && !super::brep::hole_inside_cutaway_sector(
                bx,
                by,
                0.5 * cots.housing_bolt.counterbore_dia_mm,
                0.0,
                0.5 * dims.endbell_od_mm,
                eb_start_deg,
                eb_arc_deg,
            )
        {
            continue;
        }
        let head = solid_socket_bolt(
            bx,
            by,
            mnt_head_r,
            z_endbell_bot + cb_depth_end - mnt_head_h,
            z_endbell_bot + cb_depth_end,
            false,
            18,
        );
        endbell_fasteners_mesh.append_translated(&head, [0.0, 0.0, 0.0]);
    }
    let dowel_r = 0.5 * cots.dowel_pin.diameter_mm;
    let dowel_offset_ang = std::f32::consts::PI / (mnt_bolts as f32);
    for d_idx in 0..2 {
        let a = dowel_offset_ang + (d_idx as f32) * std::f32::consts::PI;
        let dx = mnt_bolt_pcd_r * a.cos();
        let dy = mnt_bolt_pcd_r * a.sin();
        if cutaway
            && !super::brep::hole_inside_cutaway_sector(
                dx,
                dy,
                dowel_r,
                0.0,
                0.5 * dims.endbell_od_mm,
                eb_start_deg,
                eb_arc_deg,
            )
        {
            continue;
        }
        let rear_pin = solid_cylinder(
            dx,
            dy,
            dowel_r,
            z_endbell_bot + 0.8,
            z_endbell_top + 4.0,
            16,
        );
        endbell_fasteners_mesh.append_translated(&rear_pin, [0.0, 0.0, 0.0]);
    }

    let mut housing_fasteners_mesh = circlip_front_mesh;
    if let Some((pin_pcd_r, r_pin, pin_count)) = env.ring_insert_dowels {
        // Keep dowel ends flush within the RingGearInsert face width so they never clash into MainOutputBearing.
        let ins_start_deg = 2.0_f32;
        let ins_arc_deg = (arc_deg - 4.0).max(60.0);
        let pin_z0 = gb.z_gear_bot + 0.15;
        let pin_z1 = (gb.z_gear_top - 0.15).max(pin_z0 + 1.0);
        for k in 0..pin_count {
            let a = std::f32::consts::TAU * (k as f32) / (pin_count as f32);
            let px = pin_pcd_r * a.cos();
            let py = pin_pcd_r * a.sin();
            if cutaway
                && !super::brep::hole_inside_cutaway_sector(
                    px,
                    py,
                    r_pin,
                    0.0,
                    env.insert_or,
                    ins_start_deg,
                    ins_arc_deg,
                )
            {
                continue;
            }
            let r_pin_mesh = solid_cylinder(
                px,
                py,
                r_pin,
                pin_z0,
                pin_z1,
                12,
            );
            housing_fasteners_mesh.append_translated(&r_pin_mesh, [0.0, 0.0, 0.0]);
        }
    }

    let mut rotor_fasteners_mesh = circlip_rear_mesh;
    if !motor_out.coupler_bolts_mesh.positions.is_empty() {
        rotor_fasteners_mesh.append_translated(&motor_out.coupler_bolts_mesh, [0.0, 0.0, 0.0]);
    }
    if !gb.cots_pins_mesh.positions.is_empty() {
        carrier_fasteners_mesh.append_translated(&gb.cots_pins_mesh, [0.0, 0.0, 0.0]);
    }

    // 5. Annular FOC Motor Driver Board (reusing resolved COTS)
    let driver_part = build_driver_board_part(
        design,
        cots,
        housing_inner_r,
        z_pcb_bot,
        z_pcb_top,
        driver_bay_mm,
        opts.include_cad_specs,
    );

    // 6. Monolithic CNC Rear Endbell + Monotonic Stator Tower + rotor_bearing H7 Seat + PCB Standoffs
    let tower_bay_or = stator_tower_outer_radius_mm(design, cots.rotor_bearing.od_mm);
    let hub_brg_or = tower_bay_or.max(rear_brg_or + 1.2);
    let stator_seat_or = tower_bay_or;
    let end_or = 0.5 * dims.endbell_od_mm;
    let rear_brg_seat_r = rear_brg_or + 0.08;
    let z_rear_seat_0 = z_rear_brg_0 - 0.06;
    let (_pcb_or, _pcb_ir, pcb_mnt_r, pcb_mnt_angs) =
        pcb_mechanical_layout_with_cots(design, housing_inner_r, cots);

    let stator_z0 = env.stator_z0;
    let stator_z1 = env.stator_z1;
    let z_stator_flange = (motor_out.z_motor_bot + 1.0).min(stator_z0 - 0.5);
    let z_tower_top = (stator_z1 - 0.3).max(z_stator_flange + 1.5);
    let z_brg_collar_top = (z_rear_brg_1 + 0.6)
        .min(z_pcb_bot - 0.6)
        .max(z_endbell_top + 0.8);

    let ret_lip_r = (rear_brg_or - cots.rotor_bearing.shoulder_min_radial_mm * 0.85)
        .max(rear_brg_ir + 1.05)
        .min(rear_brg_or - 0.4);
    let tower_ir = (rear_brg_ir + cots.rotor_bearing.shoulder_min_radial_mm + 0.55)
        .min(rear_brg_or - 0.35)
        .max(rear_brg_ir + 0.9);

    let prep = effective_thread_prep(design);
    let (pcb_drill_d, _) = screw_hole_spec(cots.pcb_mount_screw, prep);
    let pcb_hole_r = 0.5 * pcb_drill_d;
    let standoff_or = pcb_hole_r + 1.8;

    let mut endbell_holes = Vec::new();
    for k in 0..mnt_bolts {
        let a = (std::f32::consts::TAU * (k as f32) / (mnt_bolts as f32)) as f64;
        endbell_holes.push(AxialHoleSpec {
            cx_mm: (mnt_bolt_pcd_r as f64) * a.cos(),
            cy_mm: (mnt_bolt_pcd_r as f64) * a.sin(),
            through_r_mm: (0.5 * cots.housing_bolt.clearance_h13_mm) as f64,
            z_bot_mm: z_endbell_bot as f64,
            z_top_mm: z_endbell_top as f64,
            cb_r_mm: Some((0.5 * cots.housing_bolt.counterbore_dia_mm) as f64),
            cb_depth_mm: Some(cb_depth_end.max(0.6) as f64),
            cb_from_top: false,
            segments: 16,
            label: format!("Endbell Mount {}", cots.housing_bolt.label),
            fit_class: "H13",
        });
    }
    for d_idx in 0..2 {
        let a = (dowel_offset_ang + (d_idx as f32) * std::f32::consts::PI) as f64;
        endbell_holes.push(AxialHoleSpec {
            cx_mm: (mnt_bolt_pcd_r as f64) * a.cos(),
            cy_mm: (mnt_bolt_pcd_r as f64) * a.sin(),
            through_r_mm: dowel_r as f64,
            z_bot_mm: z_endbell_bot as f64,
            z_top_mm: z_endbell_top as f64,
            cb_r_mm: None,
            cb_depth_mm: None,
            cb_from_top: false,
            segments: 14,
            label: format!("Endbell Dowel Ø{:.1}", cots.dowel_pin.diameter_mm),
            fit_class: "h6",
        });
    }

    let mut endbell_cad_holes_plate = Vec::new();
    for h_ax in &endbell_holes {
        endbell_cad_holes_plate.push(
            if let (Some(cbr), Some(cbd)) = (h_ax.cb_r_mm, h_ax.cb_depth_mm) {
                HoleFeature2D::counterbored(
                    [h_ax.cx_mm, h_ax.cy_mm],
                    h_ax.through_r_mm,
                    (cbr, cbd, h_ax.cb_from_top),
                    h_ax.segments,
                    h_ax.label.clone(),
                    h_ax.fit_class,
                )
            } else {
                HoleFeature2D::plain(
                    h_ax.cx_mm,
                    h_ax.cy_mm,
                    h_ax.through_r_mm,
                    h_ax.segments,
                    h_ax.label.clone(),
                    h_ax.fit_class,
                )
            },
        );
    }
    for (p_i, &ma) in pcb_mnt_angs.iter().enumerate() {
        endbell_cad_holes_plate.push(HoleFeature2D::plain(
            (pcb_mnt_r * ma.cos()) as f64,
            (pcb_mnt_r * ma.sin()) as f64,
            pcb_hole_r as f64,
            12,
            format!("PCB Standoff #{p_i} M2.5"),
            "Tap/Insert",
        ));
    }

    let bosses: Vec<AxialBossSpec> = pcb_mnt_angs
        .iter()
        .enumerate()
        .map(|(s_i, &ma)| AxialBossSpec {
            name: format!("PCB_Standoff_{s_i}"),
            cx_mm: (pcb_mnt_r * ma.cos()) as f64,
            cy_mm: (pcb_mnt_r * ma.sin()) as f64,
            outer_r_mm: standoff_or as f64,
            hole_r_mm: pcb_hole_r as f64,
            z_base_mm: z_endbell_top as f64,
            z_top_mm: z_pcb_bot as f64,
            hole_exit_z_mm: z_endbell_bot as f64,
            segments: 16,
        })
        .collect();

    let mut endbell_full_rz = vec![
        (ret_lip_r, z_endbell_bot),
        (end_or - 0.45, z_endbell_bot),
        (end_or, z_endbell_bot + 0.45),
        (end_or, z_endbell_top),
        (hub_brg_or, z_endbell_top),
    ];
    if (hub_brg_or - tower_bay_or).abs() > 0.08 && z_brg_collar_top > z_endbell_top + 0.2 {
        endbell_full_rz.extend_from_slice(&[
            (hub_brg_or, z_brg_collar_top),
            (tower_bay_or, z_brg_collar_top),
        ]);
    }
    if (stator_seat_or - tower_bay_or).abs() > 0.08 {
        endbell_full_rz.extend_from_slice(&[
            (tower_bay_or, z_stator_flange),
            (stator_seat_or, z_stator_flange),
        ]);
    }
    endbell_full_rz.extend_from_slice(&[
        (stator_seat_or, z_tower_top - 0.35),
        (stator_seat_or - 0.35, z_tower_top),
        (tower_ir, z_tower_top),
        (tower_ir, z_rear_brg_1),
        (rear_brg_seat_r, z_rear_brg_1),
        (rear_brg_seat_r, z_rear_seat_0),
        (ret_lip_r, z_rear_seat_0),
    ]);

    let flange_plate = ExtrudedCadPart {
        name: "RearEndbell_FlangePlate".to_string(),
        z0_mm: z_endbell_bot as f64,
        z1_mm: z_endbell_top as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, end_or as f64, 72, "CUT_OUTER"),
        // Internal radial weld seam joining the flange plate to the revolved stator tower:
        // tagged "SEAM_JOIN" so print compensation shifts both sides identically by xy_contour_comp_mm.
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            hub_brg_or as f64,
            48,
            "SEAM_JOIN",
        )],
        circular_holes: endbell_cad_holes_plate,
    };
    let mut tower_mesh_rz = vec![
        [ret_lip_r as f64, z_endbell_bot as f64],
        [hub_brg_or as f64, z_endbell_bot as f64],
    ];
    if (hub_brg_or - tower_bay_or).abs() > 0.08 && z_brg_collar_top > z_endbell_top + 0.2 {
        tower_mesh_rz.extend_from_slice(&[
            [hub_brg_or as f64, z_brg_collar_top as f64],
            [tower_bay_or as f64, z_brg_collar_top as f64],
        ]);
    }
    if (stator_seat_or - tower_bay_or).abs() > 0.08 {
        tower_mesh_rz.extend_from_slice(&[
            [tower_bay_or as f64, z_stator_flange as f64],
            [stator_seat_or as f64, z_stator_flange as f64],
        ]);
    }
    tower_mesh_rz.extend_from_slice(&[
        [stator_seat_or as f64, (z_tower_top - 0.35) as f64],
        [(stator_seat_or - 0.35) as f64, z_tower_top as f64],
        [tower_ir as f64, z_tower_top as f64],
        [tower_ir as f64, z_rear_brg_1 as f64],
        [rear_brg_seat_r as f64, z_rear_brg_1 as f64],
        [rear_brg_seat_r as f64, z_rear_seat_0 as f64],
        [ret_lip_r as f64, z_rear_seat_0 as f64],
    ]);

    let endbell_unified = UnifiedRevolvedPart {
        name: "RearEndbell".to_string(),
        rz_profile_mm: endbell_full_rz
            .iter()
            .map(|&(r, z)| [r as f64, z as f64])
            .collect(),
        flange_segments_for_mesh: vec![flange_plate],
        mesh_only_revolutions: vec![RevolvedCadPart {
            name: "RearEndbell_StatorTower".to_string(),
            axis_xy_mm: [0.0, 0.0],
            rz_profile_mm: tower_mesh_rz,
            segments: 48,
        }],
        extra_extrusions: Vec::new(),
        holes: endbell_holes,
        bosses,
        segments: 72,
    };

    let endbell_mesh = if cutaway {
        let eb_flange = endbell_unified
            .flange_segments_for_mesh
            .first()
            .map(|fl| {
                fl.to_cutaway_tri_mesh(
                    hub_brg_or as f64,
                    end_or as f64,
                    eb_start_deg as f64,
                    eb_arc_deg as f64,
                    64,
                )
            })
            .unwrap_or_else(TriMesh::empty);
        let mut eb = eb_flange;
        if let Some(tower_rev) = endbell_unified.mesh_only_revolutions.first() {
            let tower_rz_f32: Vec<(f32, f32)> = tower_rev
                .rz_profile_mm
                .iter()
                .map(|&[r, z]| (r as f32, z as f32))
                .collect();
            let mut tower_cut = revolve_profile_rz(&tower_rz_f32, 48, eb_arc_deg);
            rotate_mesh_z(&mut tower_cut, eb_start_deg.to_radians());
            eb.append_translated(&tower_cut, [0.0, 0.0, 0.0]);
        }
        for b in &endbell_unified.bosses {
            let cx = b.cx_mm as f32;
            let cy = b.cy_mm as f32;
            let o_r = (b.outer_r_mm as f32).max(0.5);
            if super::brep::hole_inside_cutaway_sector(
                cx,
                cy,
                o_r,
                hub_brg_or,
                end_or,
                eb_start_deg,
                eb_arc_deg,
            ) {
                let i_r = (b.hole_r_mm as f32).max(0.25).min(o_r - 0.25);
                let z0 = b.z_base_mm.min(b.z_top_mm) as f32;
                let z1 = b.z_base_mm.max(b.z_top_mm) as f32;
                let bm = crate::geometry::extrude::extrude_annular_contour(
                    &crate::geometry::extrude::circle_contour(o_r, b.segments),
                    &crate::geometry::extrude::circle_contour(i_r, b.segments.max(12)),
                    z0,
                    z1,
                    0.0,
                    1,
                );
                eb.append_translated(&bm, [cx, cy, 0.0]);
            }
        }
        eb
    } else {
        endbell_unified.to_tri_mesh(0.0, 0.0)
    };

    let endbell_cad = if opts.include_cad_specs {
        Some(PartCadSpec::unified(endbell_unified, Vec::new()))
    } else {
        None
    };

    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let (fastener_pbr, fastener_hex) = steel_surface();

    let mut fastener_submeshes = vec![
        SubMesh::attached(
            "Rear Endbell Mounting Bolts & Dowels",
            endbell_fasteners_mesh,
            fastener_pbr,
            fastener_hex.clone(),
            PartRole::RearEndbell,
        ),
        SubMesh::attached(
            "Front Circlip & Ring Insert Dowels",
            housing_fasteners_mesh,
            fastener_pbr,
            fastener_hex.clone(),
            PartRole::RingHousing,
        ),
        SubMesh::attached(
            "Rotor Coupler Bolts, Pins & Rear Circlip",
            rotor_fasteners_mesh,
            fastener_pbr,
            fastener_hex.clone(),
            PartRole::RotorBell,
        ),
    ];
    fastener_submeshes.retain(|s| !s.mesh.positions.is_empty());

    let mut parts = vec![gb.input_part, gb.reduction_part, gb.housing_part];
    if let Some(insert_part) = gb.insert_part {
        parts.push(insert_part);
    }
    parts.extend([
        gb.output_part,
        GeneratedPart {
            role: PartRole::Bearings,
            name: PartRole::Bearings.display_name().to_string(),
            mesh: bearings_mesh,
            pbr: bearing_pbr,
            hex_color: "#5C616B".to_string(),
            printable_for_stl: false,
            fab_note: "COTS Metric Bearings (Buy Standard SKU)",
            cad_spec: None,
            submeshes: bearing_submeshes,
        },
        GeneratedPart {
            role: PartRole::Fasteners,
            name: PartRole::Fasteners.display_name().to_string(),
            mesh: carrier_fasteners_mesh,
            pbr: fastener_pbr,
            hex_color: fastener_hex,
            printable_for_stl: false,
            fab_note: "COTS DIN 912 / 6325 / 471 / 472 (Buy Standard SKU)",
            cad_spec: None,
            submeshes: fastener_submeshes,
        },
        motor_out.stator_part,
        motor_out.windings_part,
        motor_out.rotor_part,
        motor_out.magnets_part,
        driver_part,
        GeneratedPart {
            role: PartRole::RearEndbell,
            name: PartRole::RearEndbell.display_name().to_string(),
            mesh: endbell_mesh,
            pbr: housing_pbr,
            hex_color: housing_hex,
            printable_for_stl: true,
            fab_note: if design.manufacturing.fabrication_process.is_printed() {
                "3D Print + Heat-Set / Ream"
            } else {
                "CNC 3-Axis Mill / Lathe"
            },
            cad_spec: endbell_cad,
            submeshes: Vec::new(),
        },
    ]);

    GeneratedAssembly {
        parts,
        z_gear_bot: gb.z_gear_bot,
        z_gear_top: gb.z_gear_top,
        z_carrier_bot: gb.z_carrier_bot,
        z_motor_bot: motor_out.z_motor_bot,
        z_motor_top: motor_out.z_motor_top,
    }
}

/// Maps a structural `MaterialPreset` + `PartRole` to physically fitting PBR parameters and 3MF hex color,
/// preserving subtle tonal contrast between mating components that share a material.
pub fn material_pbr_and_hex(preset: MaterialPreset, role: PartRole) -> (PbrSurface, String) {
    let pbr = match (preset, role) {
        (MaterialPreset::Aluminum7075, PartRole::SunGear) => ([0.82, 0.80, 0.75, 1.0], 0.88, 0.26),
        (MaterialPreset::Aluminum7075, PartRole::PlanetGear) => {
            ([0.74, 0.77, 0.81, 1.0], 0.86, 0.28)
        }
        (MaterialPreset::Aluminum7075, PartRole::RingGearInsert) => {
            ([0.68, 0.72, 0.78, 1.0], 0.88, 0.28)
        }
        (MaterialPreset::Aluminum7075, PartRole::PlanetCarrier) => {
            ([0.67, 0.71, 0.77, 1.0], 0.84, 0.34)
        }
        (MaterialPreset::Aluminum7075, _) => ([0.78, 0.80, 0.84, 1.0], 0.86, 0.30),

        (MaterialPreset::Steel4140, PartRole::SunGear) => ([0.54, 0.50, 0.45, 1.0], 0.90, 0.26),
        (MaterialPreset::Steel4140, PartRole::PlanetGear) => ([0.43, 0.46, 0.51, 1.0], 0.92, 0.28),
        (MaterialPreset::Steel4140, PartRole::RingGearInsert) => {
            ([0.36, 0.39, 0.44, 1.0], 0.92, 0.26)
        }
        (MaterialPreset::Steel4140, PartRole::PlanetCarrier) => {
            ([0.48, 0.51, 0.56, 1.0], 0.90, 0.28)
        }
        (MaterialPreset::Steel4140, _) => ([0.40, 0.43, 0.48, 1.0], 0.90, 0.30),

        (MaterialPreset::CarbonNylonPA12, PartRole::SunGear) => {
            ([0.26, 0.28, 0.32, 1.0], 0.12, 0.56)
        }
        (MaterialPreset::CarbonNylonPA12, PartRole::PlanetGear) => {
            ([0.19, 0.21, 0.24, 1.0], 0.10, 0.62)
        }
        (MaterialPreset::CarbonNylonPA12, PartRole::PlanetCarrier) => {
            ([0.22, 0.24, 0.27, 1.0], 0.10, 0.60)
        }
        (MaterialPreset::CarbonNylonPA12, _) => ([0.16, 0.17, 0.19, 1.0], 0.10, 0.65),

        (MaterialPreset::Petg, PartRole::SunGear) => ([0.34, 0.68, 0.90, 1.0], 0.05, 0.38),
        (MaterialPreset::Petg, PartRole::PlanetGear) => ([0.19, 0.47, 0.73, 1.0], 0.05, 0.42),
        (MaterialPreset::Petg, PartRole::PlanetCarrier) => ([0.28, 0.60, 0.86, 1.0], 0.05, 0.40),
        (MaterialPreset::Petg, _) => preset.pbr_params(),
    };
    (pbr, rgba_to_hex(pbr.0))
}

fn rgba_to_hex(rgba: [f32; 4]) -> String {
    let ch = |v: f32| -> u8 { (v.clamp(0.0, 1.0) * 255.0).round() as u8 };
    format!("#{:02X}{:02X}{:02X}", ch(rgba[0]), ch(rgba[1]), ch(rgba[2]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{DesignPreset, GearboxSpec};

    fn verify_asm_watertight(design: &ActuatorDesign, cutaway: bool, label: &str) {
        let asm = build_assembly(design, cutaway);
        let expected_parts = if design.manufacturing.split_ring_housing {
            13
        } else {
            12
        };
        assert_eq!(asm.parts.len(), expected_parts);
        for part in &asm.parts {
            let diag = part.mesh.verify_watertight().unwrap_or_else(|e| {
                panic!(
                    "Part {:?} ({}) cutaway={} failed watertight check: {:?}",
                    part.role, label, cutaway, e
                )
            });
            assert!(diag.triangle_count >= 12);
            for sub in &part.submeshes {
                sub.mesh.verify_watertight().unwrap_or_else(|e| {
                    panic!("Submesh {} ({}) failed: {:?}", sub.label, label, e)
                });
            }
        }
    }

    #[test]
    fn all_presets_generate_watertight_meshes_full_and_cutaway() {
        for preset in DesignPreset::ALL {
            let design = preset.build();
            for cutaway in [false, true] {
                verify_asm_watertight(&design, cutaway, preset.label());
            }
        }
    }

    #[test]
    fn all_gearbox_and_stator_combinations_are_watertight() {
        for gb_kind in GearboxKind::ALL {
            for sk in StatorKind::ALL {
                let mut d = DesignPreset::Qdd36R8.build();
                d.set_gearbox_kind(gb_kind);
                d.set_stator_kind(sk);
                verify_asm_watertight(&d, true, &format!("{gb_kind:?}+{sk:?}"));
                verify_asm_watertight(&d, false, &format!("{gb_kind:?}+{sk:?}"));
            }
        }
    }

    #[test]
    fn windings_stay_inside_rotor_bell_axial_envelope() {
        for sk in StatorKind::ALL {
            let mut d = DesignPreset::Qdd48R9.build();
            d.set_stator_kind(sk);
            let asm = build_assembly(&d, false);
            // RotorBell +Z drive plate spans [z_motor_top - 2.4, z_motor_top]; windings must clear it
            let bot_z = asm.z_motor_bot;
            let drive_plate_bot_z = asm.z_motor_top - 2.4;
            let max_stator_r = 0.5 * d.motor.stator_od_mm + 0.05;
            let wind = asm
                .parts
                .iter()
                .find(|p| p.role == PartRole::CopperWindings)
                .unwrap();
            for mesh in std::iter::once(&wind.mesh).chain(wind.submeshes.iter().map(|s| &s.mesh)) {
                for p in &mesh.positions {
                    let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
                    assert!(
                        r <= max_stator_r,
                        "Stator {:?} winding r={:.2} exceeded stator OD/2 ({:.2})",
                        sk,
                        r,
                        max_stator_r
                    );
                    assert!(
                        p[2] > bot_z + 0.05 && p[2] < drive_plate_bot_z - 0.05,
                        "Stator {:?} winding z={:.2} outside [{:.2}, {:.2}]",
                        sk,
                        p[2],
                        bot_z,
                        drive_plate_bot_z
                    );
                }
            }
        }
    }

    #[test]
    fn helical_gear_generates_watertight_meshes() {
        let mut design = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = design.gearbox {
            g.helix_angle_deg = 15.0;
        }
        verify_asm_watertight(&design, false, "helical");
    }

    #[test]
    fn material_changes_update_part_colors_and_pbr() {
        let mut design = DesignPreset::Qdd36R8.build();
        let baseline = build_assembly(&design, false);
        let base_housing_pbr = baseline
            .parts
            .iter()
            .find(|p| p.role == PartRole::RingHousing)
            .unwrap()
            .pbr;

        design.gear_material = MaterialPreset::Petg;
        design.housing_material = MaterialPreset::CarbonNylonPA12;
        design.carrier_material = MaterialPreset::Steel4140;
        let updated = build_assembly(&design, false);

        let housing = updated
            .parts
            .iter()
            .find(|p| p.role == PartRole::RingHousing)
            .unwrap();
        let sun = updated
            .parts
            .iter()
            .find(|p| p.role == PartRole::SunGear)
            .unwrap();
        let carrier = updated
            .parts
            .iter()
            .find(|p| p.role == PartRole::PlanetCarrier)
            .unwrap();

        assert_ne!(housing.pbr, base_housing_pbr);
        assert!(housing.pbr.0[0] < 0.25 && housing.pbr.1 < 0.2);
        assert!(sun.pbr.0[2] > sun.pbr.0[0] && sun.pbr.1 < 0.1);
        assert!(carrier.pbr.1 > 0.8);
    }

    #[test]
    fn driver_board_fits_inside_bay_and_scales_cleanly() {
        for od in [60.0_f32, 96.0, 140.0] {
            let mut d = DesignPreset::Qdd36R8.build();
            d.scale_to_outer_diameter(od);
            let asm = build_assembly(&d, false);
            let rep = validate_design(&d);
            let housing_ir = 0.5 * rep.dims.housing_id_mm;
            let driver_bay = rep.envelope.driver_bay_mm;
            let z_pcb_top = asm.z_motor_bot - d.housing.axial_clearance_mm;
            let z_endbell_top = z_pcb_top - rep.envelope.pcb_thickness_mm - driver_bay;

            let pcb = asm
                .parts
                .iter()
                .find(|p| p.role == PartRole::DriverBoard)
                .unwrap();
            assert_eq!(pcb.submeshes.len(), 7);
            for mesh in std::iter::once(&pcb.mesh).chain(pcb.submeshes.iter().map(|s| &s.mesh)) {
                mesh.verify_watertight().expect("PCB submesh watertight");
                for p in &mesh.positions {
                    let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
                    assert!(
                        r < housing_ir,
                        "PCB radius {r} exceeded housing inner {housing_ir}"
                    );
                    assert!(
                        p[2] > z_endbell_top + 0.05 && p[2] < asm.z_motor_bot - 0.05,
                        "PCB z={:.2} breached bay ({:.2}..{:.2})",
                        p[2],
                        z_endbell_top,
                        asm.z_motor_bot
                    );
                }
            }
        }
    }

    #[test]
    fn annular_pcb_and_cycloidal_cam_journal_invariants() {
        let d = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&d);
        let (_, pcb_ir, _, _) =
            pcb_mechanical_layout_with_cots(&d, 0.5 * rep.dims.housing_id_mm, &rep.cots);
        let asm = build_assembly(&d, false);
        let pcb = asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::DriverBoard)
            .unwrap();
        for mesh in std::iter::once(&pcb.mesh).chain(pcb.submeshes.iter().map(|s| &s.mesh)) {
            for p in &mesh.positions {
                let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
                assert!(
                    r >= pcb_ir - 0.05,
                    "Annular PCB geometry vertex r={r:.2} invaded stator tower clearance pcb_ir={pcb_ir:.2}"
                );
            }
        }

        // Cycloidal eccentric cam lobe diameter must match COTS cam bearing bore (h5)
        let c_design = DesignPreset::Qdd36C15.build();
        let c_rep = validate_design(&c_design);
        let c_asm = build_assembly(&c_design, false);
        let cam = c_asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::SunGear)
            .unwrap();
        let crate::geometry::CadBody::StackedExtrusions(ref cam_st) =
            cam.cad_spec.as_ref().unwrap().body
        else {
            panic!("expected StackedExtrusions for EccentricCam");
        };
        let lobe = cam_st
            .layers
            .iter()
            .find(|l| l.name == "EccentricLobe_A")
            .unwrap();
        let lobe_r = lobe.outer.exact_circle.unwrap().1;
        assert!(
            (lobe_r * 2.0 - c_rep.cots.planet_or_cam_bearing.bore_mm as f64).abs() < 0.05,
            "Eccentric lobe OD ({:.2}) != cam bearing bore ({:.2})",
            lobe_r * 2.0,
            c_rep.cots.planet_or_cam_bearing.bore_mm
        );
    }

    #[test]
    fn no_carrier_bearing_or_ring_barrel_overlap_up_to_145mm() {
        for preset in [
            DesignPreset::Qdd36R8,
            DesignPreset::Qdd48R9,
            DesignPreset::Qdd36C15,
        ] {
            for target_od in [133.5_f32, 138.0, 142.0, 145.0] {
                let mut d = preset.build();
                d.scale_to_outer_diameter(target_od);
                d.snap_gearbox_to_valid();
                let rep = validate_design(&d);
                assert!(
                    rep.cots.main_output_bearing.od_mm <= rep.dims.housing_id_mm - 1.2,
                    "{preset:?} OD {target_od}: bearing OD {} > housing ID {} - 1.2",
                    rep.cots.main_output_bearing.od_mm,
                    rep.dims.housing_id_mm
                );
                for cutaway in [false, true] {
                    let asm = build_assembly(&d, cutaway);
                    let carrier = asm
                        .parts
                        .iter()
                        .find(|p| p.role == PartRole::PlanetCarrier)
                        .unwrap();
                    let carrier_max_r = carrier
                        .mesh
                        .positions
                        .iter()
                        .map(|p| (p[0] * p[0] + p[1] * p[1]).sqrt())
                        .fold(0.0_f32, f32::max);
                    assert!(
                        carrier_max_r <= 0.5 * rep.cots.main_output_bearing.bore_mm - 0.08,
                        "{preset:?} OD {target_od} cut={cutaway}: carrier r={carrier_max_r:.2} > brg bore r={:.2}",
                        0.5 * rep.cots.main_output_bearing.bore_mm
                    );
                    if let Some(insert) = asm
                        .parts
                        .iter()
                        .find(|p| p.role == PartRole::RingGearInsert)
                    {
                        let insert_max_r = insert
                            .mesh
                            .positions
                            .iter()
                            .map(|p| (p[0] * p[0] + p[1] * p[1]).sqrt())
                            .fold(0.0_f32, f32::max);
                        assert!(
                            insert_max_r <= 0.5 * rep.dims.housing_id_mm + 2.0,
                            "{preset:?} OD {target_od}: ring insert exceeded pocket"
                        );
                        insert.mesh.verify_watertight().expect("insert watertight");
                    }
                    carrier
                        .mesh
                        .verify_watertight()
                        .expect("carrier watertight");
                    asm.parts
                        .iter()
                        .find(|p| p.role == PartRole::RingHousing)
                        .unwrap()
                        .mesh
                        .verify_watertight()
                        .expect("housing barrel watertight");
                }
            }
        }
    }

    #[test]
    fn cutaway_keeps_all_magnets_and_planet_bearings_visible() {
        let mut d = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = d.gearbox {
            g.num_planets = 3;
        }
        let full_asm = build_assembly(&d, false);
        let cut_asm = build_assembly(&d, true);

        let full_mag = full_asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::MagnetPoles)
            .unwrap();
        let cut_mag = cut_asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::MagnetPoles)
            .unwrap();
        let full_mag_tris = full_mag.mesh.indices.len()
            + full_mag
                .submeshes
                .iter()
                .map(|s| s.mesh.indices.len())
                .sum::<usize>();
        let cut_mag_tris = cut_mag.mesh.indices.len()
            + cut_mag
                .submeshes
                .iter()
                .map(|s| s.mesh.indices.len())
                .sum::<usize>();
        assert_eq!(
            full_mag_tris, cut_mag_tris,
            "Cutaway should keep full 360-deg magnet array visible"
        );

        // Verify Bearings submeshes provide Rear Rotor Bearing (attached to RearEndbell) + all 3 orbiting planet bearings
        let cut_brg = cut_asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::Bearings)
            .unwrap();
        let rep = validate_design(&d);
        let orbiting_brgs: Vec<_> = cut_brg
            .submeshes
            .iter()
            .filter(|s| s.orbit_index.is_some())
            .collect();
        assert_eq!(
            orbiting_brgs.len(),
            3,
            "All 3 planet needle bearings must stay present in cutaway mode"
        );
        assert!(
            cut_brg
                .submeshes
                .iter()
                .any(|s| s.attach_role == Some(PartRole::RearEndbell)),
            "Rear rotor bearing must attach to RearEndbell for accurate explode kinematics"
        );
        for sub in &orbiting_brgs {
            sub.mesh
                .verify_watertight()
                .expect("planet bearing submesh watertight");
            assert!(
                sub.mesh.positions.iter().any(|p| p[2] > -0.5)
                    && sub
                        .mesh
                        .positions
                        .iter()
                        .all(|p| (p[0] * p[0] + p[1] * p[1]).sqrt()
                            < 0.6 * rep.cots.planet_or_cam_bearing.od_mm),
                "Each planet bearing submesh should be centered cleanly at local origin"
            );
        }
    }

    #[test]
    fn axial_non_interference_and_fastener_attachment_invariants() {
        for preset in DesignPreset::ALL {
            let mut d = preset.build();
            let rep = validate_design(&d);
            let env = &rep.envelope;
            let asm = build_assembly(&d, false);

            // 1. RotorBell shaft tip must never protrude past rear endbell mounting face z_endbell_bot
            let rotor = asm
                .parts
                .iter()
                .find(|p| p.role == PartRole::RotorBell)
                .unwrap();
            let min_rotor_z = rotor
                .mesh
                .positions
                .iter()
                .map(|p| p[2])
                .fold(f32::INFINITY, f32::min);
            assert!(
                min_rotor_z >= env.z_endbell_bot - 1e-3,
                "{:?}: RotorBell shaft tip ({min_rotor_z:.2}) protrudes past z_endbell_bot ({:.2})",
                preset,
                env.z_endbell_bot
            );

            // 2. Rotor coupler shear pins attached to RotorBell must stay strictly below z_gear_bot (0.0)
            let fasteners = asm
                .parts
                .iter()
                .find(|p| p.role == PartRole::Fasteners)
                .unwrap();
            let rotor_fast = fasteners
                .submeshes
                .iter()
                .find(|s| s.attach_role == Some(PartRole::RotorBell))
                .expect("Rotor coupler fasteners must attach to RotorBell");
            let max_coupler_z = rotor_fast
                .mesh
                .positions
                .iter()
                .map(|p| p[2])
                .fold(f32::NEG_INFINITY, f32::max);
            assert!(
                max_coupler_z < env.z_gear_bot,
                "{:?}: Rotor coupler shear pins ({max_coupler_z:.2}) penetrated z_gear_bot ({:.2})",
                preset,
                env.z_gear_bot
            );

            // 3. Front circlip & ring dowels must attach to RingHousing (NOT RearEndbell)
            assert!(
                fasteners
                    .submeshes
                    .iter()
                    .any(|s| s.attach_role == Some(PartRole::RingHousing)),
                "{:?}: Front circlip & ring dowels must attach to RingHousing",
                preset
            );

            // 4. Small axial_clearance_mm (< 0.6 mm) must NOT cause input gear drive hub to overlap z_motor_top
            d.housing.axial_clearance_mm = 0.4;
            let z_drive = super::super::gearbox::gear_input_drive_z0(&d);
            assert!(
                z_drive >= -d.housing.axial_clearance_mm - 1e-4,
                "{:?}: gear_input_drive_z0 ({z_drive:.2}) overlapped z_motor_top ({:.2})",
                preset,
                -d.housing.axial_clearance_mm
            );
        }

        // 5. TriMesh::to_bevy_mesh emits compact Indices::U16 for normal actuator parts
        let d = DesignPreset::Qdd36R8.build();
        let asm = build_assembly(&d, false);
        let rotor = asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::RotorBell)
            .unwrap();
        let bevy_mesh = rotor.mesh.to_bevy_mesh(34.0);
        assert!(
            matches!(bevy_mesh.indices(), Some(bevy::mesh::Indices::U16(_))),
            "Parts with <= 65535 vertices must use compact Indices::U16"
        );

        // 6. Cutaway RotorBell & attached central bearing/coupler hardware stay 360 deg so the bell
        //    spins through the static GPU section cut while its central bearing/coupler hub remains whole.
        let full_rotor = asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::RotorBell)
            .unwrap();
        let cut_asm = build_assembly(&d, true);
        let cut_rotor = cut_asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::RotorBell)
            .unwrap();
        assert_eq!(
            full_rotor.mesh.indices.len(),
            cut_rotor.mesh.indices.len(),
            "RotorBell keeps full 360-deg geometry for live GPU section clipping"
        );
        let rep_qdd = validate_design(&d);
        let keep_hub_r = crate::geometry::rotor_keep_hub_radius_mm(&d, &rep_qdd.cots);
        assert!(
            keep_hub_r >= 0.5 * rep_qdd.cots.rotor_bearing.od_mm
                && keep_hub_r < rep_qdd.envelope.mag_ir,
            "rotor_keep_hub_radius_mm ({keep_hub_r:.2}) must enclose rotor bearing OD & stay inside mag_ir"
        );
    }
}
