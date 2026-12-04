use crate::design::{ActuatorDesign, GearboxKind, MaterialPreset, StatorKind, validate_design};

use super::extrude::{revolve_profile_rz, solid_socket_bolt};
use super::gearbox::build_gearbox_subassembly;
use super::motor::build_motor_subassembly;
use super::pcb::build_driver_board_part;
use super::tri_mesh::TriMesh;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PartRole {
    SunGear,
    PlanetGear,
    RingHousing,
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
    pub const ALL: [Self; 12] = [
        Self::SunGear,
        Self::PlanetGear,
        Self::RingHousing,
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
            Self::RingHousing => "ring_housing",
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
            Self::RingHousing => "Ring Gear & Housing",
            Self::PlanetCarrier => "Planet Carrier",
            Self::Bearings => "Bearings",
            Self::Fasteners => "Fasteners",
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
        match (self, design.gearbox.kind(), design.motor.stator_topology.kind()) {
            (Self::SunGear, GearboxKind::Cycloidal, _) => "Eccentric Cam & Shaft",
            (Self::PlanetGear, GearboxKind::Cycloidal, _) => "Cycloidal Discs",
            (Self::RingHousing, GearboxKind::Cycloidal, _) => "Pin Ring & Housing",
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
            Self::SunGear => 8.0,
            Self::PlanetGear => 20.0,
            Self::RingHousing => 0.0,
            Self::Bearings => 32.0,
            Self::PlanetCarrier | Self::Fasteners => 44.0,
        }
    }
}

/// RGBA base color [0..1], metallic [0..1], and perceptual roughness [0..1].
pub type PbrSurface = ([f32; 4], f32, f32);

#[derive(Debug, Clone)]
pub struct SubMesh {
    pub label: String,
    pub mesh: TriMesh,
    pub pbr: PbrSurface,
    pub hex_color: String,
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
    /// Whether this part is included in printable STL packs.
    pub printable_for_stl: bool,
    /// Optional additional sub-meshes with distinct colors (e.g. second cycloidal disc, ring rollers, South poles, PCB subcomponents).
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

/// Generate all 12 CAD components across interchangeable gearbox & stator topologies.
pub fn build_assembly(design: &ActuatorDesign, cutaway: bool) -> GeneratedAssembly {
    let report = validate_design(design);
    let dims = &report.dims;
    let m = &design.motor;
    let h = &design.housing;

    let arc_deg = if cutaway {
        h.cutaway_arc_deg.clamp(90.0, 330.0)
    } else {
        360.0
    };

    // 1. Motor Stator, Copper Windings, Rotor Bell & Magnets
    let motor_out = build_motor_subassembly(design, dims, cutaway, arc_deg);
    let driver_bay_mm = (m.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let z_pcb_top = motor_out.z_motor_bot - h.axial_clearance_mm;
    let z_pcb_bot = z_pcb_top - 1.6;
    let z_endbell_top = z_pcb_bot - driver_bay_mm;
    let z_endbell_bot = z_endbell_top - h.flange_thickness_mm;

    let housing_outer_r = 0.5 * dims.housing_od_mm;
    let housing_inner_r = 0.5 * dims.housing_id_mm;

    // 2. Modular Gearbox Subassembly (Planetary or Cycloidal)
    let gb = build_gearbox_subassembly(
        design,
        dims,
        cutaway,
        arc_deg,
        z_endbell_top,
        housing_inner_r,
        housing_outer_r,
    );

    // 3. Precision Sealed Bearings (outer output bearing + rear motor shaft bearing)
    let out_brg_ir = (gb.carrier_od_r + 0.15).min(housing_inner_r - 2.0);
    let out_brg_or = (housing_inner_r - 0.15).max(out_brg_ir + 1.5);
    let out_brg_rz = bearing_race_profile(out_brg_ir, out_brg_or, gb.z_carrier_bot, gb.z_carrier_top);
    let mut bearings_mesh = revolve_profile_rz(&out_brg_rz, 64, arc_deg);

    let rear_brg_ir = (0.5 * design.gearbox.input_bore_mm() + 0.2).max(3.0);
    let rear_brg_or = (0.5 * m.effective_inner_bore_mm() * 0.44).max(rear_brg_ir + 2.5);
    let rear_brg_rz = bearing_race_profile(
        rear_brg_ir,
        rear_brg_or,
        z_endbell_bot + 0.4,
        z_endbell_top - 0.4,
    );
    let rear_brg = revolve_profile_rz(&rear_brg_rz, 48, 360.0);
    bearings_mesh.append_translated(&rear_brg, [0.0, 0.0, 0.0]);

    // 4. Socket-Head Cap Fasteners (output flange bolts + rear mounting bolts)
    let mut carrier_fasteners_mesh = TriMesh::empty();
    let out_bolts = h.output_bolt_count.clamp(3, 12);
    let out_bcd_r = (0.5 * h.output_bolt_circle_mm)
        .min(gb.carrier_od_r - 2.0)
        .max(gb.carrier_id_r + 2.0);
    let bolt_r = (0.5 * h.output_bolt_dia_mm).clamp(1.2, 3.0);
    for k in 0..out_bolts {
        let a = std::f32::consts::TAU * (k as f32) / (out_bolts as f32);
        let head = solid_socket_bolt(
            out_bcd_r * a.cos(),
            out_bcd_r * a.sin(),
            bolt_r * 1.35,
            gb.carrier_bolt_z_top - 0.05,
            gb.carrier_bolt_z_top + 2.2,
            true,
            18,
        );
        carrier_fasteners_mesh.append_translated(&head, [0.0, 0.0, 0.0]);
    }
    let mut endbell_fasteners_mesh = TriMesh::empty();
    let mnt_bolts = h.mounting_bolt_count.clamp(3, 12);
    let mnt_r = housing_outer_r + 0.8;
    let mnt_bolt_r = (0.5 * h.mounting_bolt_dia_mm).clamp(1.2, 3.0);
    for k in 0..mnt_bolts {
        let a = std::f32::consts::TAU * (k as f32) / (mnt_bolts as f32);
        if cutaway && a.to_degrees() > arc_deg - 10.0 {
            continue;
        }
        let head = solid_socket_bolt(
            mnt_r * a.cos(),
            mnt_r * a.sin(),
            mnt_bolt_r * 1.25,
            z_endbell_bot - 2.4,
            z_endbell_bot - 0.02,
            false,
            18,
        );
        endbell_fasteners_mesh.append_translated(&head, [0.0, 0.0, 0.0]);
    }

    // 5. FOC Motor Driver Board
    let driver_part =
        build_driver_board_part(design, housing_inner_r, z_pcb_bot, z_pcb_top, driver_bay_mm);

    // 6. Rear Endbell (clears inner stator/toroidal turns)
    let end_ir = rear_brg_or + 0.15;
    let end_or = housing_outer_r + 2.0;
    let end_shoulder_r = (0.5 * m.effective_inner_bore_mm() - 0.2).max(end_ir + 1.5);
    let endbell_rz = vec![
        (end_ir, z_endbell_bot),
        (end_or - 0.6, z_endbell_bot),
        (end_or, z_endbell_bot + 0.6),
        (end_or, z_endbell_top),
        (housing_inner_r - 0.1, z_endbell_top),
        (housing_inner_r - 0.1, z_endbell_top + 2.0),
        (end_shoulder_r, z_endbell_top + 2.0),
        (end_shoulder_r, z_endbell_bot + 2.0),
        (end_ir, z_endbell_bot + 2.0),
    ];
    let endbell_mesh = revolve_profile_rz(&endbell_rz, 64, arc_deg);

    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let bearing_pbr = ([0.36, 0.38, 0.42, 1.0], 0.82, 0.32);
    let (fastener_pbr, fastener_hex) = steel_surface();

    let parts = vec![
        gb.input_part,
        gb.reduction_part,
        gb.housing_part,
        gb.output_part,
        GeneratedPart {
            role: PartRole::Bearings,
            name: PartRole::Bearings.display_name().to_string(),
            mesh: bearings_mesh,
            pbr: bearing_pbr,
            hex_color: "#5C616B".to_string(),
            printable_for_stl: false,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::Fasteners,
            name: PartRole::Fasteners.display_name().to_string(),
            mesh: carrier_fasteners_mesh,
            pbr: fastener_pbr,
            hex_color: fastener_hex.clone(),
            printable_for_stl: false,
            submeshes: vec![SubMesh {
                label: "Mounting Fasteners".to_string(),
                mesh: endbell_fasteners_mesh,
                pbr: fastener_pbr,
                hex_color: fastener_hex,
            }],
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
            submeshes: Vec::new(),
        },
    ];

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
pub(super) fn material_pbr_and_hex(preset: MaterialPreset, role: PartRole) -> (PbrSurface, String) {
    let pbr = match (preset, role) {
        (MaterialPreset::Aluminum7075, PartRole::SunGear) => ([0.82, 0.80, 0.75, 1.0], 0.88, 0.26),
        (MaterialPreset::Aluminum7075, PartRole::PlanetGear) => {
            ([0.74, 0.77, 0.81, 1.0], 0.86, 0.28)
        }
        (MaterialPreset::Aluminum7075, PartRole::PlanetCarrier) => {
            ([0.67, 0.71, 0.77, 1.0], 0.84, 0.34)
        }
        (MaterialPreset::Aluminum7075, _) => ([0.78, 0.80, 0.84, 1.0], 0.86, 0.30),

        (MaterialPreset::Steel4140, PartRole::SunGear) => ([0.54, 0.50, 0.45, 1.0], 0.90, 0.26),
        (MaterialPreset::Steel4140, PartRole::PlanetGear) => ([0.43, 0.46, 0.51, 1.0], 0.92, 0.28),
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
        assert_eq!(asm.parts.len(), 12);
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
            let floor_z = asm.z_motor_bot + 2.4;
            let top_z = asm.z_motor_top;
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
                        p[2] > floor_z + 0.05 && p[2] < top_z - 0.05,
                        "Stator {:?} winding z={:.2} breached rotor cavity ({:.2}..{:.2})",
                        sk,
                        p[2],
                        floor_z,
                        top_z
                    );
                }
            }
            let (single_pole, _) = crate::geometry::build_single_magnet_pole(&d);
            single_pole
                .verify_watertight()
                .expect("single breadloaf magnet pole watertight");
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
            let driver_bay = (d.motor.stator_od_mm * 0.10).clamp(6.5, 11.0);
            let z_pcb_top = asm.z_motor_bot - d.housing.axial_clearance_mm;
            let z_endbell_top = z_pcb_top - 1.6 - driver_bay;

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
                    assert!(r < housing_ir, "PCB radius {r} exceeded housing inner {housing_ir}");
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
}
