use glam::Vec2;

use crate::design::{
    ActuatorDesign, ActuatorEnvelope, CycloidalGearboxParams, DerivedDimensions, GearboxSpec,
    PlanetaryGearboxParams, ResolvedCotsBom, effective_thread_prep, screw_hole_spec,
};

use super::brep::{
    AxialHoleSpec, CadBody, CadContour2D, DxfDrawingSpec, ExtrudedCadPart, HoleFeature2D,
    PartCadSpec, RevolvedCadPart, StackedExtrusionsSolid, UnifiedRevolvedPart,
};
use super::extrude::{
    circle_contour, extrude_annular_cutaway_twisted, revolve_profile_rz, solid_cylinder,
};
use super::involute::{
    InvoluteGearSpec, external_gear_profile, internal_ring_profile, sun_initial_phase_rad,
};
use super::motor::rotor_coupler_layout;
use super::parts::{GeneratedPart, PartRole, SubMesh, material_pbr_and_hex, steel_surface};
use super::tri_mesh::TriMesh;

pub struct GearboxBuildOutput {
    pub input_part: GeneratedPart,
    pub reduction_part: GeneratedPart,
    pub housing_part: GeneratedPart,
    pub insert_part: Option<GeneratedPart>,
    pub output_part: GeneratedPart,
    pub cots_pins_mesh: TriMesh,
    pub output_bolt_positions: Vec<(f32, f32)>,
    pub ring_pocket_r: f32,
    pub carrier_od_r: f32,
    pub carrier_id_r: f32,
    pub carrier_bolt_z_top: f32,
    pub z_gear_bot: f32,
    pub z_gear_top: f32,
    pub z_carrier_bot: f32,
    pub z_carrier_top: f32,
    pub z_out_brg_top: f32,
}

/// Shared front DIN 472 circlip groove outer radius used identically by `MotorHousingBarrel`
/// and the front circlip mesh in `parts.rs`.
pub fn front_circlip_groove_r(cots: &ResolvedCotsBom, housing_outer_r: f32) -> f32 {
    let out_brg_or = 0.5 * cots.main_output_bearing.od_mm + 0.08;
    let barrel_front_or = housing_outer_r.max(out_brg_or + 3.4);
    (0.5 * cots.housing_bore_circlip.groove_dia_mm)
        .max(out_brg_or + 0.7)
        .min(barrel_front_or - 1.1)
}

/// Generate the modular gearbox subassembly (split HousingBarrel + RingGearInsert, input drive +
/// torque coupler, reduction elements, perforated output flange, and separate COTS steel pins).
#[allow(clippy::too_many_arguments)]
pub fn build_gearbox_subassembly(
    design: &ActuatorDesign,
    dims: &DerivedDimensions,
    env: &ActuatorEnvelope,
    cots: &ResolvedCotsBom,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    housing_inner_r: f32,
    housing_outer_r: f32,
    mnt_bolt_pcd_r: f32,
    flange_outer_r: f32,
    include_cad_specs: bool,
    helical_slices: usize,
) -> GearboxBuildOutput {
    match &design.gearbox {
        GearboxSpec::Planetary(g) => build_planetary_gearbox(
            design,
            g,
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
            include_cad_specs,
            helical_slices,
        ),
        GearboxSpec::Cycloidal(c) => build_cycloidal_gearbox(
            design,
            c,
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
            include_cad_specs,
        ),
    }
}

/// Compute axial start bound for the input shaft/hub abutting the `+Z` front drive plate of `RotorBell`.
pub fn gear_input_drive_z0(design: &ActuatorDesign) -> f32 {
    -design.housing.axial_clearance_mm.max(0.2)
}

/// Shared monolithic CNC/Print builder for the extended motor + gearbox + output-bearing barrel
/// enclosing the rotor bay, split ring insert pocket, `main_output_bearing` H7 seat, and DIN 472 circlip groove.
#[allow(clippy::too_many_arguments)]
fn build_motor_housing_barrel(
    design: &ActuatorDesign,
    cots: &ResolvedCotsBom,
    z_endbell_top: f32,
    z_gear_bot: f32,
    z_gear_top: f32,
    z_out_brg_top: f32,
    ring_pocket_r: f32,
    housing_outer_r: f32,
    mnt_bolt_pcd_r: f32,
    flange_outer_r: f32,
    arc_deg: f32,
    cutaway: bool,
) -> (TriMesh, PartCadSpec) {
    let prep = effective_thread_prep(design);
    let (mnt_drill_d, _) = screw_hole_spec(cots.housing_bolt, prep);

    let mnt_bolts = design.housing.mounting_bolt_count.clamp(3, 12);
    let dowel_r = 0.5 * cots.dowel_pin.diameter_mm;
    let dowel_off = std::f32::consts::PI / (mnt_bolts as f32);

    let rear_flange_z0 = z_endbell_top;
    let rear_flange_z1 =
        (z_endbell_top + design.housing.flange_thickness_mm.max(4.2) + 0.8).min(z_gear_bot - 1.5);
    let front_col_z0 = z_gear_top;
    let clip_w = cots.housing_bore_circlip.groove_width_mm.clamp(1.2, 4.5);
    let seal_w = (cots.output_lip_seal.width_mm * 0.45).clamp(2.0, 3.6);
    let z_clip_0 = z_out_brg_top + 0.15;
    let z_clip_1 = z_clip_0 + clip_w;
    let z_barrel_front = z_clip_1 + seal_w;

    // 0.08 mm radial seat clearance stops cutaway/X-ray Z-fighting with MainOutputBearing OD;
    // never clamp below the actual bearing OD.
    let out_brg_or = 0.5 * cots.main_output_bearing.od_mm + 0.08;
    let barrel_front_or = housing_outer_r
        .max(out_brg_or + 3.4)
        .max(ring_pocket_r + 3.2);
    let clip_gr_r = front_circlip_groove_r(cots, housing_outer_r);
    let seal_or = (0.5 * cots.output_lip_seal.od_mm + 0.06)
        .max(out_brg_or + 0.35)
        .min(clip_gr_r - 0.15)
        .max(out_brg_or + 0.20);

    let mut rear_holes = Vec::with_capacity(mnt_bolts as usize + 2);
    let r_tap = 0.5 * mnt_drill_d;
    for k in 0..mnt_bolts {
        let a = (std::f32::consts::TAU * (k as f32) / (mnt_bolts as f32)) as f64;
        rear_holes.push(HoleFeature2D::plain(
            (mnt_bolt_pcd_r as f64) * a.cos(),
            (mnt_bolt_pcd_r as f64) * a.sin(),
            r_tap as f64,
            14,
            format!("RearEndbell_Tap #{}", k + 1),
            "Tap/Insert",
        ));
    }
    for d in 0..2 {
        let a = (dowel_off + (d as f32) * std::f32::consts::PI) as f64;
        rear_holes.push(HoleFeature2D::plain(
            (mnt_bolt_pcd_r as f64) * a.cos(),
            (mnt_bolt_pcd_r as f64) * a.sin(),
            dowel_r as f64,
            12,
            format!("RearEndbell Dowel #{}", d + 1),
            "m6",
        ));
    }

    // Full CCW RZ profile spanning z_endbell_top -> z_barrel_front (ZERO undercuts: open from rear & front)
    let mut full_rz = vec![
        (ring_pocket_r, rear_flange_z0),
        (flange_outer_r, rear_flange_z0),
        (flange_outer_r, rear_flange_z1),
        (housing_outer_r, rear_flange_z1),
    ];
    let body_len = z_gear_bot - rear_flange_z1;
    if body_len > 9.0 && design.housing.wall_thickness_mm >= 3.0 {
        let g_mid = 0.5 * (rear_flange_z1 + z_gear_bot);
        let g_depth = (design.housing.wall_thickness_mm * 0.14).clamp(0.35, 0.65);
        for gz in [g_mid - 2.2, g_mid + 2.2] {
            if gz - 1.0 > rear_flange_z1 + 0.5 && gz + 1.0 < z_gear_bot - 0.5 {
                full_rz.push((housing_outer_r, gz - 0.9));
                full_rz.push((housing_outer_r - g_depth, gz - 0.55));
                full_rz.push((housing_outer_r - g_depth, gz + 0.55));
                full_rz.push((housing_outer_r, gz + 0.9));
            }
        }
    }
    if (barrel_front_or - housing_outer_r).abs() > 0.05 {
        full_rz.extend_from_slice(&[
            (housing_outer_r, front_col_z0),
            (barrel_front_or, front_col_z0),
        ]);
    }
    full_rz.extend_from_slice(&[
        (barrel_front_or, z_barrel_front - 0.5),
        (barrel_front_or - 0.5, z_barrel_front),
        (seal_or, z_barrel_front),
        (seal_or, z_clip_1),
        (clip_gr_r, z_clip_1),
        (clip_gr_r, z_clip_0),
        (out_brg_or, z_clip_0),
        (out_brg_or, z_gear_top),
        (ring_pocket_r, z_gear_top),
    ]);

    let outer_flg_c = CadContour2D::circle(0.0, 0.0, flange_outer_r as f64, 72, "CUT_OUTER");
    let bore_c = CadContour2D::circle(0.0, 0.0, ring_pocket_r as f64, 72, "BORE_H7_FINISH");
    let rear_ext = ExtrudedCadPart {
        name: "HousingBarrel_RearFlange".to_string(),
        z0_mm: rear_flange_z0 as f64,
        z1_mm: rear_flange_z1 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: outer_flg_c,
        inner_loops: vec![bore_c],
        circular_holes: rear_holes.clone(),
    };

    // Split forward barrel mesh strictly from rear_flange_z1 -> z_barrel_front for clean TriMesh assembly
    let mut forward_rz = vec![
        (ring_pocket_r, rear_flange_z1),
        (housing_outer_r, rear_flange_z1),
    ];
    for &(r, z) in full_rz.iter().skip(4) {
        forward_rz.push((r, z));
    }
    let forward_rev = RevolvedCadPart {
        name: "HousingBarrel_ForwardBody".to_string(),
        axis_xy_mm: [0.0, 0.0],
        rz_profile_mm: forward_rz
            .iter()
            .map(|&(r, z)| [r as f64, z as f64])
            .collect(),
        segments: 72,
    };

    let unified = UnifiedRevolvedPart {
        name: "MotorHousingBarrel".to_string(),
        rz_profile_mm: full_rz.iter().map(|&(r, z)| [r as f64, z as f64]).collect(),
        flange_segments_for_mesh: vec![rear_ext],
        mesh_only_revolutions: vec![forward_rev],
        extra_extrusions: Vec::new(),
        holes: rear_holes
            .iter()
            .map(|h_f| AxialHoleSpec {
                cx_mm: h_f.cx_mm,
                cy_mm: h_f.cy_mm,
                through_r_mm: h_f.radius_mm,
                z_bot_mm: rear_flange_z0 as f64,
                z_top_mm: rear_flange_z1 as f64,
                cb_r_mm: None,
                cb_depth_mm: None,
                cb_from_top: true,
                segments: h_f.segments,
                label: h_f.label.clone(),
                fit_class: h_f.fit_class,
            })
            .collect(),
        bosses: Vec::new(),
        segments: 72,
    };

    let mesh = if cutaway {
        // Peel outermost MotorHousingBarrel slightly wider (+5 deg .. arc_deg - 5 deg) than RingGearInsert so cut planes never Z-fight
        let barrel_arc = (arc_deg - 10.0).max(60.0);
        let mut cut = revolve_profile_rz(&full_rz, 72, barrel_arc);
        super::parts::rotate_mesh_z(&mut cut, 5.0_f32.to_radians());
        cut
    } else {
        unified.to_tri_mesh(0.0, 0.0)
    };

    let cad = PartCadSpec::unified(unified, Vec::new());
    (mesh, cad)
}

/// Shared builder for the perforated output flange + pilot spigot + separate COTS steel pins.
#[allow(clippy::too_many_arguments)]
fn build_perforated_output_stage(
    design: &ActuatorDesign,
    cots: &ResolvedCotsBom,
    carrier_id_r: f32,
    carrier_od_r: f32,
    pin_circle_r: f32,
    pin_count: u32,
    pin_dia_override_mm: Option<f32>,
    pin_z0: f32,
    pin_z1: f32,
    z_carrier_bot: f32,
    z_carrier_top: f32,
    phase_offset_pin_rad: f32,
) -> (TriMesh, TriMesh, Vec<(f32, f32)>, PartCadSpec) {
    let h = &design.housing;
    let out_bolts = h.output_bolt_count.clamp(3, 12);
    let out_bcd_r = (0.5 * h.output_bolt_circle_mm)
        .min(carrier_od_r - 2.2)
        .max(carrier_id_r + 2.0);
    let prep = effective_thread_prep(design);
    let (out_drill_d, _) = screw_hole_spec(cots.output_bolt, prep);
    let out_drill_r = 0.5 * out_drill_d;
    // Clamp pin bore cleanly inside flange annular bounds so pins never break through flange walls
    let raw_pin_r =
        (0.5 * pin_dia_override_mm.unwrap_or(cots.planet_or_output_pin.diameter_mm)).max(0.8);
    let max_pin_fit =
        ((carrier_od_r - pin_circle_r - 0.5).min(pin_circle_r - carrier_id_r - 0.5)).max(0.0);
    let pin_r = raw_pin_r.min(max_pin_fit).max(0.5);
    let pins_fit_inside = (pin_circle_r + pin_r) <= carrier_od_r - 0.35
        && (pin_circle_r - pin_r) >= carrier_id_r + 0.35;

    let mut flange_holes = Vec::with_capacity(out_bolts as usize + pin_count as usize);
    let mut cots_pins_mesh = TriMesh::empty();
    let mut pin_centers = Vec::with_capacity(pin_count as usize);
    for k in 0..pin_count {
        let a =
            phase_offset_pin_rad + std::f32::consts::TAU * (k as f32) / (pin_count.max(1) as f32);
        let px = pin_circle_r * a.cos();
        let py = pin_circle_r * a.sin();
        pin_centers.push((px, py));
        if pins_fit_inside {
            flange_holes.push(HoleFeature2D::plain(
                px as f64,
                py as f64,
                pin_r as f64,
                16,
                format!("DIN 6325 Pin Ø{:.1} #{}", pin_r * 2.0, k + 1),
                "M7",
            ));
        }
        let pin = solid_cylinder(px, py, pin_r, pin_z0, pin_z1, 18);
        cots_pins_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    // Stagger output mounting bolts by half-pitch away from planet/output pins & skip any colliding candidate
    let bolt_phase = std::f32::consts::PI / (out_bolts as f32);
    let mut placed_bolt_positions = Vec::with_capacity(out_bolts as usize);
    for k in 0..out_bolts {
        let a = bolt_phase + std::f32::consts::TAU * (k as f32) / (out_bolts as f32);
        let bx = out_bcd_r * a.cos();
        let by = out_bcd_r * a.sin();
        let fits_ring = (out_bcd_r - out_drill_r) >= carrier_id_r + 0.4
            && (out_bcd_r + out_drill_r) <= carrier_od_r - 0.4;
        let clears_pins = pin_centers
            .iter()
            .all(|&(px, py)| (bx - px).hypot(by - py) >= pin_r + out_drill_r + 0.5);
        if fits_ring && clears_pins {
            placed_bolt_positions.push((bx, by));
            flange_holes.push(HoleFeature2D::plain(
                bx as f64,
                by as f64,
                out_drill_r as f64,
                14,
                format!("Output Mount {} #{}", cots.output_bolt.label, k + 1),
                "Tap/Insert",
            ));
        }
    }

    let outer_c = CadContour2D::circle(0.0, 0.0, carrier_od_r as f64, 64, "CUT_OUTER");
    let inner_c = CadContour2D::circle(0.0, 0.0, carrier_id_r as f64, 40, "BORE_H7_FINISH");
    let flange_ext = ExtrudedCadPart {
        name: "OutputFlange_Plate".to_string(),
        z0_mm: z_carrier_bot as f64,
        z1_mm: z_carrier_top as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: outer_c,
        inner_loops: vec![inner_c],
        circular_holes: flange_holes.clone(),
    };

    // Concentric h7 pilot spigot boss positioned strictly clear of both output bolts & planet/output pins
    let spigot_or = (out_bcd_r - out_drill_r - 1.2)
        .min(pin_circle_r - pin_r - 0.85)
        .min(carrier_od_r - 1.5);
    let has_spigot = spigot_or > carrier_id_r + 1.8;
    let z_spigot_top = z_carrier_top + 2.4;

    let mut carrier_rz = vec![
        (carrier_id_r, z_carrier_bot),
        (carrier_od_r, z_carrier_bot),
        (carrier_od_r, z_carrier_top - 0.35),
        (carrier_od_r - 0.35, z_carrier_top),
    ];
    let mut rev_mesh_pieces = Vec::new();
    if has_spigot {
        carrier_rz.extend_from_slice(&[
            (spigot_or, z_carrier_top),
            (spigot_or, z_spigot_top - 0.3),
            (spigot_or - 0.3, z_spigot_top),
            (carrier_id_r, z_spigot_top),
        ]);
        rev_mesh_pieces.push(RevolvedCadPart {
            name: "OutputFlange_PilotSpigot_h7".to_string(),
            axis_xy_mm: [0.0, 0.0],
            rz_profile_mm: vec![
                [carrier_id_r as f64, z_carrier_top as f64],
                [spigot_or as f64, z_carrier_top as f64],
                [spigot_or as f64, (z_spigot_top - 0.3) as f64],
                [(spigot_or - 0.3) as f64, z_spigot_top as f64],
                [carrier_id_r as f64, z_spigot_top as f64],
            ],
            segments: 48,
        });
    } else {
        carrier_rz.push((carrier_id_r, z_carrier_top));
    }

    let unified = UnifiedRevolvedPart {
        name: "PlanetCarrier".to_string(),
        rz_profile_mm: carrier_rz
            .iter()
            .map(|&(r, z)| [r as f64, z as f64])
            .collect(),
        flange_segments_for_mesh: vec![flange_ext],
        mesh_only_revolutions: rev_mesh_pieces,
        extra_extrusions: Vec::new(),
        holes: flange_holes
            .iter()
            .map(|h_f| AxialHoleSpec {
                cx_mm: h_f.cx_mm,
                cy_mm: h_f.cy_mm,
                through_r_mm: h_f.radius_mm,
                z_bot_mm: z_carrier_bot as f64,
                z_top_mm: z_carrier_top as f64,
                cb_r_mm: None,
                cb_depth_mm: None,
                cb_from_top: true,
                segments: h_f.segments,
                label: h_f.label.clone(),
                fit_class: h_f.fit_class,
            })
            .collect(),
        bosses: Vec::new(),
        segments: 64,
    };

    let mesh = unified.to_tri_mesh(0.0, 0.0);
    let cad = PartCadSpec::unified(unified, Vec::new());

    (mesh, cots_pins_mesh, placed_bolt_positions, cad)
}

/// Helper building plain Wire-EDM / Stamping axial dowel holes inside the split `RingGearInsert` rim,
/// driven directly from `ActuatorEnvelope::ring_insert_dowels` so holes and pins share exact geometry.
fn ring_insert_pin_holes(dowels: Option<(f32, f32, u32)>) -> Vec<HoleFeature2D> {
    let Some((pin_pcd_r, hole_r, pin_count)) = dowels else {
        return Vec::new();
    };
    let mut cad_holes = Vec::with_capacity(pin_count as usize);
    for k in 0..pin_count {
        let a = std::f32::consts::TAU * (k as f32) / (pin_count as f32);
        let cx = pin_pcd_r * a.cos();
        let cy = pin_pcd_r * a.sin();
        cad_holes.push(HoleFeature2D::plain(
            cx as f64,
            cy as f64,
            hole_r as f64,
            14,
            format!(
                "RingInsert Anti-Rotation Pin Ø{:.1} #{}",
                hole_r * 2.0,
                k + 1
            ),
            "h6",
        ));
    }
    cad_holes
}

#[allow(clippy::too_many_arguments)]
fn build_planetary_gearbox(
    design: &ActuatorDesign,
    g: &PlanetaryGearboxParams,
    dims: &DerivedDimensions,
    env: &ActuatorEnvelope,
    cots: &ResolvedCotsBom,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    _housing_inner_r: f32,
    housing_outer_r: f32,
    mnt_bolt_pcd_r: f32,
    flange_outer_r: f32,
    include_cad_specs: bool,
    helical_slices: usize,
) -> GearboxBuildOutput {
    let h = &design.housing;
    let z_gear_bot = 0.0_f32;
    let z_gear_top = g.face_width_mm.max(2.0);
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let out_brg_w = cots.main_output_bearing.width_mm.max(4.0);
    let z_out_brg_top = z_carrier_bot + out_brg_w;
    let z_carrier_top = z_out_brg_top.max(z_carrier_bot + h.flange_thickness_mm);

    let helix_tan = g.helix_angle_deg.clamp(0.0, 30.0).to_radians().tan();
    let axial_slices = if g.helix_angle_deg.abs() > 0.1 {
        helical_slices.max(2)
    } else {
        1
    };
    let z_drive_bot = gear_input_drive_z0(design);
    let fab_gear_note = match design
        .manufacturing
        .effective_part_processes()
        .planet_or_disc
    {
        crate::design::PartFabMethod::Print3D => "3D Print + Bore Ream",
        crate::design::PartFabMethod::StampedOrLaserSheet => "Laser/Stamped Steel Sheet",
        crate::design::PartFabMethod::CncMillTurn => "CNC Hob/Mill 4140",
        crate::design::PartFabMethod::WireEdm => "Wire-EDM 4140 + Finish Grind",
    };

    // 1. Sun Gear (+ integral coaxial rotor-mating shoulder hub fused into ONE solid)
    let tip_short = g.tip_shortening_coeff();
    let sun_phase = sun_initial_phase_rad(g.sun_teeth, g.planet_teeth);
    let sun_outer = external_gear_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.sun_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.profile_shift_sun,
        tip_shortening: tip_short,
        backlash_mm: g.backlash_mm,
        phase_offset_rad: sun_phase,
        flank_samples: 5,
    });
    let sun_bore_r = 0.5 * g.sun_bore_mm.max(2.0);
    let sun_twist = if dims.sun_pitch_dia_mm > 0.1 {
        (g.face_width_mm * helix_tan) / (0.5 * dims.sun_pitch_dia_mm)
    } else {
        0.0
    };
    let mut coupler_holes = Vec::new();
    let prep = effective_thread_prep(design);
    let (coupler_tap_d, _) = screw_hole_spec(cots.coupler_screw, prep);
    let sun_hub_r = if let Some((cr, _, pr)) = rotor_coupler_layout(design, cots) {
        let tap_r = 0.5 * coupler_tap_d;
        for k in 0..4 {
            let a = (k as f32) * std::f32::consts::FRAC_PI_2;
            coupler_holes.push(HoleFeature2D::plain(
                (cr * a.cos()) as f64,
                (cr * a.sin()) as f64,
                tap_r as f64,
                14,
                format!("Coupler Tap {} #{}", cots.coupler_screw.label, k + 1),
                "Tap",
            ));
        }
        for k in 0..2 {
            let a = std::f32::consts::FRAC_PI_4 + (k as f32) * std::f32::consts::PI;
            coupler_holes.push(HoleFeature2D::plain(
                (cr * a.cos()) as f64,
                (cr * a.sin()) as f64,
                pr as f64,
                12,
                format!("Coupler Shear Pin #{}", k + 1),
                "H7",
            ));
        }
        (cr + tap_r.max(pr) + 1.3).min(0.5 * design.motor.stator_od_mm + 1.2)
    } else {
        (0.5 * dims.sun_root_dia_mm - 0.12)
            .min(sun_bore_r + 3.0)
            .max(sun_bore_r + 1.1)
    };
    let sun_hub_cad = ExtrudedCadPart {
        name: "SunGear_DriveHub".to_string(),
        z0_mm: z_drive_bot as f64,
        z1_mm: z_gear_bot as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, sun_hub_r as f64, 40, "OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            sun_bore_r as f64,
            36,
            "BORE_H7_FINISH",
        )],
        circular_holes: coupler_holes,
    };
    let sun_teeth_cad = ExtrudedCadPart {
        name: "SunGear_Teeth".to_string(),
        z0_mm: z_gear_bot as f64,
        z1_mm: z_gear_top as f64,
        twist_rad: sun_twist as f64,
        axial_slices,
        outer: CadContour2D::from_vec2(&sun_outer, "CUT_OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            sun_bore_r as f64,
            36,
            "BORE_H7_FINISH",
        )],
        circular_holes: Vec::new(),
    };
    let mut sun_mesh = sun_hub_cad.to_tri_mesh(0.0, 0.0);
    sun_mesh.append_translated(&sun_teeth_cad.to_tri_mesh(0.0, 0.0), [0.0, 0.0, 0.0]);
    let sun_cad = if include_cad_specs {
        Some(PartCadSpec::stacked(
            StackedExtrusionsSolid {
                name: "SunGear".to_string(),
                layers: vec![sun_hub_cad, sun_teeth_cad],
            },
            vec![DxfDrawingSpec {
                file_stem: "sun_gear_wire_edm".to_string(),
                title: format!(
                    "{} Sun Gear ({}T m{:.2})",
                    design.name, g.sun_teeth, g.module_mm
                ),
                outer_contours: vec![CadContour2D::from_vec2(&sun_outer, "CUT_OUTER")],
                inner_contours: vec![CadContour2D::circle(
                    0.0,
                    0.0,
                    sun_bore_r as f64,
                    36,
                    "BORE_H7_FINISH",
                )],
                hole_circles: Vec::new(),
                notes: vec![format!(
                    "Teeth: {}, Module: {:.2} mm",
                    g.sun_teeth, g.module_mm
                )],
            }],
        ))
    } else {
        None
    };

    // 2. Planet Gear (COTS bearing OD seat + Wire-EDM DXF)
    let planet_outer = external_gear_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.planet_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.profile_shift_planet,
        tip_shortening: tip_short,
        backlash_mm: g.backlash_mm,
        phase_offset_rad: 0.0,
        flank_samples: 4,
    });
    let planet_bore_r = 0.5 * g.planet_bore_mm.max(3.0);
    let planet_twist = if dims.planet_pitch_dia_mm > 0.1 {
        -(g.face_width_mm * helix_tan) / (0.5 * dims.planet_pitch_dia_mm)
    } else {
        0.0
    };
    let planet_cad_part = ExtrudedCadPart {
        name: "PlanetGear_Teeth".to_string(),
        z0_mm: z_gear_bot as f64,
        z1_mm: z_gear_top as f64,
        twist_rad: planet_twist as f64,
        axial_slices,
        outer: CadContour2D::from_vec2(&planet_outer, "CUT_OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            planet_bore_r as f64,
            40,
            "BORE_H7_FINISH",
        )],
        circular_holes: Vec::new(),
    };
    let planet_mesh = planet_cad_part.to_tri_mesh(0.0, 0.0);
    let planet_cad = if include_cad_specs {
        Some(PartCadSpec::extrusions(
            vec![planet_cad_part],
            vec![DxfDrawingSpec {
                file_stem: "planet_gear_wire_edm".to_string(),
                title: format!(
                    "{} Planet Gear ({}T, Bore {:.2} mm for {})",
                    design.name, g.planet_teeth, g.planet_bore_mm, cots.planet_or_cam_bearing.sku
                ),
                outer_contours: vec![CadContour2D::from_vec2(&planet_outer, "CUT_OUTER")],
                inner_contours: vec![CadContour2D::circle(
                    0.0,
                    0.0,
                    planet_bore_r as f64,
                    40,
                    "BORE_H7_FINISH",
                )],
                hole_circles: Vec::new(),
                notes: vec![format!(
                    "Qty: {}, Bearing: {}",
                    g.num_planets, cots.planet_or_cam_bearing.sku
                )],
            }],
        ))
    } else {
        None
    };

    // 3. Monolithic Stepped Motor+Bearing Housing Barrel & Nested Wire-EDM/Stamped Ring Gear Insert
    let ring_inner = internal_ring_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.ring_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.ring_profile_shift(),
        tip_shortening: 0.0,
        backlash_mm: g.backlash_mm,
        phase_offset_rad: 0.0,
        flank_samples: 3,
    });
    let ring_twist = if dims.ring_pitch_dia_mm > 0.1 {
        -(g.face_width_mm * helix_tan) / (0.5 * dims.ring_pitch_dia_mm)
    } else {
        0.0
    };

    let ring_pocket_r = env.ring_pocket_r;
    let insert_or = env.insert_or;

    let (mut barrel_mesh, mut barrel_cad) = build_motor_housing_barrel(
        design,
        cots,
        z_endbell_top,
        z_gear_bot,
        z_gear_top,
        z_out_brg_top,
        ring_pocket_r,
        housing_outer_r,
        mnt_bolt_pcd_r,
        flange_outer_r,
        arc_deg,
        cutaway,
    );

    let ring_cad_holes = ring_insert_pin_holes(env.ring_insert_dowels);
    let ring_outer_c = circle_contour(insert_or, 96);
    // In monolithic (!split_ring_housing) mode, tag the outer weld seam with "SEAM_JOIN" so
    // print compensation keeps the ring gear embedded cleanly inside the barrel wall with zero air gap.
    let ring_outer_layer = if design.manufacturing.split_ring_housing {
        "CUT_OUTER"
    } else {
        "SEAM_JOIN"
    };

    let ring_insert_cad_part = ExtrudedCadPart {
        name: "RingGearInsert".to_string(),
        z0_mm: z_gear_bot as f64,
        z1_mm: z_gear_top as f64,
        twist_rad: ring_twist as f64,
        axial_slices,
        outer: CadContour2D::circle(0.0, 0.0, insert_or as f64, 96, ring_outer_layer),
        inner_loops: vec![CadContour2D::from_vec2(&ring_inner, "CUT_OUTER")],
        circular_holes: ring_cad_holes.clone(),
    };
    let ring_insert_mesh = if cutaway {
        // Stagger RingGearInsert cut planes (+2 deg .. arc_deg - 2 deg) between Barrel and Bearings
        let ins_arc = (arc_deg - 4.0).max(60.0);
        let mut rm = extrude_annular_cutaway_twisted(
            &ring_outer_c,
            &ring_inner,
            z_gear_bot,
            z_gear_top,
            ins_arc,
            ring_twist,
            axial_slices,
        );
        super::parts::rotate_mesh_z(&mut rm, 2.0_f32.to_radians());
        rm
    } else {
        ring_insert_cad_part.to_tri_mesh(0.0, 0.0)
    };

    let (sun_pbr, sun_hex) = material_pbr_and_hex(design.gear_material, PartRole::SunGear);
    let (planet_pbr, planet_hex) = material_pbr_and_hex(design.gear_material, PartRole::PlanetGear);
    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let (insert_pbr, insert_hex) =
        material_pbr_and_hex(design.gear_material, PartRole::RingGearInsert);
    let (carrier_pbr, carrier_hex) =
        material_pbr_and_hex(design.carrier_material, PartRole::PlanetCarrier);

    let insert_part = if design.manufacturing.split_ring_housing {
        let cad_ring = if include_cad_specs {
            Some(PartCadSpec::extrusions(
                vec![ring_insert_cad_part],
                vec![DxfDrawingSpec {
                    file_stem: "ring_gear_wire_edm".to_string(),
                    title: format!(
                        "{} Internal Ring Gear ({}T m{:.2})",
                        design.name, g.ring_teeth, g.module_mm
                    ),
                    outer_contours: vec![CadContour2D::circle(
                        0.0,
                        0.0,
                        insert_or as f64,
                        96,
                        "CUT_OUTER",
                    )],
                    inner_contours: vec![CadContour2D::from_vec2(&ring_inner, "CUT_OUTER")],
                    hole_circles: ring_cad_holes
                        .iter()
                        .map(|ch| (ch.cx_mm, ch.cy_mm, ch.radius_mm, "CUT_HOLES"))
                        .collect(),
                    notes: vec![format!(
                        "Teeth: {}, Split Nested Wire-EDM/Stamped Insert",
                        g.ring_teeth
                    )],
                }],
            ))
        } else {
            None
        };
        Some(GeneratedPart {
            role: PartRole::RingGearInsert,
            name: PartRole::RingGearInsert
                .display_name_for(design)
                .to_string(),
            mesh: ring_insert_mesh,
            pbr: insert_pbr,
            hex_color: insert_hex,
            printable_for_stl: true,
            fab_note: fab_gear_note,
            cad_spec: cad_ring,
            submeshes: Vec::new(),
        })
    } else {
        barrel_mesh.append_translated(&ring_insert_mesh, [0.0, 0.0, 0.0]);
        if let CadBody::UnifiedRevolved(ref mut uni) = barrel_cad.body {
            uni.extra_extrusions.push(ring_insert_cad_part);
        }
        None
    };

    // 4. Perforated Planet Carrier Flange matched to COTS main_output_bearing.bore_mm (h6, 0.12 mm render clearance)
    let carrier_od_r = (0.5 * cots.main_output_bearing.bore_mm - 0.12)
        .min(ring_pocket_r - 2.0)
        .max(8.0);
    let carrier_id_r = (0.5 * g.sun_bore_mm + 4.0).min(carrier_od_r - 4.0).max(4.0);
    let e_clip_t = cots.planet_pin_eclip.thickness_mm.clamp(0.4, 1.3);
    let pin_z1_exposed = z_carrier_top + e_clip_t + 0.30;
    let (carrier_mesh, cots_pins_mesh, output_bolt_positions, carrier_cad) =
        build_perforated_output_stage(
            design,
            cots,
            carrier_id_r,
            carrier_od_r,
            dims.carrier_orbit_radius_mm,
            g.num_planets.max(1),
            None,
            z_gear_bot - 0.45,
            pin_z1_exposed,
            z_carrier_bot,
            z_carrier_top,
            0.0,
        );

    GearboxBuildOutput {
        input_part: GeneratedPart {
            role: PartRole::SunGear,
            name: PartRole::SunGear.display_name_for(design).to_string(),
            mesh: sun_mesh,
            pbr: sun_pbr,
            hex_color: sun_hex,
            printable_for_stl: true,
            fab_note: fab_gear_note,
            cad_spec: sun_cad,
            submeshes: Vec::new(),
        },
        reduction_part: GeneratedPart {
            role: PartRole::PlanetGear,
            name: PartRole::PlanetGear.display_name_for(design).to_string(),
            mesh: planet_mesh,
            pbr: planet_pbr,
            hex_color: planet_hex,
            printable_for_stl: true,
            fab_note: fab_gear_note,
            cad_spec: planet_cad,
            submeshes: Vec::new(),
        },
        housing_part: GeneratedPart {
            role: PartRole::RingHousing,
            name: PartRole::RingHousing.display_name_for(design).to_string(),
            mesh: barrel_mesh,
            pbr: housing_pbr,
            hex_color: housing_hex,
            printable_for_stl: true,
            fab_note: if design.manufacturing.fabrication_process.is_printed() {
                "3D Print + Heat-Set / Ream"
            } else {
                "CNC Lathe + 3-Axis Mill"
            },
            cad_spec: if include_cad_specs {
                Some(barrel_cad)
            } else {
                None
            },
            submeshes: Vec::new(),
        },
        insert_part,
        output_part: GeneratedPart {
            role: PartRole::PlanetCarrier,
            name: PartRole::PlanetCarrier.display_name_for(design).to_string(),
            mesh: carrier_mesh,
            pbr: carrier_pbr,
            hex_color: carrier_hex,
            printable_for_stl: true,
            fab_note: if design.manufacturing.fabrication_process.is_printed() {
                "3D Print + Ream M7 Pin Bores"
            } else {
                "CNC Mill + H7/M7 Pin Ream"
            },
            cad_spec: if include_cad_specs {
                Some(carrier_cad)
            } else {
                None
            },
            submeshes: Vec::new(),
        },
        cots_pins_mesh,
        output_bolt_positions,
        ring_pocket_r,
        carrier_od_r,
        carrier_id_r,
        carrier_bolt_z_top: z_carrier_top,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_carrier_top,
        z_out_brg_top,
    }
}

/// Generate a closed CCW shortened epitrochoid contour (offset inward by roller radius `r_r`)
/// centered at the disc center `(0, 0)` for `phase_sign = -1.0` (disc 0 at +e) or `+1.0` (disc 1 at -e).
fn cycloidal_disc_outer_profile(
    c: &CycloidalGearboxParams,
    phase_sign: f32,
    samples_per_lobe: usize,
) -> Vec<Vec2> {
    let n = c.num_lobes.max(5) as usize;
    let np1 = (n + 1) as f32;
    let rp = c.pin_circle_radius_mm.max(10.0);
    let e = c.eccentricity_mm.max(0.2);
    let rho_cap = (c.min_profile_curvature_radius_mm() * 0.86).max(0.35);
    let rr = (c.roller_radius_mm + c.backlash_mm * 0.5).clamp(0.4, rho_cap);
    let total = n * samples_per_lobe.max(12);

    let mut pts = Vec::with_capacity(total);
    for i in 0..total {
        let u = std::f32::consts::TAU * (i as f32) / (total as f32);
        let (su, cu) = u.sin_cos();
        let (snu, cnu) = (np1 * u).sin_cos();

        let cx = rp * cu + phase_sign * e * cnu;
        let cy = rp * su + phase_sign * e * snu;

        let dx = -rp * su - phase_sign * e * np1 * snu;
        let dy = rp * cu + phase_sign * e * np1 * cnu;
        let d_len = (dx * dx + dy * dy).sqrt().max(1e-5);
        let nx = dy / d_len;
        let ny = -dx / d_len;
        pts.push(Vec2::new(cx - rr * nx, cy - rr * ny));
    }
    pts
}

/// Scalloped cycloidal pin-ring inner contour carving semi-circular `R_p` pockets around each roller pin.
fn cycloidal_pin_pocket_inner_contour(c: &CycloidalGearboxParams, rp: f32, rr: f32) -> Vec<Vec2> {
    let pins = c.pin_count.max(6) as usize;
    let pitch = std::f32::consts::TAU / pins as f32;
    let sin_half = ((rr + 0.02) / rp.max(4.0)).clamp(0.01, 0.45);
    let half_arc = sin_half.asin();
    let r_land = (rp + rr * 0.15).max(rp);

    let mut pts = Vec::with_capacity(pins * 11);
    for j in 0..pins {
        let center_a = (j as f32) * pitch;
        let next_center_a = ((j + 1) as f32) * pitch;
        let px = rp * center_a.cos();
        let py = rp * center_a.sin();
        // Trace outward pocket arc from angle center_a - half_arc -> center_a + half_arc around pin center
        for step in 0..=8 {
            let frac = step as f32 / 8.0;
            // Local direction around pin from backward tangent -> radial outward -> forward tangent
            let local_a = center_a - std::f32::consts::FRAC_PI_2 + frac * std::f32::consts::PI;
            let cand = Vec2::new(
                px + (rr + 0.03) * local_a.cos(),
                py + (rr + 0.03) * local_a.sin(),
            );
            if cand.length() >= r_land - 0.15 {
                pts.push(cand);
            }
        }
        // Circular land segment to next pin
        let a_land_0 = center_a + half_arc * 1.15;
        let a_land_1 = next_center_a - half_arc * 1.15;
        if a_land_1 > a_land_0 + 0.005 {
            let mid_a = 0.5 * (a_land_0 + a_land_1);
            pts.push(Vec2::new(r_land * a_land_0.cos(), r_land * a_land_0.sin()));
            pts.push(Vec2::new(r_land * mid_a.cos(), r_land * mid_a.sin()));
            pts.push(Vec2::new(r_land * a_land_1.cos(), r_land * a_land_1.sin()));
        }
    }
    pts
}

#[allow(clippy::too_many_arguments)]
fn build_cycloidal_gearbox(
    design: &ActuatorDesign,
    c: &CycloidalGearboxParams,
    _dims: &DerivedDimensions,
    env: &ActuatorEnvelope,
    cots: &ResolvedCotsBom,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    _housing_inner_r: f32,
    housing_outer_r: f32,
    mnt_bolt_pcd_r: f32,
    flange_outer_r: f32,
    include_cad_specs: bool,
) -> GearboxBuildOutput {
    let h = &design.housing;
    let disc_n = c.disc_count.clamp(1, 2);
    let disc_t = c.disc_thickness_mm.max(2.5);
    let disc_gap = c.disc_spacing_mm();
    let z_gear_bot = 0.0_f32;
    let z_gear_top = c.total_stack_width_mm().max(3.5);
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let out_brg_w = cots.main_output_bearing.width_mm.max(4.0);
    let z_out_brg_top = z_carrier_bot + out_brg_w;
    let z_carrier_top = z_out_brg_top.max(z_carrier_bot + h.flange_thickness_mm);
    let z_drive_bot = gear_input_drive_z0(design);
    let fab_gear_note = match design
        .manufacturing
        .effective_part_processes()
        .planet_or_disc
    {
        crate::design::PartFabMethod::Print3D => "3D Print + Bore Ream",
        crate::design::PartFabMethod::StampedOrLaserSheet => "Laser/Stamped Steel Sheet",
        crate::design::PartFabMethod::CncMillTurn => "CNC Mill 4140 + Grind",
        crate::design::PartFabMethod::WireEdm => "Wire-EDM 4140 + Surface Grind",
    };

    // 1. Input Eccentric Cam Shaft (drive collar + h5 cam journal lobes + ground center spacer)
    let (cam_od_mm, cam_journal_mm, actual_pin_d) = design.resolved_cycloidal_fit(c, cots);
    let cam_journal_r = 0.5 * cam_journal_mm;
    let max_in_r = (cam_journal_r - c.eccentricity_mm - 0.85).max(1.2);
    let input_r_in = (0.5 * c.input_bore_mm.max(2.0)).min(max_in_r).max(1.2);
    let spacer_r = (cam_journal_r + c.eccentricity_mm + 1.4).max(cam_journal_r + 1.8);
    let prep = effective_thread_prep(design);
    let (coupler_tap_d, _) = screw_hole_spec(cots.coupler_screw, prep);
    let mut cam_drive_holes = Vec::new();
    let drive_collar_r = if let Some((cr, _, pr)) = rotor_coupler_layout(design, cots) {
        let tap_r = 0.5 * coupler_tap_d;
        for k in 0..4 {
            let a = (k as f32) * std::f32::consts::FRAC_PI_2;
            cam_drive_holes.push(HoleFeature2D::plain(
                (cr * a.cos()) as f64,
                (cr * a.sin()) as f64,
                tap_r as f64,
                14,
                format!("Coupler Tap {} #{}", cots.coupler_screw.label, k + 1),
                "Tap",
            ));
        }
        for k in 0..2 {
            let a = std::f32::consts::FRAC_PI_4 + (k as f32) * std::f32::consts::PI;
            cam_drive_holes.push(HoleFeature2D::plain(
                (cr * a.cos()) as f64,
                (cr * a.sin()) as f64,
                pr as f64,
                12,
                format!("Coupler Shear Pin #{}", k + 1),
                "H7",
            ));
        }
        spacer_r
            .max(cr + tap_r.max(pr) + 1.3)
            .min(0.5 * design.motor.stator_od_mm + 1.2)
    } else {
        spacer_r
    };

    let mut cam_layers = Vec::new();
    let drive_collar = ExtrudedCadPart {
        name: "EccentricCam_DriveCollar".to_string(),
        z0_mm: z_drive_bot as f64,
        z1_mm: z_gear_bot as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, drive_collar_r as f64, 48, "OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            input_r_in as f64,
            36,
            "BORE_H7_FINISH",
        )],
        circular_holes: cam_drive_holes,
    };
    let mut cam_mesh = drive_collar.to_tri_mesh(0.0, 0.0);
    cam_layers.push(drive_collar);

    let disc0_z0 = z_gear_bot;
    let disc0_z1 = disc0_z0 + disc_t;
    let lobe0 = ExtrudedCadPart {
        name: "EccentricLobe_A".to_string(),
        z0_mm: disc0_z0 as f64,
        z1_mm: disc0_z1 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(
            c.eccentricity_mm as f64,
            0.0,
            cam_journal_r as f64,
            40,
            "OUTER",
        ),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            input_r_in as f64,
            36,
            "BORE_H7_FINISH",
        )],
        circular_holes: Vec::new(),
    };
    cam_mesh.append_translated(&lobe0.to_tri_mesh(0.0, 0.0), [0.0, 0.0, 0.0]);
    cam_layers.push(lobe0);

    if disc_n == 2 {
        let disc1_z0 = disc0_z1 + disc_gap;
        let disc1_z1 = disc1_z0 + disc_t;
        let thrust_spacer = ExtrudedCadPart {
            name: "EccentricCam_GroundSpacer".to_string(),
            z0_mm: disc0_z1 as f64,
            z1_mm: disc1_z0 as f64,
            twist_rad: 0.0,
            axial_slices: 1,
            outer: CadContour2D::circle(0.0, 0.0, spacer_r as f64, 48, "OUTER"),
            inner_loops: vec![CadContour2D::circle(
                0.0,
                0.0,
                input_r_in as f64,
                36,
                "BORE_H7_FINISH",
            )],
            circular_holes: Vec::new(),
        };
        cam_mesh.append_translated(&thrust_spacer.to_tri_mesh(0.0, 0.0), [0.0, 0.0, 0.0]);
        cam_layers.push(thrust_spacer);

        let lobe1 = ExtrudedCadPart {
            name: "EccentricLobe_B".to_string(),
            z0_mm: disc1_z0 as f64,
            z1_mm: disc1_z1 as f64,
            twist_rad: 0.0,
            axial_slices: 1,
            outer: CadContour2D::circle(
                -c.eccentricity_mm as f64,
                0.0,
                cam_journal_r as f64,
                40,
                "OUTER",
            ),
            inner_loops: vec![CadContour2D::circle(
                0.0,
                0.0,
                input_r_in as f64,
                36,
                "BORE_H7_FINISH",
            )],
            circular_holes: Vec::new(),
        };
        cam_mesh.append_translated(&lobe1.to_tri_mesh(0.0, 0.0), [0.0, 0.0, 0.0]);
        cam_layers.push(lobe1);
    }

    let cam_cad = if include_cad_specs {
        Some(PartCadSpec::stacked(
            StackedExtrusionsSolid {
                name: "EccentricCam".to_string(),
                layers: cam_layers,
            },
            Vec::new(),
        ))
    } else {
        None
    };

    // 2. Cycloidal Disc(s) with Epitrochoid Lobes & unified Cam Bearing Bore + Output Pin Clearance
    let cam_hole_r = 0.5 * cam_od_mm;
    let out_hole_circle_r = 0.5 * c.output_pin_circle_mm;
    let out_hole_r = c.disc_output_hole_radius_for_pin_mm(actual_pin_d).max(1.2);
    let out_holes_n = c.output_pin_count.clamp(3, 12) as usize;

    let disc0_cad = cycloidal_disc_cad_part_exact(
        c,
        cam_hole_r,
        out_hole_r,
        -1.0,
        disc0_z0,
        disc0_z1,
        "CycloidalDisc",
    );
    let disc0_outer_cad = disc0_cad.outer.clone();
    let disc0_mesh = disc0_cad.to_tri_mesh(0.0, 0.0);

    let (gear_pbr, gear_hex) = material_pbr_and_hex(design.gear_material, PartRole::PlanetGear);
    let make_disc_dxf = |stem: &str, label: &str, outer_c: CadContour2D| DxfDrawingSpec {
        file_stem: stem.to_string(),
        title: format!(
            "{} {} ({} Lobes, Cam Bore {:.2} mm for {})",
            design.name,
            label,
            c.num_lobes,
            cam_hole_r * 2.0,
            cots.planet_or_cam_bearing.sku
        ),
        outer_contours: vec![outer_c],
        inner_contours: vec![CadContour2D::circle(
            0.0,
            0.0,
            cam_hole_r as f64,
            48,
            "BORE_H7_FINISH",
        )],
        hole_circles: (0..out_holes_n)
            .map(|m| {
                let a = (std::f32::consts::TAU * (m as f32) / (out_holes_n as f32)) as f64;
                (
                    (out_hole_circle_r as f64) * a.cos(),
                    (out_hole_circle_r as f64) * a.sin(),
                    out_hole_r as f64,
                    "CUT_HOLES",
                )
            })
            .collect(),
        notes: vec![format!(
            "Qty: {} ({}balanced 180 deg), Pin Circle R_p={:.2} mm, e={:.2} mm, Output Pin Clearance: +{:.2} mm radial",
            disc_n,
            if disc_n == 2 { "dual " } else { "" },
            c.pin_circle_radius_mm,
            c.eccentricity_mm,
            CycloidalGearboxParams::OUTPUT_PIN_RADIAL_CLEARANCE_MM
        )],
    };
    let mut disc_submeshes = Vec::new();
    let disc_cad_spec = if include_cad_specs {
        Some(PartCadSpec::extrusions(
            vec![disc0_cad],
            vec![make_disc_dxf(
                "cycloidal_disc_wire_edm",
                "Cycloidal Disc A (0 deg)",
                disc0_outer_cad,
            )],
        ))
    } else {
        None
    };
    if disc_n == 2 {
        let disc1_z0 = disc0_z1 + disc_gap;
        let disc1_z1 = disc1_z0 + disc_t;
        let disc1_cad = cycloidal_disc_cad_part_exact(
            c,
            cam_hole_r,
            out_hole_r,
            1.0,
            disc1_z0,
            disc1_z1,
            "CycloidalDisc_B",
        );
        let disc1_outer_cad = disc1_cad.outer.clone();
        let disc1_mesh = disc1_cad.to_tri_mesh(0.0, 0.0);
        let disc1_spec = if include_cad_specs {
            Some(PartCadSpec::extrusions(
                vec![disc1_cad],
                vec![make_disc_dxf(
                    "cycloidal_disc_b_wire_edm",
                    "Cycloidal Disc B (180 deg)",
                    disc1_outer_cad,
                )],
            ))
        } else {
            None
        };
        disc_submeshes.push(SubMesh {
            label: "Cycloidal Disc B (180°)".to_string(),
            mesh: disc1_mesh,
            pbr: gear_pbr,
            hex_color: gear_hex.clone(),
            cad_spec: disc1_spec,
            attach_role: Some(PartRole::PlanetGear),
            orbit_index: Some(1),
            xray_shell: false,
        });
    }

    // 3. Monolithic Motor+Bearing Housing Barrel & Nested Scalloped Pin-Pocket Ring Insert + COTS Rollers
    let ring_pocket_r = env.ring_pocket_r;
    let insert_or = env.insert_or;

    let (mut barrel_mesh, mut barrel_cad) = build_motor_housing_barrel(
        design,
        cots,
        z_endbell_top,
        z_gear_bot,
        z_gear_top,
        z_out_brg_top,
        ring_pocket_r,
        housing_outer_r,
        mnt_bolt_pcd_r,
        flange_outer_r,
        arc_deg,
        cutaway,
    );

    let ring_outer_c = circle_contour(insert_or, 96);
    let pocket_inner =
        cycloidal_pin_pocket_inner_contour(c, c.pin_circle_radius_mm, c.roller_radius_mm);
    let ring_cad_holes = ring_insert_pin_holes(env.ring_insert_dowels);
    let insert_outer_layer = if design.manufacturing.split_ring_housing {
        "CUT_OUTER"
    } else {
        "SEAM_JOIN"
    };

    let insert_cad_part = ExtrudedCadPart {
        name: "PinRingInsert".to_string(),
        z0_mm: z_gear_bot as f64,
        z1_mm: z_gear_top as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, insert_or as f64, 96, insert_outer_layer),
        inner_loops: vec![CadContour2D::from_vec2(&pocket_inner, "CUT_OUTER")],
        circular_holes: ring_cad_holes.clone(),
    };
    let insert_mesh = if cutaway {
        let smooth_inner = circle_contour(c.pin_circle_radius_mm + c.roller_radius_mm + 0.15, 96);
        let ins_arc = (arc_deg - 4.0).max(60.0);
        let mut pm = extrude_annular_cutaway_twisted(
            &ring_outer_c,
            &smooth_inner,
            z_gear_bot,
            z_gear_top,
            ins_arc,
            0.0,
            1,
        );
        super::parts::rotate_mesh_z(&mut pm, 2.0_f32.to_radians());
        pm
    } else {
        insert_cad_part.to_tri_mesh(0.0, 0.0)
    };

    let (pin_pbr, pin_hex) = steel_surface();
    let mut ring_rollers_mesh = TriMesh::empty();
    let total_pins = c.pin_count.max(6);
    let roller_r = if design.manufacturing.engineering_mode
        == crate::design::EngineeringMode::CotsSnapped
    {
        0.5 * cots.cycloidal_ring_roller.diameter_mm
    } else {
        c.roller_radius_mm
    };
    let roller_z_mid = 0.5 * (z_gear_bot + z_gear_top);
    let roller_half_len = (0.5 * cots.cycloidal_ring_roller_length_mm)
        .min(0.5 * (z_gear_top - z_gear_bot) - 0.08)
        .max(0.5);
    let pin_half_deg = (roller_r / c.pin_circle_radius_mm.max(1.0))
        .clamp(-0.9, 0.9)
        .asin()
        .to_degrees()
        + 0.4;
    for j in 0..total_pins {
        let a_deg = 360.0 * (j as f32) / (total_pins as f32);
        if cutaway && (a_deg < 2.0 + pin_half_deg || a_deg > (arc_deg - 2.0) - pin_half_deg) {
            continue;
        }
        let a = a_deg.to_radians();
        let px = c.pin_circle_radius_mm * a.cos();
        let py = c.pin_circle_radius_mm * a.sin();
        let pin = solid_cylinder(
            px,
            py,
            roller_r,
            roller_z_mid - roller_half_len,
            roller_z_mid + roller_half_len,
            18,
        );
        ring_rollers_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    // 4. Perforated Output Pin Flange matched to COTS main_output_bearing.bore_mm (h6, 0.12 mm render clearance)
    let carrier_od_r = (0.5 * cots.main_output_bearing.bore_mm - 0.12)
        .min(ring_pocket_r - 2.0)
        .max(8.0);
    let carrier_id_r = (0.5 * c.input_bore_mm + 4.0)
        .min(carrier_od_r - 4.0)
        .max(4.0);
    let (output_flange_mesh, cots_pins_mesh, output_bolt_positions, output_cad) =
        build_perforated_output_stage(
            design,
            cots,
            carrier_id_r,
            carrier_od_r,
            out_hole_circle_r,
            out_holes_n as u32,
            Some(actual_pin_d),
            z_gear_bot + 0.15,
            z_carrier_top - 0.15,
            z_carrier_bot,
            z_carrier_top,
            0.0,
        );

    let (cam_pbr, cam_hex) = material_pbr_and_hex(design.gear_material, PartRole::SunGear);
    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let (insert_pbr, insert_hex) =
        material_pbr_and_hex(design.gear_material, PartRole::RingGearInsert);
    let (carrier_pbr, carrier_hex) =
        material_pbr_and_hex(design.carrier_material, PartRole::PlanetCarrier);

    let (insert_part, barrel_submeshes) = if design.manufacturing.split_ring_housing {
        let insert_cad = if include_cad_specs {
            Some(PartCadSpec::extrusions(
                vec![insert_cad_part],
                vec![DxfDrawingSpec {
                    file_stem: "pin_ring_wire_edm".to_string(),
                    title: format!(
                        "{} Cycloidal Pin Ring ({} Pins Ø{:.2} @ R{:.2} mm)",
                        design.name,
                        c.pin_count,
                        c.roller_radius_mm * 2.0,
                        c.pin_circle_radius_mm
                    ),
                    outer_contours: vec![CadContour2D::circle(
                        0.0,
                        0.0,
                        insert_or as f64,
                        96,
                        "CUT_OUTER",
                    )],
                    inner_contours: vec![CadContour2D::from_vec2(&pocket_inner, "CUT_OUTER")],
                    hole_circles: ring_cad_holes
                        .iter()
                        .map(|ch| (ch.cx_mm, ch.cy_mm, ch.radius_mm, "CUT_HOLES"))
                        .collect(),
                    notes: vec![format!(
                        "Ring Rollers: {}x DIN 5402 Ø{:.1} x {:.1} mm hardened steel",
                        c.pin_count,
                        cots.cycloidal_ring_roller.diameter_mm,
                        cots.cycloidal_ring_roller_length_mm
                    )],
                }],
            ))
        } else {
            None
        };
        let sub = if ring_rollers_mesh.positions.is_empty() {
            Vec::new()
        } else {
            vec![SubMesh::new(
                "COTS Ring Rollers",
                ring_rollers_mesh,
                pin_pbr,
                pin_hex,
            )]
        };
        (
            Some(GeneratedPart {
                role: PartRole::RingGearInsert,
                name: PartRole::RingGearInsert
                    .display_name_for(design)
                    .to_string(),
                mesh: insert_mesh,
                pbr: insert_pbr,
                hex_color: insert_hex,
                printable_for_stl: true,
                fab_note: fab_gear_note,
                cad_spec: insert_cad,
                submeshes: sub,
            }),
            Vec::new(),
        )
    } else {
        barrel_mesh.append_translated(&insert_mesh, [0.0, 0.0, 0.0]);
        if let CadBody::UnifiedRevolved(ref mut uni) = barrel_cad.body {
            uni.extra_extrusions.push(insert_cad_part);
        }
        let sub = if ring_rollers_mesh.positions.is_empty() {
            Vec::new()
        } else {
            vec![SubMesh::new(
                "COTS Ring Rollers",
                ring_rollers_mesh,
                pin_pbr,
                pin_hex,
            )]
        };
        (None, sub)
    };

    GearboxBuildOutput {
        input_part: GeneratedPart {
            role: PartRole::SunGear,
            name: PartRole::SunGear.display_name_for(design).to_string(),
            mesh: cam_mesh,
            pbr: cam_pbr,
            hex_color: cam_hex,
            printable_for_stl: true,
            fab_note: fab_gear_note,
            cad_spec: cam_cad,
            submeshes: Vec::new(),
        },
        reduction_part: GeneratedPart {
            role: PartRole::PlanetGear,
            name: PartRole::PlanetGear.display_name_for(design).to_string(),
            mesh: disc0_mesh,
            pbr: gear_pbr,
            hex_color: gear_hex,
            printable_for_stl: true,
            fab_note: fab_gear_note,
            cad_spec: disc_cad_spec,
            submeshes: disc_submeshes,
        },
        housing_part: GeneratedPart {
            role: PartRole::RingHousing,
            name: PartRole::RingHousing.display_name_for(design).to_string(),
            mesh: barrel_mesh,
            pbr: housing_pbr,
            hex_color: housing_hex,
            printable_for_stl: true,
            fab_note: if design.manufacturing.fabrication_process.is_printed() {
                "3D Print + Heat-Set / Ream"
            } else {
                "CNC Lathe + 3-Axis Mill"
            },
            cad_spec: if include_cad_specs {
                Some(barrel_cad)
            } else {
                None
            },
            submeshes: barrel_submeshes,
        },
        insert_part,
        output_part: GeneratedPart {
            role: PartRole::PlanetCarrier,
            name: PartRole::PlanetCarrier.display_name_for(design).to_string(),
            mesh: output_flange_mesh,
            pbr: carrier_pbr,
            hex_color: carrier_hex,
            printable_for_stl: true,
            fab_note: if design.manufacturing.fabrication_process.is_printed() {
                "3D Print + Ream M7 Pin Bores"
            } else {
                "CNC Mill + H7/M7 Pin Ream"
            },
            cad_spec: if include_cad_specs {
                Some(output_cad)
            } else {
                None
            },
            submeshes: Vec::new(),
        },
        cots_pins_mesh,
        output_bolt_positions,
        ring_pocket_r,
        carrier_od_r,
        carrier_id_r,
        carrier_bolt_z_top: z_carrier_top,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_carrier_top,
        z_out_brg_top,
    }
}

fn cycloidal_disc_cad_part_exact(
    c: &CycloidalGearboxParams,
    cam_hole_r: f32,
    out_hole_r: f32,
    phase_sign: f32,
    z0: f32,
    z1: f32,
    tag: &str,
) -> ExtrudedCadPart {
    let out_hole_circle_r = 0.5 * c.output_pin_circle_mm;
    let out_holes_n = c.output_pin_count.clamp(3, 12) as usize;
    let outer_pts = cycloidal_disc_outer_profile(c, phase_sign, 14);
    let mut holes = Vec::with_capacity(out_holes_n);
    for m in 0..out_holes_n {
        let a = (std::f32::consts::TAU * (m as f32) / (out_holes_n as f32)) as f64;
        holes.push(HoleFeature2D::plain(
            (out_hole_circle_r as f64) * a.cos(),
            (out_hole_circle_r as f64) * a.sin(),
            out_hole_r as f64,
            20,
            format!("Output Pin Bore #{}", m + 1),
            "H8",
        ));
    }
    ExtrudedCadPart {
        name: tag.to_string(),
        z0_mm: z0 as f64,
        z1_mm: z1 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::from_vec2(&outer_pts, "CUT_OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            cam_hole_r as f64,
            48,
            "BORE_H7_FINISH",
        )],
        circular_holes: holes,
    }
}

/// Shared exact CAD solid builder for a single cycloidal disc (`Disc A`: `phase_sign = -1.0`,
/// `Disc B`: `phase_sign = 1.0`), reused across 3D assembly, compensated STL, and STEP assembly exports.
pub fn cycloidal_disc_cad_part(
    design: &ActuatorDesign,
    c: &CycloidalGearboxParams,
    cots: &ResolvedCotsBom,
    phase_sign: f32,
    z0: f32,
    z1: f32,
    tag: &str,
) -> ExtrudedCadPart {
    let (cam_od_mm, _, actual_pin_d) = design.resolved_cycloidal_fit(c, cots);
    let cam_hole_r = 0.5 * cam_od_mm;
    let out_hole_r = c
        .disc_output_hole_radius_for_pin_mm(actual_pin_d)
        .max(1.2);
    cycloidal_disc_cad_part_exact(c, cam_hole_r, out_hole_r, phase_sign, z0, z1, tag)
}
