use glam::{Vec2, Vec3};

use crate::design::{
    ActuatorDesign, DerivedDimensions, MotorSourceMode, ResolvedCotsBom, StatorTopology,
};

use super::brep::{
    AxialHoleSpec, CadContour2D, DxfDrawingSpec, ExtrudedCadPart, HoleFeature2D, PartCadSpec,
    RevolvedCadPart, UnifiedRevolvedPart,
};
use super::extrude::{
    circle_contour, extrude_annular_contour, revolve_profile_rz, solid_cylinder, solid_socket_bolt,
    sweep_closed_coil_loop, sweep_profile_arc_rz,
};
use super::parts::{GeneratedPart, PartRole, SubMesh, rotate_mesh_z};
use super::tri_mesh::TriMesh;

pub struct MotorBuildOutput {
    pub stator_part: GeneratedPart,
    pub windings_part: GeneratedPart,
    pub rotor_part: GeneratedPart,
    pub magnets_part: GeneratedPart,
    pub coupler_bolts_mesh: TriMesh,
    pub z_motor_bot: f32,
    pub z_motor_top: f32,
}

/// Strictly star-shaped silicon-steel stator tooth legs; T-pole-shoe caps are added separately per tooth
/// so the core contour stays star-convex without polar angle wraparound.
fn stator_star_legs_profile(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    leg_frac: f32,
    r_tip_override: Option<f32>,
) -> (Vec<Vec2>, f32, f32) {
    let slots = slot_count.clamp(6, 72);
    let r_tip = r_tip_override.unwrap_or(0.5 * stator_od_mm);
    let r_id = 0.5 * stator_id_mm;
    let r_root = (r_tip - 5.5).max(r_tip * 0.68).max(r_id + 2.2);
    let pitch = std::f32::consts::TAU / slots as f32;
    let half_leg = pitch * leg_frac.clamp(0.11, 0.24);

    let mut pts = Vec::with_capacity(slots as usize * 6);
    for k in 0..slots {
        let c = k as f32 * pitch;
        let a0 = c - half_leg;
        let a1 = c + half_leg;
        let mid_valley = c + 0.5 * pitch;

        pts.push(Vec2::new(
            r_root * (a0 - 0.03 * pitch).cos(),
            r_root * (a0 - 0.03 * pitch).sin(),
        ));
        pts.push(Vec2::new(r_tip * a0.cos(), r_tip * a0.sin()));
        pts.push(Vec2::new(r_tip * c.cos(), r_tip * c.sin()));
        pts.push(Vec2::new(r_tip * a1.cos(), r_tip * a1.sin()));
        pts.push(Vec2::new(
            r_root * (a1 + 0.03 * pitch).cos(),
            r_root * (a1 + 0.03 * pitch).sin(),
        ));
        pts.push(Vec2::new(
            r_root * mid_valley.cos(),
            r_root * mid_valley.sin(),
        ));
    }
    (pts, r_root, r_tip)
}

/// Closed non-self-intersecting 2D outer lamination contour for slotted stators with T-pole shoes.
fn stator_slotted_lamination_profile(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    leg_frac: f32,
    shoe_depth_mm: f32,
    shoe_coverage: f32,
) -> Vec<Vec2> {
    let slots = slot_count.clamp(6, 72);
    let r_tip = 0.5 * stator_od_mm;
    let r_id = 0.5 * stator_id_mm;
    let r_root = (r_tip - 5.5).max(r_tip * 0.68).max(r_id + 2.2);
    let r_shoe_in = (r_tip - shoe_depth_mm).max(r_root + 1.0).min(r_tip - 0.35);
    let pitch = std::f32::consts::TAU / slots as f32;
    let half_leg = pitch * leg_frac.clamp(0.11, 0.24);
    let half_shoe = (0.5 * shoe_coverage.clamp(0.45, 0.86) * pitch).max(half_leg + 0.02 * pitch);

    let mut pts = Vec::with_capacity(slots as usize * 10);
    let push_polar = |out: &mut Vec<Vec2>, r: f32, a: f32| {
        out.push(Vec2::new(r * a.cos(), r * a.sin()));
    };
    for k in 0..slots {
        let c = k as f32 * pitch;
        let a0 = c - half_leg;
        let a1 = c + half_leg;
        let s0 = c - half_shoe;
        let s1 = c + half_shoe;
        let mid_valley = c + 0.5 * pitch;

        push_polar(&mut pts, r_root, (a0 - 0.03 * pitch).max(c - 0.46 * pitch));
        push_polar(&mut pts, r_shoe_in, a0);
        push_polar(&mut pts, r_shoe_in, s0);
        push_polar(&mut pts, r_tip, s0);
        push_polar(&mut pts, r_tip, c);
        push_polar(&mut pts, r_tip, s1);
        push_polar(&mut pts, r_shoe_in, s1);
        push_polar(&mut pts, r_shoe_in, a1);
        push_polar(&mut pts, r_root, (a1 + 0.03 * pitch).min(c + 0.46 * pitch));
        push_polar(&mut pts, r_root, mid_valley);
    }
    pts
}

/// Add overhanging chamfered T-pole-shoe crowns along each stator tooth outer edge.
fn append_pole_shoes(
    stator_mesh: &mut TriMesh,
    r_shoe_in: f32,
    r_tip: f32,
    z0: f32,
    z1: f32,
    slot_count: u32,
    shoe_coverage: f32,
) {
    let slots = slot_count.clamp(6, 72);
    let pitch_deg = 360.0 / slots as f32;
    let shoe_arc_deg = (pitch_deg * shoe_coverage.clamp(0.45, 0.78)).clamp(2.0, 45.0);
    let r_sh = r_shoe_in.min(r_tip - 0.55);
    let ch_r = 0.22_f32.min((r_tip - r_sh) * 0.25);
    let ch_z = 0.18_f32.min((z1 - z0) * 0.15);

    let shoe_prof = [
        (r_sh + ch_r, z0),
        (r_tip - ch_r, z0),
        (r_tip, z0 + ch_z),
        (r_tip, z1 - ch_z),
        (r_tip - ch_r, z1),
        (r_sh + ch_r, z1),
        (r_sh, z1 - ch_z),
        (r_sh, z0 + ch_z),
    ];
    let base_shoe = sweep_profile_arc_rz(&shoe_prof, shoe_arc_deg, 4);
    let half_off = -0.5 * shoe_arc_deg.to_radians();
    for k in 0..slots {
        let mut s = base_shoe.clone();
        rotate_mesh_z(&mut s, (k as f32 * pitch_deg).to_radians() + half_off);
        stator_mesh.append_translated(&s, [0.0, 0.0, 0.0]);
    }
}

/// Sculpted 12-edge chamfered breadloaf NdFeB magnet pole with gentle convex airgap crown.
pub fn chamfered_magnet_proto(r_in: f32, r_out: f32, z0: f32, z1: f32, arc_deg: f32) -> TriMesh {
    let n_arc = 6usize;
    let arc_rad = arc_deg.clamp(2.0, 120.0).to_radians();
    let dr = (r_out - r_in).max(0.4);
    let dz = (z1 - z0).max(0.6);
    let crown = (dr * 0.18).clamp(0.06, 0.24);
    let bevel = (dr * 0.14).min(dz * 0.12).clamp(0.08, 0.22);
    let bevel_rad = (arc_rad * 0.11).min(0.025);

    let make_ring = |frac: f32, nose: bool| -> [(f32, f32); 8] {
        let s_crown = (std::f32::consts::PI * frac).sin();
        let mut ri = r_in + crown * (1.0 - s_crown);
        let mut ro = r_out;
        let mut zb = z0;
        let mut zt = z1;
        if nose {
            ri += bevel;
            ro = (ro - bevel).max(ri + 0.12);
            zb += bevel;
            zt = (zt - bevel).max(zb + 0.12);
        }
        let ch = 0.24_f32.min((ro - ri) * 0.24).min((zt - zb) * 0.20);
        [
            (ri + ch, zb),
            (ro - ch, zb),
            (ro, zb + ch),
            (ro, zt - ch),
            (ro - ch, zt),
            (ri + ch, zt),
            (ri, zt - ch),
            (ri, zb + ch),
        ]
    };

    let angles = [
        0.0,
        bevel_rad,
        arc_rad * 0.28,
        arc_rad * 0.50,
        arc_rad * 0.72,
        arc_rad - bevel_rad,
        arc_rad,
    ];

    let mut positions = Vec::with_capacity((n_arc + 1) * 8 + 2);
    for (s_i, &a) in angles.iter().enumerate() {
        let frac = (a / arc_rad).clamp(0.0, 1.0);
        let is_nose = s_i == 0 || s_i == n_arc;
        let ring = make_ring(frac, is_nose);
        let (sa, ca) = a.sin_cos();
        for &(r, z) in &ring {
            positions.push([r * ca, r * sa, z]);
        }
    }

    let z_mid = 0.5 * (z0 + z1);
    let r_mid = 0.5 * (r_in + crown + r_out);
    let start_center = positions.len() as u32;
    positions.push([r_mid, 0.0, z_mid]);
    let end_center = positions.len() as u32;
    let (se, ce) = arc_rad.sin_cos();
    positions.push([r_mid * ce, r_mid * se, z_mid]);

    let mut indices = Vec::with_capacity(n_arc * 16 + 16);
    for s in 0..n_arc {
        for j in 0..8usize {
            let j1 = (j + 1) % 8;
            let a = (s * 8 + j) as u32;
            let b = (s * 8 + j1) as u32;
            let c = ((s + 1) * 8 + j1) as u32;
            let d = ((s + 1) * 8 + j) as u32;
            indices.push([a, d, c]);
            indices.push([a, c, b]);
        }
    }

    for j in 0..8usize {
        let j1 = (j + 1) % 8;
        indices.push([start_center, j as u32, j1 as u32]);
        let e0 = (n_arc * 8 + j) as u32;
        let e1 = (n_arc * 8 + j1) as u32;
        indices.push([end_center, e1, e0]);
    }

    TriMesh::new(positions, indices)
}

/// Watertight chamfered rectangular block magnet prototype centered along +X (`r_in .. r_out`).
fn chamfered_block_magnet_proto(r_in: f32, r_out: f32, width_mm: f32, z0: f32, z1: f32) -> TriMesh {
    let rad_t = (r_out - r_in).max(0.6);
    let ch_r = 0.16_f32.min(rad_t * 0.22);
    let ch_w = 0.16_f32.min(width_mm * 0.15);
    let ch_z = 0.16_f32.min((z1 - z0) * 0.15);
    let hw = 0.5 * width_mm.max(1.2);
    let ring = |ri: f32, ro: f32, y: f32| -> [(f32, f32, f32); 4] {
        [
            (ri, y, z0 + ch_z),
            (ro, y, z0 + ch_z),
            (ro, y, z1 - ch_z),
            (ri, y, z1 - ch_z),
        ]
    };
    let s0 = ring(r_in + ch_r, r_out - ch_r, -hw);
    let s1 = ring(r_in, r_out, -hw + ch_w);
    let s2 = ring(r_in, r_out, hw - ch_w);
    let s3 = ring(r_in + ch_r, r_out - ch_r, hw);
    let mut positions = Vec::with_capacity(18);
    for slice in [s0, s1, s2, s3] {
        for &(x, y, z) in &slice {
            positions.push([x, y, z]);
        }
    }
    let rm = 0.5 * (r_in + r_out);
    let zm = 0.5 * (z0 + z1);
    positions.push([rm, -hw, zm]); // 16
    positions.push([rm, hw, zm]); // 17

    let mut indices = Vec::with_capacity(32);
    for seg in 0..3usize {
        for j in 0..4usize {
            let j1 = (j + 1) % 4;
            let a = (seg * 4 + j) as u32;
            let b = (seg * 4 + j1) as u32;
            let c = ((seg + 1) * 4 + j1) as u32;
            let d = ((seg + 1) * 4 + j) as u32;
            indices.push([a, d, c]);
            indices.push([a, c, b]);
        }
    }
    for j in 0..4usize {
        let j1 = (j + 1) % 4;
        indices.push([16, j as u32, j1 as u32]);
        let e0 = (12 + j) as u32;
        let e1 = (12 + j1) as u32;
        indices.push([17, e1, e0]);
    }
    TriMesh::new(positions, indices)
}

/// Chamfered solid cylindrical lamination ring for toroidal & slotless stator cores.
fn chamfered_lamination_ring(r_in: f32, r_out: f32, z0: f32, z1: f32) -> TriMesh {
    let ch = 0.25_f32
        .min((r_out - r_in).max(0.2) * 0.15)
        .min((z1 - z0).max(0.2) * 0.12);
    let rz = [
        (r_in + ch, z0),
        (r_out - ch, z0),
        (r_out, z0 + ch),
        (r_out, z1 - ch),
        (r_out - ch, z1),
        (r_in + ch, z1),
        (r_in, z1 - ch),
        (r_in, z0 + ch),
    ];
    revolve_profile_rz(&rz, 64, 360.0)
}

/// Shared torque-coupler hole circle `(coupler_r_mm, screw_r_mm, dowel_pin_r_mm)` on the `+Z` rotor
/// bell drive plate and input SunGear / EccentricCam drive flange.
pub fn rotor_coupler_layout(
    design: &ActuatorDesign,
    cots: &ResolvedCotsBom,
) -> Option<(f32, f32, f32)> {
    let m = &design.motor;
    let mag_ir = (0.5 * m.stator_od_mm + 0.65).max(4.0);
    let hub_ir = (0.5 * design.gearbox.input_bore_mm()).clamp(1.5, mag_ir - 3.5);
    let shaft_brg_r = (0.5 * cots.rotor_bearing.bore_mm - 0.08).max(hub_ir + 0.85);
    let shaft_sh_r = (shaft_brg_r + cots.rotor_bearing.shoulder_min_radial_mm)
        .min(0.5 * cots.rotor_bearing.od_mm - 0.8)
        .max(shaft_brg_r + 0.45);
    let coupler_r = (shaft_sh_r + 2.8).min(mag_ir - 3.0);
    let has_coupler_bolts = coupler_r - shaft_sh_r >= 2.0 && (mag_ir - coupler_r) >= 2.2;
    if has_coupler_bolts {
        let screw_r = 0.5 * cots.coupler_screw.clearance_h13_mm;
        let pin_r = 0.5 * cots.coupler_shear_pin.diameter_mm;
        Some((coupler_r, screw_r, pin_r))
    } else {
        None
    }
}

/// Radius (mm) of the central `RotorBell` bearing & coupler mounting hub preserved `360°`
/// unclipped in cutaway view so shaft bearings, circlips, and coupler bolts remain whole.
pub fn rotor_keep_hub_radius_mm(design: &ActuatorDesign, cots: &ResolvedCotsBom) -> f32 {
    let m = &design.motor;
    let mag_ir = (0.5 * m.stator_od_mm + 0.65).max(4.0);
    let hub_ir = (0.5 * design.gearbox.input_bore_mm()).clamp(1.5, mag_ir - 3.5);
    let shaft_brg_r = (0.5 * cots.rotor_bearing.bore_mm - 0.08).max(hub_ir + 0.85);
    let shaft_sh_r = (shaft_brg_r + cots.rotor_bearing.shoulder_min_radial_mm)
        .min(0.5 * cots.rotor_bearing.od_mm - 0.8)
        .max(shaft_brg_r + 0.45);
    let min_brg_hub = (0.5 * cots.rotor_bearing.od_mm).max(shaft_sh_r) + 3.4;
    let coupler_outer = match rotor_coupler_layout(design, cots) {
        Some((cr, sr, pr)) => {
            cr + sr
                .max(pr)
                .max(0.5 * cots.coupler_screw.head_dia_mm)
                + 3.4
        }
        None => min_brg_hub,
    };
    coupler_outer.max(min_brg_hub).min(mag_ir - 1.5)
}

/// Build the BLDC stator lamination core (+ insulating bobbin SubMesh), multi-layer copper windings,
/// CNC-turned rotor bell (+ retaining trim ring), and breadloaf NdFeB magnet array.
pub fn build_motor_subassembly(
    design: &ActuatorDesign,
    dims: &DerivedDimensions,
    env: &crate::design::ActuatorEnvelope,
    cots: &ResolvedCotsBom,
    cutaway: bool,
    _arc_deg: f32,
    include_cad_specs: bool,
) -> MotorBuildOutput {
    let m = &design.motor;

    let z_motor_top = env.z_motor_top;
    let z_motor_bot = env.z_motor_bot;
    let ovh = m.stator_topology.axial_overhang_mm();
    let stator_z0 = env.stator_z0;
    let stator_z1 = env.stator_z1;

    let (stator_mesh, insulator_mesh, (phase_u, phase_v, phase_w)) = match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } => build_slotted_concentrated(
            m.stator_od_mm,
            m.stator_id_mm,
            m.slot_count,
            stator_z0,
            stator_z1,
            ovh,
        ),
        StatorTopology::DistributedWound {
            coil_pitch_slots,
            end_turn_overhang_mm,
            layers,
        } => build_distributed_wound(
            m.stator_od_mm,
            m.stator_id_mm,
            m.slot_count,
            *coil_pitch_slots,
            *end_turn_overhang_mm,
            *layers,
            stator_z0,
            stator_z1,
        ),
        StatorTopology::ToroidalWound {
            yoke_thickness_mm,
            radial_build_mm,
        } => build_toroidal_wound(
            m.stator_od_mm,
            m.stator_id_mm,
            m.slot_count,
            *yoke_thickness_mm,
            *radial_build_mm,
            stator_z0,
            stator_z1,
        ),
        StatorTopology::Slotless {
            winding_thickness_mm,
            end_turn_overhang_mm,
        } => build_slotless_wound(
            m.stator_od_mm,
            m.stator_id_mm,
            m.slot_count,
            *winding_thickness_mm,
            *end_turn_overhang_mm,
            stator_z0,
            stator_z1,
        ),
    };

    // Stator lamination DXF spec matched to actual StatorTopology (omitted if buying COTS frameless kit)
    let stator_cad = if !include_cad_specs {
        None
    } else {
        match &design.manufacturing.motor_source {
            MotorSourceMode::CustomLaminationDxf => {
                let lam_thick = 0.20_f32;
                let lam_count = (m.stator_height_mm / lam_thick).round() as u32;
                let (outer_contour, inner_contour, topo_note) = match &m.stator_topology {
                    StatorTopology::ToroidalWound {
                        yoke_thickness_mm,
                        radial_build_mm,
                    } => {
                        let r_out_lim = 0.5 * m.stator_od_mm;
                        let r_in_lim = 0.5 * m.stator_id_mm.max(8.0);
                        let rad_span = (r_out_lim - r_in_lim).max(4.0);
                        let build = radial_build_mm.min(rad_span * 0.28).clamp(1.0, 4.0);
                        let r_yoke_mid = 0.5 * (r_out_lim + r_in_lim);
                        let yoke_half = (0.5 * yoke_thickness_mm)
                            .min(0.5 * (rad_span - 2.0 * build))
                            .max(1.2);
                        let r_yoke_in = (r_yoke_mid - yoke_half).max(r_in_lim + 0.3);
                        let r_yoke_out = (r_yoke_mid + yoke_half).min(r_out_lim - 0.3);
                        (
                            CadContour2D::circle(0.0, 0.0, r_yoke_out as f64, 72, "CUT_OUTER"),
                            CadContour2D::circle(0.0, 0.0, r_yoke_in as f64, 64, "BORE_H7_FINISH"),
                            format!(
                                "Toroidal Ring Core: OD {:.2} mm x ID {:.2} mm (toothless yoke)",
                                r_yoke_out * 2.0,
                                r_yoke_in * 2.0
                            ),
                        )
                    }
                    StatorTopology::Slotless {
                        winding_thickness_mm,
                        ..
                    } => {
                        let r_out_lim = 0.5 * m.stator_od_mm;
                        let r_in_lim = 0.5 * m.stator_id_mm.max(8.0);
                        let w_thick = winding_thickness_mm
                            .min((r_out_lim - r_in_lim) - 1.8)
                            .clamp(1.2, 5.0);
                        let r_iron_out = (r_out_lim - w_thick).max(r_in_lim + 1.5);
                        (
                            CadContour2D::circle(0.0, 0.0, r_iron_out as f64, 72, "CUT_OUTER"),
                            CadContour2D::circle(0.0, 0.0, r_in_lim as f64, 64, "BORE_H7_FINISH"),
                            format!(
                                "Slotless Back-Iron Core: OD {:.2} mm x ID {:.2} mm",
                                r_iron_out * 2.0,
                                r_in_lim * 2.0
                            ),
                        )
                    }
                    StatorTopology::DistributedWound { .. } => {
                        let legs_pts = stator_slotted_lamination_profile(
                            m.stator_od_mm,
                            m.stator_id_mm,
                            m.slot_count,
                            0.14,
                            0.95,
                            0.64,
                        );
                        (
                            CadContour2D::from_vec2(&legs_pts, "CUT_OUTER"),
                            CadContour2D::circle(
                                0.0,
                                0.0,
                                (0.5 * m.stator_id_mm) as f64,
                                64,
                                "BORE_H7_FINISH",
                            ),
                            format!("Distributed-Wound {}N Slotted Lamination", m.slot_count),
                        )
                    }
                    StatorTopology::SlottedConcentrated { .. } => {
                        let legs_pts = stator_slotted_lamination_profile(
                            m.stator_od_mm,
                            m.stator_id_mm,
                            m.slot_count,
                            0.21,
                            1.05,
                            0.72,
                        );
                        (
                            CadContour2D::from_vec2(&legs_pts, "CUT_OUTER"),
                            CadContour2D::circle(
                                0.0,
                                0.0,
                                (0.5 * m.stator_id_mm) as f64,
                                64,
                                "BORE_H7_FINISH",
                            ),
                            format!("Concentrated-Wound {}N Slotted Lamination", m.slot_count),
                        )
                    }
                };
                Some(PartCadSpec::dxf_only(vec![DxfDrawingSpec {
                    file_stem: "stator_lamination".to_string(),
                    title: format!(
                        "{} Stator Lamination 0.2mm Silicon Steel ({}x sheets = {:.1} mm stack)",
                        design.name, lam_count, m.stator_height_mm
                    ),
                    outer_contours: vec![outer_contour],
                    inner_contours: vec![inner_contour],
                    hole_circles: Vec::new(),
                    notes: vec![
                        topo_note,
                        format!(
                            "Material: 0.20 mm Non-Oriented Silicon Steel (M250-35A / M19), Stack Qty: {}",
                            lam_count
                        ),
                        format!(
                            "MAKE (Custom Wind): AWG {} ({}x strands), ~{} turns/coil",
                            cots.recommended_awg,
                            cots.recommended_strands,
                            cots.recommended_turns_per_coil
                        ),
                    ],
                }]))
            }
            MotorSourceMode::FramelessCotsKit { .. } => None,
        }
    };

    // CNC Outrunner Rotor Bell (closed +Z drive floor mating Sun/Cam + integral hollow steel shaft -> rotor_bearing)
    let bell_or = 0.5 * dims.rotor_bell_od_mm;
    let bi_t = design
        .manufacturing
        .rotor_back_iron_thickness_mm
        .clamp(1.5, 3.2);
    let bell_ir = (bell_or - bi_t).max(0.5 * m.stator_od_mm + 2.1);
    let mag_ir = (0.5 * m.stator_od_mm + 0.65).max(4.0);
    let hub_ir = (0.5 * design.gearbox.input_bore_mm()).clamp(1.5, mag_ir - 3.5);

    let floor_z0 = z_motor_top - 2.4;
    let floor_z1 = z_motor_top;

    // Locate RearEndbell bearing pocket Z identically to RearEndbell & Bearings via ActuatorEnvelope
    let z_rear_brg_0 = env.z_rear_brg_0;
    let z_rear_brg_1 = env.z_rear_brg_1;

    // 0.08 mm clean slip/step clearances stop cutaway Z-fighting between RotorBell shaft and RotorBearing
    let shaft_brg_r = (0.5 * cots.rotor_bearing.bore_mm - 0.08).max(hub_ir + 0.85);
    let shaft_sh_r = (shaft_brg_r + cots.rotor_bearing.shoulder_min_radial_mm)
        .min(0.5 * cots.rotor_bearing.od_mm - 0.8)
        .max(shaft_brg_r + 0.45);
    let clip_w = cots.rotor_shaft_circlip.groove_width_mm.clamp(0.7, 2.2);
    let clip_gr_r = (0.5 * cots.rotor_shaft_circlip.groove_dia_mm)
        .min(shaft_brg_r - 0.15)
        .max(hub_ir + 0.45);
    // Shaft tip stays recessed >= 0.25 mm inside RearEndbell mounting face (`env.z_endbell_bot`)
    let shaft_z_tip = (z_rear_brg_0 - clip_w - 0.8).max(env.z_endbell_bot + 0.20);
    let z_sh_step = z_rear_brg_1 + 0.08;

    // Torque-coupling bolt circle & cooling/balance vent layout on +Z rotor drive floor
    // Always keep all 360-deg fasteners & holes since RotorBell spins continuously past the static section plane.
    let coupler_layout = rotor_coupler_layout(design, cots);
    let (coupler_r, has_coupler_bolts, coupler_bolt_r, coupler_pin_r) = match coupler_layout {
        Some((cr, sr, pr)) => (cr, true, sr, pr),
        None => (
            (shaft_sh_r + 2.8).min(mag_ir - 3.0),
            false,
            0.5 * cots.coupler_screw.clearance_h13_mm,
            0.5 * cots.coupler_shear_pin.diameter_mm,
        ),
    };
    let vent_r = (0.5 * (coupler_r + mag_ir)).clamp(shaft_sh_r + 3.6, mag_ir - 2.6);
    let has_vents = vent_r > coupler_r + 2.6 && mag_ir - vent_r >= 2.4;
    let vent_hole_r = ((mag_ir - vent_r) * 0.34).clamp(1.4, 3.4);
    let mut floor_cad_holes = Vec::new();
    let mut coupler_bolts_mesh = TriMesh::empty();
    if has_coupler_bolts {
        let head_r = 0.5 * cots.coupler_screw.head_dia_mm;
        let shank_r = (coupler_bolt_r * 0.85).max(0.45);
        let shank_z1 = floor_z1.min(env.z_gear_bot - 0.12).max(floor_z0 + 0.2);
        for k in 0..4 {
            let a = (k as f32) * std::f32::consts::FRAC_PI_2;
            let cx = coupler_r * a.cos();
            let cy = coupler_r * a.sin();
            floor_cad_holes.push(HoleFeature2D::plain(
                cx as f64,
                cy as f64,
                coupler_bolt_r as f64,
                14,
                format!("Rotor Coupler {}", cots.coupler_screw.label),
                "H13",
            ));
            let s_bolt = solid_socket_bolt(
                cx,
                cy,
                head_r,
                floor_z0 - cots.coupler_screw.head_height_mm.min(1.8),
                floor_z0 - 0.02,
                false,
                14,
            );
            let s_shank = solid_cylinder(cx, cy, shank_r, floor_z0 - 0.04, shank_z1, 12);
            coupler_bolts_mesh.append_translated(&s_bolt, [0.0, 0.0, 0.0]);
            coupler_bolts_mesh.append_translated(&s_shank, [0.0, 0.0, 0.0]);
        }
        // 2x DIN 6325 shear dowel pins linking RotorBell <-> Sun/Cam drive hub strictly below z_gear_bot
        let d_pin_z1 = (floor_z0 + 0.2 + cots.coupler_shear_pin_length_mm)
            .min(env.z_gear_bot - 0.15)
            .max(floor_z1 + 0.15);
        for k in 0..2 {
            let a = std::f32::consts::FRAC_PI_4 + (k as f32) * std::f32::consts::PI;
            let px = coupler_r * a.cos();
            let py = coupler_r * a.sin();
            floor_cad_holes.push(HoleFeature2D::plain(
                px as f64,
                py as f64,
                coupler_pin_r as f64,
                12,
                "Rotor Coupler Shear Pin",
                "H7",
            ));
            let d_pin = solid_cylinder(px, py, coupler_pin_r, floor_z0 + 0.2, d_pin_z1, 12);
            coupler_bolts_mesh.append_translated(&d_pin, [0.0, 0.0, 0.0]);
        }
    }
    if has_vents {
        for k in 0..6 {
            let a = (k as f32) * std::f32::consts::TAU / 6.0;
            floor_cad_holes.push(HoleFeature2D::plain(
                (vent_r * a.cos()) as f64,
                (vent_r * a.sin()) as f64,
                vent_hole_r as f64,
                16,
                "Cooling & Balance Vent",
                "Clearance",
            ));
        }
    }

    // Single closed CCW RZ profile for RotorBell (top drive plate + outer magnet cup + integral hollow steel shaft w/ DIN 471 groove)
    let bell_wall_h = z_motor_top - z_motor_bot;
    let (enc_d, enc_t) = if design.manufacturing.engineering_mode
        == crate::design::EngineeringMode::CotsSnapped
    {
        (
            cots.encoder_magnet.diameter_mm,
            cots.encoder_magnet.thickness_mm,
        )
    } else {
        (
            design.manufacturing.encoder_magnet_dia_mm,
            design.manufacturing.encoder_magnet_thickness_mm,
        )
    };
    let enc_pkt_r = (0.5 * enc_d + 0.12)
        .clamp(hub_ir + 0.15, (shaft_brg_r - 0.8).max(hub_ir + 0.15));
    let enc_pkt_depth = enc_t.clamp(0.8, 3.0).min(clip_w + 0.5);
    let has_enc_step = enc_pkt_r > hub_ir + 0.35 && enc_pkt_r < clip_gr_r - 0.4;
    let mut rotor_full_rz = Vec::new();
    if has_enc_step {
        rotor_full_rz.push((enc_pkt_r, shaft_z_tip));
    } else {
        rotor_full_rz.push((hub_ir, shaft_z_tip));
    }
    rotor_full_rz.extend_from_slice(&[
        (shaft_brg_r, shaft_z_tip),
        (shaft_brg_r, z_rear_brg_0 - clip_w),
        (clip_gr_r, z_rear_brg_0 - clip_w),
        (clip_gr_r, z_rear_brg_0),
        (shaft_brg_r, z_rear_brg_0),
        (shaft_brg_r, z_sh_step),
        (shaft_sh_r, z_sh_step),
        (shaft_sh_r, floor_z0),
        (bell_ir, floor_z0),
        (bell_ir, z_motor_bot + 0.35),
        (bell_ir + 0.35, z_motor_bot),
        (bell_or - 0.55, z_motor_bot),
        (bell_or, z_motor_bot + 0.55),
    ]);
    if bell_wall_h > 9.5 {
        for frac in [0.36_f32, 0.64] {
            let gz = z_motor_bot + bell_wall_h * frac;
            if gz - 0.7 > z_motor_bot + 0.8 && gz + 0.7 < floor_z0 - 0.6 {
                rotor_full_rz.extend_from_slice(&[
                    (bell_or, gz - 0.65),
                    (bell_or - 0.38, gz - 0.35),
                    (bell_or - 0.38, gz + 0.35),
                    (bell_or, gz + 0.65),
                ]);
            }
        }
    }
    rotor_full_rz.extend_from_slice(&[
        (bell_or, floor_z1 - 0.45),
        (bell_or - 0.45, floor_z1),
        (hub_ir, floor_z1),
    ]);
    if has_enc_step {
        rotor_full_rz.extend_from_slice(&[
            (hub_ir, shaft_z_tip + enc_pkt_depth),
            (enc_pkt_r, shaft_z_tip + enc_pkt_depth),
        ]);
    }

    // Split RotorBell strictly along the horizontal plane z = floor_z0 so drive plate, skirt, and
    // integral shaft stay 100% fused with ZERO radial air gap under print compensation!
    let floor_ext = ExtrudedCadPart {
        name: "RotorBell_DrivePlate".to_string(),
        z0_mm: floor_z0 as f64,
        z1_mm: floor_z1 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, bell_or as f64, 72, "CUT_OUTER"),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            hub_ir as f64,
            36,
            "BORE_H7_FINISH",
        )],
        circular_holes: floor_cad_holes.clone(),
    };
    // Match cooling grooves in skirt_only_rz and encoder pocket in shaft_only_rz for 100% STEP/STL/viewport parity
    let mut skirt_only_rz = vec![
        (bell_ir, z_motor_bot + 0.35),
        (bell_ir + 0.35, z_motor_bot),
        (bell_or - 0.55, z_motor_bot),
        (bell_or, z_motor_bot + 0.55),
    ];
    if bell_wall_h > 9.5 {
        for frac in [0.36_f32, 0.64] {
            let gz = z_motor_bot + bell_wall_h * frac;
            if gz - 0.7 > z_motor_bot + 0.8 && gz + 0.7 < floor_z0 - 0.6 {
                skirt_only_rz.extend_from_slice(&[
                    (bell_or, gz - 0.65),
                    (bell_or - 0.38, gz - 0.35),
                    (bell_or - 0.38, gz + 0.35),
                    (bell_or, gz + 0.65),
                ]);
            }
        }
    }
    skirt_only_rz.extend_from_slice(&[(bell_or, floor_z0), (bell_ir, floor_z0)]);

    let mut shaft_only_rz = Vec::new();
    if has_enc_step {
        shaft_only_rz.push((enc_pkt_r, shaft_z_tip));
    } else {
        shaft_only_rz.push((hub_ir, shaft_z_tip));
    }
    shaft_only_rz.extend_from_slice(&[
        (shaft_brg_r, shaft_z_tip),
        (shaft_brg_r, z_rear_brg_0 - clip_w),
        (clip_gr_r, z_rear_brg_0 - clip_w),
        (clip_gr_r, z_rear_brg_0),
        (shaft_brg_r, z_rear_brg_0),
        (shaft_brg_r, z_sh_step),
        (shaft_sh_r, z_sh_step),
        (shaft_sh_r, floor_z0),
        (hub_ir, floor_z0),
    ]);
    if has_enc_step {
        shaft_only_rz.extend_from_slice(&[
            (hub_ir, shaft_z_tip + enc_pkt_depth),
            (enc_pkt_r, shaft_z_tip + enc_pkt_depth),
        ]);
    }
    let axial_holes: Vec<AxialHoleSpec> = floor_cad_holes
        .iter()
        .map(|h_f| AxialHoleSpec {
            cx_mm: h_f.cx_mm,
            cy_mm: h_f.cy_mm,
            through_r_mm: h_f.radius_mm,
            z_bot_mm: floor_z0 as f64,
            z_top_mm: floor_z1 as f64,
            cb_r_mm: None,
            cb_depth_mm: None,
            cb_from_top: true,
            segments: h_f.segments,
            label: h_f.label.clone(),
            fit_class: h_f.fit_class,
        })
        .collect();

    let rotor_unified = UnifiedRevolvedPart {
        name: "RotorBell".to_string(),
        rz_profile_mm: rotor_full_rz
            .iter()
            .map(|&(r, z)| [r as f64, z as f64])
            .collect(),
        flange_segments_for_mesh: vec![floor_ext],
        mesh_only_revolutions: vec![
            RevolvedCadPart {
                name: "RotorBell_Skirt".to_string(),
                axis_xy_mm: [0.0, 0.0],
                rz_profile_mm: skirt_only_rz
                    .iter()
                    .map(|&(r, z)| [r as f64, z as f64])
                    .collect(),
                segments: 72,
            },
            RevolvedCadPart {
                name: "RotorBell_Shaft".to_string(),
                axis_xy_mm: [0.0, 0.0],
                rz_profile_mm: shaft_only_rz
                    .iter()
                    .map(|&(r, z)| [r as f64, z as f64])
                    .collect(),
                segments: 44,
            },
        ],
        extra_extrusions: Vec::new(),
        holes: axial_holes,
        bosses: Vec::new(),
        segments: 72,
    };

    // Always keep full 360-deg RotorBell & Balance Collar geometry so the spinning rotor bell moves
    // seamlessly through the GPU static world-space cutaway window in cutaway view.
    let _ = cutaway;
    let rotor_mesh = rotor_unified.to_tri_mesh(0.0, 0.0);

    let rotor_cad = if include_cad_specs {
        Some(PartCadSpec::unified(rotor_unified, Vec::new()))
    } else {
        None
    };

    // Thin precision stainless/silver magnet-retaining balance ring recessed at -Z bell rim
    let collar_rz = [
        (bell_ir + 0.10, z_motor_bot + 0.12),
        (bell_or - 0.55, z_motor_bot + 0.12),
        (bell_or - 0.55, z_motor_bot + 0.50),
        (bell_ir + 0.30, z_motor_bot + 0.50),
    ];
    let collar_mesh = revolve_profile_rz(&collar_rz, 72, 360.0);

    // Sintered N52SH Block Magnets (standard commodity sizes) or Breadloaf Arcs
    let poles = (m.pole_pairs.clamp(6, 24) * 2) as usize;
    let pole_arc_deg = (360.0 / poles as f32) * 0.78;
    let z_mag_bot = (z_motor_bot + 1.0).min(floor_z0 - 1.5);
    let z_mag_top = (floor_z0 - 0.25).max(z_mag_bot + 1.8);
    let use_blocks = design.manufacturing.use_standard_block_magnets
        && !design.manufacturing.motor_source.is_frameless_kit();
    let pole_proto = if use_blocks {
        let pole_pitch_mm = std::f32::consts::TAU * mag_ir / poles as f32;
        let blk_w = cots
            .rotor_block_magnet
            .width_mm
            .min(pole_pitch_mm * 0.88)
            .max(1.8);
        let mag_ro = (mag_ir + cots.rotor_block_magnet.thickness_mm)
            .min(bell_ir - 0.05)
            .max(mag_ir + 0.6);
        let avail_len = (z_mag_top - z_mag_bot).max(1.8);
        let blk_len = cots.rotor_block_magnet.length_mm.min(avail_len).max(1.8);
        let z_mid = 0.5 * (z_mag_bot + z_mag_top);
        chamfered_block_magnet_proto(
            mag_ir,
            mag_ro,
            blk_w,
            z_mid - 0.5 * blk_len,
            z_mid + 0.5 * blk_len,
        )
    } else {
        chamfered_magnet_proto(mag_ir, bell_ir - 0.06, z_mag_bot, z_mag_top, pole_arc_deg)
    };
    let mut north_poles = TriMesh::empty();
    let mut south_poles = TriMesh::empty();
    // Keep entire 360-deg N52SH magnet array visible even inside the cutaway opening so rotating pole motion is unobstructed
    for p_idx in 0..poles {
        let ang_deg = 360.0 * (p_idx as f32) / (poles as f32);
        let mut seg = pole_proto.clone();
        rotate_mesh_z(&mut seg, ang_deg.to_radians());
        if p_idx % 2 == 0 {
            north_poles.append_translated(&seg, [0.0, 0.0, 0.0]);
        } else {
            south_poles.append_translated(&seg, [0.0, 0.0, 0.0]);
        }
    }

    let stator_pbr = ([0.32, 0.35, 0.38, 1.0], 0.72, 0.38);
    let insulator_pbr = ([0.18, 0.42, 0.28, 1.0], 0.06, 0.62);
    let copper_pbr = ([0.96, 0.40, 0.16, 1.0], 0.84, 0.26);
    let rotor_pbr = ([0.20, 0.22, 0.25, 1.0], 0.80, 0.30);
    let collar_pbr = ([0.76, 0.78, 0.82, 1.0], 0.90, 0.22);
    let north_pbr = ([0.19, 0.45, 0.78, 1.0], 0.62, 0.25);
    let south_pbr = ([0.78, 0.26, 0.24, 1.0], 0.62, 0.25);

    let is_frameless = design.manufacturing.motor_source.is_frameless_kit();
    let rotor_fab_note = if is_frameless {
        "CNC Adapter Hub (Bridges Frameless Rotor)"
    } else if design.manufacturing.fabrication_process.is_printed() {
        "CNC Turn Al 7075 / 3D Print Bell"
    } else {
        "CNC Lathe + 3-Axis Mill (7075-T6)"
    };

    MotorBuildOutput {
        stator_part: GeneratedPart {
            role: PartRole::StatorCore,
            name: PartRole::StatorCore.display_name_for(design).to_string(),
            mesh: stator_mesh,
            pbr: stator_pbr,
            hex_color: "#525961".to_string(),
            printable_for_stl: false,
            fab_note: if is_frameless {
                "COTS Frameless Stator (Buy Kit)"
            } else {
                "0.2 mm Silicon Steel Lamination DXF"
            },
            cad_spec: stator_cad,
            submeshes: vec![SubMesh::new(
                "Epoxy Slot Bobbins",
                insulator_mesh,
                insulator_pbr,
                "#2E6B47",
            )],
        },
        windings_part: GeneratedPart {
            role: PartRole::CopperWindings,
            name: PartRole::CopperWindings
                .display_name_for(design)
                .to_string(),
            mesh: phase_u,
            pbr: copper_pbr,
            hex_color: "#F56629".to_string(),
            printable_for_stl: false,
            fab_note: "Hand/Shop Winding (Excluded from Custom Fab)",
            cad_spec: None,
            submeshes: vec![
                SubMesh::new("Phase V", phase_v, copper_pbr, "#F56629"),
                SubMesh::new("Phase W", phase_w, copper_pbr, "#F56629"),
            ],
        },
        rotor_part: GeneratedPart {
            role: PartRole::RotorBell,
            name: "Rotor Bell".to_string(),
            mesh: rotor_mesh,
            pbr: rotor_pbr,
            hex_color: "#333840".to_string(),
            printable_for_stl: true,
            fab_note: rotor_fab_note,
            cad_spec: rotor_cad,
            submeshes: vec![SubMesh {
                label: "Balance Retaining Collar".to_string(),
                mesh: collar_mesh,
                pbr: collar_pbr,
                hex_color: "#C2C7D1".to_string(),
                cad_spec: None,
                attach_role: None,
                orbit_index: None,
                xray_shell: true,
            }],
        },
        magnets_part: GeneratedPart {
            role: PartRole::MagnetPoles,
            name: "Magnet Poles".to_string(),
            mesh: north_poles,
            pbr: north_pbr,
            hex_color: "#3073C7".to_string(),
            printable_for_stl: false,
            fab_note: "COTS N52SH Arc / Breadloaf Magnets",
            cad_spec: None,
            submeshes: vec![SubMesh::new(
                "South Poles",
                south_poles,
                south_pbr,
                "#C7423D",
            )],
        },
        coupler_bolts_mesh,
        z_motor_bot,
        z_motor_top,
    }
}

/// Build octagonal copper wire bundle cross-section with half-radial `ht` and half-width `hw`.
fn wire_bundle_section(ht: f32, hw: f32) -> [(f32, f32); 8] {
    [
        (-ht, -hw * 0.68),
        (-ht * 0.68, -hw),
        (ht * 0.68, -hw),
        (ht, -hw * 0.68),
        (ht, hw * 0.68),
        (ht * 0.68, hw),
        (-ht * 0.68, hw),
        (-ht, hw * 0.68),
    ]
}

fn build_slotted_concentrated(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    stator_z0: f32,
    stator_z1: f32,
    ovh: f32,
) -> (TriMesh, TriMesh, (TriMesh, TriMesh, TriMesh)) {
    let leg_frac = 0.17;
    let r_tip_full = 0.5 * stator_od_mm;
    let (stator_legs, r_root, _) = stator_star_legs_profile(
        stator_od_mm,
        stator_id_mm,
        slot_count,
        leg_frac,
        Some(r_tip_full - 0.12),
    );
    let stator_inner = circle_contour(0.5 * stator_id_mm.max(8.0), 48);
    let mut stator_mesh =
        extrude_annular_contour(&stator_legs, &stator_inner, stator_z0, stator_z1, 0.0, 1);

    let r_shoe_in = (r_tip_full - 1.05).max(r_root + 1.4);
    append_pole_shoes(
        &mut stator_mesh,
        r_shoe_in,
        r_tip_full,
        stator_z0,
        stator_z1,
        slot_count,
        0.72,
    );

    // Epoxy insulating end-bobbins & slot-liner collar hugging stator yoke + tooth necks
    let r_id = 0.5 * stator_id_mm.max(8.0);
    let mut insulator_mesh = TriMesh::empty();
    let bob_bot = [
        (r_id + 0.1, stator_z0 - 0.55),
        (r_root + 0.25, stator_z0 - 0.55),
        (r_root + 0.25, stator_z0 + 0.04),
        (r_id + 0.1, stator_z0 + 0.04),
    ];
    let bob_top = [
        (r_id + 0.1, stator_z1 - 0.04),
        (r_root + 0.25, stator_z1 - 0.04),
        (r_root + 0.25, stator_z1 + 0.55),
        (r_id + 0.1, stator_z1 + 0.55),
    ];
    insulator_mesh.append_translated(&revolve_profile_rz(&bob_bot, 48, 360.0), [0.0, 0.0, 0.0]);
    insulator_mesh.append_translated(&revolve_profile_rz(&bob_top, 48, 360.0), [0.0, 0.0, 0.0]);

    let slots = slot_count.clamp(6, 72) as usize;
    let pitch_rad = std::f32::consts::TAU / slots as f32;
    let tooth_arc_deg = (360.0 / slots as f32) * 0.44;
    let cheek_bot = [
        (r_root + 0.1, stator_z0 - 0.58),
        (r_shoe_in - 0.15, stator_z0 - 0.58),
        (r_shoe_in - 0.15, stator_z0 + 0.04),
        (r_root + 0.1, stator_z0 + 0.04),
    ];
    let cheek_top = [
        (r_root + 0.1, stator_z1 - 0.04),
        (r_shoe_in - 0.15, stator_z1 - 0.04),
        (r_shoe_in - 0.15, stator_z1 + 0.58),
        (r_root + 0.1, stator_z1 + 0.58),
    ];
    let proto_cb = sweep_profile_arc_rz(&cheek_bot, tooth_arc_deg, 2);
    let proto_ct = sweep_profile_arc_rz(&cheek_top, tooth_arc_deg, 2);
    let c_half = -0.5 * tooth_arc_deg.to_radians();
    for s_idx in 0..slots {
        let ang = s_idx as f32 * pitch_rad + c_half;
        let mut cb = proto_cb.clone();
        let mut ct = proto_ct.clone();
        rotate_mesh_z(&mut cb, ang);
        rotate_mesh_z(&mut ct, ang);
        insulator_mesh.append_translated(&cb, [0.0, 0.0, 0.0]);
        insulator_mesh.append_translated(&ct, [0.0, 0.0, 0.0]);
    }

    // Closed 3D double-layer copper coils wrapping completely around each tooth neck & slot flanks
    let r_wind_in = (r_root + 0.55).min(r_shoe_in - 0.9);
    let r_wind_out = (r_shoe_in - 0.45).max(r_wind_in + 0.5);
    let rad_span = (r_wind_out - r_wind_in).max(0.5);
    let side_ang = pitch_rad * (leg_frac + 0.105);
    let hw = (0.5 * r_wind_in * pitch_rad * 0.25).clamp(0.28, 1.05);
    let ht = (rad_span * 0.24).clamp(0.28, 0.95);
    let sect = wire_bundle_section(ht, hw);
    let arch_ovh = (ovh - hw * 1.15).max(0.35);

    let mut base_coil = TriMesh::empty();
    for &layer_r in &[r_wind_in + 0.25 * rad_span, r_wind_in + 0.72 * rad_span] {
        let mut stations = Vec::with_capacity(14);
        let a_left = -side_ang;
        let a_right = side_ang;
        // Left flank rising inside slot
        for &z in &[
            stator_z0 + 0.1,
            0.5 * (stator_z0 + stator_z1),
            stator_z1 - 0.1,
        ] {
            stations.push((
                Vec3::new(layer_r * a_left.cos(), layer_r * a_left.sin(), z),
                Vec3::new(a_left.cos(), a_left.sin(), 0.0),
            ));
        }
        // Top end-turn arch over tooth bobbin
        for &t in &[0.25_f32, 0.5, 0.75] {
            let a = a_left + t * (a_right - a_left);
            let z = stator_z1 + arch_ovh * (std::f32::consts::PI * t).sin();
            stations.push((
                Vec3::new(layer_r * a.cos(), layer_r * a.sin(), z),
                Vec3::new(a.cos(), a.sin(), 0.25),
            ));
        }
        // Right flank descending inside adjacent slot
        for &z in &[
            stator_z1 - 0.1,
            0.5 * (stator_z0 + stator_z1),
            stator_z0 + 0.1,
        ] {
            stations.push((
                Vec3::new(layer_r * a_right.cos(), layer_r * a_right.sin(), z),
                Vec3::new(a_right.cos(), a_right.sin(), 0.0),
            ));
        }
        // Bottom end-turn arch under tooth bobbin
        for &t in &[0.25_f32, 0.5, 0.75] {
            let a = a_right - t * (a_right - a_left);
            let z = stator_z0 - arch_ovh * (std::f32::consts::PI * t).sin();
            stations.push((
                Vec3::new(layer_r * a.cos(), layer_r * a.sin(), z),
                Vec3::new(a.cos(), a.sin(), -0.25),
            ));
        }
        base_coil.append_translated(&sweep_closed_coil_loop(&stations, &sect), [0.0, 0.0, 0.0]);
    }

    let mut phase_u = TriMesh::empty();
    let mut phase_v = TriMesh::empty();
    let mut phase_w = TriMesh::empty();
    for s_idx in 0..slots {
        let mut c = base_coil.clone();
        rotate_mesh_z(&mut c, (s_idx as f32) * pitch_rad);
        let dst = match s_idx % 3 {
            0 => &mut phase_u,
            1 => &mut phase_v,
            _ => &mut phase_w,
        };
        dst.append_translated(&c, [0.0, 0.0, 0.0]);
    }

    (stator_mesh, insulator_mesh, (phase_u, phase_v, phase_w))
}

#[allow(clippy::too_many_arguments)]
fn build_distributed_wound(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    coil_pitch_slots: u32,
    overhang_mm: f32,
    layers: u32,
    stator_z0: f32,
    stator_z1: f32,
) -> (TriMesh, TriMesh, (TriMesh, TriMesh, TriMesh)) {
    let r_tip_full = 0.5 * stator_od_mm;
    let (stator_legs, r_root, _) = stator_star_legs_profile(
        stator_od_mm,
        stator_id_mm,
        slot_count,
        0.14,
        Some(r_tip_full - 0.12),
    );
    let stator_inner = circle_contour(0.5 * stator_id_mm.max(8.0), 48);
    let mut stator_mesh =
        extrude_annular_contour(&stator_legs, &stator_inner, stator_z0, stator_z1, 0.0, 1);
    let r_shoe_in = (r_tip_full - 0.95).max(r_root + 1.4);
    append_pole_shoes(
        &mut stator_mesh,
        r_shoe_in,
        r_tip_full,
        stator_z0,
        stator_z1,
        slot_count,
        0.64,
    );

    // Insulating slot liner end rings & slot wedges framing overlapping distributed coils
    let r_id = 0.5 * stator_id_mm.max(8.0);
    let mut insulator_mesh = TriMesh::empty();
    let liner_bot = [
        (r_id + 0.1, stator_z0 - 0.45),
        (r_root + 0.35, stator_z0 - 0.45),
        (r_root + 0.35, stator_z0 + 0.04),
        (r_id + 0.1, stator_z0 + 0.04),
    ];
    let liner_top = [
        (r_id + 0.1, stator_z1 - 0.04),
        (r_root + 0.35, stator_z1 - 0.04),
        (r_root + 0.35, stator_z1 + 0.45),
        (r_id + 0.1, stator_z1 + 0.45),
    ];
    insulator_mesh.append_translated(&revolve_profile_rz(&liner_bot, 48, 360.0), [0.0, 0.0, 0.0]);
    insulator_mesh.append_translated(&revolve_profile_rz(&liner_top, 48, 360.0), [0.0, 0.0, 0.0]);

    let slots = slot_count.clamp(6, 72) as usize;
    let pitch_slots = (coil_pitch_slots as usize).clamp(2, (slots / 2).max(2));
    let pitch_rad = std::f32::consts::TAU / slots as f32;
    let span_rad = (pitch_slots as f32) * pitch_rad;
    let r_tip = r_shoe_in - 0.4;
    let r_slot_mid = 0.5 * (r_root + 0.4 + r_tip);

    let hw = (r_slot_mid * pitch_rad * 0.22).clamp(0.42, 1.30);
    let ht = ((r_tip - r_root) * 0.26).clamp(0.42, 1.20);
    let sect = wire_bundle_section(ht, hw);

    let mut phase_u = TriMesh::empty();
    let mut phase_v = TriMesh::empty();
    let mut phase_w = TriMesh::empty();
    let ovh = overhang_mm.clamp(2.0, 9.0);
    let two_layer = layers >= 2;

    for s_idx in 0..slots {
        let a_start = (s_idx as f32 + 0.5) * pitch_rad;
        let a_end = a_start + span_rad;
        let layer_idx = if two_layer { s_idx % 2 } else { 0 };
        let r_leg = if layer_idx == 0 {
            r_slot_mid - 0.42
        } else {
            r_slot_mid + 0.42
        };
        let ovh_l = if layer_idx == 0 { ovh * 0.78 } else { ovh };
        let arch_ovh = (ovh_l - hw * 1.15).max(0.35);

        let mut stations = Vec::with_capacity(16);
        let arc_steps = 5usize;
        for &z in &[
            stator_z0 + 0.2,
            0.5 * (stator_z0 + stator_z1),
            stator_z1 - 0.2,
        ] {
            stations.push((
                Vec3::new(r_leg * a_start.cos(), r_leg * a_start.sin(), z),
                Vec3::new(a_start.cos(), a_start.sin(), 0.0),
            ));
        }
        for step in 1..=arc_steps {
            let t = step as f32 / (arc_steps + 1) as f32;
            let a = a_start + t * (a_end - a_start);
            let s_arch = (std::f32::consts::PI * t).sin();
            let z = stator_z1 + arch_ovh * s_arch;
            let r = (r_leg + 0.30 * s_arch * (if layer_idx == 1 { 0.8 } else { -0.4 }))
                .min(r_tip_full - ht - 0.15);
            stations.push((
                Vec3::new(r * a.cos(), r * a.sin(), z),
                Vec3::new(a.cos(), a.sin(), 0.25),
            ));
        }
        for &z in &[
            stator_z1 - 0.2,
            0.5 * (stator_z0 + stator_z1),
            stator_z0 + 0.2,
        ] {
            stations.push((
                Vec3::new(r_leg * a_end.cos(), r_leg * a_end.sin(), z),
                Vec3::new(a_end.cos(), a_end.sin(), 0.0),
            ));
        }
        for step in 1..=arc_steps {
            let t = step as f32 / (arc_steps + 1) as f32;
            let a = a_end - t * (a_end - a_start);
            let s_arch = (std::f32::consts::PI * t).sin();
            let z = stator_z0 - arch_ovh * s_arch;
            let r = (r_leg + 0.30 * s_arch * (if layer_idx == 1 { 0.8 } else { -0.4 }))
                .min(r_tip_full - ht - 0.15);
            stations.push((
                Vec3::new(r * a.cos(), r * a.sin(), z),
                Vec3::new(a.cos(), a.sin(), -0.25),
            ));
        }

        let coil = sweep_closed_coil_loop(&stations, &sect);
        let dst = match s_idx % 3 {
            0 => &mut phase_u,
            1 => &mut phase_v,
            _ => &mut phase_w,
        };
        dst.append_translated(&coil, [0.0, 0.0, 0.0]);
    }

    (stator_mesh, insulator_mesh, (phase_u, phase_v, phase_w))
}

fn build_toroidal_wound(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    yoke_thickness_mm: f32,
    radial_build_mm: f32,
    stator_z0: f32,
    stator_z1: f32,
) -> (TriMesh, TriMesh, (TriMesh, TriMesh, TriMesh)) {
    let r_out_lim = 0.5 * stator_od_mm;
    let r_in_lim = 0.5 * stator_id_mm.max(8.0);
    let rad_span = (r_out_lim - r_in_lim).max(4.0);
    let build = radial_build_mm.min(rad_span * 0.28).clamp(1.0, 4.0);
    let r_yoke_mid = 0.5 * (r_out_lim + r_in_lim);
    let yoke_half = (0.5 * yoke_thickness_mm)
        .min(0.5 * (rad_span - 2.0 * build))
        .max(1.2);
    let r_yoke_in = (r_yoke_mid - yoke_half).max(r_in_lim + 0.3);
    let r_yoke_out = (r_yoke_mid + yoke_half).min(r_out_lim - 0.3);

    let stator_mesh = chamfered_lamination_ring(r_yoke_in, r_yoke_out, stator_z0, stator_z1);

    // Insulated bobbin sleeve with top & bottom winding-retention flanges around the toroidal core
    let fl_ext = 0.45_f32.min(build * 0.35);
    let ins_rz = [
        (r_yoke_in - 0.25, stator_z0 - 0.28),
        (r_yoke_out + fl_ext, stator_z0 - 0.28),
        (r_yoke_out + fl_ext, stator_z0 + 0.04),
        (r_yoke_in - 0.25, stator_z0 + 0.04),
    ];
    let ins_top_rz = [
        (r_yoke_in - 0.25, stator_z1 - 0.04),
        (r_yoke_out + fl_ext, stator_z1 - 0.04),
        (r_yoke_out + fl_ext, stator_z1 + 0.28),
        (r_yoke_in - 0.25, stator_z1 + 0.28),
    ];
    let mut insulator_mesh = revolve_profile_rz(&ins_rz, 64, 360.0);
    insulator_mesh.append_translated(&revolve_profile_rz(&ins_top_rz, 64, 360.0), [0.0, 0.0, 0.0]);

    let slots = slot_count.clamp(6, 60) as usize;
    let pitch_rad = std::f32::consts::TAU / slots as f32;
    let r_coil_mid = 0.5 * (r_yoke_in + r_yoke_out);
    let z_coil_mid = 0.5 * (stator_z0 + stator_z1);

    let half_wire_rad = (0.42 * build).clamp(0.42, 1.25);
    let half_wire_tan = (r_yoke_in * pitch_rad * 0.34).clamp(0.55, 1.75);
    let sect = wire_bundle_section(half_wire_rad, half_wire_tan);

    let z_ax_excursion = (build - half_wire_rad - 0.1).max(0.2);
    let r_lo = (r_yoke_in - half_wire_rad - 0.18).max(r_in_lim - build * 0.5);
    let r_hi = (r_yoke_out + half_wire_rad + 0.18).min(r_out_lim - 0.08);
    let z_lo = stator_z0 - z_ax_excursion;
    let z_hi = stator_z1 + z_ax_excursion;
    let corner_r = (0.35 * (r_hi - r_lo)).clamp(0.5, 1.4);

    let rz_loop = [
        (r_hi, z_lo + corner_r),
        (r_hi, z_coil_mid),
        (r_hi, z_hi - corner_r),
        (r_hi - corner_r, z_hi),
        (r_coil_mid, z_hi),
        (r_lo + corner_r, z_hi),
        (r_lo, z_hi - corner_r),
        (r_lo, z_coil_mid),
        (r_lo, z_lo + corner_r),
        (r_lo + corner_r, z_lo),
        (r_coil_mid, z_lo),
        (r_hi - corner_r, z_lo),
    ];

    let base_stations: Vec<(Vec3, Vec3)> = rz_loop
        .iter()
        .map(|&(r, z)| {
            let p = Vec3::new(r, 0.0, z);
            let n_ref = (Vec3::new(r - r_coil_mid, 0.0, z - z_coil_mid)).normalize_or(Vec3::X);
            (p, n_ref)
        })
        .collect();
    let base_coil = sweep_closed_coil_loop(&base_stations, &sect);

    let mut phase_u = TriMesh::empty();
    let mut phase_v = TriMesh::empty();
    let mut phase_w = TriMesh::empty();
    for s_idx in 0..slots {
        let ang_rad = (s_idx as f32) * pitch_rad;
        let mut c = base_coil.clone();
        rotate_mesh_z(&mut c, ang_rad);
        let dst = match s_idx % 3 {
            0 => &mut phase_u,
            1 => &mut phase_v,
            _ => &mut phase_w,
        };
        dst.append_translated(&c, [0.0, 0.0, 0.0]);
    }

    (stator_mesh, insulator_mesh, (phase_u, phase_v, phase_w))
}

fn build_slotless_wound(
    stator_od_mm: f32,
    stator_id_mm: f32,
    slot_count: u32,
    winding_thickness_mm: f32,
    overhang_mm: f32,
    stator_z0: f32,
    stator_z1: f32,
) -> (TriMesh, TriMesh, (TriMesh, TriMesh, TriMesh)) {
    let r_out_lim = 0.5 * stator_od_mm;
    let r_in_lim = 0.5 * stator_id_mm.max(8.0);
    let w_thick = winding_thickness_mm
        .min((r_out_lim - r_in_lim) - 1.8)
        .clamp(1.2, 5.0);
    let r_iron_out = (r_out_lim - w_thick).max(r_in_lim + 1.5);
    let stator_mesh = chamfered_lamination_ring(r_in_lim, r_iron_out, stator_z0, stator_z1);

    // Fiberglass/epoxy end potting retaining rings clamping the self-supporting airgap basket winding
    let r_ring_out = (r_iron_out + w_thick * 0.45).min(r_out_lim - 0.15);
    let pot_bot = [
        (r_in_lim + 0.15, stator_z0 - 0.50),
        (r_ring_out, stator_z0 - 0.50),
        (r_ring_out, stator_z0 + 0.05),
        (r_in_lim + 0.15, stator_z0 + 0.05),
    ];
    let pot_top = [
        (r_in_lim + 0.15, stator_z1 - 0.05),
        (r_ring_out, stator_z1 - 0.05),
        (r_ring_out, stator_z1 + 0.50),
        (r_in_lim + 0.15, stator_z1 + 0.50),
    ];
    let mut insulator_mesh = revolve_profile_rz(&pot_bot, 64, 360.0);
    insulator_mesh.append_translated(&revolve_profile_rz(&pot_top, 64, 360.0), [0.0, 0.0, 0.0]);

    // Dual-layer dense interleaved diamond airgap copper basket inside [r_iron_out .. r_out_lim]
    let coils = (slot_count.clamp(12, 54) / 3) * 3;
    let pitch_rad = std::f32::consts::TAU / coils as f32;
    let skew_span = pitch_rad * 2.2;
    let r_wind = 0.5 * (r_iron_out + r_out_lim);
    let ovh = overhang_mm.clamp(1.6, 8.0);
    let ht = (w_thick * 0.30).clamp(0.36, 1.15);
    let hw = (r_wind * pitch_rad * 0.30).clamp(0.50, 1.45);
    let sect = wire_bundle_section(ht, hw);

    let z_mid = 0.5 * (stator_z0 + stator_z1);
    let arch_ovh = (ovh - hw * 1.15).max(0.35);
    let z_top = stator_z1 + arch_ovh;
    let z_bot = stator_z0 - arch_ovh;

    let mut base_pts = Vec::with_capacity(12);
    let segs_per_edge = 3usize;
    let corners = [
        (0.0, z_bot),
        (skew_span, z_mid),
        (0.0, z_top),
        (-skew_span, z_mid),
    ];
    for c_i in 0..4 {
        let (a0, cz0) = corners[c_i];
        let (a1, cz1) = corners[(c_i + 1) % 4];
        for s in 0..segs_per_edge {
            let t = s as f32 / segs_per_edge as f32;
            let a = a0 + (a1 - a0) * t;
            let z = cz0 + (cz1 - cz0) * t;
            let r = (r_wind + 0.14 * (std::f32::consts::PI * (c_i as f32 + t)).sin())
                .min(r_out_lim - ht - 0.12);
            base_pts.push((
                Vec3::new(r * a.cos(), r * a.sin(), z),
                Vec3::new(a.cos(), a.sin(), 0.0),
            ));
        }
    }
    let base_coil = sweep_closed_coil_loop(&base_pts, &sect);

    let mut phase_u = TriMesh::empty();
    let mut phase_v = TriMesh::empty();
    let mut phase_w = TriMesh::empty();
    for s_idx in 0..(coils as usize) {
        let ang_rad = (s_idx as f32) * pitch_rad;
        let mut c = base_coil.clone();
        rotate_mesh_z(&mut c, ang_rad);
        let dst = match s_idx % 3 {
            0 => &mut phase_u,
            1 => &mut phase_v,
            _ => &mut phase_w,
        };
        dst.append_translated(&c, [0.0, 0.0, 0.0]);
    }

    (stator_mesh, insulator_mesh, (phase_u, phase_v, phase_w))
}
