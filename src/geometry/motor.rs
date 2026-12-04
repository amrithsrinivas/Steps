use glam::{Vec2, Vec3};

use crate::design::{ActuatorDesign, DerivedDimensions, StatorTopology};

use super::extrude::{
    circle_contour, extrude_annular_contour, revolve_profile_rz, sweep_closed_coil_loop,
    sweep_profile_arc_rz,
};
use super::parts::{GeneratedPart, PartRole, SubMesh, rotate_mesh_z};
use super::tri_mesh::TriMesh;

pub struct MotorBuildOutput {
    pub stator_part: GeneratedPart,
    pub windings_part: GeneratedPart,
    pub rotor_part: GeneratedPart,
    pub magnets_part: GeneratedPart,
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

pub fn build_single_magnet_pole(design: &ActuatorDesign) -> (TriMesh, f32) {
    let m = &design.motor;
    let h = &design.housing;
    let z_motor_top = -h.axial_clearance_mm;
    let z_motor_bot = z_motor_top - m.rotor_bell_height_mm();
    let bell_or = 0.5 * (m.stator_od_mm + 10.0);
    let bell_ir = (bell_or - 2.2).max(0.5 * m.stator_od_mm + 2.4);
    let mag_ir = (0.5 * m.stator_od_mm + 0.6).max(4.0);
    let poles = (m.pole_pairs.clamp(6, 24) * 2) as usize;
    let pole_arc_deg = (360.0 / poles as f32) * 0.78;
    let proto = chamfered_magnet_proto(
        mag_ir,
        bell_ir - 0.06,
        z_motor_bot + 2.55,
        z_motor_top - 0.55,
        pole_arc_deg,
    );
    (proto, pole_arc_deg)
}

fn chamfered_lamination_ring(r_in: f32, r_out: f32, z0: f32, z1: f32) -> TriMesh {
    let ch = 0.25_f32.min((r_out - r_in) * 0.15).min((z1 - z0) * 0.15);
    let prof = [
        (r_in + ch, z0),
        (r_out - ch, z0),
        (r_out, z0 + ch),
        (r_out, z1 - ch),
        (r_out - ch, z1),
        (r_in + ch, z1),
        (r_in, z1 - ch),
        (r_in, z0 + ch),
    ];
    revolve_profile_rz(&prof, 64, 360.0)
}

/// Build the BLDC stator lamination core (+ insulating bobbin SubMesh), multi-layer copper windings,
/// CNC-turned rotor bell (+ retaining trim ring), and breadloaf NdFeB magnet array.
pub fn build_motor_subassembly(
    design: &ActuatorDesign,
    dims: &DerivedDimensions,
    cutaway: bool,
    arc_deg: f32,
) -> MotorBuildOutput {
    let m = &design.motor;
    let h = &design.housing;

    let z_motor_top = -h.axial_clearance_mm;
    let rotor_height = m.rotor_bell_height_mm();
    let z_motor_bot = z_motor_top - rotor_height;

    let ovh = m.stator_topology.axial_overhang_mm();
    let stator_z0 = z_motor_bot + 3.2 + ovh;
    let stator_z1 = stator_z0 + m.stator_height_mm.max(4.0);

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

    // CNC Outrunner Rotor Bell (machined cooling ribs, floor weight pocket, magnet retention shoulder)
    let bell_or = 0.5 * dims.rotor_bell_od_mm;
    let bell_ir = (bell_or - 2.2).max(0.5 * m.stator_od_mm + 2.4);
    let mag_ir = (0.5 * m.stator_od_mm + 0.6).max(4.0);
    let hub_ir = (0.5 * design.gearbox.input_bore_mm() + 2.5)
        .min(mag_ir - 2.0)
        .max(4.0);

    let mut rotor_rz = vec![
        (hub_ir, z_motor_bot),
        (hub_ir + 2.6, z_motor_bot),
    ];
    // Weight-relief floor pocket when radial width allows
    if mag_ir - hub_ir > 6.5 {
        rotor_rz.extend_from_slice(&[
            (hub_ir + 3.2, z_motor_bot + 0.75),
            (mag_ir - 1.5, z_motor_bot + 0.75),
            (mag_ir - 0.8, z_motor_bot),
        ]);
    }
    rotor_rz.extend_from_slice(&[
        (bell_or - 0.65, z_motor_bot),
        (bell_or, z_motor_bot + 0.65),
    ]);
    let bell_wall_h = z_motor_top - z_motor_bot;
    if bell_wall_h > 9.0 {
        for frac in [0.38_f32, 0.62] {
            let gz = z_motor_bot + bell_wall_h * frac;
            rotor_rz.extend_from_slice(&[
                (bell_or, gz - 0.65),
                (bell_or - 0.42, gz - 0.35),
                (bell_or - 0.42, gz + 0.35),
                (bell_or, gz + 0.65),
            ]);
        }
    }
    rotor_rz.extend_from_slice(&[
        (bell_or, z_motor_top - 0.45),
        (bell_or - 0.35, z_motor_top),
        (bell_ir + 0.45, z_motor_top),
        (bell_ir + 0.15, z_motor_top - 0.35),
        (bell_ir, z_motor_top - 0.48),
        (bell_ir, z_motor_bot + 2.4),
        (hub_ir, z_motor_bot + 2.4),
    ]);
    let rotor_mesh = revolve_profile_rz(&rotor_rz, 72, arc_deg);

    // Thin precision stainless/silver magnet-retaining balance ring recessed at bell rim
    let collar_rz = [
        (bell_ir + 0.12, z_motor_top - 0.46),
        (bell_or - 0.42, z_motor_top - 0.46),
        (bell_or - 0.42, z_motor_top - 0.04),
        (bell_or - 0.62, z_motor_top + 0.12),
        (bell_ir + 0.32, z_motor_top + 0.12),
        (bell_ir + 0.12, z_motor_top - 0.04),
    ];
    let collar_mesh = revolve_profile_rz(&collar_rz, 72, arc_deg);

    // Chamfered Breadloaf NdFeB Magnet Poles
    let poles = (m.pole_pairs.clamp(6, 24) * 2) as usize;
    let pole_arc_deg = (360.0 / poles as f32) * 0.78;
    let pole_proto = chamfered_magnet_proto(
        mag_ir,
        bell_ir - 0.06,
        z_motor_bot + 2.55,
        z_motor_top - 0.55,
        pole_arc_deg,
    );
    let mut north_poles = TriMesh::empty();
    let mut south_poles = TriMesh::empty();
    for p_idx in 0..poles {
        let ang_deg = 360.0 * (p_idx as f32) / (poles as f32);
        if cutaway && ang_deg + pole_arc_deg > arc_deg {
            continue;
        }
        let mut seg = pole_proto.clone();
        rotate_mesh_z(&mut seg, ang_deg.to_radians());
        if p_idx % 2 == 0 {
            north_poles.append_translated(&seg, [0.0, 0.0, 0.0]);
        } else {
            south_poles.append_translated(&seg, [0.0, 0.0, 0.0]);
        }
    }

    let stator_pbr = ([0.32, 0.35, 0.38, 1.0], 0.72, 0.38);
    let insulator_pbr = ([0.18, 0.42, 0.28, 1.0], 0.06, 0.62); // Glass-epoxy / Nomex stator insulator green
    let copper_pbr = ([0.96, 0.40, 0.16, 1.0], 0.84, 0.26);
    let rotor_pbr = ([0.20, 0.22, 0.25, 1.0], 0.80, 0.30);
    let collar_pbr = ([0.76, 0.78, 0.82, 1.0], 0.90, 0.22);
    let north_pbr = ([0.19, 0.45, 0.78, 1.0], 0.62, 0.25);
    let south_pbr = ([0.78, 0.26, 0.24, 1.0], 0.62, 0.25);

    MotorBuildOutput {
        stator_part: GeneratedPart {
            role: PartRole::StatorCore,
            name: PartRole::StatorCore.display_name_for(design).to_string(),
            mesh: stator_mesh,
            pbr: stator_pbr,
            hex_color: "#525961".to_string(),
            printable_for_stl: false,
            submeshes: vec![SubMesh {
                label: "Epoxy Slot Bobbins".to_string(),
                mesh: insulator_mesh,
                pbr: insulator_pbr,
                hex_color: "#2E6B47".to_string(),
            }],
        },
        windings_part: GeneratedPart {
            role: PartRole::CopperWindings,
            name: PartRole::CopperWindings.display_name_for(design).to_string(),
            mesh: phase_u,
            pbr: copper_pbr,
            hex_color: "#F56629".to_string(),
            printable_for_stl: false,
            submeshes: vec![
                SubMesh {
                    label: "Phase V".to_string(),
                    mesh: phase_v,
                    pbr: copper_pbr,
                    hex_color: "#F56629".to_string(),
                },
                SubMesh {
                    label: "Phase W".to_string(),
                    mesh: phase_w,
                    pbr: copper_pbr,
                    hex_color: "#F56629".to_string(),
                },
            ],
        },
        rotor_part: GeneratedPart {
            role: PartRole::RotorBell,
            name: "Rotor Bell".to_string(),
            mesh: rotor_mesh,
            pbr: rotor_pbr,
            hex_color: "#333840".to_string(),
            printable_for_stl: true,
            submeshes: vec![SubMesh {
                label: "Balance Retaining Collar".to_string(),
                mesh: collar_mesh,
                pbr: collar_pbr,
                hex_color: "#C2C7D1".to_string(),
            }],
        },
        magnets_part: GeneratedPart {
            role: PartRole::MagnetPoles,
            name: "Magnet Poles".to_string(),
            mesh: north_poles,
            pbr: north_pbr,
            hex_color: "#3073C7".to_string(),
            printable_for_stl: false,
            submeshes: vec![SubMesh {
                label: "South Poles".to_string(),
                mesh: south_poles,
                pbr: south_pbr,
                hex_color: "#C7423D".to_string(),
            }],
        },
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
    let (stator_legs, r_root, _) =
        stator_star_legs_profile(stator_od_mm, stator_id_mm, slot_count, leg_frac, Some(r_tip_full - 0.12));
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
        for &z in &[stator_z0 + 0.1, 0.5 * (stator_z0 + stator_z1), stator_z1 - 0.1] {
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
        for &z in &[stator_z1 - 0.1, 0.5 * (stator_z0 + stator_z1), stator_z0 + 0.1] {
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
    let (stator_legs, r_root, _) =
        stator_star_legs_profile(stator_od_mm, stator_id_mm, slot_count, 0.14, Some(r_tip_full - 0.12));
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
        for &z in &[stator_z0 + 0.2, 0.5 * (stator_z0 + stator_z1), stator_z1 - 0.2] {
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
        for &z in &[stator_z1 - 0.2, 0.5 * (stator_z0 + stator_z1), stator_z0 + 0.2] {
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
