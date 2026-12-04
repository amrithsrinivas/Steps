use glam::Vec2;

use crate::design::{ActuatorDesign, ResolvedCotsBom, validate_design};

use super::brep::{CadContour2D, DxfDrawingSpec, PartCadSpec};
use super::extrude::{
    circle_contour, extrude_multi_hole_region, revolved_solid_axis, sweep_profile_arc_rz,
};
use super::parts::{GeneratedPart, PartRole, SubMesh, rotate_mesh_z};
use super::tri_mesh::TriMesh;

pub fn stator_tower_outer_radius_mm(design: &ActuatorDesign, cots_rotor_brg_od_mm: f32) -> f32 {
    let m = &design.motor;
    let max_in = (0.5 * m.effective_inner_bore_mm() - 0.15).max(5.8);
    let min_brg = 0.5 * cots_rotor_brg_od_mm + 1.4;
    // Monotonic rear tower OD matches stator bore while preserving >= 9.2 mm annular radial PCB room
    max_in.max(min_brg)
}

/// Compute annular PCB layout `(pcb_or, pcb_ir, mount_r, mount_angles)` reusing resolved COTS hardware
/// (zero redundant `validate_design` calls).
pub fn pcb_mechanical_layout_with_cots(
    design: &ActuatorDesign,
    housing_inner_r: f32,
    cots: &ResolvedCotsBom,
) -> (f32, f32, f32, [f32; 3]) {
    let m = &design.motor;
    let pcb_or = (housing_inner_r - 1.5)
        .min(0.5 * m.stator_od_mm + 1.0)
        .max(18.0);
    let tower_or = stator_tower_outer_radius_mm(design, cots.rotor_bearing.od_mm);
    let pcb_ir = (tower_or + 0.55)
        .min((pcb_or - 9.2).max(6.2))
        .max(0.5 * cots.rotor_bearing.od_mm + 1.6);
    let mount_r = (pcb_or - 3.4).max(pcb_ir + 3.2).min(pcb_or - 2.4);
    let angles_rad = [
        24.0_f32.to_radians(),
        150.0_f32.to_radians(),
        328.0_f32.to_radians(),
    ];
    (pcb_or, pcb_ir, mount_r, angles_rad)
}

pub fn pcb_mechanical_layout(
    design: &ActuatorDesign,
    housing_inner_r: f32,
) -> (f32, f32, f32, [f32; 3]) {
    let rep = validate_design(design);
    pcb_mechanical_layout_with_cots(design, housing_inner_r, &rep.cots)
}

/// Build a closed, watertight chamfered-top IC / SMD body prism spanning `[0, height]`
/// centered at the origin in XY.
fn chamfered_prism_upright(wx: f32, dy: f32, height: f32, corner_ch: f32, top_ch: f32) -> TriMesh {
    let h = height.abs().max(0.06);
    let z_lo = 0.0_f32;
    let z_hi = h;
    let hx = 0.5 * wx.max(0.2);
    let hy = 0.5 * dy.max(0.2);
    let cc = corner_ch.min(hx * 0.35).min(hy * 0.35).max(0.02);
    let tc = top_ch.min(h * 0.35).min(hx * 0.25).min(hy * 0.25).max(0.02);
    let z_sh = z_hi - tc;

    let octagon_ring = |rx: f32, ry: f32, c: f32| -> [(f32, f32); 8] {
        [
            (rx - c, -ry),
            (rx, -ry + c),
            (rx, ry - c),
            (rx - c, ry),
            (-rx + c, ry),
            (-rx, ry - c),
            (-rx, -ry + c),
            (-rx + c, -ry),
        ]
    };

    let bot_pts = octagon_ring(hx, hy, cc);
    let mid_pts = octagon_ring(hx, hy, cc);
    let top_pts = octagon_ring(hx - tc, hy - tc, (cc * 0.75).max(0.015));

    let mut positions = Vec::with_capacity(26);
    for &(lx, ly) in &bot_pts {
        positions.push([lx, ly, z_lo]);
    }
    for &(lx, ly) in &mid_pts {
        positions.push([lx, ly, z_sh]);
    }
    for &(lx, ly) in &top_pts {
        positions.push([lx, ly, z_hi]);
    }
    positions.push([0.0, 0.0, z_lo]); // 24
    positions.push([0.0, 0.0, z_hi]); // 25

    let mut indices = Vec::with_capacity(48);
    for j in 0..8usize {
        let j1 = (j + 1) % 8;
        let b0 = j as u32;
        let b1 = j1 as u32;
        let m0 = (8 + j) as u32;
        let m1 = (8 + j1) as u32;
        let t0 = (16 + j) as u32;
        let t1 = (16 + j1) as u32;

        // Bottom cap (-Z)
        indices.push([24, b1, b0]);
        // Vertical wall
        indices.push([b0, b1, m1]);
        indices.push([b0, m1, m0]);
        // Top bevel
        indices.push([m0, m1, t1]);
        indices.push([m0, t1, t0]);
        // Top cap (+Z)
        indices.push([25, t0, t1]);
    }

    TriMesh::new(positions, indices)
}

/// Build an upright prism (`z0 < z1`) OR underside-hanging prism (rotated cleanly around local Y
/// when `on_bottom = true` so outward faces & bevels orient onto the bottom face of the PCB).
#[allow(clippy::too_many_arguments)]
fn smd_chamfered_box(
    cx: f32,
    cy: f32,
    wx: f32,
    dy: f32,
    z_mount: f32,
    height: f32,
    on_bottom: bool,
    rot_rad: f32,
    corner_ch: f32,
    top_ch: f32,
) -> TriMesh {
    let mut mesh = chamfered_prism_upright(wx, dy, height, corner_ch, top_ch);
    if on_bottom {
        // Flip 180 deg around local X: rigid SO(3) rotation preserves positive signed volume
        for p in &mut mesh.positions {
            p[1] = -p[1];
            p[2] = -p[2];
        }
    }
    rotate_mesh_z(&mut mesh, rot_rad);
    let mut out = TriMesh::empty();
    out.append_translated(&mesh, [cx, cy, z_mount]);
    out
}

/// Build a hollow open-cavity rectangular connector shroud (such as XT30 or JST-GH),
/// rigidly flipped onto the PCB underside with `opening` facing `-Z`.
#[allow(clippy::too_many_arguments)]
fn hollow_connector_shroud(
    cx: f32,
    cy: f32,
    outer_wx: f32,
    outer_dy: f32,
    wall_t: f32,
    height: f32,
    floor_t: f32,
    z_mount: f32,
    rot_rad: f32,
    corner_ch: f32,
) -> TriMesh {
    let h = height.max(0.8);
    let ft = floor_t.min(h * 0.45).max(0.25);
    let hx = 0.5 * outer_wx.max(1.2);
    let hy = 0.5 * outer_dy.max(1.2);
    let ihx = (hx - wall_t).max(0.35);
    let ihy = (hy - wall_t).max(0.35);
    let cc_out = corner_ch.min(hx * 0.25).min(hy * 0.25).max(0.08);
    let cc_in = (cc_out * 0.55).min(ihx * 0.25).min(ihy * 0.25).max(0.04);

    let oct = |rx: f32, ry: f32, c: f32| -> [(f32, f32); 8] {
        [
            (rx - c, -ry),
            (rx, -ry + c),
            (rx, ry - c),
            (rx - c, ry),
            (-rx + c, ry),
            (-rx, ry - c),
            (-rx, -ry + c),
            (-rx + c, -ry),
        ]
    };

    let o_ring = oct(hx, hy, cc_out);
    let i_ring = oct(ihx, ihy, cc_in);

    let mut positions = Vec::with_capacity(34);
    for &(x, y) in &o_ring {
        positions.push([x, y, 0.0]);
    }
    for &(x, y) in &o_ring {
        positions.push([x, y, h]);
    }
    for &(x, y) in &i_ring {
        positions.push([x, y, h]);
    }
    for &(x, y) in &i_ring {
        positions.push([x, y, ft]);
    }
    positions.push([0.0, 0.0, 0.0]); // 32: outer bottom center
    positions.push([0.0, 0.0, ft]); // 33: cavity floor center

    let mut indices = Vec::with_capacity(72);
    for j in 0..8usize {
        let j1 = (j + 1) % 8;
        let ob0 = j as u32;
        let ob1 = j1 as u32;
        let ot0 = (8 + j) as u32;
        let ot1 = (8 + j1) as u32;
        let it0 = (16 + j) as u32;
        let it1 = (16 + j1) as u32;
        let ib0 = (24 + j) as u32;
        let ib1 = (24 + j1) as u32;

        // Outer base cap (-Z)
        indices.push([32, ob1, ob0]);
        // Outer wall
        indices.push([ob0, ob1, ot1]);
        indices.push([ob0, ot1, ot0]);
        // Front rim lip (+Z)
        indices.push([ot0, ot1, it1]);
        indices.push([ot0, it1, it0]);
        // Inner cavity wall (-radial)
        indices.push([ib0, it0, it1]);
        indices.push([ib0, it1, ib1]);
        // Cavity floor (+Z)
        indices.push([33, ib0, ib1]);
    }

    let mut mesh = TriMesh::new(positions, indices);
    // Flip underside down (-Z opening) via rigid X-180 rotation
    for p in &mut mesh.positions {
        p[1] = -p[1];
        p[2] = -p[2];
    }
    rotate_mesh_z(&mut mesh, rot_rad);
    let mut out = TriMesh::empty();
    out.append_translated(&mesh, [cx, cy, z_mount]);
    out
}

/// Helper to create a curved ENIG copper trace arc on top or bottom of PCB using `sweep_profile_arc_rz`.
#[allow(clippy::too_many_arguments)]
fn copper_trace_arc(
    r_in: f32,
    r_out: f32,
    z0: f32,
    z1: f32,
    start_rad: f32,
    arc_deg: f32,
    steps: usize,
) -> TriMesh {
    let ch = 0.025_f32.min((r_out - r_in) * 0.18).min((z1 - z0) * 0.25);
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
    let mut seg = sweep_profile_arc_rz(&prof, arc_deg.clamp(4.0, 340.0), steps.max(4));
    rotate_mesh_z(&mut seg, start_rad);
    seg
}

/// Build an authentic, multi-material watertight FOC motor driver PCBA.
pub fn build_driver_board_part(
    design: &ActuatorDesign,
    cots: &ResolvedCotsBom,
    housing_inner_r: f32,
    z_pcb_bot: f32,
    z_pcb_top: f32,
    driver_bay_mm: f32,
    include_cad_specs: bool,
) -> GeneratedPart {
    let (pcb_or, pcb_ir, mount_r, mount_angles) =
        pcb_mechanical_layout_with_cots(design, housing_inner_r, cots);
    let ann_w = (pcb_or - pcb_ir).max(8.5);
    let scale = (pcb_or / 36.0).min(ann_w / 16.5).clamp(0.50, 1.35);
    let lerp_r = |f: f32| -> f32 { pcb_ir + f * ann_w };

    // 1. Matte dark emerald-slate annular FR4 substrate clearing central stator tower + 3x M2.5 mounting holes
    let outer_loop = circle_contour(pcb_or, 64);
    let hole_r = 1.45_f32; // M2.5 H13 clearance (2.9 mm / 2)
    let mut all_cutouts: Vec<Vec<Vec2>> = vec![circle_contour(pcb_ir, 44)];
    for &a in &mount_angles {
        let cx = mount_r * a.cos();
        let cy = mount_r * a.sin();
        all_cutouts.push(
            circle_contour(hole_r, 16)
                .into_iter()
                .map(|p| Vec2::new(p.x + cx, p.y + cy))
                .collect(),
        );
    }
    let pcb_mesh =
        extrude_multi_hole_region(&outer_loop, &all_cutouts, z_pcb_bot, z_pcb_top, 0.0, 1);

    // SubMesh accumulators grouped cleanly by PBR material
    let mut gold_copper = TriMesh::empty();
    let mut ic_packages = TriMesh::empty();
    let mut silver_leads = TriMesh::empty();
    let mut dc_bus_caps = TriMesh::empty();
    let mut mlcc_ceramics = TriMesh::empty();
    let mut silkscreen_accents = TriMesh::empty();

    let tr_bot_z0 = z_pcb_bot - 0.11;
    let tr_bot_z1 = z_pcb_bot + 0.02;
    let tr_top_z0 = z_pcb_top - 0.02;
    let tr_top_z1 = z_pcb_top + 0.11;

    // -------------------------------------------------------------------------
    // A. ENIG Gold Copper Bus Rings, Phase Lands, Via Stitching & Phase Posts
    // -------------------------------------------------------------------------
    // Concentric split V+ & GND power bus arcs strictly inside annulus (pcb_ir .. pcb_or)
    let gnd_in = lerp_r(0.05);
    let gnd_out = lerp_r(0.14).max(gnd_in + 0.6);
    let gnd_arc = copper_trace_arc(gnd_in, gnd_out, tr_bot_z0, tr_bot_z1, 0.2, 310.0, 32);
    gold_copper.append_translated(&gnd_arc, [0.0, 0.0, 0.0]);
    let vbus_in = lerp_r(0.66);
    let vbus_out = lerp_r(0.76).max(vbus_in + 0.6);
    let vbus_arc = copper_trace_arc(vbus_in, vbus_out, tr_bot_z0, tr_bot_z1, 0.35, 250.0, 28);
    gold_copper.append_translated(&vbus_arc, [0.0, 0.0, 0.0]);

    // Top-side ENIG guard ring encircling central stator tower cutout
    let guard_in = lerp_r(0.03);
    let guard_out = lerp_r(0.11).max(guard_in + 0.5);
    let top_guard = copper_trace_arc(guard_in, guard_out, tr_top_z0, tr_top_z1, 0.0, 340.0, 28);
    gold_copper.append_translated(&top_guard, [0.0, 0.0, 0.0]);

    // Edge stitching ENIG gold micro-via pads around circumference (20 pads top + bot)
    let via_count = 20usize;
    let via_r = pcb_or - 1.35 * scale;
    let pad_dia_r = 0.55 * scale;
    let via_rings_top = [(pad_dia_r, tr_top_z0), (pad_dia_r * 0.85, tr_top_z1)];
    let via_rings_bot = [(pad_dia_r * 0.85, tr_bot_z0), (pad_dia_r, tr_bot_z1)];
    for v_i in 0..via_count {
        let a = std::f32::consts::TAU * (v_i as f32) / (via_count as f32);
        let vx = via_r * a.cos();
        let vy = via_r * a.sin();
        let vp_t = revolved_solid_axis(vx, vy, tr_top_z0, tr_top_z1, &via_rings_top, 8);
        let vp_b = revolved_solid_axis(vx, vy, tr_bot_z0, tr_bot_z1, &via_rings_bot, 8);
        gold_copper.append_translated(&vp_t, [0.0, 0.0, 0.0]);
        gold_copper.append_translated(&vp_b, [0.0, 0.0, 0.0]);
    }
    // ENIG ground mounting rings around 3x M2.5 standoff holes (annular pads leaving bore open)
    for &ma in &mount_angles {
        let mx = mount_r * ma.cos();
        let my = mount_r * ma.sin();
        let pad_out: Vec<Vec2> = circle_contour(hole_r + 1.15, 16)
            .into_iter()
            .map(|p| Vec2::new(p.x + mx, p.y + my))
            .collect();
        let pad_in: Vec<Vec2> = circle_contour(hole_r + 0.04, 16)
            .into_iter()
            .map(|p| Vec2::new(p.x + mx, p.y + my))
            .collect();
        gold_copper.append_translated(
            &extrude_multi_hole_region(
                &pad_out,
                std::slice::from_ref(&pad_in),
                tr_top_z0,
                tr_top_z1,
                0.0,
                1,
            ),
            [0.0, 0.0, 0.0],
        );
        gold_copper.append_translated(
            &extrude_multi_hole_region(&pad_out, &[pad_in], tr_bot_z0, tr_bot_z1, 0.0, 1),
            [0.0, 0.0, 0.0],
        );
    }

    // -------------------------------------------------------------------------
    // B. Annular Off-Axis Magnetic/Hall Encoder IC & Underside LQFP-48 MCU + Crystal Can
    // -------------------------------------------------------------------------
    // Encoder sensor IC mounted radially beside center stator tower
    let enc_w = (3.4 * scale).min(ann_w * 0.28).max(1.8);
    let r_enc = lerp_r(0.24);
    let enc_ang = (212.0_f32).to_radians();
    let enc_cx = r_enc * enc_ang.cos();
    let enc_cy = r_enc * enc_ang.sin();
    let enc_ic = smd_chamfered_box(
        enc_cx,
        enc_cy,
        enc_w,
        enc_w,
        z_pcb_top - 0.02,
        0.95,
        false,
        enc_ang,
        0.20,
        0.18,
    );
    ic_packages.append_translated(&enc_ic, [0.0, 0.0, 0.0]);
    let enc_pad = smd_chamfered_box(
        enc_cx,
        enc_cy,
        enc_w + 0.6 * scale,
        enc_w + 0.6 * scale,
        z_pcb_top - 0.02,
        0.14,
        false,
        enc_ang,
        0.20,
        0.03,
    );
    gold_copper.append_translated(&enc_pad, [0.0, 0.0, 0.0]);

    // Annular LQFP-48 MCU placed on clear bottom sector (212 deg) away from JST-GH (296 deg) & XT30 (180 deg)
    let mcu_w = (5.0 * scale).min(ann_w * 0.36).max(2.4);
    let mcu_r = lerp_r(0.45);
    let mcu_sec_ang = (212.0_f32).to_radians();
    let mcu_cx = mcu_r * mcu_sec_ang.cos();
    let mcu_cy = mcu_r * mcu_sec_ang.sin();
    let mcu_rot = mcu_sec_ang + std::f32::consts::FRAC_PI_4;
    let mcu_body = smd_chamfered_box(
        mcu_cx,
        mcu_cy,
        mcu_w,
        mcu_w,
        z_pcb_bot + 0.02,
        1.30,
        true,
        mcu_rot,
        0.28,
        0.22,
    );
    ic_packages.append_translated(&mcu_body, [0.0, 0.0, 0.0]);

    // Pin-1 white fiducial dot on MCU top surface
    let (sm, cm) = mcu_rot.sin_cos();
    let p1_lx = -0.34 * mcu_w;
    let p1_ly = -0.34 * mcu_w;
    let p1_dot = smd_chamfered_box(
        mcu_cx + p1_lx * cm - p1_ly * sm,
        mcu_cy + p1_lx * sm + p1_ly * cm,
        0.65 * scale,
        0.65 * scale,
        z_pcb_bot - 1.26,
        0.10,
        true,
        mcu_rot,
        0.15,
        0.02,
    );
    silkscreen_accents.append_translated(&p1_dot, [0.0, 0.0, 0.0]);

    // 4 continuous silver gull-wing lead-bank strips around the LQFP-48 MCU (saves ~1,700 tris vs 40 micro-boxes)
    let pitch_span = mcu_w * 0.80;
    for side in 0..4usize {
        let side_ang = mcu_rot + (side as f32) * std::f32::consts::FRAC_PI_2;
        let (ss, cs) = side_ang.sin_cos();
        let lx = 0.5 * mcu_w + 0.34 * scale;
        let gx = mcu_cx + lx * cs;
        let gy = mcu_cy + lx * ss;
        let lead_bank = smd_chamfered_box(
            gx,
            gy,
            0.85 * scale,
            pitch_span,
            z_pcb_bot + 0.02,
            0.55,
            true,
            side_ang,
            0.05,
            0.08,
        );
        silver_leads.append_translated(&lead_bank, [0.0, 0.0, 0.0]);
    }

    // Quartz crystal oscillator metallic silver can cleanly nestled on clear annular sector
    let xtal_ang = (150.0_f32).to_radians();
    let xtal_r = lerp_r(0.32);
    let xtal = smd_chamfered_box(
        xtal_r * xtal_ang.cos(),
        xtal_r * xtal_ang.sin(),
        3.2 * scale,
        2.5 * scale,
        z_pcb_bot + 0.02,
        0.78,
        true,
        xtal_ang,
        0.22,
        0.16,
    );
    silver_leads.append_translated(&xtal, [0.0, 0.0, 0.0]);

    // -------------------------------------------------------------------------
    // C. Three 120-deg MOSFET Half-Bridges (6 DFN 5x6 FETs + Gate Drivers + Shunts + Phase Turrets)
    // -------------------------------------------------------------------------
    let stage_h = (driver_bay_mm * 0.24).clamp(1.0, 1.7);
    let fet_w = 4.4 * scale;
    let fet_d = 5.0 * scale;
    for phase in 0..3 {
        let ang = std::f32::consts::TAU * (phase as f32) / 3.0;
        let (sa, ca) = ang.sin_cos();
        let tx = -sa;
        let ty = ca;

        // Radial gold motor phase trace arm from FET pair outward to motor wire pad
        let pad_r = lerp_r(0.82);
        let arm_r = lerp_r(0.54);
        let phase_arm = smd_chamfered_box(
            arm_r * ca,
            arm_r * sa,
            ann_w * 0.42,
            4.2 * scale,
            z_pcb_bot + 0.02,
            0.14,
            true,
            ang,
            0.4,
            0.03,
        );
        gold_copper.append_translated(&phase_arm, [0.0, 0.0, 0.0]);

        // Vertical plated phase turret/pad rising cleanly toward stator coils without fouling RotorBell
        let post_h = (design.housing.axial_clearance_mm * 0.80).clamp(0.42, 0.95);
        let pad_ring_top = [
            (1.65 * scale, z_pcb_top - 0.02),
            (1.65 * scale, z_pcb_top + 0.18),
            (1.10 * scale, z_pcb_top + 0.22),
            (0.92 * scale, z_pcb_top + post_h - 0.12),
            (0.66 * scale, z_pcb_top + post_h),
        ];
        let post = revolved_solid_axis(
            pad_r * ca,
            pad_r * sa,
            z_pcb_top - 0.02,
            z_pcb_top + post_h,
            &pad_ring_top,
            16,
        );
        gold_copper.append_translated(&post, [0.0, 0.0, 0.0]);

        // High-side & low-side paired DFN MOSFET packages + silver drain/source solder tabs
        let r_fet = lerp_r(0.46);
        for &lat in &[-3.0 * scale, 3.0 * scale] {
            let fx = r_fet * ca + lat * tx;
            let fy = r_fet * sa + lat * ty;
            let fet_body = smd_chamfered_box(
                fx,
                fy,
                fet_w,
                fet_d,
                z_pcb_bot + 0.02,
                stage_h,
                true,
                ang,
                0.22,
                0.18,
            );
            ic_packages.append_translated(&fet_body, [0.0, 0.0, 0.0]);

            // Silver solder tabs on both radial ends of each DFN FET
            for &end_off in &[-0.5 * fet_w - 0.28 * scale, 0.5 * fet_w + 0.28 * scale] {
                let tab = smd_chamfered_box(
                    fx + end_off * ca,
                    fy + end_off * sa,
                    0.85 * scale,
                    fet_d * 0.78,
                    z_pcb_bot + 0.02,
                    0.32,
                    true,
                    ang,
                    0.06,
                    0.06,
                );
                silver_leads.append_translated(&tab, [0.0, 0.0, 0.0]);
            }
        }

        // Low-ohm SMD current-sense shunt resistor radial-inward of the FET pair
        let r_shunt = lerp_r(0.22);
        let shunt_x = r_shunt * ca;
        let shunt_y = r_shunt * sa;
        let shunt_body = smd_chamfered_box(
            shunt_x,
            shunt_y,
            2.2 * scale,
            4.2 * scale,
            z_pcb_bot + 0.02,
            0.72,
            true,
            ang,
            0.12,
            0.10,
        );
        ic_packages.append_translated(&shunt_body, [0.0, 0.0, 0.0]);
        for &s_off in &[-1.75 * scale, 1.75 * scale] {
            let cap = smd_chamfered_box(
                shunt_x + s_off * tx,
                shunt_y + s_off * ty,
                2.25 * scale,
                0.85 * scale,
                z_pcb_bot + 0.02,
                0.76,
                true,
                ang,
                0.08,
                0.08,
            );
            silver_leads.append_translated(&cap, [0.0, 0.0, 0.0]);
        }

        // Pair of 1206 MLCC ceramic decoupling capacitors flanking the half-bridge on the DC bus
        let r_mlcc = lerp_r(0.68);
        for &m_lat in &[-4.4 * scale, 4.4 * scale] {
            let mx = r_mlcc * ca + m_lat * tx;
            let my = r_mlcc * sa + m_lat * ty;
            let cer_body = smd_chamfered_box(
                mx,
                my,
                1.65 * scale,
                2.8 * scale,
                z_pcb_bot + 0.02,
                1.10,
                true,
                ang,
                0.10,
                0.10,
            );
            mlcc_ceramics.append_translated(&cer_body, [0.0, 0.0, 0.0]);
            for &end_y in &[-1.15 * scale, 1.15 * scale] {
                let end_cap = smd_chamfered_box(
                    mx + end_y * tx,
                    my + end_y * ty,
                    1.72 * scale,
                    0.62 * scale,
                    z_pcb_bot + 0.02,
                    1.14,
                    true,
                    ang,
                    0.06,
                    0.06,
                );
                silver_leads.append_translated(&end_cap, [0.0, 0.0, 0.0]);
            }
        }
    }

    // -------------------------------------------------------------------------
    // D. DC-Link Stepped Electrolytic Bulk Capacitors (Cobalt Sleeve + Aluminum Vent Top)
    // -------------------------------------------------------------------------
    let cap_h = (driver_bay_mm * 0.62).clamp(3.8, 6.2);
    let cap_r = (3.4 * scale).min(ann_w * 0.24).clamp(1.9, 4.8);
    for a_deg in [44.0_f32, 66.0, 88.0] {
        let a = a_deg.to_radians();
        let r_cap = lerp_r(0.55);
        let cx = r_cap * a.cos();
        let cy = r_cap * a.sin();
        let cz1 = z_pcb_bot + 0.02;
        let cz0 = z_pcb_bot - cap_h;
        let sleeve_rings = [
            (cap_r * 0.86, cz0 + 0.35),
            (cap_r * 0.94, cz0 + 0.55),
            (cap_r, cz0 + 0.72),
            (cap_r, cz1 - 0.35),
            (cap_r * 0.88, cz1),
        ];
        let sleeve = revolved_solid_axis(cx, cy, cz0 + 0.35, cz1, &sleeve_rings, 24);
        dc_bus_caps.append_translated(&sleeve, [0.0, 0.0, 0.0]);

        // Exposed brushed aluminum pressure-vent disc inset flush on top (-Z) end of cap
        let vent_rings = [
            (cap_r * 0.74, cz0),
            (cap_r * 0.84, cz0 + 0.14),
            (cap_r * 0.84, cz0 + 0.42),
        ];
        let vent = revolved_solid_axis(cx, cy, cz0, cz0 + 0.42, &vent_rings, 20);
        silver_leads.append_translated(&vent, [0.0, 0.0, 0.0]);
    }

    // Buck regulator power inductor & CAN transceiver IC in data corner (266 deg)
    let can_ic_ang = (266.0_f32).to_radians();
    let can_ic = smd_chamfered_box(
        lerp_r(0.30) * can_ic_ang.cos(),
        lerp_r(0.30) * can_ic_ang.sin(),
        4.0 * scale,
        3.0 * scale,
        z_pcb_bot + 0.02,
        1.15,
        true,
        can_ic_ang,
        0.18,
        0.16,
    );
    ic_packages.append_translated(&can_ic, [0.0, 0.0, 0.0]);

    // -------------------------------------------------------------------------
    // E. Open-Cavity XT30 Power Shroud (with 2 Gold Bullet Pins) & JST-GH CAN Header (4 Silver Pins)
    // -------------------------------------------------------------------------
    let conn_h = (driver_bay_mm * 0.58).clamp(3.6, 5.8);
    let xt_ang = 180.0_f32.to_radians();
    let xt_r = lerp_r(0.54);
    let xt_cx = xt_r * xt_ang.cos();
    let xt_cy = xt_r * xt_ang.sin();
    let xt_rot = xt_ang + std::f32::consts::FRAC_PI_2;
    let pwr_conn = hollow_connector_shroud(
        xt_cx,
        xt_cy,
        10.2 * scale,
        5.4 * scale,
        0.85 * scale,
        conn_h,
        conn_h * 0.28,
        z_pcb_bot + 0.02,
        xt_rot,
        0.55 * scale,
    );
    // 2 Gold-plated XT30 split-bullet power pins seated inside the open shroud
    let (sxt, cxt) = xt_rot.sin_cos();
    let pin_z_tip = z_pcb_bot - conn_h * 0.88;
    let pin_z_base = z_pcb_bot - conn_h * 0.25;
    let bullet_r = 0.95 * scale;
    let bullet_rings = [
        (bullet_r * 0.65, pin_z_tip),
        (bullet_r, pin_z_tip + 0.45),
        (bullet_r, pin_z_base),
    ];
    for &px_local in &[-2.4 * scale, 2.4 * scale] {
        let px = xt_cx + px_local * cxt;
        let py = xt_cy + px_local * sxt;
        let bullet = revolved_solid_axis(px, py, pin_z_tip, pin_z_base, &bullet_rings, 14);
        gold_copper.append_translated(&bullet, [0.0, 0.0, 0.0]);
    }

    // Hollow JST-GH 4-pin white CAN header shroud + 4 tiny silver contact pins inside
    let can_ang = 296.0_f32.to_radians();
    let can_r = lerp_r(0.56);
    let can_cx = can_r * can_ang.cos();
    let can_cy = can_r * can_ang.sin();
    let can_rot = can_ang + std::f32::consts::FRAC_PI_2;
    let can_h = conn_h * 0.70;
    let mut data_conn = hollow_connector_shroud(
        can_cx,
        can_cy,
        8.6 * scale,
        4.4 * scale,
        0.65 * scale,
        can_h,
        can_h * 0.26,
        z_pcb_bot + 0.02,
        can_rot,
        0.25 * scale,
    );
    data_conn.append_translated(&silkscreen_accents, [0.0, 0.0, 0.0]);

    let (scan, ccan) = can_rot.sin_cos();
    let jst_z0 = z_pcb_bot - can_h * 0.85;
    let jst_z1 = z_pcb_bot - can_h * 0.22;
    for p_i in 0..4 {
        let lx = ((p_i as f32) - 1.5) * 1.45 * scale;
        let px = can_cx + lx * ccan;
        let py = can_cy + lx * scan;
        let post = smd_chamfered_box(
            px,
            py,
            0.42 * scale,
            0.42 * scale,
            jst_z1,
            jst_z1 - jst_z0,
            true,
            can_rot,
            0.05,
            0.06,
        );
        silver_leads.append_translated(&post, [0.0, 0.0, 0.0]);
    }

    let cad_spec = if include_cad_specs {
        let pcb_dxf = DxfDrawingSpec {
            file_stem: "pcb_mechanical_outline".to_string(),
            title: format!(
                "{} Annular Driver PCB Keepout (OD {:.2} / ID {:.2} mm, 3x M2.5 @ R{:.2} mm)",
                design.name,
                pcb_or * 2.0,
                pcb_ir * 2.0,
                mount_r
            ),
            outer_contours: vec![CadContour2D::circle(
                0.0,
                0.0,
                pcb_or as f64,
                72,
                "CUT_OUTER",
            )],
            inner_contours: vec![CadContour2D::circle(
                0.0,
                0.0,
                pcb_ir as f64,
                48,
                "CUT_OUTER",
            )],
            hole_circles: mount_angles
                .iter()
                .map(|&a| {
                    (
                        (mount_r * a.cos()) as f64,
                        (mount_r * a.sin()) as f64,
                        hole_r as f64,
                        "CUT_HOLES",
                    )
                })
                .collect(),
            notes: vec![
                format!(
                    "Annular FR4 Board: OD {:.2} mm x ID {:.2} mm x 1.6 mm thick",
                    pcb_or * 2.0,
                    pcb_ir * 2.0
                ),
                format!(
                    "Central bore clears RearEndbell stator & {} bearing tower",
                    design.name
                ),
                "Mechanical Outline DXF Only - Electrical Routing Out of Scope".to_string(),
            ],
        };
        Some(PartCadSpec::dxf_only(vec![pcb_dxf]))
    } else {
        None
    };

    GeneratedPart {
        role: PartRole::DriverBoard,
        name: PartRole::DriverBoard.display_name().to_string(),
        mesh: pcb_mesh,
        pbr: ([0.11, 0.14, 0.12, 1.0], 0.06, 0.72), // Matte dark emerald-slate solder mask FR4
        hex_color: "#1C241F".to_string(),
        printable_for_stl: false,
        fab_note: "Mechanical Outline DXF Only (Electronics Excluded)",
        cad_spec,
        submeshes: vec![
            SubMesh::new(
                "ENIG Gold Copper Traces & Pads",
                gold_copper,
                ([0.89, 0.70, 0.28, 1.0], 0.90, 0.24),
                "#E3B347",
            ),
            SubMesh::new(
                "MCU, MOSFETs & Gate Drivers",
                ic_packages,
                ([0.15, 0.16, 0.18, 1.0], 0.10, 0.44),
                "#26292E",
            ),
            SubMesh::new(
                "Silver IC Leads & Cap Vents",
                silver_leads,
                ([0.82, 0.84, 0.87, 1.0], 0.92, 0.20),
                "#D1D6DE",
            ),
            SubMesh::new(
                "DC-Link Electrolytics",
                dc_bus_caps,
                ([0.14, 0.32, 0.62, 1.0], 0.18, 0.38),
                "#24529E",
            ),
            SubMesh::new(
                "MLCC Ceramic Array",
                mlcc_ceramics,
                ([0.76, 0.56, 0.30, 1.0], 0.08, 0.45),
                "#C28F4D",
            ),
            SubMesh::new(
                "XT30 Power Shroud",
                pwr_conn,
                ([0.92, 0.72, 0.18, 1.0], 0.06, 0.46),
                "#EBB82E",
            ),
            SubMesh::new(
                "JST-GH CAN Header",
                data_conn,
                ([0.95, 0.94, 0.90, 1.0], 0.06, 0.48),
                "#F2F0E6",
            ),
        ],
    }
}
