use glam::Vec2;

use crate::design::{ActuatorDesign, CycloidalGearboxParams, DerivedDimensions, GearboxSpec, PlanetaryGearboxParams};

use super::extrude::{
    circle_contour, extrude_annular_contour, extrude_annular_cutaway_twisted,
    extrude_perforated_disc, revolve_profile_rz, revolved_solid_axis, solid_cylinder,
};
use super::involute::{
    InvoluteGearSpec, external_gear_profile, internal_ring_profile, sun_initial_phase_rad,
};
use super::parts::{GeneratedPart, PartRole, SubMesh, material_pbr_and_hex, steel_surface};
use super::tri_mesh::TriMesh;

pub struct GearboxBuildOutput {
    pub input_part: GeneratedPart,
    pub reduction_part: GeneratedPart,
    pub housing_part: GeneratedPart,
    pub output_part: GeneratedPart,
    pub carrier_od_r: f32,
    pub carrier_id_r: f32,
    pub carrier_bolt_z_top: f32,
    pub z_gear_bot: f32,
    pub z_gear_top: f32,
    pub z_carrier_bot: f32,
    pub z_carrier_top: f32,
}

/// Generate the modular gearbox subassembly (input stage, reduction elements, fixed ring/housing barrel,
/// and output stage) for either `GearboxSpec::Planetary` or `GearboxSpec::Cycloidal`.
#[allow(clippy::too_many_arguments)]
pub fn build_gearbox_subassembly(
    design: &ActuatorDesign,
    dims: &DerivedDimensions,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    housing_inner_r: f32,
    housing_outer_r: f32,
) -> GearboxBuildOutput {
    match &design.gearbox {
        GearboxSpec::Planetary(g) => build_planetary_gearbox(
            design,
            g,
            dims,
            cutaway,
            arc_deg,
            z_endbell_top,
            housing_inner_r,
            housing_outer_r,
        ),
        GearboxSpec::Cycloidal(c) => build_cycloidal_gearbox(
            design,
            c,
            dims,
            cutaway,
            arc_deg,
            z_endbell_top,
            housing_inner_r,
            housing_outer_r,
        ),
    }
}

/// Compute axial start/end bounds for the planetary or cycloidal rotor-to-endbell stack coupling.
pub fn gear_input_drive_z0(design: &ActuatorDesign) -> f32 {
    let h = &design.housing;
    let z_motor_top = -h.axial_clearance_mm;
    let rotor_height = design.motor.rotor_bell_height_mm();
    (z_motor_top - rotor_height) + 2.5
}

/// Build the outer CNC housing barrel segment spanning `[z_endbell_top, barrel_z1]`.
fn build_housing_barrel_mesh(
    housing_inner_r: f32,
    housing_outer_r: f32,
    wall_thickness_mm: f32,
    z_endbell_top: f32,
    barrel_z1: f32,
    arc_deg: f32,
) -> TriMesh {
    let barrel_len = barrel_z1 - z_endbell_top;
    let wall_ch = 0.55_f32.min(wall_thickness_mm * 0.25);
    let mut barrel_rz = vec![
        (housing_inner_r, z_endbell_top),
        (housing_outer_r + 1.4, z_endbell_top),
        (housing_outer_r + 2.0, z_endbell_top + 0.6),
        (housing_outer_r + 2.0, z_endbell_top + 3.4),
        (housing_outer_r + 1.4, z_endbell_top + 4.0),
        (housing_outer_r, z_endbell_top + 4.0),
    ];
    if barrel_len > 15.0 && wall_thickness_mm >= 3.0 {
        let g_mid = z_endbell_top + 4.0 + 0.52 * (barrel_z1 - (z_endbell_top + 4.0));
        let g_depth = (wall_thickness_mm * 0.14).clamp(0.35, 0.65);
        for gz in [g_mid - 2.4, g_mid + 2.4] {
            if gz - 1.0 > z_endbell_top + 4.8 && gz + 1.0 < barrel_z1 - 1.5 {
                barrel_rz.push((housing_outer_r, gz - 0.9));
                barrel_rz.push((housing_outer_r - g_depth, gz - 0.55));
                barrel_rz.push((housing_outer_r - g_depth, gz + 0.55));
                barrel_rz.push((housing_outer_r, gz + 0.9));
            }
        }
    }
    barrel_rz.extend_from_slice(&[
        (housing_outer_r, barrel_z1 - 0.6),
        (housing_outer_r - wall_ch, barrel_z1),
        (housing_inner_r + 0.3, barrel_z1),
        (housing_inner_r, barrel_z1 - 0.35),
    ]);
    revolve_profile_rz(&barrel_rz, 72, arc_deg)
}

/// Build the chamfered output flange hub shared by the planetary carrier and cycloidal output flange.
#[allow(clippy::too_many_arguments)]
fn build_output_flange_mesh(
    carrier_id_r: f32,
    carrier_od_r: f32,
    output_bolt_circle_mm: f32,
    z_carrier_bot: f32,
    z_carrier_top: f32,
) -> TriMesh {
    let boss_od_r = (0.5 * output_bolt_circle_mm + 6.0)
        .min(carrier_od_r - 0.3)
        .max(carrier_id_r + 2.0);
    let c_ch = 0.45_f32.min((carrier_od_r - carrier_id_r) * 0.12);
    let mut flange_rz = vec![
        (carrier_id_r + c_ch, z_carrier_bot),
        (carrier_od_r - c_ch, z_carrier_bot),
        (carrier_od_r, z_carrier_bot + c_ch),
        (carrier_od_r, z_carrier_top - c_ch),
        (carrier_od_r - c_ch, z_carrier_top),
    ];
    if boss_od_r < carrier_od_r - 1.2 {
        flange_rz.push((boss_od_r + 0.7, z_carrier_top));
    }
    flange_rz.extend_from_slice(&[
        (boss_od_r, z_carrier_top + 0.7),
        (boss_od_r, z_carrier_top + 2.55),
        (boss_od_r - 0.45, z_carrier_top + 3.0),
        (carrier_id_r + c_ch, z_carrier_top + 3.0),
        (carrier_id_r, z_carrier_top + 2.55),
        (carrier_id_r, z_carrier_bot + c_ch),
    ]);
    revolve_profile_rz(&flange_rz, 64, 360.0)
}

#[allow(clippy::too_many_arguments)]
fn build_planetary_gearbox(
    design: &ActuatorDesign,
    g: &PlanetaryGearboxParams,
    dims: &DerivedDimensions,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    housing_inner_r: f32,
    housing_outer_r: f32,
) -> GearboxBuildOutput {
    let h = &design.housing;
    let z_gear_bot = 0.0_f32;
    let z_gear_top = g.face_width_mm.max(2.0);
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let z_carrier_top = z_carrier_bot + h.flange_thickness_mm;

    let helix_tan = g.helix_angle_deg.clamp(0.0, 30.0).to_radians().tan();
    let axial_slices = if g.helix_angle_deg.abs() > 0.1 { 10 } else { 1 };
    let z_drive_bot = gear_input_drive_z0(design);

    // 1. Sun Gear (+ drive sleeve coupling down to rotor bell)
    let sun_phase = sun_initial_phase_rad(g.sun_teeth, g.planet_teeth);
    let sun_outer = external_gear_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.sun_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.profile_shift_sun,
        backlash_mm: g.backlash_mm,
        phase_offset_rad: sun_phase,
        flank_samples: 5,
    });
    let sun_bore = circle_contour(0.5 * g.sun_bore_mm.max(2.0), 36);
    let sun_twist = if dims.sun_pitch_dia_mm > 0.1 {
        (g.face_width_mm * helix_tan) / (0.5 * dims.sun_pitch_dia_mm)
    } else {
        0.0
    };
    let mut sun_mesh = extrude_annular_contour(
        &sun_outer,
        &sun_bore,
        z_gear_bot,
        z_gear_top,
        sun_twist,
        axial_slices,
    );
    let sleeve_od = (dims.sun_root_dia_mm * 0.5)
        .min(0.5 * g.sun_bore_mm + 3.0)
        .max(0.5 * g.sun_bore_mm + 1.0);
    let sleeve_outer = circle_contour(sleeve_od, 36);
    let sun_sleeve = extrude_annular_contour(
        &sleeve_outer,
        &sun_bore,
        z_drive_bot,
        z_gear_bot - 0.05,
        0.0,
        1,
    );
    sun_mesh.append_translated(&sun_sleeve, [0.0, 0.0, 0.0]);

    // 2. Planet Gear
    let planet_outer = external_gear_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.planet_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.profile_shift_planet,
        backlash_mm: g.backlash_mm,
        phase_offset_rad: 0.0,
        flank_samples: 4,
    });
    let planet_bore = circle_contour(0.5 * g.planet_bore_mm.max(3.0), 40);
    let planet_twist = if dims.planet_pitch_dia_mm > 0.1 {
        -(g.face_width_mm * helix_tan) / (0.5 * dims.planet_pitch_dia_mm)
    } else {
        0.0
    };
    let planet_mesh = extrude_annular_contour(
        &planet_outer,
        &planet_bore,
        z_gear_bot,
        z_gear_top,
        planet_twist,
        axial_slices,
    );

    // 3. Ring Gear & Outer Housing Barrel
    let ring_inner = internal_ring_profile(InvoluteGearSpec {
        module_mm: g.module_mm,
        teeth: g.ring_teeth,
        pressure_angle_deg: g.pressure_angle_deg,
        profile_shift: g.ring_profile_shift(),
        backlash_mm: g.backlash_mm,
        phase_offset_rad: 0.0,
        flank_samples: 3,
    });
    let ring_outer = circle_contour(housing_outer_r, 96);
    let ring_twist = if dims.ring_pitch_dia_mm > 0.1 {
        -(g.face_width_mm * helix_tan) / (0.5 * dims.ring_pitch_dia_mm)
    } else {
        0.0
    };
    let mut ring_mesh = if cutaway {
        extrude_annular_cutaway_twisted(
            &ring_outer,
            &ring_inner,
            z_gear_bot,
            z_gear_top,
            arc_deg,
            ring_twist,
            axial_slices,
        )
    } else {
        extrude_annular_contour(
            &ring_outer,
            &ring_inner,
            z_gear_bot,
            z_gear_top,
            ring_twist,
            axial_slices,
        )
    };
    let barrel_mesh = build_housing_barrel_mesh(
        housing_inner_r,
        housing_outer_r,
        h.wall_thickness_mm,
        z_endbell_top,
        z_gear_bot - 0.05,
        arc_deg,
    );
    ring_mesh.append_translated(&barrel_mesh, [0.0, 0.0, 0.0]);

    // 4. Planet Carrier & Chamfered Output Flange + Stepped Planet Pins
    let carrier_od_r = (dims.carrier_orbit_radius_mm + 0.5 * g.planet_bore_mm + 3.0)
        .min(housing_inner_r - 4.2)
        .max(dims.carrier_orbit_radius_mm + 4.0);
    let carrier_id_r = (0.5 * g.sun_bore_mm + 4.0)
        .min(carrier_od_r - 4.0)
        .max(4.0);
    let mut carrier_mesh = build_output_flange_mesh(
        carrier_id_r,
        carrier_od_r,
        h.output_bolt_circle_mm,
        z_carrier_bot,
        z_carrier_top,
    );
    let pin_r = (0.5 * g.planet_bore_mm * 0.62).max(2.5);
    let pin_z0 = z_gear_bot + 0.4;
    let pin_z1 = z_carrier_bot - 0.05;
    let pin_ch = (pin_r * 0.15).clamp(0.25, 0.5);
    let pin_rings = [
        (pin_r - pin_ch, pin_z0),
        (pin_r, pin_z0 + pin_ch),
        (pin_r, pin_z1 - 1.1),
        (pin_r * 1.18, pin_z1 - 0.8),
        (pin_r * 1.18, pin_z1),
    ];
    for k in 0..g.num_planets {
        let ang = std::f32::consts::TAU * (k as f32) / (g.num_planets.max(1) as f32);
        let px = dims.carrier_orbit_radius_mm * ang.cos();
        let py = dims.carrier_orbit_radius_mm * ang.sin();
        let pin = revolved_solid_axis(px, py, pin_z0, pin_z1, &pin_rings, 24);
        carrier_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    let (sun_pbr, sun_hex) = material_pbr_and_hex(design.gear_material, PartRole::SunGear);
    let (planet_pbr, planet_hex) = material_pbr_and_hex(design.gear_material, PartRole::PlanetGear);
    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let (carrier_pbr, carrier_hex) =
        material_pbr_and_hex(design.carrier_material, PartRole::PlanetCarrier);

    GearboxBuildOutput {
        input_part: GeneratedPart {
            role: PartRole::SunGear,
            name: "Sun Gear & Shaft".to_string(),
            mesh: sun_mesh,
            pbr: sun_pbr,
            hex_color: sun_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        reduction_part: GeneratedPart {
            role: PartRole::PlanetGear,
            name: "Planet Gears".to_string(),
            mesh: planet_mesh,
            pbr: planet_pbr,
            hex_color: planet_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        housing_part: GeneratedPart {
            role: PartRole::RingHousing,
            name: "Ring Gear & Housing".to_string(),
            mesh: ring_mesh,
            pbr: housing_pbr,
            hex_color: housing_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        output_part: GeneratedPart {
            role: PartRole::PlanetCarrier,
            name: "Planet Carrier".to_string(),
            mesh: carrier_mesh,
            pbr: carrier_pbr,
            hex_color: carrier_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        carrier_od_r,
        carrier_id_r,
        carrier_bolt_z_top: z_carrier_top + 3.0,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_carrier_top,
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
    // Keep effective parallel offset strictly inside non-undercutting epitrochoid regime so caps never self-intersect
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
        // Outward normal of CCW curve points (+dy, -dx); roller lies outside so offset inward
        let nx = dy / d_len;
        let ny = -dx / d_len;
        pts.push(Vec2::new(cx - rr * nx, cy - rr * ny));
    }
    pts
}

#[allow(clippy::too_many_arguments)]
fn build_cycloidal_gearbox(
    design: &ActuatorDesign,
    c: &CycloidalGearboxParams,
    _dims: &DerivedDimensions,
    cutaway: bool,
    arc_deg: f32,
    z_endbell_top: f32,
    housing_inner_r: f32,
    housing_outer_r: f32,
) -> GearboxBuildOutput {
    let h = &design.housing;
    let disc_n = c.disc_count.clamp(1, 2);
    let disc_t = c.disc_thickness_mm.max(2.5);
    let disc_gap = c.disc_spacing_mm();
    let z_gear_bot = 0.0_f32;
    let z_gear_top = c.total_stack_width_mm().max(3.5);
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let z_carrier_top = z_carrier_bot + h.flange_thickness_mm;
    let z_drive_bot = gear_input_drive_z0(design);

    // 1. Input Eccentric Cam Shaft (drive sleeve from rotor bell + 1 or 2 offset eccentric lobes)
    let input_r_in = 0.5 * c.input_bore_mm.max(2.0);
    let sleeve_r_out = (0.5 * c.cam_bearing_od_mm - c.eccentricity_mm - 0.6)
        .max(input_r_in + 1.2);
    let sleeve_outer = circle_contour(sleeve_r_out, 36);
    let shaft_bore = circle_contour(input_r_in, 36);
    let mut cam_mesh = extrude_annular_contour(
        &sleeve_outer,
        &shaft_bore,
        z_drive_bot,
        z_gear_top - 0.1,
        0.0,
        1,
    );

    let cam_od = 0.5 * c.cam_bearing_od_mm;
    for k in 0..disc_n {
        let ecc_x = if k == 0 {
            c.eccentricity_mm
        } else {
            -c.eccentricity_mm
        };
        let cz0 = z_gear_bot + (k as f32) * (disc_t + disc_gap) + 0.1;
        let cz1 = cz0 + disc_t - 0.2;
        let cam_lobe = solid_cylinder(ecc_x, 0.0, cam_od * 0.96, cz0, cz1, 40);
        cam_mesh.append_translated(&cam_lobe, [0.0, 0.0, 0.0]);
    }

    // 2. Cycloidal Disc(s) with Epitrochoid Lobes & Perforated Output Pin Holes
    let cam_hole_r = 0.5 * c.cam_bearing_od_mm + 0.15;
    let inner_bore_pts = circle_contour(cam_hole_r, 48);
    let out_hole_circle_r = 0.5 * c.output_pin_circle_mm;
    let out_hole_r = c.disc_output_hole_radius_mm().max(1.2);
    let out_holes_n = c.output_pin_count.clamp(3, 12) as usize;

    let disc0_outer = cycloidal_disc_outer_profile(c, -1.0, 14);
    let disc0_z0 = z_gear_bot + 0.05;
    let disc0_z1 = disc0_z0 + disc_t;
    let disc0_mesh = extrude_perforated_disc(
        &disc0_outer,
        &inner_bore_pts,
        out_hole_circle_r,
        out_holes_n,
        out_hole_r,
        16,
        disc0_z0,
        disc0_z1,
    );

    let (gear_pbr, gear_hex) = material_pbr_and_hex(design.gear_material, PartRole::PlanetGear);
    let mut disc_submeshes = Vec::new();
    if disc_n == 2 {
        let disc1_outer = cycloidal_disc_outer_profile(c, 1.0, 14);
        let disc1_z0 = disc0_z1 + disc_gap;
        let disc1_z1 = disc1_z0 + disc_t;
        let disc1_mesh = extrude_perforated_disc(
            &disc1_outer,
            &inner_bore_pts,
            out_hole_circle_r,
            out_holes_n,
            out_hole_r,
            16,
            disc1_z0,
            disc1_z1,
        );
        disc_submeshes.push(SubMesh {
            label: "Cycloidal Disc B (180°)".to_string(),
            mesh: disc1_mesh,
            pbr: gear_pbr,
            hex_color: gear_hex.clone(),
        });
    }

    // 3. Pin Ring Housing & Hardened Steel Outer Ring Rollers (SubMesh)
    let pin_ring_ir = (c.pin_circle_radius_mm + c.roller_radius_mm + 0.15).min(housing_outer_r - 2.0);
    let ring_outer = circle_contour(housing_outer_r, 96);
    let ring_inner = circle_contour(pin_ring_ir, 96);
    let mut ring_mesh = if cutaway {
        extrude_annular_cutaway_twisted(&ring_outer, &ring_inner, z_gear_bot, z_gear_top, arc_deg, 0.0, 1)
    } else {
        extrude_annular_contour(&ring_outer, &ring_inner, z_gear_bot, z_gear_top, 0.0, 1)
    };
    let barrel_mesh = build_housing_barrel_mesh(
        housing_inner_r,
        housing_outer_r,
        h.wall_thickness_mm,
        z_endbell_top,
        z_gear_bot - 0.05,
        arc_deg,
    );
    ring_mesh.append_translated(&barrel_mesh, [0.0, 0.0, 0.0]);

    let (pin_pbr, pin_hex) = steel_surface();
    let mut ring_rollers_mesh = TriMesh::empty();
    let total_pins = c.pin_count.max(6);
    let pin_half_deg = (c.roller_radius_mm / c.pin_circle_radius_mm.max(1.0))
        .clamp(-0.9, 0.9)
        .asin()
        .to_degrees()
        + 0.4;
    for j in 0..total_pins {
        let a_deg = 360.0 * (j as f32) / (total_pins as f32);
        if cutaway && (a_deg < pin_half_deg || a_deg > arc_deg - pin_half_deg) {
            continue;
        }
        let a = a_deg.to_radians();
        let px = c.pin_circle_radius_mm * a.cos();
        let py = c.pin_circle_radius_mm * a.sin();
        let pin = solid_cylinder(px, py, c.roller_radius_mm, z_gear_bot + 0.1, z_gear_top - 0.1, 18);
        ring_rollers_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    // 4. Output Pin Flange + Stepped Output Drive Pins
    let carrier_od_r = (0.5 * c.output_pin_circle_mm + 0.5 * c.output_pin_dia_mm + 4.5)
        .min(housing_inner_r - 4.2)
        .max(out_hole_circle_r + 3.0);
    let carrier_id_r = (0.5 * c.input_bore_mm + 4.0)
        .min(carrier_od_r - 4.0)
        .max(4.0);
    let mut output_flange_mesh = build_output_flange_mesh(
        carrier_id_r,
        carrier_od_r,
        h.output_bolt_circle_mm,
        z_carrier_bot,
        z_carrier_top,
    );
    let out_pin_r = (0.5 * c.output_pin_dia_mm).max(1.2);
    let out_pin_z0 = z_gear_bot + 0.25;
    let out_pin_z1 = z_carrier_bot - 0.02;
    let out_pin_ch = (out_pin_r * 0.16).clamp(0.2, 0.45);
    let out_pin_rings = [
        (out_pin_r - out_pin_ch, out_pin_z0),
        (out_pin_r, out_pin_z0 + out_pin_ch),
        (out_pin_r, out_pin_z1 - 0.8),
        (out_pin_r * 1.18, out_pin_z1 - 0.5),
        (out_pin_r * 1.18, out_pin_z1),
    ];
    for m in 0..out_holes_n {
        let beta = std::f32::consts::TAU * (m as f32) / (out_holes_n as f32);
        let px = out_hole_circle_r * beta.cos();
        let py = out_hole_circle_r * beta.sin();
        let pin = revolved_solid_axis(px, py, out_pin_z0, out_pin_z1, &out_pin_rings, 20);
        output_flange_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    let (cam_pbr, cam_hex) = material_pbr_and_hex(design.gear_material, PartRole::SunGear);
    let (housing_pbr, housing_hex) =
        material_pbr_and_hex(design.housing_material, PartRole::RingHousing);
    let (carrier_pbr, carrier_hex) =
        material_pbr_and_hex(design.carrier_material, PartRole::PlanetCarrier);

    GearboxBuildOutput {
        input_part: GeneratedPart {
            role: PartRole::SunGear,
            name: "Eccentric Cam & Shaft".to_string(),
            mesh: cam_mesh,
            pbr: cam_pbr,
            hex_color: cam_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        reduction_part: GeneratedPart {
            role: PartRole::PlanetGear,
            name: "Cycloidal Discs".to_string(),
            mesh: disc0_mesh,
            pbr: gear_pbr,
            hex_color: gear_hex,
            printable_for_stl: true,
            submeshes: disc_submeshes,
        },
        housing_part: GeneratedPart {
            role: PartRole::RingHousing,
            name: "Pin Ring & Housing".to_string(),
            mesh: ring_mesh,
            pbr: housing_pbr,
            hex_color: housing_hex,
            printable_for_stl: true,
            submeshes: if ring_rollers_mesh.positions.is_empty() {
                Vec::new()
            } else {
                vec![SubMesh {
                    label: "Ring Rollers".to_string(),
                    mesh: ring_rollers_mesh,
                    pbr: pin_pbr,
                    hex_color: pin_hex,
                }]
            },
        },
        output_part: GeneratedPart {
            role: PartRole::PlanetCarrier,
            name: "Output Pin Flange".to_string(),
            mesh: output_flange_mesh,
            pbr: carrier_pbr,
            hex_color: carrier_hex,
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        carrier_od_r,
        carrier_id_r,
        carrier_bolt_z_top: z_carrier_top + 3.0,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_carrier_top,
    }
}
