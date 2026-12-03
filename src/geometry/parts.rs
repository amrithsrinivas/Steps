use glam::Vec2;

use crate::design::{ActuatorDesign, validate_design};

use super::extrude::{
    circle_contour, extrude_annular_contour, extrude_annular_cutaway, revolve_profile_rz,
    sector_arc_block, solid_box, solid_cylinder,
};
use super::involute::{
    InvoluteGearSpec, external_gear_profile, internal_ring_profile, sun_initial_phase_rad,
};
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
    /// Optional additional sub-meshes with distinct colors (e.g. South poles, PCB MOSFETs/caps/connectors).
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

fn stator_slotted_profile(stator_od_mm: f32, slot_count: u32) -> Vec<Vec2> {
    let slots = slot_count.clamp(6, 72);
    let r_tip = 0.5 * stator_od_mm;
    let r_root = (r_tip - 5.5).max(r_tip * 0.68);
    let pitch = std::f32::consts::TAU / slots as f32;
    let half_tooth = pitch * 0.28;

    let mut pts = Vec::with_capacity(slots as usize * 6);
    for k in 0..slots {
        let c = k as f32 * pitch;
        let a0 = c - half_tooth;
        let a1 = c + half_tooth;
        let mid_valley = c + 0.5 * pitch;

        pts.push(Vec2::new(
            r_root * (a0 - 0.04 * pitch).cos(),
            r_root * (a0 - 0.04 * pitch).sin(),
        ));
        pts.push(Vec2::new(r_tip * a0.cos(), r_tip * a0.sin()));
        pts.push(Vec2::new(r_tip * c.cos(), r_tip * c.sin()));
        pts.push(Vec2::new(r_tip * a1.cos(), r_tip * a1.sin()));
        pts.push(Vec2::new(
            r_root * (a1 + 0.04 * pitch).cos(),
            r_root * (a1 + 0.04 * pitch).sin(),
        ));
        pts.push(Vec2::new(
            r_root * mid_valley.cos(),
            r_root * mid_valley.sin(),
        ));
    }
    pts
}

fn rotate_mesh_z(mesh: &mut TriMesh, angle_rad: f32) {
    let (s, c) = angle_rad.sin_cos();
    for v in &mut mesh.positions {
        let x = v[0] * c - v[1] * s;
        let y = v[0] * s + v[1] * c;
        v[0] = x;
        v[1] = y;
    }
}

/// Build a clean, explanatory, Teenage-Engineering-inspired FOC motor driver PCB assembly.
/// Visualizes: center shaft encoder/MCU, 3x120-deg inverter phase stages + copper outputs,
/// DC-bus filter block (Electric Blue), and DC power header (Instrument Yellow).
fn build_driver_board_part(
    design: &ActuatorDesign,
    housing_inner_r: f32,
    z_pcb_bot: f32,
    z_pcb_top: f32,
    driver_bay_mm: f32,
) -> GeneratedPart {
    let m = &design.motor;
    let pcb_or = (housing_inner_r - 1.5)
        .min(0.5 * m.stator_od_mm + 1.0)
        .max(18.0);
    let scale = (pcb_or / 36.0).clamp(0.65, 1.5);

    // 1. Matte sage-emerald PCB disc with crisp proportions
    let pcb_mesh = solid_cylinder(0.0, 0.0, pcb_or, z_pcb_bot, z_pcb_top, 64);

    // 2. Center Control & Shaft Sensor (carbon IC + yellow alignment marker) + 3 Inverter Stage blocks (120 deg apart)
    let mut logic_and_stages = TriMesh::empty();
    let enc_sensor = solid_box(
        0.0,
        0.0,
        7.5 * scale,
        7.5 * scale,
        z_pcb_top + 0.04,
        z_pcb_top + 1.4,
        0.0,
    );
    logic_and_stages.append_translated(&enc_sensor, [0.0, 0.0, 0.0]);

    let mcu_block = solid_box(
        0.0,
        0.0,
        10.5 * scale,
        10.5 * scale,
        z_pcb_bot - 1.8,
        z_pcb_bot - 0.04,
        std::f32::consts::FRAC_PI_4,
    );
    logic_and_stages.append_translated(&mcu_block, [0.0, 0.0, 0.0]);

    let mut phase_bars = TriMesh::empty();
    let stage_h = (driver_bay_mm * 0.34).clamp(2.2, 3.6);
    for phase in 0..3 {
        let ang = std::f32::consts::TAU * (phase as f32) / 3.0;
        // 3-phase power stage block
        let r_stage = pcb_or * 0.52;
        let stage = solid_box(
            r_stage * ang.cos(),
            r_stage * ang.sin(),
            8.5 * scale,
            10.5 * scale,
            z_pcb_bot - stage_h,
            z_pcb_bot - 0.04,
            ang,
        );
        logic_and_stages.append_translated(&stage, [0.0, 0.0, 0.0]);

        // Signal Orange copper phase bus bar extending toward stator windings
        let r_bus = pcb_or * 0.78;
        let bus = solid_box(
            r_bus * ang.cos(),
            r_bus * ang.sin(),
            7.0 * scale,
            4.0 * scale,
            z_pcb_bot - (stage_h * 0.55),
            z_pcb_bot - 0.04,
            ang,
        );
        phase_bars.append_translated(&bus, [0.0, 0.0, 0.0]);
    }

    // 3. Electric Blue DC-bus capacitor bank (clean dual cylindrical filter block)
    let mut dc_bus_mesh = TriMesh::empty();
    let cap_h = (driver_bay_mm * 0.62).clamp(3.8, 6.2);
    let cap_r = (4.0 * scale).clamp(2.6, 5.4);
    for a_deg in [52.0_f32, 72.0] {
        let a = a_deg.to_radians();
        let r_cap = pcb_or * 0.64;
        let cap = solid_cylinder(
            r_cap * a.cos(),
            r_cap * a.sin(),
            cap_r,
            z_pcb_bot - cap_h,
            z_pcb_bot - 0.04,
            24,
        );
        dc_bus_mesh.append_translated(&cap, [0.0, 0.0, 0.0]);
    }

    // 4. Instrument Yellow DC Power & Chalk Data Connector blocks
    let conn_h = (driver_bay_mm * 0.58).clamp(3.6, 5.8);
    let xt_ang = 180.0_f32.to_radians();
    let pwr_conn = solid_box(
        pcb_or * 0.68 * xt_ang.cos(),
        pcb_or * 0.68 * xt_ang.sin(),
        10.0 * scale,
        5.8 * scale,
        z_pcb_bot - conn_h,
        z_pcb_bot - 0.04,
        xt_ang + std::f32::consts::FRAC_PI_2,
    );

    let can_ang = 295.0_f32.to_radians();
    let data_conn = solid_box(
        pcb_or * 0.68 * can_ang.cos(),
        pcb_or * 0.68 * can_ang.sin(),
        8.5 * scale,
        4.4 * scale,
        z_pcb_bot - (conn_h * 0.72),
        z_pcb_bot - 0.04,
        can_ang + std::f32::consts::FRAC_PI_2,
    );

    GeneratedPart {
        role: PartRole::DriverBoard,
        name: PartRole::DriverBoard.display_name().to_string(),
        mesh: pcb_mesh,
        pbr: ([0.34, 0.56, 0.42, 1.0], 0.08, 0.62), // Clean matte sage-green PCB
        hex_color: "#578F6B".to_string(),
        printable_for_stl: false,
        submeshes: vec![
            SubMesh {
                label: "MCU & 3-Phase Inverter".to_string(),
                mesh: logic_and_stages,
                pbr: ([0.16, 0.17, 0.19, 1.0], 0.08, 0.52),
                hex_color: "#292B30".to_string(),
            },
            SubMesh {
                label: "Phase Bus Outputs".to_string(),
                mesh: phase_bars,
                pbr: ([0.98, 0.38, 0.17, 1.0], 0.35, 0.40),
                hex_color: "#FA612B".to_string(),
            },
            SubMesh {
                label: "DC-Link Filter".to_string(),
                mesh: dc_bus_mesh,
                pbr: ([0.20, 0.47, 0.83, 1.0], 0.15, 0.44),
                hex_color: "#3478D4".to_string(),
            },
            SubMesh {
                label: "DC Power Header".to_string(),
                mesh: pwr_conn,
                pbr: ([0.95, 0.78, 0.27, 1.0], 0.05, 0.48),
                hex_color: "#F2C744".to_string(),
            },
            SubMesh {
                label: "CAN Data Header".to_string(),
                mesh: data_conn,
                pbr: ([0.96, 0.95, 0.92, 1.0], 0.05, 0.50),
                hex_color: "#F5F2EB".to_string(),
            },
        ],
    }
}

/// Generate all 12 CAD components for the given `ActuatorDesign`.
pub fn build_assembly(design: &ActuatorDesign, cutaway: bool) -> GeneratedAssembly {
    let report = validate_design(design);
    let dims = &report.dims;
    let g = &design.gearbox;
    let m = &design.motor;
    let h = &design.housing;

    let z_gear_bot = 0.0_f32;
    let z_gear_top = g.face_width_mm.max(2.0);
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let z_carrier_top = z_carrier_bot + h.flange_thickness_mm;

    let z_motor_top = z_gear_bot - h.axial_clearance_mm;
    let rotor_height = m.stator_height_mm + 4.0;
    let z_motor_bot = z_motor_top - rotor_height;

    let driver_bay_mm = (m.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let z_pcb_top = z_motor_bot - h.axial_clearance_mm;
    let z_pcb_bot = z_pcb_top - 1.6;
    let z_endbell_top = z_pcb_bot - driver_bay_mm;
    let z_endbell_bot = z_endbell_top - h.flange_thickness_mm;

    let helix_tan = g.helix_angle_deg.clamp(0.0, 30.0).to_radians().tan();
    let axial_slices = if g.helix_angle_deg.abs() > 0.1 { 10 } else { 1 };
    let arc_deg = if cutaway {
        h.cutaway_arc_deg.clamp(90.0, 330.0)
    } else {
        360.0
    };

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
        z_motor_bot + 2.5,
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
    let housing_outer_r = 0.5 * dims.housing_od_mm;
    let housing_inner_r = 0.5 * dims.housing_id_mm;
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
        extrude_annular_cutaway(&ring_outer, &ring_inner, z_gear_bot, z_gear_top, arc_deg)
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
    let barrel_rz = vec![
        (housing_inner_r, z_endbell_top),
        (housing_outer_r + 2.0, z_endbell_top),
        (housing_outer_r + 2.0, z_endbell_top + 4.0),
        (housing_outer_r, z_endbell_top + 4.0),
        (housing_outer_r, z_gear_bot - 0.05),
        (housing_inner_r, z_gear_bot - 0.05),
    ];
    let barrel_mesh = revolve_profile_rz(&barrel_rz, 72, arc_deg);
    ring_mesh.append_translated(&barrel_mesh, [0.0, 0.0, 0.0]);

    // 4. Planet Carrier & Output Flange + Planet Pins
    let carrier_od_r = (dims.carrier_orbit_radius_mm + 0.5 * g.planet_bore_mm + 3.0)
        .min(housing_inner_r - 4.2)
        .max(dims.carrier_orbit_radius_mm + 4.0);
    let carrier_id_r = (0.5 * g.sun_bore_mm + 4.0)
        .min(carrier_od_r - 4.0)
        .max(4.0);
    let carrier_outer = circle_contour(carrier_od_r, 64);
    let carrier_inner = circle_contour(carrier_id_r, 36);
    let mut carrier_mesh = extrude_annular_contour(
        &carrier_outer,
        &carrier_inner,
        z_carrier_bot,
        z_carrier_top,
        0.0,
        1,
    );
    let boss_outer = circle_contour((0.5 * h.output_bolt_circle_mm + 6.0).min(carrier_od_r), 48);
    let boss_mesh = extrude_annular_contour(
        &boss_outer,
        &carrier_inner,
        z_carrier_top + 0.05,
        z_carrier_top + 3.0,
        0.0,
        1,
    );
    carrier_mesh.append_translated(&boss_mesh, [0.0, 0.0, 0.0]);
    let pin_r = (0.5 * g.planet_bore_mm * 0.62).max(2.5);
    for k in 0..g.num_planets {
        let ang = std::f32::consts::TAU * (k as f32) / (g.num_planets.max(1) as f32);
        let px = dims.carrier_orbit_radius_mm * ang.cos();
        let py = dims.carrier_orbit_radius_mm * ang.sin();
        let pin = solid_cylinder(px, py, pin_r, z_gear_bot + 0.4, z_carrier_bot - 0.05, 24);
        carrier_mesh.append_translated(&pin, [0.0, 0.0, 0.0]);
    }

    // 5. Precision Bearings
    let out_brg_ir = (carrier_od_r + 0.15).min(housing_inner_r - 2.0);
    let out_brg_or = (housing_inner_r - 0.15).max(out_brg_ir + 1.5);
    let out_brg_rz = vec![
        (out_brg_ir, z_carrier_bot),
        (out_brg_or, z_carrier_bot),
        (out_brg_or, z_carrier_top),
        (out_brg_ir, z_carrier_top),
    ];
    let mut bearings_mesh = revolve_profile_rz(&out_brg_rz, 64, arc_deg);

    let rear_brg_ir = (0.5 * g.sun_bore_mm + 0.2).max(3.0);
    let rear_brg_or = (0.5 * m.stator_id_mm * 0.44).max(rear_brg_ir + 2.5);
    let rear_brg_rz = vec![
        (rear_brg_ir, z_endbell_bot + 0.4),
        (rear_brg_or, z_endbell_bot + 0.4),
        (rear_brg_or, z_endbell_top - 0.4),
        (rear_brg_ir, z_endbell_top - 0.4),
    ];
    let rear_brg = revolve_profile_rz(&rear_brg_rz, 48, 360.0);
    bearings_mesh.append_translated(&rear_brg, [0.0, 0.0, 0.0]);

    // 6. Fasteners (split so output bolts stay with Planet Carrier and mounting bolts stay with Rear Endbell)
    let mut carrier_fasteners_mesh = TriMesh::empty();
    let out_bolts = h.output_bolt_count.clamp(3, 12);
    let out_bcd_r = (0.5 * h.output_bolt_circle_mm)
        .min(carrier_od_r - 2.0)
        .max(carrier_id_r + 2.0);
    let bolt_r = (0.5 * h.output_bolt_dia_mm).clamp(1.2, 3.0);
    for k in 0..out_bolts {
        let a = std::f32::consts::TAU * (k as f32) / (out_bolts as f32);
        let head = solid_cylinder(
            out_bcd_r * a.cos(),
            out_bcd_r * a.sin(),
            bolt_r * 1.35,
            z_carrier_top + 3.05,
            z_carrier_top + 5.2,
            14,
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
        let head = solid_cylinder(
            mnt_r * a.cos(),
            mnt_r * a.sin(),
            mnt_bolt_r * 1.25,
            z_endbell_bot - 2.4,
            z_endbell_bot - 0.05,
            14,
        );
        endbell_fasteners_mesh.append_translated(&head, [0.0, 0.0, 0.0]);
    }

    // 7. BLDC Stator Core
    let stator_outer = stator_slotted_profile(m.stator_od_mm, m.slot_count);
    let stator_inner = circle_contour(0.5 * m.stator_id_mm.max(8.0), 48);
    let stator_z0 = z_motor_bot + 3.5;
    let stator_z1 = z_motor_top - 1.5;
    let stator_mesh = extrude_annular_contour(
        &stator_outer,
        &stator_inner,
        stator_z0,
        stator_z1,
        0.0,
        1,
    );

    // 8. Copper Windings (3 interleaved phases U, V, W with clean curved coil geometry)
    let w_r_out = (0.5 * m.stator_od_mm - 0.9).max(0.5 * m.stator_id_mm + 2.5);
    let w_r_in = 0.5 * m.stator_id_mm + 1.4;
    let slots = m.slot_count.clamp(6, 72) as usize;
    let slot_arc_deg = (360.0 / slots as f32) * 0.68;
    let coil_proto_bot = sector_arc_block(w_r_in, w_r_out, stator_z0 - 1.7, stator_z0 - 0.05, slot_arc_deg, 4);
    let coil_proto_top = sector_arc_block(w_r_in, w_r_out, stator_z1 + 0.05, stator_z1 + 1.5, slot_arc_deg, 4);
    let mut phase_u = TriMesh::empty();
    let mut phase_v = TriMesh::empty();
    let mut phase_w = TriMesh::empty();
    for s_idx in 0..slots {
        let ang_rad = (360.0 * (s_idx as f32) / (slots as f32)).to_radians();
        let mut c_bot = coil_proto_bot.clone();
        let mut c_top = coil_proto_top.clone();
        rotate_mesh_z(&mut c_bot, ang_rad);
        rotate_mesh_z(&mut c_top, ang_rad);
        let dst = match s_idx % 3 {
            0 => &mut phase_u,
            1 => &mut phase_v,
            _ => &mut phase_w,
        };
        dst.append_translated(&c_bot, [0.0, 0.0, 0.0]);
        dst.append_translated(&c_top, [0.0, 0.0, 0.0]);
    }

    // 9. Outrunner Rotor Bell
    let bell_or = 0.5 * dims.rotor_bell_od_mm;
    let bell_ir = (bell_or - 2.2).max(0.5 * m.stator_od_mm + 2.4);
    let mag_ir = (0.5 * m.stator_od_mm + 0.6).max(4.0);
    let hub_ir = (0.5 * g.sun_bore_mm + 2.5).min(mag_ir - 2.0).max(4.0);
    let rotor_rz = vec![
        (hub_ir, z_motor_bot),
        (bell_or, z_motor_bot),
        (bell_or, z_motor_top),
        (bell_ir, z_motor_top),
        (bell_ir, z_motor_bot + 2.4),
        (hub_ir, z_motor_bot + 2.4),
    ];
    let rotor_mesh = revolve_profile_rz(&rotor_rz, 64, arc_deg);

    // 10. Alternating North (Electric Blue) & South (Signal Red) Magnet Poles (clean curved arcs)
    let poles = (m.pole_pairs.clamp(6, 24) * 2) as usize;
    let pole_arc_deg = (360.0 / poles as f32) * 0.74;
    let pole_proto = sector_arc_block(mag_ir, bell_ir - 0.08, z_motor_bot + 2.5, z_motor_top - 0.6, pole_arc_deg, 4);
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

    // 11. FOC Motor Driver Board (PCB + MOSFETs + MCU + Encoder + DC Caps + Connectors)
    let driver_part =
        build_driver_board_part(design, housing_inner_r, z_pcb_bot, z_pcb_top, driver_bay_mm);

    // 12. Rear Endbell (protective driver cover + bearing housing)
    let end_ir = rear_brg_or + 0.15;
    let end_or = housing_outer_r + 2.0;
    let endbell_rz = vec![
        (end_ir, z_endbell_bot),
        (end_or, z_endbell_bot),
        (end_or, z_endbell_top),
        (housing_inner_r - 0.1, z_endbell_top),
        (housing_inner_r - 0.1, z_endbell_top + 2.0),
        (0.5 * m.stator_id_mm - 0.2, z_endbell_top + 2.0),
        (0.5 * m.stator_id_mm - 0.2, z_endbell_bot + 2.0),
        (end_ir, z_endbell_bot + 2.0),
    ];
    let endbell_mesh = revolve_profile_rz(&endbell_rz, 64, arc_deg);

    let sun_pbr = ([0.95, 0.78, 0.27, 1.0], 0.55, 0.36);
    let planet_pbr = ([0.88, 0.74, 0.32, 1.0], 0.62, 0.34);
    let housing_pbr = ([0.85, 0.84, 0.80, 1.0], 0.35, 0.55);
    let carrier_pbr = ([0.57, 0.71, 0.61, 1.0], 0.38, 0.48);
    let steel_pbr = ([0.36, 0.38, 0.42, 1.0], 0.82, 0.32);
    let stator_pbr = ([0.34, 0.36, 0.39, 1.0], 0.55, 0.52);
    let copper_pbr = ([0.98, 0.38, 0.17, 1.0], 0.65, 0.34);
    let rotor_pbr = ([0.22, 0.24, 0.27, 1.0], 0.50, 0.42);
    let north_pbr = ([0.20, 0.47, 0.83, 1.0], 0.25, 0.45);
    let south_pbr = ([0.85, 0.30, 0.27, 1.0], 0.25, 0.45);

    let parts = vec![
        GeneratedPart {
            role: PartRole::SunGear,
            name: PartRole::SunGear.display_name().to_string(),
            mesh: sun_mesh,
            pbr: sun_pbr,
            hex_color: "#F2C744".to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::PlanetGear,
            name: PartRole::PlanetGear.display_name().to_string(),
            mesh: planet_mesh,
            pbr: planet_pbr,
            hex_color: "#E0BD52".to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::RingHousing,
            name: PartRole::RingHousing.display_name().to_string(),
            mesh: ring_mesh,
            pbr: housing_pbr,
            hex_color: design.housing_material.hex_color().to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::PlanetCarrier,
            name: PartRole::PlanetCarrier.display_name().to_string(),
            mesh: carrier_mesh,
            pbr: carrier_pbr,
            hex_color: "#91B69B".to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::Bearings,
            name: PartRole::Bearings.display_name().to_string(),
            mesh: bearings_mesh,
            pbr: steel_pbr,
            hex_color: "#5C616B".to_string(),
            printable_for_stl: false,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::Fasteners,
            name: PartRole::Fasteners.display_name().to_string(),
            mesh: carrier_fasteners_mesh,
            pbr: ([0.58, 0.60, 0.64, 1.0], 0.85, 0.28),
            hex_color: "#9499A3".to_string(),
            printable_for_stl: false,
            submeshes: vec![SubMesh {
                label: "Mounting Fasteners".to_string(),
                mesh: endbell_fasteners_mesh,
                pbr: ([0.58, 0.60, 0.64, 1.0], 0.85, 0.28),
                hex_color: "#9499A3".to_string(),
            }],
        },
        GeneratedPart {
            role: PartRole::StatorCore,
            name: PartRole::StatorCore.display_name().to_string(),
            mesh: stator_mesh,
            pbr: stator_pbr,
            hex_color: "#575C63".to_string(),
            printable_for_stl: false,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::CopperWindings,
            name: PartRole::CopperWindings.display_name().to_string(),
            mesh: phase_u,
            pbr: copper_pbr,
            hex_color: "#FA612B".to_string(),
            printable_for_stl: false,
            submeshes: vec![
                SubMesh {
                    label: "Phase V".to_string(),
                    mesh: phase_v,
                    pbr: copper_pbr,
                    hex_color: "#FA612B".to_string(),
                },
                SubMesh {
                    label: "Phase W".to_string(),
                    mesh: phase_w,
                    pbr: copper_pbr,
                    hex_color: "#FA612B".to_string(),
                },
            ],
        },
        GeneratedPart {
            role: PartRole::RotorBell,
            name: PartRole::RotorBell.display_name().to_string(),
            mesh: rotor_mesh,
            pbr: rotor_pbr,
            hex_color: "#383D45".to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
        GeneratedPart {
            role: PartRole::MagnetPoles,
            name: PartRole::MagnetPoles.display_name().to_string(),
            mesh: north_poles,
            pbr: north_pbr,
            hex_color: "#3478D4".to_string(),
            printable_for_stl: false,
            submeshes: vec![SubMesh {
                label: "South Poles".to_string(),
                mesh: south_poles,
                pbr: south_pbr,
                hex_color: "#D94D45".to_string(),
            }],
        },
        driver_part,
        GeneratedPart {
            role: PartRole::RearEndbell,
            name: PartRole::RearEndbell.display_name().to_string(),
            mesh: endbell_mesh,
            pbr: housing_pbr,
            hex_color: design.housing_material.hex_color().to_string(),
            printable_for_stl: true,
            submeshes: Vec::new(),
        },
    ];

    GeneratedAssembly {
        parts,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_motor_bot,
        z_motor_top,
    }
}

/// Build a single watertight magnet pole arc segment prototype (plus its angular width in degrees)
/// so the 3D viewport can spin individual N/S poles smoothly through the cutaway rotor window.
pub fn build_single_magnet_pole(design: &ActuatorDesign) -> (TriMesh, f32) {
    let report = validate_design(design);
    let m = &design.motor;
    let h = &design.housing;

    let z_motor_top = -h.axial_clearance_mm;
    let z_motor_bot = z_motor_top - (m.stator_height_mm + 4.0);
    let bell_or = 0.5 * report.dims.rotor_bell_od_mm;
    let bell_ir = (bell_or - 2.2).max(0.5 * m.stator_od_mm + 2.4);
    let mag_ir = (0.5 * m.stator_od_mm + 0.6).max(4.0);

    let poles = (m.pole_pairs.clamp(6, 24) * 2) as usize;
    let pole_arc_deg = (360.0 / poles as f32) * 0.74;
    let proto = sector_arc_block(
        mag_ir,
        bell_ir - 0.08,
        z_motor_bot + 2.5,
        z_motor_top - 0.6,
        pole_arc_deg,
        4,
    );
    (proto, pole_arc_deg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::DesignPreset;

    #[test]
    fn all_presets_generate_watertight_meshes_full_and_cutaway() {
        for preset in DesignPreset::ALL {
            let design = preset.build();
            for cutaway in [false, true] {
                let asm = build_assembly(&design, cutaway);
                assert_eq!(asm.parts.len(), 12);
                for part in &asm.parts {
                    let diag = part.mesh.verify_watertight().unwrap_or_else(|e| {
                        panic!(
                            "Part {:?} (preset {:?}, cutaway={}) failed watertight check: {:?}",
                            part.role, preset, cutaway, e
                        )
                    });
                    assert!(diag.triangle_count >= 12);
                    for sub in &part.submeshes {
                        sub.mesh
                            .verify_watertight()
                            .unwrap_or_else(|e| panic!("Submesh {} failed: {:?}", sub.label, e));
                    }
                }
            }
        }
    }

    #[test]
    fn helical_gear_generates_watertight_meshes() {
        let mut design = DesignPreset::Qdd36R8.build();
        design.gearbox.helix_angle_deg = 15.0;
        let asm = build_assembly(&design, false);
        for part in &asm.parts {
            part.mesh
                .verify_watertight()
                .expect("helical assembly part must be watertight");
        }
    }
}
