use super::params::{ActuatorDesign, GearboxSpec, StatorTopology};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IssueSeverity {
    Warning,
    Error,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ValidationIssue {
    pub severity: IssueSeverity,
    pub title: String,
    pub detail: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DerivedDimensions {
    pub gear_ratio: f32,
    pub sun_pitch_dia_mm: f32,
    pub planet_pitch_dia_mm: f32,
    pub ring_pitch_dia_mm: f32,
    pub sun_root_dia_mm: f32,
    pub planet_root_dia_mm: f32,
    pub planet_tip_dia_mm: f32,
    pub ring_root_dia_mm: f32,
    pub carrier_orbit_radius_mm: f32,
    pub planet_tip_clearance_mm: f32,
    pub rotor_bell_od_mm: f32,
    pub housing_id_mm: f32,
    pub housing_od_mm: f32,
    pub total_length_mm: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MassBreakdown {
    pub sun_gear_g: f32,
    pub planets_total_g: f32,
    pub ring_housing_g: f32,
    pub carrier_g: f32,
    pub bearings_g: f32,
    pub fasteners_g: f32,
    pub stator_g: f32,
    pub windings_g: f32,
    pub rotor_bell_g: f32,
    pub magnets_g: f32,
    pub driver_board_g: f32,
    pub rear_endbell_g: f32,
    pub total_mass_g: f32,
    pub rotor_inertia_kg_m2: f32,
    pub reflected_inertia_kg_m2: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ValidationReport {
    pub issues: Vec<ValidationIssue>,
    pub dims: DerivedDimensions,
    pub mass: MassBreakdown,
}

impl ValidationReport {
    pub fn has_errors(&self) -> bool {
        self.issues
            .iter()
            .any(|i| i.severity == IssueSeverity::Error)
    }

    pub fn is_clean(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Compute derived dimensions, mass/inertia estimates, and geometric/mechanical validation checks
/// across all modular gearbox & stator topologies.
pub fn validate_design(design: &ActuatorDesign) -> ValidationReport {
    let m = &design.motor;
    let h = &design.housing;

    // Outrunner radial build: stator_od + 2*(airgap 0.6 + magnet 2.2 + rotor_shell 2.2)
    let rotor_bell_od = m.stator_od_mm + 10.0;
    let driver_bay_mm = (m.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let rotor_bell_height = m.rotor_bell_height_mm();
    let gear_face_total = design.gearbox.face_width_total_mm();

    let mut issues = Vec::new();
    let (
        gear_ratio,
        sun_pitch,
        planet_pitch,
        ring_pitch,
        sun_root,
        planet_root,
        planet_tip,
        ring_root,
        orbit_r,
        gear_clearance_mm,
        housing_id,
    ) = match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let mod_mm = g.module_mm.max(0.1);
            let sun_p = mod_mm * g.sun_teeth as f32;
            let planet_p = mod_mm * g.planet_teeth as f32;
            let ring_p = mod_mm * g.ring_teeth as f32;
            let s_root = g.sun_root_dia_mm();
            let p_root = g.planet_root_dia_mm();
            let p_tip = planet_p + 2.0 * mod_mm * (1.0 + g.profile_shift_planet);
            let r_root = g.ring_root_dia_mm();
            let orb = 0.5 * (sun_p + planet_p);
            let tip_clr = if g.num_planets > 1 {
                let center_dist = 2.0 * orb * (std::f32::consts::PI / g.num_planets as f32).sin();
                center_dist - p_tip
            } else {
                planet_p
            };

            let h_id = (r_root + 1.0).max(rotor_bell_od + 3.0);

            if g.sun_teeth < 8 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Sun tooth count too small".to_string(),
                    detail: format!(
                        "Sun has {} teeth; minimum practical pinion is 8 teeth.",
                        g.sun_teeth
                    ),
                });
            }
            if g.planet_teeth < 8 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Planet tooth count too small".to_string(),
                    detail: format!("Planet has {} teeth; minimum is 8 teeth.", g.planet_teeth),
                });
            }
            let expected_ring = g.sun_teeth + 2 * g.planet_teeth;
            if g.ring_teeth != expected_ring {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Planetary center-distance mismatch".to_string(),
                    detail: format!(
                        "Ring teeth Z_r ({}) must equal Z_s + 2*Z_p ({}).",
                        g.ring_teeth, expected_ring
                    ),
                });
            }
            if g.num_planets == 0 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Zero planets configured".to_string(),
                    detail: "At least 1 planet gear is required (3+ recommended for load sharing)."
                        .to_string(),
                });
            } else if !(g.sun_teeth + g.ring_teeth).is_multiple_of(g.num_planets) {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Equal-spacing assembly condition failed".to_string(),
                    detail: format!(
                        "(Z_s + Z_r) = {} is not divisible by N_p = {}; planets cannot mesh symmetrically.",
                        g.sun_teeth + g.ring_teeth,
                        g.num_planets
                    ),
                });
            }
            if g.num_planets > 1 && tip_clr <= 0.25 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Adjacent planet gears collide".to_string(),
                    detail: format!(
                        "Planet tip-to-tip clearance is {:.2} mm (need > 0.25 mm). Reduce planet teeth or num_planets.",
                        tip_clr
                    ),
                });
            }
            let alpha_rad = g.pressure_angle_deg.to_radians();
            let sin_a = alpha_rad.sin().max(0.1);
            let min_no_undercut = 2.0 / (sin_a * sin_a);
            let sun_eff = g.sun_teeth as f32 + 2.0 * g.profile_shift_sun / (sin_a * sin_a);
            if sun_eff < min_no_undercut - 0.5 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Sun gear tooth undercut risk".to_string(),
                    detail: format!(
                        "Z_s={} with x_s={:.2} is below undercut limit ({:.1}). Increase sun teeth or profile shift.",
                        g.sun_teeth, g.profile_shift_sun, min_no_undercut
                    ),
                });
            }
            if s_root - g.sun_bore_mm < 1.6 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Sun gear bore wall too thin".to_string(),
                    detail: format!(
                        "Sun root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 0.8 mm radial wall.",
                        s_root, g.sun_bore_mm
                    ),
                });
            }
            if p_root - g.planet_bore_mm < 2.4 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Planet gear bore wall too thin".to_string(),
                    detail: format!(
                        "Planet root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 1.2 mm radial wall.",
                        p_root, g.planet_bore_mm
                    ),
                });
            }
            if rotor_bell_od > r_root + 1.5 && h_id > r_root + 4.0 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Motor OD wider than ring gear".to_string(),
                    detail: format!(
                        "Rotor bell OD ({:.1} mm) exceeds ring root ({:.1} mm); housing stepped up to {:.1} mm.",
                        rotor_bell_od,
                        r_root,
                        h_id + 2.0 * h.wall_thickness_mm
                    ),
                });
            }
            if h.output_bolt_circle_mm * 0.5 > orb + g.planet_bore_mm * 0.4 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Output bolt circle may overlap planet pins".to_string(),
                    detail: format!(
                        "Output BCD ({:.1} mm) is close to planet orbit diameter ({:.1} mm).",
                        h.output_bolt_circle_mm,
                        orb * 2.0
                    ),
                });
            }

            (
                g.gear_ratio(),
                sun_p,
                planet_p,
                ring_p,
                s_root,
                p_root,
                p_tip,
                r_root,
                orb,
                tip_clr,
                h_id,
            )
        }
        GearboxSpec::Cycloidal(c) => {
            let pin_circle_d = 2.0 * c.pin_circle_radius_mm;
            let disc_max_od = 2.0 * (c.pin_circle_radius_mm - c.roller_radius_mm);
            let ring_outer_seat = c.min_housing_id_mm();
            let h_id = ring_outer_seat.max(rotor_bell_od + 3.0);

            let pin_chord =
                2.0 * c.pin_circle_radius_mm * (std::f32::consts::PI / c.pin_count.max(3) as f32).sin();
            let roller_clr = pin_chord - 2.0 * c.roller_radius_mm;
            let curvature_k1 = c.profile_curvature_ratio();
            let disc_hole_r = c.disc_output_hole_radius_mm();
            let hole_inner_r = 0.5 * c.output_pin_circle_mm - disc_hole_r;
            let hole_outer_r = 0.5 * c.output_pin_circle_mm + disc_hole_r;
            let cam_outer_r = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm;
            let lobe_valley_r = c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm;

            if c.num_lobes < 5 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Too few cycloidal lobes".to_string(),
                    detail: format!("Lobes N={} must be at least 5.", c.num_lobes),
                });
            }
            if c.pin_count != c.num_lobes + 1 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Cycloid pin-lobe count mismatch".to_string(),
                    detail: format!(
                        "Ring pins ({}) must equal lobes + 1 ({}) for single-stage cycloidal indexing.",
                        c.pin_count,
                        c.num_lobes + 1
                    ),
                });
            }
            if curvature_k1 >= 0.88 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Cycloid lobe cusp / undercutting".to_string(),
                    detail: format!(
                        "Curvature factor e*Z/Rp = {:.2} >= 0.88 produces sharp cusps. Reduce eccentricity or increase R_p.",
                        curvature_k1
                    ),
                });
            } else if curvature_k1 >= 0.72 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "High cycloidal pressure angle".to_string(),
                    detail: format!(
                        "Curvature factor e*Z/Rp = {:.2} (recommended < 0.72 for smooth roller contact).",
                        curvature_k1
                    ),
                });
            }
            if roller_clr <= 0.3 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Outer ring rollers collide".to_string(),
                    detail: format!(
                        "Clearance between adjacent ring pins is {:.2} mm (need > 0.3 mm).",
                        roller_clr
                    ),
                });
            }
            let min_rho = c.min_profile_curvature_radius_mm();
            let eff_roller_r = c.roller_radius_mm + 0.5 * c.backlash_mm;
            if eff_roller_r >= min_rho * 0.96 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Roller radius causes cycloid lobe undercutting".to_string(),
                    detail: format!(
                        "Effective roller radius ({:.2} mm) reaches/exceeds epitrochoid curvature radius ({:.2} mm). Reduce roller radius or eccentricity.",
                        eff_roller_r, min_rho
                    ),
                });
            }
            if c.cam_bearing_od_mm - c.input_bore_mm < 3.0 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Eccentric cam wall too thin".to_string(),
                    detail: format!(
                        "Cam bearing OD ({:.1} mm) minus input bore ({:.1} mm) is below 3.0 mm radial allowance.",
                        c.cam_bearing_od_mm, c.input_bore_mm
                    ),
                });
            }
            if hole_inner_r - cam_outer_r < 1.6 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Output holes break into eccentric bore".to_string(),
                    detail: format!(
                        "Radial web between cam bore and output pin holes is {:.2} mm (need >= 1.6 mm).",
                        hole_inner_r - cam_outer_r
                    ),
                });
            }
            if lobe_valley_r - hole_outer_r < 1.6 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Output holes break through cycloid lobes".to_string(),
                    detail: format!(
                        "Outer web between output pin holes and lobe roots is {:.2} mm (need >= 1.6 mm).",
                        lobe_valley_r - hole_outer_r
                    ),
                });
            }
            if c.output_pin_count < 3 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Too few output carrier pins".to_string(),
                    detail: "At least 3 output pins are required to transmit torque.".to_string(),
                });
            } else {
                let hole_chord = c.output_pin_circle_mm
                    * (std::f32::consts::PI / c.output_pin_count as f32).sin();
                if hole_chord - 2.0 * disc_hole_r < 1.4 {
                    issues.push(ValidationIssue {
                        severity: IssueSeverity::Error,
                        title: "Adjacent output pin holes overlap".to_string(),
                        detail: format!(
                            "Web between adjacent output holes is {:.2} mm (need >= 1.4 mm).",
                            hole_chord - 2.0 * disc_hole_r
                        ),
                    });
                }
            }
            if c.disc_count == 1 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Single-disc eccentric unbalance".to_string(),
                    detail: "Using 1 cycloidal disc introduces centrifugal vibration at speed; 2 discs is dynamically balanced."
                        .to_string(),
                });
            }
            if rotor_bell_od > ring_outer_seat + 1.5 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Motor OD wider than pin ring".to_string(),
                    detail: format!(
                        "Rotor bell OD ({:.1} mm) exceeds pin housing ID ({:.1} mm); barrel stepped up.",
                        rotor_bell_od, ring_outer_seat
                    ),
                });
            }

            (
                c.gear_ratio(),
                c.cam_bearing_od_mm,
                disc_max_od,
                pin_circle_d,
                c.cam_bearing_od_mm,
                disc_max_od - 2.0 * c.eccentricity_mm,
                disc_max_od,
                pin_circle_d + 2.0 * c.roller_radius_mm,
                c.eccentricity_mm,
                roller_clr,
                h_id,
            )
        }
    };

    let housing_od = housing_id + 2.0 * h.wall_thickness_mm;
    let total_length = h.flange_thickness_mm * 2.0
        + rotor_bell_height
        + gear_face_total
        + driver_bay_mm
        + h.axial_clearance_mm * 4.0;

    // Shared + topology-specific stator validations
    if m.stator_id_mm >= m.stator_od_mm - 6.0 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Invalid stator radial geometry".to_string(),
            detail: "Stator ID must be at least 6 mm smaller than Stator OD.".to_string(),
        });
    }
    let radial_span = 0.5 * (m.stator_od_mm - m.stator_id_mm);
    match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Non-symmetric 3-phase slot count".to_string(),
                    detail: format!(
                        "Slot count {} must be a multiple of 3 for balanced 3-phase windings.",
                        m.slot_count
                    ),
                });
            }
        }
        StatorTopology::DistributedWound {
            coil_pitch_slots,
            end_turn_overhang_mm,
            ..
        } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Non-symmetric 3-phase slot count".to_string(),
                    detail: format!(
                        "Distributed stator slot count {} must be divisible by 3.",
                        m.slot_count
                    ),
                });
            }
            if *coil_pitch_slots < 2 || *coil_pitch_slots > (m.slot_count / 2).max(2) {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Invalid distributed coil span".to_string(),
                    detail: format!(
                        "Coil pitch {} slots must be in [2, {}] for slot count {}.",
                        coil_pitch_slots,
                        m.slot_count / 2,
                        m.slot_count
                    ),
                });
            }
            if *end_turn_overhang_mm > m.stator_height_mm * 0.9 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Warning,
                    title: "Long distributed end-turn overhang".to_string(),
                    detail: "End-turn overhang approaches stack height, adding extra axial length."
                        .to_string(),
                });
            }
        }
        StatorTopology::ToroidalWound {
            yoke_thickness_mm,
            radial_build_mm,
        } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Non-symmetric toroidal phase grouping".to_string(),
                    detail: format!(
                        "Toroidal coil count {} must be divisible by 3.",
                        m.slot_count
                    ),
                });
            }
            if yoke_thickness_mm + 2.0 * radial_build_mm > radial_span + 0.2 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Toroidal core + coil build exceeds stator annulus".to_string(),
                    detail: format!(
                        "Yoke ({:.1} mm) + 2*wire build ({:.1} mm) exceeds radial annulus ({:.1} mm).",
                        yoke_thickness_mm,
                        2.0 * radial_build_mm,
                        radial_span
                    ),
                });
            }
            let inner_wind_dia = m.effective_inner_bore_mm();
            let shaft_hub_need = design.gearbox.input_bore_mm() + 4.5;
            if inner_wind_dia <= shaft_hub_need {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Toroidal inner turns foul shaft hub".to_string(),
                    detail: format!(
                        "Effective winding ID ({:.1} mm) must exceed shaft hub ({:.1} mm).",
                        inner_wind_dia, shaft_hub_need
                    ),
                });
            }
        }
        StatorTopology::Slotless {
            winding_thickness_mm,
            ..
        } => {
            if *winding_thickness_mm >= radial_span - 1.5 {
                issues.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    title: "Slotless winding leaves insufficient back-iron".to_string(),
                    detail: format!(
                        "Airgap winding thickness ({:.1} mm) leaves < 1.5 mm back-iron lamination.",
                        winding_thickness_mm
                    ),
                });
            }
        }
    }

    let dims = DerivedDimensions {
        gear_ratio,
        sun_pitch_dia_mm: sun_pitch,
        planet_pitch_dia_mm: planet_pitch,
        ring_pitch_dia_mm: ring_pitch,
        sun_root_dia_mm: sun_root,
        planet_root_dia_mm: planet_root,
        planet_tip_dia_mm: planet_tip,
        ring_root_dia_mm: ring_root,
        carrier_orbit_radius_mm: orbit_r,
        planet_tip_clearance_mm: gear_clearance_mm,
        rotor_bell_od_mm: rotor_bell_od,
        housing_id_mm: housing_id,
        housing_od_mm: housing_od,
        total_length_mm: total_length,
    };

    let mass = estimate_mass_breakdown(design, &dims);

    ValidationReport { issues, dims, mass }
}

fn annulus_volume_cm3(od_mm: f32, id_mm: f32, height_mm: f32) -> f32 {
    let r_out = (od_mm * 0.5).max(0.0);
    let r_in = (id_mm * 0.5).max(0.0).min(r_out);
    let area_mm2 = std::f32::consts::PI * (r_out * r_out - r_in * r_in);
    (area_mm2 * height_mm.max(0.0)) / 1000.0
}

fn estimate_mass_breakdown(design: &ActuatorDesign, dims: &DerivedDimensions) -> MassBreakdown {
    let m = &design.motor;
    let h = &design.housing;

    let gear_rho = design.gear_material.density_g_cm3();
    let housing_rho = design.housing_material.density_g_cm3();
    let carrier_rho = design.carrier_material.density_g_cm3();

    let gear_face_total = design.gearbox.face_width_total_mm();
    let (
        sun_gear_g,
        planets_total_g,
        ring_housing_g,
        carrier_g,
        extra_bearings_vol,
        input_inertia_extra,
        output_elements_inertia,
    ) = match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let sun_vol =
                annulus_volume_cm3(dims.sun_pitch_dia_mm, g.sun_bore_mm, g.face_width_mm);
            let sun_g = sun_vol * gear_rho;
            let single_planet_vol =
                annulus_volume_cm3(dims.planet_pitch_dia_mm, g.planet_bore_mm, g.face_width_mm);
            let planets_g = single_planet_vol * gear_rho * g.num_planets as f32;

            let ring_shell_vol = annulus_volume_cm3(
                dims.housing_od_mm,
                dims.ring_pitch_dia_mm,
                g.face_width_mm + h.axial_clearance_mm,
            ) + annulus_volume_cm3(
                dims.housing_od_mm,
                dims.housing_id_mm,
                m.rotor_bell_height_mm() + 2.0,
            );
            let ring_g = ring_shell_vol * housing_rho;

            let carrier_plate_vol = annulus_volume_cm3(
                dims.carrier_orbit_radius_mm * 2.0 + g.planet_bore_mm,
                g.sun_bore_mm + 4.0,
                h.flange_thickness_mm,
            ) * 0.72;
            let pins_vol = annulus_volume_cm3(g.planet_bore_mm * 0.65, 0.0, g.face_width_mm)
                * g.num_planets as f32;
            let car_g = carrier_plate_vol * carrier_rho + pins_vol * 7.85;

            let p_brg =
                annulus_volume_cm3(g.planet_bore_mm, g.planet_bore_mm * 0.62, g.face_width_mm)
                    * 0.65
                    * g.num_planets as f32;
            let r_sun_m = dims.sun_pitch_dia_mm * 0.5e-3;
            let j_sun = 0.5 * (sun_g * 1e-3) * r_sun_m * r_sun_m;
            let r_car_m = (dims.carrier_orbit_radius_mm * 1e-3).max(0.01);
            let j_out = 0.5 * ((car_g + planets_g) * 1e-3) * r_car_m * r_car_m;
            (sun_g, planets_g, ring_g, car_g, p_brg, j_sun, j_out)
        }
        GearboxSpec::Cycloidal(c) => {
            let cam_vol =
                annulus_volume_cm3(c.cam_bearing_od_mm, c.input_bore_mm, gear_face_total);
            let cam_g = cam_vol * gear_rho;

            // Cycloid disc solid fraction ~0.78 after subtracting output pin holes & cam bore
            let disc_vol = annulus_volume_cm3(
                dims.planet_pitch_dia_mm * 0.96,
                c.cam_bearing_od_mm + 2.0 * c.eccentricity_mm,
                c.disc_thickness_mm,
            ) * 0.78;
            let discs_g = disc_vol * gear_rho * c.disc_count.clamp(1, 2) as f32;

            let pin_ring_vol =
                annulus_volume_cm3(c.roller_radius_mm * 2.0, 0.0, gear_face_total)
                    * c.pin_count as f32;
            let shell_vol = annulus_volume_cm3(
                dims.housing_od_mm,
                dims.housing_id_mm,
                gear_face_total + h.axial_clearance_mm + m.rotor_bell_height_mm() + 2.0,
            );
            let ring_g = shell_vol * housing_rho + pin_ring_vol * 7.85;

            let flange_vol = annulus_volume_cm3(
                c.output_pin_circle_mm + c.output_pin_dia_mm + 8.0,
                c.input_bore_mm + 4.0,
                h.flange_thickness_mm,
            );
            let out_pins_vol =
                annulus_volume_cm3(c.output_pin_dia_mm, 0.0, gear_face_total)
                    * c.output_pin_count as f32;
            let car_g = flange_vol * carrier_rho + out_pins_vol * 7.85;

            let cam_brg = annulus_volume_cm3(
                c.cam_bearing_od_mm,
                c.cam_bearing_od_mm * 0.65,
                gear_face_total,
            ) * 0.65;
            let r_cam_m = c.cam_bearing_od_mm * 0.5e-3;
            let r_disc_m = dims.planet_pitch_dia_mm * 0.5e-3;
            let e_m = c.eccentricity_mm * 1e-3;
            // Eccentric cam + orbiting disc translation inertia reflected onto motor input shaft:
            let j_cam = 0.5 * (cam_g * 1e-3) * r_cam_m * r_cam_m + (discs_g * 1e-3) * e_m * e_m;
            let j_out = 0.5 * ((car_g + discs_g) * 1e-3) * r_disc_m * r_disc_m * 0.6;
            (cam_g, discs_g, ring_g, car_g, cam_brg, j_cam, j_out)
        }
    };

    // Stator lamination steel & copper windings scaled by active topology fill factors
    let (core_fill, copper_fill) = m.stator_topology.core_and_copper_fill();
    let stator_vol = annulus_volume_cm3(m.stator_od_mm, m.stator_id_mm, m.stator_height_mm);
    let stator_g = stator_vol * (core_fill * 7.65);
    let overhang_factor = 1.0 + (m.stator_topology.axial_overhang_mm() * 1.4) / m.stator_height_mm.max(4.0);
    let windings_g = stator_vol * (copper_fill * 8.96 * overhang_factor);

    // Outrunner rotor bell & NdFeB magnet poles
    let bell_h = m.rotor_bell_height_mm();
    let bore_in = design.gearbox.input_bore_mm();
    let bell_shell_vol =
        annulus_volume_cm3(dims.rotor_bell_od_mm, dims.rotor_bell_od_mm - 4.4, bell_h - 1.5)
            + annulus_volume_cm3(dims.rotor_bell_od_mm, bore_in + 6.0, 2.5) * 0.75;
    let magnet_vol = annulus_volume_cm3(m.stator_od_mm + 5.6, m.stator_od_mm + 1.2, m.stator_height_mm);
    let rotor_bell_g = bell_shell_vol * 2.81;
    let magnets_g = magnet_vol * 7.5;

    let out_bearing_vol = annulus_volume_cm3(
        dims.housing_id_mm - 0.5,
        (dims.housing_id_mm - 8.5).max(12.0),
        h.flange_thickness_mm,
    ) * 0.65;
    let rear_bearing_vol = annulus_volume_cm3(
        (m.effective_inner_bore_mm() * 0.48).max(12.0),
        bore_in + 2.0,
        h.flange_thickness_mm,
    ) * 0.65;
    let bearings_g = (out_bearing_vol + rear_bearing_vol + extra_bearings_vol) * 7.81;

    let bolt_count = (h.mounting_bolt_count + h.output_bolt_count) as f32;
    let fasteners_g = bolt_count * 1.45;

    let pcb_area_cm2 =
        std::f32::consts::PI * ((m.stator_od_mm * 0.46).powi(2) - 25.0).max(4.0) / 100.0;
    let driver_board_g = (pcb_area_cm2 * 0.16 * 1.85 + 14.0).max(12.0);

    let rear_endbell_vol =
        annulus_volume_cm3(dims.housing_od_mm, m.stator_id_mm * 0.5, h.flange_thickness_mm) * 0.85;
    let rear_endbell_g = rear_endbell_vol * housing_rho;

    let total_mass_g = sun_gear_g
        + planets_total_g
        + ring_housing_g
        + carrier_g
        + bearings_g
        + fasteners_g
        + stator_g
        + windings_g
        + rotor_bell_g
        + magnets_g
        + driver_board_g
        + rear_endbell_g;

    let r_bell_m = (dims.rotor_bell_od_mm * 0.5) * 1e-3;
    let r_in_m = (m.stator_od_mm * 0.5) * 1e-3;
    let rotor_inertia_kg_m2 = 0.5
        * ((rotor_bell_g + magnets_g) * 1e-3)
        * (r_bell_m * r_bell_m + r_in_m * r_in_m)
        + input_inertia_extra;

    let ratio = dims.gear_ratio;
    let reflected_inertia_kg_m2 = rotor_inertia_kg_m2 * ratio * ratio + output_elements_inertia;

    MassBreakdown {
        sun_gear_g,
        planets_total_g,
        ring_housing_g,
        carrier_g,
        bearings_g,
        fasteners_g,
        stator_g,
        windings_g,
        rotor_bell_g,
        magnets_g,
        driver_board_g,
        rear_endbell_g,
        total_mass_g,
        rotor_inertia_kg_m2,
        reflected_inertia_kg_m2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::presets::DesignPreset;

    #[test]
    fn all_presets_are_valid() {
        for preset in DesignPreset::ALL {
            let design = preset.build();
            let report = validate_design(&design);
            assert!(
                !report.has_errors(),
                "Preset {:?} unexpectedly failed validation: {:?}",
                preset,
                report.issues
            );
        }
    }

    #[test]
    fn default_qdd36r8_hits_target_envelope() {
        let design = DesignPreset::Qdd36R8.build();
        let report = validate_design(&design);
        assert!((report.dims.gear_ratio - 8.0).abs() < 1e-4);
        assert!(report.dims.planet_tip_clearance_mm > 3.0);
        assert!(report.dims.housing_od_mm > 85.0 && report.dims.housing_od_mm < 110.0);
        assert!(report.mass.total_mass_g > 250.0 && report.mass.total_mass_g < 1200.0);
    }

    #[test]
    fn invalid_planet_count_triggers_collision_error() {
        let mut design = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = design.gearbox {
            g.num_planets = 4;
        }
        let report = validate_design(&design);
        assert!(report.has_errors());
        assert!(report.issues.iter().any(|i| i.title.contains("collide")));
    }

    #[test]
    fn ring_mismatch_is_flagged() {
        let mut design = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = design.gearbox {
            g.auto_sync_ring_teeth = false;
            g.ring_teeth = 104;
        }
        let report = validate_design(&design);
        assert!(report.has_errors());
        assert!(
            report
                .issues
                .iter()
                .any(|i| i.title.contains("center-distance"))
        );
    }

    #[test]
    fn cycloidal_cusp_and_pin_collision_are_flagged() {
        let mut design = DesignPreset::Qdd36C15.build();
        if let GearboxSpec::Cycloidal(ref mut c) = design.gearbox {
            c.eccentricity_mm = 3.2;
        }
        let rep = validate_design(&design);
        assert!(rep.has_errors());
        assert!(rep.issues.iter().any(|i| i.title.contains("cusp")));

        // Reviewer case #3: K1 = 0.859 < 0.88 and roller_clr > 0.3, but roller radius > curvature radius
        let mut undercut = DesignPreset::Qdd36C15.build();
        if let GearboxSpec::Cycloidal(ref mut c) = undercut.gearbox {
            c.num_lobes = 21;
            c.pin_count = 22;
            c.pin_circle_radius_mm = 32.0;
            c.roller_radius_mm = 3.8;
            c.eccentricity_mm = 1.25;
        }
        let urep = validate_design(&undercut);
        assert!(urep.has_errors());
        assert!(urep
            .issues
            .iter()
            .any(|i| i.title.contains("roller") || i.title.contains("undercutting")));
    }

    #[test]
    fn dynamic_scaling_and_ratio_steps_stay_valid() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            let mut design = preset.build();
            for target_od in [68.0_f32, 96.0, 125.0] {
                design.scale_to_outer_diameter(target_od);
                let ratios: &[u32] = match design.gearbox.kind() {
                    crate::design::GearboxKind::Planetary => &[5, 6, 7, 8, 9, 10],
                    crate::design::GearboxKind::Cycloidal => &[9, 13, 15, 19, 25],
                };
                for &ratio in ratios {
                    design.set_gear_ratio_step(ratio);
                    let report = validate_design(&design);
                    assert!(
                        !report.has_errors(),
                        "Preset {:?} OD {target_od} ratio {ratio}:1 failed: {:?}",
                        preset,
                        report.issues
                    );
                    assert!((report.dims.gear_ratio - ratio as f32).abs() < 1e-3);
                }
            }
        }
    }
}
