use super::params::ActuatorDesign;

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

/// Compute derived dimensions, mass/inertia estimates, and geometric/mechanical validation checks.
pub fn validate_design(design: &ActuatorDesign) -> ValidationReport {
    let g = &design.gearbox;
    let m = &design.motor;
    let h = &design.housing;

    let mod_mm = g.module_mm.max(0.1);
    let sun_pitch = mod_mm * g.sun_teeth as f32;
    let planet_pitch = mod_mm * g.planet_teeth as f32;
    let ring_pitch = mod_mm * g.ring_teeth as f32;

    let sun_root = sun_pitch - 2.0 * mod_mm * (1.25 - g.profile_shift_sun);
    let planet_root = planet_pitch - 2.0 * mod_mm * (1.25 - g.profile_shift_planet);
    let planet_tip = planet_pitch + 2.0 * mod_mm * (1.0 + g.profile_shift_planet);
    let ring_root = ring_pitch + 2.0 * mod_mm * (1.25 + g.ring_profile_shift());

    let orbit_r = 0.5 * (sun_pitch + planet_pitch);
    let planet_tip_clearance = if g.num_planets > 1 {
        let center_dist = 2.0 * orbit_r * (std::f32::consts::PI / g.num_planets as f32).sin();
        center_dist - planet_tip
    } else {
        planet_pitch
    };

    // Outrunner radial build: stator_od + 2*(airgap 0.6 + magnet 2.2 + rotor_shell 2.2)
    let rotor_bell_od = m.stator_od_mm + 10.0;
    let housing_id = (ring_root + 1.0).max(rotor_bell_od + 3.0);
    let housing_od = housing_id + 2.0 * h.wall_thickness_mm;

    // Rear endbell sits behind the integrated FOC motor driver board bay
    let driver_bay_mm = (m.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let rotor_bell_height = m.stator_height_mm + 4.5;
    let total_length = h.flange_thickness_mm * 2.0
        + rotor_bell_height
        + g.face_width_mm
        + driver_bay_mm
        + h.axial_clearance_mm * 4.0;

    let dims = DerivedDimensions {
        gear_ratio: g.gear_ratio(),
        sun_pitch_dia_mm: sun_pitch,
        planet_pitch_dia_mm: planet_pitch,
        ring_pitch_dia_mm: ring_pitch,
        sun_root_dia_mm: sun_root,
        planet_root_dia_mm: planet_root,
        planet_tip_dia_mm: planet_tip,
        ring_root_dia_mm: ring_root,
        carrier_orbit_radius_mm: orbit_r,
        planet_tip_clearance_mm: planet_tip_clearance,
        rotor_bell_od_mm: rotor_bell_od,
        housing_id_mm: housing_id,
        housing_od_mm: housing_od,
        total_length_mm: total_length,
    };

    let mut issues = Vec::new();

    if g.sun_teeth < 8 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Sun tooth count too small".to_string(),
            detail: format!("Sun has {} teeth; minimum practical pinion is 8 teeth.", g.sun_teeth),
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
            detail: "At least 1 planet gear is required (3+ recommended for load sharing).".to_string(),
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

    if g.num_planets > 1 && planet_tip_clearance <= 0.25 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Adjacent planet gears collide".to_string(),
            detail: format!(
                "Planet tip-to-tip clearance is {:.2} mm (need > 0.25 mm). Reduce planet teeth or num_planets.",
                planet_tip_clearance
            ),
        });
    }

    let alpha_rad = g.pressure_angle_deg.to_radians();
    let sin_a = alpha_rad.sin().max(0.1);
    let min_no_undercut = 2.0 / (sin_a * sin_a);
    let sun_effective_teeth = g.sun_teeth as f32 + 2.0 * g.profile_shift_sun / (sin_a * sin_a);
    if sun_effective_teeth < min_no_undercut - 0.5 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            title: "Sun gear tooth undercut risk".to_string(),
            detail: format!(
                "Z_s={} with x_s={:.2} is below undercut limit ({:.1}). Increase sun teeth or profile shift.",
                g.sun_teeth, g.profile_shift_sun, min_no_undercut
            ),
        });
    }

    if sun_root - g.sun_bore_mm < 1.6 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Sun gear bore wall too thin".to_string(),
            detail: format!(
                "Sun root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 0.8 mm radial wall.",
                sun_root, g.sun_bore_mm
            ),
        });
    }

    if planet_root - g.planet_bore_mm < 2.4 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Planet gear bore wall too thin".to_string(),
            detail: format!(
                "Planet root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 1.2 mm radial wall.",
                planet_root, g.planet_bore_mm
            ),
        });
    }

    if m.stator_id_mm >= m.stator_od_mm - 6.0 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Error,
            title: "Invalid stator radial geometry".to_string(),
            detail: "Stator ID must be at least 6 mm smaller than Stator OD.".to_string(),
        });
    }

    if rotor_bell_od > ring_root + 1.5 && housing_id > ring_root + 4.0 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            title: "Motor OD wider than ring gear".to_string(),
            detail: format!(
                "Rotor bell OD ({:.1} mm) exceeds ring root ({:.1} mm); housing OD stepped up to {:.1} mm.",
                rotor_bell_od, ring_root, housing_od
            ),
        });
    }

    if h.output_bolt_circle_mm * 0.5 > orbit_r + g.planet_bore_mm * 0.4 {
        issues.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            title: "Output bolt circle may overlap planet pins".to_string(),
            detail: format!(
                "Output BCD ({:.1} mm) is close to planet orbit diameter ({:.1} mm).",
                h.output_bolt_circle_mm,
                orbit_r * 2.0
            ),
        });
    }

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
    let g = &design.gearbox;
    let m = &design.motor;
    let h = &design.housing;

    let gear_rho = design.gear_material.density_g_cm3();
    let housing_rho = design.housing_material.density_g_cm3();
    let carrier_rho = design.carrier_material.density_g_cm3();

    let sun_vol = annulus_volume_cm3(dims.sun_pitch_dia_mm, g.sun_bore_mm, g.face_width_mm);
    let sun_gear_g = sun_vol * gear_rho;

    let single_planet_vol =
        annulus_volume_cm3(dims.planet_pitch_dia_mm, g.planet_bore_mm, g.face_width_mm);
    let planets_total_g = single_planet_vol * gear_rho * g.num_planets as f32;

    // Ring housing shell over motor + gearbox axial length
    let ring_shell_vol = annulus_volume_cm3(
        dims.housing_od_mm,
        dims.ring_pitch_dia_mm,
        g.face_width_mm + h.axial_clearance_mm,
    ) + annulus_volume_cm3(
        dims.housing_od_mm,
        dims.housing_id_mm,
        m.stator_height_mm + 6.0,
    );
    let ring_housing_g = ring_shell_vol * housing_rho;

    // Carrier spider + flange + steel planet pins
    let carrier_plate_vol = annulus_volume_cm3(
        dims.carrier_orbit_radius_mm * 2.0 + g.planet_bore_mm,
        g.sun_bore_mm + 4.0,
        h.flange_thickness_mm,
    ) * 0.72;
    let pins_vol = annulus_volume_cm3(g.planet_bore_mm * 0.65, 0.0, g.face_width_mm)
        * g.num_planets as f32;
    let carrier_g = carrier_plate_vol * carrier_rho + pins_vol * 7.85;

    // Stator silicon steel (~55% fill) & copper windings (~30% slot+endturn fill)
    let stator_vol = annulus_volume_cm3(m.stator_od_mm, m.stator_id_mm, m.stator_height_mm);
    let stator_g = stator_vol * (0.55 * 7.65);
    let windings_g = stator_vol * (0.30 * 8.96);

    // Outrunner rotor bell (aluminum cup) & NdFeB magnet poles
    let bell_shell_vol =
        annulus_volume_cm3(dims.rotor_bell_od_mm, dims.rotor_bell_od_mm - 4.4, m.stator_height_mm + 3.0)
            + annulus_volume_cm3(dims.rotor_bell_od_mm, g.sun_bore_mm + 6.0, 2.5) * 0.75;
    let magnet_vol = annulus_volume_cm3(m.stator_od_mm + 5.6, m.stator_od_mm + 1.2, m.stator_height_mm);
    let rotor_bell_g = bell_shell_vol * 2.81;
    let magnets_g = magnet_vol * 7.5;

    // Thin-section output bearing + rear shaft bearing + planet bearings (52100 bearing steel 7.81 g/cm^3)
    let out_bearing_vol = annulus_volume_cm3(
        dims.housing_id_mm - 0.5,
        (dims.housing_id_mm - 8.5).max(12.0),
        h.flange_thickness_mm,
    ) * 0.65;
    let rear_bearing_vol = annulus_volume_cm3(
        (m.stator_id_mm * 0.48).max(12.0),
        g.sun_bore_mm + 2.0,
        h.flange_thickness_mm,
    ) * 0.65;
    let planet_bearing_vol = annulus_volume_cm3(g.planet_bore_mm, g.planet_bore_mm * 0.62, g.face_width_mm)
        * 0.65
        * g.num_planets as f32;
    let bearings_g = (out_bearing_vol + rear_bearing_vol + planet_bearing_vol) * 7.81;

    // Socket-head stainless fasteners (M3/M4 est.)
    let bolt_count = (h.mounting_bolt_count + h.output_bolt_count) as f32;
    let fasteners_g = bolt_count * 1.45;

    // Integrated FOC motor driver PCB + MOSFETs + bulk caps + connectors
    let pcb_area_cm2 = std::f32::consts::PI * ((m.stator_od_mm * 0.46).powi(2) - 25.0).max(4.0) / 100.0;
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

    // Rotor inertia J = 0.5 * m_ring * (r_out^2 + r_in^2)
    let r_bell_m = (dims.rotor_bell_od_mm * 0.5) * 1e-3;
    let r_in_m = (m.stator_od_mm * 0.5) * 1e-3;
    let rotor_inertia_kg_m2 = 0.5
        * ((rotor_bell_g + magnets_g) * 1e-3)
        * (r_bell_m * r_bell_m + r_in_m * r_in_m)
        + 0.5 * (sun_gear_g * 1e-3) * ((dims.sun_pitch_dia_mm * 0.5e-3).powi(2));

    let ratio = dims.gear_ratio;
    let r_carrier_m = (dims.carrier_orbit_radius_mm * 1e-3).max(0.01);
    let carrier_inertia = 0.5 * ((carrier_g + planets_total_g) * 1e-3) * r_carrier_m * r_carrier_m;
    let reflected_inertia_kg_m2 = rotor_inertia_kg_m2 * ratio * ratio + carrier_inertia;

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
        design.gearbox.num_planets = 4;
        let report = validate_design(&design);
        assert!(report.has_errors());
        assert!(report
            .issues
            .iter()
            .any(|i| i.title.contains("collide")));
    }

    #[test]
    fn ring_mismatch_is_flagged() {
        let mut design = DesignPreset::Qdd36R8.build();
        design.gearbox.auto_sync_ring_teeth = false;
        design.gearbox.ring_teeth = 104;
        let report = validate_design(&design);
        assert!(report.has_errors());
        assert!(report
            .issues
            .iter()
            .any(|i| i.title.contains("center-distance")));
    }

    #[test]
    fn dynamic_scaling_and_ratio_steps_stay_valid() {
        let mut design = DesignPreset::Qdd36R8.build();
        for target_od in [65.0_f32, 96.0, 125.0] {
            design.scale_to_outer_diameter(target_od);
            for ratio in [5, 6, 7, 8, 9, 10] {
                design.set_gear_ratio_step(ratio);
                let report = validate_design(&design);
                assert!(
                    !report.has_errors(),
                    "Scaled OD {target_od} ratio {ratio}:1 failed: {:?}",
                    report.issues
                );
                assert!((report.dims.gear_ratio - ratio as f32).abs() < 1e-3);
            }
        }
    }
}
