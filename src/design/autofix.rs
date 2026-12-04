//! Constraint solver, proportional OD scaling, COTS snapping, and automatic validation repair
//! (`impl ActuatorDesign` methods separated from core schema types in `params.rs`).

use super::params::{
    ActuatorDesign, EngineeringMode, GearboxKind, GearboxSpec, MotorSourceMode, PartFabMethod,
    StatorKind, StatorTopology, planetary_ratio_tuple,
};

impl ActuatorDesign {
    /// Snap fastener nominal sizes, planet/cam bearings, and frameless stator kit (if active)
    /// to stocked ISO/DIN catalog values.
    pub fn snap_to_cots(&mut self) {
        let max_bolt_for_wall = if self.housing.wall_thickness_mm < 3.6
            || self.housing.flange_thickness_mm < 3.4
        {
            2.5
        } else if self.housing.wall_thickness_mm < 5.0 || self.housing.flange_thickness_mm < 4.5 {
            3.0
        } else if self.housing.wall_thickness_mm < 6.4 {
            4.0
        } else {
            5.0
        };
        let target_mnt = self.housing.mounting_bolt_dia_mm.min(max_bolt_for_wall);
        let target_out = self
            .housing
            .output_bolt_dia_mm
            .min(max_bolt_for_wall.max(3.0));
        self.housing.mounting_bolt_dia_mm = super::cots::nearest_din912(target_mnt).nominal_d_mm;
        self.housing.output_bolt_dia_mm = super::cots::nearest_din912(target_out).nominal_d_mm;

        match &mut self.gearbox {
            GearboxSpec::Planetary(g) => {
                let p_brg =
                    super::cots::nearest_planet_or_cam_bearing(g.planet_bore_mm, g.face_width_mm);
                let p_root = g.planet_root_dia_mm();
                if p_brg.od_mm <= p_root - 2.4 {
                    g.planet_bore_mm = p_brg.od_mm;
                    if matches!(p_brg.series, super::cots::BearingSeries::NeedleCupHk) {
                        g.face_width_mm = g.face_width_mm.max(p_brg.width_mm);
                    }
                }
                let s_root = g.sun_root_dia_mm();
                let max_sun = (s_root - 2.0).max(3.0);
                let target_sun = g.sun_bore_mm.min(max_sun);
                g.sun_bore_mm = [10.0_f32, 8.0, 6.0, 5.0, 4.0, 3.0]
                    .into_iter()
                    .find(|&std_d| std_d <= max_sun + 1e-4 && std_d <= target_sun + 0.4)
                    .unwrap_or(3.0)
                    .min(max_sun);
            }
            GearboxSpec::Cycloidal(c) => {
                let cam_brg = super::cots::nearest_planet_or_cam_bearing(
                    c.cam_bearing_od_mm,
                    c.disc_thickness_mm,
                );
                c.cam_bearing_od_mm = cam_brg.od_mm;
                let pin_spec = super::cots::nearest_din6325_pin(c.output_pin_dia_mm);
                c.output_pin_dia_mm = pin_spec.diameter_mm;
                let roller_pin_spec = super::cots::nearest_din6325_pin(c.roller_radius_mm * 2.0);
                c.roller_radius_mm = roller_pin_spec.diameter_mm * 0.5;
                let max_in = (cam_brg.bore_mm - 2.4)
                    .min(c.cam_bearing_od_mm - 3.4)
                    .max(3.0);
                c.input_bore_mm = [8.0_f32, 6.0, 5.0, 4.0, 3.0]
                    .into_iter()
                    .find(|&std_d| std_d <= max_in + 1e-4 && std_d <= c.input_bore_mm + 0.4)
                    .unwrap_or(3.0)
                    .min(max_in);
            }
        }

        if let MotorSourceMode::FramelessCotsKit { .. } = &self.manufacturing.motor_source {
            let sku = super::cots::nearest_frameless_kit(self.motor.stator_od_mm).sku;
            self.apply_frameless_kit(sku);
        }
    }

    /// Dynamically scale the entire actuator proportionally to achieve `target_od_mm`
    /// while maintaining valid geometry and realistic motor scaling for either gearbox type.
    pub fn scale_to_outer_diameter(&mut self, target_od_mm: f32) {
        let current_od = super::validate::validate_design(self)
            .dims
            .housing_od_mm
            .max(20.0);
        let s = (target_od_mm / current_od).clamp(0.45, 2.2);
        if (s - 1.0).abs() < 1e-4 {
            return;
        }

        match &mut self.gearbox {
            GearboxSpec::Planetary(g) => {
                g.module_mm = (g.module_mm * s).clamp(0.4, 2.2);
                g.face_width_mm = (g.face_width_mm * s).clamp(4.0, 32.0);
                g.sun_bore_mm = (g.sun_bore_mm * s).clamp(3.0, 18.0);
                g.planet_bore_mm = (g.planet_bore_mm * s).clamp(6.0, 36.0);
            }
            GearboxSpec::Cycloidal(c) => {
                c.pin_circle_radius_mm = (c.pin_circle_radius_mm * s).clamp(18.0, 75.0);
                c.roller_radius_mm = (c.roller_radius_mm * s).clamp(0.9, 4.5);
                c.eccentricity_mm = (c.eccentricity_mm * s).clamp(0.45, 3.5);
                c.disc_thickness_mm = (c.disc_thickness_mm * s).clamp(2.8, 14.0);
                c.input_bore_mm = (c.input_bore_mm * s).clamp(3.0, 16.0);
                c.cam_bearing_od_mm = (c.cam_bearing_od_mm * s).clamp(10.0, 36.0);
                c.output_pin_circle_mm = (c.output_pin_circle_mm * s).clamp(18.0, 90.0);
                c.output_pin_dia_mm = (c.output_pin_dia_mm * s).clamp(2.6, 10.0);
            }
        }

        self.motor.stator_od_mm = (self.motor.stator_od_mm * s).clamp(32.0, 125.0);
        self.motor.stator_id_mm =
            (self.motor.stator_id_mm * s).clamp(16.0, self.motor.stator_od_mm - 8.0);
        self.motor.stator_height_mm = (self.motor.stator_height_mm * s).clamp(6.0, 35.0);
        match &mut self.motor.stator_topology {
            StatorTopology::SlottedConcentrated { .. } => {}
            StatorTopology::DistributedWound {
                end_turn_overhang_mm,
                ..
            } => {
                *end_turn_overhang_mm = (*end_turn_overhang_mm * s).clamp(2.2, 8.5);
            }
            StatorTopology::ToroidalWound {
                yoke_thickness_mm,
                radial_build_mm,
            } => {
                *yoke_thickness_mm = (*yoke_thickness_mm * s).clamp(2.8, 12.0);
                *radial_build_mm = (*radial_build_mm * s).clamp(1.2, 4.5);
            }
            StatorTopology::Slotless {
                winding_thickness_mm,
                end_turn_overhang_mm,
            } => {
                *winding_thickness_mm = (*winding_thickness_mm * s).clamp(1.4, 5.5);
                *end_turn_overhang_mm = (*end_turn_overhang_mm * s).clamp(1.8, 7.5);
            }
        }

        self.motor.cont_current_a = (self.motor.cont_current_a * s.powf(1.3)).clamp(5.0, 60.0);
        self.motor.peak_current_a = (self.motor.peak_current_a * s.powf(1.3)).clamp(10.0, 120.0);
        self.motor.kv_rpm_per_v = (self.motor.kv_rpm_per_v / s.powf(0.8)).clamp(35.0, 280.0);
        self.motor.phase_resistance_ohm =
            (self.motor.phase_resistance_ohm / s.powf(1.1)).clamp(0.025, 0.45);
        self.motor.thermal_resistance_c_per_w =
            (self.motor.thermal_resistance_c_per_w / s.powf(1.2)).clamp(0.5, 4.5);
        self.motor.thermal_capacitance_j_per_c =
            (self.motor.thermal_capacitance_j_per_c * s.powf(2.2)).clamp(12.0, 160.0);

        self.housing.wall_thickness_mm = (self.housing.wall_thickness_mm * s).clamp(3.0, 10.0);
        self.housing.flange_thickness_mm = (self.housing.flange_thickness_mm * s).clamp(3.0, 10.0);
        self.housing.output_bolt_circle_mm =
            (self.housing.output_bolt_circle_mm * s).clamp(20.0, 90.0);
        if self.housing.endbell_od_mm > 0.5 {
            self.housing.endbell_od_mm = (self.housing.endbell_od_mm * s).clamp(48.0, 196.0);
        }
        self.clamp_bores_for_gearbox();
        if let GearboxSpec::Cycloidal(ref c) = self.gearbox {
            self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
        }
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
            self.snap_to_cots();
        }
    }

    /// Switch to a clean, guaranteed-valid reduction step for the active gearbox class.
    pub fn set_gear_ratio_step(&mut self, target_ratio: u32) {
        match &mut self.gearbox {
            GearboxSpec::Planetary(g) => {
                let prev_ring_pd = g.module_mm * g.ring_teeth.max(1) as f32;
                let (zs, zp, zr, np) = planetary_ratio_tuple(target_ratio);
                g.sun_teeth = zs;
                g.planet_teeth = zp;
                g.ring_teeth = zr;
                g.num_planets = np;
                g.auto_sync_ring_teeth = true;
                g.module_mm = (prev_ring_pd / zr as f32).clamp(0.45, 2.0);
            }
            GearboxSpec::Cycloidal(c) => {
                let lobes = target_ratio.clamp(7, 35);
                c.num_lobes = lobes;
                c.pin_count = lobes + 1;
                c.auto_sync_pins = true;
                let max_e = (0.58 * c.pin_circle_radius_mm) / c.pin_count as f32;
                c.eccentricity_mm = c.eccentricity_mm.min(max_e).clamp(0.45, 2.5);
                let max_chord = 2.0
                    * c.pin_circle_radius_mm
                    * (std::f32::consts::PI / c.pin_count as f32).sin();
                c.roller_radius_mm = c.roller_radius_mm.min(max_chord * 0.36).clamp(0.9, 3.5);
            }
        }
        self.clamp_bores_for_gearbox();
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
            self.snap_to_cots();
        }
    }

    pub(super) fn clamp_bores_for_gearbox(&mut self) {
        match &mut self.gearbox {
            GearboxSpec::Planetary(g) => {
                let sun_root = g.sun_root_dia_mm();
                let planet_root = g.planet_root_dia_mm();
                g.sun_bore_mm = g.sun_bore_mm.min((sun_root - 2.0).max(3.0)).max(3.0);
                g.planet_bore_mm = g.planet_bore_mm.min((planet_root - 3.0).max(5.0)).max(5.0);
            }
            GearboxSpec::Cycloidal(c) => {
                c.input_bore_mm = c
                    .input_bore_mm
                    .min((c.cam_bearing_od_mm - 3.5).max(3.0))
                    .max(3.0);
                let lo = (0.5 * c.cam_bearing_od_mm + c.eccentricity_mm + 3.8) * 2.0;
                let hi =
                    (c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 4.2) * 2.0;
                let mid = 0.5 * (lo + hi);
                if lo <= hi {
                    c.output_pin_circle_mm = c.output_pin_circle_mm.clamp(lo, hi);
                } else {
                    c.output_pin_circle_mm = mid.max(c.cam_bearing_od_mm + 6.0);
                }
                self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
            }
        }
    }

    /// Adjust active gearbox/stator geometry and coupled clearances to the nearest
    /// constraint-clean configuration (`validate_design().is_clean()`).
    pub fn snap_gearbox_to_valid(&mut self) {
        if !self.manufacturing.fabrication_process.is_printed() {
            self.manufacturing.split_ring_housing = true;
        }
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
            self.snap_to_cots();
        }
        if super::validate::validate_design(self).is_clean() {
            return;
        }

        // First sanitize motor stator envelope so no stator error leaks into gearbox tuning
        if self.motor.stator_id_mm >= self.motor.stator_od_mm - 6.0 {
            self.motor.stator_id_mm = (self.motor.stator_od_mm - 8.0).max(8.0);
        }
        if matches!(
            self.motor.stator_topology.kind(),
            StatorKind::SlottedConcentrated
                | StatorKind::DistributedWound
                | StatorKind::ToroidalWound
        ) && !self.motor.slot_count.is_multiple_of(3)
        {
            self.motor.slot_count = ((self.motor.slot_count / 3).max(4)) * 3;
        }
        if let StatorTopology::ToroidalWound {
            radial_build_mm, ..
        } = &self.motor.stator_topology
        {
            let min_rotor_brg_od = 13.0_f32;
            let min_id = (self.gearbox.input_bore_mm() + 5.5 + 2.0 * radial_build_mm)
                .max(min_rotor_brg_od + 2.0 + 2.0 * radial_build_mm);
            if self.motor.stator_id_mm < min_id && min_id < self.motor.stator_od_mm - 7.0 {
                self.motor.stator_id_mm = min_id;
            }
        }
        let radial_span = 0.5 * (self.motor.stator_od_mm - self.motor.stator_id_mm).max(6.0);
        match &mut self.motor.stator_topology {
            StatorTopology::DistributedWound {
                coil_pitch_slots, ..
            } => {
                let max_pitch = (self.motor.slot_count / 2).max(2);
                *coil_pitch_slots = (*coil_pitch_slots).clamp(2, max_pitch);
            }
            StatorTopology::ToroidalWound {
                yoke_thickness_mm,
                radial_build_mm,
            } => {
                *radial_build_mm = (*radial_build_mm).min(radial_span * 0.25).clamp(1.2, 4.0);
                let avail_yoke = (radial_span - 2.0 * *radial_build_mm - 0.5).max(2.0);
                *yoke_thickness_mm = (*yoke_thickness_mm).min(avail_yoke).max(2.0);
            }
            StatorTopology::Slotless {
                winding_thickness_mm,
                ..
            } => {
                *winding_thickness_mm = (*winding_thickness_mm)
                    .min(radial_span * 0.45)
                    .clamp(1.4, 5.0);
            }
            StatorTopology::SlottedConcentrated { .. } => {}
        }

        if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
            let pm = self.manufacturing.effective_part_processes();
            if g.helix_angle_deg.abs() > 0.1
                && (matches!(
                    pm.sun_or_cam,
                    PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet
                ) || matches!(
                    pm.planet_or_disc,
                    PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet
                ) || matches!(
                    pm.ring_insert,
                    PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet
                ))
            {
                g.helix_angle_deg = 0.0;
            }
        }
        // Sanitize incompatible 2D processes on 3D multi-stepped housings and thick gears
        {
            let is_printed = self.manufacturing.fabrication_process.is_printed();
            let pm = self.manufacturing.part_processes_mut();
            let fix_housing_method = |m: &mut PartFabMethod| {
                if matches!(
                    m,
                    PartFabMethod::StampedOrLaserSheet | PartFabMethod::WireEdm
                ) {
                    *m = if is_printed {
                        PartFabMethod::Print3D
                    } else {
                        PartFabMethod::CncMillTurn
                    };
                }
            };
            fix_housing_method(&mut pm.ring_housing);
            fix_housing_method(&mut pm.rotor_bell);
            fix_housing_method(&mut pm.rear_endbell);
            fix_housing_method(&mut pm.planet_carrier);
            let plate_thick = match &self.gearbox {
                GearboxSpec::Planetary(g) => g.face_width_mm,
                GearboxSpec::Cycloidal(c) => c.disc_thickness_mm,
            };
            if self.gearbox.face_width_total_mm() > 6.5
                && pm.ring_insert == PartFabMethod::StampedOrLaserSheet
            {
                pm.ring_insert = PartFabMethod::WireEdm;
            }
            if plate_thick > 6.5 && pm.planet_or_disc == PartFabMethod::StampedOrLaserSheet {
                pm.planet_or_disc = PartFabMethod::WireEdm;
            }
        }

        // Adjust motor magnet block pitch, back-iron, balanced 3-phase slots/poles, and stator bore
        if !self.manufacturing.motor_source.is_frameless_kit() {
            if self.manufacturing.rotor_back_iron_thickness_mm < 1.6 {
                self.manufacturing.rotor_back_iron_thickness_mm = 2.0;
            }
            if !is_balanced_3phase(self.motor.slot_count, self.motor.pole_pairs) {
                let fallback_pp = (4..=24)
                    .rev()
                    .find(|&pp| is_balanced_3phase(self.motor.slot_count, pp))
                    .unwrap_or(14);
                self.motor.pole_pairs = fallback_pp;
            }
            if self.manufacturing.use_standard_block_magnets {
                let mut fitted_pp = None;
                for cand_pp in (5..=self.motor.pole_pairs).rev() {
                    if !is_balanced_3phase(self.motor.slot_count, cand_pp) {
                        continue;
                    }
                    let pitch = std::f32::consts::TAU
                        * (0.5 * self.motor.stator_od_mm
                            + super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM)
                        / (2 * cand_pp) as f32;
                    let blk = super::cots::nearest_n52sh_block_magnet(
                        self.motor.stator_height_mm,
                        pitch,
                        2.0,
                    );
                    if blk.width_mm <= pitch * 0.92 {
                        fitted_pp = Some(cand_pp);
                        break;
                    }
                }
                if let Some(pp) = fitted_pp {
                    self.motor.pole_pairs = pp;
                } else {
                    self.manufacturing.use_standard_block_magnets = false;
                }
            }
        }

        match self.gearbox.kind() {
            GearboxKind::Planetary => self.snap_planetary_to_valid(),
            GearboxKind::Cycloidal => self.snap_cycloidal_to_valid(),
        }

        // Clamp configurable endbell OD and resolve any remaining stator/bearing/copper warnings
        let prelim = super::validate::validate_design(self);
        if self.housing.endbell_od_mm > 0.5 {
            let (lo, hi) = self.endbell_od_bounds(prelim.dims.housing_od_mm, &prelim.cots);
            self.housing.endbell_od_mm = self.housing.endbell_od_mm.clamp(lo, hi);
        }
        if prelim.cots.rotor_bearing.od_mm > self.motor.effective_inner_bore_mm() - 1.2 {
            let need_id = (prelim.cots.rotor_bearing.od_mm + 2.2)
                .min(self.motor.stator_od_mm - 7.0)
                .max(self.motor.stator_id_mm);
            self.motor.stator_id_mm = need_id;
        }
        // Relief tooth/yoke/rotor back-iron flux saturation on custom lamination DXF if still above 1.85 T
        for _ in 0..4 {
            let r = super::validate::validate_design(self);
            if r.tooth_saturation_ok || self.manufacturing.motor_source.is_frameless_kit() {
                break;
            }
            if r.emag.rotor_yoke_flux_b_t > 1.85
                && self.manufacturing.rotor_back_iron_thickness_mm < 3.2
            {
                self.manufacturing.rotor_back_iron_thickness_mm =
                    (self.manufacturing.rotor_back_iron_thickness_mm + 0.4).min(3.2);
            } else if r.emag.stator_yoke_flux_b_t > 1.85 && self.motor.stator_id_mm > 16.0 {
                self.motor.stator_id_mm = (self.motor.stator_id_mm - 2.0).max(16.0);
            } else if r.emag.tooth_flux_b_t > 1.85 && self.motor.slot_count >= 18 {
                self.motor.slot_count = (self.motor.slot_count - 6).max(12);
                if !is_balanced_3phase(self.motor.slot_count, self.motor.pole_pairs)
                    && let Some(pp) = (5..=24)
                        .rev()
                        .find(|&pp| is_balanced_3phase(self.motor.slot_count, pp))
                {
                    self.motor.pole_pairs = pp;
                }
            } else {
                break;
            }
        }
        if self.motor.auto_sync_emag {
            self.sync_emag_parameters();
        }
    }

    fn snap_planetary_to_valid(&mut self) {
        let GearboxSpec::Planetary(orig_g) = self.gearbox.clone() else {
            return;
        };

        let np = orig_g.num_planets.clamp(2, 6);
        let curr_zs = orig_g.sun_teeth.clamp(8, 36) as i32;
        let curr_zp = orig_g.planet_teeth.clamp(12, 72) as i32;
        let orig_mod = orig_g.module_mm.clamp(0.4, 2.0);
        let orig_xs = orig_g.profile_shift_sun;
        let alpha_sin = orig_g.pressure_angle_deg.to_radians().sin().max(0.1);
        let min_no_undercut = 2.0 / (alpha_sin * alpha_sin);
        let rotor_bell_od = self.motor.stator_od_mm + 10.0;

        let mut best_clean: Option<(f32, ActuatorDesign)> = None;
        let mut best_no_err: Option<(f32, ActuatorDesign)> = None;

        let zs_lo = (curr_zs - 14).max(10);
        let zs_hi = (curr_zs + 14).min(36);
        let zp_lo = (curr_zp - 20).max(14);
        let zp_hi = (curr_zp + 20).min(72);

        for zs in zs_lo..=zs_hi {
            for zp in zp_lo..=zp_hi {
                let zr = zs + 2 * zp;
                if !((zs + zr) as u32).is_multiple_of(np) {
                    continue;
                }

                let mut cand = self.clone();
                if let GearboxSpec::Planetary(ref mut g) = cand.gearbox {
                    g.sun_teeth = zs as u32;
                    g.planet_teeth = zp as u32;
                    g.ring_teeth = zr as u32;
                    g.num_planets = np;

                    let ring_denom = zr as f32 + 2.0 * (1.25 + g.ring_profile_shift());
                    if ring_denom > 1.0 {
                        let min_mod_for_bell = (rotor_bell_od + 2.0) / ring_denom;
                        g.module_mm = orig_mod.max(min_mod_for_bell).clamp(0.45, 2.0);
                    }

                    let sun_eff = zs as f32 + 2.0 * orig_xs / (alpha_sin * alpha_sin);
                    if sun_eff < min_no_undercut - 0.5 {
                        let needed_xs =
                            ((min_no_undercut - zs as f32) * 0.5 * alpha_sin * alpha_sin)
                                .clamp(0.25, 0.50);
                        g.profile_shift_sun = orig_xs.max(needed_xs);
                    }
                    let planet_eff =
                        zp as f32 + 2.0 * g.profile_shift_planet / (alpha_sin * alpha_sin);
                    if planet_eff < min_no_undercut - 0.5 {
                        let needed_xp =
                            ((min_no_undercut - zp as f32) * 0.5 * alpha_sin * alpha_sin)
                                .clamp(0.0, 0.50);
                        g.profile_shift_planet = g.profile_shift_planet.max(needed_xp);
                    }
                }

                cand.clamp_bores_for_gearbox();
                if cand.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
                    cand.snap_to_cots();
                    cand.clamp_bores_for_gearbox();
                }
                if let GearboxSpec::Planetary(ref g) = cand.gearbox {
                    let orbit_r = g.carrier_orbit_radius_mm();
                    let max_bcd = 2.0 * (orbit_r + g.planet_bore_mm * 0.35);
                    if cand.housing.output_bolt_circle_mm > max_bcd {
                        cand.housing.output_bolt_circle_mm = max_bcd.max(20.0);
                    }
                }

                let rep = super::validate::validate_design(&cand);
                if rep.has_errors() {
                    continue;
                }

                let (c_mod, c_xs) = match &cand.gearbox {
                    GearboxSpec::Planetary(g) => (g.module_mm, g.profile_shift_sun),
                    GearboxSpec::Cycloidal(_) => (orig_mod, orig_xs),
                };
                let cost = ((zs - curr_zs).abs() * 2 + (zp - curr_zp).abs()) as f32
                    + (c_mod - orig_mod).abs() * 12.0
                    + (c_xs - orig_xs).abs() * 4.0;

                if rep.is_clean() {
                    if best_clean.as_ref().is_none_or(|(c, _)| cost < *c) {
                        best_clean = Some((cost, cand));
                    }
                } else if best_no_err.as_ref().is_none_or(|(c, _)| cost < *c) {
                    best_no_err = Some((cost, cand));
                }
            }
        }

        if let Some((_, fixed)) = best_clean.or(best_no_err) {
            *self = fixed;
        } else {
            let ratio = self.gearbox.gear_ratio().round().clamp(5.0, 10.0) as u32;
            self.set_gear_ratio_step(ratio);
        }
    }

    fn snap_cycloidal_to_valid(&mut self) {
        let rotor_bell_od = self.motor.stator_od_mm + 10.0;
        let is_cots = self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped;
        if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
            c.num_lobes = c.num_lobes.clamp(6, 40);
            c.pin_count = c.num_lobes + 1;
            c.auto_sync_pins = true;
            c.disc_count = 2; // Resolve single-disc imbalance warnings
            c.output_pin_count = c.output_pin_count.clamp(4, 10);

            if is_cots {
                let cam_brg = super::cots::nearest_planet_or_cam_bearing(
                    c.cam_bearing_od_mm,
                    c.disc_thickness_mm,
                );
                c.cam_bearing_od_mm = cam_brg.od_mm;
                c.roller_radius_mm =
                    super::cots::nearest_din6325_pin(c.roller_radius_mm * 2.0).diameter_mm * 0.5;
                c.output_pin_dia_mm =
                    super::cots::nearest_din6325_pin(c.output_pin_dia_mm).diameter_mm;
                let max_in = (cam_brg.bore_mm - 2.4)
                    .min(c.cam_bearing_od_mm - 3.4)
                    .max(3.0);
                c.input_bore_mm = c.input_bore_mm.min(max_in).max(3.0);
            } else {
                c.cam_bearing_od_mm = c.cam_bearing_od_mm.max(c.input_bore_mm + 3.6);
            }

            let min_pin_r_bell = 0.5 * (rotor_bell_od + 3.0) - 4.0;
            let min_pin_r_webs = 0.5 * c.cam_bearing_od_mm
                + 2.0 * c.eccentricity_mm.clamp(0.45, 2.0)
                + c.output_pin_dia_mm
                + c.roller_radius_mm
                + 6.2;
            c.pin_circle_radius_mm = c
                .pin_circle_radius_mm
                .max(min_pin_r_bell)
                .max(min_pin_r_webs)
                .max(24.0);

            // Safe eccentricity avoiding high pressure angle, cusps, and roller curvature undercutting
            let max_e = (0.58 * c.pin_circle_radius_mm) / c.pin_count as f32;
            c.eccentricity_mm = c.eccentricity_mm.min(max_e).clamp(0.45, 2.2);
            for _ in 0..4 {
                if c.min_profile_curvature_radius_mm() >= 1.35 || c.eccentricity_mm <= 0.35 {
                    break;
                }
                c.eccentricity_mm = (c.eccentricity_mm * 0.78).max(0.35);
            }

            let max_chord =
                2.0 * c.pin_circle_radius_mm * (std::f32::consts::PI / c.pin_count as f32).sin();
            let rho_lim = c.min_profile_curvature_radius_mm() * 0.82;
            let rr_hi = (max_chord * 0.34).min(rho_lim).clamp(0.8, 3.5);
            c.roller_radius_mm = c.roller_radius_mm.min(rr_hi).max(0.8);
            if is_cots {
                let mut roller_pin = super::cots::nearest_din6325_pin(c.roller_radius_mm * 2.0);
                if roller_pin.diameter_mm * 0.5 > rr_hi
                    && let Some(smaller) = super::cots::DIN_6325_PINS
                        .iter()
                        .rfind(|p| p.diameter_mm * 0.5 <= rr_hi + 1e-3)
                {
                    roller_pin = smaller;
                }
                c.roller_radius_mm = roller_pin.diameter_mm * 0.5;
            }

            let r_in_lim = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm + 2.4;
            let r_out_lim = c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 2.6;
            let r_mid = (0.5 * (r_in_lim + r_out_lim)).max(r_in_lim + 1.5);
            let max_out_pin_dia = ((r_out_lim - r_in_lim - 2.0) - 2.0 * c.eccentricity_mm)
                .min(2.0 * r_mid * (std::f32::consts::PI / c.output_pin_count as f32).sin() * 0.48)
                .clamp(2.4, 7.0);
            c.output_pin_dia_mm = c.output_pin_dia_mm.min(max_out_pin_dia).max(2.4);
            c.output_pin_circle_mm = 2.0 * r_mid;
            self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
        }
        self.clamp_bores_for_gearbox();
        if is_cots {
            self.snap_to_cots();
            if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                let r_in_lim = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm + 2.4;
                let r_out_lim =
                    c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 2.6;
                if r_in_lim + c.output_pin_dia_mm + 2.0 > r_out_lim {
                    c.pin_circle_radius_mm += (r_in_lim + c.output_pin_dia_mm + 2.2) - r_out_lim;
                }
                let r_out_new =
                    c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 2.6;
                c.output_pin_circle_mm = r_in_lim + r_out_new;
                self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
            }
        }
    }
}

fn gcd_u32(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a.max(1)
}

fn is_balanced_3phase(slot_count: u32, pole_pairs: u32) -> bool {
    if slot_count < 3 || pole_pairs == 0 {
        return false;
    }
    let g = gcd_u32(slot_count, pole_pairs);
    (slot_count / g).is_multiple_of(3)
}
