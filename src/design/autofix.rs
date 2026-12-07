//! Constraint solver, proportional OD scaling, COTS snapping, and automatic validation repair
//! (`impl ActuatorDesign` methods separated from core schema types in `params.rs`).

use super::params::{
    ActuatorDesign, EngineeringMode, FabricationProcess, GearboxKind, GearboxSpec, MaterialPreset,
    MotorSourceMode, PartFabMethod, StatorKind, StatorTopology, planetary_ratio_tuple,
};
use super::validate::{HousingPartKind, IssueKind, ValidationIssue, ValidationReport};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixActionId {
    SyncPlanetaryRingTeeth,
    SetThreePlanets,
    GrowSunTeethMin,
    GrowPlanetTeethMin,
    SyncCycloidPinCount,
    GrowCycloidLobesMin,
    GrowOutputPinsMin,
    SnapCotsCatalog,
    SnapSymmetricalSlotCount,
    ClampDistributedCoilSpan,
    ClampStatorRadialId,
    EnlargeStatorIdForRotorBearing,
    SwitchHousingPartTo3DCapable(HousingPartKind),
    ThickenRotorBackIron,
    MatchBearingBoreToSeal,
    // Multi-choice variants
    CycloidThickenDiscsForRoller,
    CycloidDownsizeRollerForStack,
    CycloidReduceEccentricity,
    CycloidExpandPinCircle,
    CycloidShrinkRollerRadius,
    CycloidExpandPinCircleAndOutCircle,
    CycloidShrinkOutputPinCircle,
    CycloidShrinkOutputPinDia,
    CycloidReduceOutputPinCount,
    CycloidShrinkInputBore,
    CycloidStepUpCamBearing,
    CycloidTwoDiscsSplitStack,
    CycloidTwoBalancedDiscsSameThick,
    PlanetaryReducePlanetCount,
    PlanetaryAdjustTeethForSpacing,
    PlanetaryApplyProfileShift,
    PlanetaryIncreaseTeethForUndercut,
    PlanetaryIncreaseModule,
    PlanetaryShrinkGearBores,
    PlanetaryShrinkOutputBoltCircle,
    PlanetarySwitchGearsToSls,
    MotorSyncWindingFill,
    MotorDeepenSlotsSmallerId,
    MotorAdjustPolesToSlots,
    MotorAdjustSlotsToPoles,
    MotorReduceSlotCountWiderTeeth,
    MotorTallerStack,
    MotorStepDownPolesForMagnet,
    MotorUseArcMagnets,
    MotorSnapStackHeightToMagnet,
    ToroidalShrinkCoilBuild,
    ToroidalWidenStatorAnnulus,
    DistributedClampOverhang,
    SlotlessShrinkWindingThickness,
    GrowGearboxToMatchMotor,
    ShrinkStatorToMatchGearbox,
    ThickenHousingFlange,
    DownsizeMountingBolt,
    AutoFlareEndbellOd,
    StepDownOutputBearingBore,
    UpgradeOutputBearingSeries,
    DerateMotorCurrentForBearing,
    UpgradeCarrierToMetal,
    StrengthenOutputPinsAndFlange,
    UpgradeSunCamToMetal,
    UpsizeCouplerScrews,
    EnableSplitRingHousing,
    SwitchFabTo3DPrint,
    ZeroHelixAngle,
    SwitchGearsToCncHobbing,
    SwitchGearsToWireEdm,
    SwitchSunCamToCncTurn,
    ThinGearFaceForStamping,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IssueFixOption {
    pub id: FixActionId,
    pub label: String,
    pub tooltip: String,
    pub is_recommended_default: bool,
    pub is_process_or_material_change: bool,
}

fn opt(
    id: FixActionId,
    label: impl Into<String>,
    tooltip: impl Into<String>,
    is_recommended_default: bool,
    is_process_or_material_change: bool,
) -> IssueFixOption {
    IssueFixOption {
        id,
        label: label.into(),
        tooltip: tooltip.into(),
        is_recommended_default,
        is_process_or_material_change,
    }
}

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
                let roller_spec = super::cots::nearest_din5402_roller(c.roller_radius_mm * 2.0);
                c.roller_radius_mm = roller_spec.diameter_mm * 0.5;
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
        let target_enc = (self.gearbox.input_bore_mm() * 0.85).clamp(4.0, 10.0);
        let enc_spec = super::cots::nearest_encoder_magnet(target_enc);
        self.manufacturing.encoder_magnet_dia_mm = enc_spec.diameter_mm;
        self.manufacturing.encoder_magnet_thickness_mm = enc_spec.thickness_mm;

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
        self.manufacturing.encoder_magnet_dia_mm =
            (self.manufacturing.encoder_magnet_dia_mm * s).clamp(4.0, 10.0);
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

    /// Return the deterministic single fix or labeled multi-choice fix buttons for one issue.
    pub fn fix_options_for_issue(&self, issue: &ValidationIssue) -> Vec<IssueFixOption> {
        let rep = super::validate::validate_design(self);
        let cots = &rep.cots;
        match issue.kind {
            IssueKind::SunTeethTooSmall => vec![opt(
                FixActionId::GrowSunTeethMin,
                "Set Sun >= 10T",
                "Increase sun tooth count to at least 10 teeth and re-sync ring teeth.",
                true,
                false,
            )],
            IssueKind::PlanetTeethTooSmall => vec![opt(
                FixActionId::GrowPlanetTeethMin,
                "Set Planet >= 12T",
                "Increase planet tooth count to at least 12 teeth and re-sync ring teeth.",
                true,
                false,
            )],
            IssueKind::PlanetaryCenterDistanceMismatch => vec![opt(
                FixActionId::SyncPlanetaryRingTeeth,
                "Sync Z_r = Z_s + 2*Z_p",
                "Lock internal ring teeth to Z_s + 2*Z_p for exact center distance.",
                true,
                false,
            )],
            IssueKind::ZeroPlanetsConfigured => vec![opt(
                FixActionId::SetThreePlanets,
                "Set 3 Planets",
                "Set planet count to 3 balanced load-sharing gears.",
                true,
                false,
            )],
            IssueKind::EqualSpacingAssemblyFailed => {
                let mut opts = vec![opt(
                    FixActionId::PlanetaryAdjustTeethForSpacing,
                    "Adjust Teeth",
                    "Find nearest tooth count satisfying (Z_s + Z_r) mod N_p == 0.",
                    true,
                    false,
                )];
                if let GearboxSpec::Planetary(ref g) = self.gearbox {
                    let sum = g.sun_teeth + g.ring_teeth;
                    if (2..=6).any(|np| np != g.num_planets && sum.is_multiple_of(np)) {
                        opts.push(opt(
                            FixActionId::PlanetaryReducePlanetCount,
                            "Change Planet Count",
                            "Switch N_p to an equally-spaced count while preserving gear ratio.",
                            false,
                            false,
                        ));
                    }
                }
                opts
            }
            IssueKind::AdjacentPlanetsCollide => {
                let mut opts = Vec::new();
                if let GearboxSpec::Planetary(ref g) = self.gearbox
                    && g.num_planets > 2
                {
                    opts.push(opt(
                        FixActionId::PlanetaryReducePlanetCount,
                        format!("{} Planets", g.num_planets - 1),
                        "Reduce planet count by 1 so neighboring teeth clear cleanly.",
                        true,
                        false,
                    ));
                }
                opts.push(opt(
                    FixActionId::PlanetaryAdjustTeethForSpacing,
                    "Shrink Planets / Grow Ring",
                    "Keep planet count and search non-colliding tooth combinations.",
                    opts.is_empty(),
                    false,
                ));
                opts
            }
            IssueKind::SunToothUndercut | IssueKind::PlanetToothUndercut => vec![
                opt(
                    FixActionId::PlanetaryApplyProfileShift,
                    "Apply Profile Shift",
                    "Increase positive profile shift x to eliminate undercut while keeping ratio.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::PlanetaryIncreaseTeethForUndercut,
                    "Increase Teeth",
                    "Step up gear tooth count above the involute undercut threshold.",
                    false,
                    false,
                ),
            ],
            IssueKind::SunBoreWallThin | IssueKind::PlanetBoreWallThin => vec![
                opt(
                    FixActionId::PlanetaryIncreaseModule,
                    "Grow Gear Module",
                    "Scale gear module up to restore safe radial root wall thickness.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::PlanetaryShrinkGearBores,
                    "Shrink Bore / Bearing",
                    "Downsize sun bore or planet bearing OD to restore gear rim thickness.",
                    false,
                    false,
                ),
            ],
            IssueKind::MotorOdWiderThanRingGear | IssueKind::MotorOdWiderThanPinRing => vec![
                opt(
                    FixActionId::GrowGearboxToMatchMotor,
                    "Expand Gearbox",
                    "Scale gearbox ring/pin circle up to enclose the active motor rotor bell.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::ShrinkStatorToMatchGearbox,
                    "Shrink Stator OD",
                    "Reduce motor stator OD to tuck cleanly inside the compact gearbox.",
                    false,
                    false,
                ),
            ],
            IssueKind::OutputBoltCircleOverlapPlanets => vec![
                opt(
                    FixActionId::PlanetaryShrinkOutputBoltCircle,
                    "Shrink Bolt Circle",
                    "Pull output flange bolt PCD inward to clear planet bearing pockets.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::PlanetaryIncreaseModule,
                    "Grow Orbit Radius",
                    "Increase gear module to widen the planet orbit around the bolt circle.",
                    false,
                    false,
                ),
            ],
            IssueKind::TooFewCycloidLobes => vec![opt(
                FixActionId::GrowCycloidLobesMin,
                "Set 7 Lobes",
                "Raise cycloidal lobe count to at least 7 (8 outer rollers).",
                true,
                false,
            )],
            IssueKind::CycloidPinLobeMismatch => vec![opt(
                FixActionId::SyncCycloidPinCount,
                "Sync Pins = Lobes + 1",
                "Set ring roller count to num_lobes + 1.",
                true,
                false,
            )],
            IssueKind::CycloidLobeCusp | IssueKind::CycloidHighPressureAngle => vec![
                opt(
                    FixActionId::CycloidReduceEccentricity,
                    "Reduce Eccentricity e",
                    "Lower eccentric throw e so curvature factor stays below 0.68.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidExpandPinCircle,
                    "Expand Pin Circle R_p",
                    "Enlarge pin circle radius R_p to smooth lobe curvature at current throw.",
                    false,
                    false,
                ),
            ],
            IssueKind::OuterRingRollersCollide | IssueKind::RollerRadiusUndercut => vec![
                opt(
                    FixActionId::CycloidShrinkRollerRadius,
                    "Shrink Roller Dia",
                    "Drop outer ring rollers to the next smaller stocked DIN 5402 diameter.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidExpandPinCircle,
                    "Expand Pin Circle R_p",
                    "Enlarge outer pin circle so current rollers clear adjacent pins & lobes.",
                    false,
                    false,
                ),
            ],
            IssueKind::EccentricCamWallThin => vec![
                opt(
                    FixActionId::CycloidShrinkInputBore,
                    "Shrink Input Bore",
                    "Downsize input shaft bore to restore cam bearing radial wall.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidStepUpCamBearing,
                    "Step Up Cam Bearing",
                    "Select next larger catalog eccentric cam bearing OD.",
                    false,
                    false,
                ),
            ],
            IssueKind::OutputHolesBreakEccentricBore => vec![
                opt(
                    FixActionId::CycloidShrinkOutputPinDia,
                    "Downsize Output Pins",
                    "Use smaller output pins / recenter circle to widen inner radial web.",
                    false,
                    false,
                ),
                opt(
                    FixActionId::CycloidExpandPinCircleAndOutCircle,
                    "Expand Pin Circle R_p",
                    "Grow outer pin circle R_p so output holes have full inner + outer web.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidShrinkInputBore,
                    "Shrink Cam Bearing",
                    "Step down eccentric cam bearing OD and shaft bore to free inner web.",
                    false,
                    false,
                ),
            ],
            IssueKind::OutputHolesBreakLobes => vec![
                opt(
                    FixActionId::CycloidShrinkOutputPinCircle,
                    "Pull Output Circle In",
                    "Recenter output pin circle inward away from lobe roots.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidExpandPinCircleAndOutCircle,
                    "Expand Pin Circle R_p",
                    "Grow cycloidal pin circle R_p to widen the outer lobe ring web.",
                    false,
                    false,
                ),
            ],
            IssueKind::TooFewOutputCarrierPins => vec![opt(
                FixActionId::GrowOutputPinsMin,
                "Set 4 Output Pins",
                "Set cycloidal output carrier pin count to 4.",
                true,
                false,
            )],
            IssueKind::AdjacentOutputPinHolesOverlap => vec![
                opt(
                    FixActionId::CycloidReduceOutputPinCount,
                    "Fewer Output Pins",
                    "Reduce output pin count to widen web between adjacent holes.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidShrinkOutputPinDia,
                    "Downsize Output Pins",
                    "Drop output pin diameter to next smaller DIN 6325 dowel.",
                    false,
                    false,
                ),
            ],
            IssueKind::SingleDiscUnbalance => vec![
                opt(
                    FixActionId::CycloidTwoDiscsSplitStack,
                    "2 Discs (Keep Stack)",
                    "Switch to 2 balanced 180-deg discs at half thickness (keeps housing length).",
                    true,
                    false,
                ),
                opt(
                    FixActionId::CycloidTwoBalancedDiscsSameThick,
                    "2 Discs (Full Thick)",
                    "Add a second disc at current thickness (increases torque capacity & length).",
                    false,
                    false,
                ),
            ],
            IssueKind::CycloidRollerExceedsStackWidth => {
                let need_disc = match &self.gearbox {
                    GearboxSpec::Cycloidal(c) if c.disc_count > 1 => {
                        (((cots.cycloidal_ring_roller_length_mm + 0.15 - c.disc_spacing_mm()) * 0.5)
                            * 10.0)
                            .ceil()
                            / 10.0
                    }
                    _ => ((cots.cycloidal_ring_roller_length_mm + 0.15) * 10.0).ceil() / 10.0,
                };
                let mut opts = vec![opt(
                    FixActionId::CycloidThickenDiscsForRoller,
                    format!("Thicken Disc -> {need_disc:.1} mm"),
                    "Increase disc thickness so DIN 5402 needle rollers stay recessed in the stack.",
                    true,
                    false,
                )];
                if let GearboxSpec::Cycloidal(c) = &self.gearbox {
                    let stack = c.total_stack_width_mm();
                    if let Some(smaller) = super::cots::DIN_5402_NEEDLE_ROLLERS
                        .iter()
                        .rfind(|r| r.lengths_mm[0] <= stack + 0.05)
                    {
                        opts.push(opt(
                            FixActionId::CycloidDownsizeRollerForStack,
                            format!("Shrink Roller -> Ø{:.1}", smaller.diameter_mm),
                            format!(
                                "Use DIN 5402 Ø{:.1} x {:.1} mm roller that fits current {:.1} mm stack.",
                                smaller.diameter_mm, smaller.lengths_mm[0], stack
                            ),
                            false,
                            false,
                        ));
                    }
                }
                opts
            }
            IssueKind::InvalidStatorRadialGeometry => vec![opt(
                FixActionId::ClampStatorRadialId,
                "Shrink Stator ID",
                "Keep stator ID at least 6.5 mm smaller than stator OD.",
                true,
                false,
            )],
            IssueKind::NonSymmetricThreePhaseSlots | IssueKind::NonSymmetricToroidalSlots => {
                vec![opt(
                    FixActionId::SnapSymmetricalSlotCount,
                    "Snap Slots (x3)",
                    "Round stator slot/coil count to the nearest valid multiple of 3.",
                    true,
                    false,
                )]
            }
            IssueKind::UnbalancedSlotPoleCombination => vec![
                opt(
                    FixActionId::MotorAdjustPolesToSlots,
                    "Match Poles to Slots",
                    "Pick the closest balanced 3-phase pole pair count for current slots.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::MotorAdjustSlotsToPoles,
                    "Match Slots to Poles",
                    "Pick a balanced 3-phase slot count matching current rotor poles.",
                    false,
                    false,
                ),
            ],
            IssueKind::InvalidDistributedCoilSpan => vec![opt(
                FixActionId::ClampDistributedCoilSpan,
                "Clamp Coil Span",
                "Clamp coil span into valid [2, slots/2] range.",
                true,
                false,
            )],
            IssueKind::LongDistributedEndTurnOverhang => vec![
                opt(
                    FixActionId::DistributedClampOverhang,
                    "Trim Overhang",
                    "Compact distributed end-turn overhang below 0.85x stator stack height.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::MotorTallerStack,
                    "Taller Stack",
                    "Increase stator stack height above end-turn overhang.",
                    false,
                    false,
                ),
            ],
            IssueKind::ToroidalBuildExceedsAnnulus | IssueKind::ToroidalTurnsFoulShaftHub => vec![
                opt(
                    FixActionId::ToroidalShrinkCoilBuild,
                    "Compact Yoke / Build",
                    "Reduce toroidal yoke thickness and radial winding build to fit stator ID/OD.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::ToroidalWidenStatorAnnulus,
                    "Widen Stator Annulus",
                    "Adjust stator ID/OD to fit toroidal yoke, copper turns, and shaft hub.",
                    false,
                    false,
                ),
            ],
            IssueKind::SlotlessInsufficientBackIron => vec![
                opt(
                    FixActionId::SlotlessShrinkWindingThickness,
                    "Thin Airgap Winding",
                    "Slim slotless coil thickness to preserve >= 1.5 mm back-iron ring.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::ToroidalWidenStatorAnnulus,
                    "Widen Stator Annulus",
                    "Shrink stator ID or grow OD for thicker slotless back-iron.",
                    false,
                    false,
                ),
            ],
            IssueKind::CopperSlotFillExceeded => {
                let mut opts = vec![opt(
                    FixActionId::MotorSyncWindingFill,
                    "Auto-Scale Turns / Wire",
                    "Reduce turns/coil (raise Kv) until copper slot fill <= 56%.",
                    true,
                    false,
                )];
                if self.motor.stator_id_mm > rep.cots.rotor_bearing.od_mm + 6.0 {
                    opts.push(opt(
                        FixActionId::MotorDeepenSlotsSmallerId,
                        "Deepen Slots (ID-)",
                        "Shrink stator ID to increase slot area while keeping turns/Kv.",
                        false,
                        false,
                    ));
                }
                opts
            }
            IssueKind::RotorBackIronSaturates => vec![opt(
                FixActionId::ThickenRotorBackIron,
                "Thicken Back-Iron",
                "Increase steel rotor back-iron sleeve up to 3.2 mm to stay < 1.85 T.",
                true,
                false,
            )],
            IssueKind::StatorToothOrYokeSaturates => vec![
                opt(
                    FixActionId::MotorDeepenSlotsSmallerId,
                    "Shrink Stator ID",
                    "Thicken stator yoke by reducing stator ID.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::MotorReduceSlotCountWiderTeeth,
                    "Fewer Slots (Wider Teeth)",
                    "Drop slot count (e.g. 24N -> 18N) so tooth iron carries flux below 1.85 T.",
                    false,
                    false,
                ),
            ],
            IssueKind::BlockMagnetExceedsPolePitch => vec![
                opt(
                    FixActionId::MotorStepDownPolesForMagnet,
                    "Step Down Poles",
                    "Reduce pole pairs so stocked N52SH block width fits inside pole pitch.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::MotorUseArcMagnets,
                    "Use Custom Arc Magnets",
                    "Disable stocked N52SH block snapping and use custom curved N52SH arcs.",
                    false,
                    true,
                ),
            ],
            IssueKind::BlockMagnetExceedsBellCavity | IssueKind::BlockMagnetExceedsBellWall => {
                vec![
                    opt(
                        FixActionId::MotorSnapStackHeightToMagnet,
                        "Snap Stack to Block",
                        "Snap stator stack height to the nearest catalog N52SH block length.",
                        true,
                        false,
                    ),
                    opt(
                        FixActionId::MotorUseArcMagnets,
                        "Use Custom Arc Magnets",
                        "Disable stocked N52SH block snapping and use custom arc segments.",
                        false,
                        true,
                    ),
                ]
            }
            IssueKind::BlindInternalRingTeethCnc => vec![
                opt(
                    FixActionId::EnableSplitRingHousing,
                    "Split Ring Insert",
                    "Enable separate Wire-EDM/broached ring gear insert inside CNC barrel.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::SwitchFabTo3DPrint,
                    "Switch -> SLS Print",
                    "Switch fabrication process to SLS Nylon 3D Printing for monolithic ring teeth.",
                    false,
                    true,
                ),
            ],
            IssueKind::HousingFlangeThin | IssueKind::HousingCounterboreShallow => vec![
                opt(
                    FixActionId::ThickenHousingFlange,
                    "Thicken Flange",
                    "Increase flange thickness to fully seat screw counterbore & threads.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::DownsizeMountingBolt,
                    "Smaller Screw",
                    "Step down housing mounting screw size (M5 -> M4 -> M3 -> M2.5).",
                    false,
                    false,
                ),
            ],
            IssueKind::EndbellOdBreaksMountingBolts | IssueKind::EndbellEdgeMarginTight => vec![
                opt(
                    FixActionId::AutoFlareEndbellOd,
                    "Auto / Widen Endbell",
                    "Reset rear endbell OD to Auto so counterbores always keep >= 0.65 mm edge margin.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::DownsizeMountingBolt,
                    "Smaller Screw",
                    "Step down mounting screw size to fit inside current endbell rim.",
                    false,
                    false,
                ),
            ],
            IssueKind::OutputBearingOdExceedsHousing => vec![
                opt(
                    FixActionId::GrowGearboxToMatchMotor,
                    "Expand Gearbox / Housing",
                    "Grow gearbox ID so housing barrel encloses the output bearing cleanly.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::StepDownOutputBearingBore,
                    "Smaller Bearing",
                    "Compact carrier pin/orbit diameter to step down output bearing OD.",
                    false,
                    false,
                ),
            ],
            IssueKind::RotorBearingRadialClearanceTight => vec![opt(
                FixActionId::EnlargeStatorIdForRotorBearing,
                "Enlarge Stator ID",
                "Open stator bore >= rotor bearing OD + 2.2 mm for housing tower wall.",
                true,
                false,
            )],
            IssueKind::FineModuleForFdm => vec![
                opt(
                    FixActionId::PlanetaryIncreaseModule,
                    "Grow Module >= 0.75",
                    "Increase planetary gear module to >= 0.75 mm for 0.4 mm FDM printing.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::PlanetarySwitchGearsToSls,
                    "Switch -> SLS Nylon",
                    "Switch fabrication to SLS/MJF Nylon (higher resolution for fine modules).",
                    false,
                    true,
                ),
            ],
            IssueKind::NonCatalogPlanetBearingBore
            | IssueKind::NonCatalogCamBearingOd
            | IssueKind::NonCatalogCycloidRollerDia => vec![opt(
                FixActionId::SnapCotsCatalog,
                "Snap COTS Catalog",
                "Snap bearings, pins, and DIN 5402 rollers to exact stocked catalog specs.",
                true,
                false,
            )],
            IssueKind::OutputSealBoreMismatch => vec![opt(
                FixActionId::MatchBearingBoreToSeal,
                "Match Bearing -> Seal",
                "Nudge carrier OD to the closest stocked DIN 3760 Type-TC lip seal bore.",
                true,
                false,
            )],
            IssueKind::HelicalGearIncompatibleWith2D => vec![
                opt(
                    FixActionId::ZeroHelixAngle,
                    "Set Spur (0 deg)",
                    "Zero helix angle for straight Wire-EDM / Laser sheet gear cutting.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::SwitchGearsToCncHobbing,
                    "Switch Gears -> CNC",
                    "Change gear process to CNC Mill-Turn / Hobbing to cut helical teeth.",
                    false,
                    true,
                ),
            ],
            IssueKind::PartCannotBeStamped(part) | IssueKind::PartNeeds3DPocketsBeyondWireEdm(part) => {
                vec![opt(
                    FixActionId::SwitchHousingPartTo3DCapable(part),
                    if self.manufacturing.fabrication_process.is_printed() {
                        "Switch -> 3D Print"
                    } else {
                        "Switch -> CNC Turn"
                    },
                    "Use 3D machining/printing for stepped bearing bores and circlip grooves.",
                    true,
                    true,
                )]
            }
            IssueKind::RingInsertExceedsStampingThickness | IssueKind::GearsExceedStampingThickness => {
                vec![
                    opt(
                        FixActionId::SwitchGearsToWireEdm,
                        "Switch -> Wire-EDM",
                        "Cut thick gears/ring insert via Wire-EDM instead of 6.5 mm sheet stamping.",
                        true,
                        true,
                    ),
                    opt(
                        FixActionId::ThinGearFaceForStamping,
                        "Thin Face <= 6.4 mm",
                        "Reduce face/stack thickness to fit single-pass laser/stamping.",
                        false,
                        false,
                    ),
                ]
            }
            IssueKind::SteppedSunCamExceedsStampingThickness => vec![
                opt(
                    FixActionId::SwitchSunCamToCncTurn,
                    "Switch Sun -> CNC/EDM",
                    "Set sun/cam shaft process to Wire-EDM + Turn / CNC Mill-Turn.",
                    true,
                    true,
                ),
                opt(
                    FixActionId::ThinGearFaceForStamping,
                    "Thin Face <= 6.4 mm",
                    "Reduce total gear stack thickness below 6.5 mm.",
                    false,
                    false,
                ),
            ],
            IssueKind::ShortOutputBearingLife => vec![
                opt(
                    FixActionId::UpgradeOutputBearingSeries,
                    "Upsize Bearing",
                    "Grow carrier / output circle to step up to a higher-capacity bearing / RA crossed-roller.",
                    true,
                    false,
                ),
                opt(
                    FixActionId::DerateMotorCurrentForBearing,
                    "Derate Torque",
                    "Lower continuous/peak current so output bearing L10h meets >= 400 hrs.",
                    false,
                    false,
                ),
            ],
            IssueKind::LowOutputPinShearMargin => {
                let mut opts = Vec::new();
                if self.carrier_material != MaterialPreset::Steel4140 {
                    let target = if matches!(
                        self.carrier_material,
                        MaterialPreset::Petg | MaterialPreset::CarbonNylonPA12
                    ) {
                        "Upgrade Carrier -> Al/Steel"
                    } else {
                        "Upgrade Carrier -> 4140 Steel"
                    };
                    opts.push(opt(
                        FixActionId::UpgradeCarrierToMetal,
                        target,
                        "Use higher-strength carrier material to raise pin-bore crushing margin.",
                        true,
                        true,
                    ));
                }
                opts.push(opt(
                    FixActionId::StrengthenOutputPinsAndFlange,
                    "Upsize Pins / Flange",
                    "Increase pin count/diameter and carrier flange thickness.",
                    opts.is_empty(),
                    false,
                ));
                opts
            }
            IssueKind::LowCouplerFrictionMargin => {
                let mut opts = Vec::new();
                if matches!(
                    self.gear_material,
                    MaterialPreset::Petg | MaterialPreset::CarbonNylonPA12
                ) {
                    opts.push(opt(
                        FixActionId::UpgradeSunCamToMetal,
                        "Switch Sun -> 7075/4140",
                        "Use metal sun/cam hub for full bolt clamp preload & friction margin.",
                        true,
                        true,
                    ));
                }
                opts.push(opt(
                    FixActionId::UpsizeCouplerScrews,
                    "Upsize Coupler Screws",
                    "Expand sun/cam hub bore allowance for larger DIN 912 coupler bolts.",
                    opts.is_empty(),
                    false,
                ));
                opts
            }
        }
    }

    /// True if at least one issue has a single unambiguous deterministic fix.
    pub fn has_deterministic_issues(&self, report: &ValidationReport) -> bool {
        report
            .issues
            .iter()
            .any(|i| self.fix_options_for_issue(i).len() == 1)
    }

    /// Apply ONLY deterministic (single-choice) validation fixes cleanly, stopping if only
    /// multi-choice engineering trade-offs remain for the user to decide.
    pub fn auto_fix_deterministic(&mut self) {
        for _ in 0..8 {
            let rep = super::validate::validate_design(self);
            let mut next_action: Option<FixActionId> = None;
            for issue in &rep.issues {
                let opts = self.fix_options_for_issue(issue);
                if opts.len() == 1 {
                    next_action = Some(opts[0].id);
                    break;
                }
            }
            let Some(action) = next_action else {
                break;
            };
            self.apply_fix_action(action);
        }
    }

    /// Execute one specific fix action and run coupled downstream COTS / concentricity sync.
    pub fn apply_fix_action(&mut self, action: FixActionId) {
        let prelim = super::validate::validate_design(self);
        let skip_cots_snap = matches!(action, FixActionId::MatchBearingBoreToSeal);
        match action {
            FixActionId::SyncPlanetaryRingTeeth => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.auto_sync_ring_teeth = true;
                    g.ring_teeth = g.sun_teeth + 2 * g.planet_teeth;
                }
            }
            FixActionId::SetThreePlanets => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.num_planets = 3;
                }
            }
            FixActionId::GrowSunTeethMin => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.sun_teeth = g.sun_teeth.max(10);
                    g.ring_teeth = g.sun_teeth + 2 * g.planet_teeth;
                }
            }
            FixActionId::GrowPlanetTeethMin => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.planet_teeth = g.planet_teeth.max(12);
                    g.ring_teeth = g.sun_teeth + 2 * g.planet_teeth;
                }
            }
            FixActionId::SyncCycloidPinCount => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.auto_sync_pins = true;
                    c.pin_count = c.num_lobes + 1;
                }
            }
            FixActionId::GrowCycloidLobesMin => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.num_lobes = c.num_lobes.max(7);
                    c.pin_count = c.num_lobes + 1;
                }
            }
            FixActionId::GrowOutputPinsMin => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.output_pin_count = c.output_pin_count.max(4);
                }
            }
            FixActionId::SnapCotsCatalog => self.snap_to_cots(),
            FixActionId::SnapSymmetricalSlotCount => {
                self.motor.slot_count = ((self.motor.slot_count / 3).max(4)) * 3;
            }
            FixActionId::ClampDistributedCoilSpan => {
                if let StatorTopology::DistributedWound {
                    ref mut coil_pitch_slots,
                    ..
                } = self.motor.stator_topology
                {
                    let max_p = (self.motor.slot_count / 2).max(2);
                    *coil_pitch_slots = (*coil_pitch_slots).clamp(2, max_p);
                }
            }
            FixActionId::ClampStatorRadialId => {
                self.motor.stator_id_mm = self
                    .motor
                    .stator_id_mm
                    .min((self.motor.stator_od_mm - 7.0).max(8.0));
            }
            FixActionId::EnlargeStatorIdForRotorBearing => {
                let need_id = (prelim.cots.rotor_bearing.od_mm + 2.4)
                    .min(self.motor.stator_od_mm - 7.0)
                    .max(self.motor.stator_id_mm);
                self.motor.stator_id_mm = need_id;
            }
            FixActionId::SwitchHousingPartTo3DCapable(part) => {
                let replacement = if self.manufacturing.fabrication_process.is_printed() {
                    PartFabMethod::Print3D
                } else {
                    PartFabMethod::CncMillTurn
                };
                let pm = self.manufacturing.part_processes_mut();
                match part {
                    HousingPartKind::RingHousing => pm.ring_housing = replacement,
                    HousingPartKind::RotorBell => pm.rotor_bell = replacement,
                    HousingPartKind::RearEndbell => pm.rear_endbell = replacement,
                    HousingPartKind::PlanetCarrier => pm.planet_carrier = replacement,
                }
            }
            FixActionId::ThickenRotorBackIron => {
                self.manufacturing.rotor_back_iron_thickness_mm =
                    (self.manufacturing.rotor_back_iron_thickness_mm + 0.5).clamp(2.0, 3.2);
            }
            FixActionId::MatchBearingBoreToSeal => {
                let seal_bores = [15.0_f32, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0];
                let curr_bore = prelim.cots.main_output_bearing.bore_mm;
                let target_bore = seal_bores
                    .iter()
                    .copied()
                    .find(|&b| b >= curr_bore - 0.5)
                    .unwrap_or(60.0);
                match &mut self.gearbox {
                    GearboxSpec::Planetary(g) => {
                        let min_carrier = target_bore - 0.5;
                        while 2.0 * (g.carrier_orbit_radius_mm() + 0.5 * g.planet_bore_mm + 1.2)
                            < min_carrier
                            && g.module_mm < 2.0
                        {
                            g.module_mm = (g.module_mm + 0.05).min(2.0);
                        }
                    }
                    GearboxSpec::Cycloidal(c) => {
                        let need_circle = (target_bore - c.output_pin_dia_mm - 2.4).max(c.output_pin_circle_mm);
                        c.output_pin_circle_mm = need_circle;
                        let min_rp = 0.5 * c.output_pin_circle_mm + c.output_pin_dia_mm + c.eccentricity_mm + c.roller_radius_mm + 3.0;
                        c.pin_circle_radius_mm = c.pin_circle_radius_mm.max(min_rp);
                    }
                }
            }
            _ => self.apply_multi_choice_fix(action, &prelim),
        }

        // Coupled downstream cleanup (A4)
        self.gearbox.sync_derived();
        self.clamp_bores_for_gearbox();
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped && !skip_cots_snap {
            self.snap_to_cots();
            self.clamp_bores_for_gearbox();
        }
        if let GearboxSpec::Cycloidal(ref c) = self.gearbox {
            self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
        }
        if self.motor.auto_sync_emag {
            self.sync_emag_parameters();
        }
    }

    fn apply_multi_choice_fix(&mut self, action: FixActionId, prelim: &ValidationReport) {
        match action {
            FixActionId::CycloidThickenDiscsForRoller => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let need_stack = prelim.cots.cycloidal_ring_roller_length_mm + 0.15;
                    let n = c.disc_count.clamp(1, 2) as f32;
                    let t = ((need_stack - (n - 1.0) * c.disc_spacing_mm()) / n).clamp(2.8, 16.0);
                    c.disc_thickness_mm = ((t * 10.0).ceil()) / 10.0;
                }
            }
            FixActionId::CycloidDownsizeRollerForStack => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let stack = c.total_stack_width_mm();
                    if let Some(smaller) = super::cots::DIN_5402_NEEDLE_ROLLERS
                        .iter()
                        .rfind(|r| r.lengths_mm[0] <= stack + 0.05)
                    {
                        c.roller_radius_mm = smaller.diameter_mm * 0.5;
                    }
                }
            }
            FixActionId::CycloidReduceEccentricity => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let max_e = (0.58 * c.pin_circle_radius_mm) / c.pin_count.max(6) as f32;
                    c.eccentricity_mm = c.eccentricity_mm.min(max_e).clamp(0.35, 2.2);
                    for _ in 0..5 {
                        let rho = c.min_profile_curvature_radius_mm();
                        if c.roller_radius_mm + 0.5 * c.backlash_mm < rho * 0.80
                            && c.profile_curvature_ratio() < 0.68
                        {
                            break;
                        }
                        c.eccentricity_mm = (c.eccentricity_mm * 0.82).max(0.35);
                    }
                }
            }
            FixActionId::CycloidExpandPinCircle => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    for _ in 0..10 {
                        let chord = 2.0
                            * c.pin_circle_radius_mm
                            * (std::f32::consts::PI / c.pin_count.max(6) as f32).sin();
                        let rho = c.min_profile_curvature_radius_mm();
                        if c.profile_curvature_ratio() < 0.68
                            && chord - 2.0 * c.roller_radius_mm > 0.6
                            && c.roller_radius_mm + 0.5 * c.backlash_mm < rho * 0.80
                        {
                            break;
                        }
                        c.pin_circle_radius_mm += 2.5;
                    }
                }
            }
            FixActionId::CycloidShrinkRollerRadius => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let rho = c.min_profile_curvature_radius_mm();
                    let max_r = (rho * 0.82 - 0.5 * c.backlash_mm).max(0.75);
                    if let Some(smaller) = super::cots::DIN_5402_NEEDLE_ROLLERS
                        .iter()
                        .rfind(|r| r.diameter_mm * 0.5 <= max_r && r.diameter_mm * 0.5 < c.roller_radius_mm - 0.05)
                        .or_else(|| {
                            super::cots::DIN_5402_NEEDLE_ROLLERS
                                .iter()
                                .rfind(|r| r.diameter_mm * 0.5 <= max_r)
                        })
                    {
                        c.roller_radius_mm = smaller.diameter_mm * 0.5;
                    } else {
                        c.roller_radius_mm = (c.roller_radius_mm * 0.75).max(0.75);
                    }
                }
            }
            FixActionId::CycloidExpandPinCircleAndOutCircle => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let r_in = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm + 2.6;
                    let hole_r = c.disc_output_hole_radius_mm();
                    let min_out_c = 2.0 * (r_in + hole_r + 0.4);
                    c.output_pin_circle_mm = c.output_pin_circle_mm.max(min_out_c);
                    let need_rp = 0.5 * c.output_pin_circle_mm
                        + hole_r
                        + c.eccentricity_mm
                        + c.roller_radius_mm
                        + 2.4;
                    c.pin_circle_radius_mm = c.pin_circle_radius_mm.max(need_rp);
                }
            }
            FixActionId::CycloidShrinkOutputPinCircle => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    let r_in = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm + 2.2;
                    let r_out = c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 2.2;
                    c.output_pin_circle_mm = (r_in + r_out).max(c.cam_bearing_od_mm + 6.0);
                }
            }
            FixActionId::CycloidShrinkOutputPinDia => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    if let Some(smaller) = super::cots::DIN_6325_PINS
                        .iter()
                        .rfind(|p| p.diameter_mm < c.output_pin_dia_mm - 0.1 && p.diameter_mm >= 2.0)
                    {
                        c.output_pin_dia_mm = smaller.diameter_mm;
                    } else {
                        c.output_pin_dia_mm = (c.output_pin_dia_mm - 0.8).max(2.0);
                    }
                }
            }
            FixActionId::CycloidReduceOutputPinCount => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.output_pin_count = c.output_pin_count.saturating_sub(1).max(4);
                }
            }
            FixActionId::CycloidShrinkInputBore => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.input_bore_mm = (c.cam_bearing_od_mm - 3.6).min(c.input_bore_mm - 1.0).max(3.0);
                    if let Some(smaller_brg) = super::cots::ISO_6700_BEARINGS
                        .iter()
                        .chain(super::cots::ISO_6800_BEARINGS.iter())
                        .filter(|b| b.bore_mm >= c.input_bore_mm + 2.0 && b.od_mm < c.cam_bearing_od_mm)
                        .max_by(|a, b| a.od_mm.total_cmp(&b.od_mm))
                    {
                        c.cam_bearing_od_mm = smaller_brg.od_mm;
                    }
                }
            }
            FixActionId::CycloidStepUpCamBearing => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.cam_bearing_od_mm = (c.input_bore_mm + 4.5).max(c.cam_bearing_od_mm + 2.0);
                }
            }
            FixActionId::CycloidTwoDiscsSplitStack => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.disc_count = 2;
                    c.disc_thickness_mm = (c.disc_thickness_mm * 0.5).clamp(2.8, 12.0);
                }
            }
            FixActionId::CycloidTwoBalancedDiscsSameThick => {
                if let GearboxSpec::Cycloidal(ref mut c) = self.gearbox {
                    c.disc_count = 2;
                }
            }
            FixActionId::PlanetaryReducePlanetCount => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    let sum = g.sun_teeth + g.ring_teeth;
                    if sum.is_multiple_of(g.num_planets.saturating_sub(1).max(2)) && g.num_planets > 2 {
                        g.num_planets -= 1;
                    } else if let Some(np) = [3_u32, 4, 2, 5, 6]
                        .into_iter()
                        .find(|&n| n != g.num_planets && sum.is_multiple_of(n))
                    {
                        g.num_planets = np;
                    } else {
                        g.num_planets = g.num_planets.saturating_sub(1).max(2);
                    }
                }
            }
            FixActionId::PlanetaryAdjustTeethForSpacing => {
                self.snap_planetary_to_valid();
            }
            FixActionId::PlanetaryApplyProfileShift => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    let sin_a = g.pressure_angle_deg.to_radians().sin().max(0.1);
                    let min_t = 2.0 / (sin_a * sin_a);
                    let sun_need = ((min_t - g.sun_teeth as f32) * 0.5 * sin_a * sin_a).clamp(0.0, 0.55);
                    let plan_need = ((min_t - g.planet_teeth as f32) * 0.5 * sin_a * sin_a).clamp(0.0, 0.55);
                    g.profile_shift_sun = g.profile_shift_sun.max(sun_need);
                    g.profile_shift_planet = g.profile_shift_planet.max(plan_need);
                }
            }
            FixActionId::PlanetaryIncreaseTeethForUndercut => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    let old_r_pd = g.module_mm * g.ring_teeth.max(1) as f32;
                    let target_ratio = (g.ring_teeth as f32 / g.sun_teeth.max(1) as f32)
                        .round()
                        .clamp(4.0, 12.0) as u32;
                    g.sun_teeth = g.sun_teeth.max(17);
                    let raw_zp = ((target_ratio - 1) * g.sun_teeth) / 2;
                    g.planet_teeth = raw_zp.max(17);
                    let np = g.num_planets.clamp(2, 6);
                    for off in 0..8 {
                        let zp_try = g.planet_teeth + off;
                        let zr_try = g.sun_teeth + 2 * zp_try;
                        if (g.sun_teeth + zr_try).is_multiple_of(np) {
                            g.planet_teeth = zp_try;
                            g.ring_teeth = zr_try;
                            break;
                        }
                    }
                    g.module_mm = (old_r_pd / g.ring_teeth.max(1) as f32).clamp(0.45, 2.0);
                }
            }
            FixActionId::PlanetaryIncreaseModule => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    let floor = if self.manufacturing.fabrication_process == FabricationProcess::FdmPolymer {
                        0.75
                    } else {
                        0.50
                    };
                    g.module_mm = (g.module_mm + 0.15).max(floor).clamp(0.45, 2.2);
                }
            }
            FixActionId::PlanetaryShrinkGearBores => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.sun_bore_mm = (g.sun_root_dia_mm() - 2.4).min(g.sun_bore_mm).max(3.0);
                    g.planet_bore_mm = (g.planet_root_dia_mm() - 3.2).min(g.planet_bore_mm).max(5.0);
                }
            }
            FixActionId::PlanetaryShrinkOutputBoltCircle => {
                if let GearboxSpec::Planetary(ref g) = self.gearbox {
                    let orbit_r = g.carrier_orbit_radius_mm();
                    let safe_bcd = (2.0 * (orbit_r - 0.5 * g.planet_bore_mm - 2.2)).max(20.0);
                    self.housing.output_bolt_circle_mm =
                        self.housing.output_bolt_circle_mm.min(safe_bcd);
                }
            }
            FixActionId::PlanetarySwitchGearsToSls => {
                self.apply_fabrication_process(FabricationProcess::SlsMjfNylon);
            }
            FixActionId::MotorSyncWindingFill => {
                if let StatorTopology::SlottedConcentrated {
                    ref mut slot_fill_factor,
                } = self.motor.stator_topology
                {
                    *slot_fill_factor = (*slot_fill_factor).min(0.44);
                }
                for _ in 0..16 {
                    let em = super::emag::analyze_stator_emag(self);
                    if em.actual_copper_fill <= 0.56 {
                        break;
                    }
                    if self.motor.turns_per_coil > 3 {
                        self.motor.turns_per_coil = (self.motor.turns_per_coil * 4 / 5).max(3);
                    } else {
                        self.motor.kv_rpm_per_v = (self.motor.kv_rpm_per_v * 1.25).min(550.0);
                    }
                }
            }
            FixActionId::MotorDeepenSlotsSmallerId => {
                let min_id = (prelim.cots.rotor_bearing.od_mm + 2.4).max(14.0);
                self.motor.stator_id_mm = (self.motor.stator_id_mm - 3.0).max(min_id);
            }
            FixActionId::MotorAdjustPolesToSlots => {
                if let Some(pp) = (4..=24)
                    .min_by_key(|&cand| {
                        if is_balanced_3phase(self.motor.slot_count, cand) {
                            (cand as i32 - self.motor.pole_pairs as i32).abs()
                        } else {
                            999
                        }
                    })
                    .filter(|&pp| is_balanced_3phase(self.motor.slot_count, pp))
                {
                    self.motor.pole_pairs = pp;
                }
            }
            FixActionId::MotorAdjustSlotsToPoles => {
                if let Some(q) = (9..=72)
                    .step_by(3)
                    .min_by_key(|&cand| {
                        if is_balanced_3phase(cand, self.motor.pole_pairs) {
                            (cand as i32 - self.motor.slot_count as i32).abs()
                        } else {
                            999
                        }
                    })
                    .filter(|&q| is_balanced_3phase(q, self.motor.pole_pairs))
                {
                    self.motor.slot_count = q;
                }
            }
            FixActionId::MotorReduceSlotCountWiderTeeth => {
                if self.motor.slot_count >= 18 {
                    self.motor.slot_count = (self.motor.slot_count - 6).max(12);
                    if !is_balanced_3phase(self.motor.slot_count, self.motor.pole_pairs) {
                        self.apply_multi_choice_fix(FixActionId::MotorAdjustPolesToSlots, prelim);
                    }
                }
            }
            FixActionId::MotorTallerStack => {
                self.motor.stator_height_mm = (self.motor.stator_height_mm + 4.0).clamp(8.0, 35.0);
            }
            FixActionId::MotorStepDownPolesForMagnet => {
                for cand_pp in (4..self.motor.pole_pairs).rev() {
                    if !is_balanced_3phase(self.motor.slot_count, cand_pp) {
                        continue;
                    }
                    let pitch = std::f32::consts::TAU
                        * (0.5 * self.motor.stator_od_mm + super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM)
                        / (2 * cand_pp) as f32;
                    let blk = super::cots::nearest_n52sh_block_magnet(
                        self.motor.stator_height_mm,
                        pitch,
                        2.0,
                    );
                    if blk.width_mm <= pitch * 0.92 {
                        self.motor.pole_pairs = cand_pp;
                        break;
                    }
                }
            }
            FixActionId::MotorUseArcMagnets => {
                self.manufacturing.use_standard_block_magnets = false;
            }
            FixActionId::MotorSnapStackHeightToMagnet => {
                let snapped_h = [10.0_f32, 12.0, 15.0, 18.0, 20.0, 25.0]
                    .into_iter()
                    .find(|&h| h + 0.4 >= prelim.cots.rotor_block_magnet.length_mm)
                    .unwrap_or(15.0);
                self.motor.stator_height_mm = snapped_h;
                let need_bi = (prelim.cots.rotor_block_magnet.thickness_mm + 0.2).clamp(1.8, 3.2);
                self.manufacturing.rotor_back_iron_thickness_mm =
                    self.manufacturing.rotor_back_iron_thickness_mm.max(need_bi);
            }
            FixActionId::ToroidalShrinkCoilBuild => {
                let radial_span = 0.5 * (self.motor.stator_od_mm - self.motor.stator_id_mm).max(6.0);
                if let StatorTopology::ToroidalWound {
                    ref mut yoke_thickness_mm,
                    ref mut radial_build_mm,
                } = self.motor.stator_topology
                {
                    *radial_build_mm = (*radial_build_mm).min(radial_span * 0.24).clamp(1.2, 3.5);
                    let avail = (radial_span - 2.0 * *radial_build_mm - 0.5).max(2.0);
                    *yoke_thickness_mm = (*yoke_thickness_mm).min(avail).max(2.0);
                }
            }
            FixActionId::ToroidalWidenStatorAnnulus => {
                let need_id = self.gearbox.input_bore_mm() + 10.5;
                self.motor.stator_id_mm = self.motor.stator_id_mm.max(need_id);
                self.motor.stator_od_mm = self.motor.stator_od_mm.max(self.motor.stator_id_mm + 16.0);
            }
            FixActionId::DistributedClampOverhang => {
                if let StatorTopology::DistributedWound {
                    ref mut end_turn_overhang_mm,
                    ..
                } = self.motor.stator_topology
                {
                    *end_turn_overhang_mm = (self.motor.stator_height_mm * 0.75).clamp(2.0, 8.0);
                }
            }
            FixActionId::SlotlessShrinkWindingThickness => {
                let radial_span = 0.5 * (self.motor.stator_od_mm - self.motor.stator_id_mm).max(6.0);
                if let StatorTopology::Slotless {
                    ref mut winding_thickness_mm,
                    ..
                } = self.motor.stator_topology
                {
                    *winding_thickness_mm = (radial_span - 2.0).min(*winding_thickness_mm).clamp(1.2, 4.5);
                }
            }
            FixActionId::GrowGearboxToMatchMotor => {
                let need_id = prelim
                    .dims
                    .rotor_bell_od_mm
                    .max(prelim.cots.main_output_bearing.od_mm + 2.0)
                    + 3.0;
                match &mut self.gearbox {
                    GearboxSpec::Planetary(g) => {
                        let ring_denom = (g.ring_teeth as f32 + 2.0 * (1.25 + g.ring_profile_shift())).max(10.0);
                        g.module_mm = g.module_mm.max((need_id / ring_denom).clamp(0.45, 2.2));
                    }
                    GearboxSpec::Cycloidal(c) => {
                        let min_rp = 0.5 * need_id - c.roller_radius_mm - 2.0;
                        c.pin_circle_radius_mm = c.pin_circle_radius_mm.max(min_rp);
                    }
                }
            }
            FixActionId::ShrinkStatorToMatchGearbox => {
                let cap_od = match &self.gearbox {
                    GearboxSpec::Planetary(g) => g.ring_root_dia_mm() - 12.0,
                    GearboxSpec::Cycloidal(c) => c.min_housing_id_mm() - 14.0,
                };
                self.motor.stator_od_mm = cap_od.clamp(32.0, self.motor.stator_od_mm);
                self.motor.stator_id_mm = self.motor.stator_id_mm.min(self.motor.stator_od_mm - 8.0);
            }
            FixActionId::ThickenHousingFlange => {
                let need = (prelim.cots.housing_bolt.nominal_d_mm * 0.85)
                    .max(prelim.cots.housing_bolt.head_height_mm * 0.95)
                    .clamp(3.2, 10.0);
                self.housing.flange_thickness_mm = self.housing.flange_thickness_mm.max(need);
            }
            FixActionId::DownsizeMountingBolt => {
                let curr_d = prelim.cots.housing_bolt.nominal_d_mm;
                let next_d = if curr_d >= 5.0 {
                    4.0
                } else if curr_d >= 4.0 {
                    3.0
                } else {
                    2.5
                };
                self.housing.mounting_bolt_dia_mm = next_d;
            }
            FixActionId::AutoFlareEndbellOd => {
                self.housing.endbell_od_mm = 0.0;
            }
            FixActionId::StepDownOutputBearingBore => match &mut self.gearbox {
                GearboxSpec::Planetary(g) => {
                    g.planet_bore_mm = (g.planet_bore_mm - 3.0).max(5.0);
                }
                GearboxSpec::Cycloidal(c) => {
                    c.output_pin_circle_mm = (c.output_pin_circle_mm - 6.0).max(c.cam_bearing_od_mm + 8.0);
                }
            },
            FixActionId::UpgradeOutputBearingSeries => match &mut self.gearbox {
                GearboxSpec::Planetary(g) => {
                    g.module_mm = (g.module_mm * 1.18).clamp(0.55, 2.2);
                }
                GearboxSpec::Cycloidal(c) => {
                    c.pin_circle_radius_mm = (c.pin_circle_radius_mm + 5.0).min(78.0);
                    c.output_pin_circle_mm = c.output_pin_circle_mm.max(c.pin_circle_radius_mm * 1.18);
                }
            },
            FixActionId::DerateMotorCurrentForBearing => {
                self.motor.cont_current_a = (self.motor.cont_current_a * 0.78).max(4.0);
                self.motor.peak_current_a = (self.motor.peak_current_a * 0.78).max(self.motor.cont_current_a * 1.4);
            }
            FixActionId::UpgradeCarrierToMetal => {
                self.carrier_material = if matches!(
                    self.carrier_material,
                    MaterialPreset::Petg | MaterialPreset::CarbonNylonPA12
                ) {
                    MaterialPreset::Aluminum7075
                } else {
                    MaterialPreset::Steel4140
                };
                let pm = self.manufacturing.part_processes_mut();
                if pm.planet_carrier == PartFabMethod::Print3D {
                    pm.planet_carrier = PartFabMethod::CncMillTurn;
                }
            }
            FixActionId::StrengthenOutputPinsAndFlange => {
                self.housing.flange_thickness_mm = (self.housing.flange_thickness_mm + 1.5).clamp(4.0, 12.0);
                match &mut self.gearbox {
                    GearboxSpec::Planetary(g) => {
                        g.planet_bore_mm = (g.planet_bore_mm + 2.0).min(g.planet_root_dia_mm() - 2.8);
                    }
                    GearboxSpec::Cycloidal(c) => {
                        c.output_pin_count = (c.output_pin_count + 2).min(10);
                        c.output_pin_dia_mm = (c.output_pin_dia_mm + 1.0).min(8.0);
                    }
                }
            }
            FixActionId::UpgradeSunCamToMetal => {
                self.gear_material = MaterialPreset::Steel4140;
                let pm = self.manufacturing.part_processes_mut();
                if pm.sun_or_cam == PartFabMethod::Print3D {
                    pm.sun_or_cam = PartFabMethod::CncMillTurn;
                }
            }
            FixActionId::UpsizeCouplerScrews => {
                match &mut self.gearbox {
                    GearboxSpec::Planetary(g) => {
                        g.sun_bore_mm = g.sun_bore_mm.max(8.0).min((g.sun_root_dia_mm() - 2.0).max(4.0));
                    }
                    GearboxSpec::Cycloidal(c) => {
                        c.input_bore_mm = c.input_bore_mm.max(8.0).min((c.cam_bearing_od_mm - 3.5).max(4.0));
                    }
                }
                self.motor.stator_id_mm = self.motor.stator_id_mm.max(28.0).min(self.motor.stator_od_mm - 8.0);
            }
            FixActionId::EnableSplitRingHousing => {
                self.manufacturing.split_ring_housing = true;
            }
            FixActionId::SwitchFabTo3DPrint => {
                self.apply_fabrication_process(FabricationProcess::SlsMjfNylon);
            }
            FixActionId::ZeroHelixAngle => {
                if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
                    g.helix_angle_deg = 0.0;
                }
            }
            FixActionId::SwitchGearsToCncHobbing => {
                let pm = self.manufacturing.part_processes_mut();
                pm.sun_or_cam = PartFabMethod::CncMillTurn;
                pm.planet_or_disc = PartFabMethod::CncMillTurn;
                pm.ring_insert = PartFabMethod::CncMillTurn;
            }
            FixActionId::SwitchGearsToWireEdm => {
                let gear_face_total = self.gearbox.face_width_total_mm();
                let plate_thick = match &self.gearbox {
                    GearboxSpec::Planetary(g) => g.face_width_mm,
                    GearboxSpec::Cycloidal(c) => c.disc_thickness_mm,
                };
                let pm = self.manufacturing.part_processes_mut();
                if gear_face_total > 6.5 && pm.ring_insert == PartFabMethod::StampedOrLaserSheet {
                    pm.ring_insert = PartFabMethod::WireEdm;
                }
                if plate_thick > 6.5 && pm.planet_or_disc == PartFabMethod::StampedOrLaserSheet {
                    pm.planet_or_disc = PartFabMethod::WireEdm;
                }
            }
            FixActionId::SwitchSunCamToCncTurn => {
                self.manufacturing.part_processes_mut().sun_or_cam = PartFabMethod::CncMillTurn;
            }
            FixActionId::ThinGearFaceForStamping => match &mut self.gearbox {
                GearboxSpec::Planetary(g) => {
                    g.face_width_mm = g.face_width_mm.min(6.4);
                }
                GearboxSpec::Cycloidal(c) => {
                    let n = c.disc_count.clamp(1, 2) as f32;
                    let max_d = ((6.4 - (n - 1.0) * c.disc_spacing_mm()) / n).max(2.5);
                    c.disc_thickness_mm = c.disc_thickness_mm.min(max_d);
                }
            },
            _ => {}
        }
    }

    /// Adjust active gearbox/stator geometry and coupled clearances to the nearest
    /// constraint-clean configuration (`validate_design().is_clean()`), resolving both
    /// deterministic issues and safe geometric default choices while preserving fab process.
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
                coil_pitch_slots,
                end_turn_overhang_mm,
                ..
            } => {
                let max_pitch = (self.motor.slot_count / 2).max(2);
                *coil_pitch_slots = (*coil_pitch_slots).clamp(2, max_pitch);
                *end_turn_overhang_mm = (*end_turn_overhang_mm).min(self.motor.stator_height_mm * 0.85);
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
            if self.manufacturing.fabrication_process == FabricationProcess::FdmPolymer
                && g.module_mm < 0.65
            {
                g.module_mm = 0.75;
            }
        }
        // Sanitize incompatible 2D processes on 3D multi-stepped housings and thick gears
        {
            let is_printed = self.manufacturing.fabrication_process.is_printed();
            let total_face = self.gearbox.face_width_total_mm();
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
            if total_face > 6.5 && pm.ring_insert == PartFabMethod::StampedOrLaserSheet {
                pm.ring_insert = PartFabMethod::WireEdm;
            }
            if plate_thick > 6.5 && pm.planet_or_disc == PartFabMethod::StampedOrLaserSheet {
                pm.planet_or_disc = PartFabMethod::WireEdm;
            }
            if total_face > 6.5 && pm.sun_or_cam == PartFabMethod::StampedOrLaserSheet {
                pm.sun_or_cam = PartFabMethod::CncMillTurn;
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
                for cand_pp in (4..=self.motor.pole_pairs).rev() {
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
                    if blk.width_mm <= pitch * 0.92 && blk.length_mm <= self.motor.stator_height_mm + 0.4 {
                        fitted_pp = Some(cand_pp);
                        break;
                    }
                }
                if let Some(pp) = fitted_pp {
                    self.motor.pole_pairs = pp;
                } else {
                    let snapped_h = [10.0_f32, 12.0, 15.0, 18.0, 20.0, 25.0]
                        .into_iter()
                        .min_by(|a, b| {
                            (a - self.motor.stator_height_mm)
                                .abs()
                                .total_cmp(&(b - self.motor.stator_height_mm).abs())
                        })
                        .unwrap_or(12.0);
                    self.motor.stator_height_mm = snapped_h;
                }
            }
        }

        // Resolve rotor bearing clearance & flux saturation BEFORE gearbox sizing so bell OD settles first
        let prelim_m = super::validate::validate_design(self);
        if prelim_m.cots.rotor_bearing.od_mm > self.motor.effective_inner_bore_mm() - 1.2 {
            let need_id = (prelim_m.cots.rotor_bearing.od_mm + 2.2)
                .min(self.motor.stator_od_mm - 7.0)
                .max(self.motor.stator_id_mm);
            self.motor.stator_id_mm = need_id;
        }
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

        match self.gearbox.kind() {
            GearboxKind::Planetary => self.snap_planetary_to_valid(),
            GearboxKind::Cycloidal => self.snap_cycloidal_to_valid(),
        }

        // Resolve flange/endbell/roller stack/copper fill/margin defaults after gearbox size settles
        for _ in 0..6 {
            let rep = super::validate::validate_design(self);
            if rep.is_clean() {
                break;
            }
            let mut acted = false;
            for issue in &rep.issues {
                let opts = self.fix_options_for_issue(issue);
                let chosen = opts
                    .iter()
                    .find(|o| o.is_recommended_default && !o.is_process_or_material_change)
                    .or_else(|| opts.iter().find(|o| !o.is_process_or_material_change))
                    .or_else(|| opts.iter().find(|o| o.is_recommended_default))
                    .or_else(|| opts.first());
                if let Some(o) = chosen {
                    self.apply_fix_action(o.id);
                    acted = true;
                    break;
                }
            }
            if !acted {
                break;
            }
        }

        if self.housing.endbell_od_mm > 0.5 {
            let prelim = super::validate::validate_design(self);
            let (lo, hi) = self.endbell_od_bounds(prelim.dims.housing_od_mm, &prelim.cots);
            self.housing.endbell_od_mm = self.housing.endbell_od_mm.clamp(lo, hi);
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
        let rotor_bell_od = self.effective_rotor_bell_od_mm();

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
        let rotor_bell_od = self.effective_rotor_bell_od_mm();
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
                    super::cots::nearest_din5402_roller(c.roller_radius_mm * 2.0).diameter_mm * 0.5;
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
                let mut roller_spec = super::cots::nearest_din5402_roller(c.roller_radius_mm * 2.0);
                if roller_spec.diameter_mm * 0.5 > rr_hi
                    && let Some(smaller) = super::cots::DIN_5402_NEEDLE_ROLLERS
                        .iter()
                        .rfind(|r| r.diameter_mm * 0.5 <= rr_hi + 1e-3)
                {
                    roller_spec = smaller;
                }
                c.roller_radius_mm = roller_spec.diameter_mm * 0.5;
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
