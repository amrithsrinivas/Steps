use super::cots::{
    BearingSeries, ResolvedCotsBom, nearest_din5402_roller, resolve_cots_bom_with_emag,
};
use super::emag::{EmagAnalysis, analyze_stator_emag};
use super::params::{
    ActuatorDesign, EngineeringMode, GearboxSpec, MaterialPreset, PartFabMethod, StatorTopology,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IssueSeverity {
    Warning,
    Error,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HousingPartKind {
    RingHousing,
    RotorBell,
    RearEndbell,
    PlanetCarrier,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IssueKind {
    // Planetary
    SunTeethTooSmall,
    PlanetTeethTooSmall,
    PlanetaryCenterDistanceMismatch,
    ZeroPlanetsConfigured,
    EqualSpacingAssemblyFailed,
    AdjacentPlanetsCollide,
    SunToothUndercut,
    PlanetToothUndercut,
    SunBoreWallThin,
    PlanetBoreWallThin,
    MotorOdWiderThanRingGear,
    OutputBoltCircleOverlapPlanets,
    // Cycloidal
    TooFewCycloidLobes,
    CycloidPinLobeMismatch,
    CycloidLobeCusp,
    CycloidHighPressureAngle,
    OuterRingRollersCollide,
    RollerRadiusUndercut,
    EccentricCamWallThin,
    OutputHolesBreakEccentricBore,
    OutputHolesBreakLobes,
    TooFewOutputCarrierPins,
    AdjacentOutputPinHolesOverlap,
    SingleDiscUnbalance,
    MotorOdWiderThanPinRing,
    // Stator & EMAG
    InvalidStatorRadialGeometry,
    NonSymmetricThreePhaseSlots,
    UnbalancedSlotPoleCombination,
    InvalidDistributedCoilSpan,
    LongDistributedEndTurnOverhang,
    NonSymmetricToroidalSlots,
    ToroidalBuildExceedsAnnulus,
    ToroidalTurnsFoulShaftHub,
    SlotlessInsufficientBackIron,
    CopperSlotFillExceeded,
    RotorBackIronSaturates,
    StatorToothOrYokeSaturates,
    BlockMagnetExceedsPolePitch,
    BlockMagnetExceedsBellCavity,
    BlockMagnetExceedsBellWall,
    // Housing, COTS, Bearings, Process & Safety Margins
    BlindInternalRingTeethCnc,
    HousingFlangeThin,
    HousingCounterboreShallow,
    EndbellOdBreaksMountingBolts,
    EndbellEdgeMarginTight,
    OutputBearingOdExceedsHousing,
    RotorBearingRadialClearanceTight,
    FineModuleForFdm,
    NonCatalogPlanetBearingBore,
    NonCatalogCamBearingOd,
    NonCatalogCycloidRollerDia,
    CycloidRollerExceedsStackWidth,
    OutputSealBoreMismatch,
    HelicalGearIncompatibleWith2D,
    PartCannotBeStamped(HousingPartKind),
    PartNeeds3DPocketsBeyondWireEdm(HousingPartKind),
    RingInsertExceedsStampingThickness,
    GearsExceedStampingThickness,
    SteppedSunCamExceedsStampingThickness,
    ShortOutputBearingLife,
    LowOutputPinShearMargin,
    LowCouplerFrictionMargin,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ValidationIssue {
    pub kind: IssueKind,
    pub severity: IssueSeverity,
    pub title: String,
    pub detail: String,
}

impl ValidationIssue {
    fn error(kind: IssueKind, title: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            kind,
            severity: IssueSeverity::Error,
            title: title.into(),
            detail: detail.into(),
        }
    }

    fn warning(kind: IssueKind, title: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            kind,
            severity: IssueSeverity::Warning,
            title: title.into(),
            detail: detail.into(),
        }
    }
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
    pub endbell_od_mm: f32,
    pub total_length_mm: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MassBreakdown {
    pub sun_gear_g: f32,
    pub planets_total_g: f32,
    pub ring_housing_g: f32,
    pub ring_gear_insert_g: f32,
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

/// Single source of truth for axial Z-stack and radial layout bounds (millimeters),
/// computed once inside `validate_design` and shared by CAD builders, exporters, and viewport bounds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorEnvelope {
    pub driver_bay_mm: f32,
    pub pcb_thickness_mm: f32,
    pub z_gear_bot: f32,
    pub z_gear_top: f32,
    pub z_carrier_bot: f32,
    pub z_carrier_top: f32,
    pub z_out_brg_bot: f32,
    pub z_out_brg_top: f32,
    pub z_motor_top: f32,
    pub z_motor_bot: f32,
    pub z_pcb_top: f32,
    pub z_pcb_bot: f32,
    pub z_endbell_top: f32,
    pub z_endbell_bot: f32,
    pub stator_z0: f32,
    pub stator_z1: f32,
    pub z_rear_brg_0: f32,
    pub z_rear_brg_1: f32,
    pub housing_inner_r: f32,
    pub housing_outer_r: f32,
    pub mnt_bolt_pcd_r: f32,
    pub flange_outer_r: f32,
    pub ring_pocket_r: f32,
    pub insert_or: f32,
    /// Shared anti-rotation dowel layout `(pin_pcd_r, pin_r, count)` for split `RingGearInsert`,
    /// derived strictly from `insert_or` so `gearbox.rs`, `parts.rs`, and `bom.rs` never diverge.
    pub ring_insert_dowels: Option<(f32, f32, u32)>,
    pub carrier_od_r: f32,
    pub coupler_bolt_pcd_r: Option<f32>,
    pub mag_ir: f32,
    pub mag_ro: f32,
    pub z_mag_bot: f32,
    pub z_mag_top: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ValidationReport {
    pub issues: Vec<ValidationIssue>,
    pub dims: DerivedDimensions,
    pub envelope: ActuatorEnvelope,
    pub mass: MassBreakdown,
    pub cots: ResolvedCotsBom,
    pub emag: EmagAnalysis,
    /// ISO 281 fatigue life of main output bearing under rated continuous cantilever moment (hours).
    pub bearing_l10h_hours: f32,
    /// Static overturning moment safety factor C0 / P_peak on main output bearing.
    pub moment_safety_factor: f32,
    /// Peak-torque pin/carrier dowel shear, bearing crushing & cantilever bending safety factor.
    pub pin_shear_sf: f32,
    /// Motor-to-sun clamp/key slip safety factor at peak motor torque.
    pub coupler_slip_sf: f32,
    /// True if stator tooth, stator yoke, and rotor yoke flux remain below 1.85 T saturation knee.
    pub tooth_saturation_ok: bool,
    pub dfm_ready: bool,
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

    let rotor_bell_od = design.effective_rotor_bell_od_mm();
    let driver_bay_mm = (m.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let rotor_bell_height = m.rotor_bell_height_mm();
    let gear_face_total = design.gearbox.face_width_total_mm();

    // Compute EMAG once and reuse for COTS resolution and validation
    let emag = analyze_stator_emag(design);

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
            let p_tip = g.planet_tip_dia_mm();
            let r_root = g.ring_root_dia_mm();
            let orb = g.carrier_orbit_radius_mm();
            let tip_clr = if g.num_planets > 1 {
                let center_dist = 2.0 * orb * (std::f32::consts::PI / g.num_planets as f32).sin();
                center_dist - p_tip
            } else {
                planet_p
            };

            let h_id = (r_root + 2.2).max(rotor_bell_od + 3.0);

            if g.sun_teeth < 8 {
                issues.push(ValidationIssue::error(
                    IssueKind::SunTeethTooSmall,
                    "Sun tooth count too small",
                    format!(
                        "Sun has {} teeth; minimum practical pinion is 8 teeth.",
                        g.sun_teeth
                    ),
                ));
            }
            if g.planet_teeth < 8 {
                issues.push(ValidationIssue::error(
                    IssueKind::PlanetTeethTooSmall,
                    "Planet tooth count too small",
                    format!("Planet has {} teeth; minimum is 8 teeth.", g.planet_teeth),
                ));
            }
            let expected_ring = g.sun_teeth + 2 * g.planet_teeth;
            if g.ring_teeth != expected_ring {
                issues.push(ValidationIssue::error(
                    IssueKind::PlanetaryCenterDistanceMismatch,
                    "Planetary center-distance mismatch",
                    format!(
                        "Ring teeth Z_r ({}) must equal Z_s + 2*Z_p ({}).",
                        g.ring_teeth, expected_ring
                    ),
                ));
            }
            if g.num_planets == 0 {
                issues.push(ValidationIssue::error(
                    IssueKind::ZeroPlanetsConfigured,
                    "Zero planets configured",
                    "At least 1 planet gear is required (3+ recommended for load sharing).",
                ));
            } else if !(g.sun_teeth + g.ring_teeth).is_multiple_of(g.num_planets) {
                issues.push(ValidationIssue::error(
                    IssueKind::EqualSpacingAssemblyFailed,
                    "Equal-spacing assembly condition failed",
                    format!(
                        "(Z_s + Z_r) = {} is not divisible by N_p = {}; planets cannot mesh symmetrically.",
                        g.sun_teeth + g.ring_teeth,
                        g.num_planets
                    ),
                ));
            }
            if g.num_planets > 1 && tip_clr <= 0.25 {
                issues.push(ValidationIssue::error(
                    IssueKind::AdjacentPlanetsCollide,
                    "Adjacent planet gears collide",
                    format!(
                        "Planet tip-to-tip clearance is {:.2} mm (need > 0.25 mm). Reduce planet teeth or num_planets.",
                        tip_clr
                    ),
                ));
            }
            let alpha_rad = g.pressure_angle_deg.to_radians();
            let sin_a = alpha_rad.sin().max(0.1);
            let min_no_undercut = 2.0 / (sin_a * sin_a);
            let sun_eff = g.sun_teeth as f32 + 2.0 * g.profile_shift_sun / (sin_a * sin_a);
            if sun_eff < min_no_undercut - 0.5 {
                issues.push(ValidationIssue::warning(
                    IssueKind::SunToothUndercut,
                    "Sun gear tooth undercut risk",
                    format!(
                        "Z_s={} with x_s={:.2} is below undercut limit ({:.1}). Increase sun teeth or profile shift.",
                        g.sun_teeth, g.profile_shift_sun, min_no_undercut
                    ),
                ));
            }
            let planet_eff = g.planet_teeth as f32 + 2.0 * g.profile_shift_planet / (sin_a * sin_a);
            if planet_eff < min_no_undercut - 0.5 {
                issues.push(ValidationIssue::warning(
                    IssueKind::PlanetToothUndercut,
                    "Planet gear tooth undercut risk",
                    format!(
                        "Z_p={} with x_p={:.2} is below undercut limit ({:.1}). Increase planet teeth or profile shift.",
                        g.planet_teeth, g.profile_shift_planet, min_no_undercut
                    ),
                ));
            }
            if s_root - g.sun_bore_mm < 1.6 {
                issues.push(ValidationIssue::error(
                    IssueKind::SunBoreWallThin,
                    "Sun gear bore wall too thin",
                    format!(
                        "Sun root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 0.8 mm radial wall.",
                        s_root, g.sun_bore_mm
                    ),
                ));
            }
            if p_root - g.planet_bore_mm < 2.4 {
                issues.push(ValidationIssue::error(
                    IssueKind::PlanetBoreWallThin,
                    "Planet gear bore wall too thin",
                    format!(
                        "Planet root dia ({:.2} mm) minus bore ({:.2} mm) leaves < 1.2 mm radial wall.",
                        p_root, g.planet_bore_mm
                    ),
                ));
            }
            if rotor_bell_od > r_root + 1.5 && h_id > r_root + 4.0 {
                issues.push(ValidationIssue::warning(
                    IssueKind::MotorOdWiderThanRingGear,
                    "Motor OD wider than ring gear",
                    format!(
                        "Rotor bell OD ({:.1} mm) exceeds ring root ({:.1} mm); housing stepped up to {:.1} mm.",
                        rotor_bell_od,
                        r_root,
                        h_id + 2.0 * h.wall_thickness_mm
                    ),
                ));
            }
            if h.output_bolt_circle_mm * 0.5 > orb + g.planet_bore_mm * 0.4 {
                issues.push(ValidationIssue::warning(
                    IssueKind::OutputBoltCircleOverlapPlanets,
                    "Output bolt circle may overlap planet pins",
                    format!(
                        "Output BCD ({:.1} mm) is close to planet orbit diameter ({:.1} mm).",
                        h.output_bolt_circle_mm,
                        orb * 2.0
                    ),
                ));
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

            let pin_chord = 2.0
                * c.pin_circle_radius_mm
                * (std::f32::consts::PI / c.pin_count.max(3) as f32).sin();
            let roller_clr = pin_chord - 2.0 * c.roller_radius_mm;
            let curvature_k1 = c.profile_curvature_ratio();
            let disc_hole_r = c.disc_output_hole_radius_mm();
            let hole_inner_r = 0.5 * c.output_pin_circle_mm - disc_hole_r;
            let hole_outer_r = 0.5 * c.output_pin_circle_mm + disc_hole_r;
            let cam_outer_r = 0.5 * c.cam_bearing_od_mm + c.eccentricity_mm;
            let lobe_valley_r = c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm;

            if c.num_lobes < 5 {
                issues.push(ValidationIssue::error(
                    IssueKind::TooFewCycloidLobes,
                    "Too few cycloidal lobes",
                    format!("Lobes N={} must be at least 5.", c.num_lobes),
                ));
            }
            if c.pin_count != c.num_lobes + 1 {
                issues.push(ValidationIssue::error(
                    IssueKind::CycloidPinLobeMismatch,
                    "Cycloid pin-lobe count mismatch",
                    format!(
                        "Ring pins ({}) must equal lobes + 1 ({}) for single-stage cycloidal indexing.",
                        c.pin_count,
                        c.num_lobes + 1
                    ),
                ));
            }
            if curvature_k1 >= 0.88 {
                issues.push(ValidationIssue::error(
                    IssueKind::CycloidLobeCusp,
                    "Cycloid lobe cusp / undercutting",
                    format!(
                        "Curvature factor e*Z/Rp = {:.2} >= 0.88 produces sharp cusps. Reduce eccentricity or increase R_p.",
                        curvature_k1
                    ),
                ));
            } else if curvature_k1 >= 0.72 {
                issues.push(ValidationIssue::warning(
                    IssueKind::CycloidHighPressureAngle,
                    "High cycloidal pressure angle",
                    format!(
                        "Curvature factor e*Z/Rp = {:.2} (recommended < 0.72 for smooth roller contact).",
                        curvature_k1
                    ),
                ));
            }
            if roller_clr <= 0.3 {
                issues.push(ValidationIssue::error(
                    IssueKind::OuterRingRollersCollide,
                    "Outer ring rollers collide",
                    format!(
                        "Clearance between adjacent ring pins is {:.2} mm (need > 0.3 mm).",
                        roller_clr
                    ),
                ));
            }
            let min_rho = c.min_profile_curvature_radius_mm();
            let eff_roller_r = c.roller_radius_mm + 0.5 * c.backlash_mm;
            // Aligned with `gearbox.rs::cycloidal_disc_outer_profile` (0.86 * min_rho) so geometry
            // never silently diverges from the outer roller pins without flagging a validation error.
            if eff_roller_r >= min_rho * 0.86 {
                issues.push(ValidationIssue::error(
                    IssueKind::RollerRadiusUndercut,
                    "Roller radius causes cycloid lobe undercutting",
                    format!(
                        "Effective roller radius ({:.2} mm) reaches/exceeds 0.86 * epitrochoid curvature radius ({:.2} mm). Reduce roller radius or eccentricity.",
                        eff_roller_r, min_rho * 0.86
                    ),
                ));
            }
            if c.cam_bearing_od_mm - c.input_bore_mm < 3.0 {
                issues.push(ValidationIssue::error(
                    IssueKind::EccentricCamWallThin,
                    "Eccentric cam wall too thin",
                    format!(
                        "Cam bearing OD ({:.1} mm) minus input bore ({:.1} mm) is below 3.0 mm radial allowance.",
                        c.cam_bearing_od_mm, c.input_bore_mm
                    ),
                ));
            }
            if hole_inner_r - cam_outer_r < 1.6 {
                issues.push(ValidationIssue::error(
                    IssueKind::OutputHolesBreakEccentricBore,
                    "Output holes break into eccentric bore",
                    format!(
                        "Radial web between cam bore and output pin holes is {:.2} mm (need >= 1.6 mm).",
                        hole_inner_r - cam_outer_r
                    ),
                ));
            }
            if lobe_valley_r - hole_outer_r < 1.6 {
                issues.push(ValidationIssue::error(
                    IssueKind::OutputHolesBreakLobes,
                    "Output holes break through cycloid lobes",
                    format!(
                        "Outer web between output pin holes and lobe roots is {:.2} mm (need >= 1.6 mm).",
                        lobe_valley_r - hole_outer_r
                    ),
                ));
            }
            if c.output_pin_count < 3 {
                issues.push(ValidationIssue::error(
                    IssueKind::TooFewOutputCarrierPins,
                    "Too few output carrier pins",
                    "At least 3 output pins are required to transmit torque.",
                ));
            } else {
                let hole_chord = c.output_pin_circle_mm
                    * (std::f32::consts::PI / c.output_pin_count as f32).sin();
                if hole_chord - 2.0 * disc_hole_r < 1.4 {
                    issues.push(ValidationIssue::error(
                        IssueKind::AdjacentOutputPinHolesOverlap,
                        "Adjacent output pin holes overlap",
                        format!(
                            "Web between adjacent output holes is {:.2} mm (need >= 1.4 mm).",
                            hole_chord - 2.0 * disc_hole_r
                        ),
                    ));
                }
            }
            if c.disc_count == 1 {
                issues.push(ValidationIssue::warning(
                    IssueKind::SingleDiscUnbalance,
                    "Single-disc eccentric unbalance",
                    "Using 1 cycloidal disc introduces centrifugal vibration at speed; 2 discs is dynamically balanced.",
                ));
            }
            if rotor_bell_od > ring_outer_seat + 1.5 {
                issues.push(ValidationIssue::warning(
                    IssueKind::MotorOdWiderThanPinRing,
                    "Motor OD wider than pin ring",
                    format!(
                        "Rotor bell OD ({:.1} mm) exceeds pin housing ID ({:.1} mm); barrel stepped up.",
                        rotor_bell_od, ring_outer_seat
                    ),
                ));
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
    let cots = resolve_cots_bom_with_emag(design, housing_id, &emag);
    let endbell_od = design.effective_endbell_od_mm(housing_od, &cots);

    // Unified single-source-of-truth axial & radial envelope
    let pcb_thickness_mm = 1.6_f32;
    let z_gear_bot = 0.0_f32;
    let z_gear_top = gear_face_total;
    let z_carrier_bot = z_gear_top + h.axial_clearance_mm;
    let out_brg_w = cots.main_output_bearing.width_mm.max(4.0);
    let z_out_brg_bot = z_carrier_bot;
    let z_out_brg_top = z_carrier_bot + out_brg_w;
    let z_carrier_top = z_out_brg_top.max(z_carrier_bot + h.flange_thickness_mm);

    let z_motor_top = -h.axial_clearance_mm.max(0.2);
    let z_motor_bot = z_motor_top - rotor_bell_height;
    let z_pcb_top = z_motor_bot - h.axial_clearance_mm;
    let z_pcb_bot = z_pcb_top - pcb_thickness_mm;
    let z_endbell_top = z_pcb_bot - driver_bay_mm;
    let z_endbell_bot = z_endbell_top - h.flange_thickness_mm;

    let ovh = m.stator_topology.axial_overhang_mm();
    let stator_z0 = z_motor_bot + 2.5 + ovh + 0.4;
    let stator_z1 = stator_z0 + m.stator_height_mm.max(4.0);

    // Ensure rear bearing sits high enough inside RearEndbell that the retaining circlip + shaft tip
    // remain strictly flush/above `z_endbell_bot` (never protruding below the rear mounting face).
    let rear_clip_w = cots.rotor_shaft_circlip.groove_width_mm.clamp(0.7, 2.2);
    let rear_brg_w = cots
        .rotor_bearing
        .width_mm
        .clamp(3.0, h.flange_thickness_mm + 2.2);
    let z_rear_brg_0 = z_endbell_bot + rear_clip_w + 1.05;
    let z_rear_brg_1 = z_rear_brg_0 + rear_brg_w;

    let housing_inner_r = 0.5 * housing_id;
    let housing_outer_r = 0.5 * housing_od;
    let mnt_bolt_pcd_r = housing_outer_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 0.4;
    let flange_outer_r = mnt_bolt_pcd_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 1.6;
    let out_brg_or_nom = 0.5 * cots.main_output_bearing.od_mm;
    let ring_inner_lim = match &design.gearbox {
        GearboxSpec::Planetary(_) => 0.5 * ring_root,
        GearboxSpec::Cycloidal(c) => c.pin_circle_radius_mm + c.roller_radius_mm,
    };
    let ring_pocket_r = housing_inner_r
        .max(out_brg_or_nom + 1.2)
        .max(ring_inner_lim + 1.1);
    let insert_or = if design.manufacturing.split_ring_housing {
        (ring_pocket_r - 0.14).max(ring_inner_lim + 0.45)
    } else {
        // Monolithic housing: embed ring teeth / pin ring cleanly inside barrel wall (zero air gap!)
        (ring_pocket_r + (0.4 * h.wall_thickness_mm).clamp(0.4, 1.5))
            .min(housing_outer_r - 0.45)
            .max(ring_pocket_r + 0.35)
    };
    let ring_insert_dowels = if design.manufacturing.split_ring_housing {
        let wall = (insert_or - ring_inner_lim).max(0.0);
        if wall >= 2.2 {
            let pin_pcd_r = 0.5 * (ring_inner_lim + insert_or);
            let pin_r = (0.5 * cots.dowel_pin.diameter_mm)
                .min(wall * 0.32)
                .max(0.75);
            let pin_cnt = h.mounting_bolt_count.clamp(4, 12);
            Some((pin_pcd_r, pin_r, pin_cnt))
        } else {
            None
        }
    } else {
        None
    };
    let carrier_od_r = (0.5 * cots.main_output_bearing.bore_mm - 0.12)
        .min(ring_pocket_r - 2.0)
        .max(8.0);

    let bell_or = 0.5 * rotor_bell_od;
    let bi_t_geom = design
        .manufacturing
        .rotor_back_iron_thickness_mm
        .clamp(1.5, 3.2);
    let bell_ir = (bell_or - bi_t_geom).max(0.5 * m.stator_od_mm + 2.1);
    let mag_ir = (0.5 * m.stator_od_mm + 0.65).max(4.0);
    let z_mag_bot = (z_motor_bot + 1.0).min(z_motor_top - 4.0);
    let z_mag_top = (z_motor_top - 2.65).max(z_mag_bot + 1.8);
    let mag_ro = if design.manufacturing.use_standard_block_magnets
        && !design.manufacturing.motor_source.is_frameless_kit()
    {
        (mag_ir + cots.rotor_block_magnet.thickness_mm)
            .min(bell_ir - 0.05)
            .max(mag_ir + 0.6)
    } else {
        (bell_ir - 0.06).max(mag_ir + 0.6)
    };

    let hub_ir = (0.5 * design.gearbox.input_bore_mm()).clamp(1.5, mag_ir - 3.5);
    let shaft_brg_r = (0.5 * cots.rotor_bearing.bore_mm - 0.08).max(hub_ir + 0.85);
    let shaft_sh_r = (shaft_brg_r + cots.rotor_bearing.shoulder_min_radial_mm)
        .min(0.5 * cots.rotor_bearing.od_mm - 0.8)
        .max(shaft_brg_r + 0.45);
    let coupler_r_cand = (shaft_sh_r + 2.8).min(mag_ir - 3.0);
    let coupler_bolt_pcd_r =
        if coupler_r_cand - shaft_sh_r >= 2.0 && (mag_ir - coupler_r_cand) >= 2.2 {
            Some(coupler_r_cand)
        } else {
            None
        };

    let envelope = ActuatorEnvelope {
        driver_bay_mm,
        pcb_thickness_mm,
        z_gear_bot,
        z_gear_top,
        z_carrier_bot,
        z_carrier_top,
        z_out_brg_bot,
        z_out_brg_top,
        z_motor_top,
        z_motor_bot,
        z_pcb_top,
        z_pcb_bot,
        z_endbell_top,
        z_endbell_bot,
        stator_z0,
        stator_z1,
        z_rear_brg_0,
        z_rear_brg_1,
        housing_inner_r,
        housing_outer_r,
        mnt_bolt_pcd_r,
        flange_outer_r,
        ring_pocket_r,
        insert_or,
        ring_insert_dowels,
        carrier_od_r,
        coupler_bolt_pcd_r,
        mag_ir,
        mag_ro,
        z_mag_bot,
        z_mag_top,
    };

    // Exact axial total length from rear endbell mounting face to front output bearing/carrier top
    let total_length = z_out_brg_top.max(z_carrier_top) - z_endbell_bot;

    // In CustomUnconstrained mode, check cycloidal disc holes against the resolved COTS pin & cam bearing
    if let GearboxSpec::Cycloidal(c) = &design.gearbox {
        let actual_pin_d = if design.manufacturing.engineering_mode == EngineeringMode::CotsSnapped
        {
            cots.planet_or_output_pin.diameter_mm
        } else {
            c.output_pin_dia_mm
        };
        let actual_cam_od = if design.manufacturing.engineering_mode == EngineeringMode::CotsSnapped
        {
            cots.planet_or_cam_bearing.od_mm
        } else {
            c.cam_bearing_od_mm
        };
        let disc_hole_r_eff = c.disc_output_hole_radius_for_pin_mm(actual_pin_d);
        let hole_inner_r_eff = 0.5 * c.output_pin_circle_mm - disc_hole_r_eff;
        let cam_outer_r_eff = 0.5 * actual_cam_od + c.eccentricity_mm;
        if hole_inner_r_eff - cam_outer_r_eff < 1.2
            && !issues
                .iter()
                .any(|i| i.kind == IssueKind::OutputHolesBreakEccentricBore)
        {
            issues.push(ValidationIssue::error(
                IssueKind::OutputHolesBreakEccentricBore,
                "Output holes break into eccentric bore",
                format!(
                    "Resolved cam bearing OD ({:.1} mm) and Ø{:.1} mm output pins leave only {:.2} mm radial web.",
                    actual_cam_od,
                    actual_pin_d,
                    hole_inner_r_eff - cam_outer_r_eff
                ),
            ));
        }
    }

    // Shared + topology-specific stator validations
    if m.stator_id_mm >= m.stator_od_mm - 6.0 {
        issues.push(ValidationIssue::error(
            IssueKind::InvalidStatorRadialGeometry,
            "Invalid stator radial geometry",
            "Stator ID must be at least 6 mm smaller than Stator OD.",
        ));
    }
    let radial_span = 0.5 * (m.stator_od_mm - m.stator_id_mm);
    match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue::error(
                    IssueKind::NonSymmetricThreePhaseSlots,
                    "Non-symmetric 3-phase slot count",
                    format!(
                        "Slot count {} must be a multiple of 3 for balanced 3-phase windings.",
                        m.slot_count
                    ),
                ));
            } else if !is_balanced_3phase_val(m.slot_count, m.pole_pairs) {
                issues.push(ValidationIssue::error(
                    IssueKind::UnbalancedSlotPoleCombination,
                    "Unbalanced 3-phase slot/pole combination",
                    format!(
                        "{} slots / {} poles ({} pole pairs) violates 3-phase symmetry (slots/gcd must be divisible by 3).",
                        m.slot_count,
                        m.pole_pairs * 2,
                        m.pole_pairs
                    ),
                ));
            }
        }
        StatorTopology::DistributedWound {
            coil_pitch_slots,
            end_turn_overhang_mm,
            ..
        } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue::error(
                    IssueKind::NonSymmetricThreePhaseSlots,
                    "Non-symmetric 3-phase slot count",
                    format!(
                        "Distributed stator slot count {} must be divisible by 3.",
                        m.slot_count
                    ),
                ));
            } else if !is_balanced_3phase_val(m.slot_count, m.pole_pairs) {
                issues.push(ValidationIssue::error(
                    IssueKind::UnbalancedSlotPoleCombination,
                    "Unbalanced 3-phase slot/pole combination",
                    format!(
                        "Distributed {}N{}P combination cannot form balanced 3-phase groups.",
                        m.slot_count,
                        m.pole_pairs * 2
                    ),
                ));
            }
            if *coil_pitch_slots < 2 || *coil_pitch_slots > (m.slot_count / 2).max(2) {
                issues.push(ValidationIssue::error(
                    IssueKind::InvalidDistributedCoilSpan,
                    "Invalid distributed coil span",
                    format!(
                        "Coil pitch {} slots must be in [2, {}] for slot count {}.",
                        coil_pitch_slots,
                        m.slot_count / 2,
                        m.slot_count
                    ),
                ));
            }
            if *end_turn_overhang_mm > m.stator_height_mm * 0.9 {
                issues.push(ValidationIssue::warning(
                    IssueKind::LongDistributedEndTurnOverhang,
                    "Long distributed end-turn overhang",
                    "End-turn overhang approaches stack height, adding extra axial length.",
                ));
            }
        }
        StatorTopology::ToroidalWound {
            yoke_thickness_mm,
            radial_build_mm,
        } => {
            if !m.slot_count.is_multiple_of(3) {
                issues.push(ValidationIssue::error(
                    IssueKind::NonSymmetricToroidalSlots,
                    "Non-symmetric toroidal phase grouping",
                    format!(
                        "Toroidal coil count {} must be divisible by 3.",
                        m.slot_count
                    ),
                ));
            }
            if yoke_thickness_mm + 2.0 * radial_build_mm > radial_span + 0.2 {
                issues.push(ValidationIssue::error(
                    IssueKind::ToroidalBuildExceedsAnnulus,
                    "Toroidal core + coil build exceeds stator annulus",
                    format!(
                        "Yoke ({:.1} mm) + 2*wire build ({:.1} mm) exceeds radial annulus ({:.1} mm).",
                        yoke_thickness_mm,
                        2.0 * radial_build_mm,
                        radial_span
                    ),
                ));
            }
            let inner_wind_dia = m.effective_inner_bore_mm();
            let shaft_hub_need = design.gearbox.input_bore_mm() + 4.5;
            if inner_wind_dia <= shaft_hub_need {
                issues.push(ValidationIssue::error(
                    IssueKind::ToroidalTurnsFoulShaftHub,
                    "Toroidal inner turns foul shaft hub",
                    format!(
                        "Effective winding ID ({:.1} mm) must exceed shaft hub ({:.1} mm).",
                        inner_wind_dia, shaft_hub_need
                    ),
                ));
            }
        }
        StatorTopology::Slotless {
            winding_thickness_mm,
            ..
        } => {
            if *winding_thickness_mm >= radial_span - 1.5 {
                issues.push(ValidationIssue::error(
                    IssueKind::SlotlessInsufficientBackIron,
                    "Slotless winding leaves insufficient back-iron",
                    format!(
                        "Airgap winding thickness ({:.1} mm) leaves < 1.5 mm back-iron lamination.",
                        winding_thickness_mm
                    ),
                ));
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
        endbell_od_mm: endbell_od,
        total_length_mm: total_length,
    };

    let mfg = &design.manufacturing;

    // Manufacturing DFM & COTS Catalog Checks
    if !mfg.fabrication_process.is_printed() && !mfg.split_ring_housing {
        issues.push(ValidationIssue::error(
            IssueKind::BlindInternalRingTeethCnc,
            "Blind internal gear teeth cannot be CNC-machined",
            "Enable Split Ring Housing Insert so the ring gear can be wire-EDM cut or broached separately from the motor barrel.",
        ));
    }

    if h.flange_thickness_mm < cots.housing_bolt.nominal_d_mm * 0.72 {
        issues.push(ValidationIssue::error(
            IssueKind::HousingFlangeThin,
            "Housing flange too thin for fastener engagement",
            format!(
                "Flange thickness ({:.1} mm) is below safe thread/insert depth for {} screw ({:.1} mm nominal).",
                h.flange_thickness_mm, cots.housing_bolt.label, cots.housing_bolt.nominal_d_mm
            ),
        ));
    } else if h.flange_thickness_mm < cots.housing_bolt.head_height_mm * 0.85 {
        issues.push(ValidationIssue::warning(
            IssueKind::HousingCounterboreShallow,
            "Shallow counterbore shoulder on flange",
            format!(
                "Flange ({:.1} mm) allows low-profile cap seating for {} (head height {:.1} mm).",
                h.flange_thickness_mm, cots.housing_bolt.label, cots.housing_bolt.head_height_mm
            ),
        ));
    }

    let mnt_bolt_pcd_r = 0.5 * housing_od + 0.5 * cots.housing_bolt.counterbore_dia_mm + 0.4;
    let endbell_edge_clr =
        0.5 * endbell_od - (mnt_bolt_pcd_r + 0.5 * cots.housing_bolt.counterbore_dia_mm);
    if endbell_edge_clr < 0.25 {
        issues.push(ValidationIssue::error(
            IssueKind::EndbellOdBreaksMountingBolts,
            "Rear endbell OD breaks mounting bolt counterbores",
            format!(
                "Endbell OD ({:.1} mm) is below bolt circle + counterbore minimum ({:.1} mm).",
                endbell_od,
                2.0 * (mnt_bolt_pcd_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 0.65)
            ),
        ));
    } else if endbell_edge_clr < 0.60 {
        issues.push(ValidationIssue::warning(
            IssueKind::EndbellEdgeMarginTight,
            "Tight mounting flange edge margin on rear endbell",
            format!(
                "Rear endbell radial rim outside {} counterbores is only {:.2} mm (recommend >= 0.65 mm).",
                cots.housing_bolt.label, endbell_edge_clr
            ),
        ));
    }
    if cots.main_output_bearing.od_mm > housing_id - 1.2 {
        issues.push(ValidationIssue::error(
            IssueKind::OutputBearingOdExceedsHousing,
            "Main output bearing OD exceeds housing shoulder",
            format!(
                "{} OD ({:.1} mm) exceeds housing ID ({:.1} mm) minus required retention shoulder.",
                cots.main_output_bearing.sku, cots.main_output_bearing.od_mm, housing_id
            ),
        ));
    }

    if cots.rotor_bearing.od_mm > m.effective_inner_bore_mm() - 1.2 {
        issues.push(ValidationIssue::warning(
            IssueKind::RotorBearingRadialClearanceTight,
            "Tight radial clearance for rotor bearing housing",
            format!(
                "Rotor bearing {} OD ({:.1} mm) approaches stator inner bore ({:.1} mm).",
                cots.rotor_bearing.sku,
                cots.rotor_bearing.od_mm,
                m.effective_inner_bore_mm()
            ),
        ));
    }

    if mfg.fabrication_process == super::params::FabricationProcess::FdmPolymer
        && let GearboxSpec::Planetary(ref g) = design.gearbox
        && g.module_mm < 0.65
    {
        issues.push(ValidationIssue::warning(
            IssueKind::FineModuleForFdm,
            "Fine gear module for FDM 3D printing",
            format!(
                "Module {:.2} mm teeth are fragile with a 0.4 mm FDM nozzle; prefer >= 0.75 mm module or SLS/Wire-EDM.",
                g.module_mm
            ),
        ));
    }

    if mfg.engineering_mode == EngineeringMode::CotsSnapped {
        match &design.gearbox {
            GearboxSpec::Planetary(g) => {
                if (g.planet_bore_mm - cots.planet_or_cam_bearing.od_mm).abs() > 0.6 {
                    issues.push(ValidationIssue::warning(
                        IssueKind::NonCatalogPlanetBearingBore,
                        "Non-catalog planet bearing bore",
                        format!(
                            "Planet bore {:.1} mm deviates from closest catalog bearing {} OD ({:.1} mm); click Snap COTS or Auto-Fix.",
                            g.planet_bore_mm, cots.planet_or_cam_bearing.sku, cots.planet_or_cam_bearing.od_mm
                        ),
                    ));
                }
            }
            GearboxSpec::Cycloidal(c) => {
                if (c.cam_bearing_od_mm - cots.planet_or_cam_bearing.od_mm).abs() > 0.6 {
                    issues.push(ValidationIssue::warning(
                        IssueKind::NonCatalogCamBearingOd,
                        "Non-catalog eccentric cam bearing OD",
                        format!(
                            "Cam bearing OD {:.1} mm deviates from closest catalog bearing {} ({:.1} mm).",
                            c.cam_bearing_od_mm, cots.planet_or_cam_bearing.sku, cots.planet_or_cam_bearing.od_mm
                        ),
                    ));
                }
                let roller = nearest_din5402_roller(c.roller_radius_mm * 2.0);
                if (c.roller_radius_mm * 2.0 - roller.diameter_mm).abs() > 0.15 {
                    issues.push(ValidationIssue::warning(
                        IssueKind::NonCatalogCycloidRollerDia,
                        "Non-catalog cycloidal ring roller diameter",
                        format!(
                            "Ring roller diameter {:.2} mm differs from standard DIN 5402 Ø{:.1} mm needle roller.",
                            c.roller_radius_mm * 2.0, roller.diameter_mm
                        ),
                    ));
                }
                if cots.cycloidal_ring_roller_length_mm > c.total_stack_width_mm() + 0.1 {
                    issues.push(ValidationIssue::warning(
                        IssueKind::CycloidRollerExceedsStackWidth,
                        "Cycloidal DIN 5402 roller exceeds stack width",
                        format!(
                            "Stocked needle roller length {:.1} mm exceeds cycloidal stack ({:.1} mm).",
                            cots.cycloidal_ring_roller_length_mm,
                            c.total_stack_width_mm()
                        ),
                    ));
                }
            }
        }
        if (cots.output_lip_seal.bore_mm - cots.main_output_bearing.bore_mm).abs() > 1.0 {
            issues.push(ValidationIssue::warning(
                IssueKind::OutputSealBoreMismatch,
                "Output shaft seal bore differs from bearing bore",
                format!(
                    "Lip seal {} ({:.1} mm bore) differs from output bearing {} ({:.1} mm bore).",
                    cots.output_lip_seal.sku,
                    cots.output_lip_seal.bore_mm,
                    cots.main_output_bearing.sku,
                    cots.main_output_bearing.bore_mm
                ),
            ));
        }
    }

    // Per-part process feasibility checks (CNC vs Wire-EDM vs Stamped/Laser vs 3D Print)
    let pm = mfg.effective_part_processes();
    if let GearboxSpec::Planetary(ref g) = design.gearbox
        && g.helix_angle_deg.abs() > 0.1
    {
        let edm_or_stamp = |m: PartFabMethod| {
            matches!(
                m,
                PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet
            )
        };
        if edm_or_stamp(pm.sun_or_cam)
            || edm_or_stamp(pm.planet_or_disc)
            || edm_or_stamp(pm.ring_insert)
        {
            issues.push(ValidationIssue::error(
                IssueKind::HelicalGearIncompatibleWith2D,
                "Helical gear cannot be Wire-EDM cut or stamped",
                format!(
                    "Helix angle {:.1} deg requires 3D helical path (CNC gear hobbing or 3D Print). Set helix_angle = 0 deg for Wire-EDM/Laser.",
                    g.helix_angle_deg
                ),
            ));
        }
    }
    for (part_kind, part_label, method) in [
        (HousingPartKind::RingHousing, "Housing Barrel", pm.ring_housing),
        (HousingPartKind::RotorBell, "Rotor Bell", pm.rotor_bell),
        (HousingPartKind::RearEndbell, "Rear Endbell", pm.rear_endbell),
        (HousingPartKind::PlanetCarrier, "Output Carrier", pm.planet_carrier),
    ] {
        if method == PartFabMethod::StampedOrLaserSheet {
            issues.push(ValidationIssue::error(
                IssueKind::PartCannotBeStamped(part_kind),
                format!("{part_label} cannot be stamped from flat sheet"),
                "Stepped bores, circlip grooves, and flange pockets require CNC Turn/Mill or 3D Printing.",
            ));
        } else if method == PartFabMethod::WireEdm {
            issues.push(ValidationIssue::warning(
                IssueKind::PartNeeds3DPocketsBeyondWireEdm(part_kind),
                format!("{part_label} requires multi-stepped pockets beyond 2D Wire-EDM"),
                "Wire-EDM cuts constant-profile 2D outlines only; use CNC Turn/Mill for bearing bores and circlip grooves.",
            ));
        }
    }
    if pm.ring_insert == PartFabMethod::StampedOrLaserSheet && gear_face_total > 6.5 {
        issues.push(ValidationIssue::warning(
            IssueKind::RingInsertExceedsStampingThickness,
            "Ring insert exceeds single-pass sheet stamping thickness",
            format!(
                "Gear face ({:.1} mm) > 6.5 mm sheet limit: stamp/laser as stacked shims or switch Ring Insert to Wire-EDM.",
                gear_face_total
            ),
        ));
    }
    let single_plate_thick = match &design.gearbox {
        GearboxSpec::Planetary(g) => g.face_width_mm,
        GearboxSpec::Cycloidal(c) => c.disc_thickness_mm,
    };
    if pm.planet_or_disc == PartFabMethod::StampedOrLaserSheet && single_plate_thick > 6.5 {
        issues.push(ValidationIssue::warning(
            IssueKind::GearsExceedStampingThickness,
            "Gears/discs exceed single-pass sheet stamping thickness",
            format!(
                "Single-plate thickness ({:.1} mm) > 6.5 mm sheet limit: switch gears/discs to Wire-EDM.",
                single_plate_thick
            ),
        ));
    }
    if pm.sun_or_cam == PartFabMethod::StampedOrLaserSheet && gear_face_total > 6.5 {
        issues.push(ValidationIssue::warning(
            IssueKind::SteppedSunCamExceedsStampingThickness,
            "Stepped sun/cam shaft exceeds single-pass sheet stamping",
            "Input sun/cam features axial drive hub and gear face > 6.5 mm; switch to Wire-EDM + Turn or CNC Mill-Turn.",
        ));
    }

    // Coupled Electromagnetics, Magnetic Circuit & Torque Transmission Safety Factors (reusing `emag`)
    if !mfg.motor_source.is_frameless_kit() && emag.actual_copper_fill > 0.62 {
        issues.push(ValidationIssue::warning(
            IssueKind::CopperSlotFillExceeded,
            "Copper slot fill exceeds practical winding limit",
            format!(
                "Computed copper slot fill ({:.0}%) with {}x{}-strand AWG {} exceeds 62% hand/needle winding limit.",
                emag.actual_copper_fill * 100.0,
                emag.turns_per_coil,
                emag.strands_in_hand,
                emag.wire_spec.awg
            ),
        ));
    }
    let tooth_saturation_ok = emag.tooth_flux_b_t <= 1.85
        && emag.stator_yoke_flux_b_t <= 1.85
        && emag.rotor_yoke_flux_b_t <= 1.85;
    if !mfg.motor_source.is_frameless_kit() && emag.rotor_yoke_flux_b_t > 1.85 {
        issues.push(ValidationIssue::warning(
            IssueKind::RotorBackIronSaturates,
            "Rotor steel flux-return sleeve saturates",
            format!(
                "Rotor steel back-iron ({:.1} mm) reaches B_rotor_yoke = {:.2} T (> 1.85 T knee), derating airgap flux.",
                mfg.rotor_back_iron_thickness_mm, emag.rotor_yoke_flux_b_t
            ),
        ));
    }
    if (!tooth_saturation_ok && (emag.tooth_flux_b_t > 1.85 || emag.stator_yoke_flux_b_t > 1.85))
        && mfg.motor_source == super::params::MotorSourceMode::CustomLaminationDxf
    {
        issues.push(ValidationIssue::warning(
            IssueKind::StatorToothOrYokeSaturates,
            "Stator tooth/yoke approaches magnetic saturation",
            format!(
                "Flux density reaches B_tooth={:.2} T, B_yoke={:.2} T (> 1.85 T knee in M19 silicon steel).",
                emag.tooth_flux_b_t, emag.stator_yoke_flux_b_t
            ),
        ));
    }
    let pole_count = (m.pole_pairs * 2).max(4);
    let pole_pitch_mm = std::f32::consts::TAU
        * (0.5 * m.stator_od_mm + super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM)
        / pole_count as f32;
    if mfg.use_standard_block_magnets && !mfg.motor_source.is_frameless_kit() {
        if cots.rotor_block_magnet.width_mm > pole_pitch_mm * 0.94 {
            issues.push(ValidationIssue::warning(
                IssueKind::BlockMagnetExceedsPolePitch,
                "Standard N52SH block magnet exceeds pole pitch",
                format!(
                    "{} width ({:.1} mm) is wide for {:.1} mm pole pitch at {} poles.",
                    cots.rotor_block_magnet.sku,
                    cots.rotor_block_magnet.width_mm,
                    pole_pitch_mm,
                    pole_count
                ),
            ));
        }
        let bell_cavity_len = (envelope.z_mag_top - envelope.z_mag_bot).max(1.8);
        if cots.rotor_block_magnet.length_mm > bell_cavity_len + 0.25 {
            issues.push(ValidationIssue::warning(
                IssueKind::BlockMagnetExceedsBellCavity,
                "Standard N52SH block magnet exceeds rotor bell cavity",
                format!(
                    "{} length ({:.1} mm) exceeds axial magnet pocket ({:.1} mm).",
                    cots.rotor_block_magnet.sku,
                    cots.rotor_block_magnet.length_mm,
                    bell_cavity_len
                ),
            ));
        }
        let bi_t = mfg.rotor_back_iron_thickness_mm.clamp(1.5, 3.2);
        let bell_ir = (0.5 * dims.rotor_bell_od_mm - bi_t).max(0.5 * m.stator_od_mm + 2.1);
        if envelope.mag_ir + cots.rotor_block_magnet.thickness_mm > bell_ir + 0.15 {
            issues.push(ValidationIssue::warning(
                IssueKind::BlockMagnetExceedsBellWall,
                "Standard N52SH block magnet thickness exceeds bell wall",
                format!(
                    "{} thickness ({:.1} mm) exceeds {:.2} mm radial magnet pocket.",
                    cots.rotor_block_magnet.sku,
                    cots.rotor_block_magnet.thickness_mm,
                    (bell_ir - envelope.mag_ir).max(0.0)
                ),
            ));
        }
    }

    // ISO 281 Output Bearing Life (L10h), Overturning Moment S0, Pin Shear/Bearing SF, and Sun Coupler Slip SF
    let eff_est = match &design.gearbox {
        GearboxSpec::Planetary(_) => 0.91,
        GearboxSpec::Cycloidal(_) => 0.87,
    };
    let kt_eff = m.kt_nm_per_a().max(0.01);
    let cont_out_torque = (m.cont_current_a * kt_eff * gear_ratio * eff_est).max(0.1);
    let peak_out_torque = (m.peak_current_a * kt_eff * gear_ratio * eff_est).max(0.2);
    let arm_m = (mfg.load_moment_arm_mm.clamp(25.0, 1000.0)) * 1e-3;
    let d_pw_m = (0.5 * (cots.main_output_bearing.bore_mm + cots.main_output_bearing.od_mm) * 1e-3)
        .max(0.015);
    let (moment_factor, axial_y_factor) = if matches!(
        cots.main_output_bearing.series,
        BearingSeries::CrossedRollerRa | BearingSeries::CrossedRollerRb
    ) {
        (2.0_f32, 0.45_f32)
    } else {
        (2.6_f32, 1.45_f32)
    };
    // Helical gear axial thrust F_a = F_t * tan(beta) adds directly to bearing equivalent load P = X*F_r + Y*F_a
    let (fa_cont_n, fa_peak_n) = match &design.gearbox {
        GearboxSpec::Planetary(g) if g.helix_angle_deg.abs() > 0.1 => {
            let beta = g.helix_angle_deg.abs().to_radians();
            let (r_ws, _, _) = g.working_pitch_radii_mm();
            let r_s_m = (r_ws * 1e-3).max(0.002);
            let cont_motor_t = (m.cont_current_a * kt_eff).max(0.05);
            let peak_motor_t = (m.peak_current_a * kt_eff).max(0.05);
            (
                (cont_motor_t / r_s_m) * beta.tan(),
                (peak_motor_t / r_s_m) * beta.tan(),
            )
        }
        _ => (0.0, 0.0),
    };
    let p_cont_kn = ((cont_out_torque / arm_m)
        + moment_factor * cont_out_torque / d_pw_m
        + axial_y_factor * fa_cont_n)
        * 1e-3;
    let p_peak_kn = ((peak_out_torque / arm_m)
        + moment_factor * peak_out_torque / d_pw_m
        + axial_y_factor * fa_peak_n)
        * 1e-3;
    let life_exp = if matches!(
        cots.main_output_bearing.series,
        BearingSeries::CrossedRollerRa
            | BearingSeries::CrossedRollerRb
            | BearingSeries::NeedleCupHk
    ) {
        10.0 / 3.0
    } else {
        3.0
    };
    let rated_out_rpm = ((m.kv_rpm_per_v * m.bus_voltage_v * 0.25) / gear_ratio).clamp(20.0, 120.0);
    let l10_rev_m = (cots.main_output_bearing.dynamic_c_kn / p_cont_kn.max(0.01)).powf(life_exp);
    let bearing_l10h_hours = (l10_rev_m * 1.0e6 / (60.0 * rated_out_rpm)).min(250_000.0);
    let moment_safety_factor =
        (cots.main_output_bearing.static_c0_kn / p_peak_kn.max(0.01)).min(99.0);

    // Carrier/output pin check: minimum of hardened-pin shear, cantilevered pin bending, and carrier bore bearing crushing
    let d_pin_m = (cots.planet_or_output_pin.diameter_mm * 1e-3).max(0.002);
    let a_pin_m2 = std::f32::consts::FRAC_PI_4 * d_pin_m * d_pin_m;
    let (eff_pins, pin_r_m, f_pin_bend_n, cantilever_arm_m) = match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let n_eff = g.num_planets.max(1) as f32 * 0.80;
            let r_m = (dims.carrier_orbit_radius_mm * 1e-3).max(0.008);
            let f_n = peak_out_torque / (r_m * n_eff);
            let arm_m = (0.5 * g.face_width_mm + h.axial_clearance_mm) * 1e-3;
            (n_eff, r_m, f_n, arm_m)
        }
        GearboxSpec::Cycloidal(c) => {
            let n_eff = c.output_pin_count.max(4) as f32 * 0.45;
            let r_m = (c.output_pin_circle_mm * 0.5e-3).max(0.008);
            let discs = c.disc_count.clamp(1, 2) as f32;
            // In a dual-disc 180-deg-phased cycloid, each disc transmits half the torque and loads
            // opposing pins; peak bending on a single pin comes from one disc's load at its axial plane.
            let f_n_single_disc = (peak_out_torque / discs) / (r_m * n_eff);
            let arm_m = if c.disc_count > 1 {
                (h.axial_clearance_mm + 1.5 * c.disc_thickness_mm + c.disc_spacing_mm()) * 1e-3
            } else {
                (h.axial_clearance_mm + 0.5 * c.disc_thickness_mm) * 1e-3
            };
            (n_eff, r_m, f_n_single_disc, arm_m)
        }
    };
    let f_pin_n = peak_out_torque / (pin_r_m * eff_pins);
    let shear_mpa = ((4.0 / 3.0) * f_pin_n / a_pin_m2) * 1e-6;
    let pin_shear_only_sf = 320.0 / shear_mpa.max(0.1); // 100Cr6 hardened dowel shear limit ~320 MPa
    // Cantilever bending at carrier face: sigma_b = 32 * M / (pi * d^3), ~1100 MPa static allowable for HRC 60 100Cr6
    let bend_mpa =
        (32.0 * f_pin_bend_n * cantilever_arm_m / (std::f32::consts::PI * d_pin_m.powi(3))) * 1e-6;
    let pin_bend_sf = 1100.0 / bend_mpa.max(0.1);
    // Carrier pin-bore bearing crushing: sigma_brg = F / (d * t_flange)
    let carrier_brg_allow_mpa = match design.carrier_material {
        MaterialPreset::Steel4140 => 650.0,
        MaterialPreset::Aluminum7075 => 340.0,
        MaterialPreset::CarbonNylonPA12 => 105.0,
        MaterialPreset::Petg => 52.0,
    };
    let engage_m = (h.flange_thickness_mm * 0.85 * 1e-3).max(0.002);
    let brg_mpa = (f_pin_n / (d_pin_m * engage_m)) * 1e-6;
    let carrier_brg_sf = carrier_brg_allow_mpa / brg_mpa.max(0.1);
    let pin_shear_sf = pin_shear_only_sf
        .min(pin_bend_sf)
        .min(carrier_brg_sf)
        .min(99.0);

    // Rotor-to-sun/cam coupler friction slip SF (material-aware clamp preload & friction)
    let peak_motor_t = (m.peak_current_a * kt_eff).max(0.05);
    let coupler_bolt_circle_m = (envelope.coupler_bolt_pcd_r.unwrap_or_else(|| {
        0.5 * (design.gearbox.input_bore_mm() + 6.4)
            .max(cots.rotor_bearing.bore_mm + 3.6)
            .min(m.stator_od_mm - 6.0)
    }) * 1e-3)
        .max(0.006);
    let (preload_scale, mu_coupler) = match design.gear_material {
        MaterialPreset::Steel4140 => (1.00_f32, 0.16_f32),
        MaterialPreset::Aluminum7075 => (0.65_f32, 0.15_f32),
        MaterialPreset::CarbonNylonPA12 => (0.28_f32, 0.18_f32),
        MaterialPreset::Petg => (0.18_f32, 0.18_f32),
    };
    let screw_clamp_n = (cots.coupler_screw.nominal_d_mm / 3.0).powi(2) * 3200.0 * preload_scale;
    // Note: 2x DIN 6325 shear pins also carry positive mechanical drive when coupler bolts are present;
    // coupler_slip_sf measures friction-only clamp margin so bolt preload remains conservative.
    let coupler_torque_cap = 4.0 * screw_clamp_n * mu_coupler * coupler_bolt_circle_m;
    let coupler_slip_sf = (coupler_torque_cap / peak_motor_t).min(99.0);

    if bearing_l10h_hours < 400.0 && mfg.engineering_mode == EngineeringMode::CotsSnapped {
        issues.push(ValidationIssue::warning(
            IssueKind::ShortOutputBearingLife,
            "Short output bearing fatigue life under cantilever load",
            format!(
                "{} L10h={:.0} hrs (static SF {:.2}) at {:.0} mm load arm; consider crossed-roller RA/RB or lower torque.",
                cots.main_output_bearing.sku,
                bearing_l10h_hours,
                moment_safety_factor,
                mfg.load_moment_arm_mm
            ),
        ));
    }
    if pin_shear_sf < 1.25 {
        issues.push(ValidationIssue::warning(
            IssueKind::LowOutputPinShearMargin,
            "Low carrier/output dowel shear/bearing margin",
            format!(
                "DIN 6325 Ø{:.1} mm pin SF={:.2} (shear {:.1}, bend {:.1}, bore {:.1}) at {:.1} Nm peak torque (recommend >= 1.5x).",
                cots.planet_or_output_pin.diameter_mm,
                pin_shear_sf,
                pin_shear_only_sf,
                pin_bend_sf,
                carrier_brg_sf,
                peak_out_torque
            ),
        ));
    }
    if coupler_slip_sf < 1.0 && envelope.coupler_bolt_pcd_r.is_some() {
        issues.push(ValidationIssue::warning(
            IssueKind::LowCouplerFrictionMargin,
            "Low rotor coupler friction clamp margin",
            format!(
                "4x {} coupler friction slip SF={:.2} for {:?} hub at {:.2} Nm peak motor torque (relies on shear dowels).",
                cots.coupler_screw.label, coupler_slip_sf, design.gear_material, peak_motor_t
            ),
        ));
    }

    let dfm_ready = !issues.iter().any(|i| i.severity == IssueSeverity::Error);
    let mass = estimate_mass_breakdown(design, &dims, &envelope, &cots, &emag);

    ValidationReport {
        issues,
        dims,
        envelope,
        mass,
        cots,
        emag,
        bearing_l10h_hours,
        moment_safety_factor,
        pin_shear_sf,
        coupler_slip_sf,
        tooth_saturation_ok,
        dfm_ready,
    }
}

fn annulus_volume_cm3(od_mm: f32, id_mm: f32, height_mm: f32) -> f32 {
    let r_out = (od_mm * 0.5).max(0.0);
    let r_in = (id_mm * 0.5).max(0.0).min(r_out);
    let area_mm2 = std::f32::consts::PI * (r_out * r_out - r_in * r_in);
    (area_mm2 * height_mm.max(0.0)) / 1000.0
}

fn estimate_mass_breakdown(
    design: &ActuatorDesign,
    dims: &DerivedDimensions,
    envelope: &ActuatorEnvelope,
    cots: &ResolvedCotsBom,
    emag: &super::emag::EmagAnalysis,
) -> MassBreakdown {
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
        ring_gear_insert_g,
        carrier_g,
        _extra_bearings_vol,
        input_inertia_extra,
        output_elements_inertia,
        _ring_bolts,
    ) = match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let sun_vol = annulus_volume_cm3(dims.sun_pitch_dia_mm, g.sun_bore_mm, g.face_width_mm);
            let sun_g = sun_vol * gear_rho;
            let single_planet_vol =
                annulus_volume_cm3(dims.planet_pitch_dia_mm, g.planet_bore_mm, g.face_width_mm);
            let planets_g = single_planet_vol * gear_rho * g.num_planets as f32;

            let insert_rho = if design.manufacturing.split_ring_housing {
                gear_rho
            } else {
                housing_rho
            };
            let insert_vol =
                annulus_volume_cm3(dims.housing_od_mm, dims.ring_pitch_dia_mm, g.face_width_mm);
            let barrel_vol = annulus_volume_cm3(
                dims.housing_od_mm,
                dims.housing_id_mm,
                m.rotor_bell_height_mm() + 2.0,
            );
            let insert_g = if design.manufacturing.split_ring_housing {
                insert_vol * insert_rho
            } else {
                0.0
            };
            let barrel_g = if design.manufacturing.split_ring_housing {
                barrel_vol * housing_rho
            } else {
                (insert_vol + barrel_vol) * housing_rho
            };

            let carrier_plate_vol = annulus_volume_cm3(
                dims.carrier_orbit_radius_mm * 2.0 + g.planet_bore_mm,
                g.sun_bore_mm + 4.0,
                h.flange_thickness_mm,
            ) * 0.72;
            let pins_vol = annulus_volume_cm3(
                cots.planet_or_output_pin.diameter_mm,
                0.0,
                cots.planet_or_output_pin_length_mm,
            ) * g.num_planets as f32;
            let car_g = carrier_plate_vol * carrier_rho + pins_vol * 7.85;

            let p_brg =
                annulus_volume_cm3(g.planet_bore_mm, g.planet_bore_mm * 0.62, g.face_width_mm)
                    * 0.65
                    * g.num_planets as f32;
            let r_sun_m = dims.sun_pitch_dia_mm * 0.5e-3;
            let j_sun = 0.5 * (sun_g * 1e-3) * r_sun_m * r_sun_m;
            let r_car_m = (dims.carrier_orbit_radius_mm * 1e-3).max(0.01);
            let r_planet_m = (dims.planet_pitch_dia_mm * 0.5e-3).max(0.002);
            let spin_ratio = 1.0 - (g.ring_teeth as f32 / g.planet_teeth.max(1) as f32);
            // Output-referred inertia = carrier disk + planet orbital translation + planet own spin
            let j_carrier = 0.5 * (car_g * 1e-3) * r_car_m * r_car_m;
            let j_planets_orbit = (planets_g * 1e-3) * r_car_m * r_car_m;
            let j_planets_spin =
                0.5 * (planets_g * 1e-3) * r_planet_m * r_planet_m * spin_ratio * spin_ratio;
            let j_out = j_carrier + j_planets_orbit + j_planets_spin;
            (
                sun_g,
                planets_g,
                barrel_g,
                insert_g,
                car_g,
                p_brg,
                j_sun,
                j_out,
                h.mounting_bolt_count,
            )
        }
        GearboxSpec::Cycloidal(c) => {
            let cam_vol = annulus_volume_cm3(c.cam_bearing_od_mm, c.input_bore_mm, gear_face_total);
            let cam_g = cam_vol * gear_rho;

            let disc_vol = annulus_volume_cm3(
                dims.planet_pitch_dia_mm * 0.96,
                c.cam_bearing_od_mm + 2.0 * c.eccentricity_mm,
                c.disc_thickness_mm,
            ) * 0.78;
            let discs_g = disc_vol * gear_rho * c.disc_count.clamp(1, 2) as f32;

            let pin_ring_vol = annulus_volume_cm3(c.roller_radius_mm * 2.0, 0.0, gear_face_total)
                * c.pin_count as f32;
            let insert_shell_vol = annulus_volume_cm3(
                dims.housing_od_mm,
                dims.housing_id_mm,
                gear_face_total + h.axial_clearance_mm,
            );
            let barrel_shell_vol = annulus_volume_cm3(
                dims.housing_od_mm,
                dims.housing_id_mm,
                m.rotor_bell_height_mm() + 2.0,
            );
            let insert_rho = if design.manufacturing.split_ring_housing {
                gear_rho
            } else {
                housing_rho
            };
            let insert_g = if design.manufacturing.split_ring_housing {
                insert_shell_vol * insert_rho + pin_ring_vol * 7.85
            } else {
                0.0
            };
            let barrel_g = if design.manufacturing.split_ring_housing {
                barrel_shell_vol * housing_rho
            } else {
                (insert_shell_vol + barrel_shell_vol) * housing_rho + pin_ring_vol * 7.85
            };

            let flange_vol = annulus_volume_cm3(
                c.output_pin_circle_mm + c.output_pin_dia_mm + 8.0,
                c.input_bore_mm + 4.0,
                h.flange_thickness_mm,
            );
            let out_pins_vol = annulus_volume_cm3(
                cots.planet_or_output_pin.diameter_mm,
                0.0,
                cots.planet_or_output_pin_length_mm,
            ) * c.output_pin_count as f32;
            let car_g = flange_vol * carrier_rho + out_pins_vol * 7.85;

            let cam_brg = annulus_volume_cm3(
                c.cam_bearing_od_mm,
                c.cam_bearing_od_mm * 0.65,
                gear_face_total,
            ) * 0.65;
            let r_cam_m = c.cam_bearing_od_mm * 0.5e-3;
            let r_disc_m = dims.planet_pitch_dia_mm * 0.5e-3;
            let e_m = c.eccentricity_mm * 1e-3;
            let j_cam = 0.5 * (cam_g * 1e-3) * r_cam_m * r_cam_m + (discs_g * 1e-3) * e_m * e_m;
            let j_out = 0.5 * ((car_g + discs_g) * 1e-3) * r_disc_m * r_disc_m * 0.6;
            (
                cam_g,
                discs_g,
                barrel_g,
                insert_g,
                car_g,
                cam_brg,
                j_cam,
                j_out,
                h.mounting_bolt_count,
            )
        }
    };

    // Stator lamination steel, copper windings, rotor & magnets (snapped to frameless kit when enabled)
    let (stator_g, windings_g, rotor_bell_g, magnets_g) = if let Some(kit) = cots.frameless_kit {
        let st_g = kit.mass_g * 0.42;
        let wi_g = kit.mass_g * 0.30;
        let rb_g = kit.mass_g * 0.16;
        let mg_g = kit.mass_g * 0.12;
        (st_g, wi_g, rb_g, mg_g)
    } else {
        let (core_fill, _) = m.stator_topology.core_and_copper_fill();
        let stator_vol = annulus_volume_cm3(m.stator_od_mm, m.stator_id_mm, m.stator_height_mm);
        let st_g = stator_vol * (core_fill * 7.65);
        let wi_g = emag.bare_copper_mass_g;

        let bell_h = m.rotor_bell_height_mm();
        let bore_in = design.gearbox.input_bore_mm();
        let bi_t = design
            .manufacturing
            .rotor_back_iron_thickness_mm
            .clamp(0.8, 3.8);
        let flux_h = (m.stator_height_mm + 1.2).min(bell_h - 1.5).max(3.0);
        let bell_steel_vol = annulus_volume_cm3(
            dims.rotor_bell_od_mm,
            (dims.rotor_bell_od_mm - 2.0 * bi_t).max(m.stator_od_mm + 2.0),
            flux_h,
        );
        let bell_cap_vol = annulus_volume_cm3(dims.rotor_bell_od_mm, bore_in + 6.0, 2.2) * 0.65;
        let bell_mass = bell_steel_vol * 7.85 + bell_cap_vol * 2.81;
        let magnets_g = if design.manufacturing.use_standard_block_magnets {
            cots.rotor_block_magnet.mass_g * (m.pole_pairs.max(2) * 2) as f32
        } else {
            let magnet_vol = annulus_volume_cm3(
                m.stator_od_mm + 5.6,
                m.stator_od_mm + 1.2,
                m.stator_height_mm,
            );
            magnet_vol * 7.5
        };
        (st_g, wi_g, bell_mass, magnets_g)
    };

    let bearings_g = cots.bearing_total_mass_g();
    let ring_bolts = envelope
        .ring_insert_dowels
        .map(|(_, _, cnt)| cnt)
        .unwrap_or(0);
    let fasteners_g = cots.fastener_total_mass_g(
        h.mounting_bolt_count,
        h.output_bolt_count,
        ring_bolts,
        envelope.coupler_bolt_pcd_r.is_some(),
        if design.manufacturing.split_ring_housing {
            2
        } else {
            0
        },
        matches!(design.gearbox, GearboxSpec::Planetary(_)),
    );

    let pcb_area_cm2 =
        std::f32::consts::PI * ((m.stator_od_mm * 0.46).powi(2) - 25.0).max(4.0) / 100.0;
    let driver_board_g = (pcb_area_cm2 * 0.16 * 1.85 + 14.0).max(12.0);

    let rear_endbell_vol = annulus_volume_cm3(
        dims.endbell_od_mm,
        m.stator_id_mm * 0.5,
        h.flange_thickness_mm,
    ) * 0.85;
    let rear_endbell_g = rear_endbell_vol * housing_rho;

    let total_mass_g = sun_gear_g
        + planets_total_g
        + ring_housing_g
        + ring_gear_insert_g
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
    let rotor_inertia_kg_m2 =
        0.5 * ((rotor_bell_g + magnets_g) * 1e-3) * (r_bell_m * r_bell_m + r_in_m * r_in_m)
            + input_inertia_extra;

    let ratio = dims.gear_ratio;
    let reflected_inertia_kg_m2 = rotor_inertia_kg_m2 * ratio * ratio + output_elements_inertia;

    MassBreakdown {
        sun_gear_g,
        planets_total_g,
        ring_housing_g,
        ring_gear_insert_g,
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

fn is_balanced_3phase_val(slot_count: u32, pole_pairs: u32) -> bool {
    if slot_count < 3 || pole_pairs == 0 {
        return false;
    }
    let mut a = slot_count;
    let mut b = pole_pairs;
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    (slot_count / a.max(1)).is_multiple_of(3)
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
        assert!(
            report.mass.total_mass_g > 250.0 && report.mass.total_mass_g < 1300.0,
            "total_mass_g={:.1}",
            report.mass.total_mass_g
        );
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
        assert!(
            urep.issues
                .iter()
                .any(|i| i.title.contains("roller") || i.title.contains("undercutting"))
        );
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

    #[test]
    fn process_feasibility_and_safety_metrics_work() {
        let d = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&d);
        assert!(rep.bearing_l10h_hours > 500.0);
        assert!(rep.moment_safety_factor > 1.0);
        assert!(rep.pin_shear_sf > 1.5);
        assert!(rep.coupler_slip_sf > 1.0);
        assert!(rep.tooth_saturation_ok);

        // Helical gear under Wire-EDM is physically impossible -> Error
        let mut helical_edm = d.clone();
        if let GearboxSpec::Planetary(ref mut g) = helical_edm.gearbox {
            g.helix_angle_deg = 12.0;
        }
        helical_edm
            .manufacturing
            .part_processes_mut()
            .planet_or_disc = PartFabMethod::WireEdm;
        assert!(validate_design(&helical_edm).has_errors());

        // Deep CNC housing barrel under StampedOrLaserSheet -> Error
        let mut stamped_barrel = d;
        stamped_barrel
            .manufacturing
            .part_processes_mut()
            .ring_housing = PartFabMethod::StampedOrLaserSheet;
        assert!(validate_design(&stamped_barrel).has_errors());
    }
}
