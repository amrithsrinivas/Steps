use serde::{Deserialize, Deserializer, Serialize};

/// Engineering material preset with mechanical, thermal, and appearance properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialPreset {
    Aluminum7075,
    Steel4140,
    CarbonNylonPA12,
    Petg,
}

impl MaterialPreset {
    pub const ALL: [Self; 4] = [
        Self::Aluminum7075,
        Self::Steel4140,
        Self::CarbonNylonPA12,
        Self::Petg,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Aluminum7075 => "Aluminum (7075-T6)",
            Self::Steel4140 => "Alloy Steel (4140)",
            Self::CarbonNylonPA12 => "Carbon Nylon (PA12-CF)",
            Self::Petg => "PETG (3D Print)",
        }
    }

    pub fn summary_tag(self) -> &'static str {
        match self {
            Self::Aluminum7075 => "Al",
            Self::Steel4140 => "Steel",
            Self::CarbonNylonPA12 => "Carbon",
            Self::Petg => "PETG",
        }
    }

    pub fn role_hint(self) -> &'static str {
        match self {
            Self::Aluminum7075 => "Lightweight CNC metal",
            Self::Steel4140 => "High-strength gear alloy",
            Self::CarbonNylonPA12 => "Stiff lightweight composite",
            Self::Petg => "Easy 3D-printed prototype",
        }
    }

    /// Density in g/cm^3.
    pub fn density_g_cm3(self) -> f32 {
        match self {
            Self::Aluminum7075 => 2.81,
            Self::Steel4140 => 7.85,
            Self::CarbonNylonPA12 => 1.24,
            Self::Petg => 1.27,
        }
    }

    /// Allowable gear tooth bending stress (MPa) for sizing safety factor estimates.
    pub fn allowable_bending_mpa(self) -> f32 {
        match self {
            Self::Aluminum7075 => 165.0,
            Self::Steel4140 => 320.0,
            Self::CarbonNylonPA12 => 42.0,
            Self::Petg => 24.0,
        }
    }

    /// Allowable Hertzian contact pressure (MPa) for cycloidal lobe/pin rolling contact.
    pub fn allowable_contact_mpa(self) -> f32 {
        match self {
            Self::Aluminum7075 => 420.0,
            Self::Steel4140 => 1150.0,
            Self::CarbonNylonPA12 => 95.0,
            Self::Petg => 55.0,
        }
    }

    /// Approximate Young's modulus (GPa) for Hertzian contact stress estimation.
    pub fn youngs_modulus_gpa(self) -> f32 {
        match self {
            Self::Aluminum7075 => 71.7,
            Self::Steel4140 => 205.0,
            Self::CarbonNylonPA12 => 6.5,
            Self::Petg => 2.1,
        }
    }

    /// Display RGBA color [0..1] and metallic/roughness PBR parameters.
    pub fn pbr_params(self) -> ([f32; 4], f32, f32) {
        match self {
            Self::Aluminum7075 => ([0.74, 0.77, 0.81, 1.0], 0.88, 0.30),
            Self::Steel4140 => ([0.44, 0.47, 0.51, 1.0], 0.92, 0.28),
            Self::CarbonNylonPA12 => ([0.16, 0.17, 0.19, 1.0], 0.10, 0.65),
            Self::Petg => ([0.22, 0.52, 0.78, 1.0], 0.05, 0.42),
        }
    }

    /// Hex display color for 3MF base materials.
    pub fn hex_color(self) -> &'static str {
        match self {
            Self::Aluminum7075 => "#BDC4CF",
            Self::Steel4140 => "#707882",
            Self::CarbonNylonPA12 => "#292B30",
            Self::Petg => "#3885C7",
        }
    }
}

/// Supported gearbox architecture classes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GearboxKind {
    Planetary,
    Cycloidal,
}

impl GearboxKind {
    pub const ALL: [Self; 2] = [Self::Planetary, Self::Cycloidal];

    pub fn label(self) -> &'static str {
        match self {
            Self::Planetary => "Planetary (Involute)",
            Self::Cycloidal => "Cycloidal (Epitrochoid)",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::Planetary => "PLANETARY",
            Self::Cycloidal => "CYCLOIDAL",
        }
    }
}

/// Planetary gearbox geometric parameters (single-stage, ring fixed, sun input, carrier output).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlanetaryGearboxParams {
    /// Gear module m in millimeters (pitch diameter d = m * Z).
    pub module_mm: f32,
    /// Standard pressure angle in degrees (typically 20 deg).
    pub pressure_angle_deg: f32,
    /// Optional helix angle in degrees (0 = spur gear).
    pub helix_angle_deg: f32,
    /// Number of teeth on sun gear.
    pub sun_teeth: u32,
    /// Number of teeth on each planet gear.
    pub planet_teeth: u32,
    /// Number of teeth on internal ring gear (center condition: Z_r = Z_s + 2 * Z_p).
    pub ring_teeth: u32,
    /// Automatically keep ring_teeth synchronized to sun_teeth + 2 * planet_teeth.
    pub auto_sync_ring_teeth: bool,
    /// Number of equally spaced planets.
    pub num_planets: u32,
    /// Gear tooth face width in millimeters.
    pub face_width_mm: f32,
    /// Circumferential backlash allowance per gear in millimeters.
    pub backlash_mm: f32,
    /// Profile shift coefficient x_s on sun gear.
    pub profile_shift_sun: f32,
    /// Profile shift coefficient x_p on planet gear.
    pub profile_shift_planet: f32,
    /// Sun gear center bore diameter in millimeters.
    pub sun_bore_mm: f32,
    /// Planet gear bearing bore diameter in millimeters.
    pub planet_bore_mm: f32,
}

impl PlanetaryGearboxParams {
    /// Exact planetary reduction ratio i = 1 + Z_r / Z_s (ring fixed, carrier output).
    pub fn gear_ratio(&self) -> f32 {
        if self.sun_teeth == 0 {
            return 1.0;
        }
        1.0 + (self.ring_teeth as f32) / (self.sun_teeth as f32)
    }

    pub fn sun_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.sun_teeth as f32)
    }

    pub fn planet_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.planet_teeth as f32)
    }

    pub fn ring_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.ring_teeth as f32)
    }

    /// Planet orbit center radius R_c = m * (Z_s + Z_p) / 2.
    pub fn carrier_orbit_radius_mm(&self) -> f32 {
        self.sun_pitch_radius_mm() + self.planet_pitch_radius_mm()
    }

    /// Effective profile shift on internal ring gear to keep zero center-distance shift.
    pub fn ring_profile_shift(&self) -> f32 {
        self.profile_shift_sun + 2.0 * self.profile_shift_planet
    }

    pub fn sun_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.sun_teeth as f32 - 2.0 * m * (1.25 - self.profile_shift_sun)
    }

    pub fn planet_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.planet_teeth as f32 - 2.0 * m * (1.25 - self.profile_shift_planet)
    }

    pub fn ring_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.ring_teeth as f32 + 2.0 * m * (1.25 + self.ring_profile_shift())
    }
}

/// Cycloidal drive geometric parameters (fixed outer ring pins, eccentric cam input, output pin flange).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CycloidalGearboxParams {
    /// Number of cycloidal lobes N (reduction ratio = N when pin_count = N + 1).
    pub num_lobes: u32,
    /// Number of stationary outer ring pins (standard single-tooth difference: N + 1).
    pub pin_count: u32,
    /// Automatically keep pin_count = num_lobes + 1.
    pub auto_sync_pins: bool,
    /// Ring pin pitch circle radius R_p in millimeters.
    pub pin_circle_radius_mm: f32,
    /// Ring pin roller radius r_r in millimeters.
    pub roller_radius_mm: f32,
    /// Input cam eccentricity e in millimeters.
    pub eccentricity_mm: f32,
    /// Number of cycloidal discs (1 = single disc, 2 = 180-deg dual balanced discs).
    pub disc_count: u32,
    /// Thickness of each cycloidal disc in millimeters.
    pub disc_thickness_mm: f32,
    /// Radial profile clearance/backlash allowance in millimeters.
    pub backlash_mm: f32,
    /// Central input eccentric cam bore diameter in millimeters.
    pub input_bore_mm: f32,
    /// Outer diameter of the eccentric cam bearing seat inside the disc(s).
    pub cam_bearing_od_mm: f32,
    /// Number of output flange roller pins engaging the disc holes.
    pub output_pin_count: u32,
    /// Output pin pitch circle diameter in millimeters.
    pub output_pin_circle_mm: f32,
    /// Output pin diameter in millimeters (disc hole radius = 0.5*dia + eccentricity).
    pub output_pin_dia_mm: f32,
}

impl CycloidalGearboxParams {
    /// Reduction ratio magnitude (eccentric input -> counter-rotating output with i = N).
    pub fn gear_ratio(&self) -> f32 {
        self.num_lobes.max(1) as f32
    }

    /// Signed kinematic output/input speed ratio (-1/N for fixed N+1 pin ring, forward eccentric input).
    pub fn signed_transmission_ratio(&self) -> f32 {
        -1.0 / (self.num_lobes.max(1) as f32)
    }

    pub fn disc_spacing_mm(&self) -> f32 {
        if self.disc_count > 1 { 0.8 } else { 0.0 }
    }

    pub fn total_stack_width_mm(&self) -> f32 {
        let n = self.disc_count.clamp(1, 2) as f32;
        n * self.disc_thickness_mm.max(2.5) + (n - 1.0) * self.disc_spacing_mm()
    }

    /// Epitrochoid curvature factor K1 = e * pin_count / R_p (< 0.85 avoids cusps/undercutting).
    pub fn profile_curvature_ratio(&self) -> f32 {
        (self.eccentricity_mm * self.pin_count as f32) / self.pin_circle_radius_mm.max(1.0)
    }

    /// Minimum housing ID needed to retain the fixed ring pin ring around R_p + r_r.
    pub fn min_housing_id_mm(&self) -> f32 {
        2.0 * (self.pin_circle_radius_mm + self.roller_radius_mm + 2.5)
    }

    /// Disc hole radius required so output pins of diameter `output_pin_dia_mm` roll cleanly with eccentricity e.
    pub fn disc_output_hole_radius_mm(&self) -> f32 {
        0.5 * self.output_pin_dia_mm + self.eccentricity_mm
    }

    /// Minimum convex radius of curvature (mm) across one lobe period of the base epitrochoid.
    /// Rolling offset self-intersects (undercuts) whenever `roller_radius_mm + 0.5*backlash >= rho_min`.
    pub fn min_profile_curvature_radius_mm(&self) -> f32 {
        let n = self.num_lobes.max(5) as f32;
        let np1 = (self.num_lobes.max(5) + 1) as f32;
        let rp = self.pin_circle_radius_mm.max(10.0);
        let e = self.eccentricity_mm.max(0.05);
        let period = std::f32::consts::TAU / n;
        let mut min_rho = rp;
        for i in 0..64 {
            let u = period * (i as f32) / 64.0;
            let (su, cu) = u.sin_cos();
            let (snu, cnu) = (np1 * u).sin_cos();
            let dx = -rp * su + e * np1 * snu;
            let dy = rp * cu - e * np1 * cnu;
            let ddx = -rp * cu + e * np1 * np1 * cnu;
            let ddy = -rp * su + e * np1 * np1 * snu;
            let speed2 = dx * dx + dy * dy;
            let num = dx * ddy - dy * ddx;
            if num > 1e-5 && speed2 > 1e-6 {
                let kappa = num / (speed2 * speed2.sqrt());
                if kappa > 1e-4 {
                    min_rho = min_rho.min(1.0 / kappa);
                }
            }
        }
        min_rho
    }
}

/// Polymorphic gearbox subsystem specification.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "kind")]
pub enum GearboxSpec {
    Planetary(PlanetaryGearboxParams),
    Cycloidal(CycloidalGearboxParams),
}

impl<'de> Deserialize<'de> for GearboxSpec {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(tag = "kind")]
        enum Tagged {
            Planetary(PlanetaryGearboxParams),
            Cycloidal(CycloidalGearboxParams),
        }

        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Wire {
            Tagged(Tagged),
            LegacyPlanetary(PlanetaryGearboxParams),
        }

        match Wire::deserialize(deserializer)? {
            Wire::Tagged(Tagged::Planetary(p)) | Wire::LegacyPlanetary(p) => Ok(Self::Planetary(p)),
            Wire::Tagged(Tagged::Cycloidal(c)) => Ok(Self::Cycloidal(c)),
        }
    }
}

impl GearboxSpec {
    pub fn kind(&self) -> GearboxKind {
        match self {
            Self::Planetary(_) => GearboxKind::Planetary,
            Self::Cycloidal(_) => GearboxKind::Cycloidal,
        }
    }

    pub fn gear_ratio(&self) -> f32 {
        match self {
            Self::Planetary(p) => p.gear_ratio(),
            Self::Cycloidal(c) => c.gear_ratio(),
        }
    }

    pub fn face_width_total_mm(&self) -> f32 {
        match self {
            Self::Planetary(p) => p.face_width_mm.max(2.0),
            Self::Cycloidal(c) => c.total_stack_width_mm().max(3.5),
        }
    }

    pub fn input_bore_mm(&self) -> f32 {
        match self {
            Self::Planetary(p) => p.sun_bore_mm,
            Self::Cycloidal(c) => c.input_bore_mm,
        }
    }

    pub fn backlash_mm(&self) -> f32 {
        match self {
            Self::Planetary(p) => p.backlash_mm,
            Self::Cycloidal(c) => c.backlash_mm,
        }
    }

    pub fn set_backlash_mm(&mut self, backlash_mm: f32) {
        match self {
            Self::Planetary(p) => p.backlash_mm = backlash_mm,
            Self::Cycloidal(c) => c.backlash_mm = backlash_mm,
        }
    }

    pub fn min_housing_id_mm(&self) -> f32 {
        match self {
            Self::Planetary(p) => p.ring_root_dia_mm() + 1.0,
            Self::Cycloidal(c) => c.min_housing_id_mm(),
        }
    }

    pub fn orbit_elements_count(&self) -> u32 {
        match self {
            Self::Planetary(p) => p.num_planets.max(1),
            Self::Cycloidal(c) => c.disc_count.clamp(1, 2),
        }
    }

    pub fn sync_derived(&mut self) {
        match self {
            Self::Planetary(p) => {
                if p.auto_sync_ring_teeth {
                    p.ring_teeth = p.sun_teeth + 2 * p.planet_teeth;
                }
            }
            Self::Cycloidal(c) => {
                if c.auto_sync_pins {
                    c.pin_count = c.num_lobes + 1;
                }
            }
        }
    }

    /// Construct a balanced, valid Cycloidal gearbox sized to match the given motor rotor envelope & target ratio.
    pub fn default_cycloidal_for_envelope(target_ratio: u32, rotor_bell_od_mm: f32) -> Self {
        let lobes = target_ratio.clamp(7, 35);
        let pin_count = lobes + 1;
        let min_housing_id = (rotor_bell_od_mm + 3.0).max(58.0);
        let roller_radius_mm = (min_housing_id * 0.024).clamp(1.2, 3.0);
        let pin_circle_radius_mm = (0.5 * min_housing_id - roller_radius_mm - 2.4).max(24.0);
        // Keep epitrochoid curvature K1 <= 0.56 for smooth rolling pressure angle and zero undercutting
        let eccentricity_mm = ((0.54 * pin_circle_radius_mm) / pin_count as f32).clamp(0.55, 2.4);
        let cam_bearing_od_mm = (pin_circle_radius_mm * 0.44).clamp(12.0, 22.0);
        let output_pin_dia_mm = (pin_circle_radius_mm * 0.14).clamp(3.2, 7.0);
        let output_pin_circle_mm = pin_circle_radius_mm * 1.18;

        Self::Cycloidal(CycloidalGearboxParams {
            num_lobes: lobes,
            pin_count,
            auto_sync_pins: true,
            pin_circle_radius_mm,
            roller_radius_mm,
            eccentricity_mm,
            disc_count: 2,
            disc_thickness_mm: 4.5,
            backlash_mm: 0.04,
            input_bore_mm: 6.0,
            cam_bearing_od_mm,
            output_pin_count: 6,
            output_pin_circle_mm,
            output_pin_dia_mm,
        })
    }

    /// Construct a clean, constraint-valid Planetary gearbox sized for the active envelope & target ratio.
    pub fn default_planetary_for_envelope(target_ratio: u32, rotor_bell_od_mm: f32) -> Self {
        let (zs, zp, zr, np) = planetary_ratio_tuple(target_ratio);
        let min_ring_root = (rotor_bell_od_mm + 2.5).max(58.0);
        let module_mm = (min_ring_root / (zr as f32 + 2.9)).clamp(0.5, 1.8);
        Self::Planetary(PlanetaryGearboxParams {
            module_mm,
            pressure_angle_deg: 20.0,
            helix_angle_deg: 0.0,
            sun_teeth: zs,
            planet_teeth: zp,
            ring_teeth: zr,
            auto_sync_ring_teeth: true,
            num_planets: np,
            face_width_mm: 10.0,
            backlash_mm: 0.06,
            profile_shift_sun: 0.20,
            profile_shift_planet: 0.0,
            sun_bore_mm: 6.0,
            planet_bore_mm: (0.42 * module_mm * zp as f32).clamp(6.0, 22.0),
        })
    }
}

pub fn planetary_ratio_tuple(target_ratio: u32) -> (u32, u32, u32, u32) {
    match target_ratio {
        0..=5 => (18, 27, 72, 3),
        6 => (16, 32, 80, 3),
        7 => (18, 45, 108, 3),
        8 => (15, 45, 105, 3),
        9 => (16, 56, 128, 3),
        _ => (15, 60, 135, 3),
    }
}

/// Supported stator core and winding architectures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StatorKind {
    SlottedConcentrated,
    DistributedWound,
    ToroidalWound,
    Slotless,
}

impl StatorKind {
    pub const ALL: [Self; 4] = [
        Self::SlottedConcentrated,
        Self::DistributedWound,
        Self::ToroidalWound,
        Self::Slotless,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::SlottedConcentrated => "Slotted Concentrated",
            Self::DistributedWound => "Distributed Windings",
            Self::ToroidalWound => "Toroidal Wound",
            Self::Slotless => "Slotless Halbach",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::SlottedConcentrated => "CONC",
            Self::DistributedWound => "DIST",
            Self::ToroidalWound => "TORO",
            Self::Slotless => "SLOTLESS",
        }
    }
}

/// Stator & winding geometric specialization for BLDC outrunner motors.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind")]
pub enum StatorTopology {
    SlottedConcentrated {
        slot_fill_factor: f32,
    },
    DistributedWound {
        coil_pitch_slots: u32,
        end_turn_overhang_mm: f32,
        layers: u32,
    },
    ToroidalWound {
        yoke_thickness_mm: f32,
        radial_build_mm: f32,
    },
    Slotless {
        winding_thickness_mm: f32,
        end_turn_overhang_mm: f32,
    },
}

impl Default for StatorTopology {
    fn default() -> Self {
        Self::SlottedConcentrated {
            slot_fill_factor: 0.48,
        }
    }
}

impl StatorTopology {
    pub fn default_for_kind(kind: StatorKind, motor: &MotorParams) -> Self {
        let radial_span = 0.5 * (motor.stator_od_mm - motor.stator_id_mm).max(6.0);
        match kind {
            StatorKind::SlottedConcentrated => Self::SlottedConcentrated {
                slot_fill_factor: 0.48,
            },
            StatorKind::DistributedWound => Self::DistributedWound {
                coil_pitch_slots: 3.min((motor.slot_count / 3).max(2)),
                end_turn_overhang_mm: (motor.stator_od_mm * 0.055).clamp(2.8, 6.5),
                layers: 2,
            },
            StatorKind::ToroidalWound => Self::ToroidalWound {
                yoke_thickness_mm: (radial_span * 0.45).clamp(3.2, 9.0),
                radial_build_mm: (radial_span * 0.22).clamp(1.4, 3.8),
            },
            StatorKind::Slotless => Self::Slotless {
                winding_thickness_mm: (radial_span * 0.34).clamp(1.8, 4.5),
                end_turn_overhang_mm: (motor.stator_od_mm * 0.045).clamp(2.2, 5.5),
            },
        }
    }

    pub fn kind(&self) -> StatorKind {
        match self {
            Self::SlottedConcentrated { .. } => StatorKind::SlottedConcentrated,
            Self::DistributedWound { .. } => StatorKind::DistributedWound,
            Self::ToroidalWound { .. } => StatorKind::ToroidalWound,
            Self::Slotless { .. } => StatorKind::Slotless,
        }
    }

    /// Axial end-turn overhang (mm) extending past each end of the lamination stack.
    pub fn axial_overhang_mm(&self) -> f32 {
        match self {
            Self::SlottedConcentrated { .. } => 1.8,
            Self::DistributedWound {
                end_turn_overhang_mm,
                ..
            } => end_turn_overhang_mm.clamp(2.0, 9.0),
            Self::ToroidalWound { radial_build_mm, .. } => radial_build_mm.clamp(1.2, 4.5),
            Self::Slotless {
                end_turn_overhang_mm,
                ..
            } => end_turn_overhang_mm.clamp(1.6, 8.0),
        }
    }

    /// Effective fundamental winding factor (k_w) scaling electromagnetic torque per copper turn.
    pub fn winding_factor(&self, slot_count: u32, pole_pairs: u32) -> f32 {
        match self {
            Self::SlottedConcentrated { slot_fill_factor } => {
                // High fill compensates slightly lower fractional-slot pitch factor
                (0.86 + 0.14 * slot_fill_factor.clamp(0.3, 0.7)).clamp(0.84, 0.96)
            }
            Self::DistributedWound {
                coil_pitch_slots, ..
            } => {
                let s = slot_count.max(6) as f32;
                let pitch_angle =
                    std::f32::consts::PI * (pole_pairs.max(1) as f32) * (*coil_pitch_slots as f32)
                        / s;
                let kp = pitch_angle.sin().abs().max(0.75);
                (0.955 * kp).clamp(0.82, 0.966)
            }
            Self::ToroidalWound { .. } => 0.92,
            Self::Slotless { .. } => 0.94,
        }
    }

    /// Volumetric fraction of lamination core & copper windings within the stator annulus.
    pub fn core_and_copper_fill(&self) -> (f32, f32) {
        match self {
            Self::SlottedConcentrated { slot_fill_factor } => (0.55, slot_fill_factor * 0.65),
            Self::DistributedWound { layers, .. } => {
                let c_fill = if *layers >= 2 { 0.36 } else { 0.30 };
                (0.54, c_fill)
            }
            Self::ToroidalWound { .. } => (0.48, 0.40),
            Self::Slotless { .. } => (0.38, 0.42),
        }
    }

    /// Cogging torque factor relative to a baseline slotted concentrated stator.
    pub fn cogging_factor(&self) -> f32 {
        match self {
            Self::SlottedConcentrated { .. } => 1.0,
            Self::DistributedWound { .. } => 0.45,
            Self::ToroidalWound { .. } => 0.25,
            Self::Slotless { .. } => 0.0,
        }
    }
}

/// Outrunner BLDC motor electrical, magnetic, and thermal parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorParams {
    pub stator_od_mm: f32,
    pub stator_id_mm: f32,
    pub stator_height_mm: f32,
    pub slot_count: u32,
    pub pole_pairs: u32,
    #[serde(default)]
    pub stator_topology: StatorTopology,
    /// Motor velocity constant in RPM per Volt (no-load).
    pub kv_rpm_per_v: f32,
    /// Number of winding turns per tooth/coil (`0` = solve automatically for target Kv).
    #[serde(default = "default_turns_per_coil")]
    pub turns_per_coil: u32,
    /// Parallel winding circuits (`1` = 1Y series, `2` = 2Y parallel delta/star split).
    #[serde(default = "default_one_u32")]
    pub winding_parallel_paths: u32,
    /// Couple winding geometry & flux model automatically to Kv, R_ph, L_ph, and R_th.
    #[serde(default)]
    pub auto_sync_emag: bool,
    /// Single-phase resistance in Ohms (line-to-line is 2 * R_ph).
    pub phase_resistance_ohm: f32,
    /// Single-phase inductance in microhenries.
    pub phase_inductance_uh: f32,
    /// Nominal DC bus voltage in Volts.
    pub bus_voltage_v: f32,
    /// Continuous phase current rating in Amps.
    pub cont_current_a: f32,
    /// Peak phase current rating in Amps.
    pub peak_current_a: f32,
    /// Maximum allowable winding temperature in degrees Celsius.
    pub winding_max_temp_c: f32,
    /// Winding-to-ambient thermal resistance in degC/W.
    pub thermal_resistance_c_per_w: f32,
    /// Winding thermal capacitance in J/degC.
    pub thermal_capacitance_j_per_c: f32,
}

impl MotorParams {
    /// Torque constant K_t = 60 / (2 * pi * K_v) in Nm/A.
    pub fn kt_nm_per_a(&self) -> f32 {
        60.0 / (2.0 * std::f32::consts::PI * self.kv_rpm_per_v.max(1.0))
    }

    /// Back-EMF constant K_e = 1 / (K_v * 2pi / 60) in V/(rad/s).
    pub fn ke_v_per_rad_s(&self) -> f32 {
        self.kt_nm_per_a()
    }

    /// Line-to-line resistance in Ohms (for Y-wound 3-phase BLDC).
    pub fn line_resistance_ohm(&self) -> f32 {
        2.0 * self.phase_resistance_ohm
    }

    /// Axial envelope height required inside the rotor bell (lamination stack + top/bot overhangs + end clearance).
    pub fn rotor_bell_height_mm(&self) -> f32 {
        let ovh = self.stator_topology.axial_overhang_mm();
        self.stator_height_mm + (ovh * 2.0 + 6.4).max(7.4)
    }

    /// Clear inner bore available inside stator & inner toroidal windings for the rear bearing hub.
    pub fn effective_inner_bore_mm(&self) -> f32 {
        match &self.stator_topology {
            StatorTopology::ToroidalWound {
                radial_build_mm, ..
            } => (self.stator_id_mm - 2.0 * radial_build_mm).max(8.0),
            _ => self.stator_id_mm,
        }
    }
}

/// Housing, carrier, and mounting interface dimensions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HousingParams {
    pub wall_thickness_mm: f32,
    pub flange_thickness_mm: f32,
    pub mounting_bolt_count: u32,
    pub mounting_bolt_dia_mm: f32,
    pub output_bolt_count: u32,
    pub output_bolt_circle_mm: f32,
    pub output_bolt_dia_mm: f32,
    pub axial_clearance_mm: f32,
    /// Cutaway sweep angle in degrees (used when cutaway view is enabled).
    pub cutaway_arc_deg: f32,
    /// Configured rear endbell outer flange diameter in mm (`<= 0.5` = Auto flush with barrel mounting flange).
    #[serde(default)]
    pub endbell_od_mm: f32,
}

/// High-level build style presets for approachable CAD configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BuildStyle {
    CncMetal,
    HybridCarbon,
    PrintedPetg,
}

impl BuildStyle {
    pub const ALL: [Self; 3] = [Self::CncMetal, Self::HybridCarbon, Self::PrintedPetg];

    pub fn label(self) -> &'static str {
        match self {
            Self::CncMetal => "CNC Metal (Al / Steel)",
            Self::HybridCarbon => "Carbon Nylon (PA12-CF)",
            Self::PrintedPetg => "3D Printed (PETG)",
        }
    }
}

impl Default for HousingParams {
    fn default() -> Self {
        Self {
            wall_thickness_mm: 5.5,
            flange_thickness_mm: 5.0,
            mounting_bolt_count: 6,
            mounting_bolt_dia_mm: 4.0,
            output_bolt_count: 6,
            output_bolt_circle_mm: 40.0,
            output_bolt_dia_mm: 4.0,
            axial_clearance_mm: 1.2,
            cutaway_arc_deg: 225.0,
            endbell_od_mm: 0.0,
        }
    }
}

/// Engineering mode controlling COTS catalog snapping & strict DFM gating.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum EngineeringMode {
    #[default]
    CotsSnapped,
    CustomUnconstrained,
}

impl EngineeringMode {
    pub const ALL: [Self; 2] = [Self::CotsSnapped, Self::CustomUnconstrained];

    pub fn label(self) -> &'static str {
        match self {
            Self::CotsSnapped => "COTS Snapped (ISO/DIN)",
            Self::CustomUnconstrained => "Custom Unconstrained",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::CotsSnapped => "COTS LOCK",
            Self::CustomUnconstrained => "FREE CAD",
        }
    }
}

/// Target shop fabrication process for custom manufactured mechanical parts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FabricationProcess {
    #[default]
    Cnc3AxisAndEdm,
    FdmPolymer,
    SlsMjfNylon,
    DmlsMetal,
}

impl FabricationProcess {
    pub const ALL: [Self; 4] = [
        Self::Cnc3AxisAndEdm,
        Self::FdmPolymer,
        Self::SlsMjfNylon,
        Self::DmlsMetal,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Cnc3AxisAndEdm => "CNC Lathe/Mill + Wire-EDM",
            Self::FdmPolymer => "FDM / FFF 3D Print",
            Self::SlsMjfNylon => "SLS / MJF PA12 Print",
            Self::DmlsMetal => "DMLS Metal 3D Print",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::Cnc3AxisAndEdm => "CNC+EDM",
            Self::FdmPolymer => "FDM",
            Self::SlsMjfNylon => "SLS/MJF",
            Self::DmlsMetal => "DMLS",
        }
    }

    pub fn is_printed(self) -> bool {
        !matches!(self, Self::Cnc3AxisAndEdm)
    }

    pub fn min_wall_ligament_mm(self) -> f32 {
        match self {
            Self::Cnc3AxisAndEdm | Self::DmlsMetal => 1.35,
            Self::SlsMjfNylon => 1.85,
            Self::FdmPolymer => 2.25,
        }
    }
}

/// Source strategy for electromagnetic motor internals (not exported as custom-turned fab parts).
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(tag = "kind")]
pub enum MotorSourceMode {
    #[default]
    CustomLaminationDxf,
    FramelessCotsKit {
        kit_sku: String,
    },
}

impl MotorSourceMode {
    pub fn is_frameless_kit(&self) -> bool {
        matches!(self, Self::FramelessCotsKit { .. })
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::CustomLaminationDxf => "Stator Lamination DXF + Magnets",
            Self::FramelessCotsKit { .. } => "COTS Frameless Motor Kit",
        }
    }
}

/// Threaded hole preparation standard in housing and output carrier parts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ThreadPrep {
    #[default]
    AutoFromMaterial,
    IsoDirectTap,
    HelicoilInsert,
    HeatSetBrassInsert,
}

impl ThreadPrep {
    pub const ALL: [Self; 4] = [
        Self::AutoFromMaterial,
        Self::IsoDirectTap,
        Self::HelicoilInsert,
        Self::HeatSetBrassInsert,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::AutoFromMaterial => "Auto (Mat-Matched)",
            Self::IsoDirectTap => "ISO M-Tap Drill",
            Self::HelicoilInsert => "Helicoil STI Insert",
            Self::HeatSetBrassInsert => "Heat-Set Brass Insert",
        }
    }
}

fn default_true() -> bool {
    true
}

fn default_turns_per_coil() -> u32 {
    12
}

fn default_one_u32() -> u32 {
    1
}

fn default_back_iron() -> f32 {
    2.2
}

fn default_moment_arm() -> f32 {
    150.0
}

fn default_enc_mag_dia() -> f32 {
    6.0
}

fn default_enc_mag_h() -> f32 {
    2.5
}

/// Process selection per custom mechanical part, respecting geometric feasibility.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PartFabMethod {
    #[default]
    CncMillTurn,
    WireEdm,
    StampedOrLaserSheet,
    Print3D,
}

impl PartFabMethod {
    pub const ALL: [Self; 4] = [
        Self::CncMillTurn,
        Self::WireEdm,
        Self::StampedOrLaserSheet,
        Self::Print3D,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::CncMillTurn => "CNC Turn / 3-Axis Mill",
            Self::WireEdm => "Wire-EDM (2D Precision Cut)",
            Self::StampedOrLaserSheet => "Sheet Stamping / Fiber Laser",
            Self::Print3D => "3D Print (FDM/SLS/DMLS)",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::CncMillTurn => "CNC",
            Self::WireEdm => "EDM",
            Self::StampedOrLaserSheet => "STAMP/LASER",
            Self::Print3D => "3D-PRINT",
        }
    }
}

/// Per-part process matrix tracking machined, Wire-EDM, stamped, or printed fabrication routes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PartProcessMatrix {
    pub ring_housing: PartFabMethod,
    pub ring_insert: PartFabMethod,
    pub planet_carrier: PartFabMethod,
    pub sun_or_cam: PartFabMethod,
    pub planet_or_disc: PartFabMethod,
    pub rotor_bell: PartFabMethod,
    pub rear_endbell: PartFabMethod,
}

impl Default for PartProcessMatrix {
    fn default() -> Self {
        Self::from_global(FabricationProcess::Cnc3AxisAndEdm)
    }
}

impl PartProcessMatrix {
    pub fn from_global(process: FabricationProcess) -> Self {
        match process {
            FabricationProcess::Cnc3AxisAndEdm => Self {
                ring_housing: PartFabMethod::CncMillTurn,
                ring_insert: PartFabMethod::WireEdm,
                planet_carrier: PartFabMethod::CncMillTurn,
                sun_or_cam: PartFabMethod::WireEdm,
                planet_or_disc: PartFabMethod::WireEdm,
                rotor_bell: PartFabMethod::CncMillTurn,
                rear_endbell: PartFabMethod::CncMillTurn,
            },
            FabricationProcess::FdmPolymer
            | FabricationProcess::SlsMjfNylon
            | FabricationProcess::DmlsMetal => Self {
                ring_housing: PartFabMethod::Print3D,
                ring_insert: PartFabMethod::Print3D,
                planet_carrier: PartFabMethod::Print3D,
                sun_or_cam: PartFabMethod::Print3D,
                planet_or_disc: PartFabMethod::Print3D,
                rotor_bell: PartFabMethod::Print3D,
                rear_endbell: PartFabMethod::Print3D,
            },
        }
    }
}

/// Manufacturing configuration controlling COTS snapping, split tooling access, and print offsets.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ManufacturingParams {
    #[serde(default)]
    pub engineering_mode: EngineeringMode,
    #[serde(default)]
    pub fabrication_process: FabricationProcess,
    #[serde(default)]
    pub motor_source: MotorSourceMode,
    #[serde(default)]
    pub thread_prep: ThreadPrep,
    #[serde(default = "default_true")]
    pub split_ring_housing: bool,
    /// Snap rotor poles to commodity flat sintered N52SH block magnets.
    #[serde(default = "default_true")]
    pub use_standard_block_magnets: bool,
    /// Steel magnetic flux-return wall thickness behind rotor magnets (mm).
    #[serde(default = "default_back_iron")]
    pub rotor_back_iron_thickness_mm: f32,
    /// Design cantilever load moment arm for output bearing L10h / tilting calculation (mm).
    #[serde(default = "default_moment_arm")]
    pub load_moment_arm_mm: f32,
    /// Per-part fabrication process selection (CNC vs Wire-EDM vs Stamped vs 3D Print).
    #[serde(default)]
    pub part_processes: Option<PartProcessMatrix>,
    /// Outward radial XY contour offset applied ONLY to printed STL/3MF exports (mm).
    #[serde(default)]
    pub xy_contour_comp_mm: f32,
    /// Additional diameter expansion applied ONLY to printed STL/3MF holes & bores (mm).
    #[serde(default)]
    pub hole_expansion_comp_mm: f32,
    #[serde(default = "default_enc_mag_dia")]
    pub encoder_magnet_dia_mm: f32,
    #[serde(default = "default_enc_mag_h")]
    pub encoder_magnet_thickness_mm: f32,
}

impl Default for ManufacturingParams {
    fn default() -> Self {
        Self {
            engineering_mode: EngineeringMode::CotsSnapped,
            fabrication_process: FabricationProcess::Cnc3AxisAndEdm,
            motor_source: MotorSourceMode::CustomLaminationDxf,
            thread_prep: ThreadPrep::AutoFromMaterial,
            split_ring_housing: true,
            use_standard_block_magnets: true,
            rotor_back_iron_thickness_mm: 2.2,
            load_moment_arm_mm: 150.0,
            part_processes: None,
            xy_contour_comp_mm: 0.0,
            hole_expansion_comp_mm: 0.0,
            encoder_magnet_dia_mm: 6.0,
            encoder_magnet_thickness_mm: 2.5,
        }
    }
}

impl ManufacturingParams {
    /// Effective per-part process matrix, falling back to `PartProcessMatrix::from_global(self.fabrication_process)`
    /// for backward compatibility with older `.steps.json` saves.
    pub fn effective_part_processes(&self) -> PartProcessMatrix {
        self.part_processes
            .unwrap_or_else(|| PartProcessMatrix::from_global(self.fabrication_process))
    }

    /// Mutable reference to the per-part process matrix, initializing from global if unset.
    pub fn part_processes_mut(&mut self) -> &mut PartProcessMatrix {
        let global = self.fabrication_process;
        self.part_processes
            .get_or_insert_with(|| PartProcessMatrix::from_global(global))
    }
}

/// Complete parametric specification for a Quasi-Direct Drive actuator.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActuatorDesign {
    pub name: String,
    pub description: String,
    pub gearbox: GearboxSpec,
    pub motor: MotorParams,
    pub housing: HousingParams,
    pub gear_material: MaterialPreset,
    pub housing_material: MaterialPreset,
    pub carrier_material: MaterialPreset,
    #[serde(default)]
    pub manufacturing: ManufacturingParams,
}

impl ActuatorDesign {
    /// Synchronize derived parameters such as ring teeth or cycloidal ring pins.
    pub fn sync_derived(&mut self) {
        self.gearbox.sync_derived();
    }

    /// Compute safe `[min_od_mm, max_od_mm]` limits for the configurable rear endbell diameter,
    /// keeping bolt edge distance outside mounting counterbores cleanly bounded.
    pub fn endbell_od_bounds(
        &self,
        housing_od_mm: f32,
        cots: &super::cots::ResolvedCotsBom,
    ) -> (f32, f32) {
        let housing_outer_r = 0.5 * housing_od_mm;
        let mnt_bolt_pcd_r = housing_outer_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 0.4;
        let bolt_outer_edge_r = mnt_bolt_pcd_r + 0.5 * cots.housing_bolt.counterbore_dia_mm;
        let min_od = (2.0 * (bolt_outer_edge_r + 0.65)).max(housing_od_mm + 2.0);
        let std_od = 2.0 * (bolt_outer_edge_r + 1.6);
        let max_od = (housing_od_mm + 44.0).max(std_od + 24.0).min(196.0);
        (min_od, max_od.max(min_od + 6.0))
    }

    /// Resolve effective rear endbell outer diameter (`endbell_od_mm <= 0.5` resolves flush with housing flange).
    pub fn effective_endbell_od_mm(
        &self,
        housing_od_mm: f32,
        cots: &super::cots::ResolvedCotsBom,
    ) -> f32 {
        let housing_outer_r = 0.5 * housing_od_mm;
        let mnt_bolt_pcd_r = housing_outer_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 0.4;
        let std_od = 2.0 * (mnt_bolt_pcd_r + 0.5 * cots.housing_bolt.counterbore_dia_mm + 1.6);
        if self.housing.endbell_od_mm <= 0.5 {
            std_od
        } else {
            self.housing.endbell_od_mm.clamp(housing_od_mm * 0.85, 210.0)
        }
    }

    /// Recompute electromagnetic constants (`Kv`, `R_ph`, `L_ph`, `I_cont`, `R_th`, `C_th`)
    /// directly from stator geometry, turns/coil, wire gauge, and rotor magnetics when enabled.
    pub fn sync_emag_parameters(&mut self) {
        if !self.motor.auto_sync_emag {
            return;
        }
        let em = super::emag::analyze_stator_emag(self);
        self.motor.turns_per_coil = em.turns_per_coil;
        self.motor.winding_parallel_paths = em.parallel_paths;
        self.motor.kv_rpm_per_v = (em.derived_kv_rpm_per_v * 10.0).round() / 10.0;
        self.motor.phase_resistance_ohm = (em.derived_phase_r_20c_ohm * 1000.0).round() / 1000.0;
        self.motor.phase_inductance_uh = em.derived_inductance_uh.round();
        self.motor.thermal_resistance_c_per_w = (em.thermal_r_c_per_w * 100.0).round() / 100.0;
        self.motor.thermal_capacitance_j_per_c = em.thermal_c_j_per_c.round();
        self.motor.cont_current_a = (em.cont_current_thermal_a * 10.0).round() / 10.0;
    }

    /// Infer the closest simplified build style from the active material choices.
    pub fn build_style(&self) -> BuildStyle {
        match (self.gear_material, self.housing_material) {
            (MaterialPreset::Petg, _) | (_, MaterialPreset::Petg) => BuildStyle::PrintedPetg,
            (MaterialPreset::CarbonNylonPA12, _) | (_, MaterialPreset::CarbonNylonPA12) => {
                BuildStyle::HybridCarbon
            }
            _ => BuildStyle::CncMetal,
        }
    }

    /// Apply a simplified build style (materials, fabrication process, compensation & gear clearance).
    pub fn apply_build_style(&mut self, style: BuildStyle) {
        match style {
            BuildStyle::CncMetal => {
                self.gear_material = MaterialPreset::Steel4140;
                self.housing_material = MaterialPreset::Aluminum7075;
                self.carrier_material = MaterialPreset::Aluminum7075;
                self.gearbox.set_backlash_mm(0.05);
                self.apply_fabrication_process(FabricationProcess::Cnc3AxisAndEdm);
            }
            BuildStyle::HybridCarbon => {
                self.gear_material = MaterialPreset::Aluminum7075;
                self.housing_material = MaterialPreset::CarbonNylonPA12;
                self.carrier_material = MaterialPreset::Aluminum7075;
                self.gearbox.set_backlash_mm(0.08);
                self.apply_fabrication_process(FabricationProcess::SlsMjfNylon);
            }
            BuildStyle::PrintedPetg => {
                self.gear_material = MaterialPreset::Petg;
                self.housing_material = MaterialPreset::Petg;
                self.carrier_material = MaterialPreset::Petg;
                self.gearbox.set_backlash_mm(0.12);
                self.apply_fabrication_process(FabricationProcess::FdmPolymer);
            }
        }
    }

    /// Configure fabrication process with physically calibrated STL/3MF dimensional compensation.
    pub fn apply_fabrication_process(&mut self, process: FabricationProcess) {
        self.manufacturing.fabrication_process = process;
        self.manufacturing.part_processes = Some(PartProcessMatrix::from_global(process));
        match process {
            FabricationProcess::Cnc3AxisAndEdm => {
                self.manufacturing.xy_contour_comp_mm = 0.0;
                self.manufacturing.hole_expansion_comp_mm = 0.0;
            }
            FabricationProcess::FdmPolymer => {
                self.manufacturing.xy_contour_comp_mm = -0.08;
                self.manufacturing.hole_expansion_comp_mm = 0.16;
            }
            FabricationProcess::SlsMjfNylon => {
                self.manufacturing.xy_contour_comp_mm = -0.04;
                self.manufacturing.hole_expansion_comp_mm = 0.10;
            }
            FabricationProcess::DmlsMetal => {
                self.manufacturing.xy_contour_comp_mm = -0.02;
                self.manufacturing.hole_expansion_comp_mm = 0.05;
            }
        }
    }

    /// Switch between custom stator lamination DXF and a stocked COTS frameless motor kit.
    pub fn apply_frameless_kit(&mut self, sku: &str) {
        if let Some(kit) = super::cots::find_frameless_kit(sku) {
            self.manufacturing.motor_source = MotorSourceMode::FramelessCotsKit {
                kit_sku: kit.sku.to_string(),
            };
            self.motor.stator_od_mm = kit.od_mm;
            self.motor.stator_id_mm = kit.through_bore_mm;
            self.motor.stator_height_mm = kit.height_mm;
            self.motor.slot_count = kit.slot_count;
            self.motor.pole_pairs = kit.pole_pairs;
            self.motor.kv_rpm_per_v = kit.kv_rpm_per_v;
            self.motor.phase_resistance_ohm = kit.phase_resistance_ohm;
            self.motor.phase_inductance_uh = kit.phase_inductance_uh;
            self.motor.cont_current_a = kit.cont_current_a;
            self.motor.peak_current_a = kit.peak_current_a;
            self.motor.auto_sync_emag = false;
            self.set_stator_kind(StatorKind::SlottedConcentrated);
        }
    }

    /// Snap fastener nominal sizes, planet/cam bearings, and frameless stator kit (if active)
    /// to stocked ISO/DIN catalog values.
    pub fn snap_to_cots(&mut self) {
        let max_bolt_for_wall = if self.housing.wall_thickness_mm < 3.6 || self.housing.flange_thickness_mm < 3.4 {
            2.5
        } else if self.housing.wall_thickness_mm < 5.0 || self.housing.flange_thickness_mm < 4.5 {
            3.0
        } else if self.housing.wall_thickness_mm < 6.4 {
            4.0
        } else {
            5.0
        };
        let target_mnt = self.housing.mounting_bolt_dia_mm.min(max_bolt_for_wall);
        let target_out = self.housing.output_bolt_dia_mm.min(max_bolt_for_wall.max(3.0));
        self.housing.mounting_bolt_dia_mm = super::cots::nearest_din912(target_mnt).nominal_d_mm;
        self.housing.output_bolt_dia_mm = super::cots::nearest_din912(target_out).nominal_d_mm;

        match &mut self.gearbox {
            GearboxSpec::Planetary(g) => {
                let p_brg = super::cots::nearest_planet_or_cam_bearing(g.planet_bore_mm, g.face_width_mm);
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
                let cam_brg =
                    super::cots::nearest_planet_or_cam_bearing(c.cam_bearing_od_mm, c.disc_thickness_mm);
                c.cam_bearing_od_mm = cam_brg.od_mm;
                let pin_spec = super::cots::nearest_din6325_pin(c.output_pin_dia_mm);
                c.output_pin_dia_mm = pin_spec.diameter_mm;
                let roller_pin_spec = super::cots::nearest_din6325_pin(c.roller_radius_mm * 2.0);
                c.roller_radius_mm = roller_pin_spec.diameter_mm * 0.5;
                let max_in = (cam_brg.bore_mm - 2.4).min(c.cam_bearing_od_mm - 3.4).max(3.0);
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

    /// Switch the gearbox class (`Planetary` <-> `Cycloidal`) while keeping envelope & ratio coherent.
    pub fn set_gearbox_kind(&mut self, kind: GearboxKind) {
        if self.gearbox.kind() == kind {
            return;
        }
        let rotor_bell_od = self.motor.stator_od_mm + 10.0;
        let curr_ratio = self.gearbox.gear_ratio().round() as u32;
        self.gearbox = match kind {
            GearboxKind::Planetary => {
                GearboxSpec::default_planetary_for_envelope(curr_ratio.clamp(5, 10), rotor_bell_od)
            }
            GearboxKind::Cycloidal => {
                GearboxSpec::default_cycloidal_for_envelope(curr_ratio.clamp(9, 25), rotor_bell_od)
            }
        };
        match &self.gearbox {
            GearboxSpec::Planetary(g) => {
                let orbit_r = g.carrier_orbit_radius_mm();
                let max_bcd = (2.0 * (orbit_r + g.planet_bore_mm * 0.25)).max(22.0);
                self.housing.output_bolt_circle_mm =
                    self.housing.output_bolt_circle_mm.clamp(20.0, max_bcd);
            }
            GearboxSpec::Cycloidal(c) => {
                self.housing.output_bolt_circle_mm = c.output_pin_circle_mm;
            }
        }
        self.clamp_bores_for_gearbox();
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
            self.snap_to_cots();
        }
    }

    /// Switch the motor stator/winding topology while preserving motor dimensions & electrical envelope.
    pub fn set_stator_kind(&mut self, kind: StatorKind) {
        if self.motor.stator_topology.kind() == kind {
            return;
        }
        if matches!(
            kind,
            StatorKind::SlottedConcentrated | StatorKind::DistributedWound | StatorKind::ToroidalWound
        ) && !self.motor.slot_count.is_multiple_of(3)
        {
            self.motor.slot_count = ((self.motor.slot_count / 3).max(4)) * 3;
        }
        self.motor.stator_topology = StatorTopology::default_for_kind(kind, &self.motor);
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

    fn clamp_bores_for_gearbox(&mut self) {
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
                let hi = (c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 4.2) * 2.0;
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
            StatorKind::SlottedConcentrated | StatorKind::DistributedWound | StatorKind::ToroidalWound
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
                *winding_thickness_mm =
                    (*winding_thickness_mm).min(radial_span * 0.45).clamp(1.4, 5.0);
            }
            StatorTopology::SlottedConcentrated { .. } => {}
        }

        if let GearboxSpec::Planetary(ref mut g) = self.gearbox {
            let pm = self.manufacturing.effective_part_processes();
            if g.helix_angle_deg.abs() > 0.1
                && (matches!(pm.sun_or_cam, PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet)
                    || matches!(pm.planet_or_disc, PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet)
                    || matches!(pm.ring_insert, PartFabMethod::WireEdm | PartFabMethod::StampedOrLaserSheet))
            {
                g.helix_angle_deg = 0.0;
            }
        }
        // Sanitize incompatible 2D processes on 3D multi-stepped housings and thick gears
        {
            let is_printed = self.manufacturing.fabrication_process.is_printed();
            let pm = self.manufacturing.part_processes_mut();
            let fix_housing_method = |m: &mut PartFabMethod| {
                if matches!(m, PartFabMethod::StampedOrLaserSheet | PartFabMethod::WireEdm) {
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
            if self.gearbox.face_width_total_mm() > 6.5 && pm.ring_insert == PartFabMethod::StampedOrLaserSheet {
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
                        * (0.5 * self.motor.stator_od_mm + super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM)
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
        // Relief tooth/yoke flux saturation on custom lamination DXF if still above 1.85 T
        for _ in 0..4 {
            let r = super::validate::validate_design(self);
            if r.tooth_saturation_ok || self.manufacturing.motor_source.is_frameless_kit() {
                break;
            }
            if r.emag.stator_yoke_flux_b_t > 1.85 && self.motor.stator_id_mm > 16.0 {
                self.motor.stator_id_mm = (self.motor.stator_id_mm - 2.0).max(16.0);
            } else if r.emag.tooth_flux_b_t > 1.85 && self.motor.slot_count >= 18 {
                self.motor.slot_count = (self.motor.slot_count - 6).max(12);
                if !is_balanced_3phase(self.motor.slot_count, self.motor.pole_pairs)
                    && let Some(pp) = (5..=24).rev().find(|&pp| is_balanced_3phase(self.motor.slot_count, pp))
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
                        let needed_xs = ((min_no_undercut - zs as f32) * 0.5 * alpha_sin * alpha_sin)
                            .clamp(0.25, 0.50);
                        g.profile_shift_sun = orig_xs.max(needed_xs);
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
                c.roller_radius_mm = super::cots::nearest_din6325_pin(c.roller_radius_mm * 2.0).diameter_mm * 0.5;
                c.output_pin_dia_mm = super::cots::nearest_din6325_pin(c.output_pin_dia_mm).diameter_mm;
                let max_in = (cam_brg.bore_mm - 2.4).min(c.cam_bearing_od_mm - 3.4).max(3.0);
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

            let max_chord = 2.0
                * c.pin_circle_radius_mm
                * (std::f32::consts::PI / c.pin_count as f32).sin();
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
            let r_out_lim =
                c.pin_circle_radius_mm - c.eccentricity_mm - c.roller_radius_mm - 2.6;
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

#[cfg(test)]
mod tests {
    use crate::design::{DesignPreset, GearboxKind, StatorKind, validate_design};

    #[test]
    fn snap_gearbox_to_valid_resolves_errors_and_warnings() {
        let cases = [
            (17, 56, 3, true),
            (10, 70, 4, true),
            (12, 16, 3, true),
            (16, 56, 3, false),
        ];
        for (zs, zp, np, auto_sync) in cases {
            let mut d = DesignPreset::Qdd36R8.build();
            if let super::GearboxSpec::Planetary(ref mut g) = d.gearbox {
                g.sun_teeth = zs;
                g.planet_teeth = zp;
                g.num_planets = np;
                g.auto_sync_ring_teeth = auto_sync;
            }
            if auto_sync {
                d.sync_derived();
            }
            assert!(
                !validate_design(&d).is_clean(),
                "expected invalid test case ({zs}, {zp}, {np}, sync={auto_sync})"
            );
            d.snap_gearbox_to_valid();
            let rep = validate_design(&d);
            assert!(
                rep.is_clean(),
                "auto-fix left issues for ({zs}, {zp}, {np}): {:?}",
                rep.issues
            );
        }
    }

    #[test]
    fn cycloidal_and_stator_switching_stays_clean() {
        let mut d = DesignPreset::Qdd36R8.build();
        d.set_gearbox_kind(GearboxKind::Cycloidal);
        assert_eq!(d.gearbox.kind(), GearboxKind::Cycloidal);
        assert!(validate_design(&d).is_clean(), "{:?}", validate_design(&d).issues);

        for sk in StatorKind::ALL {
            d.set_stator_kind(sk);
            assert!(
                !validate_design(&d).has_errors(),
                "stator {:?} failed: {:?}",
                sk,
                validate_design(&d).issues
            );
        }

        // Deliberately introduce cycloid cusp/pin/toroidal errors simultaneously and verify no panic + clean fix
        d.set_stator_kind(StatorKind::ToroidalWound);
        d.motor.stator_id_mm = 12.0;
        if let super::StatorTopology::ToroidalWound {
            ref mut yoke_thickness_mm,
            ref mut radial_build_mm,
        } = d.motor.stator_topology
        {
            *yoke_thickness_mm = 22.0;
            *radial_build_mm = 8.0;
        }
        if let super::GearboxSpec::Cycloidal(ref mut c) = d.gearbox {
            c.eccentricity_mm = 3.6;
            c.roller_radius_mm = 6.0;
            c.disc_count = 1;
            c.pin_circle_radius_mm = 20.0;
            c.input_bore_mm = 14.0;
        }
        assert!(!validate_design(&d).is_clean());
        d.scale_to_outer_diameter(145.0);
        if let super::GearboxSpec::Cycloidal(ref mut c) = d.gearbox {
            c.pin_circle_radius_mm = 22.0;
        }
        d.set_gear_ratio_step(21);
        d.snap_gearbox_to_valid();
        let rep = validate_design(&d);
        assert!(rep.is_clean(), "cycloidal+toroidal auto-fix failed: {:?}", rep.issues);
    }

    #[test]
    fn diameter_scaling_and_autofix_clear_all_warnings() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            for target_od in [62.0_f32, 72.0, 88.0, 118.0, 134.0, 140.0, 145.0] {
                let mut d = preset.build();
                d.scale_to_outer_diameter(target_od);
                d.snap_gearbox_to_valid();
                let rep = validate_design(&d);
                assert!(
                    rep.is_clean(),
                    "{preset:?} at OD {target_od} left issues after Auto-Fix: {:?}",
                    rep.issues
                );
            }
        }
    }

    #[test]
    fn configurable_endbell_od_bounds_and_mass_update() {
        let mut d = DesignPreset::Qdd36R8.build();
        let rep_auto = validate_design(&d);
        let (lo, hi) = d.endbell_od_bounds(rep_auto.dims.housing_od_mm, &rep_auto.cots);
        assert!(hi > lo + 10.0);

        d.housing.endbell_od_mm = hi;
        let rep_big = validate_design(&d);
        assert!((rep_big.dims.endbell_od_mm - hi).abs() < 0.01);
        assert!(rep_big.mass.rear_endbell_g > rep_auto.mass.rear_endbell_g);
        assert!(rep_big.is_clean(), "{:?}", rep_big.issues);

        d.housing.endbell_od_mm = 70.0; // Deliberately smaller than mounting bolt circle
        assert!(validate_design(&d).has_errors());
        d.snap_gearbox_to_valid();
        assert!(validate_design(&d).is_clean());
    }
}
