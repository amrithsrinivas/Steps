use serde::{Deserialize, Serialize};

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
            Self::Aluminum7075 => "7075-T6 Aluminum",
            Self::Steel4140 => "4140 Alloy Steel",
            Self::CarbonNylonPA12 => "PA12-CF (Carbon Nylon)",
            Self::Petg => "PETG (3D Print)",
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

/// Planetary gearbox geometric parameters (single-stage, ring fixed, sun input, carrier output).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GearboxParams {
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

impl GearboxParams {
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
}

/// Outrunner BLDC motor electrical, magnetic, and thermal parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorParams {
    pub stator_od_mm: f32,
    pub stator_id_mm: f32,
    pub stator_height_mm: f32,
    pub slot_count: u32,
    pub pole_pairs: u32,
    /// Motor velocity constant in RPM per Volt (no-load).
    pub kv_rpm_per_v: f32,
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

/// Complete parametric specification for a Quasi-Direct Drive actuator.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActuatorDesign {
    pub name: String,
    pub description: String,
    pub gearbox: GearboxParams,
    pub motor: MotorParams,
    pub housing: HousingParams,
    pub gear_material: MaterialPreset,
    pub housing_material: MaterialPreset,
    pub carrier_material: MaterialPreset,
}

impl ActuatorDesign {
    /// Synchronize derived parameters such as ring teeth when `auto_sync_ring_teeth` is enabled.
    pub fn sync_derived(&mut self) {
        if self.gearbox.auto_sync_ring_teeth {
            self.gearbox.ring_teeth = self.gearbox.sun_teeth + 2 * self.gearbox.planet_teeth;
        }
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

    /// Apply a simplified build style (materials + appropriate gear backlash tolerance).
    pub fn apply_build_style(&mut self, style: BuildStyle) {
        match style {
            BuildStyle::CncMetal => {
                self.gear_material = MaterialPreset::Steel4140;
                self.housing_material = MaterialPreset::Aluminum7075;
                self.carrier_material = MaterialPreset::Aluminum7075;
                self.gearbox.backlash_mm = 0.05;
            }
            BuildStyle::HybridCarbon => {
                self.gear_material = MaterialPreset::Aluminum7075;
                self.housing_material = MaterialPreset::CarbonNylonPA12;
                self.carrier_material = MaterialPreset::Aluminum7075;
                self.gearbox.backlash_mm = 0.08;
            }
            BuildStyle::PrintedPetg => {
                self.gear_material = MaterialPreset::Petg;
                self.housing_material = MaterialPreset::Petg;
                self.carrier_material = MaterialPreset::Petg;
                self.gearbox.backlash_mm = 0.12;
            }
        }
    }

    /// Dynamically scale the entire actuator proportionally to achieve `target_od_mm`
    /// while maintaining valid gear geometry and realistic motor scaling.
    pub fn scale_to_outer_diameter(&mut self, target_od_mm: f32) {
        let current_od = super::validate::validate_design(self).dims.housing_od_mm.max(20.0);
        let s = (target_od_mm / current_od).clamp(0.45, 2.2);
        if (s - 1.0).abs() < 1e-4 {
            return;
        }

        self.gearbox.module_mm = (self.gearbox.module_mm * s).clamp(0.4, 2.2);
        self.gearbox.face_width_mm = (self.gearbox.face_width_mm * s).clamp(4.0, 32.0);
        self.gearbox.sun_bore_mm = (self.gearbox.sun_bore_mm * s).clamp(3.0, 18.0);
        self.gearbox.planet_bore_mm = (self.gearbox.planet_bore_mm * s).clamp(6.0, 36.0);

        self.motor.stator_od_mm = (self.motor.stator_od_mm * s).clamp(32.0, 125.0);
        self.motor.stator_id_mm = (self.motor.stator_id_mm * s)
            .clamp(16.0, self.motor.stator_od_mm - 8.0);
        self.motor.stator_height_mm = (self.motor.stator_height_mm * s).clamp(6.0, 35.0);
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
        self.clamp_bores_for_gear_roots();
    }

    /// Switch to a clean, guaranteed-valid planetary tooth combination for `target_ratio`
    /// (`5, 6, 7, 8, 9, 10`) while keeping the ring pitch diameter nearly unchanged.
    pub fn set_gear_ratio_step(&mut self, target_ratio: u32) {
        let prev_ring_pd = self.gearbox.module_mm * self.gearbox.ring_teeth.max(1) as f32;
        let (zs, zp, zr, np) = match target_ratio {
            0..=5 => (18, 27, 72, 3),
            6 => (16, 32, 80, 3),
            7 => (18, 45, 108, 3),
            8 => (15, 45, 105, 3),
            9 => (16, 56, 128, 3),
            _ => (15, 60, 135, 3),
        };
        self.gearbox.sun_teeth = zs;
        self.gearbox.planet_teeth = zp;
        self.gearbox.ring_teeth = zr;
        self.gearbox.num_planets = np;
        self.gearbox.auto_sync_ring_teeth = true;
        self.gearbox.module_mm = (prev_ring_pd / zr as f32).clamp(0.45, 2.0);
        self.clamp_bores_for_gear_roots();
    }

    fn clamp_bores_for_gear_roots(&mut self) {
        let m = self.gearbox.module_mm;
        let sun_root = m * self.gearbox.sun_teeth as f32
            - 2.0 * m * (1.25 - self.gearbox.profile_shift_sun);
        let planet_root = m * self.gearbox.planet_teeth as f32
            - 2.0 * m * (1.25 - self.gearbox.profile_shift_planet);
        self.gearbox.sun_bore_mm = self
            .gearbox
            .sun_bore_mm
            .min((sun_root - 2.0).max(3.0))
            .max(3.0);
        self.gearbox.planet_bore_mm = self
            .gearbox
            .planet_bore_mm
            .min((planet_root - 3.0).max(5.0))
            .max(5.0);
    }
}
