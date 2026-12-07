//! Parametric actuator schema, material properties, planetary/cycloidal gear geometry,
//! and 3-phase Y-connected FOC/SVPWM motor helpers.
//!
//! ## Locked Electrical & Thermal Convention (3-Phase Y-Connected FOC under Linear SVPWM)
//! - Current ratings (`cont_current_a`, `peak_current_a`) are **amplitude-invariant peak-phase
//!   q-axis currents** $I_q$ ($I_d = 0$ surface-PM control).
//! - Maximum linear SVPWM phase peak voltage is $V_{\text{ph,pk,max}} = V_{\text{bus}} / \sqrt{3}$
//!   (equivalently $V_{\text{LL,pk,max}} = V_{\text{bus}}$).
//! - Motor velocity constant $K_v$ is no-load RPM per DC bus Volt under SVPWM:
//!   $$K_v = \frac{60}{2\pi}\frac{\sqrt{3}}{2 K_t}, \qquad
//!   K_t = \frac{60}{2\pi}\frac{\sqrt{3}}{2 K_v} \;\text{[N}\cdot\text{m/A}_{\text{pk}}\text{]}$$
//! - Peak phase back-EMF constant is $K_e^{\text{ph,pk}} = \frac{2}{3} K_t$ [V_pk/(rad/s)],
//!   preserving exact electromechanical power balance $P = \frac{3}{2} E_{\text{ph,pk}} I_q = K_t I_q \omega_m$.
//! - Phase resistance `phase_resistance_ohm` is stored at **20 °C** ($R_{20}$) and scaled dynamically via
//!   $R_{\text{ph}}(T) = R_{20}\big(1 + 0.00393\,(T - 20)\big)$, with 3-phase copper loss
//!   $P_{\text{cu}}(T) = \frac{3}{2} I_q^2 R_{\text{ph}}(T)$.
//! - Voltage-limited $I_q(\omega_m)$ satisfies the full synchronous-reactance circle:
//!   $$(R_{\text{ph}}(T) I_q + K_e^{\text{ph,pk}}\omega_m)^2 + (p\,\omega_m L_{\text{ph}} I_q)^2 \le (V_{\text{bus}}/\sqrt{3})^2.$$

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

    /// Standard (unshifted) sun pitch radius r_s = 0.5 * m * Z_s (transverse module `module_mm`).
    pub fn sun_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.sun_teeth as f32)
    }

    /// Standard (unshifted) planet pitch radius r_p = 0.5 * m * Z_p.
    pub fn planet_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.planet_teeth as f32)
    }

    /// Standard (unshifted) ring pitch radius r_r = 0.5 * m * Z_r.
    pub fn ring_pitch_radius_mm(&self) -> f32 {
        0.5 * self.module_mm * (self.ring_teeth as f32)
    }

    /// Unshifted reference center distance a_0 = 0.5 * m * (Z_s + Z_p).
    pub fn reference_center_distance_mm(&self) -> f32 {
        self.sun_pitch_radius_mm() + self.planet_pitch_radius_mm()
    }

    /// True working transverse pressure angle `alpha_w` (radians) solved via Newton-Raphson on
    /// `inv(alpha_w) = inv(alpha) + 2*(x_s + x_p)*tan(alpha) / (Z_s + Z_p)`.
    /// Because `ring_profile_shift() = x_s + 2*x_p` and `Z_r = Z_s + 2*Z_p`, we have
    /// `(x_r - x_p) / (Z_r - Z_p) == (x_s + x_p) / (Z_s + Z_p)`, so both sun-planet and
    /// planet-ring meshes share the exact same `alpha_w` and working center distance `a_w`.
    pub fn working_pressure_angle_rad(&self) -> f32 {
        let alpha = self.pressure_angle_deg.clamp(14.5, 30.0).to_radians();
        let x_sum = self.profile_shift_sun + self.profile_shift_planet;
        let z_sum = (self.sun_teeth + self.planet_teeth).max(16) as f32;
        if x_sum.abs() < 1e-6 {
            return alpha;
        }
        let inv_alpha = alpha.tan() - alpha;
        let target_inv = (inv_alpha + 2.0 * x_sum * alpha.tan() / z_sum).max(1e-6);
        let mut aw = alpha.clamp(0.05, 1.25);
        for _ in 0..12 {
            let t = aw.tan();
            let f = (t - aw) - target_inv;
            let df = t * t; // d/da (tan a - a) = sec^2(a) - 1 = tan^2(a)
            if df < 1e-8 {
                break;
            }
            let step = (f / df).clamp(-0.25, 0.25);
            aw = (aw - step).clamp(0.05, 1.25);
            if f.abs() < 1e-7 {
                break;
            }
        }
        aw
    }

    /// True shifted working center distance (carrier orbit radius) a_w = a_0 * cos(alpha) / cos(alpha_w).
    pub fn carrier_orbit_radius_mm(&self) -> f32 {
        let a0 = self.reference_center_distance_mm();
        let alpha = self.pressure_angle_deg.clamp(14.5, 30.0).to_radians();
        let aw = self.working_pressure_angle_rad();
        a0 * (alpha.cos() / aw.cos().max(0.25))
    }

    /// Dimensionless center-distance modification coefficient y = (a_w - a_0) / m.
    pub fn center_distance_shift_coeff(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        (self.carrier_orbit_radius_mm() - self.reference_center_distance_mm()) / m
    }

    /// Standard ISO 21771 / DIN 3960 tip-shortening coefficient k = (x_s + x_p) - y >= 0
    /// so external sun-planet meshes maintain nominal `0.25 * m` tip-root radial clearance.
    pub fn tip_shortening_coeff(&self) -> f32 {
        let x_sum = self.profile_shift_sun + self.profile_shift_planet;
        (x_sum - self.center_distance_shift_coeff()).max(0.0)
    }

    /// Working pitch radii `(r_ws, r_wp, r_wr)` at the true shifted center distance `a_w`.
    pub fn working_pitch_radii_mm(&self) -> (f32, f32, f32) {
        let alpha = self.pressure_angle_deg.clamp(14.5, 30.0).to_radians();
        let aw = self.working_pressure_angle_rad();
        let scale = alpha.cos() / aw.cos().max(0.25);
        (
            self.sun_pitch_radius_mm() * scale,
            self.planet_pitch_radius_mm() * scale,
            self.ring_pitch_radius_mm() * scale,
        )
    }

    /// Effective profile shift on internal ring gear `x_r = x_s + 2*x_p`, matching the working
    /// center distance `a_w` identically across both sun-planet and planet-ring meshes.
    pub fn ring_profile_shift(&self) -> f32 {
        self.profile_shift_sun + 2.0 * self.profile_shift_planet
    }

    pub fn sun_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.sun_teeth as f32 - 2.0 * m * (1.25 - self.profile_shift_sun)
    }

    pub fn sun_tip_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.sun_teeth as f32
            + 2.0 * m * (1.0 + self.profile_shift_sun - self.tip_shortening_coeff())
    }

    pub fn planet_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.planet_teeth as f32 - 2.0 * m * (1.25 - self.profile_shift_planet)
    }

    pub fn planet_tip_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.planet_teeth as f32
            + 2.0 * m * (1.0 + self.profile_shift_planet - self.tip_shortening_coeff())
    }

    pub fn ring_root_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        m * self.ring_teeth as f32 + 2.0 * m * (1.25 + self.ring_profile_shift())
    }

    pub fn ring_tip_dia_mm(&self) -> f32 {
        let m = self.module_mm.max(0.1);
        let r_p = self.ring_pitch_radius_mm();
        let r_b = r_p * self.pressure_angle_deg.clamp(14.5, 30.0).to_radians().cos();
        let r_a = (r_p - m * (1.0 - self.ring_profile_shift())).max(r_b + 0.05 * m);
        2.0 * r_a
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

    /// Small radial running clearance (mm) on cycloidal disc output-pin holes so pins roll
    /// smoothly without line-to-line interference.
    pub const OUTPUT_PIN_RADIAL_CLEARANCE_MM: f32 = 0.04;

    /// Disc hole radius required so output pins of diameter `pin_dia_mm` roll cleanly with
    /// eccentricity `e` plus `OUTPUT_PIN_RADIAL_CLEARANCE_MM`.
    pub fn disc_output_hole_radius_for_pin_mm(&self, pin_dia_mm: f32) -> f32 {
        0.5 * pin_dia_mm + self.eccentricity_mm + Self::OUTPUT_PIN_RADIAL_CLEARANCE_MM
    }

    /// Disc hole radius using the nominal `output_pin_dia_mm` field.
    pub fn disc_output_hole_radius_mm(&self) -> f32 {
        self.disc_output_hole_radius_for_pin_mm(self.output_pin_dia_mm)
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
            Self::ToroidalWound {
                radial_build_mm, ..
            } => radial_build_mm.clamp(1.2, 4.5),
            Self::Slotless {
                end_turn_overhang_mm,
                ..
            } => end_turn_overhang_mm.clamp(1.6, 8.0),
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
    /// Copper temperature coefficient of resistivity at 20 °C [K^-1].
    pub const COPPER_TEMP_COEFF_PER_C: f32 = 0.00393;

    /// Reference temperature for `phase_resistance_ohm` [°C].
    pub const RESISTANCE_REF_TEMP_C: f32 = 20.0;

    /// FOC peak-phase q-axis torque constant under linear SVPWM:
    /// `K_t = (60 / (2 * pi * K_v)) * (sqrt(3) / 2)` [Nm / A_pk].
    pub fn kt_nm_per_a(&self) -> f32 {
        (60.0 / std::f32::consts::TAU) * (3.0_f32.sqrt() * 0.5) / self.kv_rpm_per_v.max(1.0)
    }

    /// Convert a peak-phase torque constant `K_t` [Nm/A_pk] to no-load SVPWM velocity constant
    /// `K_v` [RPM / V_bus]: `K_v = (60 / (2 * pi)) * (sqrt(3) / (2 * K_t))`.
    pub fn kv_from_kt(kt_nm_per_a: f32) -> f32 {
        (60.0 / std::f32::consts::TAU) * (3.0_f32.sqrt() * 0.5) / kt_nm_per_a.max(1e-5)
    }

    /// Peak phase back-EMF constant `K_e^(ph,pk) = (2/3) * K_t` [V_pk / (rad/s)].
    /// Matches `E_ph,pk = V_bus / sqrt(3)` at no-load speed `omega_0 = K_v * V_bus * 2*pi/60`.
    pub fn ke_v_per_rad_s(&self) -> f32 {
        (2.0 / 3.0) * self.kt_nm_per_a()
    }

    /// Linear SVPWM phase peak voltage ceiling `V_ph,pk,max = V_bus / sqrt(3)` [V_pk].
    pub fn phase_peak_voltage_max(&self) -> f32 {
        self.bus_voltage_v.max(0.0) / 3.0_f32.sqrt()
    }

    /// Temperature-coupled single-phase resistance `R_ph(T) = R_20 * (1 + alpha_Cu * (T - 20))` [Ohm].
    pub fn phase_resistance_at_temp_c(&self, temp_c: f32) -> f32 {
        let scale = (1.0 + Self::COPPER_TEMP_COEFF_PER_C * (temp_c - Self::RESISTANCE_REF_TEMP_C))
            .max(0.25);
        self.phase_resistance_ohm.max(1e-4) * scale
    }

    /// Line-to-line resistance at 20 °C (`2 * R_ph`, Y-connected) [Ohm].
    pub fn line_resistance_ohm(&self) -> f32 {
        2.0 * self.phase_resistance_ohm
    }

    /// 3-phase Y-connected FOC copper loss `P_cu(T) = 1.5 * I_q^2 * R_ph(T)` [W].
    pub fn copper_loss_w_at_temp(&self, iq_a: f32, temp_c: f32) -> f32 {
        self.total_copper_loss_w_at_temp(iq_a, 0.0, temp_c)
    }

    /// Total 3-phase Y-connected FOC copper loss including any d-axis field-weakening current:
    /// `P_cu(T) = 1.5 * (I_q^2 + I_d^2) * R_ph(T)` [W].
    pub fn total_copper_loss_w_at_temp(&self, iq_a: f32, id_a: f32, temp_c: f32) -> f32 {
        1.5 * (iq_a * iq_a + id_a * id_a) * self.phase_resistance_at_temp_c(temp_c)
    }

    /// Exact SVPWM voltage-circle q-axis current bounds `[i_min, i_max]` at mechanical speed
    /// `motor_omega_rad_s` and winding temperature `temp_c`, solving:
    /// `(R_ph(T) * I_q + K_e^(ph,pk) * omega)^2 + (p * omega * L_ph * I_q)^2 <= (V_bus / sqrt(3))^2`.
    /// When backdriven above no-load speed (`|E| > V_ph,max`), returns a proper regenerative braking
    /// interval (still bounded by passive diode/reactance limits) instead of clamping to 0.
    pub fn voltage_limited_iq_bounds(&self, motor_omega_rad_s: f32, temp_c: f32) -> (f32, f32) {
        let r = self.phase_resistance_at_temp_c(temp_c).max(1e-4);
        let l_h = self.phase_inductance_uh.max(0.0) * 1e-6;
        let x = (self.pole_pairs.max(1) as f32) * motor_omega_rad_s * l_h;
        let e = self.ke_v_per_rad_s() * motor_omega_rad_s;
        let v_max = self.phase_peak_voltage_max();

        let z2 = r * r + x * x;
        let disc4 = z2 * v_max * v_max - (x * e) * (x * e);
        if disc4 >= 0.0 {
            let root = disc4.sqrt();
            let i_min = (-r * e - root) / z2;
            let i_max = (-r * e + root) / z2;
            (i_min, i_max)
        } else {
            let i_center = (-r * e) / z2;
            (i_center, i_center)
        }
    }

    /// Maximum positive motoring `I_q >= 0` achievable within the SVPWM voltage circle at
    /// `motor_omega_rad_s >= 0` and `temp_c`.
    pub fn max_motoring_iq_a(&self, motor_omega_rad_s: f32, temp_c: f32) -> f32 {
        let (_i_min, i_max) = self.voltage_limited_iq_bounds(motor_omega_rad_s.abs(), temp_c);
        i_max.max(0.0)
    }

    /// Clamp a commanded `I_q` against the full 2D `(I_d <= 0, I_q)` SVPWM voltage disk
    /// `(R I_d - X I_q)^2 + (R I_q + X I_d + E)^2 <= V_max^2` and peak stator current circle
    /// `I_d^2 + I_q^2 <= I_peak^2`, while keeping the `I_d = 0` motoring ceiling (`max_motoring_iq_a`).
    /// During braking/overspeed (`I_q * omega < 0`), injects minimal demagnetizing `I_d <= 0` so
    /// synchronous reactance `X` never collapses braking torque. Returns `(iq_actual, id_actual)`.
    pub fn foc_voltage_current_limit(
        &self,
        cmd_iq_a: f32,
        motor_omega_rad_s: f32,
        temp_c: f32,
        i_peak: f32,
    ) -> (f32, f32) {
        let i_pk = i_peak.max(0.5);
        let r = self.phase_resistance_at_temp_c(temp_c).max(1e-4);
        let l_h = self.phase_inductance_uh.max(0.0) * 1e-6;
        let sgn = if motor_omega_rad_s >= 0.0 { 1.0 } else { -1.0 };
        let w = motor_omega_rad_s.abs();
        let x = (self.pole_pairs.max(1) as f32) * w * l_h;
        let e = self.ke_v_per_rad_s() * w;
        let v_max = self.phase_peak_voltage_max();

        let z2 = (r * r + x * x).max(1e-12);
        let rho = v_max / z2.sqrt();
        let d0 = -x * e / z2;
        let q0 = -r * e / z2;
        let q_cmd = cmd_iq_a * sgn;
        let q_max_motor = i_pk.min(self.max_motoring_iq_a(w, temp_c));

        let c_dist = d0.hypot(q0);
        let q_min_brake = if c_dist <= rho {
            let q_v_bot = q0 - rho;
            if q_v_bot.abs() <= i_pk && d0.hypot(q_v_bot) <= i_pk {
                q_v_bot
            } else {
                -i_pk
            }
        } else if c_dist - rho >= i_pk {
            // Voltage and peak current disks are disjoint (extreme overspeed): strongest passive braking.
            let scale = i_pk / c_dist.max(1e-9);
            return (q0 * scale * sgn, d0 * scale);
        } else {
            let mut best_q = 0.0_f32;
            let mut found = false;
            let mut consider = |q_cand: f32| {
                best_q = if found { best_q.min(q_cand) } else { q_cand };
                found = true;
            };

            let q_v_bot = q0 - rho;
            if d0 * d0 + q_v_bot * q_v_bot <= i_pk * i_pk + 1e-6 {
                consider(q_v_bot);
            }
            if d0 * d0 + (-i_pk - q0) * (-i_pk - q0) <= rho * rho + 1e-6 {
                consider(-i_pk);
            }
            let a = (i_pk * i_pk - rho * rho + c_dist * c_dist) / (2.0 * c_dist);
            let h2 = i_pk * i_pk - a * a;
            if h2 >= 0.0 {
                let h = h2.sqrt();
                let xm = a * d0 / c_dist;
                let ym = a * q0 / c_dist;
                for k in [-1.0_f32, 1.0_f32] {
                    let di = xm + k * h * (-q0 / c_dist);
                    let qi = ym + k * h * (d0 / c_dist);
                    if di <= 1e-5 {
                        consider(qi);
                    }
                }
            }
            let disc_d0 = rho * rho - d0 * d0;
            if disc_d0 >= 0.0 {
                let q_d0 = q0 - disc_d0.sqrt();
                if q_d0.abs() <= i_pk + 1e-5 {
                    consider(q_d0);
                }
            }

            if found {
                best_q.clamp(-i_pk, 0.0)
            } else {
                (q0 * (i_pk / c_dist.max(1e-9))).clamp(-i_pk, 0.0)
            }
        };

        let q = q_cmd.clamp(q_min_brake, q_max_motor);
        let span2 = (rho * rho - (q - q0) * (q - q0)).max(0.0);
        let d_needed = (d0 + span2.sqrt()).min(0.0);
        let max_d_mag = (i_pk * i_pk - q * q).max(0.0).sqrt();
        let d = d_needed.max(-max_d_mag);
        (q * sgn, d)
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
    /// Hybrid carbon-nylon matrix: SLS/MJF printed polymer housings with CNC/Wire-EDM metal gears, carrier, and rotor bell.
    pub fn hybrid_carbon_nylon() -> Self {
        Self {
            ring_housing: PartFabMethod::Print3D,
            ring_insert: PartFabMethod::WireEdm,
            planet_carrier: PartFabMethod::CncMillTurn,
            sun_or_cam: PartFabMethod::WireEdm,
            planet_or_disc: PartFabMethod::WireEdm,
            rotor_bell: PartFabMethod::CncMillTurn,
            rear_endbell: PartFabMethod::Print3D,
        }
    }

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
    /// Resolve effective cycloidal `(cam_bearing_od_mm, cam_journal_dia_mm, output_pin_dia_mm)`
    /// consistently across CAD builders, validation, STEP assembly, and tolerance CSVs, honoring
    /// `EngineeringMode::CotsSnapped` vs `CustomUnconstrained`.
    pub fn resolved_cycloidal_fit(
        &self,
        c: &CycloidalGearboxParams,
        cots: &super::cots::ResolvedCotsBom,
    ) -> (f32, f32, f32) {
        if self.manufacturing.engineering_mode == EngineeringMode::CotsSnapped {
            (
                cots.planet_or_cam_bearing.od_mm,
                cots.planet_or_cam_bearing.bore_mm,
                cots.planet_or_output_pin.diameter_mm,
            )
        } else {
            let cam_od = c.cam_bearing_od_mm.max(6.0);
            let cam_bore = cots
                .planet_or_cam_bearing
                .bore_mm
                .min((cam_od - 2.4).max(c.input_bore_mm + 2.0))
                .max(c.input_bore_mm + 1.8);
            (cam_od, cam_bore, c.output_pin_dia_mm.max(1.5))
        }
    }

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
            self.housing
                .endbell_od_mm
                .clamp(housing_od_mm * 0.85, 210.0)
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
                self.manufacturing.part_processes = Some(PartProcessMatrix::hybrid_carbon_nylon());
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

    /// Effective rotor bell outer diameter (mm) accommodating stator OD, airgap,
    /// stocked N52SH block (or arc) magnet thickness, and steel back-iron sleeve.
    pub fn effective_rotor_bell_od_mm(&self) -> f32 {
        let m = &self.motor;
        let mag_t = if self.manufacturing.use_standard_block_magnets
            && !self.manufacturing.motor_source.is_frameless_kit()
        {
            let pole_count = (m.pole_pairs.clamp(6, 24) * 2) as usize;
            let mag_ir =
                (0.5 * m.stator_od_mm + super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM).max(4.0);
            let pole_pitch_mm = std::f32::consts::TAU * mag_ir / pole_count as f32;
            let rad_span = (0.5 * (m.stator_od_mm - m.stator_id_mm)).max(4.0);
            let target_mag_t = (rad_span * 0.16).clamp(1.5, 3.0);
            super::cots::nearest_n52sh_block_magnet(
                m.stator_height_mm,
                pole_pitch_mm,
                target_mag_t,
            )
            .thickness_mm
        } else {
            2.2
        };
        let bi_t = self
            .manufacturing
            .rotor_back_iron_thickness_mm
            .clamp(1.5, 3.2);
        let diametral_add =
            (2.0 * (super::cots::BEARINGS_MAGNET_GAP_DEFAULT_MM + mag_t + 0.12 + bi_t)).max(10.0);
        m.stator_od_mm + diametral_add
    }

    /// Switch the gearbox class (`Planetary` <-> `Cycloidal`) while keeping envelope & ratio coherent.
    pub fn set_gearbox_kind(&mut self, kind: GearboxKind) {
        if self.gearbox.kind() == kind {
            return;
        }
        let rotor_bell_od = self.effective_rotor_bell_od_mm();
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
            StatorKind::SlottedConcentrated
                | StatorKind::DistributedWound
                | StatorKind::ToroidalWound
        ) && !self.motor.slot_count.is_multiple_of(3)
        {
            self.motor.slot_count = ((self.motor.slot_count / 3).max(4)) * 3;
        }
        self.motor.stator_topology = StatorTopology::default_for_kind(kind, &self.motor);
    }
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
        assert!(
            validate_design(&d).is_clean(),
            "{:?}",
            validate_design(&d).issues
        );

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
        assert!(
            rep.is_clean(),
            "cycloidal+toroidal auto-fix failed: {:?}",
            rep.issues
        );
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

    #[test]
    fn multi_choice_autofix_and_deterministic_split() {
        use super::super::autofix::FixActionId;
        use super::super::validate::IssueKind;
        use super::{FabricationProcess, GearboxSpec};

        // 1. Cycloid DIN 5402 roller exceeds 6.4mm stack: both choices work cleanly
        let mut cyc = DesignPreset::Qdd36C15.build();
        if let GearboxSpec::Cycloidal(ref mut c) = cyc.gearbox {
            c.disc_thickness_mm = 2.8;
            c.roller_radius_mm = 2.0; // DIN 5402 Ø4.0 shortest = 7.8 mm > 6.4 mm stack
        }
        let rep = validate_design(&cyc);
        let roller_issue = rep
            .issues
            .iter()
            .find(|i| i.kind == IssueKind::CycloidRollerExceedsStackWidth)
            .expect("expected roller stack width warning");
        let opts = cyc.fix_options_for_issue(roller_issue);
        assert_eq!(opts.len(), 2);

        let mut opt_a = cyc.clone();
        opt_a.apply_fix_action(FixActionId::CycloidThickenDiscsForRoller);
        assert!(
            validate_design(&opt_a)
                .issues
                .iter()
                .all(|i| i.kind != IssueKind::CycloidRollerExceedsStackWidth)
        );

        let mut opt_b = cyc.clone();
        opt_b.apply_fix_action(FixActionId::CycloidDownsizeRollerForStack);
        assert!(
            validate_design(&opt_b)
                .issues
                .iter()
                .all(|i| i.kind != IssueKind::CycloidRollerExceedsStackWidth)
        );

        // 2. Deterministic-only vs Use-Defaults split preserves user trade-offs & fab process
        let mut mixed = DesignPreset::Qdd36R8.build();
        mixed.apply_fabrication_process(FabricationProcess::FdmPolymer);
        if let GearboxSpec::Planetary(ref mut g) = mixed.gearbox {
            g.module_mm = 0.50; // Multi-choice FineModuleForFdm
            g.ring_teeth += 2; // Deterministic PlanetaryCenterDistanceMismatch
        }
        let rep_mixed = validate_design(&mixed);
        assert!(mixed.has_deterministic_issues(&rep_mixed));
        mixed.auto_fix_deterministic();
        let after_det = validate_design(&mixed);
        assert!(
            after_det
                .issues
                .iter()
                .all(|i| i.kind != IssueKind::PlanetaryCenterDistanceMismatch),
            "Deterministic issue should clear"
        );
        assert!(
            after_det
                .issues
                .iter()
                .any(|i| i.kind == IssueKind::FineModuleForFdm),
            "Ambiguous FDM module warning must remain for user choice"
        );

        mixed.snap_gearbox_to_valid();
        let after_def = validate_design(&mixed);
        assert!(after_def.is_clean(), "Left issues: {:?}", after_def.issues);
        assert_eq!(
            mixed.manufacturing.fabrication_process,
            FabricationProcess::FdmPolymer,
            "Default auto-fix must preserve user FabricationProcess"
        );

        // 3. Previously unhandled high copper fill clears cleanly
        let mut cu = DesignPreset::Qdd36R8.build();
        cu.motor.stator_topology = super::StatorTopology::SlottedConcentrated {
            slot_fill_factor: 0.65,
        };
        cu.motor.turns_per_coil = 220;
        assert!(
            validate_design(&cu)
                .issues
                .iter()
                .any(|i| i.kind == IssueKind::CopperSlotFillExceeded)
        );
        cu.apply_fix_action(FixActionId::MotorSyncWindingFill);
        assert!(
            validate_design(&cu)
                .issues
                .iter()
                .all(|i| i.kind != IssueKind::CopperSlotFillExceeded)
        );
    }
}
