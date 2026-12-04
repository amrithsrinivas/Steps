use crate::design::{ActuatorDesign, GearboxSpec};

#[derive(Debug, Clone, PartialEq)]
pub struct OrbitingElementPose {
    pub index: u32,
    pub orbit_angle_rad: f32,
    pub x_mm: f32,
    pub y_mm: f32,
    pub world_spin_rad: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AssemblyPose {
    pub input_angle_rad: f32,
    pub output_angle_rad: f32,
    pub rotor_angle_rad: f32,
    pub orbiting_elements: Vec<OrbitingElementPose>,
}

/// Convert a desired actuator output shaft angle into the corresponding signed motor/input shaft angle.
pub fn motor_angle_for_output_angle(design: &ActuatorDesign, output_angle_rad: f32) -> f32 {
    match &design.gearbox {
        GearboxSpec::Planetary(g) => output_angle_rad * g.gear_ratio(),
        GearboxSpec::Cycloidal(c) => output_angle_rad / c.signed_transmission_ratio(),
    }
}

/// Solve exact kinematic poses for all moving subcomponents given motor input shaft angle `motor_angle_rad`.
pub fn solve_assembly_kinematics(design: &ActuatorDesign, motor_angle_rad: f32) -> AssemblyPose {
    match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let ratio = g.gear_ratio();
            let carrier_angle = motor_angle_rad / ratio;
            let orbit_r = g.carrier_orbit_radius_mm();

            let zr = g.ring_teeth.max(1) as f32;
            let zp = g.planet_teeth.max(1) as f32;
            let n_p = g.num_planets.max(1);

            let mut orbiting_elements = Vec::with_capacity(n_p as usize);
            for k in 0..n_p {
                let phi_k = std::f32::consts::TAU * (k as f32) / (n_p as f32);
                let orbit_angle = carrier_angle + phi_k;
                // Rolling without slipping on fixed internal ring:
                // world_spin = orbit_angle * (1 - Z_r / Z_p)
                let world_spin = orbit_angle * (1.0 - zr / zp);
                orbiting_elements.push(OrbitingElementPose {
                    index: k,
                    orbit_angle_rad: orbit_angle,
                    x_mm: orbit_r * orbit_angle.cos(),
                    y_mm: orbit_r * orbit_angle.sin(),
                    world_spin_rad: world_spin,
                });
            }

            AssemblyPose {
                input_angle_rad: motor_angle_rad,
                output_angle_rad: carrier_angle,
                rotor_angle_rad: motor_angle_rad,
                orbiting_elements,
            }
        }
        GearboxSpec::Cycloidal(c) => {
            let output_angle = motor_angle_rad * c.signed_transmission_ratio();
            let n_discs = c.disc_count.clamp(1, 2);
            let e = c.eccentricity_mm;

            let mut orbiting_elements = Vec::with_capacity(n_discs as usize);
            for k in 0..n_discs {
                // Disc 0 sits at eccentric angle `motor_angle_rad`, Disc 1 (balanced) at `+ PI`.
                // Each disc mesh already incorporates its own eccentric phase so world rotation
                // matches the output pin flange identically (`world_spin_rad = output_angle`).
                let ecc_ang = motor_angle_rad + (k as f32) * std::f32::consts::PI;
                orbiting_elements.push(OrbitingElementPose {
                    index: k,
                    orbit_angle_rad: ecc_ang,
                    x_mm: e * ecc_ang.cos(),
                    y_mm: e * ecc_ang.sin(),
                    world_spin_rad: output_angle,
                });
            }

            AssemblyPose {
                input_angle_rad: motor_angle_rad,
                output_angle_rad: output_angle,
                rotor_angle_rad: motor_angle_rad,
                orbiting_elements,
            }
        }
    }
}

/// Interpolate an assembly pose during a smooth reset transition back to zero angle,
/// keeping all planetary/cycloidal orbit math centralized in `sim::kinematics`.
#[allow(clippy::too_many_arguments)]
pub fn sample_reset_pose(
    design: &ActuatorDesign,
    remain: f32,
    exact_kinematic: bool,
    start_output_angle_rad: f32,
    start_input_wrapped: f32,
    start_output_wrapped: f32,
    start_rotor_wrapped: f32,
    start_element_spin_deltas: &[f32],
) -> AssemblyPose {
    if exact_kinematic {
        let out_ang = start_output_angle_rad * remain;
        solve_assembly_kinematics(design, motor_angle_for_output_angle(design, out_ang))
    } else {
        let mut pose = solve_assembly_kinematics(design, 0.0);
        let output_angle = start_output_wrapped * remain;
        let input_angle = start_input_wrapped * remain;
        match &design.gearbox {
            GearboxSpec::Planetary(g) => {
                let orbit_r = g.carrier_orbit_radius_mm();
                let n_p = g.num_planets.max(1);
                for (k, elem) in pose.orbiting_elements.iter_mut().enumerate() {
                    let phi_k = std::f32::consts::TAU * (k as f32) / (n_p as f32);
                    let orbit_angle = output_angle + phi_k;
                    elem.orbit_angle_rad = orbit_angle;
                    elem.x_mm = orbit_r * orbit_angle.cos();
                    elem.y_mm = orbit_r * orbit_angle.sin();
                    if let Some(&delta) = start_element_spin_deltas.get(k) {
                        elem.world_spin_rad += delta * remain;
                    }
                }
            }
            GearboxSpec::Cycloidal(c) => {
                let e = c.eccentricity_mm;
                for (k, elem) in pose.orbiting_elements.iter_mut().enumerate() {
                    let ecc_ang = input_angle + (k as f32) * std::f32::consts::PI;
                    elem.orbit_angle_rad = ecc_ang;
                    elem.x_mm = e * ecc_ang.cos();
                    elem.y_mm = e * ecc_ang.sin();
                    if let Some(&delta) = start_element_spin_deltas.get(k) {
                        elem.world_spin_rad += delta * remain;
                    }
                }
            }
        }
        pose.input_angle_rad = input_angle;
        pose.output_angle_rad = output_angle;
        pose.rotor_angle_rad = start_rotor_wrapped * remain;
        pose
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{DesignPreset, GearboxSpec};

    #[test]
    fn planetary_pitch_velocities_match_at_sun_and_ring() {
        let design = DesignPreset::Qdd36R8.build();
        let dt = 1e-4_f32;
        let omega_m = 25.0_f32;

        let p0 = solve_assembly_kinematics(&design, 0.7);
        let p1 = solve_assembly_kinematics(&design, 0.7 + omega_m * dt);

        let omega_c = (p1.output_angle_rad - p0.output_angle_rad) / dt;
        let omega_s = (p1.input_angle_rad - p0.input_angle_rad) / dt;
        let omega_p_world =
            (p1.orbiting_elements[0].world_spin_rad - p0.orbiting_elements[0].world_spin_rad) / dt;

        let GearboxSpec::Planetary(g) = &design.gearbox else {
            panic!("expected planetary preset");
        };
        let (r_ws, r_wp, _r_wr) = g.working_pitch_radii_mm();
        let r_c = g.carrier_orbit_radius_mm();

        // Ring pitch point velocity (fixed ring => 0): v_center + omega_p_world * r_wp == 0
        let v_ring_contact = r_c * omega_c + omega_p_world * r_wp;
        assert!(
            v_ring_contact.abs() < 1e-2,
            "Ring contact slip velocity too large: {v_ring_contact}"
        );

        // Sun pitch point velocity: r_ws * omega_s == r_c * omega_c - omega_p_world * r_wp
        let v_sun = r_ws * omega_s;
        let v_planet_at_sun = r_c * omega_c - omega_p_world * r_wp;
        assert!(
            (v_sun - v_planet_at_sun).abs() < 1e-2,
            "Sun-planet pitch velocity mismatch: {v_sun} vs {v_planet_at_sun}"
        );
    }

    #[test]
    fn cycloidal_discs_never_penetrate_ring_pins_across_full_cycle() {
        let design = DesignPreset::Qdd36C15.build();
        let GearboxSpec::Cycloidal(c) = &design.gearbox else {
            panic!("expected cycloidal preset");
        };
        let n = c.num_lobes as f32;
        let n_pins = c.pin_count as usize;

        for step in 0..24 {
            let theta_in = std::f32::consts::TAU * (step as f32) / 24.0;
            let pose = solve_assembly_kinematics(&design, theta_in);
            assert_eq!(pose.orbiting_elements.len(), 2);

            for (disc_idx, elem) in pose.orbiting_elements.iter().enumerate() {
                let sign = if disc_idx % 2 == 0 { -1.0_f32 } else { 1.0_f32 };
                // Check every fixed outer pin transformed into disc's local frame matches the epitrochoid center locus
                for pin_j in 0..n_pins {
                    let alpha = std::f32::consts::TAU * (pin_j as f32) / (n_pins as f32);
                    let px = c.pin_circle_radius_mm * alpha.cos();
                    let py = c.pin_circle_radius_mm * alpha.sin();

                    let dx = px - elem.x_mm;
                    let dy = py - elem.y_mm;
                    let (sw, cw) = (-elem.world_spin_rad).sin_cos();
                    let lx = dx * cw - dy * sw;
                    let ly = dx * sw + dy * cw;

                    let u = alpha - elem.world_spin_rad;
                    let ex = c.pin_circle_radius_mm * u.cos()
                        + sign * c.eccentricity_mm * ((n + 1.0) * u).cos();
                    let ey = c.pin_circle_radius_mm * u.sin()
                        + sign * c.eccentricity_mm * ((n + 1.0) * u).sin();

                    assert!(
                        ((lx - ex).hypot(ly - ey)) < 1e-3,
                        "Pin {pin_j} on disc {disc_idx} mismatched epitrochoid locus at step {step}"
                    );
                }
            }
        }
    }
}
