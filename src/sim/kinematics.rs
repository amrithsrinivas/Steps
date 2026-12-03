use crate::design::ActuatorDesign;

#[derive(Debug, Clone, PartialEq)]
pub struct PlanetPose {
    pub index: u32,
    pub orbit_angle_rad: f32,
    pub x_mm: f32,
    pub y_mm: f32,
    pub world_spin_rad: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlanetaryPose {
    pub sun_angle_rad: f32,
    pub carrier_angle_rad: f32,
    pub rotor_angle_rad: f32,
    pub planets: Vec<PlanetPose>,
}

/// Solve exact planetary gearset poses given motor input shaft angle `motor_angle_rad` (fixed ring).
pub fn solve_planetary_kinematics(design: &ActuatorDesign, motor_angle_rad: f32) -> PlanetaryPose {
    let g = &design.gearbox;
    let ratio = g.gear_ratio();
    let carrier_angle = motor_angle_rad / ratio;
    let orbit_r = g.carrier_orbit_radius_mm();

    let zr = g.ring_teeth.max(1) as f32;
    let zp = g.planet_teeth.max(1) as f32;
    let n_p = g.num_planets.max(1);

    let mut planets = Vec::with_capacity(n_p as usize);
    for k in 0..n_p {
        let phi_k = std::f32::consts::TAU * (k as f32) / (n_p as f32);
        let orbit_angle = carrier_angle + phi_k;
        // Rolling without slipping on fixed internal ring:
        // world_spin = orbit_angle * (1 - Z_r / Z_p)
        let world_spin = orbit_angle * (1.0 - zr / zp);
        planets.push(PlanetPose {
            index: k,
            orbit_angle_rad: orbit_angle,
            x_mm: orbit_r * orbit_angle.cos(),
            y_mm: orbit_r * orbit_angle.sin(),
            world_spin_rad: world_spin,
        });
    }

    PlanetaryPose {
        sun_angle_rad: motor_angle_rad,
        carrier_angle_rad: carrier_angle,
        rotor_angle_rad: motor_angle_rad,
        planets,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::DesignPreset;

    #[test]
    fn planetary_pitch_velocities_match_at_sun_and_ring() {
        let design = DesignPreset::Qdd36R8.build();
        let dt = 1e-4_f32;
        let omega_m = 25.0_f32;

        let p0 = solve_planetary_kinematics(&design, 0.7);
        let p1 = solve_planetary_kinematics(&design, 0.7 + omega_m * dt);

        let omega_c = (p1.carrier_angle_rad - p0.carrier_angle_rad) / dt;
        let omega_s = (p1.sun_angle_rad - p0.sun_angle_rad) / dt;
        let omega_p_world = (p1.planets[0].world_spin_rad - p0.planets[0].world_spin_rad) / dt;

        let r_s = design.gearbox.sun_pitch_radius_mm();
        let r_p = design.gearbox.planet_pitch_radius_mm();
        let r_r = design.gearbox.ring_pitch_radius_mm();
        let r_c = design.gearbox.carrier_orbit_radius_mm();

        // Ring pitch point velocity (fixed ring => 0): v_center + omega_p_world * r_p == 0
        let v_ring_contact = r_c * omega_c + omega_p_world * r_p;
        assert!(
            v_ring_contact.abs() < 1e-2,
            "Ring contact slip velocity too large: {v_ring_contact}"
        );

        // Sun pitch point velocity: r_s * omega_s == r_c * omega_c - omega_p_world * r_p
        let v_sun = r_s * omega_s;
        let v_planet_at_sun = r_c * omega_c - omega_p_world * r_p;
        assert!(
            (v_sun - v_planet_at_sun).abs() < 1e-2,
            "Sun-planet pitch velocity mismatch: {v_sun} vs {v_planet_at_sun}"
        );
        let _ = r_r;
    }
}
