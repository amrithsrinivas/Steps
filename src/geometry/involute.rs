use glam::Vec2;

/// Parameters for generating a 2D involute gear contour.
#[derive(Debug, Clone, Copy)]
pub struct InvoluteGearSpec {
    pub module_mm: f32,
    pub teeth: u32,
    pub pressure_angle_deg: f32,
    pub profile_shift: f32,
    pub backlash_mm: f32,
    pub phase_offset_rad: f32,
    pub flank_samples: usize,
}

#[inline]
fn inv(phi: f32) -> f32 {
    phi.tan() - phi
}

/// Generate a closed, strictly CCW 2D contour for an external involute gear.
/// At `phase_offset_rad = 0.0`, tooth 0 is centered on the +X axis (angle 0).
pub fn external_gear_profile(spec: InvoluteGearSpec) -> Vec<Vec2> {
    let z = spec.teeth.max(6) as f32;
    let m = spec.module_mm.max(0.1);
    let alpha = spec.pressure_angle_deg.to_radians();
    let samples = spec.flank_samples.max(3);

    let r_p = 0.5 * m * z;
    let r_b = r_p * alpha.cos();
    let r_a = r_p + m * (1.0 + spec.profile_shift);
    let r_f = (r_p - m * (1.25 - spec.profile_shift)).max(m * 0.5);

    let psi_p = std::f32::consts::FRAC_PI_2 / z
        + (2.0 * spec.profile_shift * alpha.tan()) / z
        - spec.backlash_mm / (2.0 * r_p);
    let psi_b = psi_p + inv(alpha);

    let r_inv_start = r_b.max(r_f);
    let phi_start = (r_b / r_inv_start).clamp(-1.0, 1.0).acos();
    let theta_start = (psi_b - inv(phi_start)).min(std::f32::consts::PI / z - 0.002);

    let phi_tip = (r_b / r_a).clamp(-1.0, 1.0).acos();
    let theta_tip = (psi_b - inv(phi_tip)).max(0.002);

    // Precompute single-flank samples from r_inv_start -> r_a
    let mut flank_r_theta = Vec::with_capacity(samples + 1);
    for i in 0..=samples {
        let t = i as f32 / samples as f32;
        let r = r_inv_start + (r_a - r_inv_start) * t;
        let phi = (r_b / r).clamp(-1.0, 1.0).acos();
        let theta = (psi_b - inv(phi)).clamp(theta_tip, theta_start);
        flank_r_theta.push((r, theta));
    }

    let root_half = (theta_start + 0.08 * std::f32::consts::PI / z)
        .min(std::f32::consts::PI / z - 0.002);

    let mut pts = Vec::with_capacity(spec.teeth as usize * (2 * samples + 6));
    let pitch_ang = std::f32::consts::TAU / z;

    for k in 0..spec.teeth {
        let center = spec.phase_offset_rad + k as f32 * pitch_ang;

        // Left root fillet
        if r_f < r_b {
            let a_root = center - root_half;
            pts.push(Vec2::new(r_f * a_root.cos(), r_f * a_root.sin()));
        }

        // Left involute flank (rising from root/base to tip => strictly CCW)
        for &(r, th) in &flank_r_theta {
            let a = center - th;
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }

        // Tip midpoint
        pts.push(Vec2::new(r_a * center.cos(), r_a * center.sin()));

        // Right involute flank (descending from tip to root/base => strictly CCW)
        for &(r, th) in flank_r_theta.iter().rev() {
            let a = center + th;
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }

        // Right root fillet
        if r_f < r_b {
            let a_root = center + root_half;
            pts.push(Vec2::new(r_f * a_root.cos(), r_f * a_root.sin()));
        }

        // Root valley midpoint between tooth k and k+1
        let valley = center + 0.5 * pitch_ang;
        pts.push(Vec2::new(r_f * valley.cos(), r_f * valley.sin()));
    }

    pts
}

/// Generate a closed, strictly CCW 2D contour for an internal ring gear tooth boundary.
/// At `phase_offset_rad = 0.0`, tooth space 0 is centered on the +X axis (angle 0).
pub fn internal_ring_profile(spec: InvoluteGearSpec) -> Vec<Vec2> {
    let z = spec.teeth.max(12) as f32;
    let m = spec.module_mm.max(0.1);
    let alpha = spec.pressure_angle_deg.to_radians();
    let samples = spec.flank_samples.max(3);

    let r_p = 0.5 * m * z;
    let r_b = r_p * alpha.cos();
    let r_a = (r_p - m * (1.0 - spec.profile_shift)).max(r_b + 0.05 * m);
    let r_f = r_p + m * (1.25 + spec.profile_shift);

    let psi_space = std::f32::consts::FRAC_PI_2 / z
        + (2.0 * spec.profile_shift * alpha.tan()) / z
        + spec.backlash_mm / (2.0 * r_p);
    let inv_alpha = inv(alpha);

    let space_half_angle = |r: f32| -> f32 {
        let phi = (r_b / r).clamp(-1.0, 1.0).acos();
        (psi_space + inv_alpha - inv(phi)).clamp(0.002, std::f32::consts::PI / z - 0.002)
    };

    // Samples from r_f down to r_a (increasing half-space angle => strictly CCW on right space flank)
    let mut flank_down = Vec::with_capacity(samples + 1);
    for i in 0..=samples {
        let t = i as f32 / samples as f32;
        let r = r_f + (r_a - r_f) * t;
        flank_down.push((r, space_half_angle(r)));
    }

    let pitch_ang = std::f32::consts::TAU / z;
    let mut pts = Vec::with_capacity(spec.teeth as usize * (2 * samples + 4));

    for k in 0..spec.teeth {
        let space_center = spec.phase_offset_rad + k as f32 * pitch_ang;
        let next_space_center = spec.phase_offset_rad + (k + 1) as f32 * pitch_ang;

        // Space valley midpoint
        pts.push(Vec2::new(
            r_f * space_center.cos(),
            r_f * space_center.sin(),
        ));

        // Right flank of space k (r_f -> r_a, strictly CCW)
        for &(r, th) in &flank_down {
            let a = space_center + th;
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }

        // Inward tooth tip midpoint between space k and k+1
        let tooth_center = space_center + 0.5 * pitch_ang;
        pts.push(Vec2::new(
            r_a * tooth_center.cos(),
            r_a * tooth_center.sin(),
        ));

        // Left flank of space k+1 (r_a -> r_f, strictly CCW)
        for &(r, th) in flank_down.iter().rev() {
            let a = next_space_center - th;
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }
    }

    pts
}

/// Phase offset for the sun gear at theta = 0 so it meshes cleanly with planet 0 at +X.
/// Ring always has a space at angle 0, planet 0 has a tooth at local angle 0:
/// - If `planet_teeth` is odd, planet 0 has a valley at local PI -> sun needs a tooth at 0 (offset = 0).
/// - If `planet_teeth` is even, planet 0 has a tooth at local PI -> sun needs a valley at 0 (offset = PI / Z_s).
pub fn sun_initial_phase_rad(sun_teeth: u32, planet_teeth: u32) -> f32 {
    if planet_teeth.is_multiple_of(2) {
        std::f32::consts::PI / sun_teeth.max(1) as f32
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_strictly_ccw(pts: &[Vec2], label: &str) {
        assert!(pts.len() >= 12, "{label} has too few points");
        let mut area = 0.0_f64;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            area += (a.x as f64) * (b.y as f64) - (b.x as f64) * (a.y as f64);
        }
        assert!(area > 0.0, "{label} must have positive CCW area, got {area}");

        // Verify consecutive rays advance forward around origin
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            let cross = a.x * b.y - a.y * b.x;
            assert!(
                cross >= -1e-4,
                "{label} vertex {i} -> {} moved backwards (cross={cross})",
                (i + 1) % pts.len()
            );
        }
    }

    #[test]
    fn external_and_internal_profiles_are_ccw_and_non_self_intersecting() {
        let sun = external_gear_profile(InvoluteGearSpec {
            module_mm: 0.8,
            teeth: 15,
            pressure_angle_deg: 20.0,
            profile_shift: 0.2,
            backlash_mm: 0.06,
            phase_offset_rad: 0.0,
            flank_samples: 5,
        });
        assert_strictly_ccw(&sun, "sun_15t");

        let planet = external_gear_profile(InvoluteGearSpec {
            module_mm: 0.8,
            teeth: 45,
            pressure_angle_deg: 20.0,
            profile_shift: 0.0,
            backlash_mm: 0.06,
            phase_offset_rad: 0.0,
            flank_samples: 5,
        });
        assert_strictly_ccw(&planet, "planet_45t");

        let ring = internal_ring_profile(InvoluteGearSpec {
            module_mm: 0.8,
            teeth: 105,
            pressure_angle_deg: 20.0,
            profile_shift: 0.2,
            backlash_mm: 0.06,
            phase_offset_rad: 0.0,
            flank_samples: 4,
        });
        assert_strictly_ccw(&ring, "ring_105t");
    }
}
