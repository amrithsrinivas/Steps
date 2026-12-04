//! 2D involute spur/helical transverse gear profile generation.
//!
//! `module_mm` and `pressure_angle_deg` are specified in the **transverse plane** ($m_t$, $\alpha_t$);
//! for helical gears with helix angle $\beta$, the normal module is $m_n = m_t \cos\beta$ and
//! normal pressure angle satisfies $\tan\alpha_n = \tan\alpha_t \cos\beta$.
//! When planetary gears carry positive profile shifts ($x_s + x_p > 0$) at working center distance
//! $a_w = a_0 \cos\alpha / \cos\alpha_w$, pass `tip_shortening = g.tip_shortening_coeff()` on external
//! gears so tip radii shorten by $k \cdot m_t$ and maintain nominal $0.25\,m_t$ radial clearance.

use glam::Vec2;

/// Parameters for generating a 2D involute gear contour in the transverse plane.
#[derive(Debug, Clone, Copy)]
pub struct InvoluteGearSpec {
    /// Transverse module `m_t` in millimeters (`m_n = m_t * cos(beta)` for helical gears).
    pub module_mm: f32,
    pub teeth: u32,
    /// Transverse pressure angle `alpha_t` in degrees.
    pub pressure_angle_deg: f32,
    pub profile_shift: f32,
    /// ISO 21771 / DIN 3960 tip-shortening coefficient `k >= 0` (`r_a = r_p + m*(1 + x - k)`).
    pub tip_shortening: f32,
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
    let r_a =
        (r_p + m * (1.0 + spec.profile_shift - spec.tip_shortening.max(0.0))).max(r_p + 0.1 * m);
    let r_f = (r_p - m * (1.25 - spec.profile_shift)).max(m * 0.5);

    let psi_p = std::f32::consts::FRAC_PI_2 / z + (2.0 * spec.profile_shift * alpha.tan()) / z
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

    let root_half =
        (theta_start + 0.08 * std::f32::consts::PI / z).min(std::f32::consts::PI / z - 0.002);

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
        assert!(
            area > 0.0,
            "{label} must have positive CCW area, got {area}"
        );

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
            tip_shortening: 0.01,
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
            tip_shortening: 0.01,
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
            tip_shortening: 0.0,
            backlash_mm: 0.06,
            phase_offset_rad: 0.0,
            flank_samples: 4,
        });
        assert_strictly_ccw(&ring, "ring_105t");
    }

    fn point_in_polygon(pt: Vec2, poly: &[Vec2]) -> bool {
        let mut inside = false;
        let n = poly.len();
        let mut j = n - 1;
        for i in 0..n {
            let pi = poly[i];
            let pj = poly[j];
            let intersects = ((pi.y > pt.y) != (pj.y > pt.y))
                && (pt.x < (pj.x - pi.x) * (pt.y - pi.y) / (pj.y - pi.y + 1e-12) + pi.x);
            if intersects {
                inside = !inside;
            }
            j = i;
        }
        inside
    }

    #[test]
    fn shifted_planetary_meshes_have_zero_flank_interpenetration_across_full_cycle() {
        use crate::design::{
            DesignPreset, GearboxSpec, TargetRequirements, synthesize_from_requirements,
        };
        use crate::sim::solve_assembly_kinematics;

        let mut designs = vec![
            DesignPreset::Qdd36R8.build(),
            DesignPreset::Qdd48R9.build(),
            DesignPreset::Qdd24R6.build(),
            synthesize_from_requirements(&TargetRequirements::default()),
        ];
        // Also test a helical shifted planetary variant (helix = 15 deg)
        let mut hel = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = hel.gearbox {
            g.helix_angle_deg = 15.0;
        }
        designs.push(hel);

        for design in &designs {
            let GearboxSpec::Planetary(g) = &design.gearbox else {
                continue;
            };
            let tip_k = g.tip_shortening_coeff();
            let sun_pts = external_gear_profile(InvoluteGearSpec {
                module_mm: g.module_mm,
                teeth: g.sun_teeth,
                pressure_angle_deg: g.pressure_angle_deg,
                profile_shift: g.profile_shift_sun,
                tip_shortening: tip_k,
                backlash_mm: g.backlash_mm,
                phase_offset_rad: sun_initial_phase_rad(g.sun_teeth, g.planet_teeth),
                flank_samples: 6,
            });
            let planet_pts = external_gear_profile(InvoluteGearSpec {
                module_mm: g.module_mm,
                teeth: g.planet_teeth,
                pressure_angle_deg: g.pressure_angle_deg,
                profile_shift: g.profile_shift_planet,
                tip_shortening: tip_k,
                backlash_mm: g.backlash_mm,
                phase_offset_rad: 0.0,
                flank_samples: 6,
            });
            let ring_pts = internal_ring_profile(InvoluteGearSpec {
                module_mm: g.module_mm,
                teeth: g.ring_teeth,
                pressure_angle_deg: g.pressure_angle_deg,
                profile_shift: g.ring_profile_shift(),
                tip_shortening: 0.0,
                backlash_mm: g.backlash_mm,
                phase_offset_rad: 0.0,
                flank_samples: 5,
            });

            let rot = |p: Vec2, ang: f32| -> Vec2 {
                let (s, c) = ang.sin_cos();
                Vec2::new(p.x * c - p.y * s, p.x * s + p.y * c)
            };

            let helix_tan = g.helix_angle_deg.clamp(0.0, 30.0).to_radians().tan();
            let sun_twist = (g.face_width_mm * helix_tan) / g.sun_pitch_radius_mm().max(0.1);
            let planet_twist = -(g.face_width_mm * helix_tan) / g.planet_pitch_radius_mm().max(0.1);
            let ring_twist = -(g.face_width_mm * helix_tan) / g.ring_pitch_radius_mm().max(0.1);
            let axial_fracs: &[f32] = if g.helix_angle_deg.abs() > 0.1 {
                &[0.0, 0.5, 1.0]
            } else {
                &[0.0]
            };

            // Sample 18 angles across a full revolution of the input shaft and axial helical slices
            for &z_frac in axial_fracs {
                let sun_dz = sun_twist * z_frac;
                let planet_dz = planet_twist * z_frac;
                let ring_dz = ring_twist * z_frac;
                for step in 0..18 {
                    let theta_in = std::f32::consts::TAU * (step as f32) / 18.0;
                    let pose = solve_assembly_kinematics(design, theta_in);
                    let p0 = &pose.orbiting_elements[0];
                    let p_center = Vec2::new(p0.x_mm, p0.y_mm);

                    // 1. Transform planet 0 vertices into sun's local frame -> none may enter sun solid,
                    //    and none may penetrate the internal ring solid (ring_pts encloses the void).
                    for &pv in &planet_pts {
                        let world_p = p_center + rot(pv, p0.world_spin_rad + planet_dz);
                        let in_sun = rot(world_p, -(pose.input_angle_rad + sun_dz));
                        if in_sun.length() <= 0.5 * g.sun_tip_dia_mm() + 0.05 {
                            assert!(
                                !point_in_polygon(in_sun, &sun_pts),
                                "{}: planet vertex penetrated sun gear at step {step} z_frac={z_frac} (x_s={:.2}, a_w={:.3})",
                                design.name,
                                g.profile_shift_sun,
                                g.carrier_orbit_radius_mm()
                            );
                        }
                        let in_ring = rot(world_p, -ring_dz);
                        if in_ring.length() >= 0.5 * g.ring_tip_dia_mm() - 0.05 {
                            assert!(
                                point_in_polygon(in_ring, &ring_pts),
                                "{}: planet vertex penetrated internal ring gear at step {step} z_frac={z_frac}",
                                design.name
                            );
                        }
                    }

                    // 2. Transform sun vertices into planet 0's local frame -> none may enter planet solid
                    for &sv in &sun_pts {
                        let world_s = rot(sv, pose.input_angle_rad + sun_dz);
                        let in_planet = rot(world_s - p_center, -(p0.world_spin_rad + planet_dz));
                        if in_planet.length() <= 0.5 * g.planet_tip_dia_mm() + 0.05 {
                            assert!(
                                !point_in_polygon(in_planet, &planet_pts),
                                "{}: sun vertex penetrated planet gear at step {step} z_frac={z_frac}",
                                design.name
                            );
                        }
                    }
                }
            }
        }
    }
}
