use std::collections::HashSet;

use bevy::prelude::*;
use bevy_egui::egui;

use crate::design::{
    ActuatorDesign, ActuatorEnvelope, DerivedDimensions, DesignPreset, TargetRequirements,
    ValidationReport, validate_design,
};
use crate::geometry::PartRole;
use crate::sim::{
    AssemblyPose, PerformanceSummary, TestbenchState, analyze_performance_with_report,
    sample_reset_pose, solve_assembly_kinematics,
};

pub const DEFAULT_WINDOW_WIDTH: f32 = 1480.0;
pub const DEFAULT_WINDOW_HEIGHT: f32 = 920.0;
pub const MIN_WINDOW_WIDTH: f32 = 1120.0;
pub const MIN_WINDOW_HEIGHT: f32 = 700.0;
pub const MIN_LANDSCAPE_ASPECT: f32 = 1.15;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportKind {
    ThreeMf,
    StlPack,
    ManufacturingPack,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeftTab {
    Config,
    Advanced,
    Components,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdvancedSectionsOpen {
    pub teeth: bool,
    pub profile: bool,
    pub motor: bool,
    pub mfg: bool,
    pub materials: bool,
}

impl Default for AdvancedSectionsOpen {
    fn default() -> Self {
        Self {
            teeth: true,
            profile: false,
            motor: false,
            mfg: true,
            materials: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlotTab {
    TorqueSpeed,
    LiveScope,
    SpecTable,
}

#[derive(Debug, Clone)]
pub struct ResetTransition {
    pub elapsed_s: f32,
    pub duration_s: f32,
    pub exact_kinematic: bool,
    pub start_output_angle_rad: f32,
    pub start_output_vel_rad_s: f32,
    pub start_current_a: f32,
    pub start_torque_nm: f32,
    pub start_temp_c: f32,
    pub start_input_wrapped: f32,
    pub start_output_wrapped: f32,
    pub start_rotor_wrapped: f32,
    pub start_element_spin_deltas: Vec<f32>,
    pub start_vis_mag: f32,
    pub target_vis_mag: f32,
    pub start_vis_elec: f32,
}

impl ResetTransition {
    #[inline]
    pub fn ease(&self) -> f32 {
        let u = (self.elapsed_s / self.duration_s.max(1e-4)).clamp(0.0, 1.0);
        // Quintic minimum-jerk S-curve: zero velocity & zero acceleration at endpoints
        u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    }

    pub fn sample_pose(&self, design: &ActuatorDesign) -> AssemblyPose {
        let remain = 1.0 - self.ease();
        sample_reset_pose(
            design,
            remain,
            self.exact_kinematic,
            self.start_output_angle_rad,
            self.start_input_wrapped,
            self.start_output_wrapped,
            self.start_rotor_wrapped,
            &self.start_element_spin_deltas,
        )
    }
}

#[inline]
pub fn wrap_signed_angle(angle_rad: f32) -> f32 {
    (angle_rad + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

#[derive(Resource)]
pub struct StudioState {
    pub design: ActuatorDesign,
    pub active_preset: Option<DesignPreset>,
    pub validation: ValidationReport,
    pub performance: PerformanceSummary,
    pub testbench: TestbenchState,
    pub reset_transition: Option<ResetTransition>,
    pub explode_factor: f32,
    pub cutaway: bool,
    pub xray_housing: bool,
    pub show_grid: bool,
    pub show_outline: bool,
    pub hidden_parts: HashSet<PartRole>,
    /// True when visual material/X-ray state changed (swaps StandardMaterials in place; zero mesh rebuild).
    pub material_dirty: bool,
    /// True when geometric parameters changed and 3D meshes need rebuilding.
    pub mesh_dirty: bool,
    /// True after a reduced-tessellation interactive drag build until the full-detail refinement completes.
    pub pending_mesh_refinement: bool,
    /// True while user is actively dragging a geometric slider (uses lighter interactive helical tessellation & coalescing).
    pub interactive_drag: bool,
    pub design_rev: u64,
    pub mesh_rev: u64,
    pub loading_frames: u8,
    pub loading_message: Option<String>,
    pub export_in_flight: bool,
    pub left_tab: LeftTab,
    pub advanced_open: AdvancedSectionsOpen,
    pub selected_plot_tab: PlotTab,
    pub status_banner: Option<(String, bool)>,
    pub theme_installed: bool,
    pub visual_elec_phase: f32,
    pub visual_magnet_angle: f32,
    pub synth_req: TargetRequirements,
    pub synth_open: bool,
    /// Raw raycast hit written by `viewport::picking`; formatted into `HoveredPartInfo` by `ui::stage_hud`.
    pub hovered_hit: Option<HoveredPartHit>,
    pub hovered_part: Option<HoveredPartInfo>,
}

/// Lightweight raycast hit identity passed from `viewport::picking` to `ui::stage_hud`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HoveredPartHit {
    pub role: PartRole,
    pub planet_index: Option<u32>,
    pub winding_phase: Option<u8>,
}

/// Active hovered part metadata displayed in the top-right 3D stage HUD card.
#[derive(Debug, Clone, PartialEq)]
pub struct HoveredPartInfo {
    pub role: PartRole,
    pub title: String,
    pub subtitle: String,
    pub material_or_sku: String,
    pub fab_route: String,
    pub mass_g: f32,
}

impl Default for StudioState {
    fn default() -> Self {
        let design = DesignPreset::Qdd36R8.build();
        let validation = validate_design(&design);
        let mut testbench = TestbenchState::default();
        let performance =
            analyze_performance_with_report(&design, &validation, testbench.ambient_temp_c);
        testbench.tune_gains_for_design(&validation, &performance);
        testbench.preview_output_rpm = testbench
            .preview_output_rpm
            .clamp(-performance.no_load_output_rpm, performance.no_load_output_rpm);
        Self {
            design,
            active_preset: Some(DesignPreset::Qdd36R8),
            validation,
            performance,
            testbench,
            reset_transition: None,
            explode_factor: 0.0,
            cutaway: false,
            xray_housing: false,
            show_grid: true,
            show_outline: true,
            hidden_parts: HashSet::new(),
            material_dirty: false,
            mesh_dirty: true,
            pending_mesh_refinement: false,
            interactive_drag: false,
            design_rev: 1,
            mesh_rev: 0,
            loading_frames: 2,
            loading_message: Some("BUILDING QDD-36R8 ASSEMBLY".to_string()),
            export_in_flight: false,
            left_tab: LeftTab::Config,
            advanced_open: AdvancedSectionsOpen::default(),
            selected_plot_tab: PlotTab::TorqueSpeed,
            status_banner: None,
            theme_installed: false,
            visual_elec_phase: 0.0,
            visual_magnet_angle: 0.0,
            synth_req: TargetRequirements::default(),
            synth_open: false,
            hovered_hit: None,
            hovered_part: None,
        }
    }
}

impl StudioState {
    pub fn refresh_analysis(&mut self) {
        self.design.sync_derived();
        self.design.sync_emag_parameters();
        self.validation = validate_design(&self.design);
        self.performance = analyze_performance_with_report(
            &self.design,
            &self.validation,
            self.testbench.ambient_temp_c,
        );
        if self.testbench.auto_tune_gains {
            self.testbench
                .tune_gains_for_design(&self.validation, &self.performance);
        }
        self.testbench.preview_output_rpm = self.testbench.preview_output_rpm.clamp(
            -self.performance.no_load_output_rpm,
            self.performance.no_load_output_rpm,
        );
        let max_load = (self.performance.peak_output_torque_nm * 0.95).max(1.0);
        self.testbench.load_torque_nm = self.testbench.load_torque_nm.clamp(-max_load, max_load);
        self.design_rev = self.design_rev.wrapping_add(1);
    }

    pub fn load_design(&mut self, design: ActuatorDesign, preset: Option<DesignPreset>) {
        let name = design.name.clone();
        self.design = design;
        self.active_preset = preset;
        self.refresh_analysis();
        self.testbench.reset();
        self.reset_transition = None;
        self.visual_elec_phase = 0.0;
        self.visual_magnet_angle = 0.0;
        self.trigger_loading_rebuild(format!("BUILDING {name} ASSEMBLY"));
    }

    pub fn begin_smooth_reset(&mut self) {
        self.testbench.playing = false;
        let pose_now = self.testbench.current_kinematic_pose(&self.design);
        let pose_zero = solve_assembly_kinematics(&self.design, 0.0);

        let exact_kinematic = self.testbench.output_angle_rad.abs() <= std::f32::consts::TAU * 1.15;
        let start_input_wrapped = wrap_signed_angle(pose_now.input_angle_rad);
        let start_output_wrapped = wrap_signed_angle(pose_now.output_angle_rad);
        let start_rotor_wrapped = wrap_signed_angle(pose_now.rotor_angle_rad);
        let start_element_spin_deltas: Vec<f32> = pose_now
            .orbiting_elements
            .iter()
            .zip(pose_zero.orbiting_elements.iter())
            .map(|(now, zero)| wrap_signed_angle(now.world_spin_rad - zero.world_spin_rad))
            .collect();

        let pole_pair_pitch =
            std::f32::consts::TAU / (self.design.motor.pole_pairs.clamp(6, 24) as f32);
        let start_vis_mag = self.visual_magnet_angle;
        let target_vis_mag = (start_vis_mag / pole_pair_pitch).round() * pole_pair_pitch;
        let start_vis_elec = wrap_signed_angle(self.visual_elec_phase);

        let max_travel = if exact_kinematic {
            self.testbench
                .output_angle_rad
                .abs()
                .max((target_vis_mag - start_vis_mag).abs())
        } else {
            start_output_wrapped
                .abs()
                .max(start_input_wrapped.abs())
                .max(start_rotor_wrapped.abs())
                .max((target_vis_mag - start_vis_mag).abs())
        };

        self.testbench.clear_history_and_clock();

        if max_travel < 1e-3
            && self.testbench.current_a.abs() < 0.05
            && (self.testbench.winding_temp_c - self.testbench.ambient_temp_c).abs() < 0.1
        {
            self.testbench.reset();
            self.visual_magnet_angle = 0.0;
            self.visual_elec_phase = 0.0;
            self.reset_transition = None;
            return;
        }

        let duration_s = (0.24 + 0.20 * (max_travel / std::f32::consts::TAU).clamp(0.0, 1.0))
            .clamp(0.24, 0.44);

        self.reset_transition = Some(ResetTransition {
            elapsed_s: 0.0,
            duration_s,
            exact_kinematic,
            start_output_angle_rad: if exact_kinematic {
                self.testbench.output_angle_rad
            } else {
                start_output_wrapped
            },
            start_output_vel_rad_s: self.testbench.output_vel_rad_s,
            start_current_a: self.testbench.current_a,
            start_torque_nm: self.testbench.output_torque_nm,
            start_temp_c: self.testbench.winding_temp_c,
            start_input_wrapped,
            start_output_wrapped,
            start_rotor_wrapped,
            start_element_spin_deltas,
            start_vis_mag,
            target_vis_mag,
            start_vis_elec,
        });
    }

    pub fn trigger_loading_rebuild(&mut self, message: impl Into<String>) {
        self.mesh_dirty = true;
        self.loading_frames = 2;
        self.loading_message = Some(message.into());
    }

    pub fn is_part_visible(&self, role: PartRole) -> bool {
        !self.hidden_parts.contains(&role)
    }

    pub fn set_part_visible(&mut self, role: PartRole, visible: bool) {
        if visible {
            self.hidden_parts.remove(&role);
        } else {
            self.hidden_parts.insert(role);
        }
    }

    pub fn assembly_bounds(&self) -> AssemblyBoundsM {
        compute_assembly_bounds_from_envelope(
            &self.validation.envelope,
            &self.validation.dims,
            self.explode_factor,
        )
    }

    pub fn part_mass_g(&self, role: PartRole) -> f32 {
        let m = &self.validation.mass;
        match role {
            PartRole::SunGear => m.sun_gear_g,
            PartRole::PlanetGear => m.planets_total_g,
            PartRole::RingHousing => m.ring_housing_g,
            PartRole::RingGearInsert => m.ring_gear_insert_g,
            PartRole::PlanetCarrier => m.carrier_g,
            PartRole::Bearings => m.bearings_g,
            PartRole::Fasteners => m.fasteners_g,
            PartRole::StatorCore => m.stator_g,
            PartRole::CopperWindings => m.windings_g,
            PartRole::RotorBell => m.rotor_bell_g,
            PartRole::MagnetPoles => m.magnets_g,
            PartRole::DriverBoard => m.driver_board_g,
            PartRole::RearEndbell => m.rear_endbell_g,
        }
    }
}

/// Axial/radial bounding metrics in meters for camera clamping and dynamic floor placement.
#[derive(Debug, Clone, Copy)]
pub struct AssemblyBoundsM {
    pub bounding_radius_m: f32,
    pub center_y_m: f32,
    pub min_y_m: f32,
    pub grid_half_extent_m: f32,
    pub housing_radius_m: f32,
}

pub fn compute_assembly_bounds_from_envelope(
    env: &ActuatorEnvelope,
    dims: &DerivedDimensions,
    explode_factor: f32,
) -> AssemblyBoundsM {
    let z_top = env.z_out_brg_top.max(env.z_carrier_top) + 5.5;
    let z_bot = env.z_endbell_bot - 2.5;

    let max_y_m = (z_top + explode_factor * PartRole::Fasteners.explode_z_mm()) * 0.001;
    let min_y_m = (z_bot + explode_factor * PartRole::RearEndbell.explode_z_mm()) * 0.001;
    let center_y_m = 0.5 * (max_y_m + min_y_m);

    let r_rad_m = (0.5 * dims.housing_od_mm + 2.5) * 0.001;
    let r_ax_m = 0.5 * (max_y_m - min_y_m).max(0.01);
    let bounding_radius_m = (r_rad_m * r_rad_m + r_ax_m * r_ax_m).sqrt().max(0.03);
    let grid_half_extent_m = (r_rad_m * 2.2).max(0.11);

    AssemblyBoundsM {
        bounding_radius_m,
        center_y_m,
        min_y_m,
        grid_half_extent_m,
        housing_radius_m: r_rad_m,
    }
}

#[derive(Component)]
pub struct WorldCamera;

#[derive(Component)]
pub struct CameraRig {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub goal_target: Vec3,
    pub goal_yaw: f32,
    pub goal_pitch: f32,
    pub goal_distance: f32,
}

impl CameraRig {
    pub fn from_goal(target: Vec3, yaw: f32, pitch: f32, distance: f32) -> Self {
        Self {
            target,
            yaw,
            pitch,
            distance,
            goal_target: target,
            goal_yaw: yaw,
            goal_pitch: pitch,
            goal_distance: distance,
        }
    }

    pub fn iso() -> Self {
        Self::from_goal(Vec3::new(0.0, -0.004, 0.0), 0.72, 0.48, 0.23)
    }

    pub fn snap_iso(&mut self, bounds: AssemblyBoundsM) {
        self.goal_target = Vec3::new(0.0, bounds.center_y_m, 0.0);
        self.goal_yaw = 0.72;
        self.goal_pitch = 0.48;
        self.goal_distance = (bounds.bounding_radius_m * 3.1).max(0.18);
    }

    pub fn snap_front(&mut self, bounds: AssemblyBoundsM) {
        self.goal_target = Vec3::new(0.0, bounds.center_y_m, 0.0);
        self.goal_yaw = 0.0;
        self.goal_pitch = 0.06;
        self.goal_distance = (bounds.bounding_radius_m * 3.1).max(0.18);
    }

    pub fn snap_top(&mut self, bounds: AssemblyBoundsM) {
        self.goal_target = Vec3::new(0.0, bounds.center_y_m, 0.0);
        self.goal_yaw = 0.0;
        self.goal_pitch = 1.46;
        self.goal_distance = (bounds.bounding_radius_m * 3.2).max(0.18);
    }

    pub fn snap_side(&mut self, bounds: AssemblyBoundsM) {
        self.goal_target = Vec3::new(0.0, bounds.center_y_m, 0.0);
        self.goal_yaw = std::f32::consts::FRAC_PI_2;
        self.goal_pitch = 0.06;
        self.goal_distance = (bounds.bounding_radius_m * 3.1).max(0.18);
    }

    pub fn fit_view(&mut self, bounds: AssemblyBoundsM) {
        self.goal_target = Vec3::new(0.0, bounds.center_y_m, 0.0);
        self.goal_distance = (bounds.bounding_radius_m * 3.1).max(0.18);
    }

    pub fn is_settling(&self) -> bool {
        (self.yaw - self.goal_yaw).abs() > 1e-4
            || (self.pitch - self.goal_pitch).abs() > 1e-4
            || (self.distance - self.goal_distance).abs() > 1e-4
            || self.target.distance(self.goal_target) > 1e-4
    }

    pub fn compute_transform(&self) -> Transform {
        let cp = self.pitch.cos();
        let offset = Vec3::new(
            self.distance * cp * self.yaw.sin(),
            self.distance * self.pitch.sin(),
            self.distance * cp * self.yaw.cos(),
        );
        Transform::from_translation(self.target + offset).looking_at(self.target, Vec3::Y)
    }
}

#[derive(Component)]
pub struct PartInstance {
    pub role: PartRole,
    /// Host part whose explode offset & rotation this instance follows (e.g. coupler bolts -> RotorBell).
    pub attach_role: Option<PartRole>,
    pub planet_index: Option<u32>,
    /// 0, 1, 2 for 3-phase copper winding excitation animation.
    pub winding_phase: Option<u8>,
    /// Base opaque PBR surface used to toggle X-ray mode in place with zero mesh rebuild.
    pub base_pbr: crate::geometry::PbrSurface,
    /// True when this entity's PBR color derives from `design.{gear,housing,carrier}_material`
    /// (so `MATERIALS` dropdown changes swap materials in place with zero mesh rebuild).
    pub uses_structural_material: bool,
    /// Optional translucent alpha when `xray_housing` is enabled (`Some(alpha)` for concentric outer shells).
    pub xray_alpha: Option<f32>,
    /// Deterministic depth-bias step (`0..4`) used only while X-ray translucency is active.
    pub xray_bias_step: i16,
}

#[derive(Resource)]
pub struct UiViewportRect {
    /// Logical rectangle of the unobstructed 3D viewport (in egui points).
    pub logical_rect: egui::Rect,
    /// True only when an egui widget or popup actively owns pointer interaction.
    pub egui_capturing_pointer: bool,
}

impl Default for UiViewportRect {
    fn default() -> Self {
        Self {
            logical_rect: egui::Rect::EVERYTHING,
            egui_capturing_pointer: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn angle_diff_mod_tau(a: f32, b: f32) -> f32 {
        wrap_signed_angle(a - b).abs()
    }

    #[test]
    fn smooth_reset_transition_continuous_at_start_and_zero_at_end() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            for out_angle in [1.1_f32, 19.7_f32] {
                let mut studio = StudioState::default();
                studio.load_design(preset.build(), Some(preset));
                studio.testbench.output_angle_rad = out_angle;
                studio.testbench.current_a = 12.0;
                studio.visual_magnet_angle = 0.85;
                studio.visual_elec_phase = 1.9;

                let pose_now = studio.testbench.current_kinematic_pose(&studio.design);
                let pose_zero = solve_assembly_kinematics(&studio.design, 0.0);

                studio.begin_smooth_reset();
                let mut tr = studio.reset_transition.clone().expect("reset transition");

                let start_pose = tr.sample_pose(&studio.design);
                assert!(
                    angle_diff_mod_tau(start_pose.output_angle_rad, pose_now.output_angle_rad)
                        < 1e-4
                );
                assert!(
                    angle_diff_mod_tau(start_pose.input_angle_rad, pose_now.input_angle_rad) < 1e-4
                );
                assert!(
                    angle_diff_mod_tau(start_pose.rotor_angle_rad, pose_now.rotor_angle_rad) < 1e-4
                );
                for (a, b) in start_pose
                    .orbiting_elements
                    .iter()
                    .zip(pose_now.orbiting_elements.iter())
                {
                    assert!(angle_diff_mod_tau(a.world_spin_rad, b.world_spin_rad) < 1e-4);
                    assert!((a.x_mm - b.x_mm).abs() < 1e-3);
                    assert!((a.y_mm - b.y_mm).abs() < 1e-3);
                }

                tr.elapsed_s = tr.duration_s;
                let end_pose = tr.sample_pose(&studio.design);
                assert!(
                    angle_diff_mod_tau(end_pose.output_angle_rad, pose_zero.output_angle_rad)
                        < 1e-4
                );
                assert!(
                    angle_diff_mod_tau(end_pose.input_angle_rad, pose_zero.input_angle_rad) < 1e-4
                );
                for (a, b) in end_pose
                    .orbiting_elements
                    .iter()
                    .zip(pose_zero.orbiting_elements.iter())
                {
                    assert!(angle_diff_mod_tau(a.world_spin_rad, b.world_spin_rad) < 1e-4);
                }
            }
        }
    }

    #[test]
    fn camera_rig_snaps_bounds_and_settles_cleanly() {
        let studio = StudioState::default();
        let bounds = studio.assembly_bounds();
        assert!(bounds.bounding_radius_m > 0.03);
        assert!(bounds.grid_half_extent_m > bounds.housing_radius_m);

        let mut rig = CameraRig::iso();
        rig.snap_front(bounds);
        assert!(rig.is_settling());
        assert!((rig.goal_yaw - 0.0).abs() < 1e-5);
        rig.snap_top(bounds);
        assert!(rig.goal_pitch > 1.4);
        rig.snap_side(bounds);
        assert!((rig.goal_yaw - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        rig.yaw = rig.goal_yaw;
        rig.pitch = rig.goal_pitch;
        rig.distance = rig.goal_distance;
        rig.target = rig.goal_target;
        assert!(!rig.is_settling());

        let tf = rig.compute_transform();
        assert!(tf.translation.is_finite());
        assert!((tf.translation.distance(rig.target) - rig.distance).abs() < 1e-4);
    }
}
