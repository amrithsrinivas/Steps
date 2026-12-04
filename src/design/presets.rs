use super::params::{
    ActuatorDesign, CycloidalGearboxParams, FabricationProcess, GearboxSpec, HousingParams,
    ManufacturingParams, MaterialPreset, MotorParams, PlanetaryGearboxParams, StatorTopology,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignPreset {
    Qdd36R8,
    Qdd48R9,
    Qdd24R6,
    Qdd36C15,
}

impl DesignPreset {
    pub const ALL: [Self; 4] = [Self::Qdd36R8, Self::Qdd48R9, Self::Qdd24R6, Self::Qdd36C15];

    pub fn label(self) -> &'static str {
        match self {
            Self::Qdd36R8 => "QDD-36R8 (36V, 8:1 Leg/Arm Joint)",
            Self::Qdd48R9 => "QDD-48R9 (48V, 9:1 Heavy Joint)",
            Self::Qdd24R6 => "QDD-24R6 (24V, 6:1 Compact Arm)",
            Self::Qdd36C15 => "QDD-36C15 (36V, 15:1 Cycloidal Toroidal)",
        }
    }

    pub fn build(self) -> ActuatorDesign {
        match self {
            Self::Qdd36R8 => qdd_36_r8(),
            Self::Qdd48R9 => qdd_48_r9(),
            Self::Qdd24R6 => qdd_24_r6(),
            Self::Qdd36C15 => qdd_36_c15(),
        }
    }
}

/// Default initial reference actuator: 36V, 8.0:1 planetary QDD (~30.9 Nm peak, ~96 mm OD).
pub fn qdd_36_r8() -> ActuatorDesign {
    ActuatorDesign {
        name: "QDD-36R8".to_string(),
        description: "36V Quasi-Direct Drive actuator with 8:1 planetary stage for legged & manipulator joints".to_string(),
        gearbox: GearboxSpec::Planetary(PlanetaryGearboxParams {
            module_mm: 0.8,
            pressure_angle_deg: 20.0,
            helix_angle_deg: 0.0,
            sun_teeth: 15,
            planet_teeth: 45,
            ring_teeth: 105,
            auto_sync_ring_teeth: true,
            num_planets: 3,
            face_width_mm: 10.0,
            backlash_mm: 0.06,
            profile_shift_sun: 0.20,
            profile_shift_planet: 0.0,
            sun_bore_mm: 6.0,
            planet_bore_mm: 16.0,
        }),
        motor: MotorParams {
            stator_od_mm: 72.0,
            stator_id_mm: 46.0,
            stator_height_mm: 12.0,
            slot_count: 36,
            pole_pairs: 21,
            stator_topology: StatorTopology::SlottedConcentrated {
                slot_fill_factor: 0.48,
            },
            turns_per_coil: 11,
            winding_parallel_paths: 1,
            auto_sync_emag: false,
            kv_rpm_per_v: 100.0,
            phase_resistance_ohm: 0.09,
            phase_inductance_uh: 140.0,
            bus_voltage_v: 36.0,
            cont_current_a: 18.0,
            peak_current_a: 45.0,
            winding_max_temp_c: 120.0,
            thermal_resistance_c_per_w: 1.65,
            thermal_capacitance_j_per_c: 42.0,
        },
        housing: HousingParams {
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
        },
        gear_material: MaterialPreset::Steel4140,
        housing_material: MaterialPreset::Aluminum7075,
        carrier_material: MaterialPreset::Aluminum7075,
        manufacturing: ManufacturingParams::default(),
    }
}

/// High-torque 48V, 9.0:1 heavy-duty joint actuator.
pub fn qdd_48_r9() -> ActuatorDesign {
    ActuatorDesign {
        name: "QDD-48R9".to_string(),
        description: "48V High-torque 9:1 QDD actuator with distributed end-turn windings"
            .to_string(),
        gearbox: GearboxSpec::Planetary(PlanetaryGearboxParams {
            module_mm: 0.75,
            pressure_angle_deg: 20.0,
            helix_angle_deg: 0.0,
            sun_teeth: 16,
            planet_teeth: 56,
            ring_teeth: 128,
            auto_sync_ring_teeth: true,
            num_planets: 3,
            face_width_mm: 12.0,
            backlash_mm: 0.06,
            profile_shift_sun: 0.15,
            profile_shift_planet: 0.0,
            sun_bore_mm: 6.0,
            planet_bore_mm: 20.0,
        }),
        motor: MotorParams {
            stator_od_mm: 82.0,
            stator_id_mm: 52.0,
            stator_height_mm: 15.0,
            slot_count: 36,
            pole_pairs: 12,
            stator_topology: StatorTopology::DistributedWound {
                coil_pitch_slots: 2,
                end_turn_overhang_mm: 4.5,
                layers: 2,
            },
            turns_per_coil: 10,
            winding_parallel_paths: 1,
            auto_sync_emag: false,
            kv_rpm_per_v: 85.0,
            phase_resistance_ohm: 0.075,
            phase_inductance_uh: 170.0,
            bus_voltage_v: 48.0,
            cont_current_a: 22.0,
            peak_current_a: 50.0,
            winding_max_temp_c: 125.0,
            thermal_resistance_c_per_w: 1.35,
            thermal_capacitance_j_per_c: 55.0,
        },
        housing: HousingParams {
            wall_thickness_mm: 6.0,
            flange_thickness_mm: 5.0,
            mounting_bolt_count: 8,
            mounting_bolt_dia_mm: 4.0,
            output_bolt_count: 8,
            output_bolt_circle_mm: 46.0,
            output_bolt_dia_mm: 4.0,
            axial_clearance_mm: 1.5,
            cutaway_arc_deg: 225.0,
            endbell_od_mm: 0.0,
        },
        gear_material: MaterialPreset::Steel4140,
        housing_material: MaterialPreset::Aluminum7075,
        carrier_material: MaterialPreset::Aluminum7075,
        manufacturing: ManufacturingParams {
            rotor_back_iron_thickness_mm: 2.4,
            ..ManufacturingParams::default()
        },
    }
}

/// Compact 24V, 6.0:1 fast arm/wrist actuator (hybrid carbon-nylon housing).
pub fn qdd_24_r6() -> ActuatorDesign {
    ActuatorDesign {
        name: "QDD-24R6".to_string(),
        description: "24V Compact 6:1 QDD actuator for robotic manipulator arms".to_string(),
        gearbox: GearboxSpec::Planetary(PlanetaryGearboxParams {
            module_mm: 0.8,
            pressure_angle_deg: 20.0,
            helix_angle_deg: 0.0,
            sun_teeth: 16,
            planet_teeth: 32,
            ring_teeth: 80,
            auto_sync_ring_teeth: true,
            num_planets: 3,
            face_width_mm: 10.0,
            backlash_mm: 0.08,
            profile_shift_sun: 0.15,
            profile_shift_planet: 0.0,
            sun_bore_mm: 5.0,
            planet_bore_mm: 12.0,
        }),
        motor: MotorParams {
            stator_od_mm: 52.0,
            stator_id_mm: 30.0,
            stator_height_mm: 10.0,
            slot_count: 24,
            pole_pairs: 14,
            stator_topology: StatorTopology::SlottedConcentrated {
                slot_fill_factor: 0.48,
            },
            turns_per_coil: 14,
            winding_parallel_paths: 1,
            auto_sync_emag: false,
            kv_rpm_per_v: 140.0,
            phase_resistance_ohm: 0.12,
            phase_inductance_uh: 95.0,
            bus_voltage_v: 24.0,
            cont_current_a: 14.0,
            peak_current_a: 32.0,
            winding_max_temp_c: 115.0,
            thermal_resistance_c_per_w: 2.1,
            thermal_capacitance_j_per_c: 28.0,
        },
        housing: HousingParams {
            wall_thickness_mm: 5.0,
            flange_thickness_mm: 4.5,
            mounting_bolt_count: 6,
            mounting_bolt_dia_mm: 3.0,
            output_bolt_count: 6,
            output_bolt_circle_mm: 28.0,
            output_bolt_dia_mm: 3.0,
            axial_clearance_mm: 1.0,
            cutaway_arc_deg: 225.0,
            endbell_od_mm: 0.0,
        },
        gear_material: MaterialPreset::Aluminum7075,
        housing_material: MaterialPreset::CarbonNylonPA12,
        carrier_material: MaterialPreset::Aluminum7075,
        manufacturing: ManufacturingParams {
            fabrication_process: FabricationProcess::SlsMjfNylon,
            part_processes: Some(super::params::PartProcessMatrix::hybrid_carbon_nylon()),
            xy_contour_comp_mm: -0.04,
            hole_expansion_comp_mm: 0.10,
            ..ManufacturingParams::default()
        },
    }
}

/// High-reduction 36V, 15:1 dual-disc Cycloidal actuator with Toroidal ring windings.
pub fn qdd_36_c15() -> ActuatorDesign {
    ActuatorDesign {
        name: "QDD-36C15".to_string(),
        description: "36V Dual-disc 15:1 Cycloidal actuator driven by a Toroidal-wound BLDC stator"
            .to_string(),
        gearbox: GearboxSpec::Cycloidal(CycloidalGearboxParams {
            num_lobes: 15,
            pin_count: 16,
            auto_sync_pins: true,
            pin_circle_radius_mm: 38.5,
            roller_radius_mm: 2.0,
            eccentricity_mm: 1.25,
            disc_count: 2,
            disc_thickness_mm: 5.0,
            backlash_mm: 0.04,
            input_bore_mm: 6.0,
            cam_bearing_od_mm: 15.0,
            output_pin_count: 6,
            output_pin_circle_mm: 48.0,
            output_pin_dia_mm: 5.0,
        }),
        motor: MotorParams {
            stator_od_mm: 72.0,
            stator_id_mm: 44.0,
            stator_height_mm: 12.0,
            slot_count: 36,
            pole_pairs: 21,
            stator_topology: StatorTopology::ToroidalWound {
                yoke_thickness_mm: 6.2,
                radial_build_mm: 2.6,
            },
            turns_per_coil: 10,
            winding_parallel_paths: 1,
            auto_sync_emag: false,
            kv_rpm_per_v: 110.0,
            phase_resistance_ohm: 0.082,
            phase_inductance_uh: 120.0,
            bus_voltage_v: 36.0,
            cont_current_a: 18.0,
            peak_current_a: 42.0,
            winding_max_temp_c: 125.0,
            thermal_resistance_c_per_w: 1.55,
            thermal_capacitance_j_per_c: 44.0,
        },
        housing: HousingParams {
            wall_thickness_mm: 5.5,
            flange_thickness_mm: 5.0,
            mounting_bolt_count: 6,
            mounting_bolt_dia_mm: 4.0,
            output_bolt_count: 6,
            output_bolt_circle_mm: 48.0,
            output_bolt_dia_mm: 4.0,
            axial_clearance_mm: 1.2,
            cutaway_arc_deg: 225.0,
            endbell_od_mm: 0.0,
        },
        gear_material: MaterialPreset::Steel4140,
        housing_material: MaterialPreset::Aluminum7075,
        carrier_material: MaterialPreset::Aluminum7075,
        manufacturing: ManufacturingParams::default(),
    }
}
