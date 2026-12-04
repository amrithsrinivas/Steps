pub mod params;
pub mod presets;
pub mod validate;

pub use params::{
    ActuatorDesign, BuildStyle, CycloidalGearboxParams, GearboxKind, GearboxSpec, HousingParams,
    MaterialPreset, MotorParams, PlanetaryGearboxParams, StatorKind, StatorTopology,
};
pub use presets::DesignPreset;
pub use validate::{
    DerivedDimensions, IssueSeverity, MassBreakdown, ValidationIssue, ValidationReport,
    validate_design,
};
