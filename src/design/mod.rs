pub mod params;
pub mod presets;
pub mod validate;

pub use params::{
    ActuatorDesign, BuildStyle, GearboxParams, HousingParams, MaterialPreset, MotorParams,
};
pub use presets::DesignPreset;
pub use validate::{
    DerivedDimensions, IssueSeverity, MassBreakdown, ValidationIssue, ValidationReport,
    validate_design,
};
