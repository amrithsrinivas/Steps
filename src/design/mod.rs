pub mod cots;
pub mod emag;
pub mod params;
pub mod presets;
pub mod validate;

pub use cots::{
    BEARINGS_MAGNET_GAP_DEFAULT_MM, BearingSeries, BearingSpec, CROSSED_ROLLER_BEARINGS,
    CirclipKind, CirclipSpec, DIN_471_EXTERNAL_CIRCLIPS, DIN_472_INTERNAL_CIRCLIPS, DIN_6325_PINS,
    DIN_6799_E_CLIPS, DIN_912_SCREWS, Din6325PinSpec, Din6799EClipSpec, Din912ScrewSpec,
    FRAMELESS_MOTOR_KITS, FramelessMotorKit, ISO_4762_SCREW_LENGTHS_MM, ISO_6700_BEARINGS,
    ISO_6800_BEARINGS, ISO_MINI_BEARINGS, N52SH_BLOCK_MAGNETS, N52shMagnetBlockSpec,
    NEEDLE_CUP_BEARINGS, ResolvedCotsBom, ResolvedThreadPrep, SHAFT_SEALS, SealSpec,
    effective_thread_prep, nearest_din6325_pin, nearest_din6799_eclip, nearest_n52sh_block_magnet,
    nearest_shaft_seal, resolve_cots_bom, screw_hole_spec, snap_screw_length_mm,
};
pub use emag::{
    AWG_WIRE_TABLE, AwgWireSpec, EmagAnalysis, TargetRequirements, analyze_stator_emag,
    star_of_slots_kw, synthesize_from_requirements,
};
pub use params::{
    ActuatorDesign, BuildStyle, CycloidalGearboxParams, EngineeringMode, FabricationProcess,
    GearboxKind, GearboxSpec, HousingParams, ManufacturingParams, MaterialPreset, MotorParams,
    MotorSourceMode, PartFabMethod, PartProcessMatrix, PlanetaryGearboxParams, StatorKind,
    StatorTopology, ThreadPrep,
};
pub use presets::DesignPreset;
pub use validate::{
    DerivedDimensions, IssueSeverity, MassBreakdown, ValidationIssue, ValidationReport,
    validate_design,
};
