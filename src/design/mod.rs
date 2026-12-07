pub mod autofix;
pub mod cots;
pub mod emag;
pub mod params;
pub mod presets;
pub mod validate;

pub use cots::{
    BEARINGS_MAGNET_GAP_DEFAULT_MM, BearingSeries, BearingSpec, CROSSED_ROLLER_BEARINGS,
    CirclipKind, CirclipSpec, DIN_471_EXTERNAL_CIRCLIPS, DIN_472_INTERNAL_CIRCLIPS, DIN_912_SCREWS,
    DIN_5402_NEEDLE_ROLLERS, DIN_6325_PINS, DIN_6799_E_CLIPS, Din912ScrewSpec, Din6325PinSpec,
    Din6799EClipSpec, ENCODER_DISC_MAGNETS, EncoderDiscMagnetSpec, FRAMELESS_MOTOR_KITS,
    FramelessMotorKit, ISO_4762_SCREW_LENGTHS_MM, ISO_6700_BEARINGS, ISO_6800_BEARINGS,
    ISO_MINI_BEARINGS, N52SH_BLOCK_MAGNETS, N52shMagnetBlockSpec, NEEDLE_CUP_BEARINGS,
    NeedleRollerSpec, ResolvedCotsBom, ResolvedThreadPrep, SHAFT_SEALS, SealSpec,
    effective_thread_prep, insert_unit_mass_g, nearest_din5402_roller, nearest_din6325_pin,
    nearest_din6799_eclip, nearest_encoder_magnet, nearest_n52sh_block_magnet, nearest_shaft_seal,
    resolve_cots_bom, resolve_cots_bom_with_emag, screw_hole_spec, snap_needle_roller_length,
    snap_screw_length_mm, steel_pin_mass_g,
};
pub use emag::{
    AWG_WIRE_TABLE, AwgWireSpec, EmagAnalysis, TargetRequirements, analyze_stator_emag,
    star_of_slots_kw, synthesize_from_requirements, valid_parallel_paths,
};
pub use params::{
    ActuatorDesign, BuildStyle, CycloidalGearboxParams, EngineeringMode, FabricationProcess,
    GearboxKind, GearboxSpec, HousingParams, ManufacturingParams, MaterialPreset, MotorParams,
    MotorSourceMode, PartFabMethod, PartProcessMatrix, PlanetaryGearboxParams, StatorKind,
    StatorTopology, ThreadPrep,
};
pub use presets::DesignPreset;
pub use autofix::{FixActionId, IssueFixOption};
pub use validate::{
    ActuatorEnvelope, DerivedDimensions, HousingPartKind, IssueKind, IssueSeverity, MassBreakdown,
    ValidationIssue, ValidationReport, validate_design,
};
