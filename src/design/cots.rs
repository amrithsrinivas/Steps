use serde::{Deserialize, Serialize};

use super::params::{ActuatorDesign, GearboxSpec, MaterialPreset, MotorSourceMode, ThreadPrep};

/// Default single-sided mechanical airgap between stator OD teeth and rotor magnets (mm).
pub const BEARINGS_MAGNET_GAP_DEFAULT_MM: f32 = 0.65;

/// Standard ISO 4762 / DIN 912 socket head cap screw lengths stocked globally (mm).
pub const ISO_4762_SCREW_LENGTHS_MM: &[f32] = &[
    4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0,
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct N52shMagnetBlockSpec {
    pub sku: &'static str,
    pub grade: &'static str,
    pub coating: &'static str,
    pub thickness_mm: f32,
    pub width_mm: f32,
    pub length_mm: f32,
    pub mass_g: f32,
}

/// Commodity sintered N52SH block magnets (Ni-Cu-Ni coated, 150 C rated).
pub const N52SH_BLOCK_MAGNETS: &[N52shMagnetBlockSpec] = &[
    N52shMagnetBlockSpec {
        sku: "N52SH-8x2.5x1.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 1.5,
        width_mm: 2.5,
        length_mm: 8.0,
        mass_g: 0.23,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-10x2.5x1.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 1.5,
        width_mm: 2.5,
        length_mm: 10.0,
        mass_g: 0.28,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-10x3x1.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 1.5,
        width_mm: 3.0,
        length_mm: 10.0,
        mass_g: 0.34,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-10x4x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 4.0,
        length_mm: 10.0,
        mass_g: 0.60,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-12x3x1.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 1.5,
        width_mm: 3.0,
        length_mm: 12.0,
        mass_g: 0.41,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-12x3.5x1.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 1.5,
        width_mm: 3.5,
        length_mm: 12.0,
        mass_g: 0.47,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-12x4x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 4.0,
        length_mm: 12.0,
        mass_g: 0.72,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-12x5x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 5.0,
        length_mm: 12.0,
        mass_g: 0.90,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-15x3x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 3.0,
        length_mm: 15.0,
        mass_g: 0.68,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-15x4x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 4.0,
        length_mm: 15.0,
        mass_g: 0.90,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-15x5x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 5.0,
        length_mm: 15.0,
        mass_g: 1.13,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-18x5x2.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.0,
        width_mm: 5.0,
        length_mm: 18.0,
        mass_g: 1.35,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-20x5x2.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.5,
        width_mm: 5.0,
        length_mm: 20.0,
        mass_g: 1.88,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-20x6x2.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.5,
        width_mm: 6.0,
        length_mm: 20.0,
        mass_g: 2.25,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-25x6x2.5",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 2.5,
        width_mm: 6.0,
        length_mm: 25.0,
        mass_g: 2.81,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-25x6x3.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 3.0,
        width_mm: 6.0,
        length_mm: 25.0,
        mass_g: 3.38,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-25x8x3.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 3.0,
        width_mm: 8.0,
        length_mm: 25.0,
        mass_g: 4.50,
    },
    N52shMagnetBlockSpec {
        sku: "N52SH-30x8x3.0",
        grade: "N52SH",
        coating: "Ni-Cu-Ni",
        thickness_mm: 3.0,
        width_mm: 8.0,
        length_mm: 30.0,
        mass_g: 5.40,
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EncoderDiscMagnetSpec {
    pub sku: &'static str,
    pub diameter_mm: f32,
    pub thickness_mm: f32,
    pub mass_g: f32,
}

/// Stocked N52 diametrically magnetized encoder target discs.
pub const ENCODER_DISC_MAGNETS: &[EncoderDiscMagnetSpec] = &[
    EncoderDiscMagnetSpec {
        sku: "N52-ENC-D4x2.0",
        diameter_mm: 4.0,
        thickness_mm: 2.0,
        mass_g: 0.19,
    },
    EncoderDiscMagnetSpec {
        sku: "N52-ENC-D6x2.5",
        diameter_mm: 6.0,
        thickness_mm: 2.5,
        mass_g: 0.53,
    },
    EncoderDiscMagnetSpec {
        sku: "N52-ENC-D8x3.0",
        diameter_mm: 8.0,
        thickness_mm: 3.0,
        mass_g: 1.13,
    },
    EncoderDiscMagnetSpec {
        sku: "N52-ENC-D10x3.0",
        diameter_mm: 10.0,
        thickness_mm: 3.0,
        mass_g: 1.77,
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SealSpec {
    pub sku: &'static str,
    pub elastomer: &'static str,
    pub bore_mm: f32,
    pub od_mm: f32,
    pub width_mm: f32,
    pub mass_g: f32,
}

/// Standard DIN 3760 / ISO 6194 Type-TC double-lip FKM/NBR rotary shaft seals.
pub const SHAFT_SEALS: &[SealSpec] = &[
    SealSpec {
        sku: "TC-15x24x5",
        elastomer: "FKM",
        bore_mm: 15.0,
        od_mm: 24.0,
        width_mm: 5.0,
        mass_g: 2.0,
    },
    SealSpec {
        sku: "TC-20x32x6",
        elastomer: "FKM",
        bore_mm: 20.0,
        od_mm: 32.0,
        width_mm: 6.0,
        mass_g: 3.1,
    },
    SealSpec {
        sku: "TC-25x37x6",
        elastomer: "FKM",
        bore_mm: 25.0,
        od_mm: 37.0,
        width_mm: 6.0,
        mass_g: 3.7,
    },
    SealSpec {
        sku: "TC-30x40x5",
        elastomer: "FKM",
        bore_mm: 30.0,
        od_mm: 40.0,
        width_mm: 5.0,
        mass_g: 4.2,
    },
    SealSpec {
        sku: "TC-35x47x6",
        elastomer: "FKM",
        bore_mm: 35.0,
        od_mm: 47.0,
        width_mm: 6.0,
        mass_g: 5.1,
    },
    SealSpec {
        sku: "TC-40x52x5",
        elastomer: "FKM",
        bore_mm: 40.0,
        od_mm: 52.0,
        width_mm: 5.0,
        mass_g: 5.8,
    },
    SealSpec {
        sku: "TC-45x58x7",
        elastomer: "FKM",
        bore_mm: 45.0,
        od_mm: 58.0,
        width_mm: 7.0,
        mass_g: 7.4,
    },
    SealSpec {
        sku: "TC-50x65x6",
        elastomer: "FKM",
        bore_mm: 50.0,
        od_mm: 65.0,
        width_mm: 6.0,
        mass_g: 8.6,
    },
    SealSpec {
        sku: "TC-50x80x8",
        elastomer: "FKM",
        bore_mm: 50.0,
        od_mm: 80.0,
        width_mm: 8.0,
        mass_g: 16.0,
    },
    SealSpec {
        sku: "TC-55x72x7",
        elastomer: "FKM",
        bore_mm: 55.0,
        od_mm: 72.0,
        width_mm: 7.0,
        mass_g: 9.6,
    },
    SealSpec {
        sku: "TC-60x76x6",
        elastomer: "FKM",
        bore_mm: 60.0,
        od_mm: 76.0,
        width_mm: 6.0,
        mass_g: 10.4,
    },
    SealSpec {
        sku: "TC-65x80x7",
        elastomer: "FKM",
        bore_mm: 65.0,
        od_mm: 80.0,
        width_mm: 7.0,
        mass_g: 12.1,
    },
    SealSpec {
        sku: "TC-70x86x7",
        elastomer: "FKM",
        bore_mm: 70.0,
        od_mm: 86.0,
        width_mm: 7.0,
        mass_g: 13.8,
    },
    SealSpec {
        sku: "TC-70x100x8",
        elastomer: "FKM",
        bore_mm: 70.0,
        od_mm: 100.0,
        width_mm: 8.0,
        mass_g: 19.5,
    },
    SealSpec {
        sku: "TC-75x95x8",
        elastomer: "FKM",
        bore_mm: 75.0,
        od_mm: 95.0,
        width_mm: 8.0,
        mass_g: 18.0,
    },
    SealSpec {
        sku: "TC-80x96x7",
        elastomer: "FKM",
        bore_mm: 80.0,
        od_mm: 96.0,
        width_mm: 7.0,
        mass_g: 15.2,
    },
    SealSpec {
        sku: "TC-80x110x8",
        elastomer: "FKM",
        bore_mm: 80.0,
        od_mm: 110.0,
        width_mm: 8.0,
        mass_g: 21.0,
    },
    SealSpec {
        sku: "TC-90x106x7",
        elastomer: "FKM",
        bore_mm: 90.0,
        od_mm: 106.0,
        width_mm: 7.0,
        mass_g: 17.5,
    },
    SealSpec {
        sku: "TC-90x120x8",
        elastomer: "FKM",
        bore_mm: 90.0,
        od_mm: 120.0,
        width_mm: 8.0,
        mass_g: 24.0,
    },
    SealSpec {
        sku: "TC-100x116x8",
        elastomer: "FKM",
        bore_mm: 100.0,
        od_mm: 116.0,
        width_mm: 8.0,
        mass_g: 20.5,
    },
    SealSpec {
        sku: "TC-100x130x10",
        elastomer: "FKM",
        bore_mm: 100.0,
        od_mm: 130.0,
        width_mm: 10.0,
        mass_g: 31.0,
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Din6799EClipSpec {
    pub sku: &'static str,
    pub nominal_shaft_d_mm: f32,
    pub groove_dia_mm: f32,
    pub groove_width_mm: f32,
    pub outside_dia_mm: f32,
    pub thickness_mm: f32,
    pub mass_g: f32,
}

/// Standard DIN 6799 spring-steel E-clip retaining rings for planet / carrier pins.
pub const DIN_6799_E_CLIPS: &[Din6799EClipSpec] = &[
    Din6799EClipSpec {
        sku: "DIN6799-E3.2",
        nominal_shaft_d_mm: 4.0,
        groove_dia_mm: 3.2,
        groove_width_mm: 0.65,
        outside_dia_mm: 7.0,
        thickness_mm: 0.6,
        mass_g: 0.14,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E4",
        nominal_shaft_d_mm: 5.0,
        groove_dia_mm: 4.0,
        groove_width_mm: 0.75,
        outside_dia_mm: 9.0,
        thickness_mm: 0.7,
        mass_g: 0.22,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E5",
        nominal_shaft_d_mm: 6.0,
        groove_dia_mm: 5.0,
        groove_width_mm: 0.75,
        outside_dia_mm: 11.0,
        thickness_mm: 0.7,
        mass_g: 0.30,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E6",
        nominal_shaft_d_mm: 8.0,
        groove_dia_mm: 6.0,
        groove_width_mm: 0.75,
        outside_dia_mm: 12.0,
        thickness_mm: 0.7,
        mass_g: 0.38,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E8",
        nominal_shaft_d_mm: 10.0,
        groove_dia_mm: 8.0,
        groove_width_mm: 1.05,
        outside_dia_mm: 16.0,
        thickness_mm: 1.0,
        mass_g: 0.75,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E10",
        nominal_shaft_d_mm: 12.0,
        groove_dia_mm: 10.0,
        groove_width_mm: 1.25,
        outside_dia_mm: 20.0,
        thickness_mm: 1.2,
        mass_g: 1.35,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E11",
        nominal_shaft_d_mm: 14.0,
        groove_dia_mm: 11.2,
        groove_width_mm: 1.35,
        outside_dia_mm: 22.0,
        thickness_mm: 1.2,
        mass_g: 1.60,
    },
    Din6799EClipSpec {
        sku: "DIN6799-E12",
        nominal_shaft_d_mm: 16.0,
        groove_dia_mm: 12.2,
        groove_width_mm: 1.35,
        outside_dia_mm: 24.0,
        thickness_mm: 1.3,
        mass_g: 1.95,
    },
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BearingSeries {
    IsoMini,
    Iso6700,
    Iso6800,
    CrossedRollerRa,
    CrossedRollerRb,
    NeedleCupHk,
}

impl BearingSeries {
    pub fn label(self) -> &'static str {
        match self {
            Self::IsoMini => "ISO Miniature Metric Radial (MR/68x)",
            Self::Iso6700 => "DIN 625 / ISO 6700 Extra-Thin Radial",
            Self::Iso6800 => "DIN 625 / ISO 6800 Thin-Section Radial",
            Self::CrossedRollerRa => "RA Crossed-Roller Slim Ring",
            Self::CrossedRollerRb => "RB Crossed-Roller Heavy Ring",
            Self::NeedleCupHk => "DIN 618 / HK Drawn-Cup Needle Roller",
        }
    }
}

pub const ISO_MINI_BEARINGS: &[BearingSpec] = &[
    BearingSpec {
        sku: "MR105-2RS",
        series: BearingSeries::IsoMini,
        bore_mm: 5.0,
        od_mm: 10.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 0.6,
        dynamic_c_kn: 0.43,
        static_c0_kn: 0.17,
        mass_g: 1.1,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "686-2RS",
        series: BearingSeries::IsoMini,
        bore_mm: 6.0,
        od_mm: 13.0,
        width_mm: 5.0,
        shoulder_min_radial_mm: 0.7,
        dynamic_c_kn: 1.08,
        static_c0_kn: 0.44,
        mass_g: 2.6,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "688-2RS",
        series: BearingSeries::IsoMini,
        bore_mm: 8.0,
        od_mm: 16.0,
        width_mm: 5.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 1.61,
        static_c0_kn: 0.71,
        mass_g: 4.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearingSpec {
    pub sku: &'static str,
    pub series: BearingSeries,
    pub bore_mm: f32,
    pub od_mm: f32,
    pub width_mm: f32,
    pub shoulder_min_radial_mm: f32,
    pub dynamic_c_kn: f32,
    pub static_c0_kn: f32,
    pub mass_g: f32,
    pub shaft_fit: &'static str,
    pub housing_fit: &'static str,
}

pub const ISO_6700_BEARINGS: &[BearingSpec] = &[
    BearingSpec {
        sku: "6700-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 10.0,
        od_mm: 15.0,
        width_mm: 3.0,
        shoulder_min_radial_mm: 0.7,
        dynamic_c_kn: 0.85,
        static_c0_kn: 0.43,
        mass_g: 2.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6701-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 12.0,
        od_mm: 18.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 0.93,
        static_c0_kn: 0.53,
        mass_g: 3.2,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6702-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 15.0,
        od_mm: 21.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 0.94,
        static_c0_kn: 0.58,
        mass_g: 4.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6703-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 17.0,
        od_mm: 23.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 1.00,
        static_c0_kn: 0.66,
        mass_g: 4.5,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6704-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 20.0,
        od_mm: 27.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 1.04,
        static_c0_kn: 0.73,
        mass_g: 6.2,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6705-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 25.0,
        od_mm: 32.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 1.09,
        static_c0_kn: 0.84,
        mass_g: 7.5,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6706-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 30.0,
        od_mm: 37.0,
        width_mm: 4.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 1.14,
        static_c0_kn: 0.95,
        mass_g: 8.8,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6708-2RS",
        series: BearingSeries::Iso6700,
        bore_mm: 40.0,
        od_mm: 50.0,
        width_mm: 6.0,
        shoulder_min_radial_mm: 1.2,
        dynamic_c_kn: 2.51,
        static_c0_kn: 2.24,
        mass_g: 20.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
];

pub const ISO_6800_BEARINGS: &[BearingSpec] = &[
    BearingSpec {
        sku: "6800-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 10.0,
        od_mm: 19.0,
        width_mm: 5.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 1.72,
        static_c0_kn: 0.83,
        mass_g: 5.5,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6802-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 15.0,
        od_mm: 24.0,
        width_mm: 5.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 2.08,
        static_c0_kn: 1.25,
        mass_g: 7.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6804-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 20.0,
        od_mm: 32.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.3,
        dynamic_c_kn: 4.03,
        static_c0_kn: 2.45,
        mass_g: 18.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6805-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 25.0,
        od_mm: 37.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.3,
        dynamic_c_kn: 4.36,
        static_c0_kn: 2.60,
        mass_g: 22.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6806-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 30.0,
        od_mm: 42.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.4,
        dynamic_c_kn: 4.49,
        static_c0_kn: 2.90,
        mass_g: 26.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6807-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 35.0,
        od_mm: 47.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.4,
        dynamic_c_kn: 4.75,
        static_c0_kn: 3.20,
        mass_g: 30.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6808-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 40.0,
        od_mm: 52.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.4,
        dynamic_c_kn: 4.94,
        static_c0_kn: 3.45,
        mass_g: 34.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6809-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 45.0,
        od_mm: 58.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.5,
        dynamic_c_kn: 6.18,
        static_c0_kn: 4.30,
        mass_g: 42.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6810-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 50.0,
        od_mm: 65.0,
        width_mm: 7.0,
        shoulder_min_radial_mm: 1.5,
        dynamic_c_kn: 6.37,
        static_c0_kn: 4.55,
        mass_g: 52.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6811-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 55.0,
        od_mm: 72.0,
        width_mm: 9.0,
        shoulder_min_radial_mm: 1.7,
        dynamic_c_kn: 8.84,
        static_c0_kn: 6.20,
        mass_g: 82.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
    BearingSpec {
        sku: "6812-2RS",
        series: BearingSeries::Iso6800,
        bore_mm: 60.0,
        od_mm: 78.0,
        width_mm: 10.0,
        shoulder_min_radial_mm: 1.8,
        dynamic_c_kn: 11.40,
        static_c0_kn: 8.15,
        mass_g: 105.0,
        shaft_fit: "h6",
        housing_fit: "H7",
    },
];

pub const CROSSED_ROLLER_BEARINGS: &[BearingSpec] = &[
    BearingSpec {
        sku: "RA5008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 50.0,
        od_mm: 66.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 5.10,
        static_c0_kn: 7.19,
        mass_g: 80.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RA6008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 60.0,
        od_mm: 76.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 5.68,
        static_c0_kn: 8.68,
        mass_g: 95.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RA7008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 70.0,
        od_mm: 86.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 5.98,
        static_c0_kn: 9.80,
        mass_g: 110.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RA8008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 80.0,
        od_mm: 96.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 6.42,
        static_c0_kn: 11.20,
        mass_g: 130.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RA9008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 90.0,
        od_mm: 106.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 6.72,
        static_c0_kn: 12.60,
        mass_g: 145.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RA10008-UU",
        series: BearingSeries::CrossedRollerRa,
        bore_mm: 100.0,
        od_mm: 116.0,
        width_mm: 8.0,
        shoulder_min_radial_mm: 2.0,
        dynamic_c_kn: 7.15,
        static_c0_kn: 14.00,
        mass_g: 165.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB5013-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 50.0,
        od_mm: 80.0,
        width_mm: 13.0,
        shoulder_min_radial_mm: 2.8,
        dynamic_c_kn: 16.70,
        static_c0_kn: 20.90,
        mass_g: 270.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB6013-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 60.0,
        od_mm: 90.0,
        width_mm: 13.0,
        shoulder_min_radial_mm: 2.8,
        dynamic_c_kn: 18.00,
        static_c0_kn: 24.30,
        mass_g: 310.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB7013-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 70.0,
        od_mm: 100.0,
        width_mm: 13.0,
        shoulder_min_radial_mm: 2.8,
        dynamic_c_kn: 19.40,
        static_c0_kn: 27.70,
        mass_g: 350.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB8016-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 80.0,
        od_mm: 110.0,
        width_mm: 16.0,
        shoulder_min_radial_mm: 2.8,
        dynamic_c_kn: 27.30,
        static_c0_kn: 38.60,
        mass_g: 470.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB9016-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 90.0,
        od_mm: 120.0,
        width_mm: 16.0,
        shoulder_min_radial_mm: 2.8,
        dynamic_c_kn: 29.80,
        static_c0_kn: 45.00,
        mass_g: 540.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
    BearingSpec {
        sku: "RB10020-UU",
        series: BearingSeries::CrossedRollerRb,
        bore_mm: 100.0,
        od_mm: 130.0,
        width_mm: 20.0,
        shoulder_min_radial_mm: 3.0,
        dynamic_c_kn: 42.30,
        static_c0_kn: 62.60,
        mass_g: 780.0,
        shaft_fit: "h6",
        housing_fit: "J7",
    },
];

pub const NEEDLE_CUP_BEARINGS: &[BearingSpec] = &[
    BearingSpec {
        sku: "HK0609",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 6.0,
        od_mm: 10.0,
        width_mm: 9.0,
        shoulder_min_radial_mm: 0.7,
        dynamic_c_kn: 2.85,
        static_c0_kn: 2.65,
        mass_g: 2.2,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
    BearingSpec {
        sku: "HK0810",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 8.0,
        od_mm: 12.0,
        width_mm: 10.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 3.65,
        static_c0_kn: 3.75,
        mass_g: 3.1,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
    BearingSpec {
        sku: "HK1010",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 10.0,
        od_mm: 14.0,
        width_mm: 10.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 4.25,
        static_c0_kn: 4.80,
        mass_g: 4.1,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
    BearingSpec {
        sku: "HK1210",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 12.0,
        od_mm: 16.0,
        width_mm: 10.0,
        shoulder_min_radial_mm: 0.8,
        dynamic_c_kn: 4.80,
        static_c0_kn: 5.85,
        mass_g: 4.6,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
    BearingSpec {
        sku: "HK1412",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 14.0,
        od_mm: 20.0,
        width_mm: 12.0,
        shoulder_min_radial_mm: 0.9,
        dynamic_c_kn: 6.80,
        static_c0_kn: 7.90,
        mass_g: 8.6,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
    BearingSpec {
        sku: "HK1512",
        series: BearingSeries::NeedleCupHk,
        bore_mm: 15.0,
        od_mm: 21.0,
        width_mm: 12.0,
        shoulder_min_radial_mm: 1.0,
        dynamic_c_kn: 7.60,
        static_c0_kn: 9.15,
        mass_g: 10.5,
        shaft_fit: "h5",
        housing_fit: "N7",
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Din912ScrewSpec {
    pub label: &'static str,
    pub nominal_d_mm: f32,
    pub pitch_mm: f32,
    pub head_dia_mm: f32,
    pub head_height_mm: f32,
    pub clearance_h13_mm: f32,
    pub counterbore_dia_mm: f32,
    pub tap_drill_mm: f32,
    pub helicoil_tap_drill_mm: f32,
    pub heatset_bore_mm: f32,
    pub heatset_depth_mm: f32,
    pub unit_mass_g: f32,
}

pub const DIN_912_SCREWS: &[Din912ScrewSpec] = &[
    Din912ScrewSpec {
        label: "M2.5",
        nominal_d_mm: 2.5,
        pitch_mm: 0.45,
        head_dia_mm: 4.5,
        head_height_mm: 2.5,
        clearance_h13_mm: 2.9,
        counterbore_dia_mm: 5.5,
        tap_drill_mm: 2.05,
        helicoil_tap_drill_mm: 2.6,
        heatset_bore_mm: 3.3,
        heatset_depth_mm: 4.0,
        unit_mass_g: 0.45,
    },
    Din912ScrewSpec {
        label: "M3",
        nominal_d_mm: 3.0,
        pitch_mm: 0.50,
        head_dia_mm: 5.5,
        head_height_mm: 3.0,
        clearance_h13_mm: 3.4,
        counterbore_dia_mm: 6.5,
        tap_drill_mm: 2.5,
        helicoil_tap_drill_mm: 3.1,
        heatset_bore_mm: 4.0,
        heatset_depth_mm: 5.7,
        unit_mass_g: 0.85,
    },
    Din912ScrewSpec {
        label: "M4",
        nominal_d_mm: 4.0,
        pitch_mm: 0.70,
        head_dia_mm: 7.0,
        head_height_mm: 4.0,
        clearance_h13_mm: 4.5,
        counterbore_dia_mm: 8.0,
        tap_drill_mm: 3.3,
        helicoil_tap_drill_mm: 4.2,
        heatset_bore_mm: 5.6,
        heatset_depth_mm: 8.1,
        unit_mass_g: 1.75,
    },
    Din912ScrewSpec {
        label: "M5",
        nominal_d_mm: 5.0,
        pitch_mm: 0.80,
        head_dia_mm: 8.5,
        head_height_mm: 5.0,
        clearance_h13_mm: 5.5,
        counterbore_dia_mm: 10.0,
        tap_drill_mm: 4.2,
        helicoil_tap_drill_mm: 5.2,
        heatset_bore_mm: 6.4,
        heatset_depth_mm: 9.5,
        unit_mass_g: 3.20,
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Din6325PinSpec {
    pub diameter_mm: f32,
    pub lengths_mm: &'static [f32],
    pub press_fit_class: &'static str,
    pub slip_fit_class: &'static str,
}

pub const DIN_6325_PINS: &[Din6325PinSpec] = &[
    Din6325PinSpec {
        diameter_mm: 1.5,
        lengths_mm: &[4.0, 5.0, 6.0, 8.0, 10.0, 12.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 2.0,
        lengths_mm: &[4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 2.5,
        lengths_mm: &[4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 3.0,
        lengths_mm: &[
            6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0,
        ],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 4.0,
        lengths_mm: &[
            8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0,
        ],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 5.0,
        lengths_mm: &[10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 6.0,
        lengths_mm: &[12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 8.0,
        lengths_mm: &[12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 10.0,
        lengths_mm: &[14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 12.0,
        lengths_mm: &[14.0, 16.0, 18.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 14.0,
        lengths_mm: &[16.0, 20.0, 24.0, 28.0, 32.0, 40.0, 50.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
    Din6325PinSpec {
        diameter_mm: 16.0,
        lengths_mm: &[20.0, 24.0, 28.0, 32.0, 40.0, 50.0],
        press_fit_class: "m6",
        slip_fit_class: "h6",
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NeedleRollerSpec {
    pub diameter_mm: f32,
    pub lengths_mm: &'static [f32],
}

/// Standard DIN 5402 / ISO 3096 hardened 100Cr6 bearing-steel needle rollers for cycloidal pin rings.
pub const DIN_5402_NEEDLE_ROLLERS: &[NeedleRollerSpec] = &[
    NeedleRollerSpec {
        diameter_mm: 1.5,
        lengths_mm: &[5.8, 7.8, 9.8, 11.8, 13.8],
    },
    NeedleRollerSpec {
        diameter_mm: 2.0,
        lengths_mm: &[5.8, 7.8, 9.8, 11.8, 13.8, 15.8, 17.8, 19.8],
    },
    NeedleRollerSpec {
        diameter_mm: 2.5,
        lengths_mm: &[5.8, 7.8, 9.8, 11.8, 13.8, 15.8, 17.8, 19.8, 21.8],
    },
    NeedleRollerSpec {
        diameter_mm: 3.0,
        lengths_mm: &[7.8, 9.8, 11.8, 13.8, 15.8, 17.8, 19.8, 21.8, 23.8, 25.8],
    },
    NeedleRollerSpec {
        diameter_mm: 4.0,
        lengths_mm: &[7.8, 9.8, 11.8, 13.8, 15.8, 17.8, 19.8, 21.8, 23.8, 25.8],
    },
    NeedleRollerSpec {
        diameter_mm: 5.0,
        lengths_mm: &[9.8, 11.8, 13.8, 15.8, 17.8, 19.8, 21.8, 23.8, 25.8],
    },
    NeedleRollerSpec {
        diameter_mm: 6.0,
        lengths_mm: &[11.8, 13.8, 15.8, 17.8, 19.8, 21.8, 23.8, 25.8],
    },
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CirclipKind {
    Din471External,
    Din472Internal,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CirclipSpec {
    pub kind: CirclipKind,
    pub sku: &'static str,
    pub nominal_d_mm: f32,
    pub ring_thickness_mm: f32,
    pub groove_dia_mm: f32,
    pub groove_width_mm: f32,
    pub groove_depth_mm: f32,
}

impl CirclipSpec {
    /// Approximate spring-steel circlip mass (g) derived from ring dimensions and thickness.
    pub fn approx_mass_g(&self) -> f32 {
        let radial_band_mm = (self.nominal_d_mm * 0.065).clamp(1.0, 4.2);
        let r_mid_cm = 0.05 * self.nominal_d_mm;
        let area_cm2 = std::f32::consts::TAU * r_mid_cm * (radial_band_mm * 0.1) * 0.80;
        (area_cm2 * (self.ring_thickness_mm * 0.1) * 7.85).max(0.15)
    }
}

/// Approximate mass of a brass heat-set or stainless wire thread insert (g) by screw diameter.
pub fn insert_unit_mass_g(nominal_d_mm: f32) -> f32 {
    if nominal_d_mm <= 2.6 {
        0.35
    } else if nominal_d_mm <= 3.2 {
        0.55
    } else if nominal_d_mm <= 4.2 {
        0.95
    } else {
        1.45
    }
}

pub fn steel_pin_mass_g(dia_mm: f32, len_mm: f32) -> f32 {
    let r_cm = 0.05 * dia_mm.max(0.5);
    let l_cm = 0.1 * len_mm.max(0.5);
    std::f32::consts::PI * r_cm * r_cm * l_cm * 7.85
}

pub const DIN_471_EXTERNAL_CIRCLIPS: &[CirclipSpec] = &[
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-5",
        nominal_d_mm: 5.0,
        ring_thickness_mm: 0.6,
        groove_dia_mm: 4.8,
        groove_width_mm: 0.7,
        groove_depth_mm: 0.10,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-6",
        nominal_d_mm: 6.0,
        ring_thickness_mm: 0.7,
        groove_dia_mm: 5.7,
        groove_width_mm: 0.8,
        groove_depth_mm: 0.15,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-8",
        nominal_d_mm: 8.0,
        ring_thickness_mm: 0.8,
        groove_dia_mm: 7.6,
        groove_width_mm: 0.9,
        groove_depth_mm: 0.20,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-10",
        nominal_d_mm: 10.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 9.6,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.20,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-12",
        nominal_d_mm: 12.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 11.5,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-15",
        nominal_d_mm: 15.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 14.3,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.35,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-17",
        nominal_d_mm: 17.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 16.2,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.40,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-20",
        nominal_d_mm: 20.0,
        ring_thickness_mm: 1.2,
        groove_dia_mm: 19.0,
        groove_width_mm: 1.3,
        groove_depth_mm: 0.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-25",
        nominal_d_mm: 25.0,
        ring_thickness_mm: 1.2,
        groove_dia_mm: 23.9,
        groove_width_mm: 1.3,
        groove_depth_mm: 0.55,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-30",
        nominal_d_mm: 30.0,
        ring_thickness_mm: 1.5,
        groove_dia_mm: 28.6,
        groove_width_mm: 1.6,
        groove_depth_mm: 0.70,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-35",
        nominal_d_mm: 35.0,
        ring_thickness_mm: 1.5,
        groove_dia_mm: 33.0,
        groove_width_mm: 1.6,
        groove_depth_mm: 1.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-40",
        nominal_d_mm: 40.0,
        ring_thickness_mm: 1.75,
        groove_dia_mm: 37.5,
        groove_width_mm: 1.85,
        groove_depth_mm: 1.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-45",
        nominal_d_mm: 45.0,
        ring_thickness_mm: 1.75,
        groove_dia_mm: 42.5,
        groove_width_mm: 1.85,
        groove_depth_mm: 1.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-50",
        nominal_d_mm: 50.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 47.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-55",
        nominal_d_mm: 55.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 52.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din471External,
        sku: "DIN471-60",
        nominal_d_mm: 60.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 57.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
];

pub const DIN_472_INTERNAL_CIRCLIPS: &[CirclipSpec] = &[
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-15",
        nominal_d_mm: 15.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 15.7,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.35,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-20",
        nominal_d_mm: 20.0,
        ring_thickness_mm: 1.0,
        groove_dia_mm: 21.0,
        groove_width_mm: 1.1,
        groove_depth_mm: 0.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-24",
        nominal_d_mm: 24.0,
        ring_thickness_mm: 1.2,
        groove_dia_mm: 25.2,
        groove_width_mm: 1.3,
        groove_depth_mm: 0.60,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-30",
        nominal_d_mm: 30.0,
        ring_thickness_mm: 1.2,
        groove_dia_mm: 31.4,
        groove_width_mm: 1.3,
        groove_depth_mm: 0.70,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-32",
        nominal_d_mm: 32.0,
        ring_thickness_mm: 1.2,
        groove_dia_mm: 33.7,
        groove_width_mm: 1.3,
        groove_depth_mm: 0.85,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-37",
        nominal_d_mm: 37.0,
        ring_thickness_mm: 1.5,
        groove_dia_mm: 39.0,
        groove_width_mm: 1.6,
        groove_depth_mm: 1.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-40",
        nominal_d_mm: 40.0,
        ring_thickness_mm: 1.75,
        groove_dia_mm: 42.5,
        groove_width_mm: 1.85,
        groove_depth_mm: 1.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-42",
        nominal_d_mm: 42.0,
        ring_thickness_mm: 1.75,
        groove_dia_mm: 44.5,
        groove_width_mm: 1.85,
        groove_depth_mm: 1.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-47",
        nominal_d_mm: 47.0,
        ring_thickness_mm: 1.75,
        groove_dia_mm: 49.5,
        groove_width_mm: 1.85,
        groove_depth_mm: 1.25,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-50",
        nominal_d_mm: 50.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 53.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-52",
        nominal_d_mm: 52.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 55.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-58",
        nominal_d_mm: 58.0,
        ring_thickness_mm: 2.0,
        groove_dia_mm: 61.0,
        groove_width_mm: 2.15,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-65",
        nominal_d_mm: 65.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 68.0,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-66",
        nominal_d_mm: 66.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 69.0,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-72",
        nominal_d_mm: 72.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 75.0,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.50,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-76",
        nominal_d_mm: 76.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 79.2,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.60,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-78",
        nominal_d_mm: 78.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 81.2,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.60,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-80",
        nominal_d_mm: 80.0,
        ring_thickness_mm: 2.5,
        groove_dia_mm: 83.5,
        groove_width_mm: 2.65,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-86",
        nominal_d_mm: 86.0,
        ring_thickness_mm: 3.0,
        groove_dia_mm: 89.5,
        groove_width_mm: 3.15,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-90",
        nominal_d_mm: 90.0,
        ring_thickness_mm: 3.0,
        groove_dia_mm: 93.5,
        groove_width_mm: 3.15,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-95",
        nominal_d_mm: 95.0,
        ring_thickness_mm: 3.0,
        groove_dia_mm: 98.5,
        groove_width_mm: 3.15,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-96",
        nominal_d_mm: 96.0,
        ring_thickness_mm: 3.0,
        groove_dia_mm: 99.5,
        groove_width_mm: 3.15,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-100",
        nominal_d_mm: 100.0,
        ring_thickness_mm: 3.0,
        groove_dia_mm: 103.5,
        groove_width_mm: 3.15,
        groove_depth_mm: 1.75,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-106",
        nominal_d_mm: 106.0,
        ring_thickness_mm: 4.0,
        groove_dia_mm: 110.0,
        groove_width_mm: 4.15,
        groove_depth_mm: 2.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-110",
        nominal_d_mm: 110.0,
        ring_thickness_mm: 4.0,
        groove_dia_mm: 114.0,
        groove_width_mm: 4.15,
        groove_depth_mm: 2.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-116",
        nominal_d_mm: 116.0,
        ring_thickness_mm: 4.0,
        groove_dia_mm: 120.0,
        groove_width_mm: 4.15,
        groove_depth_mm: 2.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-120",
        nominal_d_mm: 120.0,
        ring_thickness_mm: 4.0,
        groove_dia_mm: 124.0,
        groove_width_mm: 4.15,
        groove_depth_mm: 2.00,
    },
    CirclipSpec {
        kind: CirclipKind::Din472Internal,
        sku: "DIN472-130",
        nominal_d_mm: 130.0,
        ring_thickness_mm: 4.0,
        groove_dia_mm: 134.0,
        groove_width_mm: 4.15,
        groove_depth_mm: 2.00,
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FramelessMotorKit {
    pub sku: &'static str,
    pub od_mm: f32,
    pub through_bore_mm: f32,
    pub height_mm: f32,
    pub slot_count: u32,
    pub pole_pairs: u32,
    pub kv_rpm_per_v: f32,
    pub phase_resistance_ohm: f32,
    pub phase_inductance_uh: f32,
    pub cont_current_a: f32,
    pub peak_current_a: f32,
    pub mass_g: f32,
}

pub const FRAMELESS_MOTOR_KITS: &[FramelessMotorKit] = &[
    FramelessMotorKit {
        sku: "CubeMars-RI60",
        od_mm: 60.0,
        through_bore_mm: 30.0,
        height_mm: 23.0,
        slot_count: 24,
        pole_pairs: 14,
        kv_rpm_per_v: 130.0,
        phase_resistance_ohm: 0.14,
        phase_inductance_uh: 95.0,
        cont_current_a: 12.0,
        peak_current_a: 30.0,
        mass_g: 175.0,
    },
    FramelessMotorKit {
        sku: "CubeMars-RI70",
        od_mm: 76.0,
        through_bore_mm: 38.0,
        height_mm: 24.0,
        slot_count: 36,
        pole_pairs: 21,
        kv_rpm_per_v: 100.0,
        phase_resistance_ohm: 0.095,
        phase_inductance_uh: 140.0,
        cont_current_a: 18.0,
        peak_current_a: 45.0,
        mass_g: 265.0,
    },
    FramelessMotorKit {
        sku: "CubeMars-RI80-V2",
        od_mm: 85.0,
        through_bore_mm: 40.5,
        height_mm: 27.0,
        slot_count: 36,
        pole_pairs: 21,
        kv_rpm_per_v: 85.0,
        phase_resistance_ohm: 0.08,
        phase_inductance_uh: 165.0,
        cont_current_a: 24.0,
        peak_current_a: 60.0,
        mass_g: 365.0,
    },
    FramelessMotorKit {
        sku: "CubeMars-RI85-PH",
        od_mm: 85.0,
        through_bore_mm: 52.0,
        height_mm: 32.0,
        slot_count: 36,
        pole_pairs: 21,
        kv_rpm_per_v: 75.0,
        phase_resistance_ohm: 0.072,
        phase_inductance_uh: 185.0,
        cont_current_a: 26.0,
        peak_current_a: 68.0,
        mass_g: 420.0,
    },
    FramelessMotorKit {
        sku: "CubeMars-RI100",
        od_mm: 104.0,
        through_bore_mm: 45.0,
        height_mm: 26.0,
        slot_count: 36,
        pole_pairs: 21,
        kv_rpm_per_v: 62.0,
        phase_resistance_ohm: 0.055,
        phase_inductance_uh: 210.0,
        cont_current_a: 32.0,
        peak_current_a: 85.0,
        mass_g: 560.0,
    },
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResolvedThreadPrep {
    IsoDirectTap,
    HelicoilInsert,
    HeatSetBrassInsert,
}

impl ResolvedThreadPrep {
    pub fn label(self) -> &'static str {
        match self {
            Self::IsoDirectTap => "ISO Direct M-Tap",
            Self::HelicoilInsert => "Helicoil STI Insert",
            Self::HeatSetBrassInsert => "Ruthex / CNC Kitchen Brass Insert",
        }
    }
}

pub fn effective_thread_prep(design: &ActuatorDesign) -> ResolvedThreadPrep {
    match design.manufacturing.thread_prep {
        ThreadPrep::AutoFromMaterial => match design.housing_material {
            MaterialPreset::CarbonNylonPA12 | MaterialPreset::Petg => {
                ResolvedThreadPrep::HeatSetBrassInsert
            }
            MaterialPreset::Aluminum7075 | MaterialPreset::Steel4140 => {
                ResolvedThreadPrep::IsoDirectTap
            }
        },
        ThreadPrep::IsoDirectTap => ResolvedThreadPrep::IsoDirectTap,
        ThreadPrep::HelicoilInsert => ResolvedThreadPrep::HelicoilInsert,
        ThreadPrep::HeatSetBrassInsert => ResolvedThreadPrep::HeatSetBrassInsert,
    }
}

pub fn screw_hole_spec(screw: &Din912ScrewSpec, prep: ResolvedThreadPrep) -> (f32, &'static str) {
    match prep {
        ResolvedThreadPrep::IsoDirectTap => (screw.tap_drill_mm, "ISO 239 Tap Drill + 6H Tap"),
        ResolvedThreadPrep::HelicoilInsert => (
            screw.helicoil_tap_drill_mm,
            "Helicoil STI Tap + Wire Insert",
        ),
        ResolvedThreadPrep::HeatSetBrassInsert => {
            (screw.heatset_bore_mm, "Press-Solder Heat-Set Brass Insert")
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedCotsBom {
    pub main_output_bearing: &'static BearingSpec,
    pub rotor_bearing: &'static BearingSpec,
    pub planet_or_cam_bearing: &'static BearingSpec,
    pub planet_or_cam_bearing_count: u32,
    pub housing_bolt: &'static Din912ScrewSpec,
    pub housing_bolt_length_mm: f32,
    pub output_bolt: &'static Din912ScrewSpec,
    pub output_bolt_length_mm: f32,
    pub ring_bolt: &'static Din912ScrewSpec,
    pub ring_bolt_length_mm: f32,
    pub pcb_mount_screw: &'static Din912ScrewSpec,
    pub pcb_mount_screw_length_mm: f32,
    pub coupler_screw: &'static Din912ScrewSpec,
    pub coupler_screw_length_mm: f32,
    pub coupler_shear_pin: &'static Din6325PinSpec,
    pub coupler_shear_pin_length_mm: f32,
    pub dowel_pin: &'static Din6325PinSpec,
    pub dowel_pin_length_mm: f32,
    pub planet_or_output_pin: &'static Din6325PinSpec,
    pub planet_or_output_pin_length_mm: f32,
    pub cycloidal_ring_roller: &'static NeedleRollerSpec,
    pub cycloidal_ring_roller_length_mm: f32,
    pub planet_pin_eclip: &'static Din6799EClipSpec,
    pub rotor_shaft_circlip: &'static CirclipSpec,
    pub housing_bore_circlip: &'static CirclipSpec,
    pub output_lip_seal: &'static SealSpec,
    pub rotor_block_magnet: &'static N52shMagnetBlockSpec,
    pub encoder_magnet: &'static EncoderDiscMagnetSpec,
    pub frameless_kit: Option<&'static FramelessMotorKit>,
    pub encoder_target_magnet: String,
    pub recommended_awg: u32,
    pub recommended_strands: u32,
    pub recommended_turns_per_coil: u32,
}

impl ResolvedCotsBom {
    pub fn bearing_total_mass_g(&self) -> f32 {
        self.main_output_bearing.mass_g
            + self.rotor_bearing.mass_g
            + self.planet_or_cam_bearing.mass_g * self.planet_or_cam_bearing_count as f32
    }

    pub fn fastener_total_mass_g(
        &self,
        mounting_bolts: u32,
        output_bolts: u32,
        ring_bolts: u32,
        has_coupler: bool,
        alignment_pins: u32,
        is_planetary: bool,
    ) -> f32 {
        let eclip_mass = if is_planetary {
            self.planet_pin_eclip.mass_g * self.planet_or_cam_bearing_count as f32
        } else {
            0.0
        };
        let coupler_mass = if has_coupler {
            self.coupler_screw.unit_mass_g * 4.0
                + steel_pin_mass_g(
                    self.coupler_shear_pin.diameter_mm,
                    self.coupler_shear_pin_length_mm,
                ) * 2.0
        } else {
            0.0
        };
        self.housing_bolt.unit_mass_g * mounting_bolts as f32
            + self.output_bolt.unit_mass_g * output_bolts as f32
            + self.ring_bolt.unit_mass_g * ring_bolts as f32
            + coupler_mass
            + steel_pin_mass_g(self.dowel_pin.diameter_mm, self.dowel_pin_length_mm)
                * alignment_pins as f32
            + self.housing_bore_circlip.approx_mass_g()
            + self.rotor_shaft_circlip.approx_mass_g()
            + eclip_mass
            + self.output_lip_seal.mass_g
            + self.encoder_magnet.mass_g
    }
}

pub fn snap_screw_length_mm(target_mm: f32) -> f32 {
    ISO_4762_SCREW_LENGTHS_MM
        .iter()
        .copied()
        .min_by(|a, b| (a - target_mm).abs().total_cmp(&(b - target_mm).abs()))
        .unwrap_or(10.0)
}

pub fn nearest_n52sh_block_magnet(
    target_len_mm: f32,
    pole_pitch_mm: f32,
    target_thick_mm: f32,
) -> &'static N52shMagnetBlockSpec {
    let max_w = (pole_pitch_mm * 0.90).max(2.5);
    N52SH_BLOCK_MAGNETS
        .iter()
        .min_by(|a, b| {
            let len_pen_a = if a.length_mm > target_len_mm + 0.4 {
                60.0 + (a.length_mm - target_len_mm) * 3.0
            } else {
                (target_len_mm - a.length_mm).abs() * 1.4
            };
            let len_pen_b = if b.length_mm > target_len_mm + 0.4 {
                60.0 + (b.length_mm - target_len_mm) * 3.0
            } else {
                (target_len_mm - b.length_mm).abs() * 1.4
            };
            let pen_a = if a.width_mm > max_w { 45.0 } else { 0.0 }
                + len_pen_a
                + (a.thickness_mm - target_thick_mm).abs() * 4.5
                + (a.width_mm - pole_pitch_mm * 0.72).abs();
            let pen_b = if b.width_mm > max_w { 45.0 } else { 0.0 }
                + len_pen_b
                + (b.thickness_mm - target_thick_mm).abs() * 4.5
                + (b.width_mm - pole_pitch_mm * 0.72).abs();
            pen_a.total_cmp(&pen_b)
        })
        .unwrap_or(&N52SH_BLOCK_MAGNETS[6])
}

pub fn nearest_encoder_magnet(target_dia_mm: f32) -> &'static EncoderDiscMagnetSpec {
    ENCODER_DISC_MAGNETS
        .iter()
        .min_by(|a, b| {
            (a.diameter_mm - target_dia_mm)
                .abs()
                .total_cmp(&(b.diameter_mm - target_dia_mm).abs())
        })
        .unwrap_or(&ENCODER_DISC_MAGNETS[1])
}

pub fn nearest_din5402_roller(dia_mm: f32) -> &'static NeedleRollerSpec {
    DIN_5402_NEEDLE_ROLLERS
        .iter()
        .min_by(|a, b| {
            (a.diameter_mm - dia_mm)
                .abs()
                .total_cmp(&(b.diameter_mm - dia_mm).abs())
        })
        .unwrap_or(&DIN_5402_NEEDLE_ROLLERS[3])
}

pub fn snap_needle_roller_length(spec: &'static NeedleRollerSpec, max_len_mm: f32) -> f32 {
    spec.lengths_mm
        .iter()
        .copied()
        .filter(|&l| l <= max_len_mm + 0.05)
        .max_by(|a, b| a.total_cmp(b))
        .unwrap_or_else(|| {
            spec.lengths_mm
                .iter()
                .copied()
                .min_by(|a, b| (a - max_len_mm).abs().total_cmp(&(b - max_len_mm).abs()))
                .unwrap_or(9.8)
        })
}

pub fn nearest_shaft_seal(shaft_od_mm: f32, housing_id_mm: f32) -> &'static SealSpec {
    SHAFT_SEALS
        .iter()
        .min_by(|a, b| {
            let pen_a = (a.bore_mm - shaft_od_mm).abs() * 2.5
                + (a.od_mm - housing_id_mm).abs()
                + if a.od_mm > housing_id_mm + 0.1 {
                    80.0
                } else {
                    0.0
                };
            let pen_b = (b.bore_mm - shaft_od_mm).abs() * 2.5
                + (b.od_mm - housing_id_mm).abs()
                + if b.od_mm > housing_id_mm + 0.1 {
                    80.0
                } else {
                    0.0
                };
            pen_a.total_cmp(&pen_b)
        })
        .unwrap_or(&SHAFT_SEALS[3])
}

pub fn nearest_din6799_eclip(pin_dia_mm: f32) -> &'static Din6799EClipSpec {
    DIN_6799_E_CLIPS
        .iter()
        .min_by(|a, b| {
            (a.nominal_shaft_d_mm - pin_dia_mm)
                .abs()
                .total_cmp(&(b.nominal_shaft_d_mm - pin_dia_mm).abs())
        })
        .unwrap_or(&DIN_6799_E_CLIPS[2])
}

pub fn nearest_din912(dia_mm: f32) -> &'static Din912ScrewSpec {
    DIN_912_SCREWS
        .iter()
        .min_by(|a, b| {
            (a.nominal_d_mm - dia_mm)
                .abs()
                .total_cmp(&(b.nominal_d_mm - dia_mm).abs())
        })
        .unwrap_or(&DIN_912_SCREWS[1])
}

pub fn nearest_din6325_pin(dia_mm: f32) -> &'static Din6325PinSpec {
    DIN_6325_PINS
        .iter()
        .min_by(|a, b| {
            (a.diameter_mm - dia_mm)
                .abs()
                .total_cmp(&(b.diameter_mm - dia_mm).abs())
        })
        .unwrap_or(&DIN_6325_PINS[2])
}

pub fn snap_pin_length(spec: &'static Din6325PinSpec, target_len_mm: f32) -> f32 {
    spec.lengths_mm
        .iter()
        .copied()
        .min_by(|a, b| {
            (a - target_len_mm)
                .abs()
                .total_cmp(&(b - target_len_mm).abs())
        })
        .unwrap_or(10.0)
}

pub fn nearest_thin_or_crossed_bearing(
    target_od_mm: f32,
    prefer_crossed: bool,
) -> &'static BearingSpec {
    nearest_thin_or_crossed_bearing_for_bore(target_od_mm, 0.0, prefer_crossed)
}

pub fn nearest_thin_or_crossed_bearing_for_bore(
    target_od_mm: f32,
    min_bore_mm: f32,
    prefer_crossed: bool,
) -> &'static BearingSpec {
    if prefer_crossed && target_od_mm >= 65.5 {
        // Prefer a crossed-roller bearing fitting <= target_od_mm AND clearing min_bore_mm cleanly
        if let Some(best_cr) = CROSSED_ROLLER_BEARINGS
            .iter()
            .filter(|b| b.od_mm <= target_od_mm + 0.25 && b.bore_mm >= min_bore_mm)
            .min_by(|a, b| {
                // Favor largest bore / closest OD so carrier pins & bolts have generous radial margin
                let sa = (target_od_mm - a.od_mm) + (a.bore_mm - b.bore_mm).min(0.0).abs() * 0.2;
                let sb = (target_od_mm - b.od_mm) + (b.bore_mm - a.bore_mm).min(0.0).abs() * 0.2;
                sa.total_cmp(&sb)
            })
        {
            return best_cr;
        }
        if let Some(best_cr) = CROSSED_ROLLER_BEARINGS
            .iter()
            .filter(|b| b.od_mm <= target_od_mm + 0.25)
            .min_by(|a, b| (target_od_mm - a.od_mm).total_cmp(&(target_od_mm - b.od_mm)))
        {
            return best_cr;
        }
    }
    ISO_6800_BEARINGS
        .iter()
        .chain(ISO_6700_BEARINGS.iter())
        .min_by(|a, b| {
            let da = (a.od_mm - target_od_mm).abs()
                + if a.od_mm > target_od_mm + 0.25 {
                    50.0
                } else {
                    0.0
                }
                + if a.bore_mm < min_bore_mm { 15.0 } else { 0.0 };
            let db = (b.od_mm - target_od_mm).abs()
                + if b.od_mm > target_od_mm + 0.25 {
                    50.0
                } else {
                    0.0
                }
                + if b.bore_mm < min_bore_mm { 15.0 } else { 0.0 };
            da.total_cmp(&db)
        })
        .unwrap_or(&ISO_6800_BEARINGS[6])
}

pub fn nearest_rotor_bearing(target_bore_mm: f32, max_od_mm: f32) -> &'static BearingSpec {
    ISO_MINI_BEARINGS
        .iter()
        .chain(ISO_6700_BEARINGS.iter())
        .chain(ISO_6800_BEARINGS.iter())
        .filter(|b| b.od_mm <= max_od_mm.max(10.5))
        .min_by(|a, b| {
            (a.bore_mm - target_bore_mm)
                .abs()
                .total_cmp(&(b.bore_mm - target_bore_mm).abs())
        })
        .unwrap_or(&ISO_MINI_BEARINGS[0])
}

pub fn nearest_planet_or_cam_bearing(
    target_od_mm: f32,
    avail_width_mm: f32,
) -> &'static BearingSpec {
    NEEDLE_CUP_BEARINGS
        .iter()
        .filter(|b| b.width_mm <= avail_width_mm + 1.2)
        .chain(ISO_6700_BEARINGS.iter())
        .min_by(|a, b| {
            (a.od_mm - target_od_mm)
                .abs()
                .total_cmp(&(b.od_mm - target_od_mm).abs())
        })
        .unwrap_or(&NEEDLE_CUP_BEARINGS[3])
}

pub fn nearest_din471_circlip(shaft_dia_mm: f32) -> &'static CirclipSpec {
    DIN_471_EXTERNAL_CIRCLIPS
        .iter()
        .min_by(|a, b| {
            (a.nominal_d_mm - shaft_dia_mm)
                .abs()
                .total_cmp(&(b.nominal_d_mm - shaft_dia_mm).abs())
        })
        .unwrap_or(&DIN_471_EXTERNAL_CIRCLIPS[0])
}

pub fn nearest_din472_circlip(bore_dia_mm: f32) -> &'static CirclipSpec {
    DIN_472_INTERNAL_CIRCLIPS
        .iter()
        .min_by(|a, b| {
            (a.nominal_d_mm - bore_dia_mm)
                .abs()
                .total_cmp(&(b.nominal_d_mm - bore_dia_mm).abs())
        })
        .unwrap_or(&DIN_472_INTERNAL_CIRCLIPS[4])
}

pub fn nearest_frameless_kit(stator_od_mm: f32) -> &'static FramelessMotorKit {
    FRAMELESS_MOTOR_KITS
        .iter()
        .min_by(|a, b| {
            (a.od_mm - stator_od_mm)
                .abs()
                .total_cmp(&(b.od_mm - stator_od_mm).abs())
        })
        .unwrap_or(&FRAMELESS_MOTOR_KITS[1])
}

pub fn find_frameless_kit(sku: &str) -> Option<&'static FramelessMotorKit> {
    FRAMELESS_MOTOR_KITS.iter().find(|k| k.sku == sku)
}

/// Deterministic resolver binding the active actuator geometry to standard COTS hardware,
/// reusing a precomputed `EmagAnalysis` so `analyze_stator_emag` is never duplicated.
pub fn resolve_cots_bom_with_emag(
    design: &ActuatorDesign,
    housing_id_mm: f32,
    emag: &super::emag::EmagAnalysis,
) -> ResolvedCotsBom {
    let housing_bolt = nearest_din912(design.housing.mounting_bolt_dia_mm);
    let output_bolt = nearest_din912(design.housing.output_bolt_dia_mm);
    let ring_wall_est =
        0.5 * (housing_id_mm - (design.gearbox.min_housing_id_mm() - 1.0)).max(2.0);
    let ring_bolt = if ring_wall_est >= 7.5 {
        &DIN_912_SCREWS[2] // M4
    } else if ring_wall_est >= 5.2 {
        &DIN_912_SCREWS[1] // M3
    } else {
        &DIN_912_SCREWS[0] // M2.5
    };
    let pcb_mount_screw = &DIN_912_SCREWS[0]; // M2.5
    let peak_motor_torque_nm = design.motor.peak_current_a * design.motor.kt_nm_per_a();
    let coupler_screw = if design.gearbox.input_bore_mm() >= 14.0 && peak_motor_torque_nm >= 12.0 {
        &DIN_912_SCREWS[2] // M4
    } else if design.gearbox.input_bore_mm() >= 8.0 || peak_motor_torque_nm >= 3.5 {
        &DIN_912_SCREWS[1] // M3
    } else {
        &DIN_912_SCREWS[0] // M2.5
    };

    let min_carrier_bore_mm = match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let orbit_r = g.carrier_orbit_radius_mm();
            2.0 * (orbit_r + 0.5 * g.planet_bore_mm + 1.2)
        }
        GearboxSpec::Cycloidal(c) => c.output_pin_circle_mm + c.output_pin_dia_mm + 2.4,
    };
    let main_output_bearing = nearest_thin_or_crossed_bearing_for_bore(
        (housing_id_mm - 1.4).max(24.0),
        min_carrier_bore_mm,
        true,
    );
    let max_rotor_brg_od = (design.motor.effective_inner_bore_mm() - 1.8).max(10.5);
    let rotor_bearing =
        nearest_rotor_bearing(design.gearbox.input_bore_mm() + 3.0, max_rotor_brg_od);

    let (planet_or_cam_bearing, planet_or_cam_bearing_count, raw_pin_dia, raw_pin_len) =
        match &design.gearbox {
            GearboxSpec::Planetary(g) => {
                let brg = nearest_planet_or_cam_bearing(g.planet_bore_mm, g.face_width_mm);
                let len = g.face_width_mm + design.housing.flange_thickness_mm * 0.85;
                (brg, g.num_planets.max(1), brg.bore_mm, len)
            }
            GearboxSpec::Cycloidal(c) => {
                let brg = nearest_planet_or_cam_bearing(c.cam_bearing_od_mm, c.disc_thickness_mm);
                let len = c.total_stack_width_mm() + design.housing.flange_thickness_mm * 0.85;
                (brg, c.disc_count.clamp(1, 2), c.output_pin_dia_mm, len)
            }
        };

    let planet_or_output_pin = nearest_din6325_pin(raw_pin_dia);
    let planet_or_output_pin_length_mm = snap_pin_length(planet_or_output_pin, raw_pin_len);

    let (cycloidal_ring_roller, cycloidal_ring_roller_length_mm) = match &design.gearbox {
        GearboxSpec::Cycloidal(c) => {
            let roller = nearest_din5402_roller(c.roller_radius_mm * 2.0);
            let len = snap_needle_roller_length(roller, (c.total_stack_width_mm() - 0.1).max(4.0));
            (roller, len)
        }
        GearboxSpec::Planetary(_) => (&DIN_5402_NEEDLE_ROLLERS[2], 9.8),
    };

    let dowel_target_d = (design.housing.flange_thickness_mm * 0.58)
        .min(design.housing.wall_thickness_mm * 0.58)
        .clamp(2.0, 4.0);
    let dowel_pin = nearest_din6325_pin(dowel_target_d);
    let dowel_pin_length_mm =
        snap_pin_length(dowel_pin, design.housing.flange_thickness_mm + 4.5);

    let coupler_shear_pin = nearest_din6325_pin(dowel_pin.diameter_mm.min(2.5));
    let coupler_shear_pin_length_mm =
        snap_pin_length(coupler_shear_pin, (2.4 + design.housing.axial_clearance_mm).max(4.0));

    let rotor_shaft_circlip = nearest_din471_circlip(rotor_bearing.bore_mm);
    let housing_bore_circlip = nearest_din472_circlip(main_output_bearing.od_mm);
    let planet_pin_eclip = nearest_din6799_eclip(planet_or_output_pin.diameter_mm);
    let output_lip_seal =
        nearest_shaft_seal(main_output_bearing.bore_mm, main_output_bearing.od_mm);

    let pole_count = (design.motor.pole_pairs.clamp(6, 24) * 2) as usize;
    let mag_ir = (0.5 * design.motor.stator_od_mm + BEARINGS_MAGNET_GAP_DEFAULT_MM).max(4.0);
    let pole_pitch_mm = std::f32::consts::TAU * mag_ir / pole_count as f32;
    let rad_span = (0.5 * (design.motor.stator_od_mm - design.motor.stator_id_mm)).max(4.0);
    let target_mag_t = (rad_span * 0.16).clamp(1.5, 3.0);
    let rotor_block_magnet =
        nearest_n52sh_block_magnet(design.motor.stator_height_mm, pole_pitch_mm, target_mag_t);
    let encoder_magnet = nearest_encoder_magnet(design.manufacturing.encoder_magnet_dia_mm);

    let housing_bolt_length_mm = snap_screw_length_mm(design.housing.flange_thickness_mm + 7.5);
    let output_bolt_length_mm = snap_screw_length_mm(design.housing.flange_thickness_mm + 5.5);
    let ring_bolt_length_mm = snap_screw_length_mm(design.gearbox.face_width_total_mm() + 5.0);
    let pcb_mount_screw_length_mm = snap_screw_length_mm(6.0);
    let coupler_screw_length_mm = snap_screw_length_mm(6.0 + design.housing.axial_clearance_mm);

    let frameless_kit = match &design.manufacturing.motor_source {
        MotorSourceMode::FramelessCotsKit { kit_sku } => find_frameless_kit(kit_sku)
            .or_else(|| Some(nearest_frameless_kit(design.motor.stator_od_mm))),
        MotorSourceMode::CustomLaminationDxf => None,
    };

    let recommended_awg = emag.wire_spec.awg;
    let recommended_strands = emag.strands_in_hand;
    let recommended_turns_per_coil = emag.turns_per_coil;

    ResolvedCotsBom {
        main_output_bearing,
        rotor_bearing,
        planet_or_cam_bearing,
        planet_or_cam_bearing_count,
        housing_bolt,
        housing_bolt_length_mm,
        output_bolt,
        output_bolt_length_mm,
        ring_bolt,
        ring_bolt_length_mm,
        pcb_mount_screw,
        pcb_mount_screw_length_mm,
        coupler_screw,
        coupler_screw_length_mm,
        coupler_shear_pin,
        coupler_shear_pin_length_mm,
        dowel_pin,
        dowel_pin_length_mm,
        planet_or_output_pin,
        planet_or_output_pin_length_mm,
        cycloidal_ring_roller,
        cycloidal_ring_roller_length_mm,
        planet_pin_eclip,
        rotor_shaft_circlip,
        housing_bore_circlip,
        output_lip_seal,
        rotor_block_magnet,
        encoder_magnet,
        frameless_kit,
        encoder_target_magnet: format!(
            "{} (N52 Diametric Disc Ø{:.1}x{:.1} mm)",
            encoder_magnet.sku, encoder_magnet.diameter_mm, encoder_magnet.thickness_mm
        ),
        recommended_awg,
        recommended_strands,
        recommended_turns_per_coil,
    }
}

/// Convenience wrapper computing `EmagAnalysis` on demand when not already available.
pub fn resolve_cots_bom(design: &ActuatorDesign, housing_id_mm: f32) -> ResolvedCotsBom {
    let emag = super::emag::analyze_stator_emag(design);
    resolve_cots_bom_with_emag(design, housing_id_mm, &emag)
}
