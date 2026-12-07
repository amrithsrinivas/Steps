use std::fmt::Write;

use crate::design::{
    ActuatorDesign, GearboxSpec, MotorSourceMode, ResolvedThreadPrep, ValidationReport,
    effective_thread_prep, insert_unit_mass_g, screw_hole_spec, validate_design,
};
use crate::geometry::pcb::pcb_mechanical_layout_with_cots;

fn csv_escape(s: &str) -> String {
    if s.contains(',') || s.contains('"') || s.contains('\n') {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn steel_cylinder_mass_g(dia_mm: f32, len_mm: f32) -> f32 {
    let r_cm = 0.05 * dia_mm.max(0.5);
    let l_cm = 0.1 * len_mm.max(0.5);
    std::f32::consts::PI * r_cm * r_cm * l_cm * 7.85
}

/// Generate a complete Make-vs-Buy BOM CSV (custom manufactured drawings/STEP parts + stocked COTS hardware SKUs).
pub fn format_cots_bom_csv(design: &ActuatorDesign) -> String {
    let report = validate_design(design);
    format_cots_bom_csv_with_report(design, &report)
}

/// Zero-redundant-validation BOM CSV generator reusing a cached `ValidationReport`.
pub fn format_cots_bom_csv_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
) -> String {
    let cots = &report.cots;
    let h = &design.housing;
    let m = &design.motor;
    let prep = effective_thread_prep(design);
    let pm = design.manufacturing.effective_part_processes();

    let mut csv = String::with_capacity(6144);
    let _ = writeln!(
        csv,
        "Item,Source_Class,Subassembly_Role,Standard_SKU_Or_Part,Qty,Key_Dimensions,Unit_Mass_g,Notes"
    );

    let mut item = 1usize;
    let mut row =
        |cat: &str, role: &str, sku: &str, qty: u32, dim: &str, mass: f32, notes: &str| {
            let _ = writeln!(
                csv,
                "{},{},{},{},{},{},{:.2},{}",
                item,
                csv_escape(cat),
                csv_escape(role),
                csv_escape(sku),
                qty,
                csv_escape(dim),
                mass,
                csv_escape(notes)
            );
            item += 1;
        };

    // 0. Custom Manufactured Parts (`MAKE`)
    let (gear_qty, in_name, out_name) = match &design.gearbox {
        GearboxSpec::Planetary(g) => (g.num_planets.max(1), "sun_gear", "planet_gear"),
        GearboxSpec::Cycloidal(c) => (
            c.disc_count.clamp(1, 2),
            "sun_gear (eccentric_cam)",
            "planet_gear (cycloidal_disc)",
        ),
    };
    let single_gear_g = if gear_qty > 0 {
        report.mass.planets_total_g / gear_qty as f32
    } else {
        report.mass.planets_total_g
    };
    // Subtract COTS pin/roller masses that are itemized as separate BUY rows below so BOM sums never double-count
    let (pin_role, pin_qty) = match &design.gearbox {
        GearboxSpec::Planetary(g) => ("Planet Carrier Pins", g.num_planets.max(1)),
        GearboxSpec::Cycloidal(c) => ("Cycloid Output Drive Pins", c.output_pin_count.max(3)),
    };
    let carrier_pin_unit_g = steel_cylinder_mass_g(
        cots.planet_or_output_pin.diameter_mm,
        cots.planet_or_output_pin_length_mm,
    );
    let carrier_plate_only_g =
        (report.mass.carrier_g - carrier_pin_unit_g * pin_qty as f32).max(1.0);
    let cyc_roller_total_g = match &design.gearbox {
        GearboxSpec::Cycloidal(c) => {
            steel_cylinder_mass_g(
                cots.cycloidal_ring_roller.diameter_mm,
                cots.cycloidal_ring_roller_length_mm,
            ) * c.pin_count as f32
        }
        _ => 0.0,
    };
    let housing_barrel_only_g = if design.manufacturing.split_ring_housing {
        report.mass.ring_housing_g
    } else {
        (report.mass.ring_housing_g - cyc_roller_total_g).max(1.0)
    };
    let ring_insert_only_g = (report.mass.ring_gear_insert_g - cyc_roller_total_g).max(0.5);

    row(
        "MAKE (Custom Fab)",
        "Housing Barrel",
        "motor_housing_barrel (.step/.svg)",
        1,
        &format!(
            "OD {:.1} x ID {:.1} mm",
            report.dims.housing_od_mm, report.dims.housing_id_mm
        ),
        housing_barrel_only_g,
        &format!(
            "{} | {}",
            design.housing_material.label(),
            pm.ring_housing.label()
        ),
    );
    if design.manufacturing.split_ring_housing {
        row(
            "MAKE (Custom Fab)",
            "Ring Gear / Pin Ring Insert",
            "ring_gear_insert (.step/.dxf/.svg)",
            1,
            &format!("Thick {:.1} mm", design.gearbox.face_width_total_mm()),
            ring_insert_only_g,
            &format!(
                "{} | {}",
                design.gear_material.label(),
                pm.ring_insert.label()
            ),
        );
    }
    row(
        "MAKE (Custom Fab)",
        "Output Carrier / Pin Flange",
        "planet_carrier (.step/.svg)",
        1,
        &format!("h6 Journal Ø{:.1} mm", cots.main_output_bearing.bore_mm),
        carrier_plate_only_g,
        &format!(
            "{} | {}",
            design.carrier_material.label(),
            pm.planet_carrier.label()
        ),
    );
    row(
        "MAKE (Custom Fab)",
        "Input Sun Gear / Eccentric Cam",
        &format!("{in_name} (.step/.svg)"),
        1,
        &format!("Bore Ø{:.1} mm H7", design.gearbox.input_bore_mm()),
        report.mass.sun_gear_g,
        &format!(
            "{} | {}",
            design.gear_material.label(),
            pm.sun_or_cam.label()
        ),
    );
    let part_thick = match &design.gearbox {
        GearboxSpec::Planetary(g) => g.face_width_mm,
        GearboxSpec::Cycloidal(c) => c.disc_thickness_mm,
    };
    row(
        "MAKE (Custom Fab)",
        "Planet Gears / Cycloidal Discs",
        &format!("{out_name} (.step/.dxf/.svg)"),
        gear_qty,
        &format!(
            "Thick {:.1} mm/ea, Bore Ø{:.1} mm",
            part_thick, cots.planet_or_cam_bearing.od_mm
        ),
        single_gear_g,
        &format!(
            "{} | {}",
            design.gear_material.label(),
            pm.planet_or_disc.label()
        ),
    );
    if !design.manufacturing.motor_source.is_frameless_kit() {
        row(
            "MAKE (Custom Fab)",
            "Rotor Bell + Hollow Shaft",
            "rotor_bell (.step/.svg)",
            1,
            &format!(
                "Bell OD {:.1} mm, Steel Back-Iron {:.1} mm",
                report.dims.rotor_bell_od_mm, design.manufacturing.rotor_back_iron_thickness_mm
            ),
            report.mass.rotor_bell_g,
            &format!("4140/1018 Steel + 7075-T6 | {}", pm.rotor_bell.label()),
        );
    } else {
        row(
            "MAKE (Custom Fab)",
            "Rotor Adapter Hub (Bridges Frameless Rotor)",
            "rotor_bell (.step/.svg)",
            1,
            &format!(
                "Adapter Hub OD {:.1} mm (mass included in kit row)",
                report.dims.rotor_bell_od_mm
            ),
            0.0,
            &format!(
                "7075-T6 Adapter | {} (Kit mass itemized under Frameless Motor)",
                pm.rotor_bell.label()
            ),
        );
    }
    row(
        "MAKE (Custom Fab)",
        "Rear Endbell + Stator Tower",
        "rear_endbell (.step/.svg)",
        1,
        &format!(
            "OD {:.1} mm, Bearing Seat Ø{:.1} H7",
            report.dims.endbell_od_mm, cots.rotor_bearing.od_mm
        ),
        report.mass.rear_endbell_g,
        &format!(
            "{} | {}",
            design.housing_material.label(),
            pm.rear_endbell.label()
        ),
    );
    if !design.manufacturing.motor_source.is_frameless_kit() {
        let lam_sheets = (m.stator_height_mm / 0.20).round() as u32;
        row(
            "MAKE (Sheet Laser/Stamp)",
            "Stator Lamination Stack",
            "stator_lamination.dxf",
            lam_sheets,
            &format!("{} OD x {} ID x 0.20 mm", m.stator_od_mm, m.stator_id_mm),
            report.mass.stator_g / (lam_sheets.max(1) as f32),
            "M19 / M250-35A Non-Oriented Silicon Steel sheets bonded to stack",
        );
    }

    // 1. Bearings & Seals (`BUY COTS`)
    row(
        "Bearing",
        "Main Output Bearing",
        cots.main_output_bearing.sku,
        1,
        &format!(
            "{:.1}x{:.1}x{:.1} mm",
            cots.main_output_bearing.bore_mm,
            cots.main_output_bearing.od_mm,
            cots.main_output_bearing.width_mm
        ),
        cots.main_output_bearing.mass_g,
        &format!(
            "Fits {}/{} ({:.1} kN static C0)",
            cots.main_output_bearing.shaft_fit,
            cots.main_output_bearing.housing_fit,
            cots.main_output_bearing.static_c0_kn
        ),
    );
    row(
        "Bearing",
        "Rotor / Input Support Bearing",
        cots.rotor_bearing.sku,
        1,
        &format!(
            "{:.1}x{:.1}x{:.1} mm",
            cots.rotor_bearing.bore_mm, cots.rotor_bearing.od_mm, cots.rotor_bearing.width_mm
        ),
        cots.rotor_bearing.mass_g,
        "Seated in RearEndbell H7 pocket",
    );
    row(
        "Bearing",
        "Planet / Cam Bearing",
        cots.planet_or_cam_bearing.sku,
        cots.planet_or_cam_bearing_count,
        &format!(
            "{:.1}x{:.1}x{:.1} mm",
            cots.planet_or_cam_bearing.bore_mm,
            cots.planet_or_cam_bearing.od_mm,
            cots.planet_or_cam_bearing.width_mm
        ),
        cots.planet_or_cam_bearing.mass_g,
        "Pressed into gear/disc bore",
    );

    row(
        "BUY (Seal)",
        "Output Lip Rotary Seal",
        cots.output_lip_seal.sku,
        1,
        &format!(
            "{:.1}x{:.1}x{:.1} mm ({})",
            cots.output_lip_seal.bore_mm,
            cots.output_lip_seal.od_mm,
            cots.output_lip_seal.width_mm,
            cots.output_lip_seal.elastomer
        ),
        cots.output_lip_seal.mass_g,
        "Seats in front housing bevel retaining NLGI #2 grease",
    );

    // 2. DIN 912 Socket Head Cap Screws & Thread Inserts
    let mnt_bolt_qty = h.mounting_bolt_count.clamp(3, 12);
    let out_bolt_qty = h.output_bolt_count.clamp(3, 12);
    row(
        "BUY (Fastener)",
        "Rear Endbell Mounting",
        &format!(
            "DIN 912 {} x {:.0} (12.9 Steel)",
            cots.housing_bolt.label, cots.housing_bolt_length_mm
        ),
        mnt_bolt_qty,
        &format!(
            "d={:.1} mm x {:.0} mm",
            cots.housing_bolt.nominal_d_mm, cots.housing_bolt_length_mm
        ),
        cots.housing_bolt.unit_mass_g,
        prep.label(),
    );
    row(
        "BUY (Fastener)",
        "Output Arm Interface",
        &format!(
            "DIN 912 {} x {:.0} (12.9 Steel)",
            cots.output_bolt.label, cots.output_bolt_length_mm
        ),
        out_bolt_qty,
        &format!(
            "d={:.1} mm x {:.0} mm @ {:.1} mm BCD",
            cots.output_bolt.nominal_d_mm, cots.output_bolt_length_mm, h.output_bolt_circle_mm
        ),
        cots.output_bolt.unit_mass_g,
        prep.label(),
    );
    let has_coupler = report.envelope.coupler_bolt_pcd_r.is_some();
    if has_coupler {
        row(
            "BUY (Fastener)",
            "Rotor-to-Sun Torque Coupler",
            &format!(
                "DIN 912 {} x {:.0} (12.9 Steel)",
                cots.coupler_screw.label, cots.coupler_screw_length_mm
            ),
            4,
            &format!(
                "d={:.1} mm x {:.0} mm",
                cots.coupler_screw.nominal_d_mm, cots.coupler_screw_length_mm
            ),
            cots.coupler_screw.unit_mass_g,
            "Locks RotorBell front plate to Sun/Cam hub",
        );
        let shear_pin_d = cots.coupler_shear_pin.diameter_mm;
        let shear_pin_len = cots.coupler_shear_pin_length_mm;
        row(
            "BUY (Dowel Pin)",
            "Rotor Coupler Shear Pins",
            &format!("DIN 6325 Ø{:.1} x {:.1} mm", shear_pin_d, shear_pin_len),
            2,
            &format!(
                "Hardened steel Ø{:.1} x {:.1} mm",
                shear_pin_d, shear_pin_len
            ),
            steel_cylinder_mass_g(shear_pin_d, shear_pin_len),
            "Positive shear drive linking RotorBell to Sun/Cam hub",
        );
    }

    if matches!(
        prep,
        ResolvedThreadPrep::HeatSetBrassInsert | ResolvedThreadPrep::HelicoilInsert
    ) {
        let coupler_inserts = if has_coupler { 4 } else { 0 };
        let insert_qty = mnt_bolt_qty + out_bolt_qty + coupler_inserts;
        row(
            "BUY (Thread Insert)",
            "Female Thread Reinforcement",
            prep.label(),
            insert_qty,
            &format!(
                "Mechanical {} / {} / {}",
                cots.housing_bolt.label, cots.output_bolt.label, cots.coupler_screw.label
            ),
            insert_unit_mass_g(cots.housing_bolt.nominal_d_mm),
            "Press/install per machining_tolerances.csv bore sizes (PCB hardware excluded)",
        );
    }

    // 3. Hardened DIN 6325 Pins & Rollers (exact count from single-source-of-truth ActuatorEnvelope)
    let ring_dowel_count = report
        .envelope
        .ring_insert_dowels
        .map(|(_, _, cnt)| cnt)
        .unwrap_or(0);
    let alignment_pins = 2 + ring_dowel_count;
    let align_pin_unit_g =
        steel_cylinder_mass_g(cots.dowel_pin.diameter_mm, cots.dowel_pin_length_mm);
    row(
        "Dowel Pin",
        "Housing / Insert Alignment",
        &format!(
            "DIN 6325 Ø{:.1} x {:.0} mm",
            cots.dowel_pin.diameter_mm, cots.dowel_pin_length_mm
        ),
        alignment_pins,
        &format!(
            "60+-2 HRC m6 pin Ø{:.1} mm (mates H7/K7 hole)",
            cots.dowel_pin.diameter_mm
        ),
        align_pin_unit_g,
        "Concentric indexing between barrel, endbell & insert",
    );
    let pin_mating = match &design.gearbox {
        GearboxSpec::Cycloidal(_) => "Engages cycloidal disc output holes".to_owned(),
        GearboxSpec::Planetary(_) => format!("Mates with {} bore", cots.planet_or_cam_bearing.sku),
    };
    row(
        "Dowel Pin",
        pin_role,
        &format!(
            "DIN 6325 Ø{:.1} x {:.0} mm",
            cots.planet_or_output_pin.diameter_mm, cots.planet_or_output_pin_length_mm
        ),
        pin_qty,
        &format!(
            "Hardened steel shaft Ø{:.1} mm (mates M7 carrier bore)",
            cots.planet_or_output_pin.diameter_mm
        ),
        carrier_pin_unit_g,
        &pin_mating,
    );
    if let GearboxSpec::Cycloidal(c) = &design.gearbox {
        let r_d = cots.cycloidal_ring_roller.diameter_mm;
        let r_len = cots.cycloidal_ring_roller_length_mm;
        row(
            "BUY (Needle Roller)",
            "Cycloidal Outer Ring Rollers",
            &format!("DIN 5402 Ø{:.1}x{:.1}", r_d, r_len),
            c.pin_count,
            &format!(
                "DIN 5402 Ø{:.1} x {:.1} mm @ R{:.2} mm",
                r_d, r_len, c.pin_circle_radius_mm
            ),
            steel_cylinder_mass_g(r_d, r_len),
            "100Cr6 hardened steel needle rollers seated in Pin Ring Insert pockets",
        );
    }

    // 4. Retaining Circlips & Encoder Target Magnet
    row(
        "BUY (Circlip)",
        "Output Bearing Retention",
        cots.housing_bore_circlip.sku,
        1,
        &format!(
            "DIN 472 Internal Ø{:.0} (s={:.2} mm)",
            cots.housing_bore_circlip.nominal_d_mm, cots.housing_bore_circlip.ring_thickness_mm
        ),
        cots.housing_bore_circlip.approx_mass_g(),
        "Snaps into front housing groove",
    );
    if matches!(design.gearbox, GearboxSpec::Planetary(_)) {
        row(
            "BUY (Circlip)",
            "Planet Pin Axial Retention",
            cots.planet_pin_eclip.sku,
            pin_qty,
            &format!(
                "DIN 6799 Shaft Ø{:.1} (Groove Ø{:.1}x{:.2})",
                cots.planet_pin_eclip.nominal_shaft_d_mm,
                cots.planet_pin_eclip.groove_dia_mm,
                cots.planet_pin_eclip.groove_width_mm
            ),
            cots.planet_pin_eclip.mass_g,
            "Locks planet pins on +Z exposed carrier pin tips",
        );
    }
    row(
        "BUY (Circlip)",
        "Rotor Shaft Retention",
        cots.rotor_shaft_circlip.sku,
        1,
        &format!(
            "DIN 471 External Ø{:.0} (s={:.2} mm)",
            cots.rotor_shaft_circlip.nominal_d_mm, cots.rotor_shaft_circlip.ring_thickness_mm
        ),
        cots.rotor_shaft_circlip.approx_mass_g(),
        "Retains rotor bearing on shaft journal",
    );
    row(
        "BUY (Sensor Magnet)",
        "Magnetic Encoder Target",
        cots.encoder_magnet.sku,
        1,
        &format!(
            "Ø{:.1}x{:.1} mm Diametric N52",
            cots.encoder_magnet.diameter_mm, cots.encoder_magnet.thickness_mm
        ),
        cots.encoder_magnet.mass_g,
        "Loctite 609 into RotorBell rear center pocket",
    );

    // 5. Motor Kit OR Magnets + Winding Wire Guidance (Excluded from Custom Fabrication)
    match &design.manufacturing.motor_source {
        MotorSourceMode::FramelessCotsKit { .. } => {
            if let Some(kit) = cots.frameless_kit {
                row(
                    "Frameless Motor",
                    "Stator + Rotor COTS Kit",
                    kit.sku,
                    1,
                    &format!(
                        "{:.1} OD x {:.1} ID x {:.1} H ({:.0}Kv)",
                        kit.od_mm, kit.through_bore_mm, kit.height_mm, kit.kv_rpm_per_v
                    ),
                    kit.mass_g,
                    "Drop-in kit (windings not custom fabricated)",
                );
            }
        }
        MotorSourceMode::CustomLaminationDxf => {
            let poles = m.pole_pairs * 2;
            let (mag_sku, mag_dim, mag_mass, mag_note) = if design
                .manufacturing
                .use_standard_block_magnets
            {
                let blk = cots.rotor_block_magnet;
                (
                    blk.sku.to_string(),
                    format!(
                        "{:.1}x{:.1}x{:.1} mm N52SH",
                        blk.length_mm, blk.width_mm, blk.thickness_mm
                    ),
                    blk.mass_g,
                    "Standard commodity N52SH sintered blocks (bond w/ Loctite 326 / 638 + retainer ring)",
                )
            } else {
                (
                    "Custom N52SH Arc Segment".to_string(),
                    format!(
                        "ID {:.1} / Thick ~2.0 / L {:.1} mm",
                        m.stator_od_mm + 1.3,
                        m.stator_height_mm - 0.4
                    ),
                    3.5,
                    "Bond inside RotorBell with high-temp epoxy + retainer collar",
                )
            };
            row(
                "BUY (Magnet)",
                "Rotor N52SH Poles",
                &mag_sku,
                poles,
                &mag_dim,
                mag_mass,
                mag_note,
            );
            row(
                "MAKE (Custom Wind)",
                "Stator Phase Windings",
                &format!("{}N{}P Wound Coil Assembly", m.slot_count, m.pole_pairs * 2),
                1,
                &format!(
                    "{} turns/tooth ({}Y) | AWG {} x{} | {:.0}% slot fill",
                    report.emag.turns_per_coil,
                    report.emag.parallel_paths,
                    report.emag.wire_spec.awg,
                    report.emag.strands_in_hand,
                    report.emag.actual_copper_fill * 100.0
                ),
                report.mass.windings_g,
                "Wind directly onto stator_lamination.dxf stack with Nomex liners",
            );
            row(
                "BUY (Magnet Wire)",
                "Enamel Magnet Wire Spool",
                &format!("NEMA MW-35C AWG {} (200C)", report.emag.wire_spec.awg),
                1,
                &format!(
                    "{:.1} m bare wire ({:.1} m w/ 10% lead margin) x{} strands",
                    report.emag.wire_length_total_m,
                    report.emag.wire_length_total_m * 1.10,
                    report.emag.strands_in_hand
                ),
                0.0,
                "Raw magnet wire purchase (copper mass counted in Stator Phase Windings row)",
            );
        }
    }

    // 6. Consumables & Electronics Note
    row(
        "Electronics (Excluded)",
        "FOC Driver PCBA (User Sourced)",
        "Custom/COTS 3-Phase FOC (AS5048A/MT6816)",
        1,
        "See dxf/pcb_mechanical_outline.dxf",
        0.0,
        "PCB & standoff hardware excluded from mechanical Make/Buy BOM totals",
    );
    row(
        "Consumable",
        "Bearing Retaining & Threadlocker",
        "Loctite 680 + Loctite 243 + Mobilith SHC 220",
        1,
        "Retaining / Blue / NLGI #2",
        5.0,
        "Apply 680 to slip seats; 243 to metal screws; light grease on teeth",
    );

    csv
}

/// Generate a feature-by-feature GD&T Machining & Inspection Tolerance CSV.
pub fn format_tolerances_csv(design: &ActuatorDesign) -> String {
    let report = validate_design(design);
    format_tolerances_csv_with_report(design, &report)
}

/// Zero-redundant-validation tolerances CSV reusing a cached `ValidationReport`.
pub fn format_tolerances_csv_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
) -> String {
    let dims = &report.dims;
    let cots = &report.cots;
    let prep = effective_thread_prep(design);
    let (mnt_d, mnt_note) = screw_hole_spec(cots.housing_bolt, prep);
    let (out_d, out_note) = screw_hole_spec(cots.output_bolt, prep);
    let (pcb_d, pcb_note) = screw_hole_spec(cots.pcb_mount_screw, prep);
    let (_, _, pcb_mnt_r, _) =
        pcb_mechanical_layout_with_cots(design, 0.5 * dims.housing_id_mm, cots);

    let mut csv = String::with_capacity(4096);
    let _ = writeln!(
        csv,
        "Part,Feature,Nominal_mm,ISO_Fit_Class,Lower_Dev_um,Upper_Dev_um,Process,Mating_COTS_Part"
    );

    let mut add = |part: &str,
                   feat: &str,
                   nom: f32,
                   cls: &str,
                   lo: &str,
                   hi: &str,
                   proc: &str,
                   mate: &str| {
        let _ = writeln!(
            csv,
            "{},{},{:.3},{},{},{},{},{}",
            csv_escape(part),
            csv_escape(feat),
            nom,
            cls,
            lo,
            hi,
            csv_escape(proc),
            csv_escape(mate)
        );
    };

    let fab_str = design.manufacturing.fabrication_process.short_tag();
    let gear_fab = if design.manufacturing.fabrication_process.is_printed() {
        fab_str
    } else {
        "Wire-EDM / Ream"
    };

    add(
        "motor_housing_barrel",
        "Main Stator & Insert Bore ID",
        dims.housing_id_mm,
        "H7",
        "0",
        "+35",
        fab_str,
        "RingGearInsert / StatorCore",
    );
    add(
        "motor_housing_barrel",
        "Output Bearing Seat ID",
        cots.main_output_bearing.od_mm,
        cots.main_output_bearing.housing_fit,
        "-18",
        "+12",
        fab_str,
        cots.main_output_bearing.sku,
    );
    add(
        "motor_housing_barrel",
        "DIN 472 Circlip Groove Dia",
        cots.housing_bore_circlip.groove_dia_mm,
        "H11",
        "0",
        "+190",
        fab_str,
        cots.housing_bore_circlip.sku,
    );
    add(
        "motor_housing_barrel",
        "Endbell & Ring Bolt Holes",
        mnt_d,
        "Drill",
        "-30",
        "+80",
        fab_str,
        mnt_note,
    );
    add(
        "motor_housing_barrel",
        "Alignment Dowel Holes (2x)",
        cots.dowel_pin.diameter_mm,
        "K7",
        "-10",
        "+2",
        fab_str,
        &format!("DIN 6325 Ø{:.1} (m6 pin)", cots.dowel_pin.diameter_mm),
    );

    if let Some((_, pin_r, dowel_cnt)) = report.envelope.ring_insert_dowels {
        add(
            "ring_gear_insert",
            &format!("Anti-Rotation Dowel Holes ({dowel_cnt}x)"),
            pin_r * 2.0,
            "H7",
            "0",
            "+12",
            gear_fab,
            &format!("DIN 6325 Ø{:.1} (m6 pin) into barrel shoulder", pin_r * 2.0),
        );
    }

    match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            add(
                "sun_gear",
                "Sun Input Shaft Bore",
                g.sun_bore_mm,
                "H7",
                "0",
                "+12",
                gear_fab,
                "Motor Drive Shaft",
            );
            add(
                "planet_gear",
                "Planet Bearing Bore",
                g.planet_bore_mm,
                "N7",
                "-22",
                "-4",
                gear_fab,
                cots.planet_or_cam_bearing.sku,
            );
        }
        GearboxSpec::Cycloidal(c) => {
            let (cam_od_mm, _, actual_pin_d) = design.resolved_cycloidal_fit(c, cots);
            let out_hole_d = c.disc_output_hole_radius_for_pin_mm(actual_pin_d) * 2.0;
            add(
                "sun_gear (cam)",
                "Eccentric Input Bore",
                c.input_bore_mm,
                "H7",
                "0",
                "+12",
                gear_fab,
                "Motor Drive Shaft",
            );
            add(
                "cycloidal_disc",
                "Cam Bearing Bore",
                cam_od_mm,
                "N7",
                "-22",
                "-4",
                gear_fab,
                cots.planet_or_cam_bearing.sku,
            );
            add(
                "cycloidal_disc",
                "Output Pin Holes",
                out_hole_d,
                "H8",
                "0",
                "+22",
                gear_fab,
                &format!("DIN 6325 Ø{:.1}", actual_pin_d),
            );
        }
    }

    add(
        "planet_carrier",
        "Press-Fit Carrier Pin Bores",
        cots.planet_or_output_pin.diameter_mm,
        "M7",
        "-15",
        "0",
        fab_str,
        &format!(
            "DIN 6325 Ø{:.1} (m6 pin)",
            cots.planet_or_output_pin.diameter_mm
        ),
    );
    add(
        "planet_carrier",
        "Output Mounting Bores",
        out_d,
        "Drill",
        "-30",
        "+80",
        fab_str,
        out_note,
    );

    add(
        "rotor_bell",
        "Encoder Magnet Pocket",
        design.manufacturing.encoder_magnet_dia_mm,
        "H7",
        "0",
        "+12",
        fab_str,
        &cots.encoder_target_magnet,
    );
    add(
        "rotor_bell",
        "DIN 471 Circlip Groove Dia",
        cots.rotor_shaft_circlip.groove_dia_mm,
        "h11",
        "-90",
        "0",
        fab_str,
        cots.rotor_shaft_circlip.sku,
    );

    add(
        "rear_endbell",
        "Rotor Bearing Pocket",
        cots.rotor_bearing.od_mm,
        cots.rotor_bearing.housing_fit,
        "-5",
        "+14",
        fab_str,
        cots.rotor_bearing.sku,
    );
    add(
        "rear_endbell",
        "Perimeter Mount Bores",
        cots.housing_bolt.clearance_h13_mm,
        "H13",
        "0",
        "+180",
        fab_str,
        cots.housing_bolt.label,
    );
    add(
        "rear_endbell",
        &format!("PCB Standoffs (3x @ R{:.1})", pcb_mnt_r),
        pcb_d,
        "Drill",
        "-20",
        "+60",
        fab_str,
        pcb_note,
    );

    csv
}

/// Generate a customized step-by-step physical assembly manual tailored to the active actuator config.
pub fn format_assembly_instructions_md(design: &ActuatorDesign) -> String {
    let report = validate_design(design);
    format_assembly_instructions_md_with_report(design, &report)
}

/// Zero-redundant-validation assembly guide reusing a cached `ValidationReport`.
pub fn format_assembly_instructions_md_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
) -> String {
    let cots = &report.cots;
    let prep = effective_thread_prep(design);
    let proc = design.manufacturing.fabrication_process;

    let mut md = String::with_capacity(3072);
    let _ = writeln!(
        md,
        "# {} — Fabrication & Physical Assembly Guide\n",
        design.name
    );
    let _ = writeln!(md, "- **Target Process:** {}", proc.label());
    let _ = writeln!(md, "- **Thread Prep:** {}", prep.label());
    let _ = writeln!(
        md,
        "- **DFM Check Status:** {}",
        if report.dfm_ready {
            "PASS (Implemented DFM Checks)"
        } else {
            "FAIL — Inspect Open DFM Issues"
        }
    );
    let _ = writeln!(md, "\n## 1. Pre-Assembly Part Preparation");
    let _ = writeln!(
        md,
        "1. **Verify Critical Bores (`machining_tolerances.csv`):** Ream `H7`/`K7`/`M7`/`N7` bores before pressing hardware. For printed parts (`{}`, `{:.2} mm` contour comp, `+{:.2} mm` hole exp), chase pin holes with a chucking reamer.",
        proc.short_tag(),
        design.manufacturing.xy_contour_comp_mm,
        design.manufacturing.hole_expansion_comp_mm
    );
    match prep {
        ResolvedThreadPrep::HeatSetBrassInsert => {
            let _ = writeln!(
                md,
                "2. **Heat-Set Threaded Inserts:** Solder brass inserts squarely into `planet_carrier` (`{}`), `motor_housing_barrel` (`{}`), and `rear_endbell` PCB standoffs (`M2.5`).",
                cots.output_bolt.label, cots.housing_bolt.label
            );
        }
        ResolvedThreadPrep::HelicoilInsert => {
            let _ = writeln!(
                md,
                "2. **Helicoil Thread Inserts:** Tap STI threads and wind stainless inserts into all female bolt holes."
            );
        }
        ResolvedThreadPrep::IsoDirectTap => {
            let _ = writeln!(
                md,
                "2. **Tap Threads:** Tap metric `6H` threads into CNC housing flanges and output carrier (`{}` / `{}` / `M2.5`).",
                cots.housing_bolt.label, cots.output_bolt.label
            );
        }
    }

    let _ = writeln!(md, "\n## 2. Subassembly Steps");
    let _ = writeln!(md, "1. **Gearbox Press Operations:**");
    let _ = writeln!(
        md,
        "   - Press **`{}`** needle/thin bearings into `{}` using an arbor press on the stamped outer ring face.",
        cots.planet_or_cam_bearing.sku,
        if matches!(design.gearbox, GearboxSpec::Planetary(_)) {
            "each planet gear"
        } else {
            "both cycloidal discs"
        }
    );
    let _ = writeln!(
        md,
        "   - Press **`DIN 6325 Ø{:.1} x {:.0} mm`** hardened dowel pins (`m6` fit) into `planet_carrier` (`output` side).",
        cots.planet_or_output_pin.diameter_mm, cots.planet_or_output_pin_length_mm
    );

    if matches!(design.gearbox, GearboxSpec::Cycloidal(_)) {
        let _ = writeln!(md, "2. **Cycloidal Pin Ring & Dual-Disc Phasing:**");
        let _ = writeln!(
            md,
            "   - Seat hardened ring rollers cleanly into `ring_gear_insert` semi-circular pockets with heavy lithium complex grease."
        );
        let _ = writeln!(
            md,
            "   - Mount Cycloidal Disc A onto Eccentric Lobe 0, then flip/index **Cycloidal Disc B exactly 180 deg opposite** on Lobe 1."
        );
    } else {
        let _ = writeln!(md, "2. **Planetary Stage Assembly:**");
        let _ = writeln!(
            md,
            "   - Press {}x `DIN 6325 Ø{:.1}` anti-rotation alignment dowels into **`ring_gear_insert`** rim and seat cleanly inside `motor_housing_barrel` pocket (retained axially by front bearing shoulder).",
            design.housing.mounting_bolt_count.clamp(4, 12),
            cots.dowel_pin.diameter_mm
        );
        let _ = writeln!(
            md,
            "   - Seat `planet_gear`s onto carrier pins, apply NLGI #2 grease, and lower carrier into `ring_gear_insert`."
        );
    }

    let _ = writeln!(md, "3. **Output Slewing Bearing & Retention:**");
    let _ = writeln!(
        md,
        "   - Seat **`{}`** around `planet_carrier` shoulder, lock outer race into housing bore with **`{}`** internal circlip.",
        cots.main_output_bearing.sku, cots.housing_bore_circlip.sku
    );
    let _ = writeln!(md, "4. **Motor Core, Rotor Bell & Encoder Coupling:**");
    if let MotorSourceMode::CustomLaminationDxf = design.manufacturing.motor_source {
        let _ = writeln!(
            md,
            "   - Stack laser/stamped **`dxf/stator_lamination.dxf`** (`0.20 mm` silicon steel), insulate slots, and wind **AWG {} (~{} turns/tooth)**.",
            cots.recommended_awg, cots.recommended_turns_per_coil
        );
    } else if let Some(kit) = cots.frameless_kit {
        let _ = writeln!(
            md,
            "   - Bond/bolt **`{}`** COTS frameless stator inside `motor_housing_barrel` rear bore (`Loctite 680`).",
            kit.sku
        );
    }
    let _ = writeln!(
        md,
        "   - Press **`{}`** diametrically-magnetized encoder magnet flush into `rotor_bell` rear pocket.",
        cots.encoder_target_magnet
    );
    if report.envelope.coupler_bolt_pcd_r.is_some() {
        let _ = writeln!(
            md,
            "   - Bolt **`rotor_bell`** drive floor directly to `sun_gear` / `eccentric_cam` coupler flange using 4x **DIN 912 {}** + 2x shear dowels, and fit `{}` shaft circlip.",
            cots.coupler_screw.label, cots.rotor_shaft_circlip.sku
        );
    } else {
        let _ = writeln!(
            md,
            "   - Bond/key **`rotor_bell`** shaft to `sun_gear` / `eccentric_cam` bore with Loctite 680 (compact hub omits coupler bolts), and fit `{}` shaft circlip.",
            cots.rotor_shaft_circlip.sku
        );
    }
    let _ = writeln!(md, "5. **FOC Board & Rear Endbell Closure:**");
    let _ = writeln!(
        md,
        "   - Mount FOC PCB onto `rear_endbell` standoffs with 3x `M2.5` screws (mechanical layout in `dxf/pcb_mechanical_outline.dxf`), verify air gap (~1.0 mm) to encoder magnet."
    );
    let _ = writeln!(
        md,
        "   - Align `rear_endbell` via 2x `DIN 6325` dowels and torque {}x **DIN 912 {}** perimeter screws evenly in a star pattern.",
        design.housing.mounting_bolt_count.clamp(3, 12),
        cots.housing_bolt.label
    );

    let _ = writeln!(
        md,
        "\n- **Winding & Electromagnetics (`winding_and_performance.csv`):** AWG {} x{} strands, {} turns/tooth ({}Y), k_w = {:.3}, B_gap = {:.2} T, B_tooth = {:.2} T, L10h = {:.0} hrs",
        report.emag.wire_spec.awg,
        report.emag.strands_in_hand,
        report.emag.turns_per_coil,
        report.emag.parallel_paths,
        report.emag.winding_factor_kw,
        report.emag.airgap_flux_b_t,
        report.emag.tooth_flux_b_t,
        report.bearing_l10h_hours
    );
    md
}

/// Generate a detailed coupled Electromagnetic, Winding, Bearing L10h & Safety Factor specification CSV.
pub fn format_winding_emag_csv(design: &ActuatorDesign) -> String {
    let r = validate_design(design);
    format_winding_emag_csv_with_report(design, &r)
}

/// Zero-redundant-validation EMAG CSV reusing a cached `ValidationReport`.
pub fn format_winding_emag_csv_with_report(
    design: &ActuatorDesign,
    r: &ValidationReport,
) -> String {
    let e = &r.emag;
    let mut csv = String::with_capacity(2048);
    let _ = writeln!(csv, "Parameter,Value,Units_Or_Notes");
    let _ = writeln!(
        csv,
        "Winding_Configuration,{}Y ({} parallel paths),3-phase star",
        e.parallel_paths, e.parallel_paths
    );
    let _ = writeln!(csv, "Turns_Per_Coil,{},turns/tooth", e.turns_per_coil);
    let _ = writeln!(
        csv,
        "Wire_Gauge_AWG,AWG {},NEMA MW 35-C 200C heavy build",
        e.wire_spec.awg
    );
    let _ = writeln!(
        csv,
        "Parallel_Strands_In_Hand,{},strands",
        e.strands_in_hand
    );
    let _ = writeln!(
        csv,
        "Slot_Fill_Factor,{:.1},%",
        e.actual_copper_fill * 100.0
    );
    let _ = writeln!(csv, "Mean_Turn_Length,{:.2},mm", e.mean_turn_length_mm);
    let _ = writeln!(
        csv,
        "Total_Copper_Wire_Length,{:.2},meters/actuator",
        e.wire_length_total_m
    );
    let _ = writeln!(
        csv,
        "Fundamental_Winding_Factor_kw,{:.4},star-of-slots",
        e.winding_factor_kw
    );
    let _ = writeln!(csv, "Airgap_Flux_Density_Bg,{:.3},Tesla", e.airgap_flux_b_t);
    let _ = writeln!(
        csv,
        "Stator_Tooth_Flux_Density_Bt,{:.3},Tesla (M19 knee ~1.85 T)",
        e.tooth_flux_b_t
    );
    let _ = writeln!(
        csv,
        "Stator_Yoke_Flux_Density_Bys,{:.3},Tesla",
        e.stator_yoke_flux_b_t
    );
    let _ = writeln!(
        csv,
        "Rotor_BackIron_Flux_Density_Byr,{:.3},Tesla",
        e.rotor_yoke_flux_b_t
    );
    let _ = writeln!(csv, "Derived_Kv,{:.2},RPM/V", e.derived_kv_rpm_per_v);
    let _ = writeln!(
        csv,
        "Active_Motor_Kv,{:.2},RPM/V ({})",
        design.motor.kv_rpm_per_v,
        if design.motor.auto_sync_emag {
            "auto-synced"
        } else {
            "manual override"
        }
    );
    let _ = writeln!(csv, "Derived_Kt,{:.4},Nm/A (active)", e.derived_kt_nm_per_a);
    let _ = writeln!(
        csv,
        "Derived_Phase_Resistance_20C,{:.4},Ohm",
        e.derived_phase_r_20c_ohm
    );
    let _ = writeln!(
        csv,
        "Active_Phase_Resistance_20C,{:.4},Ohm",
        design.motor.phase_resistance_ohm
    );
    let _ = writeln!(
        csv,
        "Derived_Phase_Resistance_Hot,{:.4},Ohm (at T_max)",
        e.derived_phase_r_hot_ohm
    );
    let _ = writeln!(
        csv,
        "Derived_Phase_Inductance,{:.1},uH",
        e.derived_inductance_uh
    );
    let _ = writeln!(
        csv,
        "Thermal_Resistance_Rth,{:.2},degC/W",
        e.thermal_r_c_per_w
    );
    let _ = writeln!(
        csv,
        "Thermal_Capacitance_Cth,{:.1},J/degC",
        e.thermal_c_j_per_c
    );
    let _ = writeln!(
        csv,
        "Thermal_Cont_Current,{:.2},A_pk FOC I_q (@40C ambient)",
        e.cont_current_thermal_a
    );
    let _ = writeln!(
        csv,
        "Main_Bearing_L10h_Life,{:.0},hours (ISO 281)",
        r.bearing_l10h_hours
    );
    let _ = writeln!(
        csv,
        "Moment_Static_Safety_Factor,{:.2},C0/P_peak",
        r.moment_safety_factor
    );
    let _ = writeln!(
        csv,
        "Carrier_Pin_Shear_SF,{:.2},DIN 6325 @ peak torque",
        r.pin_shear_sf
    );
    let _ = writeln!(
        csv,
        "Sun_Coupler_Slip_SF,{:.2},4x screw preload clamp",
        r.coupler_slip_sf
    );
    csv
}
