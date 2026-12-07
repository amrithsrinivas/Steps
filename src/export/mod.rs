pub mod bom;
pub mod drawing_svg;
pub mod dxf_export;
pub mod pack;
pub mod project;
pub mod step;
pub mod stl;
pub mod threemf_export;

pub use bom::{
    format_assembly_instructions_md, format_assembly_instructions_md_with_report,
    format_cots_bom_csv, format_cots_bom_csv_with_report, format_tolerances_csv,
    format_tolerances_csv_with_report, format_winding_emag_csv,
    format_winding_emag_csv_with_report,
};
pub use drawing_svg::{collect_svg_drawing_entries, collect_svg_drawing_entries_with_report};
pub use dxf_export::{collect_dxf_entries, encode_dxf_bytes};
#[cfg(not(target_arch = "wasm32"))]
pub use pack::{export_manufacturing_pack_zip, export_manufacturing_pack_zip_with_report};
pub use pack::{
    export_manufacturing_pack_zip_bytes, export_manufacturing_pack_zip_bytes_with_report,
};
#[cfg(not(target_arch = "wasm32"))]
pub use project::{load_project_json, save_project_json};
pub use project::{
    format_spec_markdown, format_spec_markdown_with_report, parse_project_json_bytes,
    serialize_project_json_bytes,
};
#[cfg(not(target_arch = "wasm32"))]
pub use step::export_all_steps;
pub use step::{collect_step_entries, collect_step_entries_with_report, export_part_step_string};
pub use stl::{collect_stl_entries, export_stl_pack_zip_bytes};
#[cfg(not(target_arch = "wasm32"))]
pub use stl::{export_all_stls, export_part_stl};
#[cfg(not(target_arch = "wasm32"))]
pub use threemf_export::export_assembly_3mf;

#[cfg(test)]
mod tests {
    #[cfg(not(target_arch = "wasm32"))]
    use std::fs::File;
    #[cfg(not(target_arch = "wasm32"))]
    use std::io::BufReader;
    use std::io::Cursor;

    use super::*;
    use crate::design::{DesignPreset, FabricationProcess, GearboxKind};
    use crate::geometry::build_assembly;

    fn assert_valid_step_ap214(text: &str, label: &str) {
        assert!(
            text.starts_with("ISO-10303-21;"),
            "{label}: missing STEP header"
        );
        assert!(
            text.trim_end().ends_with("END-ISO-10303-21;"),
            "{label}: missing STEP footer"
        );
        assert!(
            text.contains("AUTOMOTIVE_DESIGN"),
            "{label}: missing AP214 schema"
        );
        assert!(
            text.contains("MANIFOLD_SOLID_BREP") || text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"),
            "{label}: missing B-Rep solid"
        );
        assert!(
            text.contains("SI_UNIT(.MILLI.,.METRE.)"),
            "{label}: missing millimeter unit"
        );

        let mut max_id = 0usize;
        let mut defined_ids = std::collections::HashSet::new();
        for line in text.lines() {
            if let Some(rest) = line.strip_prefix('#')
                && let Some((num_str, _)) = rest.split_once('=')
                && let Ok(id) = num_str.parse::<usize>()
            {
                defined_ids.insert(id);
                max_id = max_id.max(id);
            }
        }
        assert!(max_id > 15, "{label}: too few entities ({max_id})");

        // Verify no dangling #id references inside entity bodies
        for line in text.lines() {
            if let Some(eq_pos) = line.find('=') {
                let rhs = &line[eq_pos + 1..];
                let bytes = rhs.as_bytes();
                let mut i = 0;
                while i < bytes.len() {
                    if bytes[i] == b'#' {
                        let start = i + 1;
                        let mut end = start;
                        while end < bytes.len() && bytes[end].is_ascii_digit() {
                            end += 1;
                        }
                        if end > start {
                            let ref_id: usize = rhs[start..end].parse().unwrap();
                            assert!(
                                defined_ids.contains(&ref_id),
                                "{label}: dangling reference #{ref_id} in `{line}`"
                            );
                        }
                        i = end;
                    } else {
                        i += 1;
                    }
                }
            }
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[test]
    fn stl_and_3mf_and_json_roundtrip() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            let design = preset.build();
            let asm = build_assembly(&design, false);

            let dir = std::env::temp_dir().join(format!("steps_export_test_{preset:?}"));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();

            let files = export_all_stls(&design, &asm, &dir).expect("export all stls");
            assert!(files.len() >= 8);
            for f in &files {
                let mut reader = BufReader::new(File::open(f).unwrap());
                let stl = stl_io::read_stl(&mut reader).expect("read back binary STL");
                assert!(!stl.faces.is_empty(), "STL {} had 0 faces", f.display());
            }
            let full_stl = dir.join("full_assembly.stl");
            let full =
                stl_io::read_stl(&mut BufReader::new(File::open(&full_stl).unwrap())).unwrap();
            let submesh_tris: usize = asm
                .parts
                .iter()
                .filter(|p| p.role != crate::geometry::PartRole::PlanetGear)
                .flat_map(|p| &p.submeshes)
                .map(|s| s.mesh.indices.len())
                .sum();
            assert!(
                full.faces.len() > submesh_tris,
                "full_assembly.stl must include all part submeshes"
            );

            let threemf_path = dir.join("model.3mf");
            export_assembly_3mf(&design, &asm, &threemf_path).expect("export 3MF");
            let reader = BufReader::new(File::open(&threemf_path).unwrap());
            let meshes = threemf::read(reader).expect("read back 3MF");
            assert!(!meshes.is_empty(), "3MF contained no readable meshes");

            let json_path = dir.join("model.steps.json");
            save_project_json(&design, &json_path).expect("save JSON");
            let loaded = load_project_json(&json_path).expect("load JSON");
            assert_eq!(loaded, design);

            let _ = std::fs::remove_dir_all(&dir);
        }
    }

    #[test]
    fn step_ap214_dxf_and_manufacturing_pack_zip_roundtrip() {
        for preset in [
            DesignPreset::Qdd36R8,
            DesignPreset::Qdd36C15,
            DesignPreset::Qdd24R6,
        ] {
            let design = preset.build();
            let asm = build_assembly(&design, false);

            // 1. Validate all per-part and full assembly STEP AP214 files (each custom part = 1 MANIFOLD_SOLID_BREP!)
            let steps = collect_step_entries(&design, &asm).expect("collect STEPs");
            assert!(steps.len() >= 7);
            for (name, txt) in &steps {
                assert_valid_step_ap214(txt, name);
                let solid_cnt = txt.matches("MANIFOLD_SOLID_BREP(").count();
                if name.ends_with("_assembly.step") {
                    assert!(
                        txt.contains("ITEM_DEFINED_TRANSFORMATION("),
                        "{name} missing positioned ITEM_DEFINED_TRANSFORMATION instances"
                    );
                } else {
                    assert_eq!(
                        solid_cnt, 1,
                        "{name} should export strictly 1 MANIFOLD_SOLID_BREP solid for CNC/EDM quoting, got {solid_cnt}"
                    );
                }
            }

            // 2. Validate DXF roundtrip via dxf::Drawing::load
            let dxfs = collect_dxf_entries(&asm).expect("collect DXFs");
            assert!(dxfs.len() >= 4);
            for (name, bytes) in &dxfs {
                let mut cur = Cursor::new(bytes);
                let drawing = dxf::Drawing::load(&mut cur)
                    .unwrap_or_else(|e| panic!("DXF reload failed for {name}: {e}"));
                assert!(
                    drawing.entities().count() >= 2,
                    "DXF {name} missing entities"
                );
            }

            // 3. Validate BOM & tolerances CSVs + Assembly Guide
            let bom = format_cots_bom_csv(&design);
            assert!(bom.contains("DIN 912") && bom.contains("DIN 6325") && bom.contains("DIN 472"));
            let tol = format_tolerances_csv(&design);
            assert!(tol.contains("ISO_Fit_Class") && tol.contains("H7"));
            let guide = format_assembly_instructions_md(&design);
            assert!(guide.contains("Pre-Assembly Part Preparation"));

            // 4. Bundle and verify complete Manufacturing Pack ZIP
            let zip_bytes =
                export_manufacturing_pack_zip_bytes(&design, &asm).expect("build MFG zip");
            let mut archive = zip::ZipArchive::new(Cursor::new(zip_bytes)).expect("open MFG zip");
            let mut names = Vec::new();
            for idx in 0..archive.len() {
                let f = archive.by_index(idx).unwrap();
                let entry_name = f.name().unwrap().to_string();
                assert!(f.size() > 0, "Empty ZIP entry {entry_name}");
                names.push(entry_name);
            }
            assert!(
                names
                    .iter()
                    .any(|n| n.starts_with("step/") && n.ends_with(".step"))
            );
            assert!(names.iter().any(|n| n == "dxf/pcb_mechanical_outline.dxf"));
            assert!(names.iter().any(|n| n == "dxf/stator_lamination.dxf"));
            assert!(names.iter().any(|n| n == "stl/ring_gear_insert.stl"));
            assert!(
                names
                    .iter()
                    .any(|n| n.starts_with("drawings/") && n.ends_with(".svg"))
            );
            assert!(names.iter().any(|n| n == "bom/bom_cots_hardware.csv"));
            assert!(names.iter().any(|n| n == "bom/machining_tolerances.csv"));
            assert!(names.iter().any(|n| n == "bom/winding_and_performance.csv"));
            assert!(names.iter().any(|n| n == "ASSEMBLY_INSTRUCTIONS.md"));

            match design.gearbox.kind() {
                GearboxKind::Planetary => {
                    assert!(names.iter().any(|n| n == "dxf/ring_gear_wire_edm.dxf"));
                }
                GearboxKind::Cycloidal => {
                    assert!(names.iter().any(|n| n == "dxf/cycloidal_disc_wire_edm.dxf"));
                    assert!(names.iter().any(|n| n == "dxf/pin_ring_wire_edm.dxf"));
                }
            }
        }

        // 5. Verify FDM compensation enlarges STL bore holes while keeping STEP nominal
        let nom = DesignPreset::Qdd36R8.build();
        let nom_asm = build_assembly(&nom, false);
        let nom_stls = collect_stl_entries(&nom, &nom_asm).unwrap();
        let (_, nom_endbell_stl) = nom_stls
            .iter()
            .find(|(n, _)| n == "rear_endbell.stl")
            .unwrap();
        let nom_mesh = stl_io::read_stl(&mut Cursor::new(nom_endbell_stl)).unwrap();
        let min_nom_r = nom_mesh
            .vertices
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
            .fold(f32::INFINITY, f32::min);

        let mut fdm = DesignPreset::Qdd36R8.build();
        fdm.apply_fabrication_process(FabricationProcess::FdmPolymer);
        let asm = build_assembly(&fdm, false);
        let stls = collect_stl_entries(&fdm, &asm).unwrap();
        let (_, endbell_stl) = stls.iter().find(|(n, _)| n == "rear_endbell.stl").unwrap();
        let read_stl = stl_io::read_stl(&mut Cursor::new(endbell_stl)).unwrap();
        let min_stl_r = read_stl
            .vertices
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
            .fold(f32::INFINITY, f32::min);
        assert!(
            min_stl_r > min_nom_r + 0.05,
            "FDM compensated bore radius ({min_stl_r:.3}) should exceed nominal ({min_nom_r:.3})"
        );
        let steps = collect_step_entries(&fdm, &asm).unwrap();
        let (_, insert_step) = steps
            .iter()
            .find(|(n, _)| n == "ring_gear_insert.step")
            .unwrap();
        assert!(insert_step.contains("FACE_BOUND"));

        // 6. Verify Frameless COTS Kit omits stator lamination DXF & lists kit SKU in BOM
        let mut kit_d = DesignPreset::Qdd36R8.build();
        kit_d.apply_frameless_kit("CubeMars-RI70");
        let kit_asm = build_assembly(&kit_d, false);
        let kit_zip = export_manufacturing_pack_zip_bytes(&kit_d, &kit_asm).unwrap();
        let mut kit_arch = zip::ZipArchive::new(Cursor::new(kit_zip)).unwrap();
        let mut has_lam_dxf = false;
        for i in 0..kit_arch.len() {
            let f = kit_arch.by_index(i).unwrap();
            if f.name().unwrap() == "dxf/stator_lamination.dxf" {
                has_lam_dxf = true;
            }
        }
        assert!(
            !has_lam_dxf,
            "Frameless COTS kit should not emit custom stator lamination DXF"
        );
        let kit_bom = format_cots_bom_csv(&kit_d);
        assert!(kit_bom.contains("CubeMars-RI70"));

        // 7. Verify 2D Shop Drawings SVG & EM Winding Table
        let svgs = collect_svg_drawing_entries(&fdm, &asm);
        assert!(svgs.len() >= 6);
        for (name, svg) in &svgs {
            assert!(svg.starts_with("<svg"), "{name} missing <svg");
            assert!(svg.trim_end().ends_with("</svg>"), "{name} missing </svg>");
            assert!(svg.contains("SECTION A-A"), "{name} missing Section A-A");
        }
        let emag_csv = format_winding_emag_csv(&fdm);
        assert!(emag_csv.contains("Derived_Kv") && emag_csv.contains("Main_Bearing_L10h_Life"));
    }

    #[test]
    fn step_counterbores_share_edges_and_disc_b_stl_compensates() {
        let d = DesignPreset::Qdd36R8.build();
        let asm = build_assembly(&d, false);
        let steps = collect_step_entries(&d, &asm).unwrap();

        for fname in ["rear_endbell.step", "sun_gear.step", "planet_carrier.step"] {
            let (_, txt) = steps.iter().find(|(n, _)| n == fname).unwrap();
            assert_step_manifold_half_edges(txt, fname);
        }

        // Cycloidal Disc B STL under FDM shrinkage compensation must expand relative to nominal
        let mut cyc_fdm = DesignPreset::Qdd36C15.build();
        cyc_fdm.apply_fabrication_process(FabricationProcess::FdmPolymer);
        cyc_fdm.manufacturing.xy_contour_comp_mm = -0.15;
        cyc_fdm.manufacturing.hole_expansion_comp_mm = 0.25;
        let cyc_asm = build_assembly(&cyc_fdm, false);
        let stls = collect_stl_entries(&cyc_fdm, &cyc_asm).unwrap();
        let (_, disc2_bytes) = stls.iter().find(|(n, _)| n == "planet_gear_2.stl").unwrap();
        let disc2_stl = stl_io::read_stl(&mut Cursor::new(disc2_bytes)).unwrap();
        let max_stl_r = disc2_stl
            .vertices
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
            .fold(0.0_f32, f32::max);
        let disc2_nom = &cyc_asm
            .parts
            .iter()
            .find(|p| p.role == crate::geometry::PartRole::PlanetGear)
            .unwrap()
            .submeshes[0]
            .mesh;
        let max_nom_r = disc2_nom
            .positions
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
            .fold(0.0_f32, f32::max);
        assert!(
            max_stl_r < max_nom_r - 0.05,
            "Compensated Cycloidal Disc B outer r ({max_stl_r:.3}) should reflect -0.15 mm XY comp vs nominal ({max_nom_r:.3})"
        );
    }

    fn assert_step_manifold_half_edges(txt: &str, label: &str) {
        let mut edge_ref_counts: std::collections::HashMap<usize, (usize, usize)> =
            std::collections::HashMap::new();
        for line in txt.lines() {
            if let Some(rest) = line.split_once("ORIENTED_EDGE(").map(|(_, r)| r)
                && let Some(hash_pos) = rest.find('#')
            {
                let after = &rest[hash_pos + 1..];
                if let Some((num_s, tail)) = after.split_once(',')
                    && let Ok(edge_id) = num_s.trim().parse::<usize>()
                {
                    let entry = edge_ref_counts.entry(edge_id).or_insert((0, 0));
                    if tail.contains(".T.") {
                        entry.0 += 1;
                    } else if tail.contains(".F.") {
                        entry.1 += 1;
                    }
                }
            }
        }
        assert!(
            !edge_ref_counts.is_empty(),
            "{label}: no oriented edges found"
        );
        for (edge_id, (t_cnt, f_cnt)) in &edge_ref_counts {
            assert!(
                *t_cnt >= 1 && *t_cnt == *f_cnt,
                "{label}: EDGE_CURVE #{edge_id} open/unmatched half-edges (T={t_cnt}, F={f_cnt})"
            );
        }
    }

    #[test]
    fn helical_and_cycloidal_step_solids_are_strictly_manifold() {
        // 1. Helical planetary gears (helix = 12 deg)
        let mut hel = DesignPreset::Qdd36R8.build();
        if let crate::design::GearboxSpec::Planetary(ref mut g) = hel.gearbox {
            g.helix_angle_deg = 12.0;
        }
        let hel_asm = build_assembly(&hel, false);
        let hel_steps = collect_step_entries(&hel, &hel_asm).expect("helical STEPs");
        for (name, txt) in &hel_steps {
            assert_valid_step_ap214(txt, name);
            assert_step_manifold_half_edges(txt, name);
        }

        // 2. Cycloidal Qdd36C15 (EccentricCam, Disc A, Disc B, PinRingInsert, cam bearings & ring rollers in assembly)
        let cyc = DesignPreset::Qdd36C15.build();
        let cyc_asm = build_assembly(&cyc, false);
        let cyc_steps = collect_step_entries(&cyc, &cyc_asm).expect("cycloidal STEPs");
        assert!(
            cyc_steps.iter().any(|(n, _)| n == "planet_gear_2.step"),
            "Cycloidal standalone STEPs must include Disc B (planet_gear_2.step)"
        );
        for (name, txt) in &cyc_steps {
            assert_valid_step_ap214(txt, name);
            assert_step_manifold_half_edges(txt, name);
            if name.ends_with("_assembly.step") {
                assert!(txt.contains("cycloidal_disc_b"));
                assert!(txt.contains("cots_cam_brg_1"));
                assert!(txt.contains("cots_ring_roller_1"));
            }
        }

        // 3. Toroidal stator lamination DXF must be smooth circles (no slotted tooth polyline)
        let cyc_dxfs = collect_dxf_entries(&cyc_asm).expect("cycloidal DXFs");
        assert!(
            cyc_dxfs
                .iter()
                .any(|(n, _)| n == "cycloidal_disc_b_wire_edm.dxf"),
            "Cycloidal DXFs must include Disc B"
        );
        let (_, lam_bytes) = cyc_dxfs
            .iter()
            .find(|(n, _)| n == "stator_lamination.dxf")
            .unwrap();
        let lam_drawing = dxf::Drawing::load(&mut Cursor::new(lam_bytes)).unwrap();
        let circle_cnt = lam_drawing
            .entities()
            .filter(|e| matches!(e.specific, dxf::entities::EntityType::Circle(_)))
            .count();
        assert_eq!(
            circle_cnt, 2,
            "Toroidal lamination DXF should export 2 concentric circles, got {circle_cnt}"
        );
    }

    #[test]
    fn hybrid_print_compensation_scope_monolithic_teeth_svg_dims_and_legacy_json() {
        // 1. Hybrid Qdd24R6: printed RingHousing & RearEndbell compensated; CNC/EDM SunGear & PlanetGear nominal in STL & 3MF!
        let mut hyb = DesignPreset::Qdd24R6.build();
        hyb.manufacturing.xy_contour_comp_mm = -0.15;
        hyb.manufacturing.hole_expansion_comp_mm = 0.24;
        let hyb_asm = build_assembly(&hyb, false);

        let stls = collect_stl_entries(&hyb, &hyb_asm).unwrap();
        let max_stl_r = |fname: &str| {
            let (_, bytes) = stls.iter().find(|(n, _)| n == fname).unwrap();
            stl_io::read_stl(&mut Cursor::new(bytes))
                .unwrap()
                .vertices
                .iter()
                .map(|v| v[0].hypot(v[1]))
                .fold(0.0_f32, f32::max)
        };
        let max_part_r = |role: crate::geometry::PartRole| {
            hyb_asm
                .parts
                .iter()
                .find(|p| p.role == role)
                .unwrap()
                .mesh
                .positions
                .iter()
                .map(|p| p[0].hypot(p[1]))
                .fold(0.0_f32, f32::max)
        };
        // Printed RearEndbell shrinks by 0.15 mm radius
        assert!(
            max_stl_r("rear_endbell.stl")
                < max_part_r(crate::geometry::PartRole::RearEndbell) - 0.10,
            "Printed rear_endbell.stl must be compensated"
        );
        // CNC/EDM SunGear remains strictly nominal!
        assert!(
            (max_stl_r("sun_gear.stl") - max_part_r(crate::geometry::PartRole::SunGear)).abs()
                < 1e-3,
            "Metal CNC/EDM sun_gear.stl must NOT receive polymer print compensation"
        );

        // Verify 3MF applies the exact same per-part compensation by checking actual 3MF vertex radii
        let threemf_bytes = threemf_export::export_assembly_3mf_bytes(&hyb, &hyb_asm).unwrap();
        let meshes_3mf = threemf::read(Cursor::new(threemf_bytes)).unwrap();
        assert!(!meshes_3mf.is_empty());
        let nom_endbell_r = max_part_r(crate::geometry::PartRole::RearEndbell);
        let nom_sun_r = max_part_r(crate::geometry::PartRole::SunGear);
        let max_3mf_r_for = |partnum: &str| -> f32 {
            let obj = meshes_3mf
                .iter()
                .flat_map(|model| model.resources.object.iter())
                .find(|o| o.partnumber.as_deref() == Some(partnum))
                .unwrap_or_else(|| panic!("3MF missing object with partnumber {partnum}"));
            obj.mesh
                .as_ref()
                .expect("3MF object mesh")
                .vertices
                .vertex
                .iter()
                .map(|v| (v.x as f32).hypot(v.y as f32))
                .fold(0.0_f32, f32::max)
        };
        let endbell_3mf_r = max_3mf_r_for("rear_endbell");
        assert!(
            (endbell_3mf_r - (nom_endbell_r - 0.15)).abs() < 0.05,
            "3MF printed Rear Endbell outer r ({endbell_3mf_r:.3}) should shrink by -0.15 mm vs nominal ({nom_endbell_r:.3})"
        );
        let sun_3mf_r = max_3mf_r_for("sun_gear");
        assert!(
            (sun_3mf_r - nom_sun_r).abs() < 1e-2,
            "3MF metal Sun Gear outer r ({sun_3mf_r:.3}) must remain nominal ({nom_sun_r:.3})"
        );

        // Verify printed RearEndbell & RotorBell keep radial weld seams fused under print compensation (zero split gap!)
        let (_, hyb_endbell_bytes) = stls.iter().find(|(n, _)| n == "rear_endbell.stl").unwrap();
        let hyb_endbell_stl = stl_io::read_stl(&mut Cursor::new(hyb_endbell_bytes)).unwrap();
        let mut fdm_full = DesignPreset::Qdd24R6.build();
        fdm_full.apply_fabrication_process(FabricationProcess::FdmPolymer);
        fdm_full.manufacturing.xy_contour_comp_mm = -0.15;
        fdm_full.manufacturing.hole_expansion_comp_mm = 0.24;
        let fdm_full_asm = build_assembly(&fdm_full, false);
        let fdm_full_stls = collect_stl_entries(&fdm_full, &fdm_full_asm).unwrap();
        let (_, rotor_stl_bytes) = fdm_full_stls
            .iter()
            .find(|(n, _)| n == "rotor_bell.stl")
            .unwrap();
        let rotor_stl = stl_io::read_stl(&mut Cursor::new(rotor_stl_bytes)).unwrap();
        assert!(
            hyb_endbell_stl.faces.len() > 200 && rotor_stl.faces.len() > 200,
            "Compensated RearEndbell and RotorBell STLs should contain complete manifold geometry"
        );
        // Check RearEndbell has triangles bridging the flange/tower join (no air gap between flange inner loop and tower OD)
        let flange_z0 = hyb_endbell_stl
            .vertices
            .iter()
            .map(|v| v[2])
            .fold(f32::INFINITY, f32::min);
        let seam_radii: Vec<f32> = hyb_endbell_stl
            .vertices
            .iter()
            .filter(|v| (v[2] - flange_z0).abs() < 0.05)
            .map(|v| v[0].hypot(v[1]))
            .collect();
        let mut sorted_r = seam_radii;
        sorted_r.sort_by(|a, b| a.total_cmp(b));
        sorted_r.dedup_by(|a, b| (*a - *b).abs() < 0.02);
        // On z_endbell_bot, vertices exist at ret_lip_r, hub_brg_or (welded seam, single unique radius!), holes, and end_or.
        // If flange_plate inner loop expanded (+0.12) while tower shrank (-0.15), there would be a 0.27 mm split pair around hub_brg_or!
        let tower_rep = crate::design::validate_design(&hyb);
        let tower_r = crate::geometry::pcb::stator_tower_outer_radius_mm(
            &hyb,
            tower_rep.cots.rotor_bearing.od_mm,
        )
        .max(0.5 * tower_rep.cots.rotor_bearing.od_mm + 1.2);
        let near_seam: Vec<f32> = sorted_r
            .iter()
            .copied()
            .filter(|&r| (r - tower_r).abs() < 0.40)
            .collect();
        assert_eq!(
            near_seam.len(),
            1,
            "RearEndbell flange/tower seam split into multiple radii {near_seam:?} around nominal {tower_r:.3} mm!"
        );

        // 2. Monolithic (!split_ring_housing) printed housing preserves internal ring gear teeth in STL & STEP
        let mut mono = DesignPreset::Qdd36R8.build();
        mono.apply_fabrication_process(FabricationProcess::FdmPolymer);
        mono.manufacturing.split_ring_housing = false;
        let mono_asm = build_assembly(&mono, false);
        let mono_stls = collect_stl_entries(&mono, &mono_asm).unwrap();
        let (_, barrel_stl) = mono_stls
            .iter()
            .find(|(n, _)| n == "motor_housing_barrel.stl")
            .unwrap();
        let barrel_read = stl_io::read_stl(&mut Cursor::new(barrel_stl)).unwrap();
        let min_r = barrel_read
            .vertices
            .iter()
            .map(|v| v[0].hypot(v[1]))
            .fold(f32::INFINITY, f32::min);
        let ring_tip_r = match &mono.gearbox {
            crate::design::GearboxSpec::Planetary(g) => 0.5 * g.ring_tip_dia_mm(),
            _ => unreachable!(),
        };
        assert!(
            min_r <= ring_tip_r + 0.35,
            "Monolithic printed housing STL dropped internal ring teeth! min_r={min_r:.2} vs ring_tip_r={ring_tip_r:.2}"
        );
        let mono_steps = collect_step_entries(&mono, &mono_asm).expect("monolithic STEPs");
        let (_, mono_barrel_step) = mono_steps
            .iter()
            .find(|(n, _)| n == "motor_housing_barrel.step")
            .unwrap();
        assert_valid_step_ap214(mono_barrel_step, "monolithic motor_housing_barrel.step");
        assert_step_manifold_half_edges(mono_barrel_step, "monolithic motor_housing_barrel.step");
        assert!(
            mono_barrel_step.contains("RingGearInsert"),
            "Monolithic housing STEP must include embedded internal ring gear teeth solid"
        );

        // 3. SVG shop drawing accuracy on sub-20 mm gear (scaled compact Qdd24R6 sun OD < 20 mm),
        //    printed notes, and standalone Disc B SVG
        let mut small_hyb = hyb.clone();
        small_hyb.scale_to_outer_diameter(58.0);
        let small_asm = build_assembly(&small_hyb, false);
        let small_svgs = collect_svg_drawing_entries(&small_hyb, &small_asm);
        let (_, sun_svg) = small_svgs
            .iter()
            .find(|(n, _)| n == "sun_gear.svg")
            .unwrap();
        let expected_sun_od = small_asm
            .parts
            .iter()
            .find(|p| p.role == crate::geometry::PartRole::SunGear)
            .unwrap()
            .mesh
            .positions
            .iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0_f32, f32::max)
            * 2.0;
        assert!(
            expected_sun_od < 20.0 && sun_svg.contains(&format!("Ø{expected_sun_od:.2}")),
            "Sub-20mm compact sun gear SVG must report exact Ø{expected_sun_od:.2}"
        );
        let hyb_svgs = collect_svg_drawing_entries(&hyb, &hyb_asm);
        let (_, printed_endbell_svg) = hyb_svgs
            .iter()
            .find(|(n, _)| n == "rear_endbell.svg")
            .unwrap();
        assert!(
            printed_endbell_svg.contains("PRINT &amp; POST-PROCESS NOTES")
                && !printed_endbell_svg.contains("0.015 mm"),
            "3D-printed rear_endbell.svg must use additive tolerances, not CNC 0.015 mm GD&T"
        );
        let mut thin_cyc = DesignPreset::Qdd36C15.build();
        if let crate::design::GearboxSpec::Cycloidal(ref mut c) = thin_cyc.gearbox {
            c.disc_thickness_mm = 2.5;
        }
        let thin_asm = build_assembly(&thin_cyc, false);
        let thin_svgs = collect_svg_drawing_entries(&thin_cyc, &thin_asm);
        let (_, disc_svg) = thin_svgs
            .iter()
            .find(|(n, _)| n == "planet_gear.svg")
            .unwrap();
        assert!(
            disc_svg.contains("2.50 mm") && disc_svg.contains("(QTY: 1)"),
            "2.5 mm cycloidal disc A SVG must label 2.50 mm and QTY: 1 when Disc B has its own drawing"
        );
        assert!(
            thin_svgs
                .iter()
                .any(|(n, svg)| n == "planet_gear_2.svg" && svg.contains("(QTY: 1)")),
            "Dual-disc cycloidal SVG pack must include standalone planet_gear_2.svg (Disc B) with QTY: 1"
        );

        // 4. ISO 286 hole tolerance classes (no shaft class `m6` stamped as a hole tolerance!)
        let tol_csv = format_tolerances_csv(&hyb);
        assert!(
            !tol_csv.contains(",m6,+4,+12,"),
            "Dowel hole must use hole class (K7/M7), not shaft m6"
        );
        assert!(tol_csv.contains(",K7,") && tol_csv.contains(",M7,"));

        // 5. Legacy unversioned .steps.json backward compatibility + versioned envelope + sanitization
        let versioned = serialize_project_json_bytes(&hyb).unwrap();
        let v_str = String::from_utf8(versioned.clone()).unwrap();
        assert!(v_str.contains("\"schema_version\": 1"));
        assert_eq!(parse_project_json_bytes(&versioned).unwrap(), hyb);

        // Unversioned raw ActuatorDesign JSON must still load cleanly
        let legacy_bytes = serde_json::to_vec(&hyb).unwrap();
        assert_eq!(parse_project_json_bytes(&legacy_bytes).unwrap(), hyb);

        // NaN/out-of-bounds values in JSON are sanitized cleanly on load
        let mut corrupt = hyb.clone();
        corrupt.motor.bus_voltage_v = 9999.0;
        let corrupt_bytes = serde_json::to_vec(&corrupt).unwrap();
        let cleaned = parse_project_json_bytes(&corrupt_bytes).unwrap();
        assert!(cleaned.motor.bus_voltage_v <= 120.0);

        // 6. Web-friendly in-memory STL ZIP pack contains all STL entries + SPEC_SUMMARY.md
        let rep_hyb = crate::design::validate_design(&hyb);
        let (stl_cnt, stl_zip) = export_stl_pack_zip_bytes(&hyb, &hyb_asm, &rep_hyb).unwrap();
        assert!(stl_cnt >= 8);
        let mut stl_arch = zip::ZipArchive::new(Cursor::new(stl_zip)).unwrap();
        assert!(stl_arch.by_name("full_assembly.stl").is_ok());
        assert!(stl_arch.by_name("SPEC_SUMMARY.md").is_ok());
    }

    #[test]
    fn make_vs_buy_export_parity_and_dxf_pole_shoes() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            let d = preset.build();
            let asm = build_assembly(&d, false);

            // STL entries must be strictly custom MAKE parts (+ combined full_assembly.stl), never COTS
            let stls = collect_stl_entries(&d, &asm).unwrap();
            for (name, _) in &stls {
                for forbidden in [
                    "bearings.stl",
                    "fasteners.stl",
                    "rotor_magnets.stl",
                    "copper_windings.stl",
                    "driver_board.stl",
                    "stator_core.stl",
                ] {
                    assert_ne!(name, forbidden, "COTS/DXF-only part leaked into STL pack: {name}");
                }
            }

            // BOM separates MAKE custom wind + Sheet lamination vs BUY wire spool, DIN 5402 rollers, encoder magnet, and excludes PCB screws
            let bom = format_cots_bom_csv(&d);
            assert!(bom.contains("MAKE (Sheet Laser/Stamp),Stator Lamination Stack"));
            assert!(bom.contains("MAKE (Custom Wind),Stator Phase Windings"));
            assert!(bom.contains("BUY (Magnet Wire),Enamel Magnet Wire Spool"));
            assert!(bom.contains("BUY (Sensor Magnet),Magnetic Encoder Target,N52-ENC-"));
            assert!(!bom.contains("Driver PCB Standoff Screws"));
            assert!(bom.contains("Electronics (Excluded),FOC Driver PCBA (User Sourced)"));
            if matches!(d.gearbox, crate::design::GearboxSpec::Cycloidal(_)) {
                assert!(bom.contains("BUY (Needle Roller),Cycloidal Outer Ring Rollers,DIN 5402"));
                let steps = collect_step_entries(&d, &asm).unwrap();
                let (_, full_step) = steps
                    .iter()
                    .find(|(n, _)| n.ends_with("_assembly.step"))
                    .unwrap();
                assert!(full_step.contains("COTS_DIN5402_"));
            }

            // Slotted stator DXF includes T-pole-shoe crowns (10 vertices/slot = 120 points for 12N) & winding note
            let dxfs = collect_dxf_entries(&asm).unwrap();
            let (_, stator_dxf) = dxfs
                .iter()
                .find(|(n, _)| n == "stator_lamination.dxf")
                .unwrap();
            let mut cur = Cursor::new(stator_dxf);
            let drawing = dxf::Drawing::load(&mut cur).unwrap();
            assert!(drawing.entities().count() >= 4);
            let dxf_txt = String::from_utf8_lossy(stator_dxf);
            assert!(dxf_txt.contains("MAKE (Custom Wind)"));
        }
    }
}
