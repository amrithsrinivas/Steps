pub mod bom;
pub mod drawing_svg;
pub mod dxf_export;
pub mod pack;
pub mod project;
pub mod step;
pub mod stl;
pub mod threemf_export;

pub use bom::{
    format_assembly_instructions_md, format_cots_bom_csv, format_tolerances_csv,
    format_winding_emag_csv,
};
pub use drawing_svg::collect_svg_drawing_entries;
pub use dxf_export::{collect_dxf_entries, encode_dxf_bytes};
pub use pack::{export_manufacturing_pack_zip, export_manufacturing_pack_zip_bytes};
pub use project::{format_spec_markdown, load_project_json, save_project_json};
pub use step::{collect_step_entries, export_all_steps, export_part_step_string};
pub use stl::{collect_stl_entries, export_all_stls, export_part_stl};
pub use threemf_export::export_assembly_3mf;

#[cfg(test)]
mod tests {
    use std::fs::File;
    use std::io::{BufReader, Cursor};

    use super::*;
    use crate::design::{DesignPreset, FabricationProcess, GearboxKind};
    use crate::geometry::build_assembly;

    fn assert_valid_step_ap214(text: &str, label: &str) {
        assert!(text.starts_with("ISO-10303-21;"), "{label}: missing STEP header");
        assert!(text.trim_end().ends_with("END-ISO-10303-21;"), "{label}: missing STEP footer");
        assert!(text.contains("AUTOMOTIVE_DESIGN"), "{label}: missing AP214 schema");
        assert!(text.contains("MANIFOLD_SOLID_BREP") || text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"), "{label}: missing B-Rep solid");
        assert!(text.contains("SI_UNIT(.MILLI.,.METRE.)"), "{label}: missing millimeter unit");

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
            let full = stl_io::read_stl(&mut BufReader::new(File::open(&full_stl).unwrap())).unwrap();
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
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15, DesignPreset::Qdd24R6] {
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
            assert!(names.iter().any(|n| n.starts_with("step/") && n.ends_with(".step")));
            assert!(names.iter().any(|n| n == "dxf/pcb_mechanical_outline.dxf"));
            assert!(names.iter().any(|n| n == "dxf/stator_lamination.dxf"));
            assert!(names.iter().any(|n| n == "stl/ring_gear_insert.stl"));
            assert!(names.iter().any(|n| n.starts_with("drawings/") && n.ends_with(".svg")));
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
        let (_, nom_endbell_stl) = nom_stls.iter().find(|(n, _)| n == "rear_endbell.stl").unwrap();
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
        let (_, insert_step) = steps.iter().find(|(n, _)| n == "ring_gear_insert.step").unwrap();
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
            assert!(!edge_ref_counts.is_empty(), "{fname}: no oriented edges found");
            for (edge_id, (t_cnt, f_cnt)) in &edge_ref_counts {
                assert!(
                    *t_cnt >= 1 && *t_cnt == *f_cnt,
                    "{fname}: EDGE_CURVE #{edge_id} open/unmatched half-edges (T={t_cnt}, F={f_cnt})"
                );
            }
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
}
