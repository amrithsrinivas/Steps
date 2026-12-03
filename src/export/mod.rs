pub mod project;
pub mod stl;
pub mod threemf_export;

pub use project::{format_spec_markdown, load_project_json, save_project_json};
pub use stl::{export_all_stls, export_part_stl};
pub use threemf_export::export_assembly_3mf;

#[cfg(test)]
mod tests {
    use std::fs::File;
    use std::io::BufReader;

    use super::*;
    use crate::design::DesignPreset;
    use crate::geometry::build_assembly;

    #[test]
    fn stl_and_3mf_and_json_roundtrip() {
        let design = DesignPreset::Qdd36R8.build();
        let asm = build_assembly(&design, false);

        let dir = std::env::temp_dir().join("steps_export_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let files = export_all_stls(&design, &asm, &dir).expect("export all stls");
        assert!(files.len() >= 7);
        for f in &files {
            let mut reader = BufReader::new(File::open(f).unwrap());
            let stl = stl_io::read_stl(&mut reader).expect("read back binary STL");
            assert!(!stl.faces.is_empty(), "STL {} had 0 faces", f.display());
        }

        let threemf_path = dir.join("qdd_36_r8.3mf");
        export_assembly_3mf(&design, &asm, &threemf_path).expect("export 3MF");
        let reader = BufReader::new(File::open(&threemf_path).unwrap());
        let meshes = threemf::read(reader).expect("read back 3MF");
        assert!(!meshes.is_empty(), "3MF contained no readable meshes");

        let json_path = dir.join("qdd_36_r8.steps.json");
        save_project_json(&design, &json_path).expect("save JSON");
        let loaded = load_project_json(&json_path).expect("load JSON");
        assert_eq!(loaded, design);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
