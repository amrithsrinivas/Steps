use std::io::{Cursor, Write};
use std::path::Path;

use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipWriter};

use crate::design::ActuatorDesign;
use crate::geometry::GeneratedAssembly;

use super::bom::{
    format_assembly_instructions_md, format_cots_bom_csv, format_tolerances_csv,
    format_winding_emag_csv,
};
use super::drawing_svg::collect_svg_drawing_entries;
use super::dxf_export::collect_dxf_entries;
use super::project::{format_spec_markdown, serialize_project_json_bytes};
use super::step::collect_step_entries;
use super::stl::collect_stl_entries;
use super::threemf_export::export_assembly_3mf_bytes;

/// Bundle a complete manufacturing package (AP214 STEP, R2010 DXF, compensated STL, 3MF,
/// project JSON, COTS BOM CSV, Tolerances CSV, and Assembly Guide) as in-memory `.zip` bytes.
pub fn export_manufacturing_pack_zip_bytes(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<u8>, String> {
    let cursor = Cursor::new(Vec::with_capacity(512 * 1024));
    let mut zip = ZipWriter::new(cursor);
    let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);

    let safe_name = design.name.to_lowercase().replace([' ', '/'], "_");

    for (name, txt) in collect_step_entries(design, asm)? {
        zip.start_file(format!("step/{name}"), opts)
            .map_err(|e| format!("ZIP STEP error: {e}"))?;
        zip.write_all(txt.as_bytes())
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    for (name, bytes) in collect_dxf_entries(asm)? {
        zip.start_file(format!("dxf/{name}"), opts)
            .map_err(|e| format!("ZIP DXF error: {e}"))?;
        zip.write_all(&bytes)
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    for (name, bytes) in collect_stl_entries(design, asm)? {
        zip.start_file(format!("stl/{name}"), opts)
            .map_err(|e| format!("ZIP STL error: {e}"))?;
        zip.write_all(&bytes)
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    for (name, svg_txt) in collect_svg_drawing_entries(design, asm) {
        zip.start_file(format!("drawings/{name}"), opts)
            .map_err(|e| format!("ZIP SVG error: {e}"))?;
        zip.write_all(svg_txt.as_bytes())
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    let threemf_bytes = export_assembly_3mf_bytes(design, asm)?;
    zip.start_file(format!("{safe_name}.3mf"), opts)
        .map_err(|e| format!("ZIP 3MF error: {e}"))?;
    zip.write_all(&threemf_bytes)
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let json_bytes = serialize_project_json_bytes(design)?;
    zip.start_file(format!("{safe_name}.steps.json"), opts)
        .map_err(|e| format!("ZIP JSON error: {e}"))?;
    zip.write_all(&json_bytes)
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let bom_csv = format_cots_bom_csv(design);
    zip.start_file("bom/bom_cots_hardware.csv", opts)
        .map_err(|e| format!("ZIP BOM CSV error: {e}"))?;
    zip.write_all(bom_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let tol_csv = format_tolerances_csv(design);
    zip.start_file("bom/machining_tolerances.csv", opts)
        .map_err(|e| format!("ZIP tolerance CSV error: {e}"))?;
    zip.write_all(tol_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let emag_csv = format_winding_emag_csv(design);
    zip.start_file("bom/winding_and_performance.csv", opts)
        .map_err(|e| format!("ZIP winding CSV error: {e}"))?;
    zip.write_all(emag_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let spec_md = format_spec_markdown(design);
    zip.start_file("SPEC_SUMMARY.md", opts)
        .map_err(|e| format!("ZIP spec error: {e}"))?;
    zip.write_all(spec_md.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let guide_md = format_assembly_instructions_md(design);
    zip.start_file("ASSEMBLY_INSTRUCTIONS.md", opts)
        .map_err(|e| format!("ZIP guide error: {e}"))?;
    zip.write_all(guide_md.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let finished = zip
        .finish()
        .map_err(|e| format!("Failed to finalize manufacturing ZIP: {e}"))?;
    Ok(finished.into_inner())
}

/// Write a complete Manufacturing Pack `.zip` archive to disk.
pub fn export_manufacturing_pack_zip(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    path: &Path,
) -> Result<(), String> {
    let bytes = export_manufacturing_pack_zip_bytes(design, asm)?;
    std::fs::write(path, bytes)
        .map_err(|e| format!("Failed to write {}: {e}", path.display()))
}
