//! Streaming Manufacturing Pack `.zip` exporter reusing a single `ValidationReport`
//! and writing directly to disk (`BufWriter<File>`) with `Stored` compression for `.3mf`.

#[cfg(not(target_arch = "wasm32"))]
use std::fs::File;
#[cfg(not(target_arch = "wasm32"))]
use std::io::BufWriter;
use std::io::{Cursor, Seek, Write};
#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;

use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipWriter};

use crate::design::{ActuatorDesign, ValidationReport, validate_design};
use crate::geometry::GeneratedAssembly;
use crate::sim::analyze_performance_with_report;

use super::bom::{
    format_assembly_instructions_md_with_report, format_cots_bom_csv_with_report,
    format_tolerances_csv_with_report, format_winding_emag_csv_with_report,
};
use super::drawing_svg::collect_svg_drawing_entries_with_report;
use super::dxf_export::collect_dxf_entries;
use super::project::{format_spec_markdown_with_report, serialize_project_json_bytes};
use super::step::stream_step_entries_with_report;
use super::stl::stream_stl_entries;
use super::threemf_export::export_assembly_3mf_bytes;

fn write_manufacturing_pack_to_zip<W: Write + Seek>(
    writer: W,
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    report: &ValidationReport,
) -> Result<W, String> {
    let mut zip = ZipWriter::new(writer);
    let deflated = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
    // `.3mf` is already a ZIP archive — storing uncompressed avoids double-deflation CPU waste
    let stored = SimpleFileOptions::default().compression_method(CompressionMethod::Stored);

    let raw_safe_name: String = design
        .name
        .to_lowercase()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let safe_name = if raw_safe_name.trim_matches('_').is_empty() {
        "actuator".to_string()
    } else {
        raw_safe_name
    };

    stream_step_entries_with_report(design, asm, report, |name, txt| {
        zip.start_file(format!("step/{name}"), deflated)
            .map_err(|e| format!("ZIP STEP error: {e}"))?;
        zip.write_all(txt.as_bytes())
            .map_err(|e| format!("ZIP write error: {e}"))
    })?;

    for (name, bytes) in collect_dxf_entries(asm)? {
        zip.start_file(format!("dxf/{name}"), deflated)
            .map_err(|e| format!("ZIP DXF error: {e}"))?;
        zip.write_all(&bytes)
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    stream_stl_entries(design, asm, |name, bytes| {
        zip.start_file(format!("stl/{name}"), deflated)
            .map_err(|e| format!("ZIP STL error: {e}"))?;
        zip.write_all(bytes)
            .map_err(|e| format!("ZIP write error: {e}"))
    })?;

    for (name, svg_txt) in collect_svg_drawing_entries_with_report(design, asm, report) {
        zip.start_file(format!("drawings/{name}"), deflated)
            .map_err(|e| format!("ZIP SVG error: {e}"))?;
        zip.write_all(svg_txt.as_bytes())
            .map_err(|e| format!("ZIP write error: {e}"))?;
    }

    let threemf_bytes = export_assembly_3mf_bytes(design, asm)?;
    zip.start_file(format!("{safe_name}.3mf"), stored)
        .map_err(|e| format!("ZIP 3MF error: {e}"))?;
    zip.write_all(&threemf_bytes)
        .map_err(|e| format!("ZIP write error: {e}"))?;
    drop(threemf_bytes);

    let json_bytes = serialize_project_json_bytes(design)?;
    zip.start_file(format!("{safe_name}.steps.json"), deflated)
        .map_err(|e| format!("ZIP JSON error: {e}"))?;
    zip.write_all(&json_bytes)
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let bom_csv = format_cots_bom_csv_with_report(design, report);
    zip.start_file("bom/bom_cots_hardware.csv", deflated)
        .map_err(|e| format!("ZIP BOM CSV error: {e}"))?;
    zip.write_all(bom_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let tol_csv = format_tolerances_csv_with_report(design, report);
    zip.start_file("bom/machining_tolerances.csv", deflated)
        .map_err(|e| format!("ZIP tolerance CSV error: {e}"))?;
    zip.write_all(tol_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let emag_csv = format_winding_emag_csv_with_report(design, report);
    zip.start_file("bom/winding_and_performance.csv", deflated)
        .map_err(|e| format!("ZIP winding CSV error: {e}"))?;
    zip.write_all(emag_csv.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let perf = analyze_performance_with_report(design, report, 25.0);
    let spec_md = format_spec_markdown_with_report(design, report, &perf);
    zip.start_file("SPEC_SUMMARY.md", deflated)
        .map_err(|e| format!("ZIP spec error: {e}"))?;
    zip.write_all(spec_md.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    let guide_md = format_assembly_instructions_md_with_report(design, report);
    zip.start_file("ASSEMBLY_INSTRUCTIONS.md", deflated)
        .map_err(|e| format!("ZIP guide error: {e}"))?;
    zip.write_all(guide_md.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;

    zip.finish()
        .map_err(|e| format!("Failed to finalize manufacturing ZIP: {e}"))
}

/// Bundle a complete manufacturing package into in-memory `.zip` bytes (reusing a precomputed `ValidationReport`).
pub fn export_manufacturing_pack_zip_bytes_with_report(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    report: &ValidationReport,
) -> Result<Vec<u8>, String> {
    let cursor = Cursor::new(Vec::with_capacity(512 * 1024));
    let finished = write_manufacturing_pack_to_zip(cursor, design, asm, report)?;
    Ok(finished.into_inner())
}

/// Bundle a complete manufacturing package into in-memory `.zip` bytes (for tests / web).
pub fn export_manufacturing_pack_zip_bytes(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<u8>, String> {
    let report = validate_design(design);
    export_manufacturing_pack_zip_bytes_with_report(design, asm, &report)
}

/// Stream a complete Manufacturing Pack `.zip` archive directly to disk via `BufWriter<File>`,
/// reusing a single `ValidationReport` (eliminating 10× redundant validation and peak ZIP RAM spikes).
#[cfg(not(target_arch = "wasm32"))]
pub fn export_manufacturing_pack_zip(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    path: &Path,
) -> Result<(), String> {
    let report = validate_design(design);
    export_manufacturing_pack_zip_with_report(design, asm, &report, path)
}

/// Stream a Manufacturing Pack `.zip` archive directly to disk reusing a precomputed `ValidationReport`.
#[cfg(not(target_arch = "wasm32"))]
pub fn export_manufacturing_pack_zip_with_report(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    report: &ValidationReport,
    path: &Path,
) -> Result<(), String> {
    let file =
        File::create(path).map_err(|e| format!("Failed to create {}: {e}", path.display()))?;
    let mut writer = write_manufacturing_pack_to_zip(BufWriter::new(file), design, asm, report)?;
    writer
        .flush()
        .map_err(|e| format!("Failed to flush {}: {e}", path.display()))
}
