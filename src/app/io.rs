use std::sync::{Mutex, mpsc};

use bevy::prelude::*;
use bevy::tasks::IoTaskPool;

use crate::design::{ActuatorDesign, ValidationReport, validate_design};
use crate::export::parse_project_json_bytes;
#[cfg(target_arch = "wasm32")]
use crate::export::{
    export_manufacturing_pack_zip_bytes_with_report, export_stl_pack_zip_bytes,
    serialize_project_json_bytes, threemf_export::export_assembly_3mf_bytes,
};
#[cfg(not(target_arch = "wasm32"))]
use crate::export::{
    export_all_stls, export_assembly_3mf, export_manufacturing_pack_zip_with_report,
    format_spec_markdown_with_report, load_project_json, save_project_json,
};
use crate::geometry::{BuildOptions, GeneratedAssembly, build_assembly_with_report};
#[cfg(not(target_arch = "wasm32"))]
use crate::sim::analyze_performance_with_report;

use super::state::{ExportKind, StudioState};

#[derive(Debug)]
pub enum IoEvent {
    Working(String),
    LoadedDesign {
        design: Box<ActuatorDesign>,
        source: String,
    },
    Done {
        message: String,
        is_error: bool,
    },
    Cancelled,
}

#[derive(Resource)]
pub struct IoChannel {
    tx: mpsc::Sender<IoEvent>,
    rx: Mutex<mpsc::Receiver<IoEvent>>,
}

impl Default for IoChannel {
    fn default() -> Self {
        let (tx, rx) = mpsc::channel();
        Self {
            tx,
            rx: Mutex::new(rx),
        }
    }
}

impl IoChannel {
    pub fn drain_events(&self) -> Vec<IoEvent> {
        let Ok(rx) = self.rx.lock() else {
            return Vec::new();
        };
        let mut out = Vec::new();
        while let Ok(ev) = rx.try_recv() {
            out.push(ev);
        }
        out
    }
}

fn build_export_context(design: &ActuatorDesign) -> (ValidationReport, GeneratedAssembly) {
    let report = validate_design(design);
    let asm = build_assembly_with_report(design, &report, false, BuildOptions::EXPORT);
    (report, asm)
}

fn loaded_event_from_bytes(bytes: &[u8], source: String) -> IoEvent {
    match parse_project_json_bytes(bytes) {
        Ok(design) => IoEvent::LoadedDesign {
            design: Box::new(design),
            source,
        },
        Err(message) => IoEvent::Done {
            message,
            is_error: true,
        },
    }
}

/// Non-blocking project open via `IoTaskPool` + `rfd::AsyncFileDialog`.
pub fn begin_open_project(studio: &mut StudioState, channel: &IoChannel) {
    if studio.export_in_flight {
        return;
    }
    studio.export_in_flight = true;
    studio.loading_message = Some("SELECT PROJECT FILE...".to_string());
    let tx = channel.tx.clone();

    IoTaskPool::get()
        .spawn(async move {
            let Some(handle) = rfd::AsyncFileDialog::new()
                .add_filter("Steps Project", &["json"])
                .pick_file()
                .await
            else {
                let _ = tx.send(IoEvent::Cancelled);
                return;
            };
            #[cfg(not(target_arch = "wasm32"))]
            let ev = {
                let path = handle.path().to_path_buf();
                let _ = tx.send(IoEvent::Working(format!("LOADING {}...", path.display())));
                match load_project_json(&path) {
                    Ok(design) => IoEvent::LoadedDesign {
                        design: Box::new(design),
                        source: path.display().to_string(),
                    },
                    Err(message) => IoEvent::Done {
                        message,
                        is_error: true,
                    },
                }
            };
            #[cfg(target_arch = "wasm32")]
            let ev = {
                let name = handle.file_name();
                let _ = tx.send(IoEvent::Working(format!("LOADING {name}...")));
                let bytes = handle.read().await;
                let _ = &loaded_event_from_bytes;
                loaded_event_from_bytes(&bytes, name)
            };
            #[cfg(not(target_arch = "wasm32"))]
            let _ = &loaded_event_from_bytes;
            let _ = tx.send(ev);
        })
        .detach();
}

/// Non-blocking project save via `IoTaskPool` + `rfd::AsyncFileDialog`.
pub fn begin_save_project(studio: &mut StudioState, channel: &IoChannel) {
    if studio.export_in_flight {
        return;
    }
    studio.export_in_flight = true;
    studio.loading_message = Some("SELECT SAVE LOCATION...".to_string());
    let design = studio.design.clone();
    let tx = channel.tx.clone();

    IoTaskPool::get()
        .spawn(async move {
            let Some(handle) = rfd::AsyncFileDialog::new()
                .set_file_name(format!("{}.steps.json", design.name))
                .save_file()
                .await
            else {
                let _ = tx.send(IoEvent::Cancelled);
                return;
            };
            #[cfg(not(target_arch = "wasm32"))]
            let ev = {
                let path = handle.path().to_path_buf();
                let _ = tx.send(IoEvent::Working("SAVING .STEPS.JSON...".to_string()));
                match save_project_json(&design, &path) {
                    Ok(()) => IoEvent::Done {
                        message: format!("Saved {}", path.display()),
                        is_error: false,
                    },
                    Err(message) => IoEvent::Done {
                        message,
                        is_error: true,
                    },
                }
            };
            #[cfg(target_arch = "wasm32")]
            let ev = {
                let _ = tx.send(IoEvent::Working("SAVING .STEPS.JSON...".to_string()));
                match serialize_project_json_bytes(&design) {
                    Ok(bytes) => write_web_file_result(&handle, &bytes, format!("Saved {}", handle.file_name())).await,
                    Err(message) => IoEvent::Done {
                        message,
                        is_error: true,
                    },
                }
            };
            let _ = tx.send(ev);
        })
        .detach();
}

/// Non-blocking 3MF, STL export, or Manufacturing Pack ZIP export.
pub fn begin_export(kind: ExportKind, studio: &mut StudioState, channel: &IoChannel) {
    if studio.export_in_flight {
        return;
    }
    studio.export_in_flight = true;
    studio.loading_message = Some(match kind {
        ExportKind::ThreeMf => "SELECT 3MF EXPORT PATH...".to_string(),
        #[cfg(not(target_arch = "wasm32"))]
        ExportKind::StlPack => "SELECT STL EXPORT FOLDER...".to_string(),
        #[cfg(target_arch = "wasm32")]
        ExportKind::StlPack => "PREPARING STL PACK (.ZIP)...".to_string(),
        ExportKind::ManufacturingPack => "SELECT MFG PACK (.ZIP) PATH...".to_string(),
    });

    let design = studio.design.clone();
    let tx = channel.tx.clone();

    #[cfg(not(target_arch = "wasm32"))]
    IoTaskPool::get()
        .spawn(async move {
            begin_export_native(kind, design, tx).await;
        })
        .detach();

    #[cfg(target_arch = "wasm32")]
    IoTaskPool::get()
        .spawn(async move {
            begin_export_web(kind, design, tx).await;
        })
        .detach();
}

#[cfg(not(target_arch = "wasm32"))]
async fn begin_export_native(
    kind: ExportKind,
    design: ActuatorDesign,
    tx: mpsc::Sender<IoEvent>,
) {
    use bevy::tasks::AsyncComputeTaskPool;

    match kind {
        ExportKind::ManufacturingPack => {
            let Some(handle) = rfd::AsyncFileDialog::new()
                .set_file_name(format!("{}_mfg_pack.zip", design.name))
                .add_filter("Manufacturing Pack ZIP", &["zip"])
                .save_file()
                .await
            else {
                let _ = tx.send(IoEvent::Cancelled);
                return;
            };
            let path = handle.path().to_path_buf();
            let _ = tx.send(IoEvent::Working(
                "PACKAGING STEP + DXF + STL + COTS BOM...".to_string(),
            ));
            AsyncComputeTaskPool::get()
                .spawn(async move {
                    let (report, asm) = build_export_context(&design);
                    let ev = match export_manufacturing_pack_zip_with_report(
                        &design, &asm, &report, &path,
                    ) {
                        Ok(()) => IoEvent::Done {
                            message: format!(
                                "Exported Manufacturing Pack (.zip: STEP, DXF, STL, BOM) to {}",
                                path.display()
                            ),
                            is_error: false,
                        },
                        Err(message) => IoEvent::Done {
                            message,
                            is_error: true,
                        },
                    };
                    let _ = tx.send(ev);
                })
                .detach();
        }
        ExportKind::ThreeMf => {
            let Some(handle) = rfd::AsyncFileDialog::new()
                .set_file_name(format!("{}.3mf", design.name))
                .save_file()
                .await
            else {
                let _ = tx.send(IoEvent::Cancelled);
                return;
            };
            let path = handle.path().to_path_buf();
            let _ = tx.send(IoEvent::Working("EXPORTING 3MF ASSEMBLY...".to_string()));
            AsyncComputeTaskPool::get()
                .spawn(async move {
                    let (_report, asm) = build_export_context(&design);
                    let ev = match export_assembly_3mf(&design, &asm, &path) {
                        Ok(()) => IoEvent::Done {
                            message: format!("Exported 3MF to {}", path.display()),
                            is_error: false,
                        },
                        Err(message) => IoEvent::Done {
                            message,
                            is_error: true,
                        },
                    };
                    let _ = tx.send(ev);
                })
                .detach();
        }
        ExportKind::StlPack => {
            let Some(handle) = rfd::AsyncFileDialog::new().pick_folder().await else {
                let _ = tx.send(IoEvent::Cancelled);
                return;
            };
            let dir = handle.path().to_path_buf();
            let _ = tx.send(IoEvent::Working("EXPORTING STL PARTS...".to_string()));
            AsyncComputeTaskPool::get()
                .spawn(async move {
                    let (report, asm) = build_export_context(&design);
                    let ev = match export_all_stls(&design, &asm, &dir) {
                        Ok(files) => {
                            let perf = analyze_performance_with_report(&design, &report, 25.0);
                            let spec_path = dir.join("spec_summary.md");
                            let _ = std::fs::write(
                                &spec_path,
                                format_spec_markdown_with_report(&design, &report, &perf),
                            );
                            IoEvent::Done {
                                message: format!(
                                    "Exported {} STLs + spec_summary.md to {}",
                                    files.len(),
                                    dir.display()
                                ),
                                is_error: false,
                            }
                        }
                        Err(message) => IoEvent::Done {
                            message,
                            is_error: true,
                        },
                    };
                    let _ = tx.send(ev);
                })
                .detach();
        }
    }
}

#[cfg(target_arch = "wasm32")]
async fn write_web_file_result(
    handle: &rfd::FileHandle,
    bytes: &[u8],
    ok_message: String,
) -> IoEvent {
    match handle.write(bytes).await {
        Ok(()) => IoEvent::Done {
            message: ok_message,
            is_error: false,
        },
        Err(e) => IoEvent::Done {
            message: format!("Browser download failed: {e}"),
            is_error: true,
        },
    }
}

#[cfg(target_arch = "wasm32")]
async fn begin_export_web(kind: ExportKind, design: ActuatorDesign, tx: mpsc::Sender<IoEvent>) {
    let default_name = match kind {
        ExportKind::ManufacturingPack => format!("{}_mfg_pack.zip", design.name),
        ExportKind::ThreeMf => format!("{}.3mf", design.name),
        ExportKind::StlPack => format!("{}_stls.zip", design.name),
    };
    let mut dialog = rfd::AsyncFileDialog::new().set_file_name(&default_name);
    if matches!(kind, ExportKind::ManufacturingPack | ExportKind::StlPack) {
        dialog = dialog.add_filter("ZIP Archive", &["zip"]);
    }
    let Some(handle) = dialog.save_file().await else {
        let _ = tx.send(IoEvent::Cancelled);
        return;
    };

    let _ = tx.send(IoEvent::Working(match kind {
        ExportKind::ManufacturingPack => "PACKAGING STEP + DXF + STL + COTS BOM...".to_string(),
        ExportKind::ThreeMf => "EXPORTING 3MF ASSEMBLY...".to_string(),
        ExportKind::StlPack => "PACKAGING COMPENSATED STLS (.ZIP)...".to_string(),
    }));

    let (report, asm) = build_export_context(&design);
    let ev = match kind {
        ExportKind::ManufacturingPack => {
            match export_manufacturing_pack_zip_bytes_with_report(&design, &asm, &report) {
                Ok(bytes) => {
                    write_web_file_result(
                        &handle,
                        &bytes,
                        format!("Downloaded Manufacturing Pack {}", handle.file_name()),
                    )
                    .await
                }
                Err(message) => IoEvent::Done {
                    message,
                    is_error: true,
                },
            }
        }
        ExportKind::ThreeMf => match export_assembly_3mf_bytes(&design, &asm) {
            Ok(bytes) => {
                write_web_file_result(
                    &handle,
                    &bytes,
                    format!("Downloaded 3MF {}", handle.file_name()),
                )
                .await
            }
            Err(message) => IoEvent::Done {
                message,
                is_error: true,
            },
        },
        ExportKind::StlPack => match export_stl_pack_zip_bytes(&design, &asm, &report) {
            Ok((cnt, bytes)) => {
                write_web_file_result(
                    &handle,
                    &bytes,
                    format!("Downloaded {cnt} STLs + SPEC_SUMMARY.md as {}", handle.file_name()),
                )
                .await
            }
            Err(message) => IoEvent::Done {
                message,
                is_error: true,
            },
        },
    };
    let _ = tx.send(ev);
}
