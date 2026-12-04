use std::sync::{Mutex, mpsc};

use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, IoTaskPool};

use crate::design::{ActuatorDesign, validate_design};
use crate::export::{
    export_all_stls, export_assembly_3mf, export_manufacturing_pack_zip_with_report,
    format_spec_markdown_with_report, load_project_json, save_project_json,
};
use crate::geometry::{BuildOptions, build_assembly_with_report};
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

/// Non-blocking project open via `IoTaskPool` + `rfd::AsyncFileDialog` (prevents macOS ComputeTaskPool <-> MainThread deadlock).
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
            let path = handle.path().to_path_buf();
            let _ = tx.send(IoEvent::Working(format!("LOADING {}...", path.display())));
            let ev = match load_project_json(&path) {
                Ok(design) => IoEvent::LoadedDesign {
                    design: Box::new(design),
                    source: path.display().to_string(),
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
            let path = handle.path().to_path_buf();
            let _ = tx.send(IoEvent::Working("SAVING .STEPS.JSON...".to_string()));
            let ev = match save_project_json(&design, &path) {
                Ok(()) => IoEvent::Done {
                    message: format!("Saved {}", path.display()),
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

/// Non-blocking 3MF, STL folder, or Manufacturing Pack ZIP export:
/// file dialogs run on `IoTaskPool` (preventing macOS ComputeTaskPool <-> MainThread deadlock),
/// then CPU-bound CAD/STEP/STL/ZIP work runs on `AsyncComputeTaskPool` reusing a single `ValidationReport`.
pub fn begin_export(kind: ExportKind, studio: &mut StudioState, channel: &IoChannel) {
    if studio.export_in_flight {
        return;
    }
    studio.export_in_flight = true;
    studio.loading_message = Some(match kind {
        ExportKind::ThreeMf => "SELECT 3MF EXPORT PATH...".to_string(),
        ExportKind::StlPack => "SELECT STL EXPORT FOLDER...".to_string(),
        ExportKind::ManufacturingPack => "SELECT MFG PACK (.ZIP) PATH...".to_string(),
    });

    let design = studio.design.clone();
    let tx = channel.tx.clone();

    IoTaskPool::get()
        .spawn(async move {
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
                            let report = validate_design(&design);
                            let asm = build_assembly_with_report(
                                &design,
                                &report,
                                false,
                                BuildOptions::EXPORT,
                            );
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
                            let report = validate_design(&design);
                            let asm = build_assembly_with_report(
                                &design,
                                &report,
                                false,
                                BuildOptions::EXPORT,
                            );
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
                            let report = validate_design(&design);
                            let asm = build_assembly_with_report(
                                &design,
                                &report,
                                false,
                                BuildOptions::EXPORT,
                            );
                            let ev = match export_all_stls(&design, &asm, &dir) {
                                Ok(files) => {
                                    let perf =
                                        analyze_performance_with_report(&design, &report, 25.0);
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
        })
        .detach();
}
