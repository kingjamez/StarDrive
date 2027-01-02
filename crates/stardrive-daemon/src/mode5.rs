//! Mode 5 Embedded Offline Plate Solver, Messier/NGC/Planet Catalog & Live Star Map Projection.
//!
//! Powered directly by the Rust `startrack-*` crates when compiled with the default `mode5-solver`
//! feature, with clean zero-overhead fallbacks when built standalone (`--no-default-features`).

use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use stardrive_cam::GrayFrame;
use stardrive_mount::{EquatorialCoord, ObserverLocation};
use std::path::Path;
#[cfg(feature = "mode5-solver")]
use std::path::PathBuf;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CatalogEntryView {
    pub id: String,
    pub name: String,
    pub constellation: String,
    pub kind: String,
    pub ra_deg: f64,
    pub dec_deg: f64,
    pub mag: f32,
    pub az_deg: f64,
    pub alt_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WideSolveSummary {
    pub solved: bool,
    pub ra_deg: f64,
    pub dec_deg: f64,
    pub roll_deg: f64,
    pub fov_x_deg: f64,
    pub num_matches: usize,
    pub solve_time_ms: f64,
    pub detected_spots: usize,
    pub message: String,
}

#[cfg(feature = "mode5-solver")]
pub struct Mode5Engine {
    solver: startrack_solver::PlateSolver,
    catalog: startrack_catalog::TargetCatalog,
    db_path: String,
}

#[cfg(feature = "mode5-solver")]
impl Mode5Engine {
    pub fn try_load(explicit: Option<&Path>) -> Option<Self> {
        let mut candidates: Vec<PathBuf> = Vec::new();
        if let Some(p) = explicit {
            candidates.push(p.to_path_buf());
        }
        candidates.push(PathBuf::from("startrack_default.stdb"));
        candidates.push(PathBuf::from("data/startrack_default.stdb"));
        candidates.push(PathBuf::from("../StarTrack/data/startrack_default.stdb"));
        candidates.push(PathBuf::from("/usr/local/share/stardrive/startrack_default.stdb"));

        for path in candidates {
            if path.is_file() {
                if let Ok(db) = startrack_catalog::StarDatabase::load_from_file(&path) {
                    let solver = startrack_solver::PlateSolver::new(db);
                    return Some(Self {
                        solver,
                        catalog: startrack_catalog::TargetCatalog::new(),
                        db_path: path.display().to_string(),
                    });
                }
            }
        }
        None
    }

    pub fn db_path(&self) -> &str {
        &self.db_path
    }

    /// Blind / FOV-hinted 4-star plate solve directly on a Wide Camera `GrayFrame`!
    pub fn solve_wide_frame(&self, frame: &GrayFrame, fov_hint_deg: Option<f64>) -> WideSolveSummary {
        let pixels_f32: Vec<f32> = frame.data.iter().map(|&b| b as f32 / 255.0).collect();
        let gray = startrack_vision::GrayImageF32 {
            width: frame.width as u32,
            height: frame.height as u32,
            pixels: pixels_f32,
        };
        let pre = startrack_vision::PreprocessConfig {
            mirror_x: false,
            mirror_y: false,
            vignette_radius_frac: None,
            max_dimension: Some(1280),
        };
        let ext = startrack_vision::extract_centroids(&gray, &pre, &startrack_vision::ExtractConfig::default());
        let cfg = startrack_solver::SolveConfig {
            fov_hint_deg,
            ..Default::default()
        };
        match self.solver.solve(&ext.centroids, ext.width, ext.height, &cfg, None) {
            Some(sol) => WideSolveSummary {
                solved: true,
                ra_deg: sol.ra_deg,
                dec_deg: sol.dec_deg,
                roll_deg: sol.roll_deg,
                fov_x_deg: sol.fov_x_deg,
                num_matches: sol.num_matches,
                solve_time_ms: sol.solve_time_ms,
                detected_spots: ext.centroids.len(),
                message: format!(
                    "Solved {}★ in {:.0}ms (RA {:.2}°, Dec {:+.2}°, FOV {:.1}°)",
                    sol.num_matches, sol.solve_time_ms, sol.ra_deg, sol.dec_deg, sol.fov_x_deg
                ),
            },
            None => WideSolveSummary {
                solved: false,
                ra_deg: 0.0,
                dec_deg: 0.0,
                roll_deg: 0.0,
                fov_x_deg: 0.0,
                num_matches: 0,
                solve_time_ms: 0.0,
                detected_spots: ext.centroids.len(),
                message: format!("No plate-solve match ({} spots detected)", ext.centroids.len()),
            },
        }
    }

    pub fn search_catalog(
        &self,
        query: &str,
        obs: &ObserverLocation,
        utc: DateTime<Utc>,
        above_horizon_only: bool,
    ) -> Vec<CatalogEntryView> {
        let st_obs = startrack_core::ObserverLocation {
            latitude_deg: obs.latitude_deg,
            longitude_deg: obs.longitude_deg,
            elevation_m: obs.elevation_m,
        };
        let mut out: Vec<CatalogEntryView> = self
            .catalog
            .search(query, utc)
            .into_iter()
            .filter_map(|t| {
                let eq = startrack_core::EquatorialCoord::new(t.ra_deg, t.dec_deg);
                let jnow = startrack_core::j2000_to_jnow(eq, utc);
                let hz = startrack_core::equatorial_to_horizontal(jnow, &st_obs, utc);
                if above_horizon_only && hz.alt_deg < 2.0 {
                    return None;
                }
                Some(CatalogEntryView {
                    id: t.id,
                    name: t.name,
                    constellation: t.constellation,
                    kind: format!("{:?}", t.kind),
                    ra_deg: t.ra_deg,
                    dec_deg: t.dec_deg,
                    mag: t.mag,
                    az_deg: hz.az_deg,
                    alt_deg: hz.alt_deg,
                })
            })
            .collect();
        out.sort_by(|a, b| b.alt_deg.total_cmp(&a.alt_deg));
        out.truncate(80);
        out
    }

    pub fn star_map_json(
        &self,
        center: EquatorialCoord,
        target: Option<EquatorialCoord>,
        obs: &ObserverLocation,
        utc: DateTime<Utc>,
        scope_fl_mm: f64,
        scope_ap_mm: f64,
        ep_fl_mm: f64,
        ep_afov_deg: f64,
        map_fov_deg: f64,
    ) -> serde_json::Value {
        let st_obs = startrack_core::ObserverLocation {
            latitude_deg: obs.latitude_deg,
            longitude_deg: obs.longitude_deg,
            elevation_m: obs.elevation_m,
        };
        let st_center = startrack_core::EquatorialCoord::new(center.ra_deg, center.dec_deg);
        let dummy_tgt = target.map(|t| startrack_catalog::CatalogTarget {
            id: "TARGET".to_string(),
            name: "Active Target".to_string(),
            constellation: String::new(),
            kind: startrack_catalog::TargetKind::Other,
            ra_deg: t.ra_deg,
            dec_deg: t.dec_deg,
            mag: 5.0,
            notes: String::new(),
        });
        let cfg = startrack_core::eyepiece::EyepieceConfig {
            telescope_focal_mm: scope_fl_mm.clamp(100.0, 10_000.0),
            telescope_aperture_mm: scope_ap_mm.clamp(30.0, 1500.0),
            eyepiece_focal_mm: ep_fl_mm.clamp(2.0, 80.0),
            eyepiece_afov_deg: ep_afov_deg.clamp(30.0, 120.0),
            orientation: startrack_core::eyepiece::EyepieceOrientation::Newtonian,
        };
        let view = startrack_core::eyepiece::compute_star_map_view(
            &self.solver.db,
            &self.catalog,
            st_center,
            dummy_tgt.as_ref(),
            &st_obs,
            utc,
            startrack_core::MountType::AltAz,
            &cfg,
            map_fov_deg,
        );
        serde_json::to_value(view).unwrap_or(serde_json::Value::Null)
    }
}

#[cfg(not(feature = "mode5-solver"))]
pub struct Mode5Engine;

#[cfg(not(feature = "mode5-solver"))]
impl Mode5Engine {
    pub fn try_load(_explicit: Option<&Path>) -> Option<Self> {
        None
    }
    pub fn db_path(&self) -> &str {
        ""
    }
    pub fn solve_wide_frame(&self, _frame: &GrayFrame, _fov_hint_deg: Option<f64>) -> WideSolveSummary {
        WideSolveSummary {
            solved: false,
            ra_deg: 0.0,
            dec_deg: 0.0,
            roll_deg: 0.0,
            fov_x_deg: 0.0,
            num_matches: 0,
            solve_time_ms: 0.0,
            detected_spots: 0,
            message: "Built without mode5-solver feature".to_string(),
        }
    }
    pub fn search_catalog(
        &self,
        _query: &str,
        _obs: &ObserverLocation,
        _utc: DateTime<Utc>,
        _above_horizon_only: bool,
    ) -> Vec<CatalogEntryView> {
        Vec::new()
    }
    #[allow(clippy::too_many_arguments)]
    pub fn star_map_json(
        &self,
        _center: EquatorialCoord,
        _target: Option<EquatorialCoord>,
        _obs: &ObserverLocation,
        _utc: DateTime<Utc>,
        _scope_fl_mm: f64,
        _scope_ap_mm: f64,
        _ep_fl_mm: f64,
        _ep_afov_deg: f64,
        _map_fov_deg: f64,
    ) -> serde_json::Value {
        serde_json::Value::Null
    }
}
