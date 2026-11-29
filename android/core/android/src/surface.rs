//! The board's measured shape in the app: [`scan_algo::surface_monitor`]
//! with its fits run on their own thread, and the shape saved per board.

use std::path::Path;
use std::thread::JoinHandle;

use scan_algo::board_surface::{BoardSurface, SurfaceFit, SurfaceView};
use scan_algo::config::{self, BoardSpec, SurfaceCfg};
use scan_algo::geom::Intrinsics;
use scan_algo::placement_check::{PlacementCheck, PlacementFrame, PlacementState};
use scan_algo::surface_monitor::{FitOutcome, MeasuredSurface, SurfaceMonitor, SurfaceState, Verdict};

/// The plane z = 0, for a disabled shape model.
static FLAT: BoardSurface = BoardSurface::flat();

pub struct SurfaceTracker {
    cfg: SurfaceCfg,
    board: BoardSpec,
    monitor: SurfaceMonitor,
    job: Option<JoinHandle<FitOutcome>>,
    placement: PlacementCheck,
}

impl SurfaceTracker {
    /// For `board`, starting from the shape saved for it in `dir`, if any:
    /// a stand-in until this session's views measure the board again, as it
    /// may lie a little differently every time.
    pub fn new(dir: &Path, board: BoardSpec, cfg: SurfaceCfg) -> Self {
        let mut monitor = SurfaceMonitor::new(board.width_mm(), board.height_mm(), cfg.degree);
        if let Some(saved) = config::load_surface(dir, &board) {
            monitor.stand_in(saved);
        }
        let placement = PlacementCheck::new(board.width_mm(), board.height_mm());
        SurfaceTracker { cfg, board, monitor, job: None, placement }
    }

    /// The settings changed: a new board or degree starts over (from the
    /// shape saved for that board).
    pub fn configure(&mut self, dir: &Path, board: BoardSpec, cfg: SurfaceCfg) {
        if board != self.board || cfg.degree != self.cfg.degree {
            *self = SurfaceTracker::new(dir, board, cfg);
        }
        self.cfg = cfg;
    }

    /// The shape the board's points are computed on.
    pub fn surface(&self) -> &BoardSurface {
        if self.cfg.enabled { self.monitor.surface() } else { &FLAT }
    }

    pub fn state(&self) -> SurfaceState {
        if self.cfg.enabled { self.monitor.state() } else { SurfaceState::Unmeasured }
    }

    /// The degree a shape fit should use; `None` when the model is off.
    pub fn degree(&self) -> Option<u8> {
        self.cfg.enabled.then_some(self.cfg.degree)
    }

    pub fn measured(&self) -> Option<&MeasuredSurface> {
        self.monitor.measured().filter(|_| self.cfg.enabled)
    }

    pub fn progress(&self) -> (usize, usize) {
        self.monitor.progress()
    }

    /// Offer a steady, well-posed frame's corners.
    pub fn offer(&mut self, t_s: f64, view: impl FnOnce() -> SurfaceView) {
        if self.cfg.enabled {
            self.monitor.offer(t_s, view());
        }
    }

    /// Drop the measured shape, saved one included, and measure anew.
    pub fn forget(&mut self, dir: &Path) -> std::io::Result<()> {
        self.job = None;
        self.monitor.reset();
        match std::fs::remove_file(dir.join(config::SURFACE_FILE)) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        }
    }

    /// The views collected so far were taken through another camera model
    /// or at another resolution: drop them, and a fit in flight.
    pub fn restart_views(&mut self) {
        self.job = None;
        self.monitor.forget_views();
    }

    /// The camera model changed: drop the views, and measure the shape
    /// again through the new one ([`SurfaceMonitor::doubt`]).
    pub fn camera_changed(&mut self) {
        self.restart_views();
        self.monitor.doubt();
    }

    /// Use the shape a camera calibration measured along with K, through
    /// that K (see [`SurfaceMonitor::adopt`]), when it is well determined,
    /// and save it for the board in `dir`. `None` leaves the shape to the
    /// monitor.
    /// Use a calibration's shape that its views left open (see
    /// [`SurfaceMonitor::adopt_approximate`]). Not saved: a later session
    /// measures anew anyway, and only a determined shape is worth keeping.
    pub fn adopt_approximate(&mut self, fit: SurfaceFit) {
        if self.cfg.enabled && fit.height_sigma_mm.is_finite() {
            self.job = None;
            self.monitor.adopt_approximate(MeasuredSurface::from(fit));
        }
    }

    pub fn adopt(&mut self, dir: &Path, fit: SurfaceFit) -> Option<Settled> {
        if !self.cfg.enabled || !fit.height_sigma_mm.is_finite() || fit.height_sigma_mm > SurfaceMonitor::MAX_SIGMA_MM {
            return None;
        }
        self.job = None;
        let measured = MeasuredSurface::from(fit);
        let saved = config::save_surface(dir, &self.board, &measured);
        self.monitor.adopt(measured);
        Some(Settled { verdict: Verdict::First, saved })
    }

    /// Collect a finished fit and start the next one when due. `k` is the
    /// camera model of the views' frames. Returns what came of a finished
    /// fit; a new shape is saved for the board in `dir`.
    pub fn step(&mut self, dir: &Path, t_s: f64, k: &Intrinsics) -> Option<Settled> {
        if !self.cfg.enabled {
            return None;
        }
        let mut out = None;
        if self.job.as_ref().is_some_and(JoinHandle::is_finished) {
            let result = self.job.take().and_then(|j| j.join().ok()).unwrap_or_default();
            out = Some(self.settle(dir, result));
        }
        if self.job.is_none()
            && let Some(job) = self.monitor.job(t_s)
        {
            let k = *k;
            self.job = Some(std::thread::spawn(move || job.run(&k)));
        }
        out
    }

    /// The part of the board under the scanned points (see
    /// [`SurfaceMonitor::set_scanned`]).
    pub fn set_scanned(&mut self, region: Option<[[f64; 2]; 2]>) {
        self.monitor.set_scanned(region);
    }

    /// Check the shape anew: the scan's `place` was entered
    /// (docs/workflow.md, `T-5-placed`). Without a shape model there is
    /// nothing to check.
    pub fn start_placement_check(&mut self) {
        if self.cfg.enabled {
            self.placement.start();
        } else {
            self.placement.stop();
        }
    }

    /// `place` was left.
    pub fn stop_placement_check(&mut self) {
        self.placement.stop();
    }

    /// Where the check after placing stands, and the views it has taken.
    pub fn placement(&self) -> (PlacementState, usize) {
        (self.placement.state(), self.placement.views_taken())
    }

    /// Feed a frame in `place` to the check; `k` is the frame's camera
    /// model. Returns what came of a verdict; a new shape is saved for the
    /// board in `dir`.
    pub fn check_placement(&mut self, dir: &Path, frame: &PlacementFrame, k: &Intrinsics) -> Option<Settled> {
        let verdict = self.placement.frame(frame, &mut self.monitor, k)?;
        if verdict.changed_shape() {
            // a fit in flight was of views of the board as it lay before
            self.job = None;
        }
        Some(self.saved(dir, verdict))
    }

    fn settle(&mut self, dir: &Path, result: FitOutcome) -> Settled {
        let verdict = self.monitor.accept(result);
        self.saved(dir, verdict)
    }

    /// `verdict`, with the shape saved when it changed.
    fn saved(&self, dir: &Path, verdict: Verdict) -> Settled {
        let saved = match (verdict.changed_shape(), self.monitor.measured()) {
            (true, Some(m)) => config::save_surface(dir, &self.board, m),
            _ => Ok(()),
        };
        Settled { verdict, saved }
    }
}

/// What came of a fit: the verdict, and whether a new shape was saved.
pub struct Settled {
    pub verdict: Verdict,
    pub saved: std::io::Result<()>,
}
