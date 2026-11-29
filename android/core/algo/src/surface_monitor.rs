//! Keeping the board's measured shape current without asking the user.
//!
//! The shape ([`BoardSurface`]) belongs to one placement of the board: it
//! holds for every scan while the board lies where it is, and is wrong once
//! the board is laid down anew. There is no check to run at app start.
//! Instead every steady, well-posed frame offers its corners
//! ([`SurfaceMonitor::offer`]); once they cover enough directions the
//! monitor hands out a fit of the recent views ([`SurfaceMonitor::job`],
//! run off the frame thread), and [`SurfaceMonitor::accept`] compares its
//! result with the shape in use:
//!
//! * no shape yet: a well-determined fit becomes the shape;
//! * the same within the fits' uncertainty: confirmed;
//! * clearly different: suspect. The views are dropped and only views taken
//!   from now on decide: a second fit that agrees with the suspect one
//!   replaces the shape (the board was moved), one that agrees with the
//!   shape in use confirms it (the first was a fluke), and one that agrees
//!   with neither becomes the new suspect.
//!
//! The user does nothing but move the phone around the board, which every
//! calibration and scan does anyway.
//!
//! The camera calibration measures the shape along with K, from the same
//! views and through the K it saves: that shape is the measurement
//! ([`SurfaceMonitor::adopt`]), and the fits that follow verify it.
//!
//! The shape saved in an earlier session is only a stand-in
//! ([`SurfaceMonitor::stand_in`]): the board may lie a little differently
//! since. It is used until the first well-determined fit through the camera
//! model in use, which takes its place outright.

use serde::{Deserialize, Serialize};

use crate::board_surface::{BoardSurface, MAX_DEGREE, MIN_DEGREE, SurfaceFit, SurfaceView, SurfaceViews, fit, refine_pose};
use crate::geom::Intrinsics;

/// How the board's shape is known, for the app's status line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceState {
    /// Nothing measured yet: the board is taken as flat.
    Unmeasured = 0,
    /// Collecting views for the first measurement, or for a re-measurement
    /// after a fit disagreed with the shape in use.
    Measuring = 1,
    /// The shape in use agrees with the latest views.
    Verified = 2,
    /// The latest views showed another shape and replaced the one in use:
    /// the board was laid down anew.
    Replaced = 3,
    /// The calibration's shape, used although its views did not pin it
    /// down within [`SurfaceMonitor::MAX_SIGMA_MM`]: the fits that follow
    /// refine it.
    Approximate = 4,
}

/// A measured shape and how well it was determined.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeasuredSurface {
    pub surface: BoardSurface,
    /// Reprojection RMS of the fit with this shape, and with a flat board (px).
    pub rms_px: f64,
    pub flat_rms_px: f64,
    /// Largest standard deviation of the height over the board (mm).
    pub height_sigma_mm: f64,
    /// The part of the board the fit's corners covered (mm, low and high
    /// corner); `None` for the whole board (shapes saved before this was
    /// recorded).
    #[serde(default)]
    pub covered_mm: Option<[[f64; 2]; 2]>,
}

impl From<SurfaceFit> for MeasuredSurface {
    fn from(f: SurfaceFit) -> Self {
        MeasuredSurface {
            surface: f.surface,
            rms_px: f.rms_px,
            flat_rms_px: f.flat_rms_px,
            height_sigma_mm: f.height_sigma_mm,
            covered_mm: Some(f.covered_mm),
        }
    }
}

/// What [`SurfaceMonitor::accept`] made of a fit.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// The fit failed, or does not pin the shape down well enough yet.
    Undetermined,
    /// The views do not fit one shape (taken from two placements, or the
    /// corners are poor): they were dropped.
    Inconsistent { rms_px: f64 },
    /// The first measured shape: now in use.
    First,
    /// The shape in use agrees with the fit; `refined` when the fit, better
    /// determined, took its place.
    Confirmed { difference_mm: f64, refined: bool },
    /// The fit differs from the shape in use: re-measuring from fresh views.
    Suspect { difference_mm: f64 },
    /// Fresh views confirmed a different shape: it replaced the one in use.
    Replaced { difference_mm: f64 },
}

impl Verdict {
    /// The shape in use changed and should be saved.
    pub fn changed_shape(&self) -> bool {
        matches!(self, Verdict::First | Verdict::Replaced { .. } | Verdict::Confirmed { refined: true, .. })
    }
}

/// A shape fit to run off the frame thread.
#[derive(Clone, Debug)]
pub struct FitJob {
    views: Vec<SurfaceView>,
    start: BoardSurface,
    width_mm: f64,
    height_mm: f64,
    /// A check of the recent views: the shape in use, to see whether it
    /// explains their corners.
    check: Option<MeasuredSurface>,
}

impl FitJob {
    pub fn run(&self, k: &Intrinsics) -> FitOutcome {
        let explained = self.check.as_ref().filter(|m| SurfaceMonitor::explains(k, m, &self.views)).and_then(|_| corner_box(&self.views));
        FitOutcome { fit: fit(k, &self.start, &self.views, self.width_mm, self.height_mm), explained }
    }
}

/// What a [`FitJob`] found, for [`SurfaceMonitor::accept`].
#[derive(Clone, Debug, Default)]
pub struct FitOutcome {
    /// The fit; `None` when it failed.
    pub fit: Option<SurfaceFit>,
    /// A check whose corners the shape in use explains: the part of the
    /// board they cover (mm, low and high corner).
    pub explained: Option<[[f64; 2]; 2]>,
}

impl From<Option<SurfaceFit>> for FitOutcome {
    fn from(fit: Option<SurfaceFit>) -> Self {
        FitOutcome { fit, explained: None }
    }
}

/// The box (mm, low and high corner) the corners of `views` span.
fn corner_box<'a>(views: impl IntoIterator<Item = &'a SurfaceView>) -> Option<[[f64; 2]; 2]> {
    let corners = views.into_iter().flat_map(|v| &v.xy);
    let (lo, hi) = corners.fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| {
        ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])])
    });
    (lo[0] <= hi[0] && lo[1] <= hi[1]).then_some([lo, hi])
}

/// Whether the `boxes` together cover `target` (all mm, low and high
/// corner), judged on a grid of [`SurfaceMonitor::COVER_CELL_MM`] cells.
fn covers(boxes: &[[[f64; 2]; 2]], target: [[f64; 2]; 2]) -> bool {
    let [lo, hi] = target;
    let cells = |span: f64| ((span / SurfaceMonitor::COVER_CELL_MM).ceil() as usize).max(1);
    let (nx, ny) = (cells(hi[0] - lo[0]), cells(hi[1] - lo[1]));
    (0..nx).all(|i| {
        (0..ny).all(|j| {
            let p = [lo[0] + (i as f64 + 0.5) / nx as f64 * (hi[0] - lo[0]), lo[1] + (j as f64 + 0.5) / ny as f64 * (hi[1] - lo[1])];
            boxes.iter().any(|[l, h]| (l[0]..=h[0]).contains(&p[0]) && (l[1]..=h[1]).contains(&p[1]))
        })
    })
}

/// See the [module documentation](self).
#[derive(Clone, Debug)]
pub struct SurfaceMonitor {
    width_mm: f64,
    height_mm: f64,
    degree: u8,
    views: SurfaceViews,
    current: Option<MeasuredSurface>,
    flat: BoardSurface,
    state: SurfaceState,
    /// A fit that disagreed with the shape in use; the next one decides.
    suspect: Option<MeasuredSurface>,
    /// The shape in use is a [`Self::stand_in`]: the next fit replaces it.
    stand_in: bool,
    last_job_s: Option<f64>,
    /// Every view of the last [`Self::POOL_S`], for a check of the shape
    /// in use where the long-term set does not change (see [`Self::job`]).
    recent: std::collections::VecDeque<(f64, SurfaceView)>,
    /// The last job was a check of the recent views: the next one, when
    /// both are due, measures from the long-term set.
    last_was_check: bool,
    /// The parts of the board where checks found a stand-in unchanged.
    confirmed: std::collections::VecDeque<[[f64; 2]; 2]>,
    /// The part of the board under the scanned points (see
    /// [`Self::set_scanned`]).
    scanned: Option<[[f64; 2]; 2]>,
}

impl SurfaceMonitor {
    /// Seconds between fits.
    pub const REFIT_S: f64 = 2.0;
    /// A fit must pin the height down to this (mm, one sigma, worst over
    /// the corners' area) to be used. The σ scales with the corners'
    /// reprojection RMS, which is 0.1–0.3 px for a phone lens that the
    /// k1/k2 model does not follow exactly; 0.25 mm keeps the shape well
    /// inside the scan's own error at that RMS.
    pub const MAX_SIGMA_MM: f64 = 0.25;
    /// Views fitting one shape worse than this (px RMS) do not show one
    /// placement of the board.
    pub const MAX_RMS_PX: f64 = 1.0;
    /// Two shapes closer than this (mm) are the same placement, whatever
    /// their uncertainty.
    pub const MIN_CHANGE_MM: f64 = 0.25;
    /// A shape explains views whose corners it reprojects within this
    /// factor of its own fit's RMS ([`Self::recheck`])…
    pub const RECHECK_RMS_FACTOR: f64 = 1.5;
    /// … or within this much above it (px): a sharp fit's RMS is small,
    /// and a few new corners vary more than that.
    pub const RECHECK_RMS_SLACK_PX: f64 = 0.15;
    /// The recent views a check pools (s): a scan beside an object sees
    /// part of the board from a few directions, so the long-term set,
    /// one view per direction over minutes, keeps its old views and their
    /// fit the old shape. The views of the last seconds are the board as
    /// it lies now (workflow 11.29).
    pub const POOL_S: f64 = 2.0;
    /// … one every this often (s), not every frame.
    pub const POOL_GAP_S: f64 = 0.1;
    /// A check needs this many views in the pool…
    pub const POOL_MIN_VIEWS: usize = 3;
    /// … with this many corners together…
    pub const POOL_MIN_CORNERS: usize = 24;
    /// … covering this share of the board along one axis; across it any
    /// extent will do (a scan beside an object sees a strip of the board).
    pub const POOL_MIN_EXTENT: f64 = 1.0 / 3.0;
    /// Grid cell (mm) on which checks' confirmations are matched against
    /// the scanned region: a fraction of a board square.
    pub const COVER_CELL_MM: f64 = 5.0;
    /// Confirmations kept for a stand-in; the oldest go first. At one check
    /// every [`Self::REFIT_S`] that is several minutes of scanning.
    pub const MAX_CONFIRMATIONS: usize = 256;

    /// For a `width`×`height` mm board, with height terms up to `degree`
    /// (clamped to [`MIN_DEGREE`]..=[`MAX_DEGREE`]).
    pub fn new(width_mm: f64, height_mm: f64, degree: u8) -> Self {
        SurfaceMonitor {
            width_mm,
            height_mm,
            degree: degree.clamp(MIN_DEGREE, MAX_DEGREE),
            views: SurfaceViews::new(width_mm, height_mm),
            current: None,
            flat: BoardSurface::flat(),
            state: SurfaceState::Unmeasured,
            suspect: None,
            stand_in: false,
            last_job_s: None,
            recent: std::collections::VecDeque::new(),
            last_was_check: false,
            confirmed: std::collections::VecDeque::new(),
            scanned: None,
        }
    }

    /// Start over without a shape (another board).
    pub fn reset(&mut self) {
        *self = SurfaceMonitor::new(self.width_mm, self.height_mm, self.degree);
    }

    /// Use a shape measured before (the saved one, or one the camera
    /// calibration measured). It is verified like any other: a board moved
    /// since is noticed by the next fits.
    pub fn restore(&mut self, measured: MeasuredSurface) {
        self.current = Some(measured);
        self.state = SurfaceState::Measuring;
        self.suspect = None;
        self.stand_in = false;
        self.confirmed.clear();
    }

    /// Use the shape a camera calibration measured, through the K now in
    /// use: measured, and verified by the fits that follow. The views
    /// collected so far were taken through the old K.
    pub fn adopt(&mut self, measured: MeasuredSurface) {
        self.restore(measured);
        self.forget_views();
        self.state = SurfaceState::Verified;
    }

    /// Use the calibration's shape although its views left it open
    /// (workflow 4.3, Exit 2): better than a flat board, and refined by the
    /// first fit that pins it down better.
    pub fn adopt_approximate(&mut self, measured: MeasuredSurface) {
        self.restore(measured);
        self.forget_views();
        self.state = SurfaceState::Approximate;
    }

    /// Use a shape known from elsewhere (saved in an earlier session) until
    /// the first well-determined fit, which replaces it whatever it shows.
    pub fn stand_in(&mut self, measured: MeasuredSurface) {
        self.restore(measured);
        self.stand_in = true;
    }

    /// The camera model changed: the shape in use was seen through the old
    /// one, so it becomes a stand-in until a fit through the new one.
    pub fn doubt(&mut self) {
        if self.current.is_some() {
            self.stand_in = true;
            self.suspect = None;
            self.confirmed.clear();
            self.state = SurfaceState::Measuring;
        }
    }

    /// The shape poses and stripes are computed against: the measured one,
    /// else the plane z = 0.
    pub fn surface(&self) -> &BoardSurface {
        self.current.as_ref().map_or(&self.flat, |m| &m.surface)
    }

    pub fn measured(&self) -> Option<&MeasuredSurface> {
        self.current.as_ref()
    }

    pub fn state(&self) -> SurfaceState {
        self.state
    }

    /// Views collected toward the next fit, and how many it needs at least.
    pub fn progress(&self) -> (usize, usize) {
        (self.views.len(), SurfaceViews::MIN_VIEWS)
    }

    /// Drop the views collected so far (taken through another camera model
    /// or at another resolution); the shape in use stays.
    pub fn forget_views(&mut self) {
        self.views.clear();
        self.recent.clear();
        self.last_job_s = None;
    }

    /// Offer a steady frame's corners (see [`SurfaceViews::offer`]).
    pub fn offer(&mut self, t_s: f64, view: SurfaceView) -> bool {
        if self.current.is_none() && self.state == SurfaceState::Unmeasured {
            self.state = SurfaceState::Measuring;
        }
        while self.recent.front().is_some_and(|(t, _)| t_s - t > Self::POOL_S || *t > t_s) {
            self.recent.pop_front();
        }
        if self.recent.back().is_none_or(|(t, _)| t_s - t >= Self::POOL_GAP_S) {
            self.recent.push_back((t_s, view.clone()));
        }
        self.views.offer(t_s, view)
    }

    /// The recent views say enough to check the shape in use: enough of
    /// them, with enough corners, over enough of the board.
    fn pool_ready(&self) -> bool {
        let corners: usize = self.recent.iter().map(|(_, v)| v.xy.len()).sum();
        let along = corner_box(self.recent.iter().map(|(_, v)| v)).is_some_and(|[lo, hi]| {
            hi[0] - lo[0] >= Self::POOL_MIN_EXTENT * self.width_mm || hi[1] - lo[1] >= Self::POOL_MIN_EXTENT * self.height_mm
        });
        self.recent.len() >= Self::POOL_MIN_VIEWS && corners >= Self::POOL_MIN_CORNERS && along
    }

    /// The part of the board (mm, low and high corner) under the points
    /// scanned so far, `None` without any: a stand-in shape counts as
    /// verified once checks found it unchanged over all of it.
    pub fn set_scanned(&mut self, region: Option<[[f64; 2]; 2]>) {
        self.scanned = region.map(|[lo, hi]| {
            let clamp = |p: [f64; 2]| [p[0].clamp(0.0, self.width_mm), p[1].clamp(0.0, self.height_mm)];
            [clamp(lo), clamp(hi)]
        });
    }

    /// A fit, at most every [`Self::REFIT_S`]: of the views collected once
    /// they cover enough directions, or, with a shape in use, of the
    /// recent views ([`Self::POOL_S`]) once they say enough. Where both
    /// are due they take turns. The caller runs it (off the frame thread)
    /// and hands the result to [`Self::accept`]; a check's fit, too loose
    /// to measure the shape, can still show that it changed.
    pub fn job(&mut self, t_s: f64) -> Option<FitJob> {
        if self.last_job_s.is_some_and(|t| (0.0..Self::REFIT_S).contains(&(t_s - t))) {
            return None;
        }
        let check = self.current.is_some() && self.pool_ready();
        let measure = self.views.ready();
        let is_check = match (measure, check) {
            (false, false) => return None,
            (true, true) => !self.last_was_check,
            (_, check) => check,
        };
        self.last_was_check = is_check;
        let views = if is_check { self.recent.iter().map(|(_, v)| v.clone()).collect() } else { self.views.views() };
        self.last_job_s = Some(t_s);
        let check = if is_check { self.current.clone() } else { None };
        Some(FitJob { views, start: self.start(), width_mm: self.width_mm, height_mm: self.height_mm, check })
    }

    /// Weigh a finished job's outcome against the shape in use.
    ///
    /// A fit must pin the shape down ([`Self::MAX_SIGMA_MM`]) to measure,
    /// confirm or refine it. To show that the board changed it need not: a
    /// difference beyond [`Self::tolerance`] is one whatever the fit's
    /// uncertainty, which that tolerance already counts. Beside an object
    /// at scan distance the views see only part of the board, and their
    /// fits stay at 0.3–0.5 mm; a board laid down anew differs by mm.
    ///
    /// Short of a change, a check whose corners the shape in use explains
    /// ([`FitOutcome::explained`]) confirms it where those corners lie,
    /// tight fit or not; a stand-in is verified once such confirmations
    /// cover the scanned region ([`Self::set_scanned`]).
    pub fn accept(&mut self, outcome: impl Into<FitOutcome>) -> Verdict {
        let FitOutcome { fit, explained } = outcome.into();
        let Some(new) = fit.filter(|f| f.height_sigma_mm.is_finite()) else {
            return explained.map_or(Verdict::Undetermined, |region| self.explained(region, f64::NAN));
        };
        if new.rms_px.is_nan() || new.rms_px > Self::MAX_RMS_PX {
            self.views.clear();
            self.recent.clear();
            self.suspect = None;
            self.state = SurfaceState::Measuring;
            return Verdict::Inconsistent { rms_px: new.rms_px };
        }
        let determined = new.height_sigma_mm <= Self::MAX_SIGMA_MM;
        let new = MeasuredSurface::from(new);
        let Some(old) = self.current.as_ref() else {
            return if determined { self.measured_first(new) } else { Verdict::Undetermined };
        };
        if self.stand_in && determined {
            // the stand-in is replaced by a fit through the camera in use
            return self.measured_first(new);
        }
        let difference_mm = self.difference(old, &new);
        if difference_mm <= self.tolerance(old, &new) {
            if !determined || self.stand_in {
                // too loose a fit to verify anything by itself
                return explained.map_or(Verdict::Undetermined, |region| self.explained(region, difference_mm));
            }
            self.suspect = None;
            self.state = SurfaceState::Verified;
            // a better-determined measurement of the same shape refines it
            let refined = new.height_sigma_mm < 0.5 * old.height_sigma_mm;
            if refined {
                self.current = Some(new);
            }
            return Verdict::Confirmed { difference_mm, refined };
        }
        let confirms_suspect = self.suspect.as_ref().is_some_and(|s| self.difference(s, &new) <= self.tolerance(s, &new));
        if !confirms_suspect {
            // one fit could be thrown by a few poor views: re-measure from
            // views taken from now on before replacing anything
            self.suspect = Some(new);
            self.views.clear();
            self.recent.clear();
            self.state = SurfaceState::Measuring;
            return Verdict::Suspect { difference_mm };
        }
        self.suspect = None;
        self.stand_in = false;
        self.current = Some(new);
        self.state = SurfaceState::Replaced;
        Verdict::Replaced { difference_mm }
    }

    /// A check found the shape in use unchanged over `region`. It never
    /// refines the shape. A stand-in counts as verified only once such
    /// regions cover the scanned one; until then nothing is decided.
    fn explained(&mut self, region: [[f64; 2]; 2], difference_mm: f64) -> Verdict {
        if self.current.is_none() {
            return Verdict::Undetermined;
        }
        if self.stand_in {
            if self.confirmed.len() == Self::MAX_CONFIRMATIONS {
                self.confirmed.pop_front();
            }
            self.confirmed.push_back(region);
            if !self.scanned.is_some_and(|s| covers(self.confirmed.make_contiguous(), s)) {
                return Verdict::Undetermined;
            }
        }
        self.suspect = None;
        self.state = SurfaceState::Verified;
        Verdict::Confirmed { difference_mm, refined: false }
    }

    /// Judge the shape in use from a few views taken on purpose, right
    /// after an object was placed on the board (docs/workflow.md,
    /// `T-5-placed`): its weight may press a curled print flat.
    ///
    /// A fit of `views` that pins the shape down confirms the shape or
    /// replaces it at once: the user held still over the board for these
    /// views, so no second fit is waited for as in [`Self::accept`]. Without
    /// such a fit (a few views from close directions often leave the shape
    /// open) the shape is confirmed when it explains the views' corners
    /// about as well as it explained its own. Otherwise the views decide
    /// nothing: [`Verdict::Undetermined`].
    pub fn recheck(&mut self, k: &Intrinsics, views: &[SurfaceView]) -> Verdict {
        let new = fit(k, &self.start(), views, self.width_mm, self.height_mm)
            .filter(|f| f.height_sigma_mm <= Self::MAX_SIGMA_MM && f.rms_px <= Self::MAX_RMS_PX)
            .map(MeasuredSurface::from);
        let Some(old) = self.current.as_ref().filter(|_| !self.stand_in) else {
            let Some(new) = new else { return Verdict::Undetermined };
            self.measured_anew(new, SurfaceState::Verified);
            return Verdict::First;
        };
        let Some(new) = new else {
            return if Self::explains(k, old, views) {
                self.state = SurfaceState::Verified;
                Verdict::Confirmed { difference_mm: f64::NAN, refined: false }
            } else {
                Verdict::Undetermined
            };
        };
        let difference_mm = self.difference(old, &new);
        if difference_mm <= self.tolerance(old, &new) {
            self.suspect = None;
            self.state = SurfaceState::Verified;
            return Verdict::Confirmed { difference_mm, refined: false };
        }
        self.measured_anew(new, SurfaceState::Replaced);
        Verdict::Replaced { difference_mm }
    }

    /// Whether `measured` explains the corners of `views`: their median
    /// reprojection RMS, each pose refined on it, is within
    /// [`Self::RECHECK_RMS_FACTOR`] of its own fit's, or
    /// [`Self::RECHECK_RMS_SLACK_PX`] above it.
    fn explains(k: &Intrinsics, measured: &MeasuredSurface, views: &[SurfaceView]) -> bool {
        let mut rms: Vec<f64> =
            views.iter().filter_map(|v| refine_pose(k, &measured.surface, &v.xy, &v.px, v.pose)).map(|(_, r)| r).collect();
        if rms.len() < views.len() || rms.is_empty() {
            return false;
        }
        rms.sort_by(f64::total_cmp);
        let limit = (Self::RECHECK_RMS_FACTOR * measured.rms_px).max(measured.rms_px + Self::RECHECK_RMS_SLACK_PX);
        rms[rms.len() / 2] <= limit
    }

    /// Where a fit starts: the shape in use when it has the degree asked
    /// for, else a flat board of that degree.
    fn start(&self) -> BoardSurface {
        match &self.current {
            Some(m) if m.surface.degree() == self.degree => m.surface.clone(),
            _ => BoardSurface::for_board(self.width_mm, self.height_mm, self.degree),
        }
    }

    /// `measured` becomes the shape; the views collected so far show the
    /// board as it lay before.
    fn measured_anew(&mut self, measured: MeasuredSurface, state: SurfaceState) {
        self.current = Some(measured);
        self.stand_in = false;
        self.suspect = None;
        self.state = state;
        self.forget_views();
    }

    /// `new` becomes the shape in use, as the first one measured.
    fn measured_first(&mut self, new: MeasuredSurface) -> Verdict {
        self.current = Some(new);
        self.stand_in = false;
        self.suspect = None;
        self.state = SurfaceState::Verified;
        Verdict::First
    }

    fn difference(&self, a: &MeasuredSurface, b: &MeasuredSurface) -> f64 {
        difference(a, b, self.width_mm, self.height_mm)
    }

    fn tolerance(&self, a: &MeasuredSurface, b: &MeasuredSurface) -> f64 {
        tolerance(a, b)
    }
}

/// Largest height difference of two shapes (mm) where both were measured,
/// on a `width_mm`×`height_mm` board: outside its corners a fit is
/// extrapolated, and two fits of one placement from different views (or of
/// different degree) part there however well they agree where they were
/// measured.
fn difference(a: &MeasuredSurface, b: &MeasuredSurface, width_mm: f64, height_mm: f64) -> f64 {
    let whole = [[0.0, 0.0], [width_mm, height_mm]];
    let [la, ha] = a.covered_mm.unwrap_or(whole);
    let [lb, hb] = b.covered_mm.unwrap_or(whole);
    let lo = [la[0].max(lb[0]), la[1].max(lb[1])];
    let hi = [ha[0].min(hb[0]), ha[1].min(hb[1])];
    if hi[0] <= lo[0] || hi[1] <= lo[1] {
        // nothing measured by both: compare where either was
        return a.surface.max_difference_within(&b.surface, [la[0].min(lb[0]), la[1].min(lb[1])], [ha[0].max(hb[0]), ha[1].max(hb[1])]);
    }
    a.surface.max_difference_within(&b.surface, lo, hi)
}

/// How far two measurements of one placement may differ (mm).
fn tolerance(a: &MeasuredSurface, b: &MeasuredSurface) -> f64 {
    SurfaceMonitor::MIN_CHANGE_MM.max(3.0 * a.height_sigma_mm.hypot(b.height_sigma_mm))
}

/// How far two measurements differ (mm, where both were measured) when
/// that is beyond what their uncertainty allows: they are of two
/// placements, or of a board bent anew. `None` when they agree.
pub fn changed(a: &MeasuredSurface, b: &MeasuredSurface, width_mm: f64, height_mm: f64) -> Option<f64> {
    let d = difference(a, b, width_mm, height_mm);
    (d > tolerance(a, b)).then_some(d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board_surface::tests::{H, W, observe, view_pose, warped};
    use crate::plane::Rng;

    fn feed(m: &mut SurfaceMonitor, truth: &BoardSurface, t0: f64, rng: &mut Rng) -> Option<FitJob> {
        let mut t = t0;
        for (i, el) in [45.0, 55.0, 65.0, 75.0].into_iter().enumerate() {
            for az in (0..6).map(|a| 60.0 * a as f64 + 15.0 * i as f64) {
                m.offer(t, observe(truth, &view_pose(el, az, 420.0), 0.15, rng));
                t += 0.1;
            }
        }
        m.job(t)
    }

    fn k() -> Intrinsics {
        crate::board_surface::tests::k()
    }

    #[test]
    fn a_shape_is_measured_kept_and_replaced_when_the_board_moves() {
        let mut rng = Rng::new(11);
        let mut m = SurfaceMonitor::new(W, H, 3);
        assert_eq!(m.state(), SurfaceState::Unmeasured);
        assert!(m.surface().is_flat());

        let first = warped();
        let job = feed(&mut m, &first, 0.0, &mut rng).expect("enough views");
        assert_eq!(m.accept(job.run(&k())), Verdict::First);
        assert_eq!(m.state(), SurfaceState::Verified);
        assert!(m.surface().max_difference(&first, W, H) < 0.1);
        assert!(m.job(2.5).is_none(), "no fit before REFIT_S");

        // the same board, more views: confirmed
        let job = feed(&mut m, &first, 10.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Confirmed { .. }));

        // laid down anew, flat this time: suspect first, then replaced
        let flat = BoardSurface::flat();
        let job = feed(&mut m, &flat, 200.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Suspect { .. }));
        assert_eq!(m.state(), SurfaceState::Measuring);
        let job = feed(&mut m, &flat, 210.0, &mut rng).unwrap();
        let v = m.accept(job.run(&k()));
        assert!(matches!(v, Verdict::Replaced { .. }) && v.changed_shape(), "{v:?}");
        assert!(m.surface().peak_to_valley(W, H) < 0.1);
    }

    #[test]
    fn a_stand_in_shape_is_replaced_by_the_first_fit() {
        let mut rng = Rng::new(11);
        let mut m = SurfaceMonitor::new(W, H, 3);
        // the shape of an earlier session, nearly but not quite this one
        let earlier = warped().with_coeffs(warped().coeffs().iter().map(|c| 0.8 * c).collect()).unwrap();
        m.stand_in(MeasuredSurface { surface: earlier, rms_px: 0.2, flat_rms_px: 0.4, height_sigma_mm: 0.03, covered_mm: None });
        assert_eq!(m.state(), SurfaceState::Measuring);
        let job = feed(&mut m, &warped(), 0.0, &mut rng).unwrap();
        let v = m.accept(job.run(&k()));
        assert!(matches!(v, Verdict::First) && v.changed_shape(), "{v:?}");
        assert_eq!(m.state(), SurfaceState::Verified);
        assert!(m.surface().max_difference(&warped(), W, H) < 0.1);
        // from then on it is verified like any other
        let job = feed(&mut m, &BoardSurface::flat(), 10.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Suspect { .. }));
    }

    #[test]
    fn one_stray_fit_does_not_replace_the_shape() {
        let mut rng = Rng::new(5);
        let mut m = SurfaceMonitor::new(W, H, 3);
        m.restore(MeasuredSurface { surface: warped(), rms_px: 0.2, flat_rms_px: 0.4, height_sigma_mm: 0.03, covered_mm: None });
        let job = feed(&mut m, &BoardSurface::flat(), 0.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Suspect { .. }));
        // the fresh views show the shape in use after all
        let job = feed(&mut m, &warped(), 10.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Confirmed { .. }));
        assert!(m.surface().max_difference(&warped(), W, H) < 1e-9);
    }

    #[test]
    fn two_stray_fits_that_disagree_replace_nothing() {
        let mut rng = Rng::new(7);
        let mut m = SurfaceMonitor::new(W, H, 3);
        m.restore(MeasuredSurface { surface: warped(), rms_px: 0.2, flat_rms_px: 0.4, height_sigma_mm: 0.03, covered_mm: None });
        let job = feed(&mut m, &BoardSurface::flat(), 0.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Suspect { .. }));
        // a second fit unlike both the shape in use and the first stray one
        let other = warped().with_coeffs(warped().coeffs().iter().map(|c| -c).collect()).unwrap();
        let job = feed(&mut m, &other, 10.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Suspect { .. }), "a new suspect, not a replacement");
        assert!(m.surface().max_difference(&warped(), W, H) < 1e-9);
        // the next fit agrees with that one: now the board has moved
        let job = feed(&mut m, &other, 20.0, &mut rng).unwrap();
        assert!(matches!(m.accept(job.run(&k())), Verdict::Replaced { .. }));
    }

    #[test]
    fn a_board_laid_down_anew_is_noticed_from_fits_too_loose_to_measure_it() {
        // beside an object at scan distance the views see part of the board
        // and the fits stay loose; a moved board still shows
        let mut rng = Rng::new(13);
        let mut m = SurfaceMonitor::new(W, H, 3);
        // a print sagging by some 4 mm, as the e2e bench's
        let sagging = warped().with_coeffs(warped().coeffs().iter().map(|c| 3.0 * c).collect()).unwrap();
        m.restore(MeasuredSurface { surface: sagging.clone(), rms_px: 0.2, flat_rms_px: 0.4, height_sigma_mm: 0.1, covered_mm: None });
        let loose = |m: &mut SurfaceMonitor, truth: &BoardSurface, t0: f64, rng: &mut Rng| {
            let mut t = t0;
            for (i, el) in [70.0, 80.0].into_iter().enumerate() {
                for az in (0..6).map(|a| 60.0 * a as f64 + 30.0 * i as f64) {
                    m.offer(t, observe(truth, &view_pose(el, az, 700.0), 0.6, rng));
                    t += 0.1;
                }
            }
            let fit = m.job(t).expect("enough views").run(&k());
            let sigma = fit.fit.as_ref().map_or(f64::NAN, |f| f.height_sigma_mm);
            assert!(sigma > SurfaceMonitor::MAX_SIGMA_MM, "the test needs loose fits: σ {sigma:.2} mm");
            fit
        };
        // a loose fit of the same board neither verifies nor moves anything
        let same = loose(&mut m, &sagging, 0.0, &mut rng);
        assert_eq!(m.accept(same), Verdict::Undetermined);
        // laid down flat: noticed, and confirmed by fresh views
        let flat = BoardSurface::flat();
        let first = loose(&mut m, &flat, 10.0, &mut rng);
        let v = m.accept(first);
        assert!(matches!(v, Verdict::Suspect { .. }), "{v:?}");
        let second = loose(&mut m, &flat, 20.0, &mut rng);
        let v = m.accept(second);
        assert!(matches!(v, Verdict::Replaced { .. }), "{v:?}");
        assert_eq!(m.state(), SurfaceState::Replaced);
    }

    #[test]
    fn a_scan_from_a_few_directions_notices_the_board_laid_down_anew() {
        // the long-term set holds the old placement's views from all
        // around; the scan then looks from one side only, and its views
        // replace few of them, so their fit keeps the old shape. The
        // recent views show the new one (workflow 11.29).
        let mut rng = Rng::new(17);
        let mut m = SurfaceMonitor::new(W, H, 3);
        let job = feed(&mut m, &warped(), 0.0, &mut rng).unwrap();
        assert_eq!(m.accept(job.run(&k())), Verdict::First);
        let flat = BoardSurface::flat();
        let mut verdicts = Vec::new();
        let mut t = 10.0;
        while t < 40.0 && !matches!(verdicts.last(), Some(Verdict::Replaced { .. })) {
            // sweeping to and fro over one side of the board
            let az = 20.0 * (t * 1.5f64).sin();
            m.offer(t, observe(&flat, &view_pose(60.0, az, 420.0), 0.15, &mut rng));
            if let Some(job) = m.job(t) {
                verdicts.push(m.accept(job.run(&k())));
            }
            t += 0.1;
        }
        assert!(verdicts.iter().any(|v| matches!(v, Verdict::Suspect { .. })), "{verdicts:?}");
        assert!(matches!(verdicts.last(), Some(Verdict::Replaced { .. })), "{verdicts:?}");
        assert!(m.surface().max_difference(&flat, W, H) < 0.5, "{verdicts:?}");
    }

    #[test]
    fn a_stand_in_is_verified_by_checks_that_cover_the_scanned_region() {
        // views from far and steep: every fit stays loose, so only the
        // residual check can find the stand-in unchanged
        let mut rng = Rng::new(23);
        let mut m = SurfaceMonitor::new(W, H, 3);
        let shape = warped();
        m.stand_in(MeasuredSurface { surface: shape.clone(), rms_px: 0.6, flat_rms_px: 1.0, height_sigma_mm: 0.1, covered_mm: None });
        let mut run = |m: &mut SurfaceMonitor, t0: f64, rng: &mut Rng| {
            let mut verdicts = Vec::new();
            let mut t = t0;
            for i in 0..40 {
                let az = 60.0 * (i % 6) as f64 + 30.0 * (i / 6 % 2) as f64;
                m.offer(t, observe(&shape, &view_pose(70.0 + 10.0 * (i % 2) as f64, az, 700.0), 0.6, rng));
                if let Some(job) = m.job(t) {
                    let outcome = job.run(&k());
                    if let Some(f) = &outcome.fit {
                        assert!(f.height_sigma_mm > SurfaceMonitor::MAX_SIGMA_MM, "the test needs loose fits: {f:?}");
                    }
                    verdicts.push(m.accept(outcome));
                }
                t += 0.1;
            }
            verdicts
        };
        // nothing scanned yet: nothing to verify
        let verdicts = run(&mut m, 0.0, &mut rng);
        assert!(verdicts.iter().all(|v| *v == Verdict::Undetermined), "{verdicts:?}");
        assert_eq!(m.state(), SurfaceState::Measuring);
        // points beyond anything the checks saw: still open
        m.set_scanned(Some([[-50.0, -50.0], [W + 50.0, 1.0]]));
        let verdicts = run(&mut m, 10.0, &mut rng);
        assert!(verdicts.iter().all(|v| *v == Verdict::Undetermined), "{verdicts:?}");
        // points over the board's middle, which the checks covered
        m.set_scanned(Some([[0.4 * W, 0.4 * H], [0.6 * W, 0.6 * H]]));
        let verdicts = run(&mut m, 20.0, &mut rng);
        assert!(verdicts.iter().any(|v| matches!(v, Verdict::Confirmed { refined: false, .. })), "{verdicts:?}");
        assert_eq!(m.state(), SurfaceState::Verified);
        assert_eq!(m.surface(), &shape, "a loose fit never refines");
    }

    #[test]
    fn a_pool_too_small_says_nothing() {
        let mut rng = Rng::new(19);
        let mut m = SurfaceMonitor::new(W, H, 3);
        m.restore(MeasuredSurface { surface: warped(), rms_px: 0.2, flat_rms_px: 0.4, height_sigma_mm: 0.05, covered_mm: None });
        // two views only: no check, whatever they show
        for (i, t) in [0.0, 0.5].into_iter().enumerate() {
            m.offer(t, observe(&BoardSurface::flat(), &view_pose(60.0, 10.0 * i as f64, 420.0), 0.15, &mut rng));
        }
        assert!(m.job(1.0).is_none());
        // spread over more than POOL_S: the old ones leave the pool
        m.offer(3.0, observe(&BoardSurface::flat(), &view_pose(60.0, 30.0, 420.0), 0.15, &mut rng));
        assert!(m.job(3.0).is_none());
    }

    #[test]
    fn a_degree_out_of_range_is_clamped() {
        let mut rng = Rng::new(3);
        for (degree, used) in [(0, MIN_DEGREE), (9, MAX_DEGREE)] {
            let mut m = SurfaceMonitor::new(W, H, degree);
            let job = feed(&mut m, &warped(), 0.0, &mut rng).expect("enough views");
            assert_eq!(job.start.degree(), used);
        }
        // degree 0 would have no terms at all; clamped, it measures
        let mut m = SurfaceMonitor::new(W, H, 0);
        let job = feed(&mut m, &warped(), 0.0, &mut rng).unwrap();
        assert_eq!(m.accept(job.run(&k())), Verdict::First);
    }

    #[test]
    fn a_poor_fit_changes_nothing() {
        let mut m = SurfaceMonitor::new(W, H, 3);
        assert_eq!(m.accept(None), Verdict::Undetermined);
        assert_eq!(m.state(), SurfaceState::Unmeasured);
    }
}
