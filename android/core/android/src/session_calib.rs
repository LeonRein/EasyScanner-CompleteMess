//! The calibrations this process made itself (docs/workflow.md, principle
//! P1): only a camera calibration solved in this process, at the camera and
//! lens focus in use, and a laser plane fitted through exactly that
//! calibration count. Files from earlier sessions seed the solve and can be
//! adopted on purpose (expert mode), but never count by being on disk.

use scan_algo::config::SavedPlane;
use scan_algo::geom::Intrinsics;

/// Two lens focus values (diopters) closer than this are the same lens
/// position: the app keeps them in tenths.
const FOCUS_TOLERANCE_D: f64 = 0.05;

/// A camera calibration in use in this process, and what it holds for.
#[derive(Clone, Debug, PartialEq)]
pub struct SessionCalibration {
    /// Tells this calibration from every other one of the process, so a
    /// plane fitted through it is never taken for one fitted through
    /// another that happens to agree within the model tolerance.
    serial: u32,
    k: Intrinsics,
    camera_id: String,
    focus_diopters: Option<f64>,
    /// What the focal length's uncertainty may add to a scan (mm RMS);
    /// NaN when not known.
    scan_error_mm: f64,
}

impl SessionCalibration {
    pub fn new(serial: u32, k: Intrinsics, camera_id: &str, focus_diopters: Option<f64>) -> Self {
        SessionCalibration { serial, k, camera_id: camera_id.to_owned(), focus_diopters, scan_error_mm: f64::NAN }
    }

    /// With what its focal uncertainty may add to a scan (mm RMS).
    pub fn with_scan_error(self, scan_error_mm: f64) -> Self {
        SessionCalibration { scan_error_mm, ..self }
    }

    /// See [`Self::with_scan_error`]; NaN when not known.
    pub fn scan_error_mm(&self) -> f64 {
        self.scan_error_mm
    }

    pub fn serial(&self) -> u32 {
        self.serial
    }

    pub fn k(&self) -> Intrinsics {
        self.k
    }

    pub fn camera_id(&self) -> &str {
        &self.camera_id
    }

    /// Valid for this camera at this lens focus: a lens refocused elsewhere
    /// is another camera model, a lens on autofocus has no fixed one.
    pub fn holds_for(&self, camera_id: &str, focus_diopters: Option<f64>) -> bool {
        self.camera_id == camera_id
            && match (self.focus_diopters, focus_diopters) {
                (Some(a), Some(b)) => (a - b).abs() <= FOCUS_TOLERANCE_D,
                (a, b) => a.is_none() && b.is_none(),
            }
    }
}

/// A laser plane and the session calibration it was fitted through.
#[derive(Clone, Copy, Debug)]
pub struct SessionPlane {
    pub plane: SavedPlane,
    pub calibration: u32,
}

impl SessionPlane {
    /// Fitted through `calibration`, the one in use.
    pub fn fits(&self, calibration: &SessionCalibration) -> bool {
        self.calibration == calibration.serial
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn k() -> Intrinsics {
        Intrinsics { fx: 1380.0, fy: 1380.0, cx: 960.0, cy: 720.0, dist: [0.0; 5], width: 1920.0, height: 1440.0 }
    }

    #[test]
    fn a_calibration_holds_only_at_its_camera_and_focus() {
        let c = SessionCalibration::new(1, k(), "0", Some(3.0));
        assert!(c.holds_for("0", Some(3.0)));
        assert!(c.holds_for("0", Some(3.04)), "the same tenth of a diopter");
        assert!(!c.holds_for("0", Some(3.1)));
        assert!(!c.holds_for("0", None), "autofocus has no fixed lens model");
        assert!(!c.holds_for("2", Some(3.0)));
        assert!(SessionCalibration::new(1, k(), "0", None).holds_for("0", None));
    }

    #[test]
    fn a_plane_fits_only_the_calibration_it_was_fitted_through() {
        let first = SessionCalibration::new(1, k(), "0", Some(3.0));
        // the same model to the last digit, solved again: still another calibration
        let again = SessionCalibration::new(2, k(), "0", Some(3.0));
        let plane = SessionPlane { plane: SavedPlane { n: [0.0, 0.0, 1.0], d: 300.0, k: Some(k()) }, calibration: first.serial() };
        assert!(plane.fits(&first));
        assert!(!plane.fits(&again));
    }
}
