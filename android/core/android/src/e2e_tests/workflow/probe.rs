//! What a window of the engine's frames shows about each component: whether
//! it ran, judged from its effects (header slots, drawn layers, files
//! written), not only from what the engine says about itself.
//!
//! "OFF" is only meaningful with the component's input in front of it: a
//! laser detector that saw no laser line proves nothing. Every component
//! names the [`Stimulus`] a window must contain before its silence counts.

use std::collections::BTreeMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::str::FromStr;
use std::time::SystemTime;

use crate::calib::CalibState;
use crate::frame_out::{h, laser_state, layer, photo_state};

/// The scan session's recording (docs/workflow.md, section 9, `recording`).
const RECORDING_FILE: &str = "recording.jsonl";

/// A core row of the matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Component {
    BoardDetector,
    /// The per-corner edge width the calibration counts sharp corners by.
    CornerSharpness,
    CalibCollector,
    CalibSolver,
    /// The calibration's own record (`calib-*/`).
    CalibRecording,
    GyroFit,
    /// Rolling-shutter and motion correction from the gyro.
    MotionCorrection,
    /// The board-shape monitor collecting views.
    ShapeViews,
    LaserDetector,
    /// Stripe points sorted into the working volume through the laser plane.
    LaserClassify,
    PlaneCollector,
    PlaneCheck,
    /// Laser points going into the scan's cloud.
    CloudAccumulate,
    PhotoSession,
    /// The scan session's `recording.jsonl`.
    Recording,
    /// The cloud written into the open session.
    Checkpoint,
    Overlay(Overlay),
}

/// The overlay layers the engine draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Overlay {
    Corners,
    Grid,
    Outline,
    Axes,
    Volume,
    Cloud,
    /// Any of the laser layers (raw stripe, in/out of the volume, the fit).
    Laser,
}

impl Overlay {
    /// The layer kinds that make up this overlay.
    fn kinds(self) -> &'static [f32] {
        match self {
            Overlay::Corners => &[layer::CORNERS],
            Overlay::Grid => &[layer::GRID],
            Overlay::Outline => &[layer::OUTLINE],
            Overlay::Axes => &[layer::AXIS_X, layer::AXIS_Y, layer::AXIS_Z],
            Overlay::Volume => &[layer::VOLUME],
            Overlay::Cloud => &[layer::CLOUD],
            Overlay::Laser => &[layer::LASER_RAW, layer::LASER_IN, layer::LASER_OUT, layer::LASER_FIT],
        }
    }
}

/// Matrix row ids (docs/workflow.md, section 9) and the components they
/// name. A core row this table does not know fails the coverage test.
const IDS: &[(&str, Component)] = &[
    ("board_detector", Component::BoardDetector),
    ("corner_sharpness", Component::CornerSharpness),
    ("calib_collector", Component::CalibCollector),
    ("calib_solver", Component::CalibSolver),
    ("calib_recording", Component::CalibRecording),
    ("gyro_fit", Component::GyroFit),
    ("motion_correction", Component::MotionCorrection),
    ("shape_views", Component::ShapeViews),
    ("laser_detector", Component::LaserDetector),
    ("laser_classify", Component::LaserClassify),
    ("plane_collector", Component::PlaneCollector),
    ("plane_check", Component::PlaneCheck),
    ("cloud_accumulate", Component::CloudAccumulate),
    ("photo_session", Component::PhotoSession),
    ("recording", Component::Recording),
    ("checkpoint", Component::Checkpoint),
    ("overlay_corners", Component::Overlay(Overlay::Corners)),
    ("overlay_grid", Component::Overlay(Overlay::Grid)),
    ("overlay_outline", Component::Overlay(Overlay::Outline)),
    ("overlay_axes", Component::Overlay(Overlay::Axes)),
    ("overlay_volume", Component::Overlay(Overlay::Volume)),
    ("overlay_cloud", Component::Overlay(Overlay::Cloud)),
    ("overlay_laser", Component::Overlay(Overlay::Laser)),
];

impl FromStr for Component {
    type Err = UnknownComponent;

    fn from_str(s: &str) -> Result<Component, UnknownComponent> {
        IDS.iter().find(|(id, _)| *id == s).map(|&(_, c)| c).ok_or_else(|| UnknownComponent(s.to_string()))
    }
}

/// How a component's activity shows in a window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Evidence {
    /// Seen from its effects on the frames or the files.
    Effects(Activity),
    /// It has no effect a window can see (a refinement that changes no
    /// reported state): only the engine's own report can tell.
    SelfReportOnly,
}

impl Component {
    pub(crate) fn id(self) -> &'static str {
        IDS.iter().find(|&&(_, c)| c == self).map(|&(id, _)| id).expect("every component has an id")
    }

    /// What a window must show before this component's silence means it
    /// is off.
    pub(crate) fn stimulus(self) -> Stimulus {
        match self {
            Component::BoardDetector | Component::Overlay(_) => Stimulus::Board,
            Component::CornerSharpness | Component::CalibCollector | Component::CalibSolver | Component::CalibRecording => {
                Stimulus::StillViews
            }
            Component::ShapeViews => Stimulus::StillViews,
            Component::GyroFit => Stimulus::GyroTurning,
            Component::MotionCorrection => Stimulus::GyroCalibrated,
            Component::LaserDetector | Component::LaserClassify | Component::PlaneCollector | Component::PlaneCheck => {
                Stimulus::LaserOnBoard
            }
            Component::CloudAccumulate | Component::Checkpoint | Component::Recording => Stimulus::LaserOnObject,
            Component::PhotoSession => Stimulus::Board,
        }
    }

    /// Whether the component ran over `w`.
    pub(crate) fn observe(self, w: &Window) -> Evidence {
        let any = |f: &dyn Fn(&[f32]) -> bool| Evidence::Effects(Activity::from(w.frames.iter().any(|o| f(o))));
        let wrote = |f: &dyn Fn(&Path) -> bool| Evidence::Effects(Activity::from(w.written.iter().any(|p| f(p))));
        match self {
            Component::BoardDetector => any(&|o| o[h::DETECTED] == 1.0),
            Component::CornerSharpness => any(&|o| o[h::CALIB_SHARP_CORNERS] > 0.0),
            Component::CalibCollector => any(&|o| o[h::CALIB_ACTIVE] == 1.0),
            Component::CalibSolver => any(&|o| o[h::CALIB_STATE] == CalibState::Solving as i32 as f32),
            Component::CalibRecording => wrote(&|p| p.components().any(|c| c.as_os_str().to_string_lossy().starts_with("calib-"))),
            Component::GyroFit => Evidence::SelfReportOnly,
            Component::MotionCorrection => any(&|o| o[h::RS_CORRECTED] == 1.0),
            Component::ShapeViews => Evidence::Effects(changed(&w.frames, h::SURFACE_VIEWS)),
            // a detector that ran reports NONE or FOUND, and a stripe it found is drawn
            Component::LaserDetector => any(&|o| f64::from(o[h::LASER_STATE]) != laser_state::OFF || has_layer(o, Overlay::Laser)),
            Component::LaserClassify => any(&|o| [layer::LASER_IN, layer::LASER_OUT].iter().any(|&k| has_kind(o, k))),
            Component::PlaneCollector => any(&|o| o[h::PLANE_ACTIVE] == 1.0),
            Component::PlaneCheck => any(&|o| o[h::PLANE_CHECK_MM].is_finite()),
            Component::CloudAccumulate => Evidence::Effects(grew(&w.frames, h::CLOUD_POINTS)),
            Component::PhotoSession => any(&|o| f64::from(o[h::PHOTO_STATE]) != photo_state::OFF),
            Component::Recording => wrote(&|p| p.file_name().is_some_and(|n| n == RECORDING_FILE)),
            Component::Checkpoint => wrote(&|p| p.file_name().is_some_and(|n| n == "laser.ply")),
            Component::Overlay(ov) => any(&|o| has_layer(o, ov)),
        }
    }
}

/// A matrix row id the probes do not know.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct UnknownComponent(pub String);

impl fmt::Display for UnknownComponent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "no probe for component `{}`", self.0)
    }
}

/// The input a component reacts to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Stimulus {
    /// The board in view, sharp enough to detect.
    Board,
    /// The board held still from several directions.
    StillViews,
    /// The phone turning with the gyro running.
    GyroTurning,
    /// The gyro calibrated, so its rate could correct the frames.
    GyroCalibrated,
    /// A laser line on the board in view.
    LaserOnBoard,
    /// A laser line over an object on the board, inside the working volume.
    LaserOnObject,
}

/// A run of frames and what the scene held while they were taken.
pub(crate) struct Window {
    /// Each frame's result, in order.
    pub frames: Vec<Vec<f32>>,
    /// Files created or changed under the engine's directory meanwhile.
    pub written: Vec<PathBuf>,
    /// The scene's truth a component that is off cannot report.
    pub scene: Scene,
}

/// What the bench put in front of the camera.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Scene {
    pub laser: bool,
    pub gyro: bool,
    pub object: bool,
}

impl Stimulus {
    /// Whether `w` held this stimulus, judged from the frames where they
    /// can tell and from the scene where a silent component cannot.
    pub(crate) fn present(self, w: &Window) -> bool {
        let frames = &w.frames;
        let board = frames.iter().filter(|o| o[h::DETECTED] == 1.0).count();
        match self {
            Stimulus::Board => board > 0,
            Stimulus::StillViews => board >= frames.len() / 2 && frames.iter().any(|o| o[h::VIEW_SPEED] < o[h::VIEW_SPEED_MAX]),
            Stimulus::GyroTurning => w.scene.gyro && frames.iter().any(|o| o[h::CAM_TURN] > 1.0),
            Stimulus::GyroCalibrated => w.scene.gyro && frames.iter().any(|o| o[h::GYRO_STATE] >= 2.0),
            Stimulus::LaserOnBoard => board > 0 && w.scene.laser,
            Stimulus::LaserOnObject => board > 0 && w.scene.laser && w.scene.object,
        }
    }
}

/// Whether a component ran on a window of frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Activity {
    Active,
    Inactive,
}

impl From<bool> for Activity {
    fn from(active: bool) -> Activity {
        if active { Activity::Active } else { Activity::Inactive }
    }
}

/// The files under `dir` with their size and modification time, to tell
/// later which ones a window wrote.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Files(BTreeMap<PathBuf, (u64, Option<SystemTime>)>);

impl Files {
    pub(crate) fn under(dir: &Path) -> Files {
        let mut files = BTreeMap::new();
        let mut todo = vec![dir.to_path_buf()];
        while let Some(d) = todo.pop() {
            let Ok(entries) = std::fs::read_dir(&d) else { continue };
            for entry in entries.flatten() {
                let (path, Ok(meta)) = (entry.path(), entry.metadata()) else { continue };
                if meta.is_dir() {
                    todo.push(path);
                } else {
                    files.insert(path, (meta.len(), meta.modified().ok()));
                }
            }
        }
        Files(files)
    }

    /// The files new or changed in `later`.
    pub(crate) fn written_by(&self, later: &Files) -> Vec<PathBuf> {
        later.0.iter().filter(|(p, stamp)| self.0.get(*p) != Some(stamp)).map(|(p, _)| p.clone()).collect()
    }
}

/// The layers of one frame's result: `(kind, count)` after the header.
pub(crate) fn layers(out: &[f32]) -> impl Iterator<Item = (f32, usize)> + '_ {
    let mut at = h::LEN;
    std::iter::from_fn(move || {
        let &[kind, stride, count] = out.get(at..at + 3)? else { return None };
        let (stride, count) = (stride as usize, count as usize);
        at += 3 + stride * count;
        Some((kind, count))
    })
}

fn has_kind(out: &[f32], kind: f32) -> bool {
    layers(out).any(|(k, count)| count > 0 && k == kind)
}

fn has_layer(out: &[f32], overlay: Overlay) -> bool {
    overlay.kinds().iter().any(|&k| has_kind(out, k))
}

/// Whether the header slot `slot` took more than one value over `frames`.
fn changed(frames: &[Vec<f32>], slot: usize) -> Activity {
    let mut values = frames.iter().map(|o| o[slot]).filter(|v| v.is_finite());
    let first = values.next();
    Activity::from(first.is_some_and(|f| values.any(|v| v != f)))
}

/// Whether the header slot `slot` rose over `frames`.
fn grew(frames: &[Vec<f32>], slot: usize) -> Activity {
    let values: Vec<f32> = frames.iter().map(|o| o[slot]).filter(|v| v.is_finite()).collect();
    Activity::from(values.windows(2).any(|w| w[1] > w[0]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(header: &[(usize, f32)], layers: &[(f32, usize)]) -> Vec<f32> {
        let mut out = vec![f32::NAN; h::LEN];
        for &(slot, v) in header {
            out[slot] = v;
        }
        for &(kind, count) in layers {
            out.extend_from_slice(&[kind, 2.0, count as f32]);
            out.extend(std::iter::repeat_n(1.0, 2 * count));
        }
        out
    }

    fn window(frames: Vec<Vec<f32>>, written: &[&str]) -> Window {
        Window { frames, written: written.iter().map(PathBuf::from).collect(), scene: Scene::default() }
    }

    fn effects(c: Component, w: &Window) -> Activity {
        match c.observe(w) {
            Evidence::Effects(a) => a,
            Evidence::SelfReportOnly => panic!("{c:?} has effects"),
        }
    }

    #[test]
    fn every_id_maps_back_to_itself() {
        for &(id, c) in IDS {
            assert_eq!(id.parse::<Component>(), Ok(c));
            assert_eq!(c.id(), id);
        }
        assert_eq!("laser".parse::<Component>(), Err(UnknownComponent("laser".into())));
    }

    #[test]
    fn layers_are_walked_past_their_data() {
        let out = frame(&[], &[(layer::CORNERS, 3), (layer::GRID, 0), (layer::LASER_RAW, 5)]);
        assert_eq!(layers(&out).collect::<Vec<_>>(), [(layer::CORNERS, 3), (layer::GRID, 0), (layer::LASER_RAW, 5)]);
        assert!(has_layer(&out, Overlay::Laser));
        assert!(!has_layer(&out, Overlay::Grid), "an empty layer is not drawn");
    }

    #[test]
    fn a_detector_that_ran_is_seen_even_without_a_stripe() {
        let off = frame(&[(h::LASER_STATE, laser_state::OFF as f32)], &[]);
        let searched = frame(&[(h::LASER_STATE, laser_state::NONE as f32)], &[]);
        let c = Component::LaserDetector;
        assert_eq!(effects(c, &window(vec![off.clone(), off.clone()], &[])), Activity::Inactive);
        assert_eq!(effects(c, &window(vec![off.clone(), searched], &[])), Activity::Active);
        // a stripe drawn while the header says off still counts as run
        let drawn = frame(&[(h::LASER_STATE, laser_state::OFF as f32)], &[(layer::LASER_RAW, 4)]);
        assert_eq!(effects(c, &window(vec![off, drawn], &[])), Activity::Active);
    }

    #[test]
    fn counters_must_move_to_count_as_running() {
        let views = |n: f32| frame(&[(h::SURFACE_VIEWS, n), (h::CLOUD_POINTS, n)], &[]);
        assert_eq!(effects(Component::ShapeViews, &window(vec![views(3.0), views(3.0)], &[])), Activity::Inactive);
        assert_eq!(effects(Component::ShapeViews, &window(vec![views(3.0), views(4.0)], &[])), Activity::Active);
        assert_eq!(effects(Component::CloudAccumulate, &window(vec![views(4.0), views(3.0)], &[])), Activity::Inactive);
        assert_eq!(effects(Component::CloudAccumulate, &window(vec![views(3.0), views(4.0)], &[])), Activity::Active);
    }

    #[test]
    fn files_tell_the_writers_apart() {
        let w = window(vec![], &["e/sessions/s1/recording.jsonl", "e/sessions/calib-20261129/frames/0001.png"]);
        assert_eq!(effects(Component::Recording, &w), Activity::Active);
        assert_eq!(effects(Component::CalibRecording, &w), Activity::Active);
        assert_eq!(effects(Component::Checkpoint, &w), Activity::Inactive);
    }

    #[test]
    fn a_files_snapshot_finds_what_was_written() {
        let dir = PathBuf::from("./e2e_workflow_files");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("sub")).unwrap();
        std::fs::write(dir.join("kept"), b"a").unwrap();
        std::fs::write(dir.join("sub/grows"), b"a").unwrap();
        let before = Files::under(&dir);
        std::fs::write(dir.join("sub/grows"), b"ab").unwrap();
        std::fs::write(dir.join("new"), b"a").unwrap();
        let written = before.written_by(&Files::under(&dir));
        assert_eq!(written, [dir.join("new"), dir.join("sub/grows")]);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
