//! The workflow specification's step × component matrix (docs/workflow.md),
//! checked against the engine.
//!
//! - `crate::spec_tests` reads the matrix from the specification;
//! - [`probe`] judges from frame results whether a component ran;
//! - [`rig`] is the realistic bench the frames come from;
//! - [`stage`] puts the engine into a column's state.
//!
//! A cell is checked by putting the engine into the cell's step, giving the
//! component its input (a laser line for the laser detector, still views
//! for the collectors) and observing whether it reacts. The bench's own
//! tests here prove that each input is real: a probe that never fires
//! would pass every "OFF" cell.

mod calibrate;
mod laser;
mod navigation;
mod probe;
mod rig;
mod scan;
mod stage;

use crate::frame_out::h;

use super::camera::A2;
use crate::spec_tests::matrix::Step;
use crate::spec_tests::matrix::{Column, Expect, Owner};
use crate::spec_tests::specified_matrix;
use probe::{Activity, Component, Evidence, Scene, Stimulus, Window};
use rig::{Rig, ring_of_holds, ring_of_holds_at};

/// How long each hold of a cell's window lasts (s): long enough for the
/// still gates (the calibration's hold is 0.4 s) and the shape monitor.
const CELL_HOLD_S: f64 = 0.8;
/// The fewest frames a column's window must have in that column.
const MIN_COLUMN_FRAMES: usize = 5;
/// The longest a solve is waited for (s).
const SOLVE_S: f64 = 30.0;

/// Every core row of the matrix has a probe here (the app's rows are the
/// app's tests'): no cell goes unchecked unnoticed.
#[test]
fn every_core_row_has_a_probe() {
    let m = specified_matrix();
    let unchecked: Vec<&str> = m
        .rows
        .iter()
        .filter(|r| r.owner == Owner::Core && r.component.parse::<Component>().is_err())
        .map(|r| r.component.as_str())
        .collect();
    assert!(unchecked.is_empty(), "core rows without a probe: {unchecked:?}");
}

/// Whether the engine reported in `h::RAN` that the core row with bit
/// `bit` ran on any frame of `frames`. The bits follow the matrix's core
/// rows in order (the interface the core's step table implements).
fn reported(frames: &[Vec<f32>], bit: usize) -> Activity {
    Activity::from(frames.iter().any(|o| o[h::RAN].is_finite() && (o[h::RAN] as u32) & (1 << bit) != 0))
}

/// What went wrong with one cell, if anything: the engine's own report
/// (`h::RAN`) and the component's effects must both match the cell.
fn check_cell(component: Component, bit: usize, column: &Column, expect: &Expect, w: &Window) -> Result<(), String> {
    let id = component.id();
    // the release build has no recordings (P12): both rows are OFF in every column
    let release_off = Expect::Off;
    let expect = if matches!(component, Component::Recording | Component::CalibRecording) && !cfg!(feature = "recording") {
        &release_off
    } else {
        expect
    };
    let want = match expect {
        Expect::On | Expect::Drawn => Activity::Active,
        Expect::Off | Expect::Hidden => Activity::Inactive,
        other => return Err(format!("`{id}` in {column}: {other:?} is not a value an engine component takes")),
    };
    let stimulus = component.stimulus();
    if want == Activity::Inactive && !stimulus.present(w) {
        return Err(format!("`{id}` in {column}: its input ({stimulus:?}) was missing, so OFF proves nothing"));
    }
    let said = reported(&w.frames, bit);
    let mut wrong = Vec::new();
    if said != want {
        wrong.push(format!("h::RAN says {said:?}"));
    }
    if let Evidence::Effects(seen) = component.observe(w)
        && seen != want
    {
        wrong.push(format!("its effects show {seen:?}"));
    }
    if wrong.is_empty() { Ok(()) } else { Err(format!("`{id}` in {column}: expected {want:?}, {}", wrong.join(", "))) }
}

/// A cell the code still gets wrong, as section 11 of the specification
/// lists it. The column's test checks it and reports the result without
/// failing: where a deviation hides the cell's input, it may pass or fail
/// by a few frames.
struct Deviation {
    item: u32,
    component: &'static str,
    columns: &'static [&'static str],
}

const DEVIATIONS: &[Deviation] = &[];

/// The section 11 item `component` deviates from in `column`, if any.
fn deviation(component: &str, column: &Column) -> Option<u32> {
    let name = column.to_string();
    DEVIATIONS.iter().find(|d| d.component == component && d.columns.contains(&name.as_str())).map(|d| d.item)
}

/// Every core cell of one column, against the engine on the bench: each
/// component's input in front of it, and whether it reacts. The whole
/// scene is in front of the camera in every column (laser line, gyro, the
/// object in the board's middle), so an OFF cell always has its input.
fn check_column(column: &str) {
    let m = specified_matrix();
    let column: Column = column.parse().unwrap();
    let i = m.columns.iter().position(|c| *c == column).unwrap_or_else(|| panic!("no column {column} in the matrix"));
    let mut rig = Rig::after_earlier_session(&format!("column_{column}"), Scene { laser: true, gyro: true, object: true });
    let entered = stage::enter(&mut rig, &column).unwrap_or_else(|e| panic!("{e}"));
    // a solve takes as long as it takes, often less than a second: the
    // phone is held still meanwhile, and every frame of it is the window
    let solving = column.to_string() == "CALIBRATE.solving";
    // in SCAN the person aims beside the object, as for a scan: the line
    // then crosses the object and the board around it, the inputs of both
    // the cloud and the plane check
    let aside = if column.step == Step::Scan { scan::ASIDE_MM } else { 0.0 };
    let aim = [0.5 * A2.width_mm(), 0.5 * A2.height_mm() + aside];
    let mut w = if solving { rig.hold_until(SOLVE_S, |o| !stage::solving(o)) } else { rig.window(&ring_of_holds_at(aim, CELL_HOLD_S)) };
    w.written = entered.written_by(&rig.files());
    let all = w.frames.len();
    w.frames.retain(|o| stage::frame_in(o, &column));
    if solving && w.frames.is_empty() {
        // the solve ended within the frame that started it: no frame shows
        // the column, and the core's step table (spec_tests) is its check
        eprintln!("{column}: the solve took less than a frame, no frame to check");
        return;
    }
    let least = if solving { 1 } else { MIN_COLUMN_FRAMES };
    assert!(w.frames.len() >= least, "only {} of {all} frames were in {column}", w.frames.len());
    let mut failures = Vec::new();
    for (bit, r) in m.rows.iter().filter(|r| r.owner == Owner::Core).enumerate() {
        let checked = r.component.parse::<Component>().map_err(|e| e.to_string());
        let result = checked.and_then(|c| check_cell(c, bit, &column, &r.cells[i].expect, &w));
        match (deviation(&r.component, &column), result) {
            (None, Err(e)) => failures.push(e),
            (Some(item), Err(e)) => eprintln!("known deviation §11.{item}: {e}"),
            (Some(item), Ok(())) => eprintln!("`{}` in {column} follows the matrix despite §11.{item}", r.component),
            (None, Ok(())) => {}
        }
    }
    assert!(failures.is_empty(), "{} cells of {column} fail:\n{}", failures.len(), failures.join("\n"));
}

// spec: P8
#[test]
fn matrix_board() {
    check_column("BOARD");
}

// spec: P8, T-2-reachable
#[test]
fn matrix_focus() {
    check_column("FOCUS");
}

// spec: P8
#[test]
fn matrix_calibrate_idle() {
    check_column("CALIBRATE.idle");
}

// spec: P8, T-3-start
#[test]
fn matrix_calibrate_collecting() {
    check_column("CALIBRATE.collecting");
}

// spec: P8
#[test]
fn matrix_calibrate_solving() {
    check_column("CALIBRATE.solving");
}

// spec: P8
#[test]
fn matrix_laser_idle() {
    check_column("LASER.idle");
}

// spec: P8, T-4-start
#[test]
fn matrix_laser_collecting() {
    check_column("LASER.collecting");
}

// spec: P8
#[test]
fn matrix_scan_place() {
    check_column("SCAN.place");
}

// spec: P8, T-5-start
#[test]
fn matrix_scan_running() {
    check_column("SCAN.running");
}

// spec: P8
#[test]
fn matrix_scan_paused() {
    check_column("SCAN.paused");
}

// spec: P8
#[test]
fn matrix_saved() {
    check_column("SAVED");
}

/// The laser line the bench renders is one the detector finds: otherwise
/// every "laser detector OFF" cell would pass for the wrong reason.
#[test]
fn the_benchs_laser_line_is_found_where_detection_runs() {
    let mut rig = Rig::new("laser_seen", Scene { laser: true, ..Scene::default() });
    let w = rig.window(&ring_of_holds(0.6));
    let frames = &w.frames;
    let detected = frames.iter().filter(|o| o[crate::frame_out::h::DETECTED] == 1.0).count();
    assert!(detected * 10 >= frames.len() * 8, "board found in {detected} of {} frames", frames.len());
    assert!(Stimulus::LaserOnBoard.present(&w));
    assert_eq!(Component::LaserDetector.observe(&w), Evidence::Effects(Activity::Active));
    let found = frames.iter().filter(|o| f64::from(o[crate::frame_out::h::LASER_STATE]) == crate::frame_out::laser_state::FOUND).count();
    assert!(found * 10 >= detected * 8, "stripe found in {found} of {detected} frames with the board");
}

/// Without the laser plugged in, nothing on the bench looks like a stripe.
#[test]
fn the_bench_without_a_laser_shows_no_stripe() {
    let mut rig = Rig::new("laser_absent", Scene::default());
    let w = rig.window(&ring_of_holds(0.4));
    let frames = &w.frames;
    assert!(!Stimulus::LaserOnBoard.present(&w));
    let found = frames.iter().filter(|o| f64::from(o[crate::frame_out::h::LASER_STATE]) == crate::frame_out::laser_state::FOUND).count();
    assert_eq!(found, 0, "a stripe was found without a laser");
}

/// The bench's holds are still views of the board: what the camera
/// calibration and the shape monitor take.
#[test]
fn the_benchs_holds_are_still_views() {
    let mut rig = Rig::new("still_views", Scene::default());
    let w = rig.window(&ring_of_holds(0.8));
    let frames = &w.frames;
    assert!(Stimulus::StillViews.present(&w));
    let still = frames.iter().filter(|o| o[crate::frame_out::h::VIEW_SPEED] < o[crate::frame_out::h::VIEW_SPEED_MAX]).count();
    assert!(still * 2 >= frames.len(), "{still} of {} frames still", frames.len());
}
