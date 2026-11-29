//! The workflow specification (docs/workflow.md) read by the tests, and the
//! checks of it that need no rendered frames, so they run in the fast CI
//! tier (section 10):
//!
//! - [`matrix`] reads the step × component matrix;
//! - [`rules`] checks that every rule and every known deviation has a test;
//! - the step table of the core (`crate::workflow`) is checked cell by cell
//!   against the matrix here. The rendered-frame checks of the same cells
//!   are `e2e_tests::workflow`'s.

pub(crate) mod matrix;
mod rules;
mod screen;

use std::path::PathBuf;

use crate::workflow::{Column as CoreColumn, Row as CoreRow};
use matrix::{Column, Expect, Matrix, Owner, Step};

/// The specification, read at test time so an edit of it needs no rebuild.
pub(crate) fn workflow_doc() -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../docs/workflow.md");
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

pub(crate) fn specified_matrix() -> Matrix {
    Matrix::parse(&workflow_doc()).unwrap_or_else(|e| panic!("docs/workflow.md: {e}"))
}

/// The core's column for the matrix's `column`, if the core has it.
fn core_column(column: &Column) -> Option<CoreColumn> {
    Some(match (column.step, column.sub.as_deref()) {
        (Step::Board, None) => CoreColumn::Board,
        (Step::Focus, None) => CoreColumn::Focus,
        (Step::Calibrate, Some("idle")) => CoreColumn::CalibrateIdle,
        (Step::Calibrate, Some("collecting")) => CoreColumn::CalibrateCollecting,
        (Step::Calibrate, Some("solving")) => CoreColumn::CalibrateSolving,
        (Step::Laser, Some("idle")) => CoreColumn::LaserIdle,
        (Step::Laser, Some("collecting")) => CoreColumn::LaserCollecting,
        (Step::Scan, Some("place")) => CoreColumn::ScanPlace,
        (Step::Scan, Some("running")) => CoreColumn::ScanRunning,
        (Step::Scan, Some("paused")) => CoreColumn::ScanPaused,
        (Step::Saved, None) => CoreColumn::Saved,
        _ => return None,
    })
}

/// The core rows are the matrix's core rows, in its order: their bits in
/// `h::RAN` follow that order.
// spec: P8
#[test]
fn the_cores_rows_are_the_matrixs_core_rows() {
    let m = specified_matrix();
    let specified: Vec<&str> = m.rows.iter().filter(|r| r.owner == Owner::Core).map(|r| r.component.as_str()).collect();
    let core: Vec<&str> = CoreRow::ALL.iter().map(|r| r.id()).collect();
    assert_eq!(core, specified);
}

/// The core's step table allows a component exactly where the matrix's
/// cell is ON or DRAWN. The rendered-frame tests check that the engine
/// follows its table; this one that the table is the specification's.
// spec: P8
#[test]
fn the_cores_step_table_is_the_matrix() {
    let m = specified_matrix();
    let mut wrong = Vec::new();
    for column in &m.columns {
        let Some(core) = core_column(column) else {
            wrong.push(format!("{column}: the core has no such column"));
            continue;
        };
        for (row, spec) in CoreRow::ALL.iter().zip(m.rows.iter().filter(|r| r.owner == Owner::Core)) {
            let i = m.columns.iter().position(|c| c == column).expect("a column of the matrix");
            let want = match &spec.cells[i].expect {
                Expect::On | Expect::Drawn => true,
                Expect::Off | Expect::Hidden => false,
                other => {
                    wrong.push(format!("`{}` in {column}: {other:?} is not a value a core row takes", spec.component));
                    continue;
                }
            };
            if core.allows(*row) != want {
                wrong.push(format!("`{}` in {column}: the core {} it", spec.component, if want { "forbids" } else { "allows" }));
            }
        }
    }
    assert!(wrong.is_empty(), "the core's step table differs from the matrix:\n{}", wrong.join("\n"));
}
