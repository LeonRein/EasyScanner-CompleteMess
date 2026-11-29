//! The step × component matrix of `docs/workflow.md`, parsed.
//!
//! The specification keeps one Markdown table between the markers
//! `<!-- matrix:begin -->` and `<!-- matrix:end -->`: one row per
//! component (its id in backticks, `snake_case`, followed by `*(app)*` when
//! the app rather than the core implements it), one column per workflow
//! step or sub-state (`CALIBRATE`, `CALIBRATE.collecting`, …). Each cell
//! starts with a keyword ([`Expect`]) and may go on with free text after
//! " — ". The tests check every cell against what the engine and the app
//! actually do, so a cell this parser cannot read is an error, never a
//! cell left unchecked.

use std::fmt;
use std::str::FromStr;

const BEGIN: &str = "<!-- matrix:begin -->";
const END: &str = "<!-- matrix:end -->";
/// Separates a cell's keyword from its explanation.
const NOTE_SEPARATOR: &str = " — ";
/// Follows the id of a row the app implements.
const APP_MARK: &str = "*(app)*";

/// A guided workflow step (docs/workflow.md, section 3), as the matrix
/// names it; the app's `Step` enum has the same order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum Step {
    Board,
    Focus,
    Calibrate,
    Laser,
    Scan,
    Saved,
}

impl Step {
    pub(crate) const ALL: [Step; 6] = [Step::Board, Step::Focus, Step::Calibrate, Step::Laser, Step::Scan, Step::Saved];

    pub(crate) fn id(self) -> &'static str {
        match self {
            Step::Board => "BOARD",
            Step::Focus => "FOCUS",
            Step::Calibrate => "CALIBRATE",
            Step::Laser => "LASER",
            Step::Scan => "SCAN",
            Step::Saved => "SAVED",
        }
    }
}

impl FromStr for Step {
    type Err = MatrixError;

    fn from_str(s: &str) -> Result<Step, MatrixError> {
        Step::ALL.into_iter().find(|step| step.id() == s).ok_or_else(|| MatrixError::UnknownStep(s.to_string()))
    }
}

/// One column of the matrix: a step, or one sub-state of it
/// (`CALIBRATE.collecting`) where the step's sub-states differ.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Column {
    pub step: Step,
    pub sub: Option<String>,
}

impl FromStr for Column {
    type Err = MatrixError;

    fn from_str(s: &str) -> Result<Column, MatrixError> {
        let (step, sub) = match s.split_once('.') {
            Some((step, sub)) if is_snake_case(sub) => (step, Some(sub.to_string())),
            Some(_) => return Err(MatrixError::BadColumn(s.to_string())),
            None => (s, None),
        };
        Ok(Column { step: step.parse()?, sub })
    }
}

impl fmt::Display for Column {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.sub {
            Some(sub) => write!(f, "{}.{sub}", self.step.id()),
            None => f.write_str(self.step.id()),
        }
    }
}

/// What a cell says about a component in a step.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Expect {
    /// The component runs (it reacts to its input).
    On,
    /// The component does not run, even with its input in front of it.
    Off,
    /// The overlay is drawn.
    Drawn,
    /// The overlay is not drawn.
    Hidden,
    /// The value may not change in this step (the analysis size, the focus).
    Locked,
    /// The value may change.
    Allowed,
    /// A component-specific value (`CONTINUOUS`, `WRITTEN`, …).
    Value(String),
}

impl Expect {
    fn parse(keyword: &str) -> Expect {
        match keyword {
            "ON" => Expect::On,
            "OFF" => Expect::Off,
            "DRAWN" => Expect::Drawn,
            "HIDDEN" => Expect::Hidden,
            "LOCKED" => Expect::Locked,
            "ALLOWED" => Expect::Allowed,
            other => Expect::Value(other.to_string()),
        }
    }
}

/// One cell: the expectation and the spec's explanation of it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cell {
    pub expect: Expect,
    pub note: Option<String>,
}

impl FromStr for Cell {
    type Err = MatrixError;

    fn from_str(s: &str) -> Result<Cell, MatrixError> {
        let (keyword, note) = match s.split_once(NOTE_SEPARATOR) {
            Some((k, n)) => (k.trim(), Some(n.trim().to_string()).filter(|n| !n.is_empty())),
            None => (s.trim(), None),
        };
        if keyword.is_empty() {
            return Err(MatrixError::EmptyCell);
        }
        Ok(Cell { expect: Expect::parse(keyword), note })
    }
}

/// Who implements a row, and so whose tests check it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Owner {
    /// The core (`workflow.rs`): checked against the engine here.
    Core,
    /// The app: checked by the app's unit tests (`WorkflowMatrixTest`).
    App,
}

/// One component's row.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Row {
    /// The component's id, as the spec names it.
    pub component: String,
    pub owner: Owner,
    /// One cell per column of the matrix, in its order.
    pub cells: Vec<Cell>,
}

/// The whole matrix.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Matrix {
    pub columns: Vec<Column>,
    pub rows: Vec<Row>,
}

impl Matrix {
    /// The matrix in the specification `doc` (the text of docs/workflow.md).
    pub(crate) fn parse(doc: &str) -> Result<Matrix, MatrixError> {
        let start = doc.find(BEGIN).ok_or(MatrixError::NoMatrix)? + BEGIN.len();
        let len = doc[start..].find(END).ok_or(MatrixError::Unterminated)?;
        let mut lines = doc[start..start + len].lines().map(str::trim).filter(|l| !l.is_empty());

        let header = cells_of(lines.next().ok_or(MatrixError::NoHeader)?)?;
        let columns = header.iter().skip(1).map(|c| c.parse()).collect::<Result<Vec<Column>, _>>()?;
        if columns.is_empty() {
            return Err(MatrixError::NoHeader);
        }
        if let Some(dup) = columns.iter().enumerate().find_map(|(i, c)| columns[..i].contains(c).then_some(c)) {
            return Err(MatrixError::DuplicateColumn(dup.to_string()));
        }
        let rule = cells_of(lines.next().ok_or(MatrixError::NoHeader)?)?;
        if rule.len() != header.len() || !rule.iter().all(|c| is_rule(c)) {
            return Err(MatrixError::NoHeader);
        }

        let mut rows: Vec<Row> = Vec::new();
        for line in lines {
            let fields = cells_of(line)?;
            let (component, owner) = component_id(&fields[0])?;
            if fields.len() != header.len() {
                return Err(MatrixError::RowWidth { component, got: fields.len() - 1, want: columns.len() });
            }
            if rows.iter().any(|r| r.component == component) {
                return Err(MatrixError::DuplicateRow(component));
            }
            let cells = fields[1..]
                .iter()
                .zip(&columns)
                .map(|(f, col)| {
                    f.parse::<Cell>().map_err(|e| match e {
                        MatrixError::EmptyCell => MatrixError::MissingCell { component: component.clone(), column: col.to_string() },
                        e => e,
                    })
                })
                .collect::<Result<_, _>>()?;
            rows.push(Row { component, owner, cells });
        }
        if rows.is_empty() {
            return Err(MatrixError::NoRows);
        }
        Ok(Matrix { columns, rows })
    }

    /// Every cell with its component and column, row by row.
    pub(crate) fn cells(&self) -> impl Iterator<Item = (&str, &Column, &Cell)> {
        self.rows.iter().flat_map(move |r| self.columns.iter().zip(&r.cells).map(move |(c, cell)| (r.component.as_str(), c, cell)))
    }

    /// The cell of `component` in `column`.
    pub(crate) fn cell(&self, component: &str, column: &Column) -> Option<&Cell> {
        let i = self.columns.iter().position(|c| c == column)?;
        self.rows.iter().find(|r| r.component == component).map(|r| &r.cells[i])
    }
}

/// Why the matrix could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum MatrixError {
    NoMatrix,
    Unterminated,
    NoHeader,
    NoRows,
    NotATableRow(String),
    UnknownStep(String),
    BadColumn(String),
    DuplicateColumn(String),
    BadComponent(String),
    DuplicateRow(String),
    RowWidth { component: String, got: usize, want: usize },
    EmptyCell,
    MissingCell { component: String, column: String },
}

impl fmt::Display for MatrixError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MatrixError::NoMatrix => write!(f, "no `{BEGIN}` marker"),
            MatrixError::Unterminated => write!(f, "no `{END}` marker after `{BEGIN}`"),
            MatrixError::NoHeader => f.write_str("the matrix has no header row and rule"),
            MatrixError::NoRows => f.write_str("the matrix has no component rows"),
            MatrixError::NotATableRow(l) => write!(f, "not a table row: {l:?}"),
            MatrixError::UnknownStep(s) => write!(f, "unknown step {s:?}"),
            MatrixError::BadColumn(s) => write!(f, "bad column {s:?}: STEP or STEP.sub_state"),
            MatrixError::DuplicateColumn(s) => write!(f, "column {s} appears twice"),
            MatrixError::BadComponent(s) => write!(f, "bad component {s:?}: a snake_case id in backticks"),
            MatrixError::DuplicateRow(s) => write!(f, "component `{s}` appears twice"),
            MatrixError::RowWidth { component, got, want } => write!(f, "`{component}` has {got} cells, the header {want} columns"),
            MatrixError::EmptyCell => f.write_str("empty cell"),
            MatrixError::MissingCell { component, column } => write!(f, "`{component}` has no value in {column}"),
        }
    }
}

impl std::error::Error for MatrixError {}

/// The fields of a Markdown table row `| a | b |`, trimmed.
fn cells_of(line: &str) -> Result<Vec<String>, MatrixError> {
    let inner = line.strip_prefix('|').and_then(|l| l.strip_suffix('|')).ok_or_else(|| MatrixError::NotATableRow(line.to_string()))?;
    Ok(inner.split('|').map(|c| c.trim().to_string()).collect())
}

/// A header rule's field: `---`, `:--`, `:-:`, `--:`.
fn is_rule(field: &str) -> bool {
    let dashes = field.trim_start_matches(':').trim_end_matches(':');
    !dashes.is_empty() && dashes.chars().all(|c| c == '-')
}

/// The id in a row's first field and who owns the row:
/// `` `laser_detector` `` or `` `af_mode` *(app)* ``.
fn component_id(field: &str) -> Result<(String, Owner), MatrixError> {
    let (id, owner) = match field.strip_suffix(APP_MARK) {
        Some(id) => (id.trim_end(), Owner::App),
        None => (field, Owner::Core),
    };
    id.strip_prefix('`')
        .and_then(|f| f.strip_suffix('`'))
        .filter(|id| is_snake_case(id))
        .map(|id| (id.to_string(), owner))
        .ok_or_else(|| MatrixError::BadComponent(field.to_string()))
}

fn is_snake_case(s: &str) -> bool {
    s.starts_with(|c: char| c.is_ascii_lowercase()) && s.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOC: &str = "\
# Spec

## 9. Step × component matrix

<!-- matrix:begin -->
| Component | BOARD | CALIBRATE.collecting | CALIBRATE.solving | SCAN |
|---|---|:-:|---|---|
| `laser_detector` | OFF | OFF — a stripe would go into K | OFF | ON |
| `analysis_size` | ALLOWED | LOCKED | LOCKED — the views' pixels | ALLOWED |
| `af_mode` *(app)* | CONTINUOUS | LOCKED | LOCKED | AUTO ≤ 4 ms — until Leon decides |
<!-- matrix:end -->

Text after.
";

    fn column(s: &str) -> Column {
        s.parse().unwrap()
    }

    #[test]
    fn reads_columns_rows_and_cells() {
        let m = Matrix::parse(DOC).unwrap();
        assert_eq!(m.columns.len(), 4);
        assert_eq!(m.columns[1], Column { step: Step::Calibrate, sub: Some("collecting".into()) });
        assert_eq!(m.columns[3], Column { step: Step::Scan, sub: None });
        assert_eq!(m.rows.iter().map(|r| r.component.as_str()).collect::<Vec<_>>(), ["laser_detector", "analysis_size", "af_mode"]);
        let c = m.cell("laser_detector", &column("CALIBRATE.collecting")).unwrap();
        assert_eq!(c.expect, Expect::Off);
        assert_eq!(c.note.as_deref(), Some("a stripe would go into K"));
        assert_eq!(m.cell("af_mode", &column("BOARD")).unwrap().expect, Expect::Value("CONTINUOUS".into()));
        assert_eq!(m.cell("af_mode", &column("SCAN")).unwrap().expect, Expect::Value("AUTO ≤ 4 ms".into()));
        assert_eq!(m.rows.iter().map(|r| r.owner).collect::<Vec<_>>(), [Owner::Core, Owner::Core, Owner::App]);
        assert_eq!(m.cell("analysis_size", &column("SCAN")).unwrap().expect, Expect::Allowed);
        assert_eq!(m.cells().count(), 12);
        assert!(m.cell("laser_detector", &column("FOCUS")).is_none());
    }

    #[test]
    fn a_missing_matrix_is_an_error() {
        assert_eq!(Matrix::parse("# Spec\n"), Err(MatrixError::NoMatrix));
        assert_eq!(Matrix::parse(BEGIN), Err(MatrixError::Unterminated));
    }

    #[test]
    fn every_malformed_part_is_named() {
        let with_table = |table: &str| Matrix::parse(&format!("{BEGIN}\n{table}\n{END}"));
        assert_eq!(with_table("| C | BORD |\n|---|---|\n| `a` | ON |"), Err(MatrixError::UnknownStep("BORD".into())));
        assert_eq!(with_table("| C | SCAN.Running |\n|---|---|\n| `a` | ON |"), Err(MatrixError::BadColumn("SCAN.Running".into())));
        assert_eq!(with_table("| C | SCAN | SCAN |\n|---|---|---|\n| `a` | ON | ON |"), Err(MatrixError::DuplicateColumn("SCAN".into())));
        assert_eq!(with_table("| C | SCAN |\n|---|---|\n| laser | ON |"), Err(MatrixError::BadComponent("laser".into())));
        assert_eq!(with_table("| C | SCAN |\n|---|---|\n| `a` (app) | ON |"), Err(MatrixError::BadComponent("`a` (app)".into())));
        assert_eq!(with_table("| C | SCAN |\n|---|---|\n| `a` | ON |\n| `a` | OFF |"), Err(MatrixError::DuplicateRow("a".into())));
        assert_eq!(
            with_table("| C | SCAN | BOARD |\n|---|---|---|\n| `a` | ON |"),
            Err(MatrixError::RowWidth { component: "a".into(), got: 1, want: 2 })
        );
        assert_eq!(
            with_table("| C | SCAN |\n|---|---|\n| `a` |  |"),
            Err(MatrixError::MissingCell { component: "a".into(), column: "SCAN".into() })
        );
        assert_eq!(with_table("| C | SCAN |\n| `a` | ON |"), Err(MatrixError::NoHeader));
        assert_eq!(with_table("| C | SCAN |\n|---|---|"), Err(MatrixError::NoRows));
        assert_eq!(with_table("| C | SCAN |\n|---|---|\n`a` ON"), Err(MatrixError::NotATableRow("`a` ON".into())));
    }
}
