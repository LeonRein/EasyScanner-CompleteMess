//! Field tape tools (docs/field-tape.md).
//!
//! ```text
//! tape summary <tape-dir>          the summary (written anew from the records)
//! tape timeline <tape-dir>         every event, one a line
//! tape replay <tape-dir> [--work <dir>] [--summary]
//!     play the tape through this build's engine and compare with the phone;
//!     --summary also prints the replay's own summary. Fails when a pixel
//!     slot differs.
//! tape trim <tape-dir> <out-dir> (--mark N | --frames FIRST LAST) [--every K]
//!     cut a tape down to a mark's clip or a frame window, keeping every
//!     K-th frame's pixels: the start of a regression case
//! tape corpus <corpus-dir> [--update]
//!     check every case of a regression corpus (a directory per case) against its
//!     expectations; --update writes this build's results as the new ones
//! ```
//!
//! An exported tape is a zip: unzip it first. Run with
//! `cargo run --release -p easyscanner-core --features field-tape --bin tape -- …`
//! (the engine needs a host OpenCV, see README → Toolchain).

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use easyscanner_core::tape::corpus;
use easyscanner_core::tape::replay::{default_work_dir, replay};
use scan_algo::tape::Tape;
use scan_algo::tape::summary::summary;
use scan_algo::tape::timeline::{clock, timeline};
use scan_algo::tape::trim::{self, Window};

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |args: &mut Vec<String>, name: &str| {
        let n = args.len();
        args.retain(|a| a != name);
        args.len() != n
    };
    let value = |args: &mut Vec<String>, name: &str| {
        let i = args.iter().position(|a| a == name)?;
        let v = args.get(i + 1).cloned()?;
        args.drain(i..=i + 1);
        Some(v)
    };
    let result = match args.first().map(String::as_str) {
        Some("summary") => open(&args).map(|t| {
            print!("{}", summary(&t));
            true
        }),
        Some("timeline") => open(&args).map(|t| {
            for e in timeline(&t) {
                println!("{}  {}", clock(e.t_ms), e.what);
            }
            true
        }),
        Some("replay") => {
            let with_summary = flag(&mut args, "--summary");
            let work = value(&mut args, "--work").map(PathBuf::from);
            open(&args).and_then(|t| {
                let work = work.unwrap_or_else(|| default_work_dir(&t.dir));
                let r = replay(&t, &work)?;
                print!("{}", r.report());
                if with_summary {
                    print!("\n{}", summary(&r.tape));
                }
                Ok(r.pixels_agree())
            })
        }
        Some("trim") => trim(&mut args, value),
        Some("corpus") => {
            let update = flag(&mut args, "--update");
            match args.get(1) {
                Some(dir) => corpus::check(Path::new(dir), update).map(|report| {
                    print!("{}", report.text());
                    report.passed()
                }),
                None => Err("tape corpus <corpus-dir> [--update]".into()),
            }
        }
        _ => Err("usage: tape summary|timeline|replay|corpus … (see the source's docs)".into()),
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::from(2)
        }
    }
}

fn trim(args: &mut Vec<String>, value: impl Fn(&mut Vec<String>, &str) -> Option<String>) -> Result<bool, String> {
    let every = value(args, "--every").map(|k| k.parse::<u64>().map_err(|e| format!("--every: {e}"))).transpose()?.unwrap_or(1);
    let mark = value(args, "--mark").map(|m| m.parse::<u32>().map_err(|e| format!("--mark: {e}"))).transpose()?;
    let frames = match args.iter().position(|a| a == "--frames") {
        Some(i) => {
            let seq = |k: usize| args.get(i + k).ok_or("--frames FIRST LAST")?.parse::<u64>().map_err(|e| format!("--frames: {e}"));
            let range = (seq(1)?, seq(2)?);
            args.drain(i..=i + 2);
            Some(range)
        }
        None => None,
    };
    let tape = open(args)?;
    let out = args.get(2).ok_or("tape trim <tape-dir> <out-dir> …")?;
    let window = match (mark, frames) {
        (Some(id), None) => Window { every, ..Window::of_mark(&tape, id).ok_or(format!("mark {id} has no clip on this tape"))? },
        (None, Some((first_seq, last_seq))) => Window { first_seq, last_seq, every },
        _ => return Err("give --mark N or --frames FIRST LAST".into()),
    };
    trim::trim(&tape, window, Path::new(out)).map_err(|e| e.to_string())?;
    let size = trim::size_on_disk(Path::new(out)).map_err(|e| e.to_string())?;
    println!("{out}: {:.1} MB", size as f64 / 1e6);
    Ok(true)
}

fn open(args: &[String]) -> Result<Tape, String> {
    let dir = args.get(1).ok_or("which tape? (its directory)")?;
    Tape::open(Path::new(dir)).map_err(|e| e.to_string())
}
