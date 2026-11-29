//! The field tape end to end: a session recorded through the bridge, as the
//! app does it, then replayed through a fresh engine, trimmed into a
//! regression case and checked as one.

use std::fs;
use std::path::Path;

use scan_algo::imu::GyroSample;
use scan_algo::rolling::RowClock;
use scan_algo::tape::{MarkCause, Record, Tape, summary::summary, trim};

use super::{FRAME_NS, Renderer, advance, configure_json, pose, truth_k, truth_plane};
use crate::bridge::Bridge;
use crate::engine::cmd;
use crate::tape::corpus;
use crate::tape::replay::replay;

/// A short session: the board from a few sides, a laser line, gyro
/// samples, the calibration started, an app event and a mark; every frame's
/// pixels end up in the mark's clip.
fn record_session(root: &Path) -> std::path::PathBuf {
    let k = truth_k();
    let engine_dir = root.join("engine");
    fs::create_dir_all(&engine_dir).unwrap();
    // a saved file the replay must start from
    fs::write(engine_dir.join("note.json"), "{\"saved\":true}").unwrap();
    let mut b = Bridge::new(engine_dir).unwrap();
    b.configure(&configure_json(k, "", "")).unwrap();
    let settings = r#"{"app":{"build":"e2e","source":"simulation"},"settings":{"pre_s":10,"post_s":10,"thumb_every_s":0.2}}"#;
    let dir = b.tap().start(&root.join("tapes"), settings).unwrap();
    b.tap().note(r#"{"type":"step","step":"CALIBRATE"}"#).unwrap();
    let r = Renderer::new();
    for i in 0..24 {
        let f = i as f64;
        let p = pose(450.0 + 10.0 * f, 0.25 * (f * 0.5).sin(), 0.2 * (f * 0.3).cos(), 0.1 * f, [0.0, 0.0]);
        let laser = (i >= 12).then(truth_plane);
        let yuv = r.render(&k, &p, laser);
        let ts = advance(FRAME_NS);
        b.push_gyro(&[GyroSample { t_ns: ts - 5_000_000, rate: [0.01 * f, 0.0, -0.02] }]);
        let clock = RowClock { start_ns: ts, readout_ns: 0, exposure_ns: 4_000_000, height: yuv.h as f64 };
        b.process(&yuv.frame(), clock).unwrap();
        b.clear_events();
        if i == 4 {
            b.command(cmd::CALIB_START, "");
            b.messages();
        }
        if i == 6 {
            b.tap().mark(MarkCause::User { note: "looks wrong".into() }).unwrap();
        }
    }
    b.tap().finish("test over").unwrap();
    dir
}

#[test]
fn a_recorded_session_replays_frame_for_frame_and_becomes_a_regression_case() {
    let root = Path::new("./e2e_tape");
    let _ = fs::remove_dir_all(root);
    let dir = record_session(root);

    let tape = Tape::open(&dir).unwrap();
    assert!(!tape.cut_off);
    assert_eq!(tape.header.frames_before, 0);
    assert_eq!(tape.header.snapshot.get("note.json").map(String::as_str), Some("{\"saved\":true}"));
    assert_eq!(tape.frames().count(), 24);
    let clip = tape.clips().next().expect("the mark's clip");
    assert_eq!((clip.first_seq, clip.last_seq, clip.frames), (0, 23, 24));
    assert_eq!(tape.clip_frames().len(), 24, "every clip frame is on disk");
    assert!(tape.thumb_path(0).is_file());
    assert!(tape.records.iter().any(|r| matches!(r, Record::Command { code, .. } if *code == cmd::CALIB_START)));
    let md = fs::read_to_string(dir.join(scan_algo::tape::SUMMARY_FILE)).unwrap();
    assert_eq!(md, summary(&tape));
    assert!(md.contains("### Mark 1 at") && md.contains("marked by the user: looks wrong"), "{md}");
    assert!(md.contains("cmd CALIB_START"), "{md}");

    // the same engine on the same frames says the same, slot for slot
    let replayed = replay(&tape, &root.join("replay")).unwrap();
    assert_eq!((replayed.frames, replayed.replayed), (24, 24));
    assert!(replayed.errors.is_empty(), "{:?}", replayed.errors);
    assert!(replayed.all_agree(), "{}", replayed.report());
    assert!(replayed.replies.is_empty(), "{}", replayed.report());
    let lasers = replayed.slots.iter().find(|s| s.slot == "LASER_POINTS").unwrap();
    assert_eq!(lasers.compared, 24);

    // trimmed to a few frames, it is a corpus case that holds its baseline
    let corpus_dir = root.join("corpus");
    let case = corpus_dir.join("laser-appears");
    trim::trim(&tape, trim::Window { first_seq: 10, last_seq: 15, every: 1 }, &case).unwrap();
    fs::write(
        case.join("case.json"),
        r#"{"about":"synthetic: the laser line appears at frame 12",
            "checks":[{"check":"slot_share","slot":"DETECTED","min":1,"share":1},
                      {"check":"slot_share","slot":"LASER_POINTS","frames":[12,15],"min":100,"share":1}]}"#,
    )
    .unwrap();
    let first = corpus::check(&corpus_dir, true).unwrap();
    assert!(first.passed(), "{}", first.text());
    let again = corpus::check(&corpus_dir, false).unwrap();
    assert!(again.passed(), "{}", again.text());
    assert_eq!(again.cases[0].replayed, 6);

    // a changed baseline fails the case
    let baseline = case.join("baseline.json");
    let text = fs::read_to_string(&baseline).unwrap();
    let mut b: serde_json::Value = serde_json::from_str(&text).unwrap();
    b["frames"]["12"][1] = serde_json::json!(3.0);
    fs::write(&baseline, b.to_string()).unwrap();
    let changed = corpus::check(&corpus_dir, false).unwrap();
    assert!(!changed.passed());
    assert!(changed.text().contains("frame 12: N_CORNERS"), "{}", changed.text());

    // the same case claimed as a phone's recording: its images may not be
    // in the corpus at all (privacy)
    let file = case.join(scan_algo::tape::TAPE_FILE);
    let text = fs::read_to_string(&file).unwrap();
    let (first, rest) = text.split_once('\n').unwrap();
    let mut header: serde_json::Value = serde_json::from_str(first).unwrap();
    header["app"] = serde_json::json!({ "build": "debug", "model": "Pixel" });
    fs::write(&file, format!("{header}\n{rest}")).unwrap();
    let real = corpus::check(&corpus_dir, false).unwrap();
    assert!(!real.passed());
    assert!(real.text().contains("privacy"), "{}", real.text());
    let _ = fs::remove_dir_all(root);
}

#[test]
fn a_tape_started_late_says_so_and_a_full_clip_budget_marks_without_pixels() {
    let k = truth_k();
    let root = Path::new("./e2e_tape_late");
    let _ = fs::remove_dir_all(root);
    let engine_dir = root.join("engine");
    fs::create_dir_all(&engine_dir).unwrap();
    let mut b = Bridge::new(engine_dir).unwrap();
    b.configure(&configure_json(k, "", "")).unwrap();
    let r = Renderer::new();
    let yuv = r.render(&k, &pose(500.0, 0.1, 0.1, 0.0, [0.0, 0.0]), None);
    let clock = |ts| RowClock { start_ns: ts, readout_ns: 0, exposure_ns: 0, height: yuv.h as f64 };
    for _ in 0..3 {
        b.process(&yuv.frame(), clock(advance(FRAME_NS))).unwrap();
    }
    let dir = b.tap().start(&root.join("tapes"), r#"{"settings":{"max_clips":1,"pre_s":0.05,"post_s":0.05}}"#).unwrap();
    for i in 0..8 {
        b.process(&yuv.frame(), clock(advance(FRAME_NS))).unwrap();
        if i == 1 || i == 5 {
            b.tap().mark(MarkCause::User { note: String::new() }).unwrap();
        }
    }
    drop(b); // the engine closing finishes the tape
    let tape = Tape::open(&dir).unwrap();
    assert_eq!(tape.header.frames_before, 3);
    assert!(tape.header.config.is_some(), "the configuration in force is in the header");
    let marks: Vec<_> = tape.marks().map(|m| m.clip).collect();
    assert_eq!(marks, vec![Some(1), None]);
    assert_eq!(tape.end().unwrap().reason, "the engine closed");
    let _ = fs::remove_dir_all(root);
}
