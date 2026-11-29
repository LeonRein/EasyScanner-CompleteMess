//! Cut a tape down to a window of frames, so a real recording can become a
//! small, fixed regression case (`tape trim`).
//!
//! Privacy: a real recording's pixels (clip frames, thumbnails) may show
//! the user's home, and a case goes into the public repository. So a trim
//! keeps pixels only of a simulated tape ([`super::Header::is_simulated`]); a real
//! one becomes an image-free case of its records alone.

use std::fs;
use std::io;
use std::path::Path;

use super::{ClipInfo, Record, TAPE_FILE, Tape, clip_frame_path};

/// Which part of a tape to keep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Window {
    pub first_seq: u64,
    pub last_seq: u64,
    /// Keep the pixels of every `every`-th frame only (1: all).
    pub every: u64,
}

impl Window {
    /// The frames of mark `id`'s clip.
    pub fn of_mark(tape: &Tape, id: u32) -> Option<Window> {
        let clip = tape.marks().find(|m| m.id == id)?.clip?;
        let c = tape.clips().find(|c| c.id == clip)?;
        Some(Window { first_seq: c.first_seq, last_seq: c.last_seq, every: 1 })
    }
}

/// Write the part of `tape` in `window` as a new tape in `out` (which must
/// not exist). The header starts it from the configuration in force at the
/// window's first frame; the records in the window are kept as they are,
/// and the pixels only of a simulated tape (see the module's docs).
pub fn trim(tape: &Tape, window: Window, out: &Path) -> io::Result<()> {
    if out.exists() {
        return Err(io::Error::new(io::ErrorKind::AlreadyExists, format!("{} exists", out.display())));
    }
    let every = window.every.max(1);
    let mut header = tape.header.clone();
    let mut kept = Vec::new();
    let mut inside = false;
    for r in &tape.records {
        if let Record::Frame(f) = r {
            inside = (window.first_seq..=window.last_seq).contains(&f.seq);
            if f.seq > window.last_seq {
                break;
            }
        }
        match r {
            // before the window, only the configuration in force matters
            Record::Configure { json, .. } if !inside && kept.is_empty() => header.config = Some(json.clone()),
            Record::Clip(_) | Record::End(_) => {}
            other if inside => kept.push(other.clone()),
            _ => {}
        }
    }
    let pixels = if tape.header.is_simulated() { tape.clip_frames() } else { Default::default() };
    fs::create_dir_all(out)?;
    let mut clip = ClipInfo { id: 1, first_seq: window.first_seq, last_seq: window.first_seq, frames: 0 };
    for seq in (window.first_seq..=window.last_seq).filter(|s| (s - window.first_seq).is_multiple_of(every)) {
        if let Some(src) = pixels.get(&seq) {
            let dst = clip_frame_path(out, clip.id, seq);
            fs::create_dir_all(dst.parent().expect("a clip directory"))?;
            fs::copy(src, dst)?;
            clip.last_seq = seq;
            clip.frames += 1;
        }
    }
    // marks keep their ids; their clip is the trimmed one
    for r in &mut kept {
        if let Record::Mark(m) = r {
            m.clip = m.clip.map(|_| clip.id);
        }
    }
    if clip.frames > 0 {
        kept.push(Record::Clip(clip));
    }
    let mut text = serde_json::to_string(&Record::Header(Box::new(header)))? + "\n";
    for r in &kept {
        text += &(serde_json::to_string(r)? + "\n");
    }
    fs::write(out.join(TAPE_FILE), text)
}

/// Bytes of all files under `dir`.
pub fn size_on_disk(dir: &Path) -> io::Result<u64> {
    let mut total = 0;
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let meta = entry.metadata()?;
        total += if meta.is_dir() { size_on_disk(&entry.path())? } else { meta.len() };
    }
    Ok(total)
}

#[cfg(test)]
mod tests {
    use super::super::tests::{frame, header, text};
    use super::super::{Header, Mark, MarkCause};
    use super::*;

    fn simulated() -> Header {
        Header { app: serde_json::json!({ "source": Header::SIMULATION }), ..header() }
    }

    #[test]
    fn keeps_the_window_its_pixels_and_the_configuration_in_force() {
        let src = std::env::temp_dir().join(format!("es-trim-src-{}", std::process::id()));
        let out = std::env::temp_dir().join(format!("es-trim-out-{}", std::process::id()));
        let _ = fs::remove_dir_all(&src);
        let _ = fs::remove_dir_all(&out);
        let mut records = vec![Record::Configure { t_ms: 0.0, json: "{\"a\":1}".into() }];
        records.extend((0..10).map(|i| frame(i, [1.0; 6])));
        records.push(Record::Mark(Mark { id: 4, t_ms: 500.0, seq: 9, cause: MarkCause::User { note: String::new() }, clip: Some(2) }));
        records.push(Record::Configure { t_ms: 510.0, json: "{\"a\":2}".into() });
        records.extend((10..20).map(|i| frame(i, [1.0; 6])));
        records.push(Record::Clip(ClipInfo { id: 2, first_seq: 6, last_seq: 13, frames: 8 }));
        fs::create_dir_all(&src).unwrap();
        fs::write(src.join(TAPE_FILE), text(&simulated(), &records)).unwrap();
        for seq in 6..=13 {
            let p = clip_frame_path(&src, 2, seq);
            fs::create_dir_all(p.parent().unwrap()).unwrap();
            fs::write(p, b"png").unwrap();
        }
        let tape = Tape::open(&src).unwrap();
        let window = Window { every: 2, ..Window::of_mark(&tape, 4).unwrap() };
        trim(&tape, window, &out).unwrap();
        let cut = Tape::open(&out).unwrap();
        assert_eq!(cut.frames().map(|f| f.seq).collect::<Vec<_>>(), (6..=13).collect::<Vec<_>>());
        assert_eq!(cut.header.config.as_deref(), Some("{\"a\":1}"));
        assert_eq!(cut.clip_frames().keys().copied().collect::<Vec<_>>(), vec![6, 8, 10, 12]);
        assert_eq!(cut.marks().next().unwrap().clip, Some(1));
        assert!(cut.records.iter().any(|r| matches!(r, Record::Configure { json, .. } if json == "{\"a\":2}")));
        let _ = fs::remove_dir_all(&out);
        // the same frames from a phone: the records only, never a pixel
        fs::write(src.join(TAPE_FILE), text(&header(), &records)).unwrap();
        trim(&Tape::open(&src).unwrap(), window, &out).unwrap();
        let cut = Tape::open(&out).unwrap();
        assert_eq!(cut.frames().count(), 8);
        assert!(cut.clip_frames().is_empty());
        assert!(!out.join(super::super::CLIPS_DIR).exists());
        let _ = fs::remove_dir_all(&src);
        let _ = fs::remove_dir_all(&out);
    }
}
