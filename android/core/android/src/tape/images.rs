//! The tape's pixel files: grey PNGs written off the frame thread, and read
//! back for a replay.

use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

/// An 8-bit grey image, rows packed.
pub struct Gray {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
}

/// Write `img` as a grey PNG, fast rather than small: camera noise leaves
/// little for a slow compressor to find.
pub fn write_png(path: &Path, img: &Gray) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut png = png::Encoder::new(BufWriter::new(File::create(path)?), img.width, img.height);
    png.set_color(png::ColorType::Grayscale);
    png.set_depth(png::BitDepth::Eight);
    png.set_compression(png::Compression::Fast);
    png.set_filter(png::FilterType::Sub);
    let mut writer = png.write_header().map_err(io::Error::other)?;
    writer.write_image_data(&img.pixels).map_err(io::Error::other)?;
    writer.finish().map_err(io::Error::other)
}

/// Read a grey 8-bit PNG.
pub fn read_png(path: &Path) -> io::Result<Gray> {
    let decoder = png::Decoder::new(BufReader::new(File::open(path)?));
    let mut reader = decoder.read_info().map_err(io::Error::other)?;
    let info = reader.info();
    if info.color_type != png::ColorType::Grayscale || info.bit_depth != png::BitDepth::Eight {
        return Err(io::Error::new(io::ErrorKind::InvalidData, format!("{}: not an 8-bit grey PNG", path.display())));
    }
    let (width, height) = (info.width, info.height);
    let mut pixels = vec![0; reader.output_buffer_size()];
    let frame = reader.next_frame(&mut pixels).map_err(io::Error::other)?;
    pixels.truncate(frame.buffer_size());
    Ok(Gray { width, height, pixels })
}

/// The luma plane (`width` × `height`, rows `stride` apart) scaled down by
/// `factor`, each output pixel the mean of its block.
pub fn thumbnail(luma: &[u8], stride: usize, (width, height): (usize, usize), factor: usize) -> Gray {
    let factor = factor.max(1);
    let (tw, th) = (width / factor, height / factor);
    let mut sums = vec![0u32; tw];
    let mut pixels = Vec::with_capacity(tw * th);
    let area = (factor * factor) as u32;
    for ty in 0..th {
        sums.fill(0);
        for y in ty * factor..(ty + 1) * factor {
            let row = &luma[y * stride..y * stride + tw * factor];
            for (sum, block) in sums.iter_mut().zip(row.chunks_exact(factor)) {
                *sum += block.iter().map(|&p| u32::from(p)).sum::<u32>();
            }
        }
        pixels.extend(sums.iter().map(|s| ((s + area / 2) / area) as u8));
    }
    Gray { width: tw as u32, height: th as u32, pixels }
}

/// A file for the writer threads.
pub struct Job {
    pub path: PathBuf,
    pub image: Gray,
}

/// What the writer threads did.
#[derive(Debug, Default)]
pub struct WriterReport {
    pub written: u32,
    pub failed: u32,
    /// Jobs refused because the writers were too far behind.
    pub dropped: u32,
    pub first_error: Option<String>,
}

/// Encodes and writes PNGs on background threads, so the frame thread only
/// copies pixels. Its queue is bounded: when the writers fall behind, a job
/// is dropped (and counted) rather than growing memory without end.
pub struct ImageWriter {
    queue: Option<SyncSender<Job>>,
    threads: Vec<JoinHandle<WriterReport>>,
    dropped: u32,
}

impl ImageWriter {
    pub fn new(threads: usize, capacity: usize) -> ImageWriter {
        let (queue, jobs) = mpsc::sync_channel::<Job>(capacity);
        let jobs = Arc::new(Mutex::new(jobs));
        let threads = (0..threads.max(1))
            .map(|i| {
                let jobs = Arc::clone(&jobs);
                std::thread::Builder::new().name(format!("es-tape-{i}")).spawn(move || work(&jobs)).expect("a writer thread")
            })
            .collect();
        ImageWriter { queue: Some(queue), threads, dropped: 0 }
    }

    /// Queue `job`; `false` when it was dropped.
    pub fn submit(&mut self, job: Job) -> bool {
        let Some(queue) = &self.queue else { return false };
        match queue.try_send(job) {
            Ok(()) => true,
            Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) => {
                self.dropped += 1;
                false
            }
        }
    }

    /// Write what is queued, then stop the threads.
    pub fn finish(mut self) -> WriterReport {
        self.queue = None;
        let mut total = WriterReport { dropped: self.dropped, ..WriterReport::default() };
        for t in self.threads.drain(..) {
            let r = t.join().unwrap_or_else(|_| WriterReport {
                failed: 1,
                first_error: Some("a writer thread panicked".into()),
                ..Default::default()
            });
            total.written += r.written;
            total.failed += r.failed;
            total.first_error = total.first_error.or(r.first_error);
        }
        total
    }
}

fn work(jobs: &Mutex<Receiver<Job>>) -> WriterReport {
    let mut report = WriterReport::default();
    loop {
        // the lock is held only to take a job, not while encoding it
        let job = match jobs.lock() {
            Ok(rx) => rx.recv(),
            Err(_) => break,
        };
        let Ok(job) = job else { break };
        match write_png(&job.path, &job.image) {
            Ok(()) => report.written += 1,
            Err(e) => {
                report.failed += 1;
                report.first_error.get_or_insert_with(|| format!("{}: {e}", job.path.display()));
            }
        }
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_png_round_trips_and_a_thumbnail_averages_blocks() {
        let dir = std::env::temp_dir().join(format!("es-tape-images-{}", std::process::id()));
        let img = Gray { width: 6, height: 4, pixels: (0..24).map(|i| i * 10).collect() };
        let path = dir.join("a/b.png");
        write_png(&path, &img).unwrap();
        let back = read_png(&path).unwrap();
        assert_eq!((back.width, back.height, back.pixels), (6, 4, img.pixels.clone()));
        // stride 8: two bytes of padding per row are ignored
        let padded: Vec<u8> = img.pixels.chunks(6).flat_map(|r| r.iter().copied().chain([255, 255])).collect();
        let t = thumbnail(&padded, 8, (6, 4), 2);
        assert_eq!((t.width, t.height), (3, 2));
        // the top-left block holds 0, 10, 60 and 70
        assert_eq!(t.pixels[0], 35);
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn the_writer_writes_everything_queued_before_it_finishes() {
        let dir = std::env::temp_dir().join(format!("es-tape-writer-{}", std::process::id()));
        let mut w = ImageWriter::new(2, 16);
        for i in 0..10 {
            assert!(w.submit(Job { path: dir.join(format!("{i}.png")), image: Gray { width: 4, height: 4, pixels: vec![i; 16] } }));
        }
        let r = w.finish();
        assert_eq!((r.written, r.failed, r.dropped), (10, 0, 0));
        assert_eq!(read_png(&dir.join("7.png")).unwrap().pixels, vec![7; 16]);
        let _ = fs::remove_dir_all(dir);
    }
}
