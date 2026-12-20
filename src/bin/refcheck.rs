//! Finds the cells in a recording from a LibreFronthaul board's receive ring
//! and says when each one's frames start on that board's sample clock, and
//! how far each is from where the board is tuned. Two cells in one recording
//! can then be compared: how far apart their frames are, and their carriers.
//!
//! usage: `refcheck FILE [SSB_OFFSET]`

use std::collections::BTreeMap;
use std::process::ExitCode;

use nrwave::phy::search::Search;
use nrwave::radio::{Sample, MAX_BURST};

/// A record of the dump: the number of the block, then its samples, one byte
/// each for I and Q.
const BLOCK_SAMPLES: usize = 480;
const RECORD: usize = 8 + 2 * BLOCK_SAMPLES;
/// Samples in a frame of 10 ms.
const FRAME: i64 = 76_800;
/// Least share of a window's energy for a primary signal searched alone: a
/// cell under a stronger one on the same symbols has little of it.
const WEAK: u16 = 100;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(file) = args.first() else {
        eprintln!("usage: refcheck FILE [SSB_OFFSET]");
        return ExitCode::from(2);
    };
    let ssb_offset = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(-10);
    let Ok(bytes) = std::fs::read(file) else {
        eprintln!("cannot read {file}");
        return ExitCode::FAILURE;
    };
    // The ring is written round and round: the blocks are put in order, and
    // the longest run without a gap is taken.
    let mut blocks: Vec<(u64, &[u8])> = bytes
        .chunks_exact(RECORD)
        .map(|r| (u64::from_le_bytes(r[..8].try_into().expect("eight bytes")), &r[8..]))
        .collect();
    blocks.sort_by_key(|b| b.0);
    let mut best = 0..0;
    let mut start = 0;
    for i in 1..=blocks.len() {
        if i == blocks.len() || blocks[i].0 != blocks[i - 1].0 + 1 {
            if i - start > best.len() {
                best = start..i;
            }
            start = i;
        }
    }
    let run = &blocks[best];
    let Some(first) = run.first() else {
        eprintln!("no blocks");
        return ExitCode::FAILURE;
    };
    let base = first.0 as i64 * BLOCK_SAMPLES as i64;
    // The receiver leaves a constant in both parts, which can be larger than
    // a weak cell: it is taken off.
    let raw: Vec<(i32, i32)> =
        run.iter().flat_map(|b| b.1.chunks_exact(2)).map(|iq| (iq[0] as i8 as i32, iq[1] as i8 as i32)).collect();
    let count = raw.len().max(1) as i64;
    let mean = (
        raw.iter().map(|s| s.0 as i64).sum::<i64>() * 128 / count,
        raw.iter().map(|s| s.1 as i64).sum::<i64>() * 128 / count,
    );
    let part = |v: i32, mean: i64| (v as i64 * 128 - mean).clamp(i16::MIN as i64, i16::MAX as i64) as i16;
    let samples: Vec<Sample> = raw.iter().map(|s| Sample::new(part(s.0, mean.0), part(s.1, mean.1))).collect();
    let loudest = raw.iter().map(|s| s.0.unsigned_abs().max(s.1.unsigned_abs())).max().unwrap_or(0);
    let power = raw.iter().map(|s| (s.0 * s.0 + s.1 * s.1) as i64).sum::<i64>() / count;
    println!(
        "{} blocks in a row from block {}, {} samples, loudest {loudest} of 127, mean power {power}, constant {}/{}",
        run.len(),
        first.0,
        samples.len(),
        mean.0 / 128,
        mean.1 / 128
    );

    let mut search = Search::new(ssb_offset);
    // For each cell: when its frame 0 began, by each block that was found,
    // and how far it is from the tuning.
    let mut cells: BTreeMap<u16, Vec<(i64, i32, u16, u16)>> = BTreeMap::new();
    for at in (0..samples.len().saturating_sub(MAX_BURST)).step_by(MAX_BURST / 4) {
        if let Some(cell) = search.in_recording(&samples[at..at + MAX_BURST]) {
            let frame_start = base + at as i64 + cell.frame_start as i64;
            let epoch = frame_start - cell.broadcast.frame as i64 * FRAME;
            cells.entry(cell.pci.get()).or_default().push((
                epoch,
                cell.frequency_offset_hz,
                cell.quality,
                cell.broadcast.frame,
            ));
        }
    }
    let mut epochs = Vec::new();
    for (pci, found) in &cells {
        let mut starts: Vec<i64> = found.iter().map(|f| f.0).collect();
        starts.sort_unstable();
        let mut offsets: Vec<i32> = found.iter().map(|f| f.1).collect();
        offsets.sort_unstable();
        let (epoch, offset) = (starts[starts.len() / 2], offsets[offsets.len() / 2]);
        let quality = found.iter().map(|f| f.2).max().unwrap_or(0);
        println!(
            "pci={pci} found={} frame0_at={epoch} spread={} offset_hz={offset} offsets={}..{} quality={quality} frame={}",
            found.len(),
            starts[starts.len() - 1] - starts[0],
            offsets[0],
            offsets[offsets.len() - 1],
            found[0].3,
        );
        epochs.push((*pci, epoch, offset));
    }
    // Primary signals of both cells in the same recording, each searched for
    // alone: this still works when the blocks lie on top of each other, which
    // is when the cells are aligned and the broadcast channels collide.
    let mut pairs: Vec<(i64, i32)> = Vec::new();
    let debug = std::env::var_os("REFCHECK_DEBUG").is_some();
    let (nid2_a, nid2_b) = (1u16, 2u16);
    for at in (0..samples.len().saturating_sub(MAX_BURST)).step_by(MAX_BURST / 4) {
        let window = &samples[at..at + MAX_BURST];
        if debug {
            eprintln!(
                "at {at}: nid2 1 {:?}, nid2 2 {:?}",
                search.primary(window, nid2_a, WEAK),
                search.primary(window, nid2_b, WEAK)
            );
        }
        if let (Some(a), Some(b)) = (search.primary(window, nid2_a, WEAK), search.primary(window, nid2_b, WEAK)) {
            pairs.push((b.0 as i64 - a.0 as i64, b.1 - a.1));
        }
    }
    if !pairs.is_empty() {
        let mut apart: Vec<i64> = pairs.iter().map(|p| p.0).collect();
        apart.sort_unstable();
        let mut hz: Vec<i32> = pairs.iter().map(|p| p.1).collect();
        hz.sort_unstable();
        println!(
            "PSS pci2-pci1: pairs={} samples={} spread={} us={:.2} carrier_hz={}",
            pairs.len(),
            apart[apart.len() / 2],
            apart[apart.len() - 1] - apart[0],
            apart[apart.len() / 2] as f64 / 7.68,
            hz[hz.len() / 2],
        );
    }
    if let [(a, start_a, hz_a), (b, start_b, hz_b)] = epochs[..] {
        let apart = start_b - start_a;
        let within = apart.rem_euclid(FRAME);
        let within = if within > FRAME / 2 { within - FRAME } else { within };
        println!(
            "DIFF pci{b}-pci{a}: frames={} samples_in_frame={within} us_in_frame={:.2} carrier_hz={}",
            apart.div_euclid(FRAME),
            within as f64 / 7.68,
            hz_b - hz_a,
        );
    }
    ExitCode::SUCCESS
}
