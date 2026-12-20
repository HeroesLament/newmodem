//! Finds the cell with other people's Wi-Fi on the air. Needs the recording
//! made with `air record` and `air convert`, which is too large to keep here:
//! `STORM=file cargo test --release --test storm -- --ignored --nocapture`.

use nrwave::phy::search::Search;
use nrwave::radio::Sample;

fn samples(bytes: &[u8]) -> Vec<Sample> {
    let part = |b: &[u8]| i16::from_le_bytes([b[0], b[1]]);
    bytes.chunks_exact(4).map(|b| Sample::new(part(b), part(&b[2..]))).collect()
}

fn strength(x: &[Sample]) -> f64 {
    (x.iter().map(|s| (s.re as f64).powi(2) + (s.im as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
}

#[test]
#[ignore = "needs a recording"]
fn finds_the_cell() {
    let noise = samples(&std::fs::read(std::env::var("STORM").unwrap()).unwrap());
    let cell = samples(include_bytes!("../bench/esp32s3/cell.iq"));
    let found = Search::new(-10).in_recording(&cell).unwrap();
    let start = found.frame_start as usize;
    let cell = &cell[start..start + 5_000];
    let mut levels: Vec<f64> = noise.chunks_exact(512).map(strength).collect();
    levels.sort_by(f64::total_cmp);
    let (quiet, own) = (levels[levels.len() / 4], cell.chunks_exact(512).map(strength).fold(0.0, f64::max));
    let mut search = Search::new(-10);
    for db in [12, 8, 4, 2, 0, -2, -4] {
        let gain = quiet / own * 10f64.powf(db as f64 / 20.0);
        let (mut good, mut all) = (0, 0);
        for q in noise.chunks_exact(5_000) {
            let part = |s: i16, q: i16| (s as f64 * gain + q as f64) as i16;
            let x: Vec<Sample> =
                cell.iter().zip(q).map(|(s, q)| Sample::new(part(s.re, q.re), part(s.im, q.im))).collect();
            good += search.in_recording(&x).is_some_and(|c| c.pci == found.pci) as u32;
            all += 1;
        }
        println!("{db:3} dB: {good} of {all}");
    }
}
