//! Channel numbers (NR-ARFCN): TS 38.104, section 5.4.2.1.

/// Frequency of channel number `n`, in hertz. `None` beyond the last one.
pub const fn hz(n: u32) -> Option<u64> {
    let n = n as u64;
    match n {
        0..=599_999 => Some(5_000 * n),
        600_000..=2_016_666 => Some(3_000_000_000 + 15_000 * (n - 600_000)),
        2_016_667..=3_279_165 => Some(24_250_080_000 + 60_000 * (n - 2_016_667)),
        _ => None,
    }
}

/// Where the synchronisation block at channel number `ssb` lies, in
/// subcarriers of 15 kHz from the centre of the channel at `centre`, as the
/// gNB's log gives both (`dl_ssb_arfcn`, `dl_arfcn`). `None` if they are not a
/// whole number of subcarriers apart.
pub const fn ssb_offset(centre: u32, ssb: u32) -> Option<i16> {
    let (Some(centre), Some(ssb)) = (hz(centre), hz(ssb)) else { return None };
    let apart = ssb as i64 - centre as i64;
    if apart % 15_000 != 0 || apart.abs() > 15_000 * i16::MAX as i64 {
        return None;
    }
    Some((apart / 15_000) as i16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_test_cells() {
        // Band n53, 5 and 10 MHz, as OCUDU sets them up.
        assert_eq!(hz(497_800), Some(2_489_000_000));
        assert_eq!(ssb_offset(497_800, 497_770), Some(-10));
        assert_eq!(ssb_offset(497_800, 497_290), Some(-170));
        assert_eq!(ssb_offset(497_800, 497_801), None);
        // Band n78.
        assert_eq!(hz(632_628), Some(3_489_420_000));
    }
}
