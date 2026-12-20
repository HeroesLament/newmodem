//! Fixed-point helpers. Floating point appears only in `const` code, which
//! the compiler runs.

use crate::radio::Sample;

/// A complex number in 32 bits a part.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wide {
    /// Real part.
    pub re: i32,
    /// Imaginary part.
    pub im: i32,
}

/// `a * b`, unscaled.
pub fn mul(a: Sample, b: Sample) -> Wide {
    let (ar, ai, br, bi) = (a.re as i64, a.im as i64, b.re as i64, b.im as i64);
    Wide { re: clamp32(ar * br - ai * bi), im: clamp32(ar * bi + ai * br) }
}

/// `a` times the conjugate of `b`, unscaled.
pub fn mul_conj(a: Sample, b: Sample) -> Wide {
    let (ar, ai, br, bi) = (a.re as i64, a.im as i64, b.re as i64, b.im as i64);
    Wide { re: clamp32(ar * br + ai * bi), im: clamp32(ai * br - ar * bi) }
}

/// `a * b` where `b` has 15 fraction bits and no part of `b` is -32768, as in
/// all tables here. That keeps the sum of two products, and the rounding,
/// within 32 bits.
#[inline(always)]
pub fn rotate(a: Sample, b: Sample) -> Sample {
    debug_assert!(b.re != i16::MIN && b.im != i16::MIN);
    let (ar, ai, br, bi) = (a.re as i32, a.im as i32, b.re as i32, b.im as i32);
    let round = |x: i32| clamp16(x.wrapping_add(1 << 14) >> 15);
    Sample::new(round((ar * br).wrapping_sub(ai * bi)), round((ar * bi).wrapping_add(ai * br)))
}

// Only -32768 times itself, twice, goes past the 32-bit range.
fn clamp32(x: i64) -> i32 {
    x.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

/// Limits `x` to the `i16` range.
#[inline(always)]
pub fn clamp16(x: i32) -> i16 {
    x.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

/// Angle of `re + j im` as a fraction of a turn, with 32 fraction bits.
pub fn angle(re: i64, im: i64) -> i32 {
    // Scale to about 30 bits, so that the CORDIC gain cannot overflow.
    let top = 64 - (re.unsigned_abs() | im.unsigned_abs()).leading_zeros() as i32;
    let scale = |v: i64| if top > 28 { v >> (top - 28) } else { v << (28 - top) };
    let (mut x, mut y) = (scale(re), scale(im));
    let mut turn = 0i32;
    if x < 0 {
        (x, y) = (-x, -y);
        turn = i32::MIN; // half a turn
    }
    let mut i = 0;
    while i < ATAN.len() {
        let (dx, dy) = (x >> i, y >> i);
        if y >= 0 {
            (x, y) = (x + dy, y - dx);
            turn = turn.wrapping_add(ATAN[i]);
        } else {
            (x, y) = (x - dy, y + dx);
            turn = turn.wrapping_sub(ATAN[i]);
        }
        i += 1;
    }
    turn
}

/// `atan(2^-i)` as a fraction of a turn, 32 fraction bits.
const ATAN: [i32; 20] = {
    let mut t = [0; 20];
    let mut i = 0;
    while i < 20 {
        t[i] = if i == 0 {
            1 << 29
        } else {
            let x = 1.0 / (1u64 << i) as f64;
            // atan x = x - x^3/3 + ..., quick to settle for x <= 1/2.
            let (mut sum, mut power, mut k) = (0.0, x, 1.0);
            while k < 60.0 {
                sum += power / k;
                power *= -x * x;
                k += 2.0;
            }
            (sum / TAU * 4_294_967_296.0) as i32
        };
        i += 1;
    }
    t
};

const TAU: f64 = core::f64::consts::TAU;

/// Sine of `turns` whole turns, for tables built by the compiler.
pub(crate) const fn const_sin(turns: f64) -> f64 {
    // Bring the angle into -1/2..1/2 turn.
    let mut t = turns;
    while t > 0.5 {
        t -= 1.0;
    }
    while t < -0.5 {
        t += 1.0;
    }
    let x = t * TAU;
    let (mut sum, mut term, mut n) = (0.0, x, 1.0);
    while n < 40.0 {
        sum += term;
        term *= -x * x / ((n + 1.0) * (n + 2.0));
        n += 2.0;
    }
    sum
}

/// Rounds to 15 fraction bits; one becomes 32767 and minus one -32767, so
/// that no table holds -32768, which [`rotate`] does not take.
pub(crate) const fn q15(x: f64) -> i16 {
    let v = x * 32768.0;
    let r = if v >= 0.0 { v + 0.5 } else { v - 0.5 } as i32;
    if r > 32767 {
        32767
    } else if r < -32767 {
        -32767
    } else {
        r as i16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_matches_atan2() {
        for k in 0..1000 {
            let a = (k as f64 / 1000.0 - 0.5) * TAU * 0.999;
            let got = angle((a.cos() * 1e12) as i64, (a.sin() * 1e12) as i64);
            let error = got as f64 / 4_294_967_296.0 * TAU - a;
            assert!(error.abs() < 1e-5, "{a}: {error}");
        }
    }

    #[test]
    fn const_sine_matches() {
        for k in -2000..2000 {
            let t = k as f64 / 500.0;
            assert!((const_sin(t) - (t * TAU).sin()).abs() < 1e-9);
        }
    }

    #[test]
    fn rotation_is_exact_at_the_limits() {
        let ends = [i16::MIN, -32_767, -1, 0, 1, i16::MAX];
        let exact = |x: i64| ((x + (1 << 14)) >> 15).clamp(-32_768, 32_767) as i16;
        for (ar, ai) in ends.iter().flat_map(|&r| ends.map(|i| (r, i))) {
            for (br, bi) in ends[1..].iter().flat_map(|&r| ends[1..].iter().map(move |&i| (r, i))) {
                let (a, b, c, d) = (ar as i64, ai as i64, br as i64, bi as i64);
                let want = Sample::new(exact(a * c - b * d), exact(a * d + b * c));
                assert_eq!(rotate(Sample::new(ar, ai), Sample::new(br, bi)), want);
            }
        }
    }

    #[test]
    fn products_do_not_overflow() {
        let m = Sample::new(i16::MIN, i16::MIN);
        assert_eq!(mul(m, m), Wide { re: 0, im: i32::MAX });
        assert_eq!(mul_conj(m, m), Wide { re: i32::MAX, im: 0 });
    }
}
