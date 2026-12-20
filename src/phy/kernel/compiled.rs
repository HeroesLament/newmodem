use super::super::fft::{Roots, Symbol, ROOT_BITS};
use super::vector::{Registers, Q, VECTORS};
use super::{Lanes, Peak, LANES};

/// Reads the largest part out of registers with the highest and lowest values.
#[inline(always)]
fn read_peak<const A: i32, const B: i32>(most: &Q<A>, least: &Q<B>) -> Peak {
    let mut ends = [Lanes([0; LANES]); 2];
    most.store(&mut ends[0]);
    least.store(&mut ends[1]);
    Peak(ends.iter().flat_map(|l| l.0).fold(0, |p, v| p.max(v.unsigned_abs())))
}

/// See [`super::portable::peak`].
pub fn peak(x: &Symbol) -> Peak {
    let Registers { mut q0, mut q6, mut q7, .. } = Registers::take(0);
    q6.zero();
    q7.zero();
    for x in x.lanes() {
        q0.load(x);
        q6.max_with(&q0);
        q7.min_with(&q0);
    }
    read_peak(&q6, &q7)
}

/// See [`super::portable::stage`].
pub(crate) fn stage(x: &Symbol, y: &mut Symbol, roots: &Roots, shift: u32) -> Peak {
    /// Vectors of each output in one turn, so that pointers move less often.
    const TURN: usize = 4;
    let Registers { mut q0, mut q1, mut q2, mut q3, mut q4, mut q5, mut q6, mut q7 } =
        Registers::take(ROOT_BITS + shift);
    q5.broadcast(&(1 << ROOT_BITS));
    q6.zero();
    q7.zero();
    let (sums, differences) = y.lanes_mut().split_at_mut(VECTORS / 2);
    let (pairs, _) = x.lanes().as_chunks::<{ 2 * TURN }>();
    let (roots, _) = roots.lanes().as_chunks::<TURN>();
    let (sums, _) = sums.as_chunks_mut::<TURN>();
    let (differences, _) = differences.as_chunks_mut::<TURN>();
    for (((x, w), sums), differences) in pairs.iter().zip(roots).zip(sums).zip(differences) {
        for i in 0..TURN {
            q0.load(&x[2 * i]);
            q1.load(&x[2 * i + 1]);
            q2.load(&w[i]);
            q0.unzip(&mut q1);
            q3.mul(&q0, &q5);
            q4.mul_complex(&q1, &q2);
            q0.add(&q3, &q4);
            q1.sub(&q3, &q4);
            q6.max_with_stored(&q0, &mut sums[i]);
            q7.min_with(&q0);
            q6.max_with_stored(&q1, &mut differences[i]);
            q7.min_with(&q1);
        }
    }
    read_peak(&q6, &q7)
}

/// See [`super::portable::weaker`].
pub fn weaker(a: &[Lanes], b: &[Lanes], out: &mut [Lanes]) {
    let Registers { mut q0, mut q1, mut q2, mut q3, mut q7, .. } = Registers::take(0);
    q7.zero();
    for ((out, a), b) in out.iter_mut().zip(a).zip(b) {
        q0.load(a);
        q1.load(b);
        q2.max(&q0, &q1);
        q3.min(&q0, &q1);
        q2.sub_from(&q7);
        q3.max_with(&q2);
        q3.store(out);
    }
}

/// See [`super::portable::combine`].
pub fn combine(a: &[Lanes], b: &[Lanes], signs: &[Lanes], out: &mut [Lanes]) {
    let Registers { mut q0, mut q1, mut q2, .. } = Registers::take(0);
    for (((out, a), b), s) in out.iter_mut().zip(a).zip(b).zip(signs) {
        q0.load(a);
        q1.load(s);
        q2.load(b);
        q0.mul_by(&q1);
        q0.add_to(&q2);
        q0.store(out);
    }
}

/// See [`super::portable::join`].
pub fn join(a: &mut [Lanes], b: &[Lanes]) {
    let Registers { mut q0, mut q1, .. } = Registers::take(0);
    for (a, b) in a.iter_mut().zip(b) {
        q0.load(a);
        q1.load(b);
        q0.mul_by(&q1);
        q0.store(a);
    }
}
