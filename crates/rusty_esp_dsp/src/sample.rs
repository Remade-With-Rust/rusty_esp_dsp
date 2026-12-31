//! Reductions over 16-bit PCM — the loops an AGC, a VAD or a level meter
//! spends its time in — and, under [`pcm`], sample-format conversion.
//!
//! [`rms_dbfs_i16`] moved verbatim from `rusty_esp_audio-core` (D0,
//! 2026-09-02); its integer accumulation is now [`sum_sq_i16_le`], which the
//! oracle test in `tests/moved.rs` compares with the original over a
//! generated corpus. The float tail uses `libm` so a level reads the same on
//! the host and on a chip.

pub mod pcm;

/// Samples per run of [`dot_narrow`]'s two 32-bit accumulators.
const DOT_RUN: usize = 1 << 15;

/// `Σ a[i] · b[i]` over the shorter of the two slices, exact in `i64`.
///
/// The PRODUCT is formed in `i32`: two `i16`s multiply to at most
/// `32 768 · 32 768 = 2^30`. The TOTAL needs 64 bits. A 64-bit core adds it
/// up directly; a 32-bit core does not have to pay for that per sample.
#[must_use]
pub fn dot_i16(a: &[i16], b: &[i16]) -> i64 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    if cfg!(target_pointer_width = "64") {
        dot_wide(a, b)
    } else {
        dot_narrow(a, b)
    }
}

/// [`dot_i16`] with four independent `i64` accumulators, which break the
/// loop-carried chain. The definition [`dot_narrow`] is tested against.
fn dot_wide(a: &[i16], b: &[i16]) -> i64 {
    let (mut a0, mut a1, mut a2, mut a3) = (0i64, 0i64, 0i64, 0i64);
    let mut ca = a.chunks_exact(4);
    let mut cb = b.chunks_exact(4);
    for (x, y) in ca.by_ref().zip(cb.by_ref()) {
        a0 += i64::from(i32::from(x[0]) * i32::from(y[0]));
        a1 += i64::from(i32::from(x[1]) * i32::from(y[1]));
        a2 += i64::from(i32::from(x[2]) * i32::from(y[2]));
        a3 += i64::from(i32::from(x[3]) * i32::from(y[3]));
    }
    let mut tail = 0i64;
    for (&x, &y) in ca.remainder().iter().zip(cb.remainder()) {
        tail += i64::from(i32::from(x) * i32::from(y));
    }
    (a0 + a1) + (a2 + a3) + tail
}

/// [`dot_i16`] with no 64-bit add per sample: on a 32-bit core that is five
/// instructions (the sign word, two adds, the carry test and its add).
/// Instead one accumulator keeps the total modulo `2^32` and the other sums
/// the high halves, one for each PAIR of products.
///
/// A pair lies in `-2^31 + 2^16 ..= 2^31`: it leaves `i32` at the top end
/// only, when all four samples are `i16::MIN`. The pair LESS ONE always fits,
/// and wrapping gives it exactly. Shifting that right by 16 drops between 1
/// and `2^16` from the pair, and shifting a single product (the tail) drops
/// less than `2^16`. So over a run of `n` products
/// `high · 2^16 <= total <= high · 2^16 + n · 2^16`. With `n <= 2^15` that
/// leaves a range of `2^31`, inside which the low word picks out one value:
/// the exact total. `high` cannot overflow (`2^15 · 2^15 = 2^30`).
fn dot_narrow(a: &[i16], b: &[i16]) -> i64 {
    let mut total = 0i64;
    for (a, b) in a.chunks(DOT_RUN).zip(b.chunks(DOT_RUN)) {
        let (mut low, mut high) = (0i32, 0i32);
        let mut ca = a.chunks_exact(8);
        let mut cb = b.chunks_exact(8);
        for (x, y) in ca.by_ref().zip(cb.by_ref()) {
            // Written out: at opt-level s and z a loop over the pairs stays a
            // loop, through an array in memory (+11 % of the CSI chain).
            let q0 = mul_pair(x[0], y[0], x[1], y[1]);
            let q1 = mul_pair(x[2], y[2], x[3], y[3]);
            let q2 = mul_pair(x[4], y[4], x[5], y[5]);
            let q3 = mul_pair(x[6], y[6], x[7], y[7]);
            low = low.wrapping_add(q0).wrapping_add(q1);
            low = low.wrapping_add(q2).wrapping_add(q3);
            high += (q0.wrapping_sub(1) >> 16) + (q1.wrapping_sub(1) >> 16);
            high += (q2.wrapping_sub(1) >> 16) + (q3.wrapping_sub(1) >> 16);
        }
        for (&x, &y) in ca.remainder().iter().zip(cb.remainder()) {
            let p = i32::from(x) * i32::from(y);
            low = low.wrapping_add(p);
            high += p >> 16;
        }
        let floor = i64::from(high) << 16;
        total += floor + i64::from((low as u32).wrapping_sub(floor as u32));
    }
    total
}

/// `Σ a[i]²`, exact in `i64`.
///
/// A square is at most `2^30`, so TWO of them add in `u32` with room to
/// spare, and only the pair is widened. The accumulator is `u64` because a
/// sum of squares has no sign: widening an unsigned word is a carry, not a
/// sign word and a carry.
#[must_use]
pub fn sum_sq_i16(a: &[i16]) -> i64 {
    let mut acc = 0u64;
    let mut c = a.chunks_exact(4);
    for x in c.by_ref() {
        acc += u64::from(sq(x[0]) + sq(x[1]));
        acc += u64::from(sq(x[2]) + sq(x[3]));
    }
    for &x in c.remainder() {
        acc += u64::from(sq(x));
    }
    acc as i64
}

/// `x0·y0 + x1·y1`, which leaves `i32` in one case only: exactly `2^31`.
#[inline]
fn mul_pair(x0: i16, y0: i16, x1: i16, y1: i16) -> i32 {
    (i32::from(x0) * i32::from(y0)).wrapping_add(i32::from(x1) * i32::from(y1))
}

/// `x²`, at most `2^30`.
#[inline]
fn sq(x: i16) -> u32 {
    let v = i32::from(x);
    (v * v) as u32
}

/// Sum of squares and sample count over little-endian `i16` bytes; a
/// trailing odd byte is ignored.
#[must_use]
pub fn sum_sq_i16_le(samples: &[u8]) -> (i64, usize) {
    // FAST ARM: the samples ARE i16s; reassembling each from two bytes costs
    // a second load, a shift and an or. The byte arm below is the oracle and
    // takes a misaligned or odd-length buffer.
    if let Some(v) = rusty_esp_core::pcm::as_i16(samples) {
        // The aligned arm IS `sum_sq_i16` -- same pairs, same
        // u32 squares, same tail. It was written out here first, which made it
        // a hand-rolled twin of a kernel three lines up; calling it instead
        // means one loop to optimise and one to gate, and it gives
        // `sum_sq_i16` the production caller it did not have.
        return (sum_sq_i16(v), v.len());
    }

    // Four samples (eight bytes) per trip, their squares paired in `u32` as
    // in `sum_sq_i16`.
    let v = |s: &[u8]| sq(i16::from_le_bytes([s[0], s[1]]));
    let mut acc = 0u64;
    let mut c = samples.chunks_exact(8);
    for s in c.by_ref() {
        acc += u64::from(v(&s[0..2]) + v(&s[2..4]));
        acc += u64::from(v(&s[4..6]) + v(&s[6..8]));
    }
    for s in c.remainder().chunks_exact(2) {
        acc += u64::from(v(s));
    }
    (acc as i64, samples.len() / 2)
}

/// The largest magnitude in the block (`32 768` for `i16::MIN`).
#[must_use]
pub fn peak_abs_i16(a: &[i16]) -> u16 {
    if cfg!(target_pointer_width = "64") {
        peak_extremes(a)
    } else {
        peak_range(a)
    }
}

/// [`peak_abs_i16`] for a core with vector minimum and maximum: the
/// magnitude of the block is the magnitude of its highest or of its lowest
/// sample, so both are carried and the absolute value is taken once.
fn peak_extremes(a: &[i16]) -> u16 {
    let (mut hi, mut lo) = (0i16, 0i16);
    for &x in a {
        hi = hi.max(x);
        lo = lo.min(x);
    }
    hi.unsigned_abs().max(lo.unsigned_abs())
}

/// [`peak_abs_i16`] for a 32-bit core, where a minimum and a maximum are a
/// compare and a branch each. One unsigned compare asks whether `x` is
/// outside `-peak ..= peak`; almost no sample is.
fn peak_range(a: &[i16]) -> u16 {
    let (mut peak, mut span) = (0u32, 0u32);
    let mut look = |x: i16| {
        let v = i32::from(x);
        if (v as u32).wrapping_add(peak) > span {
            peak = v.unsigned_abs();
            span = 2 * peak;
        }
    };
    let mut c = a.chunks_exact(4);
    for x in c.by_ref() {
        look(x[0]);
        look(x[1]);
        look(x[2]);
        look(x[3]);
    }
    for &x in c.remainder() {
        look(x);
    }
    peak as u16
}

/// Level in dBFS from a mean square of `i16` samples, the float tail of
/// [`rms_dbfs_i16`] — and the ONE place that arithmetic lives, so the PIE
/// twin and the scalar cannot drift apart.
///
/// A non-positive mean square returns the same `-120.0` silence floor.
///
/// # Single precision, deliberately, with a proven bound
///
/// `20·log10(√m / 32768)` is `10·log10(m) − 20·log10(32768)`, which drops
/// the square root outright. The whole tail then runs in `f32`.
///
/// This used to be `f64`. On an ESP32-S3 that was not a precision decision,
/// it was a **cost** decision made by accident: the chip's FPU is single
/// precision, so every `f64` operation here compiled to a software routine,
/// and the tail measured ~48% of the function on the one audio block that
/// ships. The precision being paid for did not exist in the hardware and no
/// consumer read it — a VAD threshold is whole dB and a log line prints one
/// decimal.
///
/// The bound is not a corpus figure. The tail takes one number, so its whole
/// domain is enumerable and `tests/dbfs_tail_exhaustive.rs` walks it:
/// **520,093,697 inputs — every value this function can ever be handed —
/// with a maximum error of 1.526e-5 dB** against the `f64` form. The error is
/// proportional to the magnitude of the result, so it is that large only at
/// the quietest representable block (about −186 dBFS) and nearer 4e-6 dB
/// across normal levels.
///
/// Ledger R4 has the reasoning and the measurement.
#[must_use]
pub fn dbfs_from_mean_square(mean_square: f32) -> f32 {
    // NOT `mean_square <= 0.0`, which clippy's `neg_cmp_op_on_partial_ord`
    // asks for: the negated form is also true for NaN, so silence AND a
    // NaN both leave by this door. `<= 0.0` is FALSE for NaN and would
    // hand it to log10f.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    if !(mean_square > 0.0) {
        return -120.0;
    }
    // 20·log10(32768). Written to the digits f32 actually keeps: the longer
    // 90.308_998_699_194_36 rounds to these same bits (clippy 1.99's
    // `excessive_precision`), and tests/dbfs_tail_exhaustive.rs walks every
    // one of the 520,093,697 inputs to say so.
    const K: f32 = 90.309;
    10.0 * libm::log10f(mean_square) - K
}

/// Level of an interleaved i16 block in dBFS (RMS over all channels).
/// Digital silence returns `-120.0`.
#[must_use]
pub fn rms_dbfs_i16(samples: &[u8]) -> f32 {
    let (acc, n) = sum_sq_i16_le(samples);
    if n == 0 || acc == 0 {
        return -120.0;
    }
    // The sum is exact: `sum_sq_i16_le` accumulates in integers. Only this
    // division and the log round, and both are bounded exhaustively.
    dbfs_from_mean_square(acc as f32 / n as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dbfs_of_full_scale_square_is_zero() {
        let mut buf = [0u8; 64];
        for (i, s) in buf.chunks_exact_mut(2).enumerate() {
            let v: i16 = if i % 2 == 0 { 32767 } else { -32767 };
            s.copy_from_slice(&v.to_le_bytes());
        }
        let db = rms_dbfs_i16(&buf);
        assert!(db.abs() < 0.001, "{db}");
        assert_eq!(rms_dbfs_i16(&[0u8; 8]), -120.0);
        assert_eq!(rms_dbfs_i16(&[]), -120.0);
        // half scale is −6.02 dB
        let mut half = [0u8; 8];
        for s in half.chunks_exact_mut(2) {
            s.copy_from_slice(&16384i16.to_le_bytes());
        }
        assert!((rms_dbfs_i16(&half) + 6.0206).abs() < 0.001);
    }

    /// The host takes the wide arm, so the 32-bit one is called by name.
    #[test]
    fn the_narrow_dot_is_the_wide_one() {
        extern crate std;
        let agree = |a: &[i16], b: &[i16]| assert_eq!(dot_narrow(a, b), dot_wide(a, b));
        // every pairing of extremes, on both sides of a run
        let ends = [i16::MIN, -1, 0, 1, i16::MAX];
        let run = DOT_RUN;
        for n in (0..18).chain([200, run - 1, run, run + 1, 3 * run + 7]) {
            for &x in &ends {
                for &y in &ends {
                    agree(&std::vec![x; n], &std::vec![y; n]);
                }
            }
        }
        let mut s = 0x0D07_1234_5678u64;
        let mut next = move || {
            s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (s >> 40) as i16
        };
        for round in 0..600usize {
            let n = round * 7 % 1024 + if round % 100 == 0 { 2 * run } else { 0 };
            let a: std::vec::Vec<i16> = (0..n).map(|_| next() >> (round % 12)).collect();
            let b: std::vec::Vec<i16> = (0..n).map(|_| next()).collect();
            agree(&a, &b);
        }
    }

    /// The host takes the extremes, so the 32-bit arm is called by name.
    #[test]
    fn the_range_test_finds_the_same_peak() {
        extern crate std;
        let agree = |a: &[i16]| assert_eq!(peak_range(a), peak_extremes(a), "{}", a.len());
        // every value alone, and every value against a peak one off its own
        for x in i16::MIN..=i16::MAX {
            agree(&[x]);
            for y in [x.saturating_neg(), x.saturating_add(1), !x, i16::MIN] {
                agree(&[x, y]);
                agree(&[y, x]);
            }
        }
        let mut s = 0x0D07_ABCD_1234u64;
        let mut next = move || {
            s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (s >> 40) as i16
        };
        for round in 0..2_000usize {
            let mut a: std::vec::Vec<i16> =
                (0..round % 67).map(|_| next() >> (round % 13)).collect();
            agree(&a);
            // the peak at every position, both signs and i16::MIN
            for i in 0..a.len() {
                let was = a[i];
                for loud in [i16::MIN, i16::MAX, -20_000] {
                    a[i] = loud;
                    agree(&a);
                }
                a[i] = was;
            }
        }
    }

    #[test]
    fn reductions_are_exact_at_the_extremes() {
        let ext = [i16::MIN, i16::MAX, i16::MIN, 0];
        assert_eq!(sum_sq_i16(&ext), 2 * 32768 * 32768 + 32767 * 32767);
        assert_eq!(dot_i16(&ext, &ext), sum_sq_i16(&ext));
        assert_eq!(dot_i16(&ext, &ext[..2]), 32768 * 32768 + 32767 * 32767);
        assert_eq!(dot_i16(&[3, -4], &[-2, 5]), -26);
        assert_eq!(peak_abs_i16(&ext), 32768);
        assert_eq!(peak_abs_i16(&[]), 0);
        let mut bytes = [0u8; 9];
        bytes[..8].copy_from_slice(&[0x00, 0x80, 0xFF, 0x7F, 0x00, 0x80, 0, 0]);
        assert_eq!(sum_sq_i16_le(&bytes), (sum_sq_i16(&ext), 4));
    }
}
