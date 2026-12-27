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
/// each product shifted right by 16.
///
/// Every shift drops between 0 and `2^16 - 1`, so over a run of `n` products
/// `high · 2^16 <= total < high · 2^16 + n · 2^16`. With `n <= 2^15` that
/// leaves a range of `2^31`, inside which the low word picks out one value:
/// the exact total. `high` cannot overflow (`2^15 · 2^14 = 2^29`).
fn dot_narrow(a: &[i16], b: &[i16]) -> i64 {
    let mut total = 0i64;
    for (a, b) in a.chunks(DOT_RUN).zip(b.chunks(DOT_RUN)) {
        let (mut low, mut high) = (0i32, 0i32);
        let mut ca = a.chunks_exact(4);
        let mut cb = b.chunks_exact(4);
        for (x, y) in ca.by_ref().zip(cb.by_ref()) {
            let p0 = i32::from(x[0]) * i32::from(y[0]);
            let p1 = i32::from(x[1]) * i32::from(y[1]);
            let p2 = i32::from(x[2]) * i32::from(y[2]);
            let p3 = i32::from(x[3]) * i32::from(y[3]);
            low = low.wrapping_add(p0).wrapping_add(p1);
            low = low.wrapping_add(p2).wrapping_add(p3);
            high += (p0 >> 16) + (p1 >> 16) + (p2 >> 16) + (p3 >> 16);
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

/// `Σ a[i]²`, exact in `i64`. The square is formed in `i32` (at most `2^30`,
/// see [`dot_i16`]) and widened for the accumulate.
#[must_use]
pub fn sum_sq_i16(a: &[i16]) -> i64 {
    let (mut a0, mut a1, mut a2, mut a3) = (0i64, 0i64, 0i64, 0i64);
    let mut c = a.chunks_exact(4);
    for x in c.by_ref() {
        let (v0, v1) = (i32::from(x[0]), i32::from(x[1]));
        let (v2, v3) = (i32::from(x[2]), i32::from(x[3]));
        a0 += i64::from(v0 * v0);
        a1 += i64::from(v1 * v1);
        a2 += i64::from(v2 * v2);
        a3 += i64::from(v3 * v3);
    }
    let mut tail = 0i64;
    for &x in c.remainder() {
        let v = i32::from(x);
        tail += i64::from(v * v);
    }
    (a0 + a1) + (a2 + a3) + tail
}

/// Sum of squares and sample count over little-endian `i16` bytes; a
/// trailing odd byte is ignored.
#[must_use]
pub fn sum_sq_i16_le(samples: &[u8]) -> (i64, usize) {
    // FAST ARM: the samples ARE i16s; reassembling each from two bytes costs
    // a second load, a shift and an or. The byte arm below is the oracle and
    // takes a misaligned or odd-length buffer.
    if let Some(v) = rusty_esp_core::pcm::as_i16(samples) {
        // The aligned arm IS `sum_sq_i16` -- same four accumulators, same
        // u32 square, same tail. It was written out here first, which made it
        // a hand-rolled twin of a kernel three lines up; calling it instead
        // means one loop to optimise and one to gate, and it gives
        // `sum_sq_i16` the production caller it did not have.
        return (sum_sq_i16(v), v.len());
    }

    // Four samples (eight bytes) per trip into four independent
    // accumulators: the square is exact in i32 (at most 2^30) and the
    // accumulator chain is broken, for the same reasons as `sum_sq_i16`.
    let (mut a0, mut a1, mut a2, mut a3) = (0i64, 0i64, 0i64, 0i64);
    let mut n: usize = 0;
    let mut c = samples.chunks_exact(8);
    for s in c.by_ref() {
        let v0 = i32::from(i16::from_le_bytes([s[0], s[1]]));
        let v1 = i32::from(i16::from_le_bytes([s[2], s[3]]));
        let v2 = i32::from(i16::from_le_bytes([s[4], s[5]]));
        let v3 = i32::from(i16::from_le_bytes([s[6], s[7]]));
        a0 += i64::from(v0 * v0);
        a1 += i64::from(v1 * v1);
        a2 += i64::from(v2 * v2);
        a3 += i64::from(v3 * v3);
        n += 4;
    }
    let mut tail = 0i64;
    for s in c.remainder().chunks_exact(2) {
        let v = i32::from(i16::from_le_bytes([s[0], s[1]]));
        tail += i64::from(v * v);
        n += 1;
    }
    ((a0 + a1) + (a2 + a3) + tail, n)
}

/// The largest magnitude in the block (`32 768` for `i16::MIN`).
///
/// Four independent running maxima for the same reason as [`dot_i16`]'s four
/// accumulators: `max` is associative and commutative, so the answer is
/// identical, but one running maximum is a loop-carried dependency.
#[must_use]
pub fn peak_abs_i16(a: &[i16]) -> u16 {
    // EIGHT lanes: eight u16 maxima fit the register window where eight i64
    // accumulators do not, so this wins (-9.0%) where the same widening LOSES
    // on dot_i16 and sum_sq_i16.
    let mut m = [0u16; 8];
    let mut c = a.chunks_exact(8);
    for x in c.by_ref() {
        for k in 0..8 {
            m[k] = m[k].max(x[k].unsigned_abs());
        }
    }
    let mut best = m.iter().copied().fold(0u16, u16::max);
    for &x in c.remainder() {
        best = best.max(x.unsigned_abs());
    }
    best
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
        for n in [0, 1, 3, 4, 5, 200, run - 1, run, run + 1, 3 * run + 7] {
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
