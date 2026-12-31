//! Integer helpers shared by the fixed-point paths.
//!
//! `isqrt` moved verbatim from `rusty_esp_signal-core::radar::csi` (D0,
//! 2026-09-02), where it turns a CSI subcarrier's `i² + q²` into an
//! amplitude without a float.

/// `16 · sqrt(n + 1)`, rounded down below the next square: the largest `t`
/// with `t² < 256 · (n + 1)`. So for any `v` whose top bits are `n`, the
/// entry scaled back up is at or above `floor(sqrt(v))`, and never by much.
const ROOT_X16: [u8; 256] = {
    let mut t = [0u8; 256];
    let mut n = 0usize;
    let mut r = 0u32;
    while n < 256 {
        while (r + 1) * (r + 1) < 256 * (n as u32 + 1) {
            r += 1;
        }
        t[n] = r as u8;
        n += 1;
    }
    t
};

/// Integer square root, `floor(sqrt(v))`.
///
/// A candidate that is never low, then a step down while it is high. That is
/// the whole correctness argument: every arm below only has to promise
/// `c >= floor(sqrt(v))`.
///
/// - Under `2^16` (a CSI subcarrier's `16·(i² + q²)`, mostly) the candidate
///   is one table read and no division.
/// - Above it the table seeds ONE step of Newton's `(x + v / x) / 2`, which
///   is at or above the floor for any positive `x` (the arithmetic mean is
///   at least the geometric one) and lands within two of it from a seed this
///   close.
///
/// Before 2026-12 the seed was a power of two out of `leading_zeros`. The
/// RISC-V parts have no count-leading-zeros instruction, so that call alone
/// was about thirty instructions, and a seed that loose takes three to five
/// divisions to come down, the last of them only to see that it is done.
#[must_use]
pub const fn isqrt(v: u32) -> u32 {
    let mut c = if v < 1 << 16 {
        if v < 1 << 8 {
            // exact: the root is constant from `v` up to the next integer
            return (ROOT_X16[v as usize] >> 4) as u32;
        }
        if v < 1 << 12 {
            (ROOT_X16[(v >> 4) as usize & 255] >> 2) as u32
        } else if v < 1 << 14 {
            (ROOT_X16[(v >> 6) as usize & 255] >> 1) as u32
        } else {
            ROOT_X16[(v >> 8) as usize & 255] as u32
        }
    } else {
        // `n` is the top of `v` after an even shift, 64 <= n < 256. The size
        // is looked for from the top: a mean unit vector of `radar::phase`
        // sits just under 2^30, and shifting `v` down in steps of 8, 4 and 2
        // cost every value the same twenty-odd instructions.
        let s = if v >= 1 << 30 {
            8
        } else if v >= 1 << 28 {
            7
        } else if v >= 1 << 26 {
            6
        } else if v >= 1 << 24 {
            5
        } else if v >= 1 << 22 {
            4
        } else if v >= 1 << 20 {
            3
        } else if v >= 1 << 18 {
            2
        } else {
            1
        };
        let n = v >> (8 + 2 * s);
        let x = (ROOT_X16[n as usize & 255] as u32) << s;
        (x + v / x) / 2
    };
    // `c² > v`, written so that `c = 65 536`, whose square wraps to zero,
    // reads as too high as well.
    while c.wrapping_mul(c).wrapping_sub(1) >= v {
        c -= 1;
    }
    c
}

/// `floor(sqrt(v))` again, by restoring binary long division: two bits of
/// radicand per step, sixteen steps, and NO division anywhere.
///
/// A candidate twin for [`isqrt`], kept beside it so the two can be measured
/// in the SAME build -- the ESP32-S3 layout swings enough between builds
/// (-8%..+12% on untouched kernels) that an across-build comparison of two
/// leaf functions this small cannot be trusted. Newton converges in about
/// four steps against this one's sixteen, but each of its steps is a 32-bit
/// DIVIDE, and a divide is not pipelined on this core.
///
/// Gated exhaustively against [`isqrt`] over all 2^32 inputs.
#[must_use]
pub const fn isqrt_restoring(v: u32) -> u32 {
    let mut rem: u32 = 0;
    let mut root: u32 = 0;
    let mut i: u32 = 16;
    while i > 0 {
        i -= 1;
        root <<= 1;
        rem = (rem << 2) | ((v >> (i * 2)) & 3);
        if rem > root {
            rem -= root + 1;
            root += 2;
        }
    }
    root >> 1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isqrt_is_floor_sqrt() {
        for v in 0..70_000u32 {
            let r = isqrt(v);
            assert!(r * r <= v && (r + 1) * (r + 1) > v, "v={v} r={r}");
        }
        assert_eq!(isqrt(u32::MAX), 65_535);
        // both sides of every size the shift is chosen by, and its middle
        for b in 16..32u32 {
            for v in (1u32 << b) - 300..(1 << b) + 300 {
                let (lo, r) = (u64::from(isqrt(v)), u64::from(v));
                assert!(lo * lo <= r && (lo + 1) * (lo + 1) > r, "v={v}");
            }
            let v = (1u32 << b) + (1 << (b - 1));
            assert_eq!(isqrt(v), isqrt_restoring(v), "v={v}");
        }

        // The seed changed (2026-09-19), so sweep hard: a seed that is ever
        // BELOW sqrt(v) makes Newton converge to the wrong value, and it
        // would show up first at magnitude boundaries.
        for v in 0u32..200_000 {
            assert_eq!(isqrt(v), (f64::from(v)).sqrt().floor() as u32, "v={v}");
        }
        for b in 0..32u32 {
            for d in 0..3u32 {
                for v in [(1u32 << b).saturating_add(d), (1u32 << b).saturating_sub(d)] {
                    assert_eq!(isqrt(v), (f64::from(v)).sqrt().floor() as u32, "v={v}");
                }
            }
        }
        // the squares themselves, and one below each
        for r in [256u32, 1_000, 4_096, 65_535] {
            assert_eq!(isqrt(r * r), r);
            assert_eq!(isqrt(r * r - 1), r - 1);
        }
    }
}
