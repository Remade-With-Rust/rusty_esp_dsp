//! The i16 reductions against the one-line definitions they must equal, over
//! the inputs that would expose an accumulator that is too narrow: both
//! extremes, every sign pairing, and runs longer than the 32-bit
//! accumulators inside `dot_i16` are allowed to go.

use rusty_esp_dsp::sample::{dot_i16, peak_abs_i16, sum_sq_i16, sum_sq_i16_le};

fn dot(a: &[i16], b: &[i16]) -> i64 {
    a.iter()
        .zip(b)
        .map(|(&x, &y)| i64::from(x) * i64::from(y))
        .sum()
}

fn peak(a: &[i16]) -> u16 {
    a.iter().map(|x| x.unsigned_abs()).max().unwrap_or(0)
}

fn check(a: &[i16], b: &[i16], what: &str) {
    assert_eq!(dot_i16(a, b), dot(a, b), "dot_i16 {what} {}", a.len());
    assert_eq!(sum_sq_i16(a), dot(a, a), "sum_sq_i16 {what} {}", a.len());
    assert_eq!(peak_abs_i16(a), peak(a), "peak_abs_i16 {what} {}", a.len());
    let mut bytes = vec![0u8];
    bytes.extend(a.iter().flat_map(|x| x.to_le_bytes()));
    // both arms: one of the two views is misaligned whatever the allocator did
    for b in [&bytes[1..], &bytes[1..].to_vec()[..]] {
        assert_eq!(sum_sq_i16_le(b), (dot(a, a), a.len()), "le {what}");
    }
}

#[test]
fn the_extremes_at_every_length_around_a_run() {
    let ends = [i16::MIN, -1, 0, 1, i16::MAX];
    for n in [
        0usize, 1, 2, 3, 4, 5, 7, 8, 9, 200, 32_767, 32_768, 32_769, 65_536, 100_003,
    ] {
        for &x in &ends {
            for &y in &ends {
                check(&vec![x; n], &vec![y; n], &format!("{x}*{y}"));
            }
        }
    }
}

#[test]
fn a_corpus_of_lengths_and_levels() {
    let mut s = 0x0D07_1234_5678u64;
    let mut next = move || {
        s = s
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (s >> 40) as u32
    };
    for round in 0..400u32 {
        let (n, m) = ((next() % 700) as usize, (next() % 700) as usize);
        let quiet = round % 12;
        let a: Vec<i16> = (0..n).map(|_| next() as i16 >> quiet).collect();
        let b: Vec<i16> = (0..m).map(|_| next() as i16).collect();
        assert_eq!(dot_i16(&a, &b), dot(&a, &b), "unequal lengths {n} {m}");
        let k = n.min(m);
        check(&a[..k], &b[..k], "corpus");
        // a slice that starts anywhere
        let o = (round as usize % 5).min(k);
        check(&a[o..k], &b[..k - o], "offset");
    }
}
