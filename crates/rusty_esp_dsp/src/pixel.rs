//! Pixel kernels — scalar, bounds-checked, and the oracle for every faster twin.
//!
//! These are the conversions a camera pipeline on an ESP32 actually needs:
//! what the sensor emits (YUYV, RGB565) into what an encoder, a model or an
//! LCD wants (RGB888, gray, a smaller frame). Every function takes borrowed
//! input and caller-owned output and returns the geometry it produced.
//!
//! Colour conversion is BT.601 full-range (the JFIF convention), fixed-point
//! with an 8-bit fraction — the same arithmetic on every platform.
//!
//! Moved verbatim from `rusty_esp_image-core::ops` (D0, 2026-09-02); the
//! oracle test in `tests/moved.rs` holds the copies this module replaced and
//! demands byte identity over a generated corpus.

use rusty_esp_core::error::{Error, Result};
use rusty_esp_core::frame::{Geometry, PixelFormat};
use rusty_esp_core::pcm::{as_i32, as_u16, as_u16_mut};

use crate::{expect_image, expect_len};

/// `$body` once per listed constant. A counted loop over an index is left as
/// a loop at `opt-level = "s"` and `"z"`, which is what most firmwares ship:
/// the counter and the scaled index then run per pixel, and over a slice the
/// index is checked per pixel too. Written out, every index is a constant.
macro_rules! unroll {
    ($k:ident in $($n:literal)* => $body:block) => {
        $({
            const $k: usize = $n;
            $body
        })*
    };
}

/// Pack an RGB888 pixel as little-endian RGB565.
#[must_use]
pub const fn pack_rgb565(r: u8, g: u8, b: u8) -> u16 {
    ((r as u16 & 0xF8) << 8) | ((g as u16 & 0xFC) << 3) | (b as u16 >> 3)
}

/// Unpack a little-endian RGB565 pixel to RGB888, replicating the top bits
/// into the low bits so white stays white.
#[must_use]
pub const fn unpack_rgb565(p: u16) -> [u8; 3] {
    let r5 = ((p >> 11) & 0x1F) as u8;
    let g6 = ((p >> 5) & 0x3F) as u8;
    let b5 = (p & 0x1F) as u8;
    [
        (r5 << 3) | (r5 >> 2),
        (g6 << 2) | (g6 >> 4),
        (b5 << 3) | (b5 >> 2),
    ]
}

/// The three channels of an RGB565 pixel spread through one word with room
/// above each: blue at bit 0, red at bit 11, green at bit 21.
const SPREAD: u32 = 0x07E0_F81F;

/// The rounded per-channel mean of four RGB565 pixels, each channel widened
/// to 8 bits (top bits replicated, as [`unpack_rgb565`]) before the mean and
/// packed again after it, all three channels in one word.
///
/// Widening `v` from 5 bits is `8v + (v >> 2)` and from 6 bits
/// `4v + (v >> 4)`. Summed over four pixels, `Σ(v >> 2)` is `Σv` less the
/// sum of the low two bits, over four, with nothing left over; that is what
/// `high` holds. The widened sum plus the rounding 2 is at most 1 022, ten
/// bits, and the fields sit eleven apart, so no channel reaches the next.
/// Dividing by 4 and packing keeps bits 5..=9 of red and blue, 4..=9 of
/// green.
#[inline]
const fn mean4_rgb565(q: [u16; 4]) -> u16 {
    /// Bits of a channel the widening does NOT replicate: two of blue and
    /// red, four of green.
    const LOW: u32 = 3 | 3 << 11 | 15 << 21;
    /// Red and blue, whose sums carry 8v at their own position; green's 4v
    /// lands one bit up from there.
    const RED_BLUE: u32 = 0x001F_FFFF;
    const ROUND: u32 = 2 | 2 << 11 | 2 << 22;

    const fn spread(p: u16) -> u32 {
        (p as u32 | (p as u32) << 16) & SPREAD
    }
    let (a, b, c, d) = (spread(q[0]), spread(q[1]), spread(q[2]), spread(q[3]));
    let sum = a + b + c + d;
    let high = sum - ((a & LOW) + (b & LOW) + (c & LOW) + (d & LOW));
    let t = (sum << 3) + ((high & RED_BLUE) >> 2) + ((high & !RED_BLUE) >> 3) + ROUND;
    ((t >> 5 & 0xF81F) | (t >> 21 & 0x07E0)) as u16
}

/// What a YUYV macropixel's one chroma pair adds to each of its two lumas
/// (`g` is taken away).
#[derive(Clone, Copy)]
struct Chroma {
    r: i32,
    g: i32,
    b: i32,
}

impl Chroma {
    /// The BT.601 products, which depend on `u` and `v` alone.
    #[inline(always)]
    fn new(u: u8, v: u8) -> Chroma {
        let cb = i32::from(u) - 128;
        let cr = i32::from(v) - 128;
        Chroma {
            r: (359 * cr) >> 8,
            g: (88 * cb + 183 * cr) >> 8,
            b: (454 * cb) >> 8,
        }
    }

    /// The pixel of luma `y`.
    #[inline(always)]
    fn rgb(self, y: u8) -> [u8; 3] {
        let y = i32::from(y);
        [clamp(y + self.r), clamp(y - self.g), clamp(y + self.b)]
    }
}

/// BT.601 full-range YCbCr → RGB888, fixed-point.
#[must_use]
pub fn yuv_to_rgb(y: u8, u: u8, v: u8) -> [u8; 3] {
    Chroma::new(u, v).rgb(y)
}

/// `v.clamp(0, 255)`, asking first whether there is anything to clamp: as
/// `u32` a negative is large, so one compare covers both ends.
#[inline(always)]
fn clamp(v: i32) -> u8 {
    if v as u32 > 255 {
        // all ones above the range, zero below it
        (!(v >> 31)) as u8
    } else {
        v as u8
    }
}

/// Hand `f` one run of `N` source items and `M` destination items at a time,
/// for as long as both slices hold one; returns what is left of each.
///
/// The runs are ARRAYS, and that is the point. `chunks_exact(N)` yields
/// slices, and at `opt-level = "s"` and `"z"`, which is what most firmwares
/// ship, the zip that pairs two of them is a call: the chunk lengths go
/// through memory, come back as unknowns, and every index into a chunk is
/// checked again. An array's length is in its type.
#[inline(always)]
fn each_run<'s, 'd, S, D, const N: usize, const M: usize>(
    mut src: &'s [S],
    mut dst: &'d mut [D],
    mut f: impl FnMut(&[S; N], &mut [D; M]),
) -> (&'s [S], &'d mut [D]) {
    while let Some((s, rest)) = src.split_first_chunk() {
        if dst.len() < M {
            break;
        }
        let Some((d, room)) = core::mem::take(&mut dst).split_first_chunk_mut() else {
            break;
        };
        f(s, d);
        src = rest;
        dst = room;
    }
    (src, dst)
}

/// RGB565 (LE) → RGB888. `src` holds `pixels × 2` bytes, `dst` `pixels × 3`.
pub fn rgb565_to_rgb888(src: &[u8], dst: &mut [u8]) -> Result<usize> {
    if src.len() % 2 != 0 {
        return Err(Error::InvalidGeometry);
    }
    let pixels = src.len() / 2;
    expect_len(dst, pixels * 3)?;
    // FAST ARM: the source IS u16. Each pixel costs one halfword load where
    // the byte path needs two loads, a shift and an or. The destination is
    // three bytes a pixel and cannot be viewed, so only the read side moves.
    if let Some(sv) = as_u16(src) {
        let dv = &mut dst[..pixels * 3];
        // EIGHT. Sixteen measured +39.6% against a 0.0% null arm on an
        // ESP32-S3 (2026-09-19): the three-byte destination store is what
        // limits this body, and widening only adds live values.
        //
        // Three byte stores, not a three-byte copy: at `opt-level = "z"` a
        // `copy_from_slice` of three bytes is a call to `memcpy`, per pixel.
        let (svt, dvt) = each_run(sv, dv, |s: &[u16; 8], d: &mut [u8; 24]| {
            unroll!(K in 0 1 2 3 4 5 6 7 => {
                [d[K * 3], d[K * 3 + 1], d[K * 3 + 2]] = unpack_rgb565(s[K]);
            });
        });
        for (s, d) in svt.iter().zip(dvt.chunks_exact_mut(3)) {
            d.copy_from_slice(&unpack_rgb565(*s));
        }
        return Ok(pixels);
    }

    // BYTE ARM: the oracle, and the misaligned fallback.
    // Four pixels per trip: one 2-byte load and one 3-byte store per trip is
    // mostly loop overhead and a dependent load-store pair. Same unpack.
    let body = pixels / 8 * 8;
    let (sb, st) = src.split_at(body * 2);
    let (db, dt) = dst[..pixels * 3].split_at_mut(body * 3);
    for (s, d) in sb.chunks_exact(16).zip(db.chunks_exact_mut(24)) {
        d[0..3].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[0], s[1]])));
        d[3..6].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[2], s[3]])));
        d[6..9].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[4], s[5]])));
        d[9..12].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[6], s[7]])));
        d[12..15].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[8], s[9]])));
        d[15..18].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[10], s[11]])));
        d[18..21].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[12], s[13]])));
        d[21..24].copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[14], s[15]])));
    }
    for (s, d) in st.chunks_exact(2).zip(dt.chunks_exact_mut(3)) {
        d.copy_from_slice(&unpack_rgb565(u16::from_le_bytes([s[0], s[1]])));
    }
    Ok(pixels)
}

/// RGB888 → RGB565 (LE).
pub fn rgb888_to_rgb565(src: &[u8], dst: &mut [u8]) -> Result<usize> {
    if src.len() % 3 != 0 {
        return Err(Error::InvalidGeometry);
    }
    let pixels = src.len() / 3;
    expect_len(dst, pixels * 2)?;
    // FAST ARM: the destination IS u16 -- one halfword store a pixel where
    // the byte path needs two. The source is three bytes a pixel and cannot
    // be viewed, so only the write side moves.
    if let Some(dv) = as_u16_mut(&mut dst[..pixels * 2]) {
        let (st, dvt) = each_run(src, dv, |s: &[u8; 48], d: &mut [u16; 16]| {
            unroll!(K in 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 => {
                d[K] = pack_rgb565(s[K * 3], s[K * 3 + 1], s[K * 3 + 2]);
            });
        });
        for (s, d) in st.chunks_exact(3).zip(dvt.iter_mut()) {
            *d = pack_rgb565(s[0], s[1], s[2]);
        }
        return Ok(pixels);
    }

    // BYTE ARM: the oracle, and the misaligned fallback.
    // Eight pixels per trip, as in rgb565_to_rgb888. Same pack.
    let dst = &mut dst[..pixels * 2];
    let (st, dt) = each_run(src, dst, |s: &[u8; 24], d: &mut [u8; 16]| {
        d[0..2].copy_from_slice(&pack_rgb565(s[0], s[1], s[2]).to_le_bytes());
        d[2..4].copy_from_slice(&pack_rgb565(s[3], s[4], s[5]).to_le_bytes());
        d[4..6].copy_from_slice(&pack_rgb565(s[6], s[7], s[8]).to_le_bytes());
        d[6..8].copy_from_slice(&pack_rgb565(s[9], s[10], s[11]).to_le_bytes());
        d[8..10].copy_from_slice(&pack_rgb565(s[12], s[13], s[14]).to_le_bytes());
        d[10..12].copy_from_slice(&pack_rgb565(s[15], s[16], s[17]).to_le_bytes());
        d[12..14].copy_from_slice(&pack_rgb565(s[18], s[19], s[20]).to_le_bytes());
        d[14..16].copy_from_slice(&pack_rgb565(s[21], s[22], s[23]).to_le_bytes());
    });
    for (s, d) in st.chunks_exact(3).zip(dt.chunks_exact_mut(2)) {
        d.copy_from_slice(&pack_rgb565(s[0], s[1], s[2]).to_le_bytes());
    }
    Ok(pixels)
}

/// YUYV (Y0 U Y1 V) → RGB888. `src` holds `pixels × 2` bytes (pixels even).
pub fn yuyv_to_rgb888(src: &[u8], dst: &mut [u8]) -> Result<usize> {
    if src.len() % 4 != 0 {
        return Err(Error::InvalidGeometry);
    }
    let pixels = src.len() / 2;
    expect_len(dst, pixels * 3)?;
    // Four pixels (two macropixels) per trip. Same conversions.
    // Four pixels per trip. EIGHT measured +1.9% worse on the S3
    // (334,759 -> 340,999 ps/px, 2026-09-19): this body already carries two
    // full colour conversions, so it is not loop-overhead-bound.
    let body = pixels / 4 * 4;
    let (sb, st) = src.split_at(body * 2);
    let (db, dt) = dst[..pixels * 3].split_at_mut(body * 3);
    for (s, d) in sb.chunks_exact(8).zip(db.chunks_exact_mut(12)) {
        let c = Chroma::new(s[1], s[3]);
        d[0..3].copy_from_slice(&c.rgb(s[0]));
        d[3..6].copy_from_slice(&c.rgb(s[2]));
        let c = Chroma::new(s[5], s[7]);
        d[6..9].copy_from_slice(&c.rgb(s[4]));
        d[9..12].copy_from_slice(&c.rgb(s[6]));
    }
    for (s, d) in st.chunks_exact(4).zip(dt.chunks_exact_mut(6)) {
        let c = Chroma::new(s[1], s[3]);
        d[..3].copy_from_slice(&c.rgb(s[0]));
        d[3..].copy_from_slice(&c.rgb(s[2]));
    }
    Ok(pixels)
}

/// YUYV → RGB565 (LE).
pub fn yuyv_to_rgb565(src: &[u8], dst: &mut [u8]) -> Result<usize> {
    if src.len() % 4 != 0 {
        return Err(Error::InvalidGeometry);
    }
    let pixels = src.len() / 2;
    expect_len(dst, pixels * 2)?;
    // FAST ARM: the destination IS u16 -- one halfword store a pixel.
    if let Some(dv) = as_u16_mut(&mut dst[..pixels * 2]) {
        // FOUR macropixels. Eight measured +8.3% against a 0.0% null arm.
        let (st, dvt) = each_run(src, dv, |s: &[u8; 16], d: &mut [u16; 8]| {
            unroll!(K in 0 1 2 3 => {
                let c = Chroma::new(s[K * 4 + 1], s[K * 4 + 3]);
                let [r0, g0, b0] = c.rgb(s[K * 4]);
                let [r1, g1, b1] = c.rgb(s[K * 4 + 2]);
                d[K * 2] = pack_rgb565(r0, g0, b0);
                d[K * 2 + 1] = pack_rgb565(r1, g1, b1);
            });
        });
        for (s, d) in st.chunks_exact(4).zip(dvt.chunks_exact_mut(2)) {
            let c = Chroma::new(s[1], s[3]);
            let [r0, g0, b0] = c.rgb(s[0]);
            let [r1, g1, b1] = c.rgb(s[2]);
            d[0] = pack_rgb565(r0, g0, b0);
            d[1] = pack_rgb565(r1, g1, b1);
        }
        return Ok(pixels);
    }

    // BYTE ARM: the oracle, and the misaligned fallback.
    // Eight pixels (four macropixels) per trip. Same conversions and pack.
    let dst = &mut dst[..pixels * 2];
    let (st, dt) = each_run(src, dst, |s: &[u8; 16], d: &mut [u8; 16]| {
        for (i, o) in [(0usize, 0usize), (4, 4), (8, 8), (12, 12)] {
            let c = Chroma::new(s[i + 1], s[i + 3]);
            let [r0, g0, b0] = c.rgb(s[i]);
            let [r1, g1, b1] = c.rgb(s[i + 2]);
            d[o..o + 2].copy_from_slice(&pack_rgb565(r0, g0, b0).to_le_bytes());
            d[o + 2..o + 4].copy_from_slice(&pack_rgb565(r1, g1, b1).to_le_bytes());
        }
    });
    for (s, d) in st.chunks_exact(4).zip(dt.chunks_exact_mut(4)) {
        let c = Chroma::new(s[1], s[3]);
        let [r0, g0, b0] = c.rgb(s[0]);
        let [r1, g1, b1] = c.rgb(s[2]);
        d[..2].copy_from_slice(&pack_rgb565(r0, g0, b0).to_le_bytes());
        d[2..].copy_from_slice(&pack_rgb565(r1, g1, b1).to_le_bytes());
    }
    Ok(pixels)
}

/// YUYV → Gray8: the luma bytes.
pub fn yuyv_to_gray8(src: &[u8], dst: &mut [u8]) -> Result<usize> {
    if src.len() % 2 != 0 {
        return Err(Error::InvalidGeometry);
    }
    let pixels = src.len() / 2;
    expect_len(dst, pixels)?;
    // Sixteen pixels (32 source bytes) per trip. One pixel per trip is a
    // single dependent load-store pair wrapped in loop overhead, which an
    // in-order core cannot overlap; sixteen give the loads room to pipeline.
    // Same bytes selected, so the output is identical.
    let dst = &mut dst[..pixels];
    let (st, dt) = each_run(src, dst, |s: &[u8; 32], d: &mut [u8; 16]| {
        unroll!(K in 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 => {
            d[K] = s[K * 2];
        });
    });
    for (s, d) in st.chunks_exact(2).zip(dt.iter_mut()) {
        *d = s[0];
    }
    Ok(pixels)
}

/// The rounded means of two 2×2 boxes: `a` holds four pixels of one row, `b`
/// the four below them. Bytes 0 and 2 of the result, the rest is residue.
///
/// Every other byte of a word has eight clear bits above it once masked, and
/// a box sums to at most `4 · 255 + 2`, ten bits, so two boxes add side by
/// side in one word.
#[inline]
const fn mean4x2_gray8(a: u32, b: u32) -> u32 {
    const EVEN: u32 = 0x00FF_00FF;
    let sum = (a & EVEN) + ((a >> 8) & EVEN) + (b & EVEN) + ((b >> 8) & EVEN);
    (sum + 0x0002_0002) >> 2
}

/// 2× box downscale of a Gray8 image; odd trailing rows/columns are dropped.
/// Returns the output geometry.
pub fn downscale2x_gray8(src: &[u8], width: u32, height: u32, dst: &mut [u8]) -> Result<Geometry> {
    let (w, h) = (width as usize, height as usize);
    expect_image(src, w, h, 1)?;
    let (ow, oh) = (w / 2, h / 2);
    let out = Geometry::new(ow as u32, oh as u32, PixelFormat::Gray8)?;
    expect_len(dst, ow * oh)?;
    // WORD ARM: the image is words and so is every row of it. One load
    // brings four pixels and both boxes of a word pair add at once.
    if w % 4 == 0 {
        if let Some(words) = as_i32(&src[..w * h]) {
            // `Geometry::new` refused a zero width, so no chunk is empty.
            let rows = words.chunks_exact(w / 4 * 2);
            for (rows, drow) in rows.zip(dst[..ow * oh].chunks_exact_mut(ow)) {
                let (r0, r1) = rows.split_at(w / 4);
                for ((a, b), d) in r0.iter().zip(r1).zip(drow.chunks_exact_mut(2)) {
                    let m = mean4x2_gray8(*a as u32, *b as u32);
                    d[0] = m as u8;
                    d[1] = (m >> 16) as u8;
                }
            }
            return Ok(out);
        }
    }

    // BYTE ARM: the oracle, and every width or address that is not words.
    // Slice both source rows to exactly the span this row reads and slice the
    // destination row too, then walk them as fixed 2-byte chunks. Indexing
    // `r0[2 * ox + 1]` and `dst[oy * ow + ox]` left the compiler unable to
    // prove either index in range, so each output pixel carried its own
    // bounds checks. Same arithmetic, same order, identical output bytes.
    let span = ow * 2;
    for oy in 0..oh {
        let r0 = &src[(2 * oy) * w..(2 * oy) * w + span];
        let r1 = &src[(2 * oy + 1) * w..(2 * oy + 1) * w + span];
        let drow = &mut dst[oy * ow..oy * ow + ow];
        // Two output pixels per trip: one 4-load/1-store body is mostly loop
        // overhead. Same sums, same rounding.
        // Two output pixels per trip. FOUR measured +2.8% WORSE on the S3
        // (234,060 -> 240,629 ps/px_out, 2026-09-19): past two, this body
        // stops being loop-overhead-bound and starts costing registers.
        let pairs = ow / 2 * 2;
        let (r0b, r0t) = r0.split_at(pairs * 2);
        let (r1b, r1t) = r1.split_at(pairs * 2);
        let (db, dt) = drow.split_at_mut(pairs);
        for ((a, b), d) in r0b
            .chunks_exact(4)
            .zip(r1b.chunks_exact(4))
            .zip(db.chunks_exact_mut(2))
        {
            let s0 = u32::from(a[0]) + u32::from(a[1]) + u32::from(b[0]) + u32::from(b[1]);
            let s1 = u32::from(a[2]) + u32::from(a[3]) + u32::from(b[2]) + u32::from(b[3]);
            d[0] = ((s0 + 2) / 4) as u8;
            d[1] = ((s1 + 2) / 4) as u8;
        }
        for ((a, b), d) in r0t
            .chunks_exact(2)
            .zip(r1t.chunks_exact(2))
            .zip(dt.iter_mut())
        {
            let sum = u32::from(a[0]) + u32::from(a[1]) + u32::from(b[0]) + u32::from(b[1]);
            *d = ((sum + 2) / 4) as u8;
        }
    }
    Ok(out)
}

/// 2× box downscale of an RGB565 (LE) image, per channel.
pub fn downscale2x_rgb565(src: &[u8], width: u32, height: u32, dst: &mut [u8]) -> Result<Geometry> {
    let (w, h) = (width as usize, height as usize);
    expect_image(src, w, h, 2)?;
    let (ow, oh) = (w / 2, h / 2);
    let out = Geometry::new(ow as u32, oh as u32, PixelFormat::Rgb565)?;
    expect_len(dst, ow * oh * 2)?;
    // Hoist the two source rows and the destination row per output row, then
    // walk them as fixed 4-byte (two-pixel) chunks. Indexing the whole `src`
    // through a closure that re-derived `(y * w + x) * 2` cost four
    // bounds-checked pairs of loads per output pixel; the gray8 twin has
    // always sliced its rows, which is why it ran ~6x faster for the same
    // shape of work. The arithmetic below is unchanged, so every output byte
    // is identical.
    // FAST ARM: both sides are u16, so a source pixel is one halfword load
    // and an output pixel one halfword store -- this kernel reads FOUR and
    // writes one, so it pays the marshalling five times per output pixel.
    if let (Some(sv), Some(dvv)) = (as_u16(src), as_u16_mut(&mut dst[..ow * oh * 2])) {
        for oy in 0..oh {
            let r0 = &sv[(2 * oy) * w..(2 * oy) * w + ow * 2];
            let r1 = &sv[(2 * oy + 1) * w..(2 * oy + 1) * w + ow * 2];
            let drow = &mut dvv[oy * ow..oy * ow + ow];
            // FOUR output pixels a trip. The byte arm's measured best width
            // was ONE, but that body carried eight byte loads plus the shifts
            // and ors to assemble them; this one carries four halfword loads,
            // so the stopping point is a different question and is measured
            // here rather than inherited.
            // FOUR. Eight measured +10.7% against a 0.0% null arm on an
            // ESP32-S3 (2026-09-19); one measured +14.9% worse than four.
            // The stop moved from 1 (the byte arm) to 4 when the loads became
            // halfwords, which is why it was re-measured rather than
            // inherited.
            let mut c0 = r0.chunks_exact(8);
            let mut c1 = r1.chunks_exact(8);
            let mut cd = drow.chunks_exact_mut(4);
            for ((s0, s1), d) in c0.by_ref().zip(c1.by_ref()).zip(cd.by_ref()) {
                unroll!(K in 0 1 2 3 => {
                    d[K] = mean4_rgb565([s0[K * 2], s0[K * 2 + 1], s1[K * 2], s1[K * 2 + 1]]);
                });
            }
            for ((s0, s1), d) in c0
                .remainder()
                .chunks_exact(2)
                .zip(c1.remainder().chunks_exact(2))
                .zip(cd.into_remainder().iter_mut())
            {
                *d = mean4_rgb565([s0[0], s0[1], s1[0], s1[1]]);
            }
        }
        return Ok(out);
    }

    // BYTE ARM: the oracle, and the misaligned fallback.
    let stride = w * 2;
    let span = ow * 4; // the two-pixel columns this row actually reads
    for oy in 0..oh {
        let r0 = &src[(2 * oy) * stride..(2 * oy) * stride + span];
        let r1 = &src[(2 * oy + 1) * stride..(2 * oy + 1) * stride + span];
        let drow = &mut dst[oy * ow * 2..oy * ow * 2 + ow * 2];
        for ((s0, s1), d) in r0
            .chunks_exact(4)
            .zip(r1.chunks_exact(4))
            .zip(drow.chunks_exact_mut(2))
        {
            let q0 = u16::from_le_bytes([s0[0], s0[1]]);
            let q1 = u16::from_le_bytes([s0[2], s0[3]]);
            let q2 = u16::from_le_bytes([s1[0], s1[1]]);
            let q3 = u16::from_le_bytes([s1[2], s1[3]]);
            d.copy_from_slice(&mean4_rgb565([q0, q1, q2, q3]).to_le_bytes());
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb565_pack_unpack_extremes_and_round_trip() {
        assert_eq!(pack_rgb565(255, 255, 255), 0xFFFF);
        assert_eq!(pack_rgb565(0, 0, 0), 0);
        assert_eq!(unpack_rgb565(0xFFFF), [255, 255, 255]);
        assert_eq!(unpack_rgb565(0xF800), [255, 0, 0]);
        assert_eq!(unpack_rgb565(0x07E0), [0, 255, 0]);
        assert_eq!(unpack_rgb565(0x001F), [0, 0, 255]);
        // round trip within quantisation
        for &(r, g, b) in &[(10u8, 200u8, 77u8), (128, 128, 128), (1, 2, 3)] {
            let [r2, g2, b2] = unpack_rgb565(pack_rgb565(r, g, b));
            assert!((i32::from(r) - i32::from(r2)).abs() <= 7);
            assert!((i32::from(g) - i32::from(g2)).abs() <= 3);
            assert!((i32::from(b) - i32::from(b2)).abs() <= 7);
        }
    }

    #[test]
    fn clamp_is_clamp() {
        for v in (-70_000..70_000).chain([i32::MIN, i32::MAX]) {
            assert_eq!(i32::from(clamp(v)), v.clamp(0, 255), "{v}");
        }
    }

    /// What `mean4_rgb565` replaced, one channel at a time.
    fn mean4_by_channel(q: [u16; 4]) -> u16 {
        let px = q.map(unpack_rgb565);
        let m = |c: usize| ((px.iter().map(|p| u32::from(p[c])).sum::<u32>() + 2) / 4) as u8;
        pack_rgb565(m(0), m(1), m(2))
    }

    #[test]
    fn mean4_is_the_per_channel_mean() {
        // Each channel alone, every multiset of four levels.
        for (shift, top) in [(0u32, 32u16), (11, 32), (5, 64)] {
            for a in 0..top {
                for b in 0..=a {
                    for c in 0..=b {
                        for d in 0..=c {
                            let q = [a << shift, b << shift, c << shift, d << shift];
                            assert_eq!(mean4_rgb565(q), mean4_by_channel(q), "{q:04x?}");
                        }
                    }
                }
            }
        }
        // All three together: noise, with full-scale pixels mixed in so the
        // fields reach their largest sums side by side.
        let mut s = 0x565_565u64;
        for i in 0..400_000u32 {
            s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            let mut q: [u16; 4] = core::array::from_fn(|k| (s >> (16 * k)) as u16);
            for (k, p) in q.iter_mut().enumerate() {
                if i >> k & 1 == 1 {
                    *p = 0xFFFF;
                }
            }
            assert_eq!(mean4_rgb565(q), mean4_by_channel(q), "{q:04x?}");
        }
    }

    #[test]
    fn yuv_known_points() {
        assert_eq!(yuv_to_rgb(128, 128, 128), [128, 128, 128]);
        assert_eq!(yuv_to_rgb(255, 128, 128), [255, 255, 255]);
        assert_eq!(yuv_to_rgb(0, 128, 128), [0, 0, 0]);
        // pure red in JFIF: Y=76, Cb=85, Cr=255
        let [r, g, b] = yuv_to_rgb(76, 85, 255);
        assert!(r >= 250 && g <= 3 && b <= 3, "{r} {g} {b}");
        // pure blue: Y=29, Cb=255, Cr=107
        let [r, g, b] = yuv_to_rgb(29, 255, 107);
        assert!(b >= 250 && r <= 3 && g <= 3, "{r} {g} {b}");
    }

    #[test]
    fn conversions_and_sizes() {
        let rgb = [255u8, 0, 0, 0, 255, 0];
        let mut p = [0u8; 4];
        assert_eq!(rgb888_to_rgb565(&rgb, &mut p).unwrap(), 2);
        assert_eq!(p, [0x00, 0xF8, 0xE0, 0x07]);
        let mut back = [0u8; 6];
        assert_eq!(rgb565_to_rgb888(&p, &mut back).unwrap(), 2);
        assert_eq!(back, rgb);
        let mut small = [0u8; 3];
        assert_eq!(
            rgb565_to_rgb888(&p, &mut small),
            Err(Error::BufferTooSmall { needed: 6 })
        );
        assert_eq!(
            rgb565_to_rgb888(&p[..3], &mut back),
            Err(Error::InvalidGeometry)
        );

        let yuyv = [128u8, 128, 255, 128];
        let mut rgb = [0u8; 6];
        assert_eq!(yuyv_to_rgb888(&yuyv, &mut rgb).unwrap(), 2);
        assert_eq!(rgb, [128, 128, 128, 255, 255, 255]);
        let mut g = [0u8; 2];
        yuyv_to_gray8(&yuyv, &mut g).unwrap();
        assert_eq!(g, [128, 255]);
        let mut p = [0u8; 4];
        yuyv_to_rgb565(&yuyv, &mut p).unwrap();
        assert_eq!(&p[2..], &[0xFF, 0xFF]);
    }

    #[test]
    fn downscale_drops_odd_edges_and_rounds_to_nearest() {
        // 4x2 gray
        let src = [0u8, 4, 8, 12, 4, 8, 12, 16];
        let mut dst = [0u8; 2];
        let g = downscale2x_gray8(&src, 4, 2, &mut dst).unwrap();
        assert_eq!((g.width, g.height), (2, 1));
        assert_eq!(dst, [4, 12]);
        // a 5x3 image loses its last column and row: 2x1 out of it
        let src = [10u8; 15];
        let mut dst = [0u8; 2];
        let g = downscale2x_gray8(&src, 5, 3, &mut dst).unwrap();
        assert_eq!((g.width, g.height), (2, 1));
        assert_eq!(dst, [10, 10]);
        // (1 + 2 + 3 + 4 + 2) / 4 = 3: nearest, not floor
        let src = [1u8, 2, 3, 4];
        let mut dst = [0u8; 1];
        downscale2x_gray8(&src, 2, 2, &mut dst).unwrap();
        assert_eq!(dst, [3]);

        // 2x2 rgb565 of one colour averages to itself
        let c = pack_rgb565(200, 100, 50).to_le_bytes();
        let src: std::vec::Vec<u8> = c.iter().copied().cycle().take(8).collect();
        let mut dst = [0u8; 2];
        downscale2x_rgb565(&src, 2, 2, &mut dst).unwrap();
        assert_eq!(dst, c);
        let mut tiny = [0u8; 1];
        assert_eq!(
            downscale2x_rgb565(&src, 2, 2, &mut tiny),
            Err(Error::BufferTooSmall { needed: 2 })
        );
    }
}
