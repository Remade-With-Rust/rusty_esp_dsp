//! A stride or an image size whose extent does not fit `usize` is
//! `InvalidGeometry`: not a panic, and above all not a wrapped small number
//! that a short buffer then satisfies.

use rusty_esp_core::error::Error;
use rusty_esp_dsp::block::{residual_4x4, sad_4x4, sad_8x8, sad_16x16};
use rusty_esp_dsp::pixel::downscale2x_rgb565;

#[test]
fn a_stride_past_usize_is_refused() {
    let p = [7u8; 256];
    // each makes `(H - 1) * stride + W` wrap to something at most 256
    let (s16, s8, s4) = (usize::MAX / 15, usize::MAX / 7 + 1, usize::MAX / 3 + 1);
    let bad = Err(Error::InvalidGeometry);
    assert_eq!(sad_16x16(&p, s16, &p, 16), bad);
    assert_eq!(sad_16x16(&p, 16, &p, s16), bad);
    assert_eq!(sad_8x8(&p, s8, &p, 16), bad);
    assert_eq!(sad_4x4(&p, 16, &p, s4), bad);
    assert_eq!(
        residual_4x4(&p, s4, &p, 16).err(),
        Some(Error::InvalidGeometry)
    );
    // large but real is still a size, named
    assert_eq!(
        sad_4x4(&p, 1 << 20, &p, 16),
        Err(Error::BufferTooSmall {
            needed: (3 << 20) + 4
        })
    );
}

#[test]
fn an_image_past_usize_is_refused() {
    let mut out = [0u8; 8];
    assert_eq!(
        downscale2x_rgb565(&[0; 8], u32::MAX, u32::MAX, &mut out),
        Err(Error::InvalidGeometry)
    );
}
