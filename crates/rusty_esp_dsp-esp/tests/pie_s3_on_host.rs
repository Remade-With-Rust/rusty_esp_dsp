//! The ESP32-S3 twins, run on the host.
//!
//! `pie_s3.rs` is `cfg(target_arch = "xtensa")` in the library, so until now
//! its control flow -- which arm a length takes, how many trips that is, what
//! is left to the tail -- was exercised only on a board, at the lengths the
//! board run happened to use. This file compiles the SAME source and
//! interprets the same `asm!` text: `extern crate self as core` makes
//! `core::arch::asm!` resolve to the macro below, which hands the template
//! and the operands to a small interpreter of the instructions the module
//! uses, with the semantics its own header records from the silicon.
//!
//! The interpreter is not the board and claims nothing about cycles. What it
//! adds is that it REFUSES: an access that leaves the buffers a test handed
//! out, a vector store to an address that is not 16-byte aligned, and a loop
//! that does not end are all failures here, where the chip would carry on
//! with somebody else's memory.
#![cfg(not(target_arch = "xtensa"))]
#![allow(unsafe_code)]
#![recursion_limit = "1024"]

extern crate self as core;

use rusty_esp_dsp::{block, pixel, sample};

/// What `core::arch::asm!` names inside `pie_s3.rs`.
mod arch {
    /// Splits a template from its operands, then the operands by direction.
    macro_rules! interpreted_asm {
        (@t [$($l:literal)*] $x:literal, $($r:tt)*) => {
            $crate::arch::asm!(@t [$($l)* $x] $($r)*)
        };
        (@t [$($l:literal)*] $($r:tt)*) => { $crate::arch::asm!(@o [$($l)*] [] [] $($r)*) };
        (@o $l:tt [$($i:tt)*] [$($o:tt)*] $n:ident = in(reg) $e:expr, $($r:tt)*) => {
            $crate::arch::asm!(@o $l [$($i)* ($n $e)] [$($o)*] $($r)*)
        };
        (@o $l:tt [$($i:tt)*] [$($o:tt)*] $n:ident = inout(reg) $e:expr => _, $($r:tt)*) => {
            $crate::arch::asm!(@o $l [$($i)* ($n $e)] [$($o)*] $($r)*)
        };
        (@o $l:tt [$($i:tt)*] [$($o:tt)*] $n:ident = inout(reg) $e:expr, $($r:tt)*) => {
            $crate::arch::asm!(@o $l [$($i)* ($n $e)] [$($o)* ($n $e)] $($r)*)
        };
        (@o $l:tt $i:tt $o:tt $n:ident = out(reg) _, $($r:tt)*) => {
            $crate::arch::asm!(@o $l $i $o $($r)*)
        };
        (@o $l:tt $i:tt [$($o:tt)*] $n:ident = out(reg) $e:expr, $($r:tt)*) => {
            $crate::arch::asm!(@o $l $i [$($o)* ($n $e)] $($r)*)
        };
        (@o [$($l:literal)*] [$(($n:ident $e:expr))*] [$(($m:ident $f:expr))*]
            options(nostack) $(,)?) => {{
            let mut regs = $crate::pie::Regs::default();
            $(regs.set(stringify!($n), $crate::pie::Word::bits($e));)*
            $crate::pie::run(&[$($l),*], &mut regs);
            $($f = $crate::pie::Word::from_bits(regs.get(stringify!($m)));)*
        }};
        ($($r:tt)*) => { $crate::arch::asm!(@t [] $($r)*) };
    }
    pub(crate) use interpreted_asm as asm;
}

#[path = "../src/pie_s3.rs"]
#[allow(dead_code, unused_unsafe, unused_assignments, unused_mut, clippy::all)]
#[allow(clippy::undocumented_unsafe_blocks)]
mod pie_s3;

/// The interpreter.
mod pie {
    use std::cell::RefCell;
    use std::collections::HashMap;

    /// A value that lives in a general register. Wider than the chip's 32
    /// bits so that a host pointer fits; every use here is an address, a
    /// count or a shift, none of which can tell.
    pub trait Word: Copy {
        fn bits(self) -> u64;
        fn from_bits(v: u64) -> Self;
    }
    impl Word for usize {
        fn bits(self) -> u64 {
            self as u64
        }
        fn from_bits(v: u64) -> Self {
            v as usize
        }
    }
    impl Word for u32 {
        fn bits(self) -> u64 {
            u64::from(self)
        }
        fn from_bits(v: u64) -> Self {
            v as u32
        }
    }
    impl<T> Word for *const T {
        fn bits(self) -> u64 {
            self as usize as u64
        }
        fn from_bits(v: u64) -> Self {
            v as usize as *const T
        }
    }
    impl<T> Word for *mut T {
        fn bits(self) -> u64 {
            self as usize as u64
        }
        fn from_bits(v: u64) -> Self {
            v as usize as *mut T
        }
    }

    #[derive(Default)]
    pub struct Regs(HashMap<String, u64>);
    impl Regs {
        pub fn set(&mut self, name: &str, v: u64) {
            self.0.insert(name.to_owned(), v);
        }
        pub fn get(&self, name: &str) -> u64 {
            *self.0.get(name).unwrap_or_else(|| panic!("{name} unset"))
        }
    }

    /// The arena a test's buffers live in, and the parts of it that belong
    /// to somebody: `(start, end, writable)`.
    #[derive(Default)]
    struct Map {
        arena: (u64, u64),
        owned: Vec<(u64, u64, bool)>,
    }
    thread_local! {
        static MAP: RefCell<Map> = RefCell::default();
    }
    pub fn watch(arena: &[u8]) {
        let a = arena.as_ptr() as u64;
        MAP.with_borrow_mut(|m| {
            m.arena = (a, a + arena.len() as u64);
            m.owned.clear();
        });
    }
    pub fn own<T>(b: &[T], writable: bool) {
        let a = b.as_ptr() as u64;
        let end = a + size_of_val(b) as u64;
        MAP.with_borrow_mut(|m| m.owned.push((a, end, writable)));
    }

    /// Inside the arena, a store must lie wholly in a writable buffer, and a
    /// load must touch a buffer: the unaligned idiom loads the aligned block
    /// CONTAINING an address, so its first and last block may hang over the
    /// ends of a slice but never lie outside it. Addresses out of the arena
    /// are the kernels' own locals.
    fn check(at: u64, len: u64, store: bool) {
        let ok = MAP.with_borrow(|m| {
            at + len <= m.arena.0
                || at >= m.arena.1
                || m.owned.iter().any(|&(a, e, w)| {
                    if store {
                        w && at >= a && at + len <= e
                    } else {
                        at < e && at + len > a
                    }
                })
        });
        let what = if store { "store" } else { "load" };
        assert!(ok, "{what} of {len} bytes outside every buffer");
    }
    fn load<const N: usize>(at: u64) -> [u8; N] {
        check(at, N as u64, false);
        // SAFETY: `check` keeps an arena address inside the live arena (the
        // buffers sit at least a block away from both its ends), and any
        // other address is a live local of the kernel being interpreted.
        unsafe { (at as usize as *const [u8; N]).read_unaligned() }
    }
    fn store<const N: usize>(at: u64, v: [u8; N]) {
        assert_eq!(at % N as u64, 0, "a {N}-byte store to a misaligned address");
        check(at, N as u64, true);
        // SAFETY: as for `load`; the kernel holds `&mut` to what it stores.
        unsafe { (at as usize as *mut [u8; N]).write_unaligned(v) }
    }

    type Q = [u8; 16];
    fn h(q: Q) -> [i16; 8] {
        std::array::from_fn(|k| i16::from_le_bytes([q[2 * k], q[2 * k + 1]]))
    }
    fn w(q: Q) -> [i32; 4] {
        std::array::from_fn(|k| i32::from_le_bytes(q[4 * k..4 * k + 4].try_into().unwrap()))
    }
    fn of_h(v: [i16; 8]) -> Q {
        std::array::from_fn(|k| v[k / 2].to_le_bytes()[k % 2])
    }
    fn of_w(v: [i32; 4]) -> Q {
        std::array::from_fn(|k| v[k / 4].to_le_bytes()[k % 4])
    }
    fn hh(a: Q, b: Q, f: impl Fn(i16, i16) -> i16) -> Q {
        let (a, b) = (h(a), h(b));
        of_h(std::array::from_fn(|k| f(a[k], b[k])))
    }
    fn ww(a: Q, b: Q, f: impl Fn(i32, i32) -> i32) -> Q {
        let (a, b) = (w(a), w(b));
        of_w(std::array::from_fn(|k| f(a[k], b[k])))
    }
    fn bb(a: Q, b: Q, f: impl Fn(i8, i8) -> i8) -> Q {
        std::array::from_fn(|k| f(a[k] as i8, b[k] as i8) as u8)
    }
    /// Lanes of `n` bytes, interleaved across the pair.
    fn zip(a: Q, b: Q, n: usize) -> (Q, Q) {
        let at = |i: usize| {
            let (lane, byte) = (i / n, i % n);
            [a, b][lane % 2][lane / 2 * n + byte]
        };
        (std::array::from_fn(at), std::array::from_fn(|i| at(i + 16)))
    }
    /// The reverse: even lanes to the first, odd lanes to the second.
    fn unzip(a: Q, b: Q, n: usize) -> (Q, Q) {
        let at = |i: usize, odd: usize| {
            let j = (i / n * 2 + odd) * n + i % n;
            [a, b][j / 16][j % 16]
        };
        (
            std::array::from_fn(|i| at(i, 0)),
            std::array::from_fn(|i| at(i, 1)),
        )
    }
    fn funnel(lo: Q, hi: Q, by: usize) -> Q {
        std::array::from_fn(|k| [lo, hi][(k + by) / 16][(k + by) % 16])
    }
    /// Forty bits, sign-extended.
    fn acc40(v: i64) -> i64 {
        (v << 24) >> 24
    }
    fn mask(b: bool) -> i16 {
        -i16::from(b)
    }

    pub fn run(lines: &[&str], r: &mut Regs) {
        let mut q = [[0xEEu8; 16]; 8];
        let (mut sar, mut sar_byte) = (0u64, 0usize);
        let mut accx = 0i64;
        let mut qacc = [0i64; 8];
        let (mut pc, mut steps) = (0usize, 0usize);
        while pc < lines.len() {
            steps += 1;
            assert!(steps < 200_000, "a loop that does not end");
            let line = lines[pc];
            pc += 1;
            if line.ends_with(':') {
                continue;
            }
            let (op, rest) = line.split_once(' ').unwrap_or((line, ""));
            let a: Vec<&str> = rest.split(',').map(str::trim).collect();
            let qi = |k: usize| a[k].strip_prefix('q').unwrap().parse::<usize>().unwrap();
            let name = |k: usize| a[k].trim_start_matches('{').trim_end_matches('}');
            let imm = |k: usize| a[k].parse::<i64>().unwrap() as u64;
            // a register, or an immediate where the form takes one
            let val = |r: &Regs, k: usize| {
                if a[k].starts_with('{') {
                    r.get(name(k))
                } else {
                    imm(k)
                }
            };
            let bump = |r: &mut Regs, k: usize, by: u64| {
                let v = r.get(name(k)).wrapping_add(by);
                r.set(name(k), v);
            };
            match op {
                "ee.vld.128.ip" | "ee.vld.128.xp" => {
                    q[qi(0)] = load(r.get(name(1)) & !15);
                    let by = val(r, 2);
                    bump(r, 1, by);
                }
                "ee.ld.128.usar.ip" => {
                    let at = r.get(name(1));
                    sar_byte = (at & 15) as usize;
                    q[qi(0)] = load(at & !15);
                    bump(r, 1, imm(2));
                }
                "ee.src.q" => q[qi(0)] = funnel(q[qi(1)], q[qi(2)], sar_byte),
                "ee.src.q.ld.ip" => {
                    let (x, y) = (qi(3), qi(4));
                    let window = funnel(q[x], q[y], sar_byte);
                    q[qi(0)] = load(r.get(name(1)) & !15);
                    q[x] = window;
                    bump(r, 1, imm(2));
                }
                "ee.vst.128.ip" => {
                    store(r.get(name(1)), q[qi(0)]);
                    bump(r, 1, imm(2));
                }
                "ee.vld.l.64.ip" => {
                    let v: [u8; 8] = load(r.get(name(1)) & !7);
                    q[qi(0)][..8].copy_from_slice(&v);
                    bump(r, 1, imm(2));
                }
                "ee.vst.l.64.ip" | "ee.vst.h.64.ip" => {
                    let half = if op == "ee.vst.l.64.ip" { 0 } else { 8 };
                    let v: [u8; 8] = q[qi(0)][half..half + 8].try_into().unwrap();
                    store(r.get(name(1)), v);
                    bump(r, 1, imm(2));
                }
                "ee.vldbc.16" => q[qi(0)] = of_h([i16::from_le_bytes(load(r.get(name(1)))); 8]),
                "ee.zero.q" => q[qi(0)] = [0; 16],
                "ee.orq" => q[qi(0)] = std::array::from_fn(|k| q[qi(1)][k] | q[qi(2)][k]),
                "ee.andq" => q[qi(0)] = std::array::from_fn(|k| q[qi(1)][k] & q[qi(2)][k]),
                "ee.vzip.8" | "ee.vzip.16" | "ee.vzip.32" => {
                    let n = op[8..].parse::<usize>().unwrap() / 8;
                    (q[qi(0)], q[qi(1)]) = zip(q[qi(0)], q[qi(1)], n);
                }
                "ee.vunzip.8" | "ee.vunzip.16" | "ee.vunzip.32" => {
                    let n = op[10..].parse::<usize>().unwrap() / 8;
                    (q[qi(0)], q[qi(1)]) = unzip(q[qi(0)], q[qi(1)], n);
                }
                "ee.vadds.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], i16::saturating_add),
                "ee.vsubs.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], i16::saturating_sub),
                "ee.vmax.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], i16::max),
                "ee.vmin.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], i16::min),
                "ee.vcmp.lt.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], |x, y| mask(x < y)),
                "ee.vcmp.eq.s16" => q[qi(0)] = hh(q[qi(1)], q[qi(2)], |x, y| mask(x == y)),
                "ee.vadds.s32" => q[qi(0)] = ww(q[qi(1)], q[qi(2)], i32::saturating_add),
                "ee.vsubs.s32" => q[qi(0)] = ww(q[qi(1)], q[qi(2)], i32::saturating_sub),
                "ee.vsubs.s8" => q[qi(0)] = bb(q[qi(1)], q[qi(2)], i8::saturating_sub),
                "ee.vcmp.eq.s8" => q[qi(0)] = bb(q[qi(1)], q[qi(2)], |x, y| -i8::from(x == y)),
                "ee.vsr.32" => q[qi(0)] = of_w(w(q[qi(1)]).map(|x| x >> sar)),
                "ee.vsl.32" => q[qi(0)] = of_w(w(q[qi(1)]).map(|x| x << sar)),
                "ee.zero.accx" => accx = 0,
                "ee.vmulas.s16.accx" => {
                    let (x, y) = (h(q[qi(0)]), h(q[qi(1)]));
                    accx += (0..8)
                        .map(|k| i64::from(x[k]) * i64::from(y[k]))
                        .sum::<i64>();
                    assert_eq!(accx, acc40(accx), "ACCX overflowed its forty bits");
                }
                "ee.vmulas.s8.accx" => {
                    let (x, y) = (q[qi(0)], q[qi(1)]);
                    accx += (0..16)
                        .map(|k| i64::from(x[k] as i8) * i64::from(y[k] as i8))
                        .sum::<i64>();
                }
                "ee.srs.accx" => {
                    accx >>= r.get(name(1));
                    let v = accx.clamp(i64::from(i32::MIN), i64::from(i32::MAX));
                    r.set(name(0), u64::from(v as u32));
                }
                "rur.accx_0" => r.set(name(0), accx as u64 & 0xFFFF_FFFF),
                "rur.accx_1" => r.set(name(0), (accx as u64 >> 32) & 0xFF),
                "ee.zero.qacc" => qacc = [0; 8],
                "ee.vmulas.s16.qacc" => {
                    let (x, y) = (h(q[qi(0)]), h(q[qi(1)]));
                    for k in 0..8 {
                        qacc[k] += i64::from(x[k]) * i64::from(y[k]);
                    }
                }
                "ee.srcmb.s16.qacc" => {
                    let by = r.get(name(1));
                    qacc = qacc.map(|v| v >> by);
                    q[qi(0)] = of_h(qacc.map(|v| v.clamp(-32768, 32767) as i16));
                }
                "ssai" => sar = imm(0),
                "rsr.sar" => r.set(name(0), sar),
                "wsr.sar" => sar = r.get(name(0)),
                "add" => {
                    let v = r.get(name(1)).wrapping_add(r.get(name(2)));
                    r.set(name(0), v);
                }
                "addi" => {
                    let v = r.get(name(1)).wrapping_add(imm(2));
                    r.set(name(0), v);
                }
                "bnez" => {
                    if r.get(name(0)) != 0 {
                        let label = format!("{}:", &a[1][..a[1].len() - 1]);
                        pc = if a[1].ends_with('b') {
                            lines[..pc].iter().rposition(|l| *l == label).unwrap()
                        } else {
                            pc + lines[pc..].iter().position(|l| *l == label).unwrap()
                        };
                    }
                }
                _ => panic!("no such instruction here: {line}"),
            }
        }
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 33) as u32
    }
}

/// A 16-byte aligned block of memory, so that offsets into it are offsets.
#[derive(Clone, Copy)]
#[repr(align(16))]
struct Block(#[allow(dead_code)] [u8; 16]);

/// Where each source starts inside its aligned slot, in bytes.
const OFFSETS: [usize; 6] = [0, 2, 4, 8, 10, 14];

/// One arena, two sources and a destination in it with a block of nobody's
/// memory around each. `f` gets them as bytes; the interpreter knows whose
/// is whose.
fn stage(
    seed: u64,
    (a, oa): (usize, usize),
    (b, ob): (usize, usize),
    (d, od): (usize, usize),
    f: impl FnOnce(&[u8], &[u8], &mut [u8]),
) {
    let slot = |n: usize| n.div_ceil(16) + 3;
    let mut mem = vec![Block([0; 16]); slot(a) + slot(b) + slot(d)];
    // SAFETY: `Block` is sixteen plain bytes with no padding.
    let mem: &mut [u8] =
        unsafe { std::slice::from_raw_parts_mut(mem.as_mut_ptr().cast(), mem.len() * 16) };
    let mut rng = Rng(seed);
    mem.fill_with(|| match rng.next() % 16 {
        0 => 0x80, // full-scale samples and saturated pixels, often
        1 | 2 => 0xFF,
        3 | 4 => 0x00,
        v => (v * 16) as u8 ^ rng.next() as u8,
    });
    pie::watch(mem);
    let (ma, rest) = mem.split_at_mut(slot(a) * 16);
    let (mb, md) = rest.split_at_mut(slot(b) * 16);
    let (sa, sb) = (&ma[16 + oa..16 + oa + a], &mb[16 + ob..16 + ob + b]);
    let dst = &mut md[16 + od..16 + od + d];
    pie::own(sa, false);
    pie::own(sb, false);
    pie::own(dst, true);
    f(sa, sb, dst);
}

fn i16s(b: &[u8]) -> &[i16] {
    rusty_esp_core::pcm::as_i16(b).expect("an even offset")
}

#[test]
fn sum_sq_is_the_oracle_at_every_length_and_offset() {
    for n in 0..140usize {
        for o in OFFSETS {
            stage(n as u64, (n * 2, o), (0, 0), (0, 0), |a, _, _| {
                let a = i16s(a);
                let want = sample::sum_sq_i16(a);
                assert_eq!(pie_s3::sum_sq_i16(a), want, "{n} samples at +{o}");
            });
        }
    }
}
