//! The chips against ymfm: a fixed pseudo-random register sequence
//! played through each chip, at each fidelity, and the hash of every
//! output of every sample, which ymfm's own C++ gave for the same
//! sequence. Set `YMFM_OPN_DUMP` to a directory to write the sequences
//! as logs for `examples/ymfm_log.rs`'s format, which a small ymfm
//! driver plays to make the hashes again. The rhythm ROM is a stand-in
//! made by the same generator, so ADPCM-A runs too.

use super::*;

/// A small deterministic generator (a 64-bit LCG).
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 33) as u32
    }
    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
}

/// The writes, as (sample, port, value): port 0-3 as ymfm's `write`.
fn sequence(seed: u64, opna: bool, samples: u64) -> Vec<(u64, u32, u8)> {
    let mut r = Lcg(seed);
    let mut out = Vec::new();
    let mut w = |s: u64, reg: u32, v: u32| {
        let (a, d) = if reg & 0x100 != 0 { (2, 3) } else { (0, 1) };
        out.push((s, a, reg as u8));
        out.push((s, d, v as u8));
    };
    let nch = if opna { 6 } else { 3 };
    for ch in 0..nch {
        let base = (ch / 3) * 0x100 + ch % 3;
        for op in 0..4 {
            let o = base + op * 4;
            for (reg, max) in [(0x30, 256), (0x40, 0x30), (0x50, 256), (0x60, 256)] {
                w(0, reg + o, r.below(max));
            }
            w(0, 0x70 + o, r.below(256));
            w(0, 0x80 + o, r.below(256));
        }
        w(0, 0xb0 + base, r.below(64));
        if opna {
            w(0, 0xb4 + base, 0xc0 | r.below(64));
        }
    }
    let mut s = 0;
    while s < samples {
        s += 1 + r.below(1500) as u64;
        let ch = r.below(nch);
        let base = (ch / 3) * 0x100 + ch % 3;
        match r.below(100) {
            0..25 => w(
                s,
                0x28,
                (r.below(16) << 4) | (ch % 3) | if ch >= 3 { 4 } else { 0 },
            ),
            25..40 => {
                w(s, 0xa4 + base, r.below(64));
                w(s, 0xa0 + base, r.below(256));
            }
            40..60 => {
                let reg = [0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90][r.below(7) as usize];
                w(s, reg + base + 4 * r.below(4), r.below(256));
            }
            60..75 => w(s, r.below(0x0e), r.below(256)),
            75..78 => {
                w(s, 0x27, [0x00, 0x40, 0x80][r.below(3) as usize]);
                w(s, 0xa9 + r.below(3), r.below(256));
                w(s, 0xac + r.below(3), r.below(64));
            }
            78..80 => {
                let a = [0x2d, 0x2e, 0x2f][r.below(3) as usize];
                out_addr(&mut w, s, a);
            }
            80..90 if opna => {
                w(s, 0x10, r.below(256));
                w(s, 0x11, r.below(64));
                w(s, 0x18 + r.below(6), r.below(256));
            }
            90..94 if opna => {
                w(s, 0x22, r.below(16));
                w(s, 0x29, [0x80, 0x9f, 0x1f][r.below(3) as usize]);
            }
            94..100 if opna => {
                // ADPCM-B: record a block of RAM, then play it.
                w(s, 0x100, 0x01);
                w(s, 0x100, 0x60);
                w(s, 0x101, [0x00, 0x02, 0xc2][r.below(3) as usize]);
                let start = r.below(16);
                w(s, 0x102, start);
                w(s, 0x103, 0);
                w(s, 0x104, start + 1 + r.below(7));
                w(s, 0x105, 0);
                for _ in 0..16 + r.below(100) {
                    w(s, 0x108, r.below(256));
                }
                w(s, 0x100, 0x00);
                w(s, 0x109, r.below(256));
                w(s, 0x10a, r.below(256));
                w(s, 0x10b, r.below(256));
                w(s, 0x101, [0xc0, 0x80, 0x40][r.below(3) as usize]);
                w(s, 0x100, [0xa0, 0xb0, 0x80][r.below(3) as usize]);
            }
            _ => w(s, 0xb0 + base, r.below(64)),
        }
    }
    out
}

/// An address write alone, as 2Dh-2Fh are (the data that follows is
/// written to an FM register, harmlessly).
fn out_addr(w: &mut impl FnMut(u64, u32, u32), s: u64, a: u32) {
    w(s, a, 0);
}

fn fnv(hash: &mut u64, v: i32) {
    for b in v.to_le_bytes() {
        *hash = (*hash ^ b as u64).wrapping_mul(0x100000001b3);
    }
}

fn fake_rom() -> Box<[u8]> {
    let mut r = Lcg(7);
    (0..Ym2608::ROM_SIZE).map(|_| r.next() as u8).collect()
}

fn run(opna: bool, fidelity: Fidelity, seed: u64, samples: u64) -> u64 {
    let writes = sequence(seed, opna, samples);
    if let Ok(dir) = std::env::var("YMFM_OPN_DUMP") {
        let name = format!(
            "{dir}/seq_{}_{fidelity:?}_{seed}.log",
            if opna { "opna" } else { "opn" }
        );
        let mut text: String = writes
            .iter()
            .map(|(s, p, v)| format!("{s:x} {p:x} {v:02x}\n"))
            .collect();
        text += &format!("end {samples}\n");
        std::fs::write(name, text).unwrap();
        std::fs::write(format!("{dir}/fakerom.bin"), fake_rom()).unwrap();
    }
    let mut opn = Ym2203::new(fidelity);
    let mut opna_chip = Ym2608::new(fidelity, Some(fake_rom()), ADPCM_RAM);
    opn.reset();
    opna_chip.reset();
    let mut hash = 0xcbf29ce484222325u64;
    let mut next = 0;
    for sample in 0..samples {
        while next < writes.len() && writes[next].0 <= sample {
            let (_, port, value) = writes[next];
            if opna {
                match port {
                    0 => opna_chip.write_address(value),
                    1 => opna_chip.write_data(value),
                    2 => opna_chip.write_address_hi(value),
                    _ => opna_chip.write_data_hi(value),
                }
            } else if port == 0 {
                opn.write_address(value);
            } else {
                opn.write_data(value);
            }
            next += 1;
        }
        if opna {
            opna_chip.generate().iter().for_each(|&v| fnv(&mut hash, v));
        } else {
            opn.generate().iter().for_each(|&v| fnv(&mut hash, v));
        }
    }
    hash
}

/// A YM2203 in CSM mode, as FM speech drives it: channel 3 all carriers,
/// keyed by each overflow of timer A, whose period and the operators'
/// frequencies and levels change every few thousand samples. The board's
/// timers run out in the sample they fall in, as ymref's `board` mode
/// runs ymfm's.
fn csm_sequence(seed: u64, samples: u64) -> Vec<(u64, u32, u8)> {
    let mut r = Lcg(seed);
    let mut out = Vec::new();
    let mut w = |s: u64, reg: u32, v: u32| {
        out.push((s, 0, reg as u8));
        out.push((s, 1, v as u8));
    };
    w(0, 0x27, 0x94);
    w(0, 0xb2, 0x07);
    for (reg, v) in [
        (0x32, 1),
        (0x52, 0x1f),
        (0x62, 4),
        (0x72, 4),
        (0x82, 0x7a),
        (0x92, 9),
    ] {
        for o in [0, 8, 4, 12] {
            w(0, reg + o, v);
        }
    }
    let mut s = 0;
    let mut started = false;
    while s < samples {
        for (lo, hi, tl) in [
            (0xa9, 0xad, 0x42),
            (0xaa, 0xae, 0x4a),
            (0xa8, 0xac, 0x46),
            (0xa2, 0xa6, 0x4e),
        ] {
            w(s, hi, r.below(0x40));
            w(s, lo, r.below(256));
            w(s, tl, r.below(0x50));
        }
        w(s, 0x25, r.below(4));
        w(s, 0x24, 0xa0 + r.below(0x5c));
        if !started {
            started = true;
            w(s, 0x27, 0x95);
            w(s, 0x28, 0x02);
        }
        s += 1000 + r.below(4000) as u64;
    }
    out
}

/// The board's raw samples (`OpnBoard::raw_sample`) for a YM2203 log.
fn run_board(writes: &[(u64, u32, u8)], samples: u64, name: &str) -> u64 {
    if let Ok(dir) = std::env::var("YMFM_OPN_DUMP") {
        let mut text: String = writes
            .iter()
            .map(|(s, p, v)| format!("{s:x} {p:x} {v:02x}\n"))
            .collect();
        text += &format!("end {samples}\n");
        std::fs::write(format!("{dir}/{name}.log"), text).unwrap();
    }
    let base = OpnConfig::BASE;
    let mut board = OpnBoard::new(OpnConfig {
        chip: OpnChip::Ym2203,
        base,
        rhythm_rom: None,
    });
    let mut hash = 0xcbf29ce484222325u64;
    let mut next = 0;
    for sample in 0..samples {
        while next < writes.len() && writes[next].0 <= sample {
            let (_, port, value) = writes[next];
            board.write(base + 2 * port as u16, value, 0);
            next += 1;
        }
        board.raw_sample().iter().for_each(|&v| fnv(&mut hash, v));
    }
    hash
}

// Without its timers run in the sample they fall in, CSM keys the channel
// at the wrong times or not at all, and the hash differs.
#[test]
fn ym2203_csm_on_the_board_matches_ymfm() {
    let writes = csm_sequence(5, SAMPLES);
    assert_eq!(run_board(&writes, SAMPLES, "seq_csm_board_5"), YM2203_CSM);
}

const SAMPLES: u64 = 200_000;

// A wrong table entry, a missed wrap or an operator out of order changes
// the samples and the hash: these are ymfm's.
#[test]
fn ym2203_min_matches_ymfm() {
    assert_eq!(run(false, Fidelity::Min, 1, SAMPLES), YM2203_MIN);
}

#[test]
fn ym2203_max_matches_ymfm() {
    assert_eq!(run(false, Fidelity::Max, 2, SAMPLES), YM2203_MAX);
}

#[test]
fn ym2608_min_matches_ymfm() {
    assert_eq!(run(true, Fidelity::Min, 3, SAMPLES), YM2608_MIN);
}

#[test]
fn ym2608_med_matches_ymfm() {
    assert_eq!(run(true, Fidelity::Med, 4, SAMPLES), YM2608_MED);
}

const YM2203_MIN: u64 = 12062234823029367239;
const YM2203_MAX: u64 = 9551368228668406079;
const YM2608_MIN: u64 = 9010007832898088590;
const YM2608_MED: u64 = 10753927111575019347;
const YM2203_CSM: u64 = 14753251680124261853;
