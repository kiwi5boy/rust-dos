//! The SSG, the OPN's three square-wave channels, noise and envelope (a
//! General Instrument AY-3-8910 inside the chip): ymfm's `ssg_engine`
//! (`ymfm_ssg.cpp`), and the resampler that the YM2203 and YM2608 use
//! to bring its output to theirs (`ssg_resampler`, `ymfm_opn.cpp`).

use crate::fm::bitfield;
use rust_dos_savestate::state_fields;

#[derive(Clone, Debug)]
pub(crate) struct Ssg {
    regs: [u8; 0x10],
    tone_count: [u32; 3],
    tone_state: [u32; 3],
    envelope_count: u32,
    envelope_state: u32,
    noise_count: u32,
    noise_state: u32,
}

state_fields!(Ssg {
    regs,
    tone_count,
    tone_state,
    envelope_count,
    envelope_state,
    noise_count,
    noise_state
});

#[rustfmt::skip]
static AMPLITUDES: [i32; 32] = [
        0,   32,   78,  141,  178,  222,  262,  306,
      369,  441,  509,  585,  701,  836,  965, 1112,
     1334, 1595, 1853, 2146, 2576, 3081, 3576, 4135,
     5000, 6006, 7023, 8155, 9963,11976,14132,16382,
];

impl Ssg {
    pub(crate) fn new() -> Self {
        Self {
            regs: [0; 0x10],
            tone_count: [0; 3],
            tone_state: [0; 3],
            envelope_count: 0,
            envelope_state: 0,
            noise_count: 0,
            noise_state: 1,
        }
    }

    pub(crate) fn reset(&mut self) {
        *self = Self::new();
    }

    fn reg(&self, n: usize) -> u32 {
        self.regs[n] as u32
    }

    fn tone_period(&self, ch: usize) -> u32 {
        self.reg(2 * ch) | (bitfield(self.reg(2 * ch + 1), 0, 4) << 8)
    }

    fn envelope_period(&self) -> u32 {
        self.reg(0x0b) | (self.reg(0x0c) << 8)
    }

    /// Port A (`b` false) or B set as an output (register 7).
    pub(crate) fn io_out(&self, b: bool) -> bool {
        bitfield(self.reg(7), if b { 7 } else { 6 }, 1) != 0
    }

    pub(crate) fn clock(&mut self) {
        for ch in 0..3 {
            self.tone_count[ch] += 1;
            if self.tone_count[ch] >= self.tone_period(ch) {
                self.tone_state[ch] ^= 1;
                self.tone_count[ch] = 0;
            }
        }
        self.noise_count += 1;
        if (self.noise_count >> 1) >= bitfield(self.reg(6), 0, 5) && self.noise_count != 1 {
            self.noise_state ^=
                (bitfield(self.noise_state, 0, 1) ^ bitfield(self.noise_state, 3, 1)) << 17;
            self.noise_state >>= 1;
            self.noise_count = 0;
        }
        self.envelope_count += 1;
        if self.envelope_count >= self.envelope_period() {
            self.envelope_state += 1;
            self.envelope_count = 0;
        }
    }

    pub(crate) fn output(&mut self) -> [i32; 3] {
        let shape = self.reg(0x0d);
        let (cont, attack, alternate, hold) = (
            bitfield(shape, 3, 1),
            bitfield(shape, 2, 1),
            bitfield(shape, 1, 1),
            bitfield(shape, 0, 1),
        );
        let envelope_volume = if (hold | (cont ^ 1)) != 0 && self.envelope_state >= 32 {
            self.envelope_state = 32;
            if ((attack ^ alternate) & cont) != 0 {
                31
            } else {
                0
            }
        } else {
            let mut attack = attack;
            if alternate != 0 {
                attack ^= bitfield(self.envelope_state, 5, 1);
            }
            (self.envelope_state & 31) ^ if attack != 0 { 0 } else { 31 }
        };
        std::array::from_fn(|ch| {
            let mixer = self.reg(7);
            let noise_on = bitfield(mixer, 3 + ch as u32, 1) | self.noise_state;
            let tone_on = bitfield(mixer, ch as u32, 1) | self.tone_state[ch];
            let level = self.reg(8 + ch);
            let volume = if (noise_on & tone_on) == 0 {
                0
            } else if bitfield(level, 4, 1) != 0 {
                envelope_volume
            } else {
                let v = bitfield(level, 0, 4) * 2;
                if v != 0 { v | 1 } else { 0 }
            };
            AMPLITUDES[volume as usize]
        })
    }

    /// The register's value; ports A and B set as inputs read the
    /// caller's `input`.
    pub(crate) fn read(&self, regnum: u8, input: impl Fn(bool) -> u8) -> u8 {
        match regnum {
            0x0e if !self.io_out(false) => input(false),
            0x0f if !self.io_out(true) => input(true),
            _ => self.regs[regnum as usize & 0x0f],
        }
    }

    pub(crate) fn write(&mut self, regnum: u8, data: u8) {
        self.regs[regnum as usize & 0x0f] = data;
        if regnum == 0x0d {
            self.envelope_state = 0;
        }
    }
}

/// How the resampler takes the SSG's clocks to the chip's samples
/// (ymfm's `ssg_resampler::configure` cases).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(crate) enum Ratio {
    /// 4:1, 2:1 or 1:1: one SSG clock every n samples.
    N1(u32),
    /// 1:3 or 1:6: n clocks averaged in each sample.
    OneN(u32),
    R2_9,
    R2_3,
    R4_3,
    #[default]
    Nop,
}

rust_dos_savestate::state_fields!(Resampler { sampindex, last } skip { ratio });

/// ymfm's `ssg_resampler<OutputType, FirstOutput, MixTo1>`; the output
/// position and mixing are the caller's (`Resampler::resample`).
#[derive(Clone, Debug, Default)]
pub(crate) struct Resampler {
    pub(crate) sampindex: u32,
    pub(crate) ratio: Ratio,
    last: [i32; 3],
}

impl Resampler {
    pub(crate) fn configure(&mut self, outsamples: u8, srcsamples: u8) {
        self.ratio = match (outsamples, srcsamples) {
            (4, 1) => Ratio::N1(4),
            (2, 1) => Ratio::N1(2),
            (4, 3) => Ratio::R4_3,
            (1, 1) => Ratio::N1(1),
            (2, 3) => Ratio::R2_3,
            (1, 3) => Ratio::OneN(3),
            (2, 9) => Ratio::R2_9,
            (1, 6) => Ratio::OneN(6),
            _ => Ratio::Nop,
        };
    }

    fn add_last(&self, sum: &mut [i32; 3], scale: i32) {
        for (s, l) in sum.iter_mut().zip(self.last) {
            *s += l * scale;
        }
    }

    fn clock_and_add(&mut self, ssg: &mut Ssg, sum: &mut [i32; 3], scale: i32) {
        ssg.clock();
        self.last = ssg.output();
        self.add_last(sum, scale);
    }

    /// The SSG's next sample, as the three sums and their divisor (ymfm's
    /// `write_to_output` arguments); None for `Nop`.
    pub(crate) fn resample(&mut self, ssg: &mut Ssg) -> Option<([i32; 3], i32)> {
        let mut sum = [0i32; 3];
        let divisor = match self.ratio {
            Ratio::N1(multiplier) => {
                if self.sampindex.is_multiple_of(multiplier) {
                    ssg.clock();
                    self.last = ssg.output();
                }
                sum = self.last;
                1
            }
            Ratio::OneN(divisor) => {
                for _ in 0..divisor {
                    self.clock_and_add(ssg, &mut sum, 1);
                }
                divisor as i32
            }
            Ratio::R2_9 => {
                if bitfield(self.sampindex, 0, 1) != 0 {
                    self.add_last(&mut sum, 1);
                }
                for _ in 0..4 {
                    self.clock_and_add(ssg, &mut sum, 2);
                }
                if bitfield(self.sampindex, 0, 1) == 0 {
                    self.clock_and_add(ssg, &mut sum, 1);
                }
                9
            }
            Ratio::R2_3 => {
                if bitfield(self.sampindex, 0, 1) == 0 {
                    self.clock_and_add(ssg, &mut sum, 2);
                    self.clock_and_add(ssg, &mut sum, 1);
                } else {
                    self.add_last(&mut sum, 1);
                    self.clock_and_add(ssg, &mut sum, 2);
                }
                3
            }
            Ratio::R4_3 => {
                let step = bitfield(self.sampindex, 0, 2) as i32;
                self.add_last(&mut sum, step);
                if step != 3 {
                    self.clock_and_add(ssg, &mut sum, 3 - step);
                }
                3
            }
            Ratio::Nop => {
                self.sampindex += 1;
                return None;
            }
        };
        self.sampindex += 1;
        Some((sum, divisor))
    }
}
