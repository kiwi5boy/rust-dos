//! The YM2608's ADPCM units (ymfm's `ymfm_adpcm.cpp`): ADPCM-A, the six
//! rhythm sounds played from the chip's internal ROM, and ADPCM-B, one
//! channel played from the board's RAM or from the CPU.

use crate::fm::{bitfield, clamp};
use rust_dos_savestate::state_fields;

/// ADPCM-A: ymfm's `adpcm_a_engine` with its registers and channels.
#[derive(Clone, Debug)]
pub(crate) struct AdpcmA {
    regs: [u8; 0x30],
    chans: [AChannel; 6],
}

#[derive(Clone, Copy, Debug, Default)]
struct AChannel {
    playing: u32,
    curnibble: u32,
    curbyte: u32,
    curaddress: u32,
    accumulator: i32,
    step_index: i32,
}

state_fields!(AChannel {
    playing,
    curnibble,
    curbyte,
    curaddress,
    accumulator,
    step_index
});
state_fields!(AdpcmA { regs, chans });

static A_STEPS: [i32; 49] = [
    16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130,
    143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
    876, 963, 1060, 1166, 1282, 1411, 1552,
];
static A_STEP_INC: [i32; 8] = [-1, -1, -1, -1, 2, 5, 7, 9];

impl AdpcmA {
    pub(crate) fn new() -> Self {
        Self {
            regs: [0; 0x30],
            chans: [AChannel::default(); 6],
        }
    }

    pub(crate) fn reset(&mut self) {
        self.regs = [0; 0x30];
        for r in 0x08..0x0e {
            self.regs[r] = 0xdf;
        }
        self.chans = [AChannel::default(); 6];
    }

    pub(crate) fn set_start_end(&mut self, ch: usize, start: u16, end: u16) {
        self.regs[ch + 0x10] = start as u8;
        self.regs[ch + 0x18] = (start >> 8) as u8;
        self.regs[ch + 0x20] = end as u8;
        self.regs[ch + 0x28] = (end >> 8) as u8;
    }

    fn start(&self, ch: usize) -> u32 {
        self.regs[ch + 0x10] as u32 | (self.regs[ch + 0x18] as u32) << 8
    }

    fn end(&self, ch: usize) -> u32 {
        self.regs[ch + 0x20] as u32 | (self.regs[ch + 0x28] as u32) << 8
    }

    pub(crate) fn write(&mut self, regnum: u8, data: u8) {
        self.regs[regnum as usize] = data;
        if regnum == 0 {
            for ch in 0..6 {
                if bitfield(data as u32, ch as u32, 1) != 0 {
                    let start = self.start(ch);
                    let c = &mut self.chans[ch];
                    c.playing = bitfield(!data as u32, 7, 1);
                    if c.playing != 0 {
                        *c = AChannel {
                            playing: 1,
                            curaddress: start,
                            ..AChannel::default()
                        };
                    }
                }
            }
        }
    }

    /// Clock the channels in `chanmask`, reading the sound data from
    /// `rom`.
    pub(crate) fn clock(&mut self, chanmask: u32, rom: &[u8]) {
        for ch in 0..6 {
            if bitfield(chanmask, ch as u32, 1) == 0 {
                continue;
            }
            let end = (self.end(ch) + 1) & 0xffff;
            let c = &mut self.chans[ch];
            if c.playing == 0 {
                c.accumulator = 0;
                continue;
            }
            let data;
            if c.curnibble == 0 {
                if ((c.curaddress ^ end) & 0xfffff) == 0 {
                    c.playing = 0;
                    c.accumulator = 0;
                    continue;
                }
                c.curbyte = rom
                    .get(c.curaddress as usize % rom.len().max(1))
                    .copied()
                    .unwrap_or(0) as u32;
                c.curaddress = c.curaddress.wrapping_add(1);
                data = c.curbyte >> 4;
                c.curnibble = 1;
            } else {
                data = c.curbyte & 0xf;
                c.curnibble = 0;
            }
            let mut delta =
                (2 * bitfield(data, 0, 3) as i32 + 1) * A_STEPS[c.step_index as usize] / 8;
            if bitfield(data, 3, 1) != 0 {
                delta = -delta;
            }
            c.accumulator = (c.accumulator + delta) & 0xfff;
            c.step_index = clamp(
                c.step_index + A_STEP_INC[bitfield(data, 0, 3) as usize],
                0,
                48,
            );
        }
    }

    pub(crate) fn output(&self, output: &mut [i32; 2], chanmask: u32) {
        let total_level = bitfield(self.regs[1] as u32, 0, 6) as i32;
        for ch in 0..6 {
            if bitfield(chanmask, ch as u32, 1) == 0 {
                continue;
            }
            let pan = self.regs[ch + 0x08] as u32;
            let vol = (bitfield(pan, 0, 5) as i32 ^ 0x1f) + (total_level ^ 0x3f);
            if vol >= 63 {
                continue;
            }
            let mul = 15 - (vol & 7);
            let shift = 4 + 1 + (vol >> 3);
            let value = (((((self.chans[ch].accumulator << 4) as i16) as i32 * mul) >> shift) & !3)
                as i16 as i32;
            if bitfield(pan, 7, 1) != 0 {
                output[0] += value;
            }
            if bitfield(pan, 6, 1) != 0 {
                output[1] += value;
            }
        }
    }
}

/// The ADPCM-B status bits the chip shows (`adpcm_b_channel::STATUS_*`).
pub(crate) const B_STATUS_EOS: u32 = 0x01;
pub(crate) const B_STATUS_BRDY: u32 = 0x02;
pub(crate) const B_STATUS_PLAYING: u32 = 0x04;
const B_STATUS_EXTERNAL: u32 = B_STATUS_EOS | B_STATUS_BRDY | B_STATUS_PLAYING;
const B_STATUS_INTERNAL_DRAIN: u32 = 0x08;
const B_STATUS_INTERNAL_PLAYING: u32 = 0x10;
const B_STATUS_INTERNAL_SUPPRESS_WRITE: u32 = 0x20;
const STEP_MIN: i32 = 127;
const STEP_MAX: i32 = 24576;
const LATCH_ADDRESS: u32 = 0xffff_ffff;

/// ADPCM-B: ymfm's `adpcm_b_engine` with its registers and channel.
#[derive(Clone, Debug)]
pub(crate) struct AdpcmB {
    regs: [u8; 0x11],
    status: u32,
    buffer: u32,
    nibbles: u32,
    position: u32,
    curaddress: u32,
    accumulator: i32,
    output: i32,
    prev_output: i32,
    adpcm_step: i32,
}

state_fields!(AdpcmB {
    regs,
    status,
    buffer,
    nibbles,
    position,
    curaddress,
    accumulator,
    output,
    prev_output,
    adpcm_step
});

impl AdpcmB {
    pub(crate) fn new() -> Self {
        Self {
            regs: [0; 0x11],
            status: B_STATUS_BRDY,
            buffer: 0,
            nibbles: 0,
            position: 0,
            curaddress: 0,
            accumulator: 0,
            output: 0,
            prev_output: 0,
            adpcm_step: STEP_MIN,
        }
    }

    pub(crate) fn reset(&mut self) {
        *self = Self::new();
        self.regs[0x0c] = 0xff;
        self.regs[0x0d] = 0xff;
    }

    fn r(&self, n: usize) -> u32 {
        self.regs[n] as u32
    }
    fn execute(&self) -> bool {
        bitfield(self.r(0), 7, 1) != 0
    }
    fn record(&self) -> bool {
        bitfield(self.r(0), 6, 1) != 0
    }
    fn external(&self) -> bool {
        bitfield(self.r(0), 5, 1) != 0
    }
    fn repeat(&self) -> bool {
        bitfield(self.r(0), 4, 1) != 0
    }
    fn resetflag(&self) -> bool {
        bitfield(self.r(0), 0, 1) != 0
    }
    fn pan_left(&self) -> bool {
        bitfield(self.r(1), 7, 1) != 0
    }
    fn pan_right(&self) -> bool {
        bitfield(self.r(1), 6, 1) != 0
    }
    fn dram_8bit(&self) -> bool {
        bitfield(self.r(1), 1, 1) != 0
    }
    fn rom_ram(&self) -> bool {
        bitfield(self.r(1), 0, 1) != 0
    }
    fn start(&self) -> u32 {
        self.r(2) | self.r(3) << 8
    }
    fn end(&self) -> u32 {
        self.r(4) | self.r(5) << 8
    }
    fn cpudata(&self) -> u32 {
        self.r(8)
    }
    fn delta_n(&self) -> u32 {
        self.r(9) | self.r(0x0a) << 8
    }
    fn level(&self) -> i32 {
        self.r(0x0b) as i32
    }
    fn limit(&self) -> u32 {
        self.r(0x0c) | self.r(0x0d) << 8
    }

    pub(crate) fn status(&self) -> u32 {
        self.status & B_STATUS_EXTERNAL
    }

    pub(crate) fn clear_status(&mut self, status: u32) {
        self.status &= !(status & B_STATUS_EXTERNAL);
    }

    fn set_reset_status(&mut self, set: u32, reset: u32) {
        self.status = (self.status & !reset) | set;
    }

    fn address_shift(&self) -> u32 {
        if self.rom_ram() || self.dram_8bit() {
            5
        } else {
            2
        }
    }

    fn latch_addresses(&mut self) {
        self.curaddress = if self.external() {
            self.start() << self.address_shift()
        } else {
            0
        };
    }

    fn append_buffer_byte(&mut self, data: u32) {
        self.buffer |= data.wrapping_shl(24u32.wrapping_sub(4 * self.nibbles));
        self.nibbles += 2;
    }

    fn consume_nibbles(&mut self, count: u32) -> u32 {
        let result = self.buffer >> (32 - 4 * count);
        self.buffer = self.buffer.wrapping_shl(4 * count);
        self.nibbles = self.nibbles.saturating_sub(count);
        result
    }

    pub(crate) fn clock(&mut self, ram: &mut [u8]) {
        if !self.execute() || self.record() || self.status & B_STATUS_INTERNAL_PLAYING == 0 {
            self.prev_output = self.output;
            self.position = 0;
            self.set_reset_status(0, B_STATUS_INTERNAL_PLAYING);
            return;
        }
        let position = self.position + self.delta_n();
        self.position = position as u16 as u32;
        if position < 0x10000 {
            return;
        }
        if self.nibbles != 0 {
            let data = self.consume_nibbles(1);
            let mut delta = (2 * bitfield(data, 0, 3) as i32 + 1) * self.adpcm_step / 8;
            if bitfield(data, 3, 1) != 0 {
                delta = -delta;
            }
            self.accumulator = clamp(self.accumulator + delta, -32768, 32767);
            const STEP_SCALE: [i32; 8] = [57, 57, 57, 57, 77, 102, 128, 153];
            self.adpcm_step = clamp(
                (self.adpcm_step * STEP_SCALE[bitfield(data, 0, 3) as usize]) / 64,
                STEP_MIN,
                STEP_MAX,
            );
            self.prev_output = self.output;
            self.output = self.accumulator;
            if self.nibbles == 0 {
                self.accumulator = 0;
                self.adpcm_step = STEP_MIN;
                self.set_reset_status(B_STATUS_EOS, 0);
                if !self.repeat() {
                    self.set_reset_status(0, B_STATUS_INTERNAL_PLAYING);
                }
            }
        }
        if self.status & B_STATUS_INTERNAL_PLAYING != 0
            && self.nibbles < 3
            && self.request_data(ram)
        {
            self.consume_nibbles(3);
            if self.repeat() {
                self.latch_addresses();
            }
        }
    }

    pub(crate) fn output(&self, output: &mut [i32; 2], rshift: u32) {
        let mut result = ((self.prev_output as i64
            * (((self.position ^ 0xffff) + 1) as i32) as i64
            + self.output as i64 * self.position as i32 as i64)
            >> 16) as i32;
        result = (result * self.level()) >> (8 + rshift);
        if self.pan_left() {
            output[0] += result;
        }
        if self.pan_right() {
            output[1] += result;
        }
    }

    pub(crate) fn read(&mut self, regnum: u8, ram: &mut [u8]) -> u8 {
        if regnum == 0x08 && !self.execute() && !self.record() && self.external() {
            self.read_ram(ram)
        } else {
            0
        }
    }

    pub(crate) fn write(&mut self, regnum: u8, value: u8, ram: &mut [u8]) {
        self.regs[regnum as usize] = value;
        if regnum == 0x00 {
            if self.resetflag() {
                let eos = if self.status & B_STATUS_INTERNAL_PLAYING != 0 {
                    B_STATUS_EOS
                } else {
                    0
                };
                self.set_reset_status(B_STATUS_BRDY | eos, B_STATUS_INTERNAL_PLAYING);
            } else {
                self.set_reset_status(
                    B_STATUS_BRDY,
                    B_STATUS_PLAYING
                        | B_STATUS_INTERNAL_DRAIN
                        | B_STATUS_INTERNAL_PLAYING
                        | B_STATUS_INTERNAL_SUPPRESS_WRITE,
                );
                self.curaddress = LATCH_ADDRESS;
                if self.execute() {
                    self.buffer = 0;
                    self.nibbles = 0;
                    self.position = 0;
                    self.accumulator = 0;
                    self.adpcm_step = STEP_MIN;
                    self.output = 0;
                    self.set_reset_status(
                        B_STATUS_PLAYING | B_STATUS_INTERNAL_PLAYING,
                        B_STATUS_EOS,
                    );
                }
            }
        } else if regnum == 0x08 {
            if self.execute() {
                if !self.record() && !self.external() {
                    self.set_reset_status(0, B_STATUS_BRDY);
                }
            } else if self.external() && self.record() {
                self.write_ram(value, ram);
            } else {
                self.read_ram(ram);
            }
        }
    }

    fn advance_address(&mut self) -> bool {
        let shift = self.address_shift();
        let mask = (1u32 << shift) - 1;
        if self.curaddress & mask == mask {
            let unitaddr = self.curaddress >> shift;
            if unitaddr == self.end() {
                return true;
            } else if unitaddr == self.limit() {
                self.curaddress = 0;
                return false;
            }
        }
        self.curaddress = (self.curaddress + 1) & 0xffffff;
        false
    }

    fn request_data(&mut self, ram: &mut [u8]) -> bool {
        if self.curaddress == LATCH_ADDRESS {
            self.latch_addresses();
        }
        if !self.external() {
            if self.status & B_STATUS_BRDY == 0 {
                self.append_buffer_byte(self.cpudata());
            }
            self.set_reset_status(B_STATUS_BRDY, 0);
            return false;
        }
        let data = ram_read(ram, self.curaddress);
        self.append_buffer_byte(data as u32);
        self.regs[0x08] = data;
        self.advance_address()
    }

    fn read_ram(&mut self, ram: &mut [u8]) -> u8 {
        if self.curaddress == LATCH_ADDRESS {
            self.set_reset_status(0, B_STATUS_INTERNAL_DRAIN);
            while self.nibbles < 4 {
                self.append_buffer_byte(self.cpudata());
            }
        }
        let result = self.consume_nibbles(2) as u8;
        self.set_reset_status(B_STATUS_BRDY, 0);
        if self.status & B_STATUS_INTERNAL_DRAIN != 0 {
            if self.nibbles == 0 {
                self.set_reset_status(B_STATUS_EOS, B_STATUS_INTERNAL_DRAIN);
                if self.repeat() {
                    self.append_buffer_byte(self.cpudata());
                    self.curaddress = self.start() << self.address_shift();
                    self.request_data(ram);
                } else {
                    self.curaddress = LATCH_ADDRESS;
                }
            }
        } else if self.request_data(ram) {
            self.set_reset_status(B_STATUS_INTERNAL_DRAIN, 0);
        }
        result
    }

    fn write_ram(&mut self, value: u8, ram: &mut [u8]) {
        if self.status & B_STATUS_INTERNAL_SUPPRESS_WRITE == 0 {
            if self.curaddress == LATCH_ADDRESS {
                self.latch_addresses();
            }
            ram_write(ram, self.curaddress, value);
            self.set_reset_status(B_STATUS_BRDY, 0);
            if self.advance_address() {
                self.set_reset_status(B_STATUS_EOS, 0);
                self.curaddress = LATCH_ADDRESS;
                if self.repeat() {
                    self.set_reset_status(B_STATUS_INTERNAL_SUPPRESS_WRITE, 0);
                }
            }
        }
        if self.status & B_STATUS_INTERNAL_SUPPRESS_WRITE != 0 {
            self.buffer = (value as u32) << 16;
            self.nibbles = 4;
            self.read_ram(ram);
        }
    }
}

fn ram_read(ram: &[u8], address: u32) -> u8 {
    if ram.is_empty() {
        0
    } else {
        ram[address as usize % ram.len()]
    }
}

fn ram_write(ram: &mut [u8], address: u32, value: u8) {
    if !ram.is_empty() {
        let n = ram.len();
        ram[address as usize % n] = value;
    }
}
