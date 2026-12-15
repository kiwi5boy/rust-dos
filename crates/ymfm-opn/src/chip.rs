//! The two chips: ymfm's `ym2203` and `ym2608` (`ymfm_opn.cpp`), each an
//! FM engine, an SSG and its resampler, and for the YM2608 the two
//! ADPCM units. `generate` gives one sample at the rate of the chosen
//! `Fidelity`, as ymfm's `generate(output, 1)` does.

use crate::adpcm::{AdpcmA, AdpcmB, B_STATUS_BRDY, B_STATUS_EOS, B_STATUS_PLAYING};
use crate::fm::{Engine, STATUS_TIMERA, STATUS_TIMERB, bitfield};
use crate::ssg::{Resampler, Ssg};
use rust_dos_savestate::state_fields;

/// ymfm's `opn_fidelity`: how often the chip's outputs are sampled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Fidelity {
    /// Each output of the SSG, input clock / 4 (YM2203) or / 8.
    #[default]
    Max,
    /// Input clock / 24 (YM2203) or / 48.
    Min,
    /// Input clock / 12 (YM2203) or / 24.
    Med,
}

impl Fidelity {
    /// The output rate for a YM2203 at `clock` hertz; the YM2608's is the
    /// same at twice the clock.
    pub fn ym2203_rate(self, clock: u32) -> u32 {
        clock / self.ym2203_divider()
    }

    fn ym2203_divider(self) -> u32 {
        match self {
            Fidelity::Min => 24,
            Fidelity::Med => 12,
            Fidelity::Max => 4,
        }
    }
}

/// The FM samples per output and the SSG's ratio, for a prescale
/// (ymfm's `update_prescale`).
fn prescale_table(fidelity: Fidelity, prescale: u8) -> (u8, (u8, u8)) {
    match (fidelity, prescale) {
        (Fidelity::Min, 3) => (0, (1, 3)),
        (Fidelity::Min, 2) => (1, (1, 6)),
        (Fidelity::Min, _) => (3, (2, 3)),
        (Fidelity::Med, 3) => (3, (2, 3)),
        (Fidelity::Med, 2) => (2, (1, 3)),
        (Fidelity::Med, _) => (6, (4, 3)),
        (Fidelity::Max, 3) => (9, (2, 1)),
        (Fidelity::Max, 2) => (6, (1, 1)),
        (Fidelity::Max, _) => (18, (4, 1)),
    }
}

/// The prescaler a write to address 2Dh, 2Eh or 2Fh selects.
fn prescale_for(address: u16, current: u8) -> Option<u8> {
    match address {
        0x2d => Some(6),
        0x2e if current == 6 => Some(3),
        0x2f => Some(2),
        _ => None,
    }
}

/// How the chip asks its owner for a timer and the busy flag (ymfm's
/// `ymfm_set_timer` and `ymfm_set_busy_end`), taken after each access.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// Per timer: its period in input clocks, or -1 to stop it.
    pub timers: [Option<i32>; 2],
    /// Input clocks until the chip is no longer busy.
    pub busy: Option<u32>,
}

/// A Yamaha YM2203 (OPN): three FM channels and the SSG. Its outputs
/// are the FM (0) and the SSG's three channels (1 to 3).
#[derive(Clone, Debug)]
pub struct Ym2203 {
    fidelity: Fidelity,
    address: u8,
    fm_samples_per_output: u8,
    last_fm: i32,
    fm: Engine<false>,
    ssg: Ssg,
    resampler: Resampler,
    busy: Option<u32>,
}

state_fields!(Ym2203 { address, last_fm, fm, ssg, resampler }
    skip { fidelity, fm_samples_per_output, busy });

impl Ym2203 {
    pub fn new(fidelity: Fidelity) -> Self {
        let mut chip = Self {
            fidelity,
            address: 0,
            fm_samples_per_output: 0,
            last_fm: 0,
            fm: Engine::new(),
            ssg: Ssg::new(),
            resampler: Resampler::default(),
            busy: None,
        };
        chip.update_prescale(chip.fm.clock_prescale());
        chip
    }

    pub fn reset(&mut self) {
        self.fm.reset();
        self.ssg.reset();
    }

    /// After a load: the prescaler's tables and the operators' caches.
    pub fn after_load(&mut self) {
        self.update_prescale(self.fm.clock_prescale());
        self.fm.invalidate_caches();
    }

    pub fn take_requests(&mut self) -> Requests {
        Requests {
            timers: std::mem::take(&mut self.fm.timer_requests),
            busy: self.busy.take(),
        }
    }

    pub fn timer_expired(&mut self, tnum: usize) {
        self.fm.timer_expired(tnum);
    }

    pub fn irq(&self) -> bool {
        self.fm.irq()
    }

    /// The status: the timers' flags, without the busy bit.
    pub fn read_status(&self) -> u8 {
        self.fm.status()
    }

    /// The data port, which reads only the SSG's registers; its I/O
    /// ports set as inputs read `input`.
    pub fn read_data(&self, input: impl Fn(bool) -> u8) -> u8 {
        if self.address < 0x10 {
            self.ssg.read(self.address & 0x0f, input)
        } else {
            0
        }
    }

    pub fn write_address(&mut self, data: u8) {
        self.address = data;
        if let Some(p) = prescale_for(data as u16, self.fm.clock_prescale()) {
            self.update_prescale(p);
        }
    }

    pub fn write_data(&mut self, data: u8) {
        if self.address < 0x10 {
            self.ssg.write(self.address & 0x0f, data);
        } else {
            self.fm.write(self.address as u16, data);
        }
        self.busy = Some(32 * self.fm.clock_prescale() as u32);
    }

    /// One sample: the FM, then the SSG's three channels.
    pub fn generate(&mut self) -> [i32; 4] {
        let mut out = [0i32; 4];
        let index = self.resampler.sampindex;
        if self.fm_samples_per_output != 0 {
            if index.is_multiple_of(self.fm_samples_per_output as u32) {
                self.clock_fm();
            }
            out[0] = self.last_fm;
        } else {
            let step = index % 3;
            if step == 0 {
                self.clock_fm();
            }
            out[0] = self.last_fm;
            if step == 1 {
                self.clock_fm();
                out[0] = (out[0] + self.last_fm) / 2;
            }
        }
        if let Some((sum, divisor)) = self.resampler.resample(&mut self.ssg) {
            for n in 0..3 {
                out[1 + n] = sum[n] / divisor;
            }
        }
        out
    }

    fn update_prescale(&mut self, prescale: u8) {
        self.fm.set_clock_prescale(prescale);
        let (fm, (o, s)) = prescale_table(self.fidelity, prescale);
        self.fm_samples_per_output = fm;
        self.resampler.configure(o, s);
    }

    fn clock_fm(&mut self) {
        let all = Engine::<false>::ALL_CHANNELS;
        self.fm.clock(all);
        let mut out = [0i32; 1];
        self.fm.output(&mut out, 0, 32767, all);
        self.last_fm = roundtrip_fp(out[0]);
    }
}

/// ymfm's `roundtrip_fp`: the value after the YM3014 DAC's floating
/// point, which keeps 10 bits of mantissa.
fn roundtrip_fp(value: i32) -> i32 {
    if value < -32768 {
        return -32768;
    }
    if value > 32767 {
        return 32767;
    }
    let scanvalue = value ^ (value >> 31);
    let mut exponent = 7 - (((scanvalue << 17) as u32).leading_zeros() as i32);
    exponent = exponent.max(1);
    exponent -= 1;
    let mask = (1 << exponent) - 1;
    value & !mask
}

const STATUS_ADPCM_B_EOS: u8 = 0x04;
const STATUS_ADPCM_B_BRDY: u8 = 0x08;
const STATUS_ADPCM_B_PLAYING: u8 = 0x20;

/// A Yamaha YM2608 (OPNA): six FM channels, the SSG, the rhythm sounds
/// (ADPCM-A) and ADPCM-B. Its outputs are left and right (0, 1) and the
/// SSG's three channels mixed (2).
#[derive(Clone, Debug)]
pub struct Ym2608 {
    fidelity: Fidelity,
    address: u16,
    fm_samples_per_output: u8,
    irq_enable: u8,
    flag_control: u8,
    last_fm: [i32; 2],
    fm: Engine<true>,
    ssg: Ssg,
    resampler: Resampler,
    adpcm_a: AdpcmA,
    adpcm_b: AdpcmB,
    /// The rhythm ROM (8 KiB); the rhythm is silent without it.
    rom: Option<Box<[u8]>>,
    /// The ADPCM-B's RAM.
    ram: Box<[u8]>,
    busy: Option<u32>,
}

state_fields!(Ym2608 {
    address, irq_enable, flag_control, last_fm, fm, ssg, resampler, adpcm_a, adpcm_b, ram
} skip { fidelity, fm_samples_per_output, rom, busy });

impl Ym2608 {
    /// The size of the YM2608's rhythm ROM.
    pub const ROM_SIZE: usize = 0x2000;

    /// A chip with `ram_size` bytes of ADPCM-B RAM, and the rhythm ROM
    /// if there is one.
    pub fn new(fidelity: Fidelity, rom: Option<Box<[u8]>>, ram_size: usize) -> Self {
        let mut chip = Self {
            fidelity,
            address: 0,
            fm_samples_per_output: 0,
            irq_enable: 0x1f,
            flag_control: 0x1c,
            last_fm: [0; 2],
            fm: Engine::new(),
            ssg: Ssg::new(),
            resampler: Resampler::default(),
            adpcm_a: AdpcmA::new(),
            adpcm_b: AdpcmB::new(),
            rom,
            ram: vec![0; ram_size].into_boxed_slice(),
            busy: None,
        };
        chip.update_prescale(chip.fm.clock_prescale());
        chip
    }

    pub fn has_rom(&self) -> bool {
        self.rom.is_some()
    }

    pub fn reset(&mut self) {
        self.fm.reset();
        self.ssg.reset();
        self.adpcm_a.reset();
        self.adpcm_b.reset();
        // Where each rhythm sound starts and ends in the ROM.
        self.adpcm_a.set_start_end(0, 0x0000, 0x01bf);
        self.adpcm_a.set_start_end(1, 0x01c0, 0x043f);
        self.adpcm_a.set_start_end(2, 0x0440, 0x1b7f);
        self.adpcm_a.set_start_end(3, 0x1b80, 0x1cff);
        self.adpcm_a.set_start_end(4, 0x1d00, 0x1f7f);
        self.adpcm_a.set_start_end(5, 0x1f80, 0x1fff);
        self.irq_enable = 0x1f;
        self.flag_control = 0x1c;
        self.read_status_hi();
    }

    pub fn after_load(&mut self) {
        self.update_prescale(self.fm.clock_prescale());
        self.fm.invalidate_caches();
    }

    pub fn take_requests(&mut self) -> Requests {
        Requests {
            timers: std::mem::take(&mut self.fm.timer_requests),
            busy: self.busy.take(),
        }
    }

    pub fn timer_expired(&mut self, tnum: usize) {
        self.fm.timer_expired(tnum);
    }

    pub fn irq(&self) -> bool {
        self.fm.irq()
    }

    /// The YM2203-compatible status: the timers' flags.
    pub fn read_status(&self) -> u8 {
        self.fm.status() & (STATUS_TIMERA | STATUS_TIMERB)
    }

    /// The data port: the SSG's registers, and at FFh the chip's ID, 1.
    pub fn read_data(&self, input: impl Fn(bool) -> u8) -> u8 {
        if self.address < 0x10 {
            self.ssg.read(self.address as u8 & 0x0f, input)
        } else if self.address == 0xff {
            1
        } else {
            0
        }
    }

    /// The extended status, with ADPCM-B's flags.
    pub fn read_status_hi(&mut self) -> u8 {
        let mut status =
            self.fm.status() & !(STATUS_ADPCM_B_EOS | STATUS_ADPCM_B_BRDY | STATUS_ADPCM_B_PLAYING);
        let adpcm = self.adpcm_b.status();
        if adpcm & B_STATUS_EOS != 0 {
            status |= STATUS_ADPCM_B_EOS;
        }
        if adpcm & B_STATUS_BRDY != 0 {
            status |= STATUS_ADPCM_B_BRDY;
        }
        if adpcm & B_STATUS_PLAYING != 0 {
            status |= STATUS_ADPCM_B_PLAYING;
        }
        status &= !(self.flag_control & 0x1f);
        self.fm.set_reset_status(status, !status);
        status
    }

    pub fn read_data_hi(&mut self) -> u8 {
        if (self.address & 0xff) < 0x10 {
            self.adpcm_b.read(self.address as u8 & 0x0f, &mut self.ram)
        } else {
            0
        }
    }

    pub fn write_address(&mut self, data: u8) {
        self.address = data as u16;
        if let Some(p) = prescale_for(self.address, self.fm.clock_prescale()) {
            self.update_prescale(p);
        }
    }

    pub fn write_data(&mut self, data: u8) {
        if bitfield(self.address as u32, 8, 1) != 0 {
            return;
        }
        let a = self.address;
        if a < 0x10 {
            self.ssg.write(a as u8 & 0x0f, data);
        } else if a < 0x20 {
            self.adpcm_a.write(a as u8 & 0x0f, data);
        } else if a == 0x29 {
            self.irq_enable = data;
            self.fm
                .set_irq_mask(self.irq_enable & !self.flag_control & 0x1f);
        } else {
            self.fm.write(a, data);
        }
        self.busy = Some(32 * self.fm.clock_prescale() as u32);
    }

    pub fn write_address_hi(&mut self, data: u8) {
        self.address = 0x100 | data as u16;
    }

    pub fn write_data_hi(&mut self, data: u8) {
        if bitfield(self.address as u32, 8, 1) == 0 {
            return;
        }
        let a = self.address;
        if a < 0x110 {
            self.adpcm_b.write(a as u8 & 0x0f, data, &mut self.ram);
        } else if a == 0x110 {
            if bitfield(data as u32, 7, 1) != 0 {
                self.fm.set_reset_status(0, 0xff);
                self.adpcm_b.clear_status(B_STATUS_EOS | B_STATUS_PLAYING);
            } else {
                self.flag_control = data;
                self.fm
                    .set_irq_mask(self.irq_enable & !self.flag_control & 0x1f);
            }
        } else {
            self.fm.write(a, data);
        }
        self.busy = Some(32 * self.fm.clock_prescale() as u32);
    }

    /// One sample: left, right, then the SSG.
    pub fn generate(&mut self) -> [i32; 3] {
        let mut out = [0i32; 3];
        let index = self.resampler.sampindex;
        if self.fm_samples_per_output != 0 {
            if index.is_multiple_of(self.fm_samples_per_output as u32) {
                self.clock_fm_and_adpcm();
            }
            out[0] = self.last_fm[0];
            out[1] = self.last_fm[1];
        } else {
            let step = index % 3;
            if step == 0 {
                self.clock_fm_and_adpcm();
            }
            out[0] = self.last_fm[0];
            out[1] = self.last_fm[1];
            if step == 1 {
                self.clock_fm_and_adpcm();
                out[0] = (out[0] + self.last_fm[0]) / 2;
                out[1] = (out[1] + self.last_fm[1]) / 2;
            }
        }
        if let Some((sum, divisor)) = self.resampler.resample(&mut self.ssg) {
            out[2] = (sum[0] + sum[1] + sum[2]) * 2 / (3 * divisor);
        }
        out
    }

    fn update_prescale(&mut self, prescale: u8) {
        self.fm.set_clock_prescale(prescale);
        let (fm, (o, s)) = prescale_table(self.fidelity, prescale);
        self.fm_samples_per_output = fm;
        self.resampler.configure(o, s);
    }

    fn clock_fm_and_adpcm(&mut self) {
        let fmmask = if bitfield(self.irq_enable as u32, 7, 1) != 0 {
            0x3f
        } else {
            0x07
        };
        let env_counter = self.fm.clock(Engine::<true>::ALL_CHANNELS);
        let rom = self.rom.as_deref();
        if bitfield(env_counter, 0, 2) == 0 {
            let mask = if bitfield(env_counter, 2, 1) != 0 {
                0x0f
            } else {
                0x3f
            };
            self.adpcm_a.clock(mask, rom.unwrap_or(&[]));
        }
        self.adpcm_b.clock(&mut self.ram);
        let mut out = [0i32; 2];
        self.fm.output(&mut out, 1, 32767, fmmask);
        if rom.is_some() {
            self.adpcm_a.output(&mut out, 0x3f);
        }
        self.adpcm_b.output(&mut out, 1);
        self.last_fm = out.map(|v| v.clamp(-32768, 32767));
    }
}
