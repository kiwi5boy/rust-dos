//! An OPN sound board: a Yamaha YM2203 (OPN) or YM2608 (OPNA) on the ISA
//! bus, at the ports of NEC's PC-9801-26K and PC-9801-86 boards, which
//! the PC-88's and PC-98's music drivers expect. No IBM PC board had
//! these chips; this one is for DOS programs written for it, such as a
//! port of a PC-88 music driver.
//!
//! The chips are a Rust port of ymfm by Aaron Giles (BSD-3-Clause; see
//! THIRD-PARTY-NOTICES), its OPN parts only: the FM engine (`fm`), the
//! SSG (`ssg`), the YM2608's ADPCM units (`adpcm`) and the two chips
//! around them (`chip`). They give the same samples as ymfm's.
//!
//! The ports, from the base (188h):
//!
//! - base + 0: the address (write) and the status (read);
//! - base + 2: the data;
//! - base + 4, + 6: the YM2608's upper address and status, and upper
//!   data. A YM2203 board has nothing there, and they read FFh.
//!
//! The clocks are the PC-88's and PC-98's: 3.9936 MHz for the YM2203,
//! 7.9872 MHz for the YM2608, so the music written for those machines
//! plays at its pitch. The YM2608's rhythm sounds play from its internal
//! ROM, which the user supplies (`OpnConfig::rhythm_rom`); without one
//! they are silent. The SSG's I/O ports, a joystick's on NEC's boards,
//! read FFh, as with nothing connected.
//!
//! The timers run on the board's clock, which each chip sample moves on
//! by its input clocks, so a timer runs out in the sample it falls in:
//! the YM2203's CSM mode, which keys channel 3 on at each overflow of
//! timer A (FM speech), keeps its pitch. A port access moves the clock up
//! to the CPU's time if it lags. What is left out: the chips' IRQ line,
//! which no driver this board is for uses; the timers set their flags in
//! the status all the same.

mod adpcm;
mod chip;
mod fm;
mod ssg;
#[cfg(test)]
mod tests;

pub use chip::{Fidelity, Requests, Ym2203, Ym2608};

use rust_dos_audio_core::RATE;
use rust_dos_audio_core::dsp::{COUPLING_HZ, OnePoleHighpass};
use rust_dos_savestate::{Reader, Result, State, Writer};

/// The YM2203's clock on the PC-88 and the PC-9801-26K.
pub const YM2203_CLOCK: u32 = 3_993_600;
/// The YM2608's clock on the PC-88 VA and the PC-9801-86.
pub const YM2608_CLOCK: u32 = 7_987_200;

/// How the board samples its chip: ymfm's lowest fidelity, one output
/// each 24 clocks of the YM2203 (48 of the YM2608), three to an FM
/// sample, and the SSG averaged to it.
const FIDELITY: Fidelity = Fidelity::Min;

/// The chip's output rate, 166.4 kHz: the YM2203's clock / 24.
pub const NATIVE_RATE: u32 = YM2203_CLOCK / 24;

/// The board's gain to the mixer's 16-bit scale: the FM and the SSG
/// each reach it on their own.
const GAIN: f32 = 0.5;

/// The board's ADPCM-B RAM: 256 KiB, as on the PC-9801-86.
pub const ADPCM_RAM: usize = 256 * 1024;

/// The chip on the board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpnChip {
    /// A YM2203, as on the PC-9801-26K and the PC-88.
    Ym2203,
    /// A YM2608, as on the PC-9801-86 and the PC-88 VA.
    Ym2608,
}

impl OpnChip {
    /// The name the `opn` setting gives it.
    pub fn name(self) -> &'static str {
        match self {
            OpnChip::Ym2203 => "ym2203",
            OpnChip::Ym2608 => "ym2608",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "ym2203" | "opn" => Some(OpnChip::Ym2203),
            "ym2608" | "opna" => Some(OpnChip::Ym2608),
            _ => None,
        }
    }

    /// The chip's input clock.
    pub fn clock(self) -> u32 {
        match self {
            OpnChip::Ym2203 => YM2203_CLOCK,
            OpnChip::Ym2608 => YM2608_CLOCK,
        }
    }
}

/// Where the board is and what is on it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OpnConfig {
    pub chip: OpnChip,
    /// The base port: the chip at base + 0 to 6, the even ports.
    pub base: u16,
    /// The YM2608's rhythm ROM, 8 KiB, if the user has one.
    pub rhythm_rom: Option<Box<[u8]>>,
}

impl OpnConfig {
    /// The base port of NEC's boards.
    pub const BASE: u16 = 0x188;
}

#[derive(Clone, Debug)]
enum Chip {
    Opn(Box<Ym2203>),
    Opna(Box<Ym2608>),
}

/// The board.
#[derive(Clone, Debug)]
pub struct OpnBoard {
    config: OpnConfig,
    chip: Chip,
    /// How far the next mixer frame is into the chip's samples, in units
    /// of 1 / RATE of a chip sample.
    phase: u32,
    /// The board's time in the chip's input clocks: the samples made, or
    /// the CPU's time at a port access if that is later.
    clock: u64,
    /// When each timer runs out, in input clocks.
    timer_due: [Option<u64>; 2],
    timer_period: [u64; 2],
    /// Until when the chip is busy, in input clocks.
    busy_until: u64,
    coupling: [OnePoleHighpass; 2],
}

impl OpnBoard {
    pub fn new(config: OpnConfig) -> Self {
        let chip = match config.chip {
            OpnChip::Ym2203 => Chip::Opn(Box::new(Ym2203::new(FIDELITY))),
            OpnChip::Ym2608 => {
                let rom = config.rhythm_rom.clone();
                Chip::Opna(Box::new(Ym2608::new(FIDELITY, rom, ADPCM_RAM)))
            }
        };
        let mut board = Self {
            config,
            chip,
            phase: 0,
            clock: 0,
            timer_due: [None; 2],
            timer_period: [0; 2],
            busy_until: 0,
            coupling: [OnePoleHighpass::new(COUPLING_HZ); 2],
        };
        match &mut board.chip {
            Chip::Opn(c) => c.reset(),
            Chip::Opna(c) => c.reset(),
        }
        board.take_requests(0);
        board
    }

    pub fn config(&self) -> &OpnConfig {
        &self.config
    }

    /// Whether `port` is one of the board's.
    #[inline]
    pub fn claims(&self, port: u16) -> bool {
        let offset = port.wrapping_sub(self.config.base);
        offset < 8 && offset & 1 == 0
    }

    /// The emulated time in the chip's input clocks.
    fn clocks(&self, now_us: u64) -> u64 {
        (now_us as u128 * self.config.chip.clock() as u128 / 1_000_000) as u64
    }

    /// The chip's input clocks in one of its samples.
    fn clocks_per_sample(&self) -> u64 {
        (self.config.chip.clock() / NATIVE_RATE) as u64
    }

    /// Move the board's clock up to the CPU's time `now_us`, if it lags,
    /// and run the timers to it.
    fn sync(&mut self, now_us: u64) -> u64 {
        self.clock = self.clock.max(self.clocks(now_us));
        self.run_timers(self.clock);
        self.clock
    }

    fn take_requests(&mut self, now: u64) {
        let requests = match &mut self.chip {
            Chip::Opn(c) => c.take_requests(),
            Chip::Opna(c) => c.take_requests(),
        };
        for (n, request) in requests.timers.into_iter().enumerate() {
            match request {
                Some(period) if period >= 0 => {
                    self.timer_period[n] = period.max(1) as u64;
                    self.timer_due[n] = Some(now + self.timer_period[n]);
                }
                Some(_) => self.timer_due[n] = None,
                None => {}
            }
        }
        if let Some(busy) = requests.busy {
            self.busy_until = now + busy as u64;
        }
    }

    /// Run the timers up to `now`: each that ran out sets its flag (ymfm's
    /// `engine_timer_expired`) and starts again.
    fn run_timers(&mut self, now: u64) {
        for n in 0..2 {
            let Some(due) = self.timer_due[n] else {
                continue;
            };
            if due > now {
                continue;
            }
            match &mut self.chip {
                Chip::Opn(c) => c.timer_expired(n),
                Chip::Opna(c) => c.timer_expired(n),
            }
            let requests = match &mut self.chip {
                Chip::Opn(c) => c.take_requests(),
                Chip::Opna(c) => c.take_requests(),
            };
            // The timer starts again with its period: skip the periods
            // that passed since, which would only set the flag again.
            match requests.timers[n] {
                Some(period) if period >= 0 => {
                    let period = period.max(1) as u64;
                    self.timer_period[n] = period;
                    let missed = (now - due) / period;
                    self.timer_due[n] = Some(due + (missed + 1) * period);
                }
                _ => self.timer_due[n] = None,
            }
        }
    }

    /// A write to one of the board's ports at `now_us`.
    pub fn write(&mut self, port: u16, value: u8, now_us: u64) {
        let now = self.sync(now_us);
        match (&mut self.chip, port.wrapping_sub(self.config.base)) {
            (Chip::Opn(c), 0) => c.write_address(value),
            (Chip::Opn(c), 2) => c.write_data(value),
            (Chip::Opna(c), 0) => c.write_address(value),
            (Chip::Opna(c), 2) => c.write_data(value),
            (Chip::Opna(c), 4) => c.write_address_hi(value),
            (Chip::Opna(c), 6) => c.write_data_hi(value),
            _ => {}
        }
        self.take_requests(now);
    }

    /// A read of one of the board's ports at `now_us`.
    pub fn read(&mut self, port: u16, now_us: u64) -> u8 {
        let now = self.sync(now_us);
        let busy = if now < self.busy_until { 0x80 } else { 0 };
        let joystick = |_| 0xFF;
        let value = match (&mut self.chip, port.wrapping_sub(self.config.base)) {
            (Chip::Opn(c), 0) => c.read_status() | busy,
            (Chip::Opn(c), 2) => c.read_data(joystick),
            (Chip::Opna(c), 0) => c.read_status() | busy,
            (Chip::Opna(c), 2) => c.read_data(joystick),
            (Chip::Opna(c), 4) => c.read_status_hi() | busy,
            (Chip::Opna(c), 6) => c.read_data_hi(),
            _ => 0xFF,
        };
        self.take_requests(now);
        value
    }

    /// One chip sample as a stereo frame on the mixer's scale: the FM
    /// (with the YM2608's ADPCM) and the SSG's channels, which the
    /// YM2608 mixes at 2/3 each (ymfm's `ssg_resampler`, `MixTo1`) and
    /// the YM2203 board here does too.
    fn sample(&mut self) -> (f32, f32) {
        self.tick();
        match &mut self.chip {
            Chip::Opn(c) => {
                let [fm, a, b, s] = c.generate();
                let v = fm as f32 + (a + b + s) as f32 * (2.0 / 3.0);
                (v, v)
            }
            Chip::Opna(c) => {
                let [l, r, ssg] = c.generate();
                ((l + ssg) as f32, (r + ssg) as f32)
            }
        }
    }

    /// Move the clock on by one chip sample and run the timers to it, so
    /// those that run out in it act on it.
    fn tick(&mut self) {
        self.clock += self.clocks_per_sample();
        self.run_timers(self.clock);
    }

    /// The chip's next sample as ymfm's outputs (the YM2203's FM and three
    /// SSG channels; the YM2608's left, right and SSG), the timers run as
    /// for `render`: to compare the board with ymfm.
    #[doc(hidden)]
    pub fn raw_sample(&mut self) -> Vec<i32> {
        self.tick();
        match &mut self.chip {
            Chip::Opn(c) => c.generate().to_vec(),
            Chip::Opna(c) => c.generate().to_vec(),
        }
    }

    /// The next stereo frame at the mixer's rate, on a 16-bit scale: the
    /// chip's samples in it averaged.
    pub fn render(&mut self) -> (f32, f32) {
        self.phase += NATIVE_RATE;
        let (mut l, mut r, mut n) = (0.0, 0.0, 0u32);
        while self.phase >= RATE {
            self.phase -= RATE;
            let (sl, sr) = self.sample();
            l += sl;
            r += sr;
            n += 1;
        }
        let n = n.max(1) as f32;
        let l = self.coupling[0].process(l / n * GAIN);
        let r = self.coupling[1].process(r / n * GAIN);
        (l, r)
    }
}

impl State for OpnBoard {
    fn save(&self, w: &mut Writer) {
        match &self.chip {
            Chip::Opn(c) => c.save(w),
            Chip::Opna(c) => c.save(w),
        }
        self.phase.save(w);
        self.clock.save(w);
        self.timer_due.save(w);
        self.timer_period.save(w);
        self.busy_until.save(w);
        self.coupling.save(w);
    }

    fn load(&mut self, r: &mut Reader) -> Result<()> {
        match &mut self.chip {
            Chip::Opn(c) => {
                c.load(r)?;
                c.after_load();
            }
            Chip::Opna(c) => {
                c.load(r)?;
                c.after_load();
            }
        }
        self.phase.load(r)?;
        self.clock.load(r)?;
        self.timer_due.load(r)?;
        self.timer_period.load(r)?;
        self.busy_until.load(r)?;
        self.coupling.load(r)
    }
}
