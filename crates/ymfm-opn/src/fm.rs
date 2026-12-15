//! The FM part of the OPN family: ymfm's `fm_engine_base`,
//! `fm_channel`, `fm_operator` and `opn_registers_base`
//! (`ymfm_fm.ipp`, `ymfm_opn.cpp`), cut down to the two register sets
//! this crate needs: the YM2203's (`OPNA = false`) and the YM2608's
//! (`OPNA = true`). Each function keeps ymfm's arithmetic, its integer
//! widths included, so the output matches ymfm's sample for sample.

use rust_dos_savestate::state_fields;

/// ymfm's `bitfield`: `length` bits of `value` from bit `start`.
#[inline]
pub(crate) fn bitfield(value: u32, start: u32, length: u32) -> u32 {
    (value >> start) & ((1 << length) - 1)
}

#[inline]
pub(crate) fn clamp(value: i32, min: i32, max: i32) -> i32 {
    value.clamp(min, max)
}

/// The envelope's states (ymfm's `envelope_state`).
const EG_ATTACK: u8 = 1;
const EG_DECAY: u8 = 2;
const EG_SUSTAIN: u8 = 3;
const EG_RELEASE: u8 = 4;

const EG_MAX: u32 = 0x3ff;
const EG_QUIET: u32 = 0x380;
const EG_ATTACK_FULL: u32 = 62;

/// The key-on sources (ymfm's `keyon_type`).
const KEYON_NORMAL: u32 = 0;
const KEYON_CSM: u32 = 2;

/// A phase step that the LFO changes, worked out at each clock.
const PHASE_STEP_DYNAMIC: u32 = 1;

pub(crate) const REG_MODE: u16 = 0x27;
pub(crate) const STATUS_TIMERA: u8 = 0x01;
pub(crate) const STATUS_TIMERB: u8 = 0x02;
pub(crate) const STATUS_BUSY: u8 = 0x80;

/// The OPN's first prescaler, 6: one FM sample each 6 × 12 clocks of
/// the YM2203, or 6 × 24 of the YM2608.
pub(crate) const DEFAULT_PRESCALE: u8 = 6;

#[rustfmt::skip]
static SIN_TABLE: [u16; 256] = [
    0x859,0x6c3,0x607,0x58b,0x52e,0x4e4,0x4a6,0x471,0x443,0x41a,0x3f5,0x3d3,0x3b5,0x398,0x37e,0x365,
    0x34e,0x339,0x324,0x311,0x2ff,0x2ed,0x2dc,0x2cd,0x2bd,0x2af,0x2a0,0x293,0x286,0x279,0x26d,0x261,
    0x256,0x24b,0x240,0x236,0x22c,0x222,0x218,0x20f,0x206,0x1fd,0x1f5,0x1ec,0x1e4,0x1dc,0x1d4,0x1cd,
    0x1c5,0x1be,0x1b7,0x1b0,0x1a9,0x1a2,0x19b,0x195,0x18f,0x188,0x182,0x17c,0x177,0x171,0x16b,0x166,
    0x160,0x15b,0x155,0x150,0x14b,0x146,0x141,0x13c,0x137,0x133,0x12e,0x129,0x125,0x121,0x11c,0x118,
    0x114,0x10f,0x10b,0x107,0x103,0x0ff,0x0fb,0x0f8,0x0f4,0x0f0,0x0ec,0x0e9,0x0e5,0x0e2,0x0de,0x0db,
    0x0d7,0x0d4,0x0d1,0x0cd,0x0ca,0x0c7,0x0c4,0x0c1,0x0be,0x0bb,0x0b8,0x0b5,0x0b2,0x0af,0x0ac,0x0a9,
    0x0a7,0x0a4,0x0a1,0x09f,0x09c,0x099,0x097,0x094,0x092,0x08f,0x08d,0x08a,0x088,0x086,0x083,0x081,
    0x07f,0x07d,0x07a,0x078,0x076,0x074,0x072,0x070,0x06e,0x06c,0x06a,0x068,0x066,0x064,0x062,0x060,
    0x05e,0x05c,0x05b,0x059,0x057,0x055,0x053,0x052,0x050,0x04e,0x04d,0x04b,0x04a,0x048,0x046,0x045,
    0x043,0x042,0x040,0x03f,0x03e,0x03c,0x03b,0x039,0x038,0x037,0x035,0x034,0x033,0x031,0x030,0x02f,
    0x02e,0x02d,0x02b,0x02a,0x029,0x028,0x027,0x026,0x025,0x024,0x023,0x022,0x021,0x020,0x01f,0x01e,
    0x01d,0x01c,0x01b,0x01a,0x019,0x018,0x017,0x017,0x016,0x015,0x014,0x014,0x013,0x012,0x011,0x011,
    0x010,0x00f,0x00f,0x00e,0x00d,0x00d,0x00c,0x00c,0x00b,0x00a,0x00a,0x009,0x009,0x008,0x008,0x007,
    0x007,0x007,0x006,0x006,0x005,0x005,0x005,0x004,0x004,0x004,0x003,0x003,0x003,0x002,0x002,0x002,
    0x002,0x001,0x001,0x001,0x001,0x001,0x001,0x001,0x000,0x000,0x000,0x000,0x000,0x000,0x000,0x000,
];

/// ymfm's `abs_sin_attenuation`: the attenuation of a quarter sine wave.
fn abs_sin_attenuation(input: u32) -> u32 {
    let input = if bitfield(input, 8, 1) != 0 {
        !input
    } else {
        input
    };
    SIN_TABLE[(input & 0xff) as usize] as u32
}

#[rustfmt::skip]
static POWER_TABLE: [u16; 256] = {
    const fn x(a: u16) -> u16 { (a | 0x400) << 2 }
    [
    x(0x3fa),x(0x3f5),x(0x3ef),x(0x3ea),x(0x3e4),x(0x3df),x(0x3da),x(0x3d4),
    x(0x3cf),x(0x3c9),x(0x3c4),x(0x3bf),x(0x3b9),x(0x3b4),x(0x3ae),x(0x3a9),
    x(0x3a4),x(0x39f),x(0x399),x(0x394),x(0x38f),x(0x38a),x(0x384),x(0x37f),
    x(0x37a),x(0x375),x(0x370),x(0x36a),x(0x365),x(0x360),x(0x35b),x(0x356),
    x(0x351),x(0x34c),x(0x347),x(0x342),x(0x33d),x(0x338),x(0x333),x(0x32e),
    x(0x329),x(0x324),x(0x31f),x(0x31a),x(0x315),x(0x310),x(0x30b),x(0x306),
    x(0x302),x(0x2fd),x(0x2f8),x(0x2f3),x(0x2ee),x(0x2e9),x(0x2e5),x(0x2e0),
    x(0x2db),x(0x2d6),x(0x2d2),x(0x2cd),x(0x2c8),x(0x2c4),x(0x2bf),x(0x2ba),
    x(0x2b5),x(0x2b1),x(0x2ac),x(0x2a8),x(0x2a3),x(0x29e),x(0x29a),x(0x295),
    x(0x291),x(0x28c),x(0x288),x(0x283),x(0x27f),x(0x27a),x(0x276),x(0x271),
    x(0x26d),x(0x268),x(0x264),x(0x25f),x(0x25b),x(0x257),x(0x252),x(0x24e),
    x(0x249),x(0x245),x(0x241),x(0x23c),x(0x238),x(0x234),x(0x230),x(0x22b),
    x(0x227),x(0x223),x(0x21e),x(0x21a),x(0x216),x(0x212),x(0x20e),x(0x209),
    x(0x205),x(0x201),x(0x1fd),x(0x1f9),x(0x1f5),x(0x1f0),x(0x1ec),x(0x1e8),
    x(0x1e4),x(0x1e0),x(0x1dc),x(0x1d8),x(0x1d4),x(0x1d0),x(0x1cc),x(0x1c8),
    x(0x1c4),x(0x1c0),x(0x1bc),x(0x1b8),x(0x1b4),x(0x1b0),x(0x1ac),x(0x1a8),
    x(0x1a4),x(0x1a0),x(0x19c),x(0x199),x(0x195),x(0x191),x(0x18d),x(0x189),
    x(0x185),x(0x181),x(0x17e),x(0x17a),x(0x176),x(0x172),x(0x16f),x(0x16b),
    x(0x167),x(0x163),x(0x160),x(0x15c),x(0x158),x(0x154),x(0x151),x(0x14d),
    x(0x149),x(0x146),x(0x142),x(0x13e),x(0x13b),x(0x137),x(0x134),x(0x130),
    x(0x12c),x(0x129),x(0x125),x(0x122),x(0x11e),x(0x11b),x(0x117),x(0x114),
    x(0x110),x(0x10c),x(0x109),x(0x106),x(0x102),x(0x0ff),x(0x0fb),x(0x0f8),
    x(0x0f4),x(0x0f1),x(0x0ed),x(0x0ea),x(0x0e7),x(0x0e3),x(0x0e0),x(0x0dc),
    x(0x0d9),x(0x0d6),x(0x0d2),x(0x0cf),x(0x0cc),x(0x0c8),x(0x0c5),x(0x0c2),
    x(0x0be),x(0x0bb),x(0x0b8),x(0x0b5),x(0x0b1),x(0x0ae),x(0x0ab),x(0x0a8),
    x(0x0a4),x(0x0a1),x(0x09e),x(0x09b),x(0x098),x(0x094),x(0x091),x(0x08e),
    x(0x08b),x(0x088),x(0x085),x(0x082),x(0x07e),x(0x07b),x(0x078),x(0x075),
    x(0x072),x(0x06f),x(0x06c),x(0x069),x(0x066),x(0x063),x(0x060),x(0x05d),
    x(0x05a),x(0x057),x(0x054),x(0x051),x(0x04e),x(0x04b),x(0x048),x(0x045),
    x(0x042),x(0x03f),x(0x03c),x(0x039),x(0x036),x(0x033),x(0x030),x(0x02d),
    x(0x02a),x(0x028),x(0x025),x(0x022),x(0x01f),x(0x01c),x(0x019),x(0x016),
    x(0x014),x(0x011),x(0x00e),x(0x00b),x(0x008),x(0x006),x(0x003),x(0x000),
    ]
};

/// ymfm's `attenuation_to_volume`: a 4.8 attenuation as a linear level.
fn attenuation_to_volume(input: u32) -> u32 {
    (POWER_TABLE[(input & 0xff) as usize] as u32) >> (input >> 8)
}

#[rustfmt::skip]
static INCREMENT_TABLE: [u32; 64] = [
    0x00000000, 0x00000000, 0x10101010, 0x10101010,
    0x10101010, 0x10101010, 0x11101110, 0x11101110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x10101010, 0x10111010, 0x11101110, 0x11111110,
    0x11111111, 0x21112111, 0x21212121, 0x22212221,
    0x22222222, 0x42224222, 0x42424242, 0x44424442,
    0x44444444, 0x84448444, 0x84848484, 0x88848884,
    0x88888888, 0x88888888, 0x88888888, 0x88888888,
];

/// ymfm's `attenuation_increment`.
fn attenuation_increment(rate: u32, index: u32) -> u32 {
    bitfield(INCREMENT_TABLE[rate as usize], 4 * index, 4)
}

#[rustfmt::skip]
static DETUNE_ADJUSTMENT: [[u8; 4]; 32] = [
    [0, 0, 1, 2], [0, 0, 1, 2], [0, 0, 1, 2], [0, 0, 1, 2],
    [0, 1, 2, 2], [0, 1, 2, 3], [0, 1, 2, 3], [0, 1, 2, 3],
    [0, 1, 2, 4], [0, 1, 3, 4], [0, 1, 3, 4], [0, 1, 3, 5],
    [0, 2, 4, 5], [0, 2, 4, 6], [0, 2, 4, 6], [0, 2, 5, 7],
    [0, 2, 5, 8], [0, 3, 6, 8], [0, 3, 6, 9], [0, 3, 7, 10],
    [0, 4, 8, 11], [0, 4, 8, 12], [0, 4, 9, 13], [0, 5, 10, 14],
    [0, 5, 11, 16], [0, 6, 12, 17], [0, 6, 13, 19], [0, 7, 14, 20],
    [0, 8, 16, 22], [0, 8, 16, 22], [0, 8, 16, 22], [0, 8, 16, 22],
];

/// ymfm's `detune_adjustment`.
fn detune_adjustment(detune: u32, keycode: u32) -> i32 {
    let result = DETUNE_ADJUSTMENT[keycode as usize][(detune & 3) as usize] as i32;
    if bitfield(detune, 2, 1) != 0 {
        -result
    } else {
        result
    }
}

#[rustfmt::skip]
static LFO_PM_SHIFTS: [[u8; 8]; 8] = [
    [0x77, 0x77, 0x77, 0x77, 0x77, 0x77, 0x77, 0x77],
    [0x77, 0x77, 0x77, 0x77, 0x72, 0x72, 0x72, 0x72],
    [0x77, 0x77, 0x77, 0x72, 0x72, 0x72, 0x17, 0x17],
    [0x77, 0x77, 0x72, 0x72, 0x17, 0x17, 0x12, 0x12],
    [0x77, 0x77, 0x72, 0x17, 0x17, 0x17, 0x12, 0x07],
    [0x77, 0x77, 0x17, 0x12, 0x07, 0x07, 0x02, 0x01],
    [0x77, 0x77, 0x17, 0x12, 0x07, 0x07, 0x02, 0x01],
    [0x77, 0x77, 0x17, 0x12, 0x07, 0x07, 0x02, 0x01],
];

/// ymfm's `opn_lfo_pm_phase_adjustment`.
fn opn_lfo_pm_phase_adjustment(fnum_bits: u32, pm_sensitivity: u32, lfo_raw_pm: i32) -> i32 {
    let abs_pm = lfo_raw_pm.unsigned_abs();
    let shifts = LFO_PM_SHIFTS[pm_sensitivity as usize][bitfield(abs_pm, 0, 3) as usize] as u32;
    let mut adjust =
        ((fnum_bits >> bitfield(shifts, 0, 4)) + (fnum_bits >> bitfield(shifts, 4, 4))) as i32;
    if pm_sensitivity > 5 {
        adjust <<= pm_sensitivity - 5;
    }
    adjust >>= 2;
    if lfo_raw_pm < 0 { -adjust } else { adjust }
}

/// The waveform: ymfm's single OPN wave, a sine as attenuations with
/// the sign in bit 15.
fn waveform(index: u32) -> u16 {
    (abs_sin_attenuation(index) | (bitfield(index, 9, 1) << 15)) as u16
}

static WAVEFORM: std::sync::LazyLock<[u16; 0x400]> =
    std::sync::LazyLock::new(|| std::array::from_fn(|i| waveform(i as u32)));

/// The values an operator works out from its registers when they
/// change (ymfm's `opdata_cache`).
#[derive(Clone, Copy, Debug, Default)]
struct Cache {
    phase_step: u32,
    total_level: u32,
    block_freq: u32,
    detune: i32,
    multiple: u32,
    eg_sustain: u32,
    eg_rate: [u8; 6],
}

/// The registers: ymfm's `opn_registers_base<IsOpnA>`.
#[derive(Clone, Debug)]
pub(crate) struct Regs<const OPNA: bool> {
    lfo_counter: u32,
    lfo_am: u8,
    data: [u8; 0x200],
}

impl<const OPNA: bool> Regs<OPNA> {
    pub(crate) const CHANNELS: usize = if OPNA { 6 } else { 3 };
    pub(crate) const OPERATORS: usize = Self::CHANNELS * 4;
    const ALL_CHANNELS: u32 = (1 << Self::CHANNELS) - 1;

    fn new() -> Self {
        Self {
            lfo_counter: 0,
            lfo_am: 0,
            data: [0; 0x200],
        }
    }

    fn channel_offset(chnum: usize) -> u32 {
        let chnum = chnum as u32;
        if OPNA {
            (chnum % 3) + 0x100 * (chnum / 3)
        } else {
            chnum
        }
    }

    fn operator_offset(opnum: usize) -> u32 {
        let opnum = opnum as u32;
        if OPNA {
            (opnum % 12) + ((opnum % 12) / 3) + 0x100 * (opnum / 12)
        } else {
            opnum + opnum / 3
        }
    }

    /// The operators of each channel, in ymfm's order.
    const OPERATOR_MAP: [[usize; 4]; 6] = [
        [0, 6, 3, 9],
        [1, 7, 4, 10],
        [2, 8, 5, 11],
        [12, 18, 15, 21],
        [13, 19, 16, 22],
        [14, 20, 17, 23],
    ];

    fn reset(&mut self) {
        self.data.fill(0);
        if OPNA {
            for r in [0xb4, 0xb5, 0xb6, 0x1b4, 0x1b5, 0x1b6] {
                self.data[r] = 0xc0;
            }
        }
    }

    #[inline]
    fn byte(&self, offset: u32, start: u32, count: u32, extra: u32) -> u32 {
        bitfield(self.data[(offset + extra) as usize] as u32, start, count)
    }

    // ymfm's opn_registers_base::word, argument for argument.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn word(&self, o1: u32, s1: u32, c1: u32, o2: u32, s2: u32, c2: u32, extra: u32) -> u32 {
        (self.byte(o1, s1, c1, extra) << c2) | self.byte(o2, s2, c2, extra)
    }

    fn lfo_enable(&self) -> u32 {
        if OPNA { self.byte(0x22, 3, 1, 0) } else { 0 }
    }
    fn lfo_rate(&self) -> u32 {
        if OPNA { self.byte(0x22, 0, 3, 0) } else { 0 }
    }
    pub(crate) fn timer_a_value(&self) -> u32 {
        self.word(0x24, 0, 8, 0x25, 0, 2, 0)
    }
    pub(crate) fn timer_b_value(&self) -> u32 {
        self.byte(0x26, 0, 8, 0)
    }
    fn csm(&self) -> bool {
        self.byte(0x27, 6, 2, 0) == 2
    }
    fn multi_freq(&self) -> bool {
        self.byte(0x27, 6, 2, 0) != 0
    }
    fn reset_timer_b(&self) -> u32 {
        self.byte(0x27, 5, 1, 0)
    }
    fn reset_timer_a(&self) -> u32 {
        self.byte(0x27, 4, 1, 0)
    }
    fn enable_timer_b(&self) -> u32 {
        self.byte(0x27, 3, 1, 0)
    }
    fn enable_timer_a(&self) -> u32 {
        self.byte(0x27, 2, 1, 0)
    }
    fn load_timer_b(&self) -> u32 {
        self.byte(0x27, 1, 1, 0)
    }
    fn load_timer_a(&self) -> u32 {
        self.byte(0x27, 0, 1, 0)
    }
    fn multi_block_freq(&self, num: u32) -> u32 {
        self.word(0xac, 0, 6, 0xa8, 0, 8, num)
    }
    fn ch_block_freq(&self, choffs: u32) -> u32 {
        self.word(0xa4, 0, 6, 0xa0, 0, 8, choffs)
    }
    fn ch_feedback(&self, choffs: u32) -> u32 {
        self.byte(0xb0, 3, 3, choffs)
    }
    fn ch_algorithm(&self, choffs: u32) -> u32 {
        self.byte(0xb0, 0, 3, choffs)
    }
    fn ch_output_any(&self, choffs: u32) -> u32 {
        if OPNA {
            self.byte(0xb4, 6, 2, choffs)
        } else {
            1
        }
    }
    fn ch_output_0(&self, choffs: u32) -> u32 {
        if OPNA {
            self.byte(0xb4, 7, 1, choffs)
        } else {
            1
        }
    }
    fn ch_output_1(&self, choffs: u32) -> u32 {
        if OPNA {
            self.byte(0xb4, 6, 1, choffs)
        } else {
            0
        }
    }
    fn ch_lfo_am_sens(&self, choffs: u32) -> u32 {
        if OPNA {
            self.byte(0xb4, 4, 2, choffs)
        } else {
            0
        }
    }
    fn ch_lfo_pm_sens(&self, choffs: u32) -> u32 {
        if OPNA {
            self.byte(0xb4, 0, 3, choffs)
        } else {
            0
        }
    }
    fn op_detune(&self, opoffs: u32) -> u32 {
        self.byte(0x30, 4, 3, opoffs)
    }
    fn op_multiple(&self, opoffs: u32) -> u32 {
        self.byte(0x30, 0, 4, opoffs)
    }
    fn op_total_level(&self, opoffs: u32) -> u32 {
        self.byte(0x40, 0, 7, opoffs)
    }
    fn op_ksr(&self, opoffs: u32) -> u32 {
        self.byte(0x50, 6, 2, opoffs)
    }
    fn op_attack_rate(&self, opoffs: u32) -> u32 {
        self.byte(0x50, 0, 5, opoffs)
    }
    fn op_decay_rate(&self, opoffs: u32) -> u32 {
        self.byte(0x60, 0, 5, opoffs)
    }
    fn op_lfo_am_enable(&self, opoffs: u32) -> u32 {
        if OPNA {
            self.byte(0x60, 7, 1, opoffs)
        } else {
            0
        }
    }
    fn op_sustain_rate(&self, opoffs: u32) -> u32 {
        self.byte(0x70, 0, 5, opoffs)
    }
    fn op_sustain_level(&self, opoffs: u32) -> u32 {
        self.byte(0x80, 4, 4, opoffs)
    }
    fn op_release_rate(&self, opoffs: u32) -> u32 {
        self.byte(0x80, 0, 4, opoffs)
    }
    fn op_ssg_eg_enable(&self, opoffs: u32) -> u32 {
        self.byte(0x90, 3, 1, opoffs)
    }
    fn op_ssg_eg_mode(&self, opoffs: u32) -> u32 {
        self.byte(0x90, 0, 3, opoffs)
    }

    /// A register write; the channel and operators to key, for a write
    /// to 28h.
    fn write(&mut self, index: u16, data: u8) -> Option<(u32, u32)> {
        let index = index as usize;
        if index & 0xf0 == 0xa0 {
            if bitfield(index as u32, 0, 2) == 3 {
                return None;
            }
            // The upper frequency byte waits in a latch, which the two
            // banks share, until the lower is written.
            let latch = 0xb8 | bitfield(index as u32, 3, 1) as usize;
            if bitfield(index as u32, 2, 1) != 0 {
                self.data[latch] = data & 0x3f;
            } else {
                self.data[index] = data;
                self.data[index | 4] = self.data[latch];
            }
            return None;
        } else if index & 0xf8 == 0xb8 {
            return None;
        }
        self.data[index] = data;
        if index == 0x28 {
            let mut channel = bitfield(data as u32, 0, 2);
            if channel == 3 {
                return None;
            }
            if OPNA {
                channel += bitfield(data as u32, 2, 1) * 3;
            }
            return Some((channel, bitfield(data as u32, 4, 4)));
        }
        None
    }

    fn clock_noise_and_lfo(&mut self) -> i32 {
        if !OPNA || self.lfo_enable() == 0 {
            self.lfo_counter = 0;
            self.lfo_am = if OPNA { 0x3f } else { 0 };
            return 0;
        }
        const LFO_MAX_COUNT: [u32; 8] = [109, 78, 72, 68, 63, 45, 9, 6];
        let subcount = self.lfo_counter as u8 as u32;
        self.lfo_counter = self.lfo_counter.wrapping_add(1);
        if subcount >= LFO_MAX_COUNT[self.lfo_rate() as usize] {
            self.lfo_counter = self.lfo_counter.wrapping_add(0x101 - subcount);
        }
        self.lfo_am = bitfield(self.lfo_counter, 8, 6) as u8;
        if bitfield(self.lfo_counter, 8 + 6, 1) == 0 {
            self.lfo_am ^= 0x3f;
        }
        let mut pm = bitfield(self.lfo_counter, 10, 3) as i32;
        if bitfield(self.lfo_counter, 10 + 3, 1) != 0 {
            pm ^= 7;
        }
        if bitfield(self.lfo_counter, 10 + 4, 1) != 0 {
            -pm
        } else {
            pm
        }
    }

    fn lfo_am_offset(&self, choffs: u32) -> u32 {
        let am_shift = (1u32 << (self.ch_lfo_am_sens(choffs) ^ 3)) - 1;
        ((self.lfo_am as u32) << 1) >> am_shift
    }

    fn cache_operator_data(&self, choffs: u32, opoffs: u32, cache: &mut Cache) {
        let mut block_freq = self.ch_block_freq(choffs);
        if self.multi_freq() && choffs == 2 {
            match opoffs {
                2 => block_freq = self.multi_block_freq(1),
                10 => block_freq = self.multi_block_freq(2),
                6 => block_freq = self.multi_block_freq(0),
                _ => {}
            }
        }
        cache.block_freq = block_freq;
        let mut keycode = bitfield(block_freq, 10, 4) << 1;
        keycode |= bitfield(0xfe80, bitfield(block_freq, 7, 4), 1);
        cache.detune = detune_adjustment(self.op_detune(opoffs), keycode);
        cache.multiple = self.op_multiple(opoffs) * 2;
        if cache.multiple == 0 {
            cache.multiple = 1;
        }
        cache.phase_step = if !OPNA || self.lfo_enable() == 0 || self.ch_lfo_pm_sens(choffs) == 0 {
            self.compute_phase_step(choffs, cache, 0)
        } else {
            PHASE_STEP_DYNAMIC
        };
        cache.total_level = self.op_total_level(opoffs) << 3;
        let mut sustain = self.op_sustain_level(opoffs);
        sustain |= (sustain + 1) & 0x10;
        cache.eg_sustain = sustain << 5;
        let ksrval = keycode >> (self.op_ksr(opoffs) ^ 3);
        let rate = |raw: u32| {
            if raw == 0 {
                0
            } else {
                (raw + ksrval).min(63) as u8
            }
        };
        cache.eg_rate[EG_ATTACK as usize] = rate(self.op_attack_rate(opoffs) * 2);
        cache.eg_rate[EG_DECAY as usize] = rate(self.op_decay_rate(opoffs) * 2);
        cache.eg_rate[EG_SUSTAIN as usize] = rate(self.op_sustain_rate(opoffs) * 2);
        cache.eg_rate[EG_RELEASE as usize] = rate(self.op_release_rate(opoffs) * 4 + 2);
    }

    fn compute_phase_step(&self, choffs: u32, cache: &Cache, lfo_raw_pm: i32) -> u32 {
        let mut fnum = bitfield(cache.block_freq, 0, 11) << 1;
        let pm_sensitivity = self.ch_lfo_pm_sens(choffs);
        if pm_sensitivity != 0 {
            let adjust = opn_lfo_pm_phase_adjustment(
                bitfield(cache.block_freq, 4, 7),
                pm_sensitivity,
                lfo_raw_pm,
            );
            fnum = fnum.wrapping_add(adjust as u32) & 0xfff;
        }
        let block = bitfield(cache.block_freq, 11, 3);
        let mut phase_step = (fnum << block) >> 2;
        phase_step = phase_step.wrapping_add(cache.detune as u32);
        phase_step &= 0x1ffff;
        (phase_step * cache.multiple) >> 1
    }
}

state_fields!(Regs<false> { lfo_counter, lfo_am, data });
state_fields!(Regs<true> { lfo_counter, lfo_am, data });

/// One operator: ymfm's `fm_operator`.
#[derive(Clone, Debug, Default)]
struct Operator {
    choffs: u32,
    opoffs: u32,
    /// 10.10 fixed point.
    phase: u32,
    /// 4.6 fixed point.
    env_attenuation: u16,
    env_state: u8,
    ssg_inverted: u8,
    key_state: u8,
    keyon_live: u8,
    cache: Cache,
}

state_fields!(Operator {
    phase,
    env_attenuation,
    env_state,
    ssg_inverted,
    key_state,
    keyon_live
} skip { choffs, opoffs, cache });

impl Operator {
    fn new(choffs: u32, opoffs: u32) -> Self {
        Self {
            choffs,
            opoffs,
            env_attenuation: EG_MAX as u16,
            env_state: EG_RELEASE,
            ..Self::default()
        }
    }

    fn reset(&mut self) {
        self.phase = 0;
        self.env_attenuation = EG_MAX as u16;
        self.env_state = EG_RELEASE;
        self.ssg_inverted = 0;
        self.key_state = 0;
        self.keyon_live = 0;
    }

    fn phase(&self) -> u32 {
        self.phase >> 10
    }

    fn prepare<const A: bool>(&mut self, regs: &Regs<A>) -> bool {
        regs.cache_operator_data(self.choffs, self.opoffs, &mut self.cache);
        self.clock_keystate((self.keyon_live != 0) as u32, regs);
        self.keyon_live &= !(1 << KEYON_CSM);
        self.env_state != EG_RELEASE || (self.env_attenuation as u32) < EG_QUIET
    }

    fn clock<const A: bool>(&mut self, env_counter: u32, lfo_raw_pm: i32, regs: &Regs<A>) {
        if regs.op_ssg_eg_enable(self.opoffs) != 0 {
            self.clock_ssg_eg_state(regs);
        } else {
            self.ssg_inverted = 0;
        }
        if bitfield(env_counter, 0, 2) == 0 {
            self.clock_envelope(env_counter >> 2, regs);
        }
        let mut phase_step = self.cache.phase_step;
        if phase_step == PHASE_STEP_DYNAMIC {
            phase_step = regs.compute_phase_step(self.choffs, &self.cache, lfo_raw_pm);
        }
        self.phase = self.phase.wrapping_add(phase_step);
    }

    fn compute_volume<const A: bool>(&self, phase: u32, am_offset: u32, regs: &Regs<A>) -> i32 {
        if self.env_attenuation as u32 > EG_QUIET {
            return 0;
        }
        let sin_attenuation = WAVEFORM[(phase & 0x3ff) as usize] as u32;
        let env_attenuation = self.envelope_attenuation(am_offset, regs) << 2;
        let result = attenuation_to_volume((sin_attenuation & 0x7fff) + env_attenuation) as i32;
        if bitfield(sin_attenuation, 15, 1) != 0 {
            -result
        } else {
            result
        }
    }

    fn keyonoff(&mut self, on: u32, kind: u32) {
        self.keyon_live = (self.keyon_live & !(1 << kind)) | (((on & 1) as u8) << kind);
    }

    fn start_attack<const A: bool>(&mut self, is_restart: bool, regs: &Regs<A>) {
        if self.env_state == EG_ATTACK {
            return;
        }
        self.env_state = EG_ATTACK;
        if !is_restart {
            self.ssg_inverted = (regs.op_ssg_eg_enable(self.opoffs)
                & bitfield(regs.op_ssg_eg_mode(self.opoffs), 2, 1))
                as u8;
            self.phase = 0;
        }
        if self.cache.eg_rate[EG_ATTACK as usize] as u32 >= EG_ATTACK_FULL {
            self.env_attenuation = 0;
        }
    }

    fn start_release(&mut self) {
        if self.env_state >= EG_RELEASE {
            return;
        }
        self.env_state = EG_RELEASE;
        if self.ssg_inverted != 0 {
            self.env_attenuation = ((0x200 - self.env_attenuation as i32) & 0x3ff) as u16;
            self.ssg_inverted = 0;
        }
    }

    fn clock_keystate<const A: bool>(&mut self, keystate: u32, regs: &Regs<A>) {
        if keystate ^ self.key_state as u32 != 0 {
            self.key_state = keystate as u8;
            if keystate != 0 {
                self.start_attack(false, regs);
            } else {
                self.start_release();
            }
        }
    }

    fn clock_ssg_eg_state<const A: bool>(&mut self, regs: &Regs<A>) {
        if bitfield(self.env_attenuation as u32, 9, 1) == 0 {
            return;
        }
        let mode = regs.op_ssg_eg_mode(self.opoffs);
        if bitfield(mode, 0, 1) != 0 {
            self.ssg_inverted = (bitfield(mode, 2, 1) ^ bitfield(mode, 1, 1)) as u8;
            if self.env_state != EG_ATTACK {
                self.env_attenuation = if self.ssg_inverted != 0 { 0x200 } else { 0x3ff };
            }
        } else {
            self.ssg_inverted ^= bitfield(mode, 1, 1) as u8;
            if self.env_state == EG_DECAY || self.env_state == EG_SUSTAIN {
                self.start_attack(true, regs);
            }
            if bitfield(mode, 1, 1) == 0 {
                self.phase = 0;
            }
        }
        if self.env_state == EG_RELEASE {
            self.env_attenuation = 0x3ff;
        }
    }

    fn clock_envelope<const A: bool>(&mut self, env_counter: u32, regs: &Regs<A>) {
        if self.env_state == EG_ATTACK && self.env_attenuation == 0 {
            self.env_state = EG_DECAY;
        }
        if self.env_state == EG_DECAY && self.env_attenuation as u32 >= self.cache.eg_sustain {
            self.env_state = EG_SUSTAIN;
        }
        let rate = self.cache.eg_rate[self.env_state as usize] as u32;
        let rate_shift = rate >> 2;
        let env_counter = env_counter.wrapping_shl(rate_shift);
        if bitfield(env_counter, 0, 11) != 0 {
            return;
        }
        let relevant_bits = bitfield(
            env_counter,
            if rate_shift <= 11 { 11 } else { rate_shift },
            3,
        );
        let increment = attenuation_increment(rate, relevant_bits);
        if self.env_state == EG_ATTACK {
            if rate < EG_ATTACK_FULL {
                // In ymfm, ~attenuation is an int and the product an
                // unsigned 32-bit value, shifted logically.
                let att = self.env_attenuation as u32;
                let add = ((!att).wrapping_mul(increment)) >> 4;
                self.env_attenuation = att.wrapping_add(add) as u16;
            }
        } else {
            if regs.op_ssg_eg_enable(self.opoffs) == 0 {
                self.env_attenuation += increment as u16;
            } else if self.env_attenuation < 0x200 {
                self.env_attenuation += 4 * increment as u16;
            }
            if self.env_attenuation >= 0x400 {
                self.env_attenuation = 0x3ff;
            }
        }
    }

    fn envelope_attenuation<const A: bool>(&self, am_offset: u32, regs: &Regs<A>) -> u32 {
        let mut result = self.env_attenuation as u32;
        if self.ssg_inverted != 0 {
            result = 0x200u32.wrapping_sub(result) & 0x3ff;
        }
        if regs.op_lfo_am_enable(self.opoffs) != 0 {
            result += am_offset;
        }
        result += self.cache.total_level;
        result.min(EG_MAX)
    }
}

/// One channel of four operators: ymfm's `fm_channel`.
#[derive(Clone, Debug, Default)]
struct Channel {
    choffs: u32,
    feedback: [i16; 2],
    feedback_in: i16,
    ops: [usize; 4],
}

state_fields!(Channel { feedback, feedback_in } skip { choffs, ops });

/// The operators' connections for each algorithm (ymfm's
/// `s_algorithm_ops`, the eight OPN ones).
const fn algorithm(
    op2in: u16,
    op3in: u16,
    op4in: u16,
    op1out: u16,
    op2out: u16,
    op3out: u16,
) -> u16 {
    op2in | (op3in << 1) | (op4in << 4) | (op1out << 7) | (op2out << 8) | (op3out << 9)
}

#[rustfmt::skip]
static ALGORITHM_OPS: [u16; 8] = [
    algorithm(1, 2, 3, 0, 0, 0),
    algorithm(0, 5, 3, 0, 0, 0),
    algorithm(0, 2, 6, 0, 0, 0),
    algorithm(1, 0, 7, 0, 0, 0),
    algorithm(1, 0, 3, 0, 1, 0),
    algorithm(1, 1, 1, 0, 1, 1),
    algorithm(1, 0, 0, 0, 1, 1),
    algorithm(0, 0, 0, 1, 1, 1),
];

/// The mix of an engine's channels, one entry per output.
pub(crate) type Output<const N: usize> = [i32; N];

/// The FM engine: ymfm's `fm_engine_base`.
#[derive(Clone, Debug)]
pub(crate) struct Engine<const OPNA: bool> {
    pub(crate) regs: Regs<OPNA>,
    ops: Vec<Operator>,
    chans: Vec<Channel>,
    env_counter: u32,
    status: u8,
    clock_prescale: u8,
    irq_mask: u8,
    irq_state: u8,
    timer_running: [u8; 2],
    total_clocks: u8,
    active_channels: u32,
    modified_channels: u32,
    prepare_count: u32,
    /// What ymfm's `ymfm_set_timer` would be told, for the chip's owner
    /// to act on: a timer's period in input clocks, or -1 to stop it.
    pub(crate) timer_requests: [Option<i32>; 2],
}

state_fields!(Engine<false> {
    regs, ops, chans, env_counter, status, clock_prescale, irq_mask, irq_state,
    timer_running, total_clocks
} skip { active_channels, modified_channels, prepare_count, timer_requests });
state_fields!(Engine<true> {
    regs, ops, chans, env_counter, status, clock_prescale, irq_mask, irq_state,
    timer_running, total_clocks
} skip { active_channels, modified_channels, prepare_count, timer_requests });

impl<const OPNA: bool> Engine<OPNA> {
    pub(crate) const ALL_CHANNELS: u32 = Regs::<OPNA>::ALL_CHANNELS;

    pub(crate) fn new() -> Self {
        let n_ch = Regs::<OPNA>::CHANNELS;
        let ops = (0..Regs::<OPNA>::OPERATORS)
            .map(|n| Operator::new(0, Regs::<OPNA>::operator_offset(n)))
            .collect::<Vec<_>>();
        let mut engine = Self {
            regs: Regs::new(),
            ops,
            chans: Vec::new(),
            env_counter: 0,
            status: 0,
            clock_prescale: DEFAULT_PRESCALE,
            irq_mask: STATUS_TIMERA | STATUS_TIMERB,
            irq_state: 0,
            timer_running: [0; 2],
            total_clocks: 0,
            active_channels: Self::ALL_CHANNELS,
            modified_channels: Self::ALL_CHANNELS,
            prepare_count: 0,
            timer_requests: [None; 2],
        };
        for ch in 0..n_ch {
            let choffs = Regs::<OPNA>::channel_offset(ch);
            let ops = Regs::<OPNA>::OPERATOR_MAP[ch];
            for &op in &ops {
                engine.ops[op].choffs = choffs;
            }
            engine.chans.push(Channel {
                choffs,
                ops,
                ..Channel::default()
            });
        }
        engine
    }

    /// Every register's channel cache is out of date, as after a load.
    pub(crate) fn invalidate_caches(&mut self) {
        self.modified_channels = Self::ALL_CHANNELS;
    }

    pub(crate) fn reset(&mut self) {
        self.set_reset_status(0, 0xff);
        self.regs.reset();
        self.write(REG_MODE, 0);
        for ch in &mut self.chans {
            ch.feedback = [0; 2];
            ch.feedback_in = 0;
        }
        for op in &mut self.ops {
            op.reset();
        }
    }

    pub(crate) fn clock_prescale(&self) -> u8 {
        self.clock_prescale
    }

    pub(crate) fn set_clock_prescale(&mut self, prescale: u8) {
        self.clock_prescale = prescale;
    }

    pub(crate) fn status(&self) -> u8 {
        self.status & !STATUS_BUSY
    }

    pub(crate) fn set_reset_status(&mut self, set: u8, reset: u8) -> u8 {
        self.status = (self.status | set) & !(reset | STATUS_BUSY);
        self.check_interrupts();
        self.status
    }

    pub(crate) fn set_irq_mask(&mut self, mask: u8) {
        self.irq_mask = mask;
        self.check_interrupts();
    }

    /// Whether the chip's IRQ output is asserted.
    pub(crate) fn irq(&self) -> bool {
        self.irq_state != 0
    }

    fn check_interrupts(&mut self) {
        // The OPN has no IRQ bit in its status (STATUS_IRQ = 0).
        self.irq_state = (self.status & self.irq_mask != 0) as u8;
    }

    /// One FM clock; the envelope counter, which the YM2608's ADPCM-A
    /// takes its pace from.
    pub(crate) fn clock(&mut self, chanmask: u32) -> u32 {
        self.total_clocks = self.total_clocks.wrapping_add(1);
        let prepare = self.modified_channels != 0 || {
            let count = self.prepare_count;
            self.prepare_count += 1;
            count >= 4096
        };
        if prepare {
            self.active_channels = 0;
            for chnum in 0..self.chans.len() {
                if bitfield(chanmask, chnum as u32, 1) != 0 {
                    let mut active = false;
                    for opnum in self.chans[chnum].ops {
                        active |= self.ops[opnum].prepare(&self.regs);
                    }
                    if active {
                        self.active_channels |= 1 << chnum;
                    }
                }
            }
            self.modified_channels = 0;
            self.prepare_count = 0;
        }
        // EG_CLOCK_DIVIDER 3: the envelope moves on three clocks of four.
        self.env_counter = self.env_counter.wrapping_add(1);
        if bitfield(self.env_counter, 0, 2) == 3 {
            self.env_counter = self.env_counter.wrapping_add(1);
        }
        let lfo_raw_pm = self.regs.clock_noise_and_lfo();
        for chnum in 0..self.chans.len() {
            if bitfield(chanmask, chnum as u32, 1) != 0 {
                let ch = &mut self.chans[chnum];
                ch.feedback[0] = ch.feedback[1];
                ch.feedback[1] = ch.feedback_in;
                for opnum in ch.ops {
                    self.ops[opnum].clock(self.env_counter, lfo_raw_pm, &self.regs);
                }
            }
        }
        self.env_counter
    }

    /// Add the channels' outputs to `output`.
    pub(crate) fn output<const N: usize>(
        &mut self,
        output: &mut Output<N>,
        rshift: u32,
        clipmax: i32,
        chanmask: u32,
    ) {
        let chanmask = chanmask & self.active_channels;
        for chnum in 0..self.chans.len() {
            if bitfield(chanmask, chnum as u32, 1) != 0 {
                self.output_4op(chnum, output, rshift, clipmax);
            }
        }
    }

    fn output_4op<const N: usize>(
        &mut self,
        chnum: usize,
        output: &mut Output<N>,
        rshift: u32,
        clipmax: i32,
    ) {
        let regs = &self.regs;
        let ch = &self.chans[chnum];
        let choffs = ch.choffs;
        let [o1, o2, o3, o4] = ch.ops.map(|n| &self.ops[n]);
        let am_offset = regs.lfo_am_offset(choffs);
        let mut opmod = 0i32;
        let feedback = regs.ch_feedback(choffs);
        if feedback != 0 {
            opmod = (ch.feedback[0] as i32 + ch.feedback[1] as i32) >> (10 - feedback);
        }
        let feedback_in = o1.compute_volume(
            (o1.phase() as i32).wrapping_add(opmod) as u32,
            am_offset,
            regs,
        ) as i16;
        let op1value = feedback_in as i32;
        let any = regs.ch_output_any(choffs);
        let algorithm_ops = ALGORITHM_OPS[regs.ch_algorithm(choffs) as usize] as u32;
        let mut result = 0;
        if any != 0 {
            let mut opout = [0i16; 8];
            opout[1] = op1value as i16;
            opmod = opout[bitfield(algorithm_ops, 0, 1) as usize] as i32 >> 1;
            opout[2] = o2.compute_volume(
                (o2.phase() as i32).wrapping_add(opmod) as u32,
                am_offset,
                regs,
            ) as i16;
            opout[5] = opout[1].wrapping_add(opout[2]);
            opmod = opout[bitfield(algorithm_ops, 1, 3) as usize] as i32 >> 1;
            opout[3] = o3.compute_volume(
                (o3.phase() as i32).wrapping_add(opmod) as u32,
                am_offset,
                regs,
            ) as i16;
            opout[6] = opout[1].wrapping_add(opout[3]);
            opout[7] = opout[2].wrapping_add(opout[3]);
            opmod = opout[bitfield(algorithm_ops, 4, 3) as usize] as i32 >> 1;
            result = o4.compute_volume(
                (o4.phase() as i32).wrapping_add(opmod) as u32,
                am_offset,
                regs,
            );
            result >>= rshift;
            let clipmin = -clipmax - 1;
            if bitfield(algorithm_ops, 7, 1) != 0 {
                result = clamp(result + (opout[1] as i32 >> rshift), clipmin, clipmax);
            }
            if bitfield(algorithm_ops, 8, 1) != 0 {
                result = clamp(result + (opout[2] as i32 >> rshift), clipmin, clipmax);
            }
            if bitfield(algorithm_ops, 9, 1) != 0 {
                result = clamp(result + (opout[3] as i32 >> rshift), clipmin, clipmax);
            }
        }
        let out0 = N == 1 || regs.ch_output_0(choffs) != 0;
        let out1 = N >= 2 && regs.ch_output_1(choffs) != 0;
        self.chans[chnum].feedback_in = feedback_in;
        if any == 0 {
            return;
        }
        if out0 {
            output[0] += result;
        }
        if out1 {
            output[1 % N] += result;
        }
    }

    /// A write to a register other than the SSG's and ADPCM's.
    pub(crate) fn write(&mut self, regnum: u16, data: u8) {
        if regnum == REG_MODE {
            self.mode_write(data);
            return;
        }
        self.modified_channels = Self::ALL_CHANNELS;
        if let Some((channel, opmask)) = self.regs.write(regnum, data)
            && (channel as usize) < self.chans.len()
        {
            for (n, opnum) in self.chans[channel as usize].ops.into_iter().enumerate() {
                self.ops[opnum].keyonoff(bitfield(opmask, n as u32, 1), KEYON_NORMAL);
            }
        }
    }

    fn update_timer(&mut self, tnum: usize, enable: u32, delta_clocks: i32) {
        if enable != 0 && self.timer_running[tnum] == 0 {
            let mut period = if tnum == 0 {
                1024 - self.regs.timer_a_value() as i32
            } else {
                16 * (256 - self.regs.timer_b_value() as i32)
            };
            period += delta_clocks;
            let clocks = period * Regs::<OPNA>::OPERATORS as i32 * self.clock_prescale as i32;
            self.timer_requests[tnum] = Some(clocks);
            self.timer_running[tnum] = 1;
        } else if enable == 0 {
            self.timer_requests[tnum] = Some(-1);
            self.timer_running[tnum] = 0;
        }
    }

    /// A timer has run out (ymfm's `engine_timer_expired`).
    pub(crate) fn timer_expired(&mut self, tnum: usize) {
        if tnum == 0 && self.regs.enable_timer_a() != 0 {
            self.set_reset_status(STATUS_TIMERA, 0);
        } else if tnum == 1 && self.regs.enable_timer_b() != 0 {
            self.set_reset_status(STATUS_TIMERB, 0);
        }
        if tnum == 0 && self.regs.csm() {
            // CSM keys channel 3's operators on at each overflow.
            for (n, opnum) in self.chans[2].ops.into_iter().enumerate() {
                self.ops[opnum].keyonoff(bitfield(0xf, n as u32, 1), KEYON_CSM);
            }
            self.modified_channels |= 1 << 2;
        }
        self.timer_running[tnum] = 0;
        self.update_timer(tnum, 1, 0);
    }

    fn mode_write(&mut self, data: u8) {
        self.modified_channels = Self::ALL_CHANNELS;
        self.regs.write(REG_MODE, data);
        let mut reset_mask = 0;
        if self.regs.reset_timer_b() != 0 {
            reset_mask |= STATUS_TIMERB;
        }
        if self.regs.reset_timer_a() != 0 {
            reset_mask |= STATUS_TIMERA;
        }
        self.set_reset_status(0, reset_mask);
        let load_b = self.regs.load_timer_b();
        self.update_timer(1, load_b, -((self.total_clocks & 15) as i32));
        let load_a = self.regs.load_timer_a();
        self.update_timer(0, load_a, 0);
    }
}
