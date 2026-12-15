//! Play a register log through one of the chips and write every output
//! of every sample, to compare with ymfm's own C++ playing the same log.
//!
//! `ymfm_log ym2203|ym2608 FIDELITY LOG OUT [ROM]`: FIDELITY is max, med
//! or min, or board for the board (min) with its timers, which run out
//! in the sample they fall in, as the C++ side runs ymfm's; LOG has one line per write, `SAMPLE PORT VALUE` in hex, the
//! write coming after SAMPLE samples, PORT 0-3 as ymfm's `write`
//! offsets, and a last line `end SAMPLES`; OUT gets each sample's outputs
//! as little-endian 32-bit integers. ROM is the YM2608's rhythm ROM.

use rust_dos_ymfm_opn::{ADPCM_RAM, Fidelity, OpnBoard, OpnChip, OpnConfig, Ym2203, Ym2608};
use std::io::Write;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let fidelity = match args[2].as_str() {
        "max" => Fidelity::Max,
        "med" => Fidelity::Med,
        _ => Fidelity::Min,
    };
    let log = std::fs::read_to_string(&args[3]).expect("log");
    let mut out = std::io::BufWriter::new(std::fs::File::create(&args[4]).expect("out"));
    let rom = args
        .get(5)
        .map(|p| std::fs::read(p).expect("rom").into_boxed_slice());
    let mut writes = Vec::new();
    let mut end = 0u64;
    for line in log.lines() {
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.first() == Some(&"end") {
            end = f[1].parse().unwrap();
        } else if f.len() == 3 {
            let n = u64::from_str_radix(f[0], 16).unwrap();
            let port = u32::from_str_radix(f[1], 16).unwrap();
            let value = u8::from_str_radix(f[2], 16).unwrap();
            writes.push((n, port, value));
        }
    }
    let opna = args[1] == "ym2608";
    if args[2] == "board" {
        let chip = if opna {
            OpnChip::Ym2608
        } else {
            OpnChip::Ym2203
        };
        let base = OpnConfig::BASE;
        let mut board = OpnBoard::new(OpnConfig {
            chip,
            base,
            rhythm_rom: rom,
        });
        let mut next = 0;
        for sample in 0..end {
            while next < writes.len() && writes[next].0 <= sample {
                let (_, port, value) = writes[next];
                board.write(base + 2 * port as u16, value, 0);
                next += 1;
            }
            for v in board.raw_sample() {
                out.write_all(&v.to_le_bytes()).unwrap();
            }
        }
        return;
    }
    let mut opn = Ym2203::new(fidelity);
    let mut opna_chip = Ym2608::new(fidelity, rom, ADPCM_RAM);
    opn.reset();
    opna_chip.reset();
    let mut next = 0;
    for sample in 0..end {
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
        let values: Vec<i32> = if opna {
            opna_chip.generate().to_vec()
        } else {
            opn.generate().to_vec()
        };
        for v in values {
            out.write_all(&v.to_le_bytes()).unwrap();
        }
    }
}
