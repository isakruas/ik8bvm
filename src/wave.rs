// Copyright 2026 The IKIDE Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Full timer/counter model for the parts listed in [`wave_hw`] (ATmega32,
//! ATmega328P): every waveform generation mode (normal, CTC, fast PWM,
//! phase correct, phase and frequency correct) with the datasheet's TOP
//! values and OCR double buffering, the compare output units driving the OC
//! pins, input capture (ICP pin or analog comparator, edge select), external
//! clock sources (T0/T1 pins), plus the analog comparator, INT2 and the
//! watchdog timer. Parts without a table here keep the simpler timer model in
//! `core.rs`.
//!
//! All register addresses are I/O addresses (data address - 0x20).
//!
//! Not modelled: the input capture noise canceler's four-sample delay, the
//! asynchronous Timer2 clock (AS2), and force output compare (FOC) strobes.

use super::AvrVm;
use crate::hw::TimerIrq;

/// Prescaler table entry meaning "count falling edges on the T pin".
pub const EXT_FALL: u32 = u32::MAX - 1;
/// Prescaler table entry meaning "count rising edges on the T pin".
pub const EXT_RISE: u32 = u32::MAX;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Normal,
    Ctc,
    Fast,
    Phase,
    PhaseFreq,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Top {
    /// 0xFF or 0xFFFF.
    Max,
    Fixed(u16),
    Ocra,
    Icr,
}

#[derive(Clone, Copy, Debug)]
pub struct Mode {
    pub kind: Kind,
    pub top: Top,
}

/// One register bit; `reg == 0` means "absent".
#[derive(Clone, Copy, Debug)]
pub struct Bit {
    pub reg: u32,
    pub bit: u8,
}

/// A port pin: PORT, DDR and PIN registers and the bit.
#[derive(Clone, Copy, Debug)]
pub struct Pin {
    pub port: u32,
    pub ddr: u32,
    pub pin: u32,
    pub bit: u8,
}

/// One output compare unit.
#[derive(Clone, Copy, Debug)]
pub struct Channel {
    pub ocr_l: u32,
    pub ocr_h: u32,
    /// COMnx1:0 live at bits `com_shift + 1 : com_shift` of `com_reg`.
    pub com_reg: u32,
    pub com_shift: u8,
    pub oc: Pin,
    pub irq: TimerIrq,
}

#[derive(Clone, Copy, Debug)]
pub struct WaveHw {
    pub bits16: bool,
    pub tcnt_l: u32,
    pub tcnt_h: u32,
    pub cs_reg: u32,
    pub prescale: [u32; 8],
    pub wgm: [Bit; 4],
    pub modes: &'static [Option<Mode>],
    pub ch: [Option<Channel>; 2],
    pub ovf: TimerIrq,
    /// Input capture: ICR register, flag/vector, ICES bit, ICP pin, ACIC bit.
    pub icr_l: u32,
    pub icr_h: u32,
    pub capt: TimerIrq,
    pub ices: Bit,
    pub icp: Bit,
    pub acic: Bit,
    /// External clock input (T0/T1), read from its PIN register.
    pub tpin: Bit,
}

#[derive(Clone, Copy, Debug)]
pub struct AcompHw {
    pub acsr: u32,
    /// ACME and the register holding it (SFIOR on the ATmega32, ADCSRB on the 328P).
    pub acme: Bit,
    pub adcsra: u32,
    pub admux: u32,
    pub vector: u8,
    /// Bandgap reference in ADC units of a 5 V reference (ACBG selects it).
    pub bandgap: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct Int2Hw {
    pub vector: u8,
    pub enable: Bit,
    pub flag: Bit,
    /// ISC2: 0 falling edge, 1 rising edge.
    pub isc: Bit,
    pub pin: Bit,
}

#[derive(Clone, Copy, Debug)]
pub struct WdtHw {
    pub ctrl: u32,
    pub wde: u8,
    /// WDTOE (ATmega32) or WDCE (328P): opens the four-cycle change window.
    pub wdce: u8,
    /// WDP3 bit, or 0xFF when the part has only WDP2:0.
    pub wdp3: u8,
    /// WDIE/WDIF (interrupt mode, 328P), or 0xFF.
    pub wdie: u8,
    pub wdif: u8,
    pub vector: u8,
    /// MCUCSR/MCUSR and its WDRF bit.
    pub mcusr: u32,
    pub wdrf: u8,
    /// Shortest timeout (WDP = 0) in nanoseconds.
    pub base_ns: u64,
    /// The prescaler and WDE need the timed sequence (328P); on the ATmega32
    /// only clearing WDE does.
    pub safety_prescaler: bool,
    /// After a watchdog reset the watchdog keeps running (328P: WDRF forces WDE).
    pub stays_on: bool,
}

const fn b(reg: u32, bit: u8) -> Bit {
    Bit { reg, bit }
}
const NONE: Bit = Bit { reg: 0, bit: 0 };
const fn irq(vector: u8, enable_reg: u32, flag_reg: u32, bit: u8) -> TimerIrq {
    TimerIrq { vector, enable_reg, flag_reg, bit }
}
const NO_IRQ: TimerIrq = TimerIrq { vector: 0, enable_reg: 0, flag_reg: 0, bit: 0 };
const fn m(kind: Kind, top: Top) -> Option<Mode> {
    Some(Mode { kind, top })
}

const PS_T01: [u32; 8] = [0, 1, 8, 64, 256, 1024, EXT_FALL, EXT_RISE];
const PS_T2: [u32; 8] = [0, 1, 8, 32, 64, 128, 256, 1024];

/// 8-bit timer with WGMn1:0.
static MODES8_2: [Option<Mode>; 4] = [
    m(Kind::Normal, Top::Max),
    m(Kind::Phase, Top::Max),
    m(Kind::Ctc, Top::Ocra),
    m(Kind::Fast, Top::Max),
];
/// 8-bit timer with WGMn2:0.
static MODES8_3: [Option<Mode>; 8] = [
    m(Kind::Normal, Top::Max),
    m(Kind::Phase, Top::Max),
    m(Kind::Ctc, Top::Ocra),
    m(Kind::Fast, Top::Max),
    None,
    m(Kind::Phase, Top::Ocra),
    None,
    m(Kind::Fast, Top::Ocra),
];
/// 16-bit Timer1, WGM13:0.
static MODES16: [Option<Mode>; 16] = [
    m(Kind::Normal, Top::Max),
    m(Kind::Phase, Top::Fixed(0x00FF)),
    m(Kind::Phase, Top::Fixed(0x01FF)),
    m(Kind::Phase, Top::Fixed(0x03FF)),
    m(Kind::Ctc, Top::Ocra),
    m(Kind::Fast, Top::Fixed(0x00FF)),
    m(Kind::Fast, Top::Fixed(0x01FF)),
    m(Kind::Fast, Top::Fixed(0x03FF)),
    m(Kind::PhaseFreq, Top::Icr),
    m(Kind::PhaseFreq, Top::Ocra),
    m(Kind::Phase, Top::Icr),
    m(Kind::Phase, Top::Ocra),
    m(Kind::Ctc, Top::Icr),
    None,
    m(Kind::Fast, Top::Icr),
    m(Kind::Fast, Top::Ocra),
];

// ---- ATmega32 -------------------------------------------------------------
const M32_PB: (u32, u32, u32) = (0x18, 0x17, 0x16);
const M32_PD: (u32, u32, u32) = (0x12, 0x11, 0x10);
const fn pin(p: (u32, u32, u32), bit: u8) -> Pin {
    Pin { port: p.0, ddr: p.1, pin: p.2, bit }
}

static M32: [WaveHw; 3] = [
    // Timer0: TCCR0 = FOC0 WGM00 COM01 COM00 WGM01 CS02:0; OC0 = PB3; T0 = PB0.
    WaveHw {
        bits16: false,
        tcnt_l: 0x32,
        tcnt_h: 0,
        cs_reg: 0x33,
        prescale: PS_T01,
        wgm: [b(0x33, 6), b(0x33, 3), NONE, NONE],
        modes: &MODES8_2,
        ch: [
            Some(Channel { ocr_l: 0x3C, ocr_h: 0, com_reg: 0x33, com_shift: 4, oc: pin(M32_PB, 3), irq: irq(10, 0x39, 0x38, 1) }),
            None,
        ],
        ovf: irq(11, 0x39, 0x38, 0),
        icr_l: 0,
        icr_h: 0,
        capt: NO_IRQ,
        ices: NONE,
        icp: NONE,
        acic: NONE,
        tpin: b(0x16, 0),
    },
    // Timer1: OC1A = PD5, OC1B = PD4, ICP1 = PD6, T1 = PB1.
    WaveHw {
        bits16: true,
        tcnt_l: 0x2C,
        tcnt_h: 0x2D,
        cs_reg: 0x2E,
        prescale: PS_T01,
        wgm: [b(0x2F, 0), b(0x2F, 1), b(0x2E, 3), b(0x2E, 4)],
        modes: &MODES16,
        ch: [
            Some(Channel { ocr_l: 0x2A, ocr_h: 0x2B, com_reg: 0x2F, com_shift: 6, oc: pin(M32_PD, 5), irq: irq(7, 0x39, 0x38, 4) }),
            Some(Channel { ocr_l: 0x28, ocr_h: 0x29, com_reg: 0x2F, com_shift: 4, oc: pin(M32_PD, 4), irq: irq(8, 0x39, 0x38, 3) }),
        ],
        ovf: irq(9, 0x39, 0x38, 2),
        icr_l: 0x26,
        icr_h: 0x27,
        capt: irq(6, 0x39, 0x38, 5),
        ices: b(0x2E, 6),
        icp: b(0x10, 6),
        acic: b(0x08, 2),
        tpin: b(0x16, 1),
    },
    // Timer2: TCCR2 like TCCR0; OC2 = PD7.
    WaveHw {
        bits16: false,
        tcnt_l: 0x24,
        tcnt_h: 0,
        cs_reg: 0x25,
        prescale: PS_T2,
        wgm: [b(0x25, 6), b(0x25, 3), NONE, NONE],
        modes: &MODES8_2,
        ch: [
            Some(Channel { ocr_l: 0x23, ocr_h: 0, com_reg: 0x25, com_shift: 4, oc: pin(M32_PD, 7), irq: irq(4, 0x39, 0x38, 7) }),
            None,
        ],
        ovf: irq(5, 0x39, 0x38, 6),
        icr_l: 0,
        icr_h: 0,
        capt: NO_IRQ,
        ices: NONE,
        icp: NONE,
        acic: NONE,
        tpin: NONE,
    },
];

// ---- ATmega328P -----------------------------------------------------------
const P_B: (u32, u32, u32) = (0x05, 0x04, 0x03);
const P_D: (u32, u32, u32) = (0x0B, 0x0A, 0x09);

static M328P: [WaveHw; 3] = [
    // Timer0: TCCR0A 0x24, TCCR0B 0x25; OC0A = PD6, OC0B = PD5; T0 = PD4.
    WaveHw {
        bits16: false,
        tcnt_l: 0x26,
        tcnt_h: 0,
        cs_reg: 0x25,
        prescale: PS_T01,
        wgm: [b(0x24, 0), b(0x24, 1), b(0x25, 3), NONE],
        modes: &MODES8_3,
        ch: [
            Some(Channel { ocr_l: 0x27, ocr_h: 0, com_reg: 0x24, com_shift: 6, oc: pin(P_D, 6), irq: irq(14, 0x4E, 0x15, 1) }),
            Some(Channel { ocr_l: 0x28, ocr_h: 0, com_reg: 0x24, com_shift: 4, oc: pin(P_D, 5), irq: irq(15, 0x4E, 0x15, 2) }),
        ],
        ovf: irq(16, 0x4E, 0x15, 0),
        icr_l: 0,
        icr_h: 0,
        capt: NO_IRQ,
        ices: NONE,
        icp: NONE,
        acic: NONE,
        tpin: b(0x09, 4),
    },
    // Timer1: TCCR1A 0x60, TCCR1B 0x61; OC1A = PB1, OC1B = PB2, ICP1 = PB0, T1 = PD5.
    WaveHw {
        bits16: true,
        tcnt_l: 0x64,
        tcnt_h: 0x65,
        cs_reg: 0x61,
        prescale: PS_T01,
        wgm: [b(0x60, 0), b(0x60, 1), b(0x61, 3), b(0x61, 4)],
        modes: &MODES16,
        ch: [
            Some(Channel { ocr_l: 0x68, ocr_h: 0x69, com_reg: 0x60, com_shift: 6, oc: pin(P_B, 1), irq: irq(11, 0x4F, 0x16, 1) }),
            Some(Channel { ocr_l: 0x6A, ocr_h: 0x6B, com_reg: 0x60, com_shift: 4, oc: pin(P_B, 2), irq: irq(12, 0x4F, 0x16, 2) }),
        ],
        ovf: irq(13, 0x4F, 0x16, 0),
        icr_l: 0x66,
        icr_h: 0x67,
        capt: irq(10, 0x4F, 0x16, 5),
        ices: b(0x61, 6),
        icp: b(0x03, 0),
        acic: b(0x30, 2),
        tpin: b(0x09, 5),
    },
    // Timer2: TCCR2A 0x90, TCCR2B 0x91; OC2A = PB3, OC2B = PD3.
    WaveHw {
        bits16: false,
        tcnt_l: 0x92,
        tcnt_h: 0,
        cs_reg: 0x91,
        prescale: PS_T2,
        wgm: [b(0x90, 0), b(0x90, 1), b(0x91, 3), NONE],
        modes: &MODES8_3,
        ch: [
            Some(Channel { ocr_l: 0x93, ocr_h: 0, com_reg: 0x90, com_shift: 6, oc: pin(P_B, 3), irq: irq(7, 0x50, 0x17, 1) }),
            Some(Channel { ocr_l: 0x94, ocr_h: 0, com_reg: 0x90, com_shift: 4, oc: pin(P_D, 3), irq: irq(8, 0x50, 0x17, 2) }),
        ],
        ovf: irq(9, 0x50, 0x17, 0),
        icr_l: 0,
        icr_h: 0,
        capt: NO_IRQ,
        ices: NONE,
        icp: NONE,
        acic: NONE,
        tpin: NONE,
    },
];

fn is_m32(device: &str) -> bool {
    matches!(device, "atmega32" | "atmega32a")
}

/// GPIO ports as (PINx, DDRx, PORTx) I/O addresses.
pub fn gpio_ports(device: &str) -> &'static [(u32, u32, u32)] {
    if is_m32(device) {
        &[(0x19, 0x1A, 0x1B), (0x16, 0x17, 0x18), (0x13, 0x14, 0x15), (0x10, 0x11, 0x12)]
    } else if device == "atmega328p" {
        &[(0x03, 0x04, 0x05), (0x06, 0x07, 0x08), (0x09, 0x0A, 0x0B)]
    } else {
        &[]
    }
}

pub fn wave_hw(device: &str) -> &'static [WaveHw] {
    if is_m32(device) {
        &M32
    } else if device == "atmega328p" {
        &M328P
    } else {
        &[]
    }
}

pub fn acomp_hw(device: &str) -> Option<AcompHw> {
    if is_m32(device) {
        // ACSR 0x08, ACME = SFIOR(0x30) bit 3, ADCSRA 0x06, ADMUX 0x07; 1.22 V.
        Some(AcompHw { acsr: 0x08, acme: b(0x30, 3), adcsra: 0x06, admux: 0x07, vector: 18, bandgap: 250 })
    } else if device == "atmega328p" {
        // ACSR 0x30, ACME = ADCSRB(0x5B) bit 6, ADCSRA 0x5A, ADMUX 0x5C; 1.1 V.
        Some(AcompHw { acsr: 0x30, acme: b(0x5B, 6), adcsra: 0x5A, admux: 0x5C, vector: 23, bandgap: 225 })
    } else {
        None
    }
}

/// Analog comparator inputs AIN0 and AIN1, as pins (for documentation and
/// hosts): ATmega32 PB2/PB3, ATmega328P PD6/PD7.
pub fn int2_hw(device: &str) -> Option<Int2Hw> {
    if is_m32(device) {
        // GICR 0x3B bit 5, GIFR 0x3A bit 5, ISC2 = MCUCSR(0x34) bit 6, PB2.
        Some(Int2Hw { vector: 3, enable: b(0x3B, 5), flag: b(0x3A, 5), isc: b(0x34, 6), pin: b(0x16, 2) })
    } else {
        None
    }
}

pub fn wdt_hw(device: &str) -> Option<WdtHw> {
    if is_m32(device) {
        // WDTCR 0x21: WDTOE 4, WDE 3, WDP2:0; 1 MHz oscillator, 16K cycles.
        Some(WdtHw {
            ctrl: 0x21,
            wde: 3,
            wdce: 4,
            wdp3: 0xFF,
            wdie: 0xFF,
            wdif: 0xFF,
            vector: 0,
            mcusr: 0x34,
            wdrf: 3,
            base_ns: 16_384_000,
            safety_prescaler: false,
            stays_on: false,
        })
    } else if device == "atmega328p" {
        // WDTCSR 0x40: WDIF 7, WDIE 6, WDP3 5, WDCE 4, WDE 3; 128 kHz, 2K cycles.
        Some(WdtHw {
            ctrl: 0x40,
            wde: 3,
            wdce: 4,
            wdp3: 5,
            wdie: 6,
            wdif: 7,
            vector: 6,
            mcusr: 0x34,
            wdrf: 3,
            base_ns: 16_000_000,
            safety_prescaler: true,
            stays_on: true,
        })
    } else {
        None
    }
}

/// Run-time state of one modelled timer.
#[derive(Clone, Copy, Debug, Default)]
pub struct WaveState {
    pub acc: u32,
    pub down: bool,
    /// Compare values in use (the double-buffered OCR copies).
    pub ocr: [u16; 2],
    /// Buffered TOP when TOP = OCRnA in a PWM mode.
    pub top_ocra: u16,
    /// Level each OC pin drives when its compare output is connected.
    pub oc: [u8; 2],
    pub icp_prev: u8,
    pub t_prev: u8,
    pub aco_prev: u8,
}

/// Watchdog state.
#[derive(Clone, Copy, Debug, Default)]
pub struct WdtState {
    pub elapsed: u64,
    /// Cycles left in the timed change window.
    pub window: u32,
}

impl AvrVm {
    fn bit_of(&self, bt: Bit) -> u8 {
        if bt.reg == 0 {
            0
        } else {
            (self.io_read_raw(bt.reg) >> bt.bit) & 1
        }
    }

    fn rd16(&self, l: u32, h: u32) -> u16 {
        let hi = if h != 0 { self.io_read_raw(h) as u16 } else { 0 };
        (hi << 8) | self.io_read_raw(l) as u16
    }

    fn wr16(&mut self, l: u32, h: u32, v: u16) {
        self.io_write_raw(l, (v & 0xFF) as u8);
        if h != 0 {
            self.io_write_raw(h, (v >> 8) as u8);
        }
    }

    fn wave_mode(&self, t: &WaveHw) -> Mode {
        let mut w = 0usize;
        for (i, bt) in t.wgm.iter().enumerate() {
            w |= (self.bit_of(*bt) as usize) << i;
        }
        t.modes.get(w).copied().flatten().unwrap_or(Mode { kind: Kind::Normal, top: Top::Max })
    }

    fn wave_top(&self, t: &WaveHw, s: &WaveState, mode: Mode) -> u16 {
        let max = if t.bits16 { 0xFFFF } else { 0xFF };
        match mode.top {
            Top::Max => max,
            Top::Fixed(v) => v,
            Top::Ocra => {
                if matches!(mode.kind, Kind::Normal | Kind::Ctc) {
                    t.ch[0].map(|c| self.rd16(c.ocr_l, c.ocr_h)).unwrap_or(max)
                } else {
                    s.top_ocra
                }
            }
            Top::Icr => self.rd16(t.icr_l, t.icr_h),
        }
    }

    /// Reload the compare values from the OCR registers (the double-buffer
    /// update, or every tick in the unbuffered modes).
    fn wave_load_ocr(&mut self, i: usize) {
        let t = self.wave_hw[i];
        for c in 0..2 {
            if let Some(ch) = t.ch[c] {
                self.wave[i].ocr[c] = self.rd16(ch.ocr_l, ch.ocr_h);
            }
        }
        if let Some(ch) = t.ch[0] {
            self.wave[i].top_ocra = self.rd16(ch.ocr_l, ch.ocr_h);
        }
    }

    /// After a write to DDRx or PORTx: output pins read back their PORT level
    /// on PINx, as on the part (input pins keep the level applied from
    /// outside), and an output compare pin connected to its timer keeps the
    /// timer's level.
    pub(crate) fn gpio_sync(&mut self, io_addr: u32) {
        let Some(&(pin, ddr, port)) = gpio_ports(&self.device)
            .iter()
            .find(|&&(_, d, p)| io_addr == d || io_addr == p)
        else {
            return;
        };
        let dirs = self.io_read_raw(ddr);
        let v = (self.io_read_raw(pin) & !dirs) | (self.io_read_raw(port) & dirs);
        self.io_write_raw(pin, v);
        for i in 0..self.wave_hw.len() {
            for c in 0..self.wave_hw[i].ch.len() {
                if self.wave_hw[i].ch[c].map_or(false, |ch| ch.oc.pin == pin) {
                    self.wave_drive_pin(i, c);
                }
            }
        }
    }

    /// Drive output compare pin `c` of timer `i` to `level`.
    fn wave_set_oc(&mut self, i: usize, c: usize, level: u8) {
        self.wave[i].oc[c] = level;
        self.wave_drive_pin(i, c);
    }

    /// Present the OC level on the pin when the compare output is connected and
    /// the pin is an output: the PIN register reads it and a device watching
    /// the port sees the change.
    fn wave_drive_pin(&mut self, i: usize, c: usize) {
        let t = self.wave_hw[i];
        let Some(ch) = t.ch[c] else { return };
        let com = (self.io_read_raw(ch.com_reg) >> ch.com_shift) & 3;
        if com == 0 || (self.io_read_raw(ch.oc.ddr) >> ch.oc.bit) & 1 == 0 {
            return;
        }
        let mode = self.wave_mode(&t);
        // COM = 1 in a PWM mode: only OCnA toggles, and only with TOP = OCRnA
        // (8-bit timers with WGMn2:0, Timer1 modes 9, 11, 14 and 15).
        if com == 1 && !matches!(mode.kind, Kind::Normal | Kind::Ctc) {
            let toggles = c == 0 && (matches!(mode.top, Top::Ocra) || (t.bits16 && matches!(mode.top, Top::Icr) && mode.kind == Kind::Fast));
            if !toggles {
                return;
            }
        }
        let mask = 1u8 << ch.oc.bit;
        let pinv = self.io_read_raw(ch.oc.pin);
        let newv = if self.wave[i].oc[c] != 0 { pinv | mask } else { pinv & !mask };
        if newv == pinv {
            return;
        }
        self.io_write_raw(ch.oc.pin, newv);
        let port_data = ch.oc.port + 0x20;
        if !self.watch_pins.is_empty() && self.watch_pins.contains(&port_data) {
            let port = self.io_read_raw(ch.oc.port);
            let shown = if self.wave[i].oc[c] != 0 { port | mask } else { port & !mask };
            if let Some(r) = self.responder.as_mut() {
                r.pin_write(port_data, shown);
            }
        }
    }

    /// Compare match on channel `c`: set the flag and apply the compare
    /// output action for the mode.
    fn wave_match(&mut self, i: usize, c: usize, mode: Mode, top: u16) {
        let t = self.wave_hw[i];
        let Some(ch) = t.ch[c] else { return };
        self.io_set_bits(ch.irq.flag_reg, 1 << ch.irq.bit);
        let com = (self.io_read_raw(ch.com_reg) >> ch.com_shift) & 3;
        let cur = self.wave[i].oc[c];
        let down = self.wave[i].down;
        let lvl = match (mode.kind, com) {
            (_, 0) => return,
            (Kind::Normal | Kind::Ctc, 1) => cur ^ 1,
            (Kind::Normal | Kind::Ctc, 2) => 0,
            (Kind::Normal | Kind::Ctc, 3) => 1,
            (Kind::Fast, 1) => cur ^ 1,
            (Kind::Fast, 2) => 0,
            (Kind::Fast, 3) => 1,
            (Kind::Phase | Kind::PhaseFreq, 1) => cur ^ 1,
            // OCR = TOP: constantly high (non-inverting); OCR = BOTTOM: low.
            (Kind::Phase | Kind::PhaseFreq, _) if self.wave[i].ocr[c] == top => (com == 2) as u8,
            (Kind::Phase | Kind::PhaseFreq, _) if self.wave[i].ocr[c] == 0 => (com == 3) as u8,
            (Kind::Phase | Kind::PhaseFreq, 2) => {
                if down {
                    1
                } else {
                    0
                }
            }
            (Kind::Phase | Kind::PhaseFreq, _) => {
                if down {
                    0
                } else {
                    1
                }
            }
            _ => return,
        };
        self.wave_set_oc(i, c, lvl);
    }

    /// One timer clock of timer `i`.
    fn wave_count(&mut self, i: usize) {
        let t = self.wave_hw[i];
        let mode = self.wave_mode(&t);
        let max: u16 = if t.bits16 { 0xFFFF } else { 0xFF };
        if matches!(mode.kind, Kind::Normal | Kind::Ctc) {
            self.wave_load_ocr(i);
        }
        let top = self.wave_top(&t, &self.wave[i], mode);
        let cnt = self.rd16(t.tcnt_l, t.tcnt_h);
        match mode.kind {
            Kind::Normal | Kind::Ctc => {
                let next = if mode.kind == Kind::Ctc && cnt == top {
                    // CTC with TOP = ICR1 sets ICF1 at TOP.
                    if mode.top == Top::Icr {
                        self.io_set_bits(t.capt.flag_reg, 1 << t.capt.bit);
                    }
                    0
                } else {
                    cnt.wrapping_add(1) & max
                };
                self.wr16(t.tcnt_l, t.tcnt_h, next);
                if next == 0 && cnt == max {
                    self.io_set_bits(t.ovf.flag_reg, 1 << t.ovf.bit);
                }
                for c in 0..2 {
                    if t.ch[c].is_some() && next == self.wave[i].ocr[c] {
                        self.wave_match(i, c, mode, top);
                    }
                }
            }
            Kind::Fast => {
                // The compare unit sees the count of this clock; the output it
                // drives changes for the next one. So OCR = BOTTOM gives a
                // one-clock spike and OCR = TOP a constant level.
                for c in 0..2 {
                    if t.ch[c].is_some() && cnt == self.wave[i].ocr[c] {
                        self.wave_match(i, c, mode, top);
                    }
                }
                if cnt >= top {
                    // TOP: overflow, wrap to BOTTOM, update the buffers.
                    self.wr16(t.tcnt_l, t.tcnt_h, 0);
                    self.io_set_bits(t.ovf.flag_reg, 1 << t.ovf.bit);
                    if mode.top == Top::Ocra {
                        if let Some(ch) = t.ch[0] {
                            self.io_set_bits(ch.irq.flag_reg, 1 << ch.irq.bit);
                        }
                    } else if mode.top == Top::Icr {
                        self.io_set_bits(t.capt.flag_reg, 1 << t.capt.bit);
                    }
                    self.wave_load_ocr(i);
                    // BOTTOM: non-inverting outputs set, inverting cleared.
                    for c in 0..2 {
                        if let Some(ch) = t.ch[c] {
                            match (self.io_read_raw(ch.com_reg) >> ch.com_shift) & 3 {
                                2 => self.wave_set_oc(i, c, 1),
                                3 => self.wave_set_oc(i, c, 0),
                                _ => {}
                            }
                        }
                    }
                } else {
                    self.wr16(t.tcnt_l, t.tcnt_h, cnt + 1);
                }
            }
            Kind::Phase | Kind::PhaseFreq => {
                let down = self.wave[i].down;
                let next = if !down {
                    if cnt >= top {
                        self.wave[i].down = true;
                        // TOP: phase correct updates the buffers here.
                        if mode.kind == Kind::Phase {
                            self.wave_load_ocr(i);
                        }
                        if mode.top == Top::Ocra {
                            if let Some(ch) = t.ch[0] {
                                self.io_set_bits(ch.irq.flag_reg, 1 << ch.irq.bit);
                            }
                        } else if mode.top == Top::Icr {
                            self.io_set_bits(t.capt.flag_reg, 1 << t.capt.bit);
                        }
                        cnt.saturating_sub(1)
                    } else {
                        cnt + 1
                    }
                } else if cnt == 0 {
                    self.wave[i].down = false;
                    if mode.kind == Kind::PhaseFreq {
                        self.wave_load_ocr(i);
                    }
                    1.min(top)
                } else {
                    let n = cnt - 1;
                    if n == 0 {
                        self.io_set_bits(t.ovf.flag_reg, 1 << t.ovf.bit);
                    }
                    n
                };
                self.wr16(t.tcnt_l, t.tcnt_h, next);
                for c in 0..2 {
                    if t.ch[c].is_some() && next == self.wave[i].ocr[c] && next != cnt {
                        self.wave_match(i, c, mode, top);
                    }
                }
            }
        }
    }

    /// Advance the modelled timers by `cycles` CPU cycles, count external
    /// clock edges and latch input captures.
    pub(crate) fn tick_wave(&mut self, cycles: u32) {
        for i in 0..self.wave_hw.len() {
            let t = self.wave_hw[i];
            // Input capture from the ICP pin or (ACIC) the comparator output.
            if t.icr_l != 0 {
                let src = if self.bit_of(t.acic) == 1 {
                    self.acomp.map(|a| (self.io_read_raw(a.acsr) >> 5) & 1).unwrap_or(0)
                } else {
                    self.bit_of(t.icp)
                };
                let prev = self.wave[i].icp_prev;
                let rising = self.bit_of(t.ices) == 1;
                if (rising && prev == 0 && src == 1) || (!rising && prev == 1 && src == 0) {
                    let mode = self.wave_mode(&t);
                    if mode.top != Top::Icr {
                        let cnt = self.rd16(t.tcnt_l, t.tcnt_h);
                        self.wr16(t.icr_l, t.icr_h, cnt);
                        self.io_set_bits(t.capt.flag_reg, 1 << t.capt.bit);
                    }
                }
                self.wave[i].icp_prev = src;
            }
            let cs = (self.io_read_raw(t.cs_reg) & 7) as usize;
            let ps = t.prescale[cs];
            if ps == 0 {
                continue;
            }
            if ps == EXT_FALL || ps == EXT_RISE {
                let lvl = self.bit_of(t.tpin);
                let prev = self.wave[i].t_prev;
                self.wave[i].t_prev = lvl;
                if (ps == EXT_RISE && prev == 0 && lvl == 1) || (ps == EXT_FALL && prev == 1 && lvl == 0) {
                    self.wave_count(i);
                }
                continue;
            }
            self.wave[i].acc = self.wave[i].acc.saturating_add(cycles);
            let mut guard = 0u32;
            while self.wave[i].acc >= ps && guard < 200_000 {
                self.wave[i].acc -= ps;
                guard += 1;
                self.wave_count(i);
            }
        }
    }

    /// A write to a timer register. TIFR flags clear when written with one,
    /// and connecting a compare output presents its level on the pin.
    pub(crate) fn wave_io_write(&mut self, io_addr: u32, old: u8, v: u8) {
        for i in 0..self.wave_hw.len() {
            let t = self.wave_hw[i];
            for c in 0..2 {
                if let Some(ch) = t.ch[c] {
                    if io_addr == ch.com_reg || io_addr == ch.oc.ddr {
                        self.wave_drive_pin(i, c);
                    }
                }
            }
            // Writing TCNT resets the PWM direction at BOTTOM.
            if io_addr == t.tcnt_l && v == 0 {
                self.wave[i].down = false;
            }
        }
        // Interrupt flag registers: write one to clear.
        let mut flag_regs: Vec<u32> = Vec::new();
        for t in self.wave_hw.iter() {
            for f in [t.ovf.flag_reg, t.capt.flag_reg] {
                if f != 0 && !flag_regs.contains(&f) {
                    flag_regs.push(f);
                }
            }
            for ch in t.ch.iter().flatten() {
                if !flag_regs.contains(&ch.irq.flag_reg) {
                    flag_regs.push(ch.irq.flag_reg);
                }
            }
        }
        if let Some(x) = self.int2 {
            if !flag_regs.contains(&x.flag.reg) {
                flag_regs.push(x.flag.reg);
            }
        }
        if flag_regs.contains(&io_addr) {
            self.io_write_raw(io_addr, old & !v);
        }
        // ACSR: ACI (bit 4) clears on one; ACO (bit 5) is read-only.
        if let Some(a) = self.acomp {
            if io_addr == a.acsr {
                let keep = (old & 0x20) | (old & 0x10 & !v);
                self.io_write_raw(a.acsr, (v & !0x30) | keep);
            }
        }
        // Watchdog control register: timed sequences.
        if let Some(w) = self.wdt_hw {
            if io_addr == w.ctrl {
                self.wdt_write(w, old, v);
            }
        }
    }

    fn wdt_write(&mut self, w: WdtHw, old: u8, v: u8) {
        let wde = 1u8 << w.wde;
        let wdce = 1u8 << w.wdce;
        let mut nv = v;
        let open = self.wdt.window > 0;
        if w.wdif != 0xFF && v & (1 << w.wdif) != 0 {
            // WDIF clears when written with one.
            nv &= !(1 << w.wdif);
        } else if w.wdif != 0xFF {
            nv = (nv & !(1 << w.wdif)) | (old & (1 << w.wdif));
        }
        if !open {
            // WDE cannot be cleared outside the window (nor WDP changed on
            // the 328P); setting WDCE/WDTOE together with WDE opens it.
            if old & wde != 0 && nv & wde == 0 {
                nv |= wde;
            }
            if w.safety_prescaler {
                let pmask = 0x07 | if w.wdp3 != 0xFF { 1 << w.wdp3 } else { 0 };
                if old & wde != 0 {
                    nv = (nv & !pmask) | (old & pmask);
                }
            }
            if v & wdce != 0 && v & wde != 0 {
                self.wdt.window = 4;
            } else {
                nv &= !wdce;
            }
        } else {
            self.wdt.window = 0;
            nv &= !wdce;
        }
        self.io_write_raw(w.ctrl, nv);
    }

    /// Watchdog timeout in CPU cycles for the current prescaler.
    fn wdt_timeout(&self, w: WdtHw) -> u64 {
        let c = self.io_read_raw(w.ctrl);
        let mut p = (c & 7) as u32;
        if w.wdp3 != 0xFF && c & (1 << w.wdp3) != 0 {
            p |= 8;
        }
        let ns = w.base_ns << p.min(9);
        ns * self.cpu_hz as u64 / 1_000_000_000
    }

    /// Advance the watchdog; on timeout either raise its interrupt (328P
    /// interrupt mode) or reset the part with WDRF set.
    pub(crate) fn tick_wdt(&mut self, cycles: u64) {
        let Some(w) = self.wdt_hw else { return };
        if self.wdt.window > 0 {
            self.wdt.window = self.wdt.window.saturating_sub(cycles as u32);
            if self.wdt.window == 0 {
                self.io_clear_bits(w.ctrl, 1 << w.wdce);
            }
        }
        let c = self.io_read_raw(w.ctrl);
        let wde = c & (1 << w.wde) != 0;
        let wdie = w.wdie != 0xFF && c & (1 << w.wdie) != 0;
        if !wde && !wdie {
            self.wdt.elapsed = 0;
            return;
        }
        self.wdt.elapsed += cycles;
        if self.wdt.elapsed < self.wdt_timeout(w) {
            return;
        }
        self.wdt.elapsed = 0;
        if wdie {
            // Interrupt mode: WDIF, and WDIE clears so the next timeout resets
            // (interrupt and system reset mode) when WDE is also set.
            self.io_set_bits(w.ctrl, 1 << w.wdif);
            if wde {
                self.io_clear_bits(w.ctrl, 1 << w.wdie);
            }
            return;
        }
        self.watchdog_reset(w);
    }

    fn watchdog_reset(&mut self, w: WdtHw) {
        let eeprom = std::mem::take(&mut self.eeprom);
        self.reset();
        self.eeprom = eeprom;
        self.io_set_bits(w.mcusr, 1 << w.wdrf);
        if w.stays_on {
            self.io_write_raw(w.ctrl, 1 << w.wde);
        }
        self.watchdog_resets += 1;
    }

    /// `WDR`: restart the watchdog count.
    pub fn wdt_kick(&mut self) {
        self.wdt.elapsed = 0;
    }

    /// Compare AIN0 (or the bandgap) with AIN1 (or the ADC mux channel),
    /// update ACO, and set ACI on the selected edge.
    pub(crate) fn tick_acomp(&mut self) {
        let Some(a) = self.acomp else { return };
        let acsr = self.io_read_raw(a.acsr);
        if acsr & 0x80 != 0 {
            return; // ACD: comparator off
        }
        let pos = if acsr & 0x40 != 0 { a.bandgap } else { self.ain[0] };
        let adc_on = self.io_read_raw(a.adcsra) & 0x80 != 0;
        let neg = if self.bit_of(a.acme) == 1 && !adc_on {
            let ch = (self.io_read_raw(a.admux) & 0x07) as usize;
            self.adc_inputs[ch]
        } else {
            self.ain[1]
        };
        let aco = (pos > neg) as u8;
        let prev = self.aco_prev;
        self.aco_prev = aco;
        let mut nv = (acsr & !0x20) | (aco << 5);
        let trigger = match acsr & 3 {
            0 => aco != prev,
            2 => prev == 1 && aco == 0,
            3 => prev == 0 && aco == 1,
            _ => false,
        };
        if trigger {
            nv |= 0x10;
        }
        if nv != acsr {
            self.io_write_raw(a.acsr, nv);
        }
    }

    /// INT2 (ATmega32): edge on PB2 selected by ISC2.
    pub(crate) fn tick_int2(&mut self) {
        let Some(x) = self.int2 else { return };
        let cur = self.bit_of(x.pin);
        let prev = self.int2_prev;
        self.int2_prev = cur;
        let rising = self.bit_of(x.isc) == 1;
        if (rising && prev == 0 && cur == 1) || (!rising && prev == 1 && cur == 0) {
            self.io_set_bits(x.flag.reg, 1 << x.flag.bit);
        }
    }

    /// Queue the interrupts of the sources modelled here.
    pub(crate) fn service_wave_interrupts(&mut self) {
        for i in 0..self.wave_hw.len() {
            let t = self.wave_hw[i];
            let mut irqs = vec![t.ovf, t.capt];
            for ch in t.ch.iter().flatten() {
                irqs.push(ch.irq);
            }
            for q in irqs {
                if q.vector != 0
                    && self.io_read_raw(q.enable_reg) & (1 << q.bit) != 0
                    && self.io_read_raw(q.flag_reg) & (1 << q.bit) != 0
                {
                    self.raise_interrupt(q.vector);
                }
            }
        }
        if let Some(a) = self.acomp {
            let acsr = self.io_read_raw(a.acsr);
            if acsr & 0x18 == 0x18 {
                self.raise_interrupt(a.vector);
            }
        }
        if let Some(x) = self.int2 {
            if self.bit_of(x.enable) == 1 && self.bit_of(x.flag) == 1 {
                self.raise_interrupt(x.vector);
            }
        }
        if let Some(w) = self.wdt_hw {
            if w.wdie != 0xFF {
                let c = self.io_read_raw(w.ctrl);
                if c & (1 << w.wdie) != 0 && c & (1 << w.wdif) != 0 {
                    self.raise_interrupt(w.vector);
                }
            }
        }
    }

    /// Entering vector `vec`: clear the flag of the source it serves.
    pub(crate) fn ack_wave_interrupt(&mut self, vec: usize) {
        for i in 0..self.wave_hw.len() {
            let t = self.wave_hw[i];
            let mut irqs = vec![t.ovf, t.capt];
            for ch in t.ch.iter().flatten() {
                irqs.push(ch.irq);
            }
            for q in irqs {
                if q.vector != 0 && q.vector as usize == vec {
                    self.io_clear_bits(q.flag_reg, 1 << q.bit);
                }
            }
        }
        if let Some(a) = self.acomp {
            if a.vector as usize == vec {
                self.io_clear_bits(a.acsr, 0x10);
            }
        }
        if let Some(x) = self.int2 {
            if x.vector as usize == vec {
                self.io_clear_bits(x.flag.reg, 1 << x.flag.bit);
            }
        }
        if let Some(w) = self.wdt_hw {
            if w.wdie != 0xFF && w.vector as usize == vec {
                self.io_clear_bits(w.ctrl, 1 << w.wdif);
            }
        }
    }

    /// Set the analog voltage on comparator input AIN0 (`n = 0`) or AIN1
    /// (`n = 1`), in ADC units (0..1023 for 0..Vref).
    pub fn ain_set(&mut self, n: usize, value: u16) {
        if n < 2 {
            self.ain[n] = value.min(0x3FF);
        }
    }

    /// Level a compare output unit drives (timer `t`, channel `c`), whether
    /// or not it is connected to its pin.
    pub fn oc_level(&self, t: usize, c: usize) -> Option<u8> {
        self.wave.get(t).map(|s| s.oc[c.min(1)])
    }
}

#[cfg(test)]
mod tests {
    use super::super::AvrVm;
    use crate::devices::AvrCoreClass;

    fn vm(device: &str) -> AvrVm {
        let (sram_start, ram_end) = if device == "atmega328p" { (0x100, 0x8FF) } else { (0x60, 0x85F) };
        let mut v = AvrVm::new(device.to_string(), AvrCoreClass::EP, 32768, 2048, 1024, sram_start);
        v.sp = ram_end;
        v.flash.fill(0); // NOP sled: one cycle per step
        v
    }
    fn io(v: &mut AvrVm, a: u32, x: u8) {
        v.write_data(a + 0x20, x);
    }
    fn rd(v: &mut AvrVm, a: u32) -> u8 {
        v.read_data(a + 0x20)
    }
    /// Cycles out of `n` during which bit `bit` of PIN register `pin` is high.
    fn high_count(v: &mut AvrVm, pin: u32, bit: u8, n: u32) -> u32 {
        let mut h = 0;
        for _ in 0..n {
            v.step();
            if (rd(v, pin) >> bit) & 1 == 1 {
                h += 1;
            }
        }
        h
    }

    #[test]
    fn output_pins_read_back_their_port_level() {
        for (dev, pin, ddr, port) in [("atmega32", 0x10, 0x11, 0x12), ("atmega328p", 0x09, 0x0A, 0x0B)] {
            let mut v = vm(dev);
            v.io[pin as usize] = 0x01; // bit 0 driven high from outside (input)
            io(&mut v, ddr, 0x40); // bit 6 output
            io(&mut v, port, 0x40);
            assert_eq!(v.io[pin as usize], 0x41, "{dev}: output high, input kept");
            io(&mut v, port, 0x00);
            assert_eq!(v.io[pin as usize], 0x01, "{dev}: output low");
            io(&mut v, port, 0x40);
            io(&mut v, ddr, 0x00); // back to input: PIN keeps the outside level
            assert_eq!(v.io[pin as usize] & 0x01, 0x01, "{dev}: input untouched");
        }
    }

    #[test]
    fn port_write_keeps_a_connected_oc_pin() {
        let mut v = vm("atmega32");
        io(&mut v, 0x11, 1 << 7); // DDRD: OC2 output
        io(&mut v, 0x23, 0xFF); // OCR2 = TOP: constantly high
        io(&mut v, 0x25, 0x69); // fast PWM, COM21, CS20
        high_count(&mut v, 0x10, 7, 256);
        io(&mut v, 0x12, 0x00); // PORTD write while OC2 drives PD7
        assert_eq!(high_count(&mut v, 0x10, 7, 256), 256);
    }

    #[test]
    fn m32_timer1_fast_pwm_8bit_duty() {
        let mut v = vm("atmega32");
        io(&mut v, 0x11, 1 << 5); // DDRD: OC1A output
        io(&mut v, 0x2A, 63); // OCR1A
        io(&mut v, 0x2B, 0);
        io(&mut v, 0x2F, 0x81); // COM1A1, WGM10
        io(&mut v, 0x2E, 0x09); // WGM12, CS10
        high_count(&mut v, 0x10, 5, 256); // settle one period
        assert_eq!(high_count(&mut v, 0x10, 5, 256 * 4), 64 * 4);
        // Inverting.
        io(&mut v, 0x2F, 0xC1);
        high_count(&mut v, 0x10, 5, 256);
        assert_eq!(high_count(&mut v, 0x10, 5, 256 * 4), 192 * 4);
    }

    #[test]
    fn m32_fast_pwm_ocr_is_double_buffered_and_top_is_constant() {
        let mut v = vm("atmega32");
        io(&mut v, 0x11, 1 << 7); // DDRD: OC2 output
        io(&mut v, 0x23, 0xFF); // OCR2 = TOP: constantly high
        io(&mut v, 0x25, 0x69); // WGM20 WGM21 COM21 CS20 (fast PWM)
        high_count(&mut v, 0x10, 7, 256);
        assert_eq!(high_count(&mut v, 0x10, 7, 512), 512);
        io(&mut v, 0x23, 0); // OCR2 = BOTTOM: a one-clock spike per period
        high_count(&mut v, 0x10, 7, 256);
        assert_eq!(high_count(&mut v, 0x10, 7, 512), 2);
    }

    #[test]
    fn m32_timer2_phase_correct_duty_and_prescaler() {
        let mut v = vm("atmega32");
        io(&mut v, 0x11, 1 << 7);
        io(&mut v, 0x23, 51); // OCR2
        io(&mut v, 0x25, 0x63); // WGM20 COM21, CS21|CS20 = clk/32 (Timer2 table)
        let period = 510 * 32;
        high_count(&mut v, 0x10, 7, period);
        let h = high_count(&mut v, 0x10, 7, period * 2);
        assert_eq!(h, 2 * 2 * 51 * 32);
    }

    #[test]
    fn m32_timer0_ctc_toggles_oc0() {
        let mut v = vm("atmega32");
        io(&mut v, 0x17, 1 << 3); // DDRB: OC0 (PB3)
        io(&mut v, 0x3C, 9); // OCR0
        io(&mut v, 0x33, 0x19); // WGM01, COM00 (toggle), CS00
        let mut edges = 0;
        let mut prev = 0;
        for _ in 0..200 {
            v.step();
            let b = (rd(&mut v, 0x16) >> 3) & 1;
            if b != prev {
                edges += 1;
            }
            prev = b;
        }
        assert_eq!(edges, 20);
        assert!(rd(&mut v, 0x38) & 0x02 != 0, "OCF0");
        io(&mut v, 0x38, 0x02); // write one to clear
        assert_eq!(rd(&mut v, 0x38) & 0x02, 0);
    }

    #[test]
    fn m32_oc_pin_needs_ddr() {
        let mut v = vm("atmega32");
        io(&mut v, 0x2A, 10);
        io(&mut v, 0x2F, 0x81);
        io(&mut v, 0x2E, 0x09);
        assert_eq!(high_count(&mut v, 0x10, 5, 1024), 0);
    }

    #[test]
    fn m32_input_capture_latches_tcnt1_on_the_selected_edge() {
        let mut v = vm("atmega32");
        io(&mut v, 0x2E, 0x41); // ICES1 rising, CS10
        io(&mut v, 0x10, 0x00); // PD6 low
        for _ in 0..100 {
            v.step();
        }
        io(&mut v, 0x10, 0x40); // rising edge on ICP1
        v.step();
        let icr = rd(&mut v, 0x26) as u16 | (rd(&mut v, 0x27) as u16) << 8;
        let tcnt = rd(&mut v, 0x2C) as u16 | (rd(&mut v, 0x2D) as u16) << 8;
        assert!(icr > 90 && icr <= tcnt, "icr {} tcnt {}", icr, tcnt);
        assert!(rd(&mut v, 0x38) & 0x20 != 0, "ICF1");
        // A falling edge does not capture with ICES1 = 1.
        io(&mut v, 0x38, 0x20);
        io(&mut v, 0x10, 0x00);
        v.step();
        assert_eq!(rd(&mut v, 0x38) & 0x20, 0);
    }

    #[test]
    fn m32_timer1_counts_t1_edges() {
        let mut v = vm("atmega32");
        io(&mut v, 0x2E, 0x07); // external clock on T1, rising edge
        for _ in 0..5 {
            io(&mut v, 0x16, 0x00);
            v.step();
            io(&mut v, 0x16, 0x02);
            v.step();
        }
        assert_eq!(rd(&mut v, 0x2C), 5);
        io(&mut v, 0x2E, 0x06); // falling edge
        io(&mut v, 0x16, 0x00);
        v.step();
        assert_eq!(rd(&mut v, 0x2C), 6);
    }

    #[test]
    fn m32_analog_comparator() {
        let mut v = vm("atmega32");
        v.ain_set(0, 600);
        v.ain_set(1, 400);
        v.step();
        assert!(rd(&mut v, 0x08) & 0x20 != 0, "ACO with AIN0 > AIN1");
        io(&mut v, 0x08, 0x03); // ACIS = rising
        io(&mut v, 0x08, 0x13); // clear ACI
        v.ain_set(0, 300);
        v.step();
        assert_eq!(rd(&mut v, 0x08) & 0x30, 0, "falling: no ACI");
        v.ain_set(0, 700);
        v.step();
        assert_eq!(rd(&mut v, 0x08) & 0x30, 0x30, "rising: ACO and ACI");
        io(&mut v, 0x08, 0x13); // ACI clears on one
        assert_eq!(rd(&mut v, 0x08) & 0x10, 0);
        // ACME with the ADC off: AIN1 is replaced by ADC channel 2.
        v.adc_set(2, 900);
        io(&mut v, 0x07, 2);
        io(&mut v, 0x30, 0x08);
        v.step();
        assert_eq!(rd(&mut v, 0x08) & 0x20, 0);
        // Bandgap (ACBG) against AIN1 = 400 after clearing ACME.
        io(&mut v, 0x30, 0x00);
        io(&mut v, 0x08, 0x40);
        v.step();
        assert_eq!(rd(&mut v, 0x08) & 0x20, 0, "1.22 V < AIN1");
    }

    #[test]
    fn m32_int2_edge() {
        let mut v = vm("atmega32");
        io(&mut v, 0x34, 0x40); // ISC2: rising
        io(&mut v, 0x16, 0x00);
        v.step();
        io(&mut v, 0x16, 0x04);
        v.step();
        assert!(rd(&mut v, 0x3A) & 0x20 != 0, "INTF2");
        io(&mut v, 0x3A, 0x20);
        assert_eq!(rd(&mut v, 0x3A) & 0x20, 0);
    }

    #[test]
    fn m32_watchdog_resets_unless_kicked() {
        let mut v = vm("atmega32");
        io(&mut v, 0x21, 0x08); // WDE, 16.3 ms
        let timeout = 16_384u64 * 8; // CPU cycles at 8 MHz
        for _ in 0..timeout - 10 {
            v.step();
        }
        assert_eq!(v.watchdog_resets, 0);
        v.wdt_kick();
        for _ in 0..timeout - 10 {
            v.step();
        }
        assert_eq!(v.watchdog_resets, 0);
        for _ in 0..20 {
            v.step();
        }
        assert_eq!(v.watchdog_resets, 1);
        assert!(rd(&mut v, 0x34) & 0x08 != 0, "WDRF");
        assert_eq!(rd(&mut v, 0x21) & 0x08, 0, "the ATmega32 restarts with the watchdog off");
    }

    #[test]
    fn m32_watchdog_needs_the_timed_sequence_to_stop() {
        let mut v = vm("atmega32");
        io(&mut v, 0x21, 0x08);
        io(&mut v, 0x21, 0x00); // ignored
        assert!(rd(&mut v, 0x21) & 0x08 != 0);
        io(&mut v, 0x21, 0x18); // WDTOE | WDE
        io(&mut v, 0x21, 0x00);
        assert_eq!(rd(&mut v, 0x21) & 0x18, 0);
        for _ in 0..200_000 {
            v.step();
        }
        assert_eq!(v.watchdog_resets, 0);
    }

    #[test]
    fn m328p_timer0_fast_pwm_on_oc0a() {
        let mut v = vm("atmega328p");
        io(&mut v, 0x0A, 1 << 6); // DDRD: OC0A (PD6)
        io(&mut v, 0x27, 127); // OCR0A
        io(&mut v, 0x24, 0x83); // COM0A1, WGM01 WGM00
        io(&mut v, 0x25, 0x01); // CS00
        high_count(&mut v, 0x09, 6, 256);
        assert_eq!(high_count(&mut v, 0x09, 6, 1024), 512);
    }

    #[test]
    fn m328p_watchdog_interrupt_mode_and_reset() {
        let mut v = vm("atmega328p");
        io(&mut v, 0x40, 0x48); // WDIE | WDE: interrupt, then reset
        for _ in 0..16_000 * 8 + 10 {
            v.step();
        }
        assert!(rd(&mut v, 0x40) & 0x80 != 0, "WDIF");
        assert_eq!(rd(&mut v, 0x40) & 0x40, 0, "WDIE cleared");
        for _ in 0..16_000 * 8 + 10 {
            v.step();
        }
        assert_eq!(v.watchdog_resets, 1);
        assert!(rd(&mut v, 0x40) & 0x08 != 0, "WDRF keeps the 328P watchdog on");
    }
}
