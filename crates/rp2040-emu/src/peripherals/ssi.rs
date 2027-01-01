//! The SSI, which talks to the flash chip (RP2040 datasheet §4.10), for
//! commands: reading through XIP goes past it. A byte is over at once.

use std::collections::VecDeque;

use picoem_common::flash::Flash;

pub const SSIENR: u32 = 0x08;
pub const TXFLR: u32 = 0x20;
pub const RXFLR: u32 = 0x24;
pub const SR: u32 = 0x28;
/// DR0 to DR35 are one FIFO.
pub const DR0: u32 = 0x60;
pub const DR_END: u32 = 0xF0;

/// The TX FIFO is not full, and is empty. Never busy.
const TFNF: u32 = 1 << 1;
const TFE: u32 = 1 << 2;
const RFNE: u32 = 1 << 3;
const DEPTH: usize = 16;

/// What `GPIO_QSPI_SS_CTRL.OUTOVER` makes of the flash's select line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Select {
    /// The SSI holds it low while it has something to send.
    #[default]
    Auto,
    Low,
    High,
}

pub struct Ssi {
    flash: Flash,
    select: Select,
    received: VecDeque<u8>,
}

impl Default for Ssi {
    fn default() -> Self {
        // Boot2 has allowed the chip all four lines.
        let mut flash = Flash::default();
        flash.status2 = 2;
        Self {
            flash,
            select: Select::Auto,
            received: VecDeque::new(),
        }
    }
}

impl Ssi {
    /// What one of its own registers says, and `None` for the others.
    /// `true` beside it when the flash has other contents now.
    pub fn read(&mut self, offset: u32, now: u64, hz: u32, flash: &mut [u8]) -> (Option<u32>, bool) {
        let value = match offset {
            SR => TFNF | TFE | if self.received.is_empty() { 0 } else { RFNE },
            TXFLR => 0,
            RXFLR => self.received.len() as u32,
            DR0..DR_END => self.received.pop_front().unwrap_or(0).into(),
            _ => return (None, false),
        };
        // Who looks has sent all that belongs together.
        (Some(value), self.select == Select::Auto && self.flash.end(now, hz, flash))
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, flash: &[u8]) {
        match offset {
            SSIENR if value & 1 == 0 => self.received.clear(),
            DR0..DR_END => {
                let back = if self.select == Select::High || flash.is_empty() {
                    0xFF
                } else {
                    self.flash.transfer(Some(value as u8), false, now, flash)
                };
                if self.received.len() < DEPTH {
                    self.received.push_back(back);
                }
            }
            _ => {}
        }
    }

    /// The select line, from the register of its pin. True if the flash has
    /// other contents now.
    pub fn select(&mut self, ctrl: u32, now: u64, hz: u32, flash: &mut [u8]) -> bool {
        let select = match ctrl >> 8 & 3 {
            2 => Select::Low,
            3 => Select::High,
            _ => Select::Auto,
        };
        let changes = select != std::mem::replace(&mut self.select, select);
        changes && self.flash.end(now, hz, flash)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HZ: u32 = 1_000_000;

    fn command(ssi: &mut Ssi, now: u64, bytes: &[u8], flash: &mut [u8]) -> Vec<u8> {
        ssi.select(2 << 8, now, HZ, flash);
        let said = bytes.iter().map(|byte| {
            ssi.write(DR0, (*byte).into(), now, flash);
            assert_ne!(ssi.read(SR, now, HZ, flash).0.unwrap() & RFNE, 0);
            ssi.read(DR0, now, HZ, flash).0.unwrap() as u8
        });
        let said = said.collect();
        ssi.select(3 << 8, now, HZ, flash);
        said
    }

    #[test]
    fn the_flash_answers_and_keeps_what_is_written() {
        let (mut ssi, mut flash) = (Ssi::default(), vec![0xAA; 2 << 20]);
        assert_eq!(command(&mut ssi, 0, &[0x9F, 0, 0, 0], &mut flash)[1..], [0xEF, 0x40, 21]);
        let number = command(&mut ssi, 0, &[0x4B, 0, 0, 0, 0, 0, 0], &mut flash);
        assert_eq!(number[5..], [0xD0, 0xD1]);
        command(&mut ssi, 0, &[0x06], &mut flash);
        command(&mut ssi, 0, &[0x20, 0, 0x10, 0], &mut flash);
        assert_eq!((flash[0xFFF], flash[0x1000], flash[0x2000]), (0xAA, 0xFF, 0xAA));
        assert_eq!(command(&mut ssi, 10, &[0x05, 0], &mut flash)[1] & 1, 1);
        command(&mut ssi, 50_000, &[0x06], &mut flash);
        command(&mut ssi, 50_000, &[0x02, 0, 0x10, 0, 1, 2], &mut flash);
        assert_eq!(flash[0x1000..0x1003], [1, 2, 0xFF]);
    }

    #[test]
    fn without_a_hand_on_the_select_line_a_look_ends_the_command() {
        let (mut ssi, mut flash) = (Ssi::default(), vec![0; 2 << 20]);
        for _ in 0..2 {
            // As boot2 asks whether four lines are allowed.
            ssi.write(DR0, 0x35, 0, &flash);
            ssi.write(DR0, 0x35, 0, &flash);
            assert_eq!(ssi.read(SR, 0, HZ, &mut flash).0, Some(TFNF | TFE | RFNE));
            ssi.read(DR0, 0, HZ, &mut flash);
            assert_eq!(ssi.read(DR0, 0, HZ, &mut flash).0, Some(2));
        }
    }
}
