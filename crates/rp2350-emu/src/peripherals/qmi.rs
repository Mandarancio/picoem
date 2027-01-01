//! RP2350 QMI (datasheet §12.14): the registers, direct serial mode, address
//! translation, and the command side of the chips on the two chip selects.
//!
//! The chips' contents live on the bus (`Bus::memory` for CS0, `Bus::psram`
//! for CS1), where memory-mapped reads take them from. Here is what a chip
//! does with a command: its ID, its status, erasing and programming, which
//! take the time that a W25Q's data sheet gives as typical.
//!
//! # Simplifications
//!
//! - A direct transfer is over at once: BUSY reads 0. An erase or a page
//!   program does take its time, seen in the chip's status register.
//! - Which read command the memory-mapped side uses is not checked against
//!   the chip's mode.
//! - No SFDP: a chip that has none answers with FFh.

use picoem_common::flash::Flash;
use std::collections::VecDeque;

pub const QMI_BASE: u32 = 0x400d_0000;

const DIRECT_CSR: u32 = 0x00;
const DIRECT_TX: u32 = 0x04;
const DIRECT_RX: u32 = 0x08;
pub const M0_TIMING: u32 = 0x0C;
pub const M0_RFMT: u32 = 0x10;
const M0_RCMD: u32 = 0x14;
pub(crate) const M0_WFMT: u32 = 0x18;
const M0_WCMD: u32 = 0x1c;
pub const M1_TIMING: u32 = 0x20;
pub const M1_RFMT: u32 = 0x24;
const M1_RCMD: u32 = 0x28;
pub const M1_WFMT: u32 = 0x2c;
const M1_WCMD: u32 = 0x30;
const ATRANS0: u32 = 0x34;
const ATRANS7: u32 = 0x50;
const WORDS: usize = 28;

const CSR_EN: u32 = 1 << 0;
const CSR_ASSERT_CS0N: u32 = 1 << 2;
const CSR_AUTO_CS0N: u32 = 1 << 6;
const CSR_TXFULL: u32 = 1 << 10;
const CSR_TXEMPTY: u32 = 1 << 11;
const CSR_TXLEVEL_LSB: u32 = 12;
const CSR_RXEMPTY: u32 = 1 << 16;
const CSR_RXFULL: u32 = 1 << 17;
const CSR_RXLEVEL_LSB: u32 = 18;
/// EN, ASSERT_CSxN, AUTO_CSxN, CLKDIV, RXDELAY
const CSR_WRITABLE: u32 = 0xFFC0_00CD;

const TX_DWIDTH: u32 = 1 << 18;
const TX_OE: u32 = 1 << 19;
const TX_NOPUSH: u32 = 1 << 20;
const FIFO_DEPTH: usize = 4;

pub(crate) fn clock_divider(timing: u32) -> u32 {
    match timing & 0xff {
        0 => 256,
        divider => divider,
    }
}

pub(crate) fn page_break_bytes(timing: u32) -> u32 {
    [0, 256, 1024, 4096][(timing >> 28 & 3) as usize]
}

/// What a write to QMI leaves for the bus to do.
#[derive(Default, Debug, PartialEq, Eq)]
pub struct Effects {
    /// The memory behind 0x10000000..0x1FFFFFFF is another: decoded
    /// instructions from there are stale.
    pub contents: bool,
    /// A window's clock or transfer format changed.
    pub timing: bool,
}

pub struct Qmi {
    regs: [u32; WORDS],
    /// What waits for direct mode: the boot ROM writes a command first and
    /// then sets EN and the chip select.
    tx: VecDeque<u32>,
    rx: VecDeque<u16>,
    flash: Flash,
    psram: Psram,
    /// The chip selects that are low, of direct mode.
    selected: [bool; 2],
}

impl Default for Qmi {
    fn default() -> Self {
        let mut regs = [0; WORDS];
        regs[0] = 0x0180_0000;
        for m in [M0_TIMING, M1_TIMING] {
            let m = m as usize / 4;
            regs[m..m + 5].copy_from_slice(&[0x4000_0004, 0x1000, 0xA003, 0x1000, 0xA002]);
        }
        // Each window of 4 MB at its own place
        for (i, r) in regs[ATRANS0 as usize / 4..=ATRANS7 as usize / 4]
            .iter_mut()
            .enumerate()
        {
            *r = 0x0400_0000 | (i as u32 % 4) << 10;
        }
        Self {
            regs,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            flash: Flash::default(),
            psram: Psram::default(),
            selected: [false; 2],
        }
    }
}

impl Qmi {
    pub(crate) fn reset_controller(&mut self, now: u64) {
        // A warm MCU reset does not power-cycle the external chips.
        let mut flash = std::mem::take(&mut self.flash);
        flash.busy_until = flash.busy_until.saturating_sub(now);
        flash.bytes.clear();
        flash.count = 0;
        let psram = Psram {
            quad: self.psram.quad,
            ..Psram::default()
        };
        *self = Self {
            flash,
            psram,
            ..Self::default()
        };
    }

    /// Read the current register values without popping a FIFO.
    pub fn regs(&self) -> [u32; WORDS] {
        self.regs
    }

    /// Direct mode: a memory-mapped access is a bus error. (On silicon the
    /// cache may still serve it, which no program can count on.)
    #[inline]
    pub fn is_direct(&self) -> bool {
        self.regs[0] & CSR_EN != 0
    }

    pub(crate) fn cs1_asserted(&self) -> bool {
        self.selected[1]
    }

    pub(crate) fn cs1_quad_read(&self) -> bool {
        let format = self.regs[M1_RFMT as usize / 4];
        let addr_width = format >> 2 & 3;
        let data_width = format >> 8 & 3;
        addr_width == 2 && data_width == 2
    }

    pub(crate) fn end_psram_command(&mut self) {
        self.psram.end();
    }

    /// The flash is erasing or programming: it does not answer a read.
    pub fn flash_busy(&self, now: u64) -> bool {
        self.flash.busy(now)
    }

    /// The offset in the chip of `offset` in its 16 MB window, or `None`
    /// outside of ATRANS's SIZE: a bus error.
    #[inline]
    pub fn translate(&self, offset: u32, is_cs1: bool) -> Option<u32> {
        let r = self.regs[ATRANS0 as usize / 4 + (offset as usize >> 22 & 3) + 4 * is_cs1 as usize];
        let at = offset & 0x3F_FFFF;
        (at >> 12 < (r >> 16 & 0x7FF)).then(|| ((r & 0xFFF) << 12).wrapping_add(at) & 0xFF_FFFF)
    }

    pub fn read32(&mut self, offset: u32) -> u32 {
        match offset {
            DIRECT_CSR => {
                let csr = self.regs[0];
                // Nothing on the way, so an automatic chip select is high
                for cs in 0..2 {
                    if csr & CSR_AUTO_CS0N << cs != 0 && csr & CSR_ASSERT_CS0N << cs == 0 {
                        self.selected[cs] = false;
                    }
                }
                let n = self.rx.len();
                let waiting = self.tx.len();
                csr | (waiting as u32) << CSR_TXLEVEL_LSB
                    | if waiting == 0 { CSR_TXEMPTY } else { 0 }
                    | if waiting >= FIFO_DEPTH { CSR_TXFULL } else { 0 }
                    | (n.min(FIFO_DEPTH) as u32) << CSR_RXLEVEL_LSB
                    | if n == 0 { CSR_RXEMPTY } else { 0 }
                    | if n >= FIFO_DEPTH { CSR_RXFULL } else { 0 }
                    // Who does not read what comes back stops the clock
                    | if n >= 2 * FIFO_DEPTH { CSR_TXFULL } else { 0 }
            }
            DIRECT_TX => 0,
            DIRECT_RX => self.rx.pop_front().unwrap_or(0) as u32,
            _ => self.regs.get(offset as usize / 4).copied().unwrap_or(0),
        }
    }

    /// `now` in cycles of `hz`; `flash` and `psram` are the chips' contents,
    /// empty if there is no such chip.
    #[allow(clippy::too_many_arguments)]
    pub fn write32(
        &mut self,
        offset: u32,
        value: u32,
        alias: u32,
        now: u64,
        hz: u32,
        flash: &mut [u8],
        psram: &mut [u8],
    ) -> Effects {
        let mut effects = Effects::default();
        match offset {
            DIRECT_CSR => {
                let old = self.regs[0];
                let mut csr = old;
                super::apply_alias_rmw(&mut csr, value, alias);
                self.regs[0] = csr & CSR_WRITABLE;
                effects.contents = csr & !old & CSR_EN != 0;
                if csr & CSR_EN == 0 {
                    self.rx.clear();
                }
                for cs in 0..2 {
                    let low = csr & CSR_EN != 0
                        && (csr & CSR_ASSERT_CS0N << cs != 0
                            || csr & CSR_AUTO_CS0N << cs != 0 && self.selected[cs]);
                    self.selected[cs] = low;
                    if !low {
                        effects.contents |= self.deselect(cs, now, hz, flash);
                    }
                }
                while self.is_direct()
                    && let Some(value) = self.tx.pop_front()
                {
                    effects.contents |= self.transfer(value, now, hz, flash, psram);
                }
            }
            DIRECT_TX if self.is_direct() && self.rx.len() < 2 * FIFO_DEPTH => {
                effects.contents = self.transfer(value, now, hz, flash, psram);
            }
            DIRECT_TX if !self.is_direct() && self.tx.len() < FIFO_DEPTH => {
                self.tx.push_back(value)
            }
            DIRECT_TX | DIRECT_RX => {}
            _ => {
                if let Some(r) = self.regs.get_mut(offset as usize / 4) {
                    super::apply_alias_rmw(r, value, alias);
                    match offset {
                        M0_TIMING | M1_TIMING => {
                            *r &= 0xf3ff_f7ff;
                            effects.timing = true;
                        }
                        M0_RFMT | M0_WFMT | M1_RFMT | M1_WFMT => {
                            *r &= 0x1007_d3ff;
                            effects.timing = true;
                        }
                        M0_RCMD | M0_WCMD | M1_RCMD | M1_WCMD => *r &= 0xffff,
                        _ => {}
                    }
                    effects.contents = (ATRANS0..=ATRANS7).contains(&offset);
                }
            }
        }
        effects
    }

    /// An entry of the TX FIFO goes out. True if the flash's contents are
    /// others now.
    fn transfer(
        &mut self,
        value: u32,
        now: u64,
        hz: u32,
        flash: &mut [u8],
        psram: &mut [u8],
    ) -> bool {
        let mut contents = false;
        for cs in 0..2 {
            if self.regs[0] & CSR_AUTO_CS0N << cs != 0 && !self.selected[cs] {
                contents |= self.deselect(cs, now, hz, flash);
                self.selected[cs] = true;
            }
        }
        let quad = value >> 16 & 3 == 2;
        let drives = !quad || value & TX_OE != 0;
        let mut back = 0;
        for i in 0..if value & TX_DWIDTH != 0 { 2 } else { 1 } {
            let out = drives.then_some((value >> (8 * i)) as u8);
            let mut r = 0xFF;
            if self.selected[0] && !flash.is_empty() {
                r &= self.flash.transfer(out, quad, now, flash);
            }
            if self.selected[1] {
                if !psram.is_empty() {
                    r &= self.psram.transfer(out, quad, psram.len());
                } else if !self.selected[0] && !quad {
                    // SD1 has a pull-down when no chip drives a serial response.
                    r = 0;
                }
            }
            back |= (r as u16) << (8 * i);
        }
        if value & TX_NOPUSH == 0 {
            self.rx.push_back(back);
        }
        contents
    }

    /// The chip select goes high: the command is given.
    fn deselect(&mut self, cs: usize, now: u64, hz: u32, flash: &mut [u8]) -> bool {
        if cs == 0 {
            self.flash.end(now, hz, flash)
        } else {
            self.psram.end();
            false
        }
    }

    #[cfg(test)]
    fn command(&mut self, now: u64, bytes: &[u8], back: usize, flash: &mut [u8]) -> Vec<u8> {
        const HZ: u32 = 1_000_000;
        self.write32(
            DIRECT_CSR,
            CSR_EN | CSR_ASSERT_CS0N,
            0,
            now,
            HZ,
            flash,
            &mut [],
        );
        for b in bytes {
            self.write32(DIRECT_TX, *b as u32 | TX_NOPUSH, 0, now, HZ, flash, &mut []);
        }
        let r = (0..back)
            .map(|_| {
                self.write32(DIRECT_TX, 0, 0, now, HZ, flash, &mut []);
                self.read32(DIRECT_RX) as u8
            })
            .collect();
        self.write32(DIRECT_CSR, 0, 0, now, HZ, flash, &mut []);
        r
    }
}

/// A PSRAM as AP Memory's APS6404L.
#[derive(Default)]
struct Psram {
    command: Option<u8>,
    count: usize,
    /// All four lines, commands too: after 35h
    quad: bool,
    reset_enabled: bool,
}

impl Psram {
    fn transfer(&mut self, out: Option<u8>, quad: bool, size: usize) -> u8 {
        let n = self.count;
        self.count += 1;
        if n == 0 {
            // On the wrong lines a command is not understood
            self.command = out.filter(|_| quad == self.quad);
        }
        // MF ID, "known good die", and an EID whose upper bits are the size
        let id = [
            0x0D,
            0x5D,
            if size >= 8 << 20 {
                0x46
            } else if size >= 4 << 20 {
                0x26
            } else {
                0x06
            },
        ];
        match self.command {
            Some(0x9F) if n >= 4 && !self.quad => id.get(n - 4).copied().unwrap_or(0x51),
            _ => 0xFF,
        }
    }

    fn end(&mut self) {
        if self.count == 0 {
            return;
        }
        let command = self.command.take();
        self.count = 0;
        match command {
            Some(0x35) => self.quad = true,
            Some(0xF5) => self.quad = false,
            Some(0x99) if self.reset_enabled => self.quad = false,
            _ => {}
        }
        self.reset_enabled = command == Some(0x66);
    }
}

#[cfg(test)]
mod tests {
    use picoem_common::flash::{WEL, WIP};
    use super::*;

    #[test]
    fn each_window_is_at_its_own_place_until_told_otherwise() {
        let mut q = Qmi::default();
        assert_eq!(q.translate(0x12_3456, false), Some(0x12_3456));
        assert_eq!(q.translate(0xC1_2345, true), Some(0xC1_2345));
        // window 1 at 8 MB, 64 KB of it
        let e = q.write32(ATRANS0 + 4, 16 << 16 | 0x800, 0, 0, 1, &mut [], &mut []);
        assert!(e.contents);
        assert_eq!(q.translate(0x40_1234, false), Some(0x80_1234));
        assert_eq!(q.translate(0x41_0000, false), None);
        assert_eq!(q.translate(0x40_1234, true), Some(0x40_1234));
    }

    #[test]
    fn the_flash_says_what_it_is() {
        let mut q = Qmi::default();
        let mut f = vec![0xFF; 4 << 20];
        assert_eq!(q.command(0, &[0x9F], 3, &mut f), [0xEF, 0x40, 22]);
    }

    #[test]
    fn erased_and_programmed_with_leave_and_in_its_time() {
        let mut q = Qmi::default();
        let mut f = vec![0x00; 1 << 20];
        q.command(0, &[0x20, 0, 0x10, 0], 0, &mut f);
        assert_eq!(f[0x1000], 0, "not without 06h");
        q.command(0, &[0x06], 0, &mut f);
        assert_eq!(q.command(0, &[0x05], 1, &mut f), [WEL]);
        q.command(0, &[0x20, 0, 0x10, 0], 0, &mut f);
        assert!(f[0x1000..0x2000].iter().all(|b| *b == 0xFF));
        assert_eq!((f[0xFFF], f[0x2000]), (0, 0));
        assert_eq!(q.command(44_999, &[0x05], 1, &mut f), [WIP]);
        assert_eq!(q.command(45_000, &[0x05], 1, &mut f), [0]);
        // a page goes round at its end, and only clears bits
        q.command(45_000, &[0x06], 0, &mut f);
        q.command(45_000, &[0x02, 0, 0x10, 0xFE, 1, 2, 3], 0, &mut f);
        assert_eq!(
            (f[0x10FE], f[0x10FF], f[0x1000], f[0x1100]),
            (1, 2, 3, 0xFF)
        );
        assert_eq!(q.command(50_000, &[0x03, 0, 0x10, 0xFE], 2, &mut f), [1, 2]);
    }

    /// As the boot ROM's flash_put_get() does it: the command is in the FIFO
    /// before EN and the chip select are set, with one write.
    #[test]
    fn a_command_waits_for_direct_mode() {
        let mut q = Qmi::default();
        let mut f = vec![0xFF; 1 << 20];
        q.write32(DIRECT_TX, 0x9F | TX_NOPUSH, 0, 0, 1, &mut f, &mut []);
        assert_eq!(
            q.read32(DIRECT_CSR) & (CSR_TXEMPTY | 7 << CSR_TXLEVEL_LSB),
            1 << CSR_TXLEVEL_LSB
        );
        let on = CSR_EN | CSR_ASSERT_CS0N;
        q.write32(DIRECT_CSR, on, 1, 0, 1, &mut f, &mut []);
        assert_eq!(q.read32(DIRECT_CSR) & CSR_TXEMPTY, CSR_TXEMPTY);
        q.write32(DIRECT_TX, 0, 0, 0, 1, &mut f, &mut []);
        assert_eq!(q.read32(DIRECT_RX), 0xEF);
        q.write32(DIRECT_CSR, on, 1, 0, 1, &mut f, &mut []);
        assert!(!q.is_direct());
    }

    #[test]
    fn a_psram_on_four_lines_does_not_know_the_id_command() {
        let mut q = Qmi::default();
        let mut p = vec![0; 8 << 20];
        let mut go = |q: &mut Qmi, bytes: &[u32], back: usize| -> Vec<u8> {
            q.write32(
                DIRECT_CSR,
                CSR_EN | CSR_ASSERT_CS0N << 1,
                0,
                0,
                1,
                &mut [],
                &mut p,
            );
            for b in bytes {
                q.write32(DIRECT_TX, *b | TX_NOPUSH, 0, 0, 1, &mut [], &mut p);
            }
            let r = (0..back)
                .map(|_| {
                    q.write32(DIRECT_TX, 0, 0, 0, 1, &mut [], &mut p);
                    q.read32(DIRECT_RX) as u8
                })
                .collect();
            q.write32(DIRECT_CSR, 0, 0, 0, 1, &mut [], &mut p);
            r
        };
        assert_eq!(go(&mut q, &[0x9F, 0, 0, 0], 3), [0x0D, 0x5D, 0x46]);
        go(&mut q, &[0x35], 0);
        assert_eq!(go(&mut q, &[0x9F, 0, 0, 0], 2), [0xFF, 0xFF]);
        go(&mut q, &[0xF5 | 2 << 16 | TX_OE], 0);
        assert_eq!(go(&mut q, &[0x9F, 0, 0, 0], 2), [0x0D, 0x5D]);
    }
}
