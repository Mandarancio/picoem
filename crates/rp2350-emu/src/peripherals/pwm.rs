//! RP2350 PWM peripheral (datasheet §12.5).
//!
//! Phase 2 of the RP2350 peripheral coverage plan (HLD V5 §6 row 2).
//! Single instance at `0x400A_8000`. Reset-gated on RESETS bit 16.
//!
//! **Address note**: V5 §6 Phase 2 table quotes `0x4005_0000` (the
//! RP2040 PWM base). That address is in fact RP2350 PLL_SYS per
//! datasheet §2.3 Table 6 and the pico-sdk-pico2 `addressmap.h`. The
//! correct RP2350 PWM base is `0x400A_8000`; we use that here to avoid
//! aliasing with PLL_SYS. Documented in the Phase 2 implementation
//! journal for Arthur to reconcile with the HLD.
//!
//! Both PWM interrupt outputs have independent masks for all 12 slices.
//!
//! Register map grows linearly: 12 slices × 5 registers = 60 words
//! (0x00..0xEC), then the global `EN/INTR/INTE/INTF/INTS` block starts
//! at `0xF0` (matching pico-sdk `hardware/regs/pwm.h` for RP2350).
//!
//! # Register map (offsets relative to `PWM_BASE`)
//!
//! | Offset | Name       | Access | Notes                              |
//! |--------|------------|--------|------------------------------------|
//! | `0x00+` | `CHn_CSR..TOP` | R/W | Per-slice 5-word bank (stride 0x14) |
//! | `0xF0` | `EN`       | R/W    | The CSR.EN of all 12 slices         |
//! | `0xF4` | `INTR`     | W1C    | Per-slice wrap latch (12 bits)      |
//! | `0xF8` | `INTE0`    | R/W    | Interrupt enable for output 0 |
//! | `0xFC` | `INTF0`    | R/W    | Interrupt force for output 0  |
//! | `0x100`| `INTS0`    | R      | Status for output 0           |
//! | `0x104`| `INTE1`    | R/W    | Interrupt enable for output 1 |
//! | `0x108`| `INTF1`    | R/W    | Interrupt force for output 1  |
//! | `0x10C`| `INTS1`    | R      | Status for output 1           |
//!
//! # Counter cadence
//!
//! Each enabled slice uses its `CH_DIV` 8.4 fixed-point divider
//! (INT[11:4]:FRAC[3:0]) to convert `clk_sys` ticks into counter
//! advances. The O(1) closed-form fractional accumulator avoids
//! per-cycle iteration. At the reset value DIV=0x0010 (1.0), advance
//! equals cycles — identical to the Phase 2 simplification.

use picoem_common::{PwmWave, clocks::ClockTree};

use crate::irq::{IRQ_PWM_IRQ_WRAP_0, IRQ_PWM_IRQ_WRAP_1};

use super::{IrqMask, apply_alias_rmw};

/// PWM base (RP2350 datasheet §12.5 / §2.3 Table 6 / pico-sdk-pico2
/// `addressmap.h`). Note that this is **not** `0x4005_0000` (that is
/// RP2350 PLL_SYS); the HLD V5 §6 Phase 2 row's "0x4005_0000" appears
/// to be copied from the RP2040 map and is corrected here.
pub const PWM_BASE: u32 = 0x400A_8000;

/// Number of PWM slices on RP2350.
pub const PWM_SLICE_COUNT: usize = 12;

/// Offset stride between consecutive slice register banks.
pub const SLICE_STRIDE: u32 = 0x14;

/// Boundary of the slice-bank range. Offsets >= this hit the global
/// register block (EN/INTR/INTE0/..).
const SLICE_BLOCK_END: u32 = (PWM_SLICE_COUNT as u32) * SLICE_STRIDE;

// Per-slice register offsets (within a slice's 0x14-byte bank).
const SLICE_CSR: u32 = 0x00;
const SLICE_DIV: u32 = 0x04;
const SLICE_CTR: u32 = 0x08;
const SLICE_CC: u32 = 0x0C;
const SLICE_TOP: u32 = 0x10;

// Global register offsets (post-slice-bank).
pub const EN: u32 = 0xF0;
pub const INTR: u32 = 0xF4;
pub const INTE0: u32 = 0xF8;
pub const INTF0: u32 = 0xFC;
pub const INTS0: u32 = 0x100;
pub const INTE1: u32 = 0x104;
pub const INTF1: u32 = 0x108;
pub const INTS1: u32 = 0x10C;

// --- CSR bits --------------------------------------------------------

pub const CSR_EN: u32 = 1 << 0;
pub const CSR_PH_CORRECT: u32 = 1 << 1;
pub const CSR_A_INV: u32 = 1 << 2;
pub const CSR_B_INV: u32 = 1 << 3;
const CSR_DIVMODE_SHIFT: u32 = 4;
const CSR_DIVMODE_MASK: u32 = 0x3 << CSR_DIVMODE_SHIFT;
pub const CSR_PH_RETARD: u32 = 1 << 6;
pub const CSR_PH_ADVANCE: u32 = 1 << 7;

const CSR_WRITE_MASK: u32 = CSR_EN
    | CSR_PH_CORRECT
    | CSR_A_INV
    | CSR_B_INV
    | CSR_DIVMODE_MASK
    | CSR_PH_RETARD
    | CSR_PH_ADVANCE;

/// `TOP` reset value (datasheet §12.5.2.4): full 16-bit counter range.
pub const TOP_RESET: u32 = 0xFFFF;

/// `CH_DIV` reset value (8.4 fixed-point (INT[11:4]:FRAC[3:0]) 1.0).
pub const DIV_RESET: u32 = 0x0010;

/// Mask covering all 12 slice bits.
const SLICE_MASK: u16 = 0x0FFF;

#[derive(Clone, Copy)]
pub struct PwmSlice {
    pub csr: u32,
    pub div: u32,
    pub ctr: u16,
    pub cc: u32,
    pub top: u16,
    /// Fractional accumulator for the 8.4 fixed-point divider.
    pub frac_accum: u16,
    /// CC as the outputs have it: a new one counts from the next wrap.
    level: u32,
    /// On the way down, with `PH_CORRECT`.
    down: bool,
}

impl PwmSlice {
    pub const fn new() -> Self {
        Self {
            csr: 0,
            div: DIV_RESET,
            ctr: 0,
            cc: 0,
            top: TOP_RESET as u16,
            frac_accum: 0,
            level: 0,
            down: false,
        }
    }

    /// `DIV` in sixteenths. An integer part of 0 stands for 256.
    fn divisor(&self) -> u32 {
        let div = self.div & 0x0FFF;
        if div >> 4 == 0 { div | 0x1000 } else { div }
    }

    /// Counts on by `steps` and tells how often the counter came to 0. With
    /// `PH_CORRECT` it goes up to TOP and down again.
    fn count(&mut self, steps: u32) -> u64 {
        let counts = u64::from(self.top) + 1;
        if self.csr & CSR_PH_CORRECT == 0 {
            // CTR above a TOP that was lowered: as if it wrapped at once
            let to = u64::from(self.ctr) + u64::from(steps);
            self.ctr = (to % counts) as u16;
            self.down = false;
            return to / counts;
        }
        let ctr = u64::from(self.ctr).min(counts - 1);
        let from = if self.down { 2 * counts - 1 - ctr } else { ctr };
        let to = from + u64::from(steps);
        let at = to % (2 * counts);
        self.down = at >= counts;
        self.ctr = if self.down { 2 * counts - 1 - at } else { at } as u16;
        to / (2 * counts)
    }
}

impl Default for PwmSlice {
    fn default() -> Self {
        Self::new()
    }
}

pub struct PwmRegs {
    slices: [PwmSlice; PWM_SLICE_COUNT],
    intr: u16,
    irq: [IrqMask; 2],
    nvic: [u32; 2],
    /// Wraps of each slice that the DMA has not seen yet: its DREQs 32..=43.
    wraps: [u8; PWM_SLICE_COUNT],
    /// The levels of each period, for a host that listens.
    heard: [Option<Vec<[u16; 2]>>; PWM_SLICE_COUNT],
}

impl PwmRegs {
    pub fn new(nvic_irq_wrap0: u32, nvic_irq_wrap1: u32) -> Self {
        Self {
            slices: [PwmSlice::new(); PWM_SLICE_COUNT],
            intr: 0,
            irq: [IrqMask::default(); 2],
            nvic: [nvic_irq_wrap0, nvic_irq_wrap1],
            wraps: [0; PWM_SLICE_COUNT],
            heard: [const { None }; PWM_SLICE_COUNT],
        }
    }

    /// From now on the levels of `slice` are kept for [`Self::take_heard`].
    pub(crate) fn listen(&mut self, slice: usize) {
        self.heard[slice].get_or_insert_default();
    }

    /// CC's two halves in each period of `slice` that has begun since the last
    /// call.
    pub(crate) fn take_heard(&mut self, slice: usize) -> Vec<[u16; 2]> {
        self.heard[slice]
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    /// The counts of a period of `slice`, and how many periods a second has.
    pub(crate) fn period(&self, slice: usize, sys_hz: u32) -> (u32, f64) {
        let PwmSlice { top, div, .. } = self.slices[slice];
        let counts = top as u32 + 1;
        (counts, sys_hz as f64 * 16.0 / (div.max(1) * counts) as f64)
    }

    /// What the slices put on their outputs, for the pins with the function
    /// PWM: a level and whether it is driven, one bit for each of the outputs
    /// 0A, 0B, 1A, ... Output B is an input when it gates the counter.
    pub(crate) fn outputs(&self) -> (u32, u32) {
        let (mut level, mut driven) = (0, 0);
        for (i, slice) in self.slices.iter().enumerate() {
            let on = |cc: u32, inverted: u32| {
                u32::from((u32::from(slice.ctr) < cc) != (slice.csr & inverted != 0))
            };
            let a = on(slice.level & 0xFFFF, CSR_A_INV);
            let b = on(slice.level >> 16, CSR_B_INV);
            level |= (a | b << 1) << (2 * i);
            driven |= (1 | u32::from(slice.csr & CSR_DIVMODE_MASK == 0) << 1) << (2 * i);
        }
        (level, driven)
    }

    /// [`Self::outputs`] on the pins that have them.
    pub(crate) fn pins(&self) -> super::io_bank0::Pins {
        let spread = |bits: u32| {
            let (low, high) = (u64::from(bits & 0xFFFF), u64::from(bits >> 16 & 0xFF));
            low | low << 16 | high << 32 | high << 40
        };
        let (level, driven) = self.outputs();
        super::io_bank0::Pins {
            value: spread(level),
            mask: spread(driven),
        }
    }

    /// The clocks until the first of the outputs may change, or a counter
    /// wraps.
    pub(crate) fn next_edge(&self) -> u64 {
        let running = self.slices.iter().filter(|s| s.csr & CSR_EN != 0);
        running
            .map(|slice| {
                let counts = u64::from(slice.top) + 1;
                let (at, end) = match slice.csr & CSR_PH_CORRECT != 0 {
                    true if slice.down => (2 * counts - 1 - u64::from(slice.ctr), 2 * counts),
                    true => (slice.ctr.into(), 2 * counts),
                    false => (slice.ctr.into(), counts),
                };
                let levels = [slice.level & 0xFFFF, slice.level >> 16].map(u64::from);
                let steps = levels
                    .into_iter()
                    .flat_map(|level| [level, end.saturating_sub(level)])
                    .filter(|to| *to > at)
                    .fold(end.saturating_sub(at).max(1), |to_go, to| {
                        to_go.min(to - at)
                    });
                (steps * u64::from(slice.divisor()) - u64::from(slice.frac_accum)).div_ceil(16)
            })
            .min()
            .unwrap_or(u64::MAX)
    }

    /// The part of the time that output `2 * slice + (0 for A, 1 for B)` is
    /// high, and its periods in a second. None: the slice stands still.
    pub(crate) fn wave(&self, output: usize, sys_hz: u32) -> Option<PwmWave> {
        let slice = &self.slices[output / 2];
        if slice.csr & CSR_EN == 0 {
            return None;
        }
        let counts = f64::from(slice.top) + 1.0;
        let cc = f64::from(slice.level >> (16 * (output % 2)) & 0xFFFF);
        let high = (cc / counts).min(1.0);
        let inverted = slice.csr & [CSR_A_INV, CSR_B_INV][output % 2] != 0;
        let turns = if slice.csr & CSR_PH_CORRECT != 0 {
            2.0
        } else {
            1.0
        };
        let hz = f64::from(sys_hz) * 16.0 / (f64::from(slice.divisor()) * counts * turns);
        let duty = if inverted { 1.0 - high } else { high };
        Some(PwmWave { duty, hz })
    }

    /// How often each slice has wrapped since the last call.
    pub(crate) fn take_wraps(&mut self) -> [u8; PWM_SLICE_COUNT] {
        std::mem::take(&mut self.wraps)
    }

    /// The CSR.EN bits of all slices: `EN` is another way to them.
    fn enabled(&self) -> u16 {
        (0..PWM_SLICE_COUNT).fold(0, |en, i| en | ((self.slices[i].csr & CSR_EN) as u16) << i)
    }

    pub fn reset(&mut self) {
        let [i0, i1] = self.nvic;
        let heard = std::mem::take(&mut self.heard);
        *self = Self {
            heard,
            ..Self::new(i0, i1)
        };
    }

    pub fn is_idle(&self) -> bool {
        self.enabled() == 0 && self.intr == 0 && self.irq.iter().all(|mask| mask.force == 0)
    }

    fn decode_slice_offset(offset: u32) -> Option<(usize, u32)> {
        if offset >= SLICE_BLOCK_END {
            return None;
        }
        let slice = (offset / SLICE_STRIDE) as usize;
        let inner = offset % SLICE_STRIDE;
        Some((slice, inner))
    }

    fn route_irq(&self, irqs: &mut u64) {
        for (mask, line) in self.irq.iter().zip(self.nvic) {
            if mask.status(u32::from(self.intr)) != 0 {
                *irqs |= 1u64 << line;
            }
        }
    }

    fn latch_wrap(&mut self, slice: usize) {
        self.intr |= 1u16 << slice;
    }

    // --- Register reads ------------------------------------------------

    pub fn read32(&mut self, offset: u32) -> u32 {
        if let Some((slice, inner)) = Self::decode_slice_offset(offset) {
            return match inner {
                SLICE_CSR => self.slices[slice].csr,
                SLICE_DIV => self.slices[slice].div,
                SLICE_CTR => self.slices[slice].ctr as u32,
                SLICE_CC => self.slices[slice].cc,
                SLICE_TOP => self.slices[slice].top as u32,
                _ => 0,
            };
        }
        match offset {
            EN => self.enabled() as u32,
            INTR => self.intr as u32,
            INTE0 => self.irq[0].enable,
            INTF0 => self.irq[0].force,
            INTS0 => self.irq[0].status(self.intr.into()),
            INTE1 => self.irq[1].enable,
            INTF1 => self.irq[1].force,
            INTS1 => self.irq[1].status(self.intr.into()),
            _ => 0,
        }
    }

    pub fn write32(&mut self, offset: u32, value: u32, alias: u32, irqs: &mut u64) {
        if let Some((slice, inner)) = Self::decode_slice_offset(offset) {
            match inner {
                SLICE_CSR => {
                    let mut stored = self.slices[slice].csr;
                    apply_alias_rmw(&mut stored, value, alias);
                    self.slices[slice].csr = stored & CSR_WRITE_MASK;
                    // PH_ADVANCE / PH_RETARD auto-clear after the pulse.
                    self.slices[slice].csr &= !(CSR_PH_ADVANCE | CSR_PH_RETARD);
                }
                SLICE_DIV => {
                    let mut stored = self.slices[slice].div;
                    apply_alias_rmw(&mut stored, value, alias);
                    self.slices[slice].div = stored & 0x0FFF;
                    // Reset the fractional accumulator: its residue was
                    // valid under the old divisor and would be out-of-range
                    // (or produce a phantom advance) under the new one.
                    self.slices[slice].frac_accum = 0;
                }
                SLICE_CTR => {
                    let mut stored = self.slices[slice].ctr as u32;
                    apply_alias_rmw(&mut stored, value, alias);
                    self.slices[slice].ctr = stored as u16;
                    self.slices[slice].down = false;
                }
                SLICE_CC => {
                    let mut stored = self.slices[slice].cc;
                    apply_alias_rmw(&mut stored, value, alias);
                    self.slices[slice].cc = stored;
                    if self.slices[slice].csr & CSR_EN == 0 {
                        self.slices[slice].level = stored;
                    }
                }
                SLICE_TOP => {
                    let mut stored = self.slices[slice].top as u32;
                    apply_alias_rmw(&mut stored, value, alias);
                    self.slices[slice].top = stored as u16;
                }
                _ => {}
            }
            return;
        }
        match offset {
            EN => {
                let mut stored = self.enabled() as u32;
                apply_alias_rmw(&mut stored, value, alias);
                for (i, slice) in self.slices.iter_mut().enumerate() {
                    slice.csr = slice.csr & !CSR_EN | stored >> i & CSR_EN;
                }
                self.route_irq(irqs);
            }
            INTR => {
                let mut stored = self.intr as u32;
                apply_alias_rmw(&mut stored, value, alias);
                let clr = stored as u16 & SLICE_MASK;
                self.intr &= !clr;
                self.route_irq(irqs);
            }
            INTE0 | INTE1 => {
                self.irq[usize::from(offset == INTE1)].write_enable(
                    value,
                    alias,
                    SLICE_MASK.into(),
                );
                self.route_irq(irqs);
            }
            INTF0 | INTF1 => {
                self.irq[usize::from(offset == INTF1)].write_force(value, alias, SLICE_MASK.into());
                self.route_irq(irqs);
            }
            INTS0 | INTS1 => {} // read-only
            _ => {}
        }
    }

    /// Advance the PWM peripheral by `cycles` `clk_sys` ticks.
    ///
    /// Each enabled slice uses its `CH_DIV` 8.4 fixed-point divider to
    /// convert sys_clk ticks into counter advances via an O(1)
    /// closed-form fractional accumulator.
    pub fn tick(&mut self, cycles: u32, _clock_tree: &ClockTree, irqs: &mut u64) {
        if cycles == 0 {
            self.route_irq(irqs);
            return;
        }
        for slice_idx in 0..PWM_SLICE_COUNT {
            let slice = &mut self.slices[slice_idx];
            if slice.csr & CSR_EN == 0 {
                continue;
            }

            // O(1) fractional accumulator: DIV is 8.4 fixed-point
            // (INT[11:4]:FRAC[3:0]) = INT*16+FRAC in raw form. The
            // counter advances once per `divisor` sys_clk ticks, so
            // multiply cycles by 16 to convert to the same unit.
            let divisor = slice.divisor();
            // `cycles * 16` stays within u32: step_quantum ≤ 1024 cycles,
            // so max product is 16384, well below u32::MAX.
            let total = slice.frac_accum as u32 + cycles * 16;
            let advance = total / divisor;
            slice.frac_accum = (total % divisor) as u16;

            if advance == 0 {
                continue;
            }

            let wraps = slice.count(advance);
            if wraps != 0 {
                slice.level = slice.cc;
                self.wraps[slice_idx] = self.wraps[slice_idx].saturating_add(wraps.min(255) as u8);
                self.latch_wrap(slice_idx);
                // CC is latched when the counter wraps
                if let Some(heard) = &mut self.heard[slice_idx] {
                    let cc = self.slices[slice_idx].cc;
                    let level = [cc as u16, (cc >> 16) as u16];
                    heard.extend(std::iter::repeat_n(level, wraps as usize));
                }
            }
        }
        self.route_irq(irqs);
    }
}

impl Default for PwmRegs {
    fn default() -> Self {
        Self::new(IRQ_PWM_IRQ_WRAP_0, IRQ_PWM_IRQ_WRAP_1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_tree() -> ClockTree {
        ClockTree {
            sys_clk_hz: 150_000_000,
            ref_clk_hz: 12_000_000,
            peri_clk_hz: 150_000_000,
        }
    }

    fn new_pwm() -> PwmRegs {
        PwmRegs::new(IRQ_PWM_IRQ_WRAP_0, IRQ_PWM_IRQ_WRAP_1)
    }

    #[test]
    fn a_listener_hears_the_level_of_every_period() {
        let mut pwm = new_pwm();
        let mut nvic = 0;
        pwm.listen(5);
        let slice = 5 * 0x14;
        pwm.write32(slice + 0x10, 99, 0, &mut nvic); // TOP
        pwm.write32(slice + 0x04, 2 << 4, 0, &mut nvic); // DIV
        pwm.write32(slice + 0x0C, 30 << 16 | 20, 0, &mut nvic); // CC
        assert_eq!(pwm.period(5, 20_000_000), (100, 100_000.0));
        pwm.write32(slice, 1, 0, &mut nvic); // CSR: EN
        pwm.tick(200 * 3, &default_tree(), &mut nvic);
        pwm.write32(slice + 0x0C, 31 << 16 | 21, 0, &mut nvic);
        pwm.tick(200, &default_tree(), &mut nvic);
        let heard = pwm.take_heard(5);
        assert_eq!(heard[..3], [[20, 30]; 3]);
        assert_eq!(heard[3..], [[21, 31]]);
        assert!(pwm.take_heard(5).is_empty());
        assert!(pwm.take_heard(4).is_empty(), "nobody listens there");
        // One who listens does so over a reset too
        pwm.reset();
        pwm.write32(slice + 0x10, 99, 0, &mut nvic);
        pwm.write32(slice, 1, 0, &mut nvic);
        pwm.tick(100, &default_tree(), &mut nvic);
        assert_eq!(pwm.take_heard(5), [[0, 0]]);
    }

    #[test]
    fn twelve_slices_at_reset() {
        let p = new_pwm();
        assert_eq!(p.slices.len(), 12);
        for s in &p.slices {
            assert_eq!(s.top, 0xFFFF);
            assert_eq!(s.div, DIV_RESET);
        }
    }

    #[test]
    fn is_idle_at_reset() {
        let p = new_pwm();
        assert!(p.is_idle());
    }

    #[test]
    fn slice_bank_decodes_across_twelve_slices() {
        for slice in 0..PWM_SLICE_COUNT {
            let base = slice as u32 * SLICE_STRIDE;
            assert_eq!(
                PwmRegs::decode_slice_offset(base + SLICE_TOP),
                Some((slice, SLICE_TOP))
            );
        }
        // 0xF0 is the EN register — above the slice block.
        assert_eq!(PwmRegs::decode_slice_offset(EN), None);
        assert_eq!(PwmRegs::decode_slice_offset(INTR), None);
    }

    #[test]
    fn en_roundtrip_masks_12_bits() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(EN, 0xFFFF, 0, &mut irqs);
        // Only 12 slice bits — high nibble of the 16-bit mask must clear.
        assert_eq!(p.read32(EN) & 0xFFFF, 0x0FFF);
    }

    #[test]
    fn enabled_slice_ctr_advances_one_per_sys_clk() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 100, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(50, &default_tree(), &mut irqs);
        assert_eq!(p.slices[0].ctr, 50);
    }

    #[test]
    fn wrap_at_top_latches_intr_bit() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 100, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(101, &default_tree(), &mut irqs);
        assert_eq!(p.intr & 0x1, 0x1);
        assert_eq!(p.slices[0].ctr, 0);
    }

    #[test]
    fn inte0_gates_wrap0_nvic_fire() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 50, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.write32(INTE0, 1, 0, &mut irqs);
        p.tick(51, &default_tree(), &mut irqs);
        assert_ne!(irqs & (1u64 << IRQ_PWM_IRQ_WRAP_0), 0);
        assert_eq!(irqs & (1u64 << IRQ_PWM_IRQ_WRAP_1), 0);
    }

    #[test]
    fn both_outputs_can_select_the_same_upper_slice() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        let base = 8 * SLICE_STRIDE;
        p.write32(base + SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(base + SLICE_TOP, 50, 0, &mut irqs);
        p.write32(EN, 1u32 << 8, 0, &mut irqs);
        p.write32(INTE0, 1 << 8, 0, &mut irqs);
        p.write32(INTE1, 1 << 8, 0, &mut irqs);
        p.tick(51, &default_tree(), &mut irqs);
        assert_ne!(p.intr & (1u16 << 8), 0);
        assert_ne!(irqs & (1u64 << IRQ_PWM_IRQ_WRAP_1), 0);
        assert_ne!(irqs & (1u64 << IRQ_PWM_IRQ_WRAP_0), 0);
    }

    #[test]
    fn slice_enable_mask_controls_advance() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 100, 0, &mut irqs);
        // Global mask clear → counter frozen.
        p.write32(EN, 0, 0, &mut irqs);
        p.tick(500, &default_tree(), &mut irqs);
        assert_eq!(p.slices[0].ctr, 0);
    }

    #[test]
    fn intr_is_w1c() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 10, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(11, &default_tree(), &mut irqs);
        assert_eq!(p.intr & 1, 1);
        p.write32(INTR, 1, 0, &mut irqs);
        assert_eq!(p.intr & 1, 0);
    }

    #[test]
    fn multiple_slices_wrap_independently() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_TOP, 10, 0, &mut irqs);
        p.write32(SLICE_STRIDE + SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(SLICE_STRIDE + SLICE_TOP, 20, 0, &mut irqs);
        p.write32(EN, 0b0000_0011, 0, &mut irqs);
        p.tick(21, &default_tree(), &mut irqs);
        assert_eq!(p.intr & 0b11, 0b11);
    }

    #[test]
    fn en_bitset_alias() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(EN, 0x03, 0, &mut irqs);
        p.write32(EN, 0x0C, 2, &mut irqs);
        assert_eq!(p.read32(EN), 0x0F);
    }

    // DIV=0 (raw divisor 0): counter must stay frozen and no panic.
    #[test]
    fn div_zero_counter_stops() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 0xFFFF, 0, &mut irqs);
        p.write32(SLICE_DIV, 0x0000, 0, &mut irqs); // raw divisor 0
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(100, &default_tree(), &mut irqs);
        assert_eq!(p.slices[0].ctr, 0, "DIV=0: counter must not advance");
    }

    // Fractional divisor: DIV=0x0033 (raw=51, i.e. 3.1875 in 8.4 units).
    // After 64 sys_clks: (0 + 64*16) / 51 = 1024/51 = 20 advances,
    // residue = 1024 % 51 = 4.
    #[test]
    fn fractional_div_non_integer_divisor_rounds_correctly() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 0xFFFF, 0, &mut irqs);
        p.write32(SLICE_DIV, 0x0033, 0, &mut irqs); // INT=3, FRAC=3, raw=51
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(64, &default_tree(), &mut irqs);
        assert_eq!(
            p.slices[0].ctr, 20,
            "DIV=0x33: 64 clks / 3.1875 = 20 advances"
        );
        assert_eq!(p.slices[0].frac_accum, 4, "residue 1024 % 51 = 4");
    }

    // Mid-run CH_DIV reprogram: stale frac_accum from old divisor must not
    // corrupt the first tick under the new divisor.
    // DIV=0x0033 (raw=51), tick 49 cycles → accum=19 (784%51), ctr=15.
    // Reprogram to DIV=0x0010 (raw=16 = 1.0): accum must clear to 0.
    // One tick: (0+16)/16 = 1. Stale (19+16)/16 = 2 — detects the bug.
    #[test]
    fn fractional_div_reprogram_resets_accumulator() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 0xFFFF, 0, &mut irqs);
        p.write32(SLICE_DIV, 0x0033, 0, &mut irqs); // raw=51
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        // 49 cycles: total=784, advance=15, accum=19 (784%51).
        p.tick(49, &default_tree(), &mut irqs);
        assert_eq!(p.slices[0].ctr, 15);
        assert_eq!(p.slices[0].frac_accum, 19);
        // Reprogram to DIV=0x0010 (raw=16, i.e. 1.0). Must reset accum to 0.
        p.write32(SLICE_DIV, 0x0010, 0, &mut irqs);
        assert_eq!(p.slices[0].frac_accum, 0, "reprogram must clear frac_accum");
        // One tick: (0+16)/16 = 1; stale (19+16)/16 = 2 → detects the bug.
        p.tick(1, &default_tree(), &mut irqs);
        assert_eq!(
            p.slices[0].ctr, 16,
            "one tick at divisor 1.0 must advance by 1"
        );
    }

    // Silicon oracle scenario S_PWM_FRACTIONAL_DIV: TOP=0xFFFF, DIV=0x0020
    // (INT=2, FRAC=0 → divisor 2.0), EN=1, global EN slice 0 set.
    // After 200 sys_clks the counter must advance by 100 (200 / 2.0).
    // Regression: Phase 3.2 had advance = INT * cycles instead of cycles / INT,
    // causing CTR = 400 instead of 100 for this setup.
    #[test]
    fn fractional_div_integer_2_advances_at_half_rate() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 0xFFFF, 0, &mut irqs);
        p.write32(SLICE_DIV, 0x0020, 0, &mut irqs); // INT=2, FRAC=0
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        p.tick(200, &default_tree(), &mut irqs);
        assert_eq!(
            p.slices[0].ctr, 100,
            "divisor 2.0: CTR should be 200/2 = 100"
        );
    }

    // Per-cycle dispatch companion to the bulk-tick test above. Pinned for
    // Residual A.2.3 (`pwm_fractional_div` silicon scenario): the silicon
    // oracle runs with `step_quantum=1`, calling `tick(1, ...)` once per
    // sysclk. The closed-form fractional accumulator must produce the same
    // CTR under per-cycle dispatch as under bulk dispatch — without this
    // test, a future change that broke the per-cycle path while keeping
    // bulk correct (e.g. forgetting to handle `cycles=1` specially) would
    // not regress any existing test.
    #[test]
    fn fractional_div_integer_2_per_cycle_dispatch_matches_bulk() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 0xFFFF, 0, &mut irqs);
        p.write32(SLICE_DIV, 0x0020, 0, &mut irqs);
        p.write32(SLICE_CSR, CSR_EN, 0, &mut irqs);
        p.write32(EN, 1, 0, &mut irqs);
        for _ in 0..152 {
            p.tick(1, &default_tree(), &mut irqs);
        }
        assert_eq!(
            p.slices[0].ctr, 76,
            "per-cycle dispatch: 152 sysclks / divisor 2.0 = 76 advances"
        );
        assert_eq!(p.slices[0].frac_accum, 0);
    }

    #[test]
    fn wraps_are_counted_until_they_are_taken() {
        let mut p = new_pwm();
        let mut irqs = 0u64;
        p.write32(SLICE_TOP, 9, 0, &mut irqs);
        p.write32(3 * SLICE_STRIDE + SLICE_TOP, 99, 0, &mut irqs);
        p.write32(EN, 0b1001, 0, &mut irqs);
        p.tick(250, &default_tree(), &mut irqs);
        p.tick(50, &default_tree(), &mut irqs);
        assert_eq!(p.take_wraps(), [30, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(p.take_wraps(), [0; PWM_SLICE_COUNT]);
    }

    /// What an oscilloscope would see at 0A and 0B, clock by clock.
    fn scope(pwm: &mut PwmRegs, clocks: usize) -> (Vec<bool>, Vec<bool>) {
        let mut irqs = 0;
        (0..clocks)
            .map(|_| {
                let level = pwm.outputs().0;
                pwm.tick(1, &default_tree(), &mut irqs);
                (level & 1 != 0, level & 2 != 0)
            })
            .unzip()
    }

    #[test]
    fn the_outputs_follow_the_counter() {
        let mut pwm = new_pwm();
        let mut irqs = 0;
        pwm.write32(SLICE_TOP, 9, 0, &mut irqs);
        pwm.write32(SLICE_CC, 7 << 16 | 3, 0, &mut irqs);
        pwm.write32(SLICE_CSR, CSR_EN | CSR_B_INV, 0, &mut irqs);
        let (a, b) = scope(&mut pwm, 10);
        assert_eq!(a, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map(|n| n < 3));
        assert_eq!(b, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map(|n| n >= 7));
        // A new level waits for the wrap.
        pwm.tick(1, &default_tree(), &mut irqs);
        pwm.write32(SLICE_CC, 8, 0, &mut irqs);
        assert_eq!(scope(&mut pwm, 9).0.iter().filter(|a| **a).count(), 2);
        assert_eq!(scope(&mut pwm, 10).0.iter().filter(|a| **a).count(), 8);
        let wave = pwm.wave(0, 1_000_000).unwrap();
        assert_eq!((wave.duty, wave.hz), (0.8, 100_000.0));
        assert_eq!(pwm.wave(1, 1_000_000).unwrap().duty, 1.0);
        assert_eq!(pwm.wave(2, 1_000_000), None);
    }

    #[test]
    fn phase_correct_goes_up_and_down() {
        let mut pwm = new_pwm();
        let mut irqs = 0;
        pwm.write32(SLICE_TOP, 4, 0, &mut irqs);
        pwm.write32(SLICE_CC, 2, 0, &mut irqs);
        pwm.write32(SLICE_CSR, CSR_EN | CSR_PH_CORRECT, 0, &mut irqs);
        let on = [1, 1, 0, 0, 0, 0, 0, 0, 1, 1].map(|n| n == 1);
        assert_eq!(scope(&mut pwm, 10).0, on);
        assert_eq!(pwm.wave(0, 1_000_000).unwrap().hz, 100_000.0);
        // Asleep it goes from edge to edge: down past 2, to the end, up to 2.
        assert_eq!(
            [(); 3].map(|_| {
                let clocks = pwm.next_edge() as u32;
                pwm.tick(clocks, &default_tree(), &mut irqs);
                clocks
            }),
            [2, 6, 2]
        );
        // In one step it comes to the same.
        pwm.tick(17, &default_tree(), &mut irqs);
        assert_eq!(pwm.slices[0].ctr, 2);
        assert!(pwm.slices[0].down);
    }
}
