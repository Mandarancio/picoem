//! RP2350 pad controls and digital input/output gating (DS-4 §9.6).

use super::apply_alias_rmw;
use picoem_common::PinState;

/// PADS_BANK0 base (RP2350 datasheet §9.11.3).
pub const PADS_BANK0_BASE: u32 = 0x4003_8000;

/// Offset: `VOLTAGE_SELECT` (0x00).
pub const VOLTAGE_SELECT_OFFSET: u32 = 0x00;

/// First GPIO pad register (offset 0x04).
const GPIO_PAD_START: u32 = 0x04;

/// Number of user GPIO pads.
pub use super::io_bank0::GPIO_COUNT as PAD_COUNT;

/// One word per pad → `GPIO_PAD_START + 48*4 = 0x04 + 0xC0 = 0xC4`.
const GPIO_PAD_END: u32 = GPIO_PAD_START + (PAD_COUNT as u32) * 4;

/// Per-pad register mask. Bits: bit 0=slewfast, bit 1=schmitt,
/// bit 2=pde, bit 3=pue, bits 4:5=drive, bit 6=ie, bit 7=od, bit 8=iso.
const PAD_MASK: u32 = 0x1FF;
const PAD_RESET: u32 = 0x116;
const ALL_PADS: u64 = (1 << PAD_COUNT) - 1;
const PAD_ISO: u32 = 1 << 8;
const PAD_OD: u32 = 1 << 7;
const PAD_IE: u32 = 1 << 6;
const PAD_PDE: u32 = 1 << 2;
const PAD_PUE: u32 = 1 << 3;

pub struct PadsBank0Regs {
    voltage_select: u32,
    pads: [u32; PAD_COUNT],
    pulled_up: u64,
    pulled_down: u64,
    isolated: u64,
    output: u64,
    drive: u64,
    input_enabled: u64,
    output_enabled: u64,
}

impl PadsBank0Regs {
    pub fn new() -> Self {
        Self {
            voltage_select: 0,
            pads: [PAD_RESET; PAD_COUNT],
            pulled_up: 0,
            pulled_down: 0,
            isolated: ALL_PADS,
            output: 0,
            drive: 0,
            input_enabled: 0,
            output_enabled: 0,
        }
    }

    pub fn pulled_up(&self) -> u64 {
        self.pulled_up
    }

    /// What a chip outside sees of the pads.
    pub(crate) fn state(&self) -> PinState {
        PinState {
            driven: self.drive,
            high: self.output & self.drive,
            pull_up: self.pulled_up,
            pull_down: self.pulled_down,
        }
    }

    /// External active-low chip selects have pull-ups when the pad is undriven.
    pub(crate) fn chip_select_levels(&self) -> u64 {
        self.output | !self.drive
    }

    pub(crate) fn can_drive(&self, pin: u8) -> bool {
        self.output_enabled & !self.isolated & (1 << pin) != 0
    }

    pub(crate) fn levels(&mut self, value: u64, enable: u64, idle: u64) -> u64 {
        // ISO holds the output and pad controls. The input path remains live (§9.7).
        self.output = (self.output & self.isolated) | (value & !self.isolated);
        self.drive = (self.drive & self.isolated) | (enable & !self.isolated & self.output_enabled);
        ((self.output & self.drive) | (idle & !self.drive)) & self.input_enabled
    }

    pub(crate) fn reset_registers(&mut self) {
        // Only a power-domain reset changes ISO.
        self.voltage_select = 0;
        for pad in &mut self.pads {
            *pad = (PAD_RESET & !PAD_ISO) | (*pad & PAD_ISO);
        }
        self.input_enabled &= self.isolated;
        self.pulled_up &= self.isolated;
        self.pulled_down = (self.pulled_down & self.isolated) | (ALL_PADS & !self.isolated);
        self.output_enabled |= ALL_PADS & !self.isolated;
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Decode an offset to a pad index, or `None` for VSEL / OOB.
    fn pad_index(offset: u32) -> Option<usize> {
        if !(GPIO_PAD_START..GPIO_PAD_END).contains(&offset) {
            return None;
        }
        Some(((offset - GPIO_PAD_START) / 4) as usize)
    }

    pub fn read32(&mut self, offset: u32) -> u32 {
        if offset == VOLTAGE_SELECT_OFFSET {
            return self.voltage_select;
        }
        if let Some(idx) = Self::pad_index(offset) {
            return self.pads[idx];
        }
        0
    }

    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        if offset == VOLTAGE_SELECT_OFFSET {
            let mut stored = self.voltage_select;
            apply_alias_rmw(&mut stored, value, alias);
            self.voltage_select = stored & 0x1;
            return;
        }
        if let Some(idx) = Self::pad_index(offset) {
            let mut stored = self.pads[idx];
            apply_alias_rmw(&mut stored, value, alias);
            self.pads[idx] = stored & PAD_MASK;
            let bit = 1 << idx;
            if stored & PAD_ISO != 0 {
                self.isolated |= bit;
                return;
            }
            self.isolated &= !bit;
            let set = |mask: &mut u64, on| *mask = *mask & !bit | if on { bit } else { 0 };
            set(&mut self.pulled_up, stored & (PAD_PUE | PAD_PDE) == PAD_PUE);
            set(
                &mut self.pulled_down,
                stored & (PAD_PUE | PAD_PDE) == PAD_PDE,
            );
            set(&mut self.input_enabled, stored & PAD_IE != 0);
            set(&mut self.output_enabled, stored & PAD_OD == 0);
        }
    }
}

impl Default for PadsBank0Regs {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pad_offset(pin: u32) -> u32 {
        GPIO_PAD_START + pin * 4
    }

    #[test]
    fn reset_defaults() {
        let p = PadsBank0Regs::new();
        assert_eq!(p.voltage_select, 0);
        assert_eq!(p.pads, [0x116; PAD_COUNT]);
    }

    #[test]
    fn vsel_roundtrips_one_bit() {
        let mut p = PadsBank0Regs::new();
        p.write32(VOLTAGE_SELECT_OFFSET, 1, 0);
        assert_eq!(p.read32(VOLTAGE_SELECT_OFFSET), 1);
    }

    #[test]
    fn pad_register_roundtrip_gpio0() {
        let mut p = PadsBank0Regs::new();
        // Drive=4 mA (bits 4:5=10), IE=1 (bit 6).
        p.write32(pad_offset(0), 0x56, 0);
        assert_eq!(p.read32(pad_offset(0)), 0x56);
    }

    #[test]
    fn pad_register_roundtrip_last() {
        let mut p = PadsBank0Regs::new();
        p.write32(pad_offset(47), 0xFF, 0);
        assert_eq!(p.read32(pad_offset(47)), PAD_MASK & 0xFF);
    }

    #[test]
    fn pad_writes_masked_to_9_bits() {
        let mut p = PadsBank0Regs::new();
        p.write32(pad_offset(0), 0xFFFF_FFFF, 0);
        assert_eq!(p.read32(pad_offset(0)), PAD_MASK);
    }

    #[test]
    fn pad_bitset_alias() {
        let mut p = PadsBank0Regs::new();
        p.write32(pad_offset(0), 0x40, 0);
        p.write32(pad_offset(0), 0x01, 2); // BITSET slewfast
        assert_eq!(p.read32(pad_offset(0)), 0x41);
    }
}
