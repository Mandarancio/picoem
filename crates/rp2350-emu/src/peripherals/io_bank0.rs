//! RP2350 user GPIO mux, overrides and interrupts (DS-4 §9.4–9.6).

use super::{IrqMask, apply_alias_rmw, pads_bank0::PadsBank0Regs};

pub const IO_BANK0_BASE: u32 = 0x4002_8000;
pub const GPIO_COUNT: usize = 48;
const GPIO_STRIDE: u32 = 8;
const GPIO_STATUS_OFFSET: u32 = 0;
const GPIO_CTRL_OFFSET: u32 = 4;
const GPIO_CTRL_MASK: u32 = 0x3003_f01f;
const FUNC_NULL: u32 = 31;
const FUNC_SPI: usize = 1;
const FUNC_UART: usize = 2;
const FUNC_I2C: usize = 3;
const FUNC_PWM: usize = 4;
const FUNC_XIP_CS1: usize = 9;
const FUNC_UART_AUX: usize = 11;
const CS1_PINS: u64 = 1 | (1 << 8) | (1 << 19) | (1 << 47);

pub(crate) fn supports_cs1(pin: u8) -> bool {
    pin < GPIO_COUNT as u8 && CS1_PINS & (1 << pin) != 0
}

const SUMMARY_OFFSET: u32 = 0x200;
const INTR_OFFSET: u32 = 0x230;
const GROUPS: usize = GPIO_COUNT / 8;
const BANK_BYTES: u32 = GROUPS as u32 * 4;
const PROC0_INTE_OFFSET: u32 = INTR_OFFSET + BANK_BYTES;
const DESTINATIONS: usize = 3;
const LOW_LEVELS: u32 = 0x1111_1111;
const EDGE_BITS: u32 = 0xcccc_cccc;

#[derive(Default)]
struct Override {
    force: u64,
    invert: u64,
}

impl Override {
    fn set(&mut self, bit: u64, mode: u32) {
        self.force = (self.force & !bit) | if mode & 2 != 0 { bit } else { 0 };
        self.invert = (self.invert & !bit) | if mode & 1 != 0 { bit } else { 0 };
    }

    fn apply(&self, value: u64) -> u64 {
        (value & !self.force) ^ self.invert
    }
}

pub(crate) fn pin_bits(low: u32, high: u32) -> u64 {
    u64::from(low) | (u64::from(high & 0xffff) << 32)
}

#[derive(Clone, Copy, Default)]
pub(crate) struct Pins {
    pub value: u64,
    pub mask: u64,
}

impl Pins {
    fn apply(self, previous: u64) -> u64 {
        (self.value & self.mask) | (previous & !self.mask)
    }
}

pub struct IoBank0Regs {
    ctrl: [u32; GPIO_COUNT],
    functions: [u64; 32],
    out_override: Override,
    oe_override: Override,
    in_override: Override,
    irq_override: Override,
    out: u64,
    oe: u64,
    input: u64,
    irq_level: u64,
    intr: [u32; GROUPS],
    irq: [[IrqMask; GROUPS]; DESTINATIONS],
    summary: [u64; DESTINATIONS],
}

impl IoBank0Regs {
    pub fn new() -> Self {
        Self {
            ctrl: [FUNC_NULL; GPIO_COUNT],
            functions: [0; 32],
            out_override: Override::default(),
            oe_override: Override::default(),
            in_override: Override::default(),
            irq_override: Override::default(),
            out: 0,
            oe: 0,
            input: 0,
            irq_level: 0,
            intr: [LOW_LEVELS; GROUPS],
            irq: [[IrqMask::default(); GROUPS]; DESTINATIONS],
            summary: [0; DESTINATIONS],
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub(crate) fn routes_cs1(&self, pin: u8) -> bool {
        let bit = 1 << pin;
        self.functions[FUNC_XIP_CS1] & bit != 0
            && (self.out_override.invert | self.out_override.force) & bit == 0
            && self.oe_override.apply(bit) & bit != 0
    }

    pub(crate) fn irq_pending(&self, core: usize) -> bool {
        self.summary[core] != 0
    }

    /// The pins with the function PWM.
    pub(crate) fn has_pwm(&self) -> u64 {
        self.functions[FUNC_PWM]
    }

    /// The pins that a UART sends on. Only their level at rest is modelled.
    pub(crate) fn uart_tx(&self) -> u64 {
        const TX: u64 = 0x1111_1111_1111;
        self.functions[FUNC_UART] & TX | self.functions[FUNC_UART_AUX] & TX << 2
    }

    /// The pins of SPI `n`.
    pub(crate) fn spi_pins(&self, n: usize) -> picoem_common::SpiPins {
        picoem_common::spi_pins(n, self.functions[FUNC_SPI])
    }

    /// The data and the clock pins of I2C `n`.
    pub(crate) fn i2c_pins(&self, n: usize) -> (u64, u64) {
        picoem_common::i2c_pins(n, self.functions[FUNC_I2C])
    }

    /// The pins that UART `n` sends on, and those that it hears.
    pub(crate) fn uart_pins(&self, n: usize) -> (u64, u64) {
        let (tx, rx) = picoem_common::uart_pins(n, self.functions[FUNC_UART]);
        let (more, also) = picoem_common::uart_pins(n, self.functions[FUNC_UART_AUX] >> 2);
        (tx | more << 2, rx | also << 2)
    }

    // `sources` are the functions from PWM on: PWM, SIO and the PIO blocks.
    // Function selection affects the driver. All peripherals can sample the input.
    pub(crate) fn sample(
        &mut self,
        pads: &mut PadsBank0Regs,
        sources: [Pins; 5],
        cs1_asserted: bool,
        wired: Pins,
        external: Pins,
    ) -> u64 {
        let select = self.functions[FUNC_XIP_CS1] & CS1_PINS;
        let mut out = if cs1_asserted { 0 } else { select };
        let mut oe = select;
        for (index, source) in sources.iter().enumerate() {
            let mux = self.functions[FUNC_PWM + index];
            out |= source.value & mux;
            oe |= source.mask & mux;
        }
        self.out = self.out_override.apply(out);
        self.oe = self.oe_override.apply(oe);
        // RP2350-E9: on A2 an undriven high input can defeat the internal pull-down.
        let idle = wired.apply(pads.pulled_up() | self.input);
        self.input = external.apply(pads.levels(self.out, self.oe, idle));
        self.update_irq_levels();
        self.in_override.apply(self.input)
    }

    fn set_ctrl(&mut self, pin: usize, value: u32, alias: u32) {
        let bit = 1 << pin;
        let mut ctrl = self.ctrl[pin];
        self.functions[(ctrl & 31) as usize] &= !bit;
        apply_alias_rmw(&mut ctrl, value, alias);
        self.ctrl[pin] = ctrl & GPIO_CTRL_MASK;
        self.functions[(ctrl & 31) as usize] |= bit;
        self.out_override.set(bit, ctrl >> 12);
        self.oe_override.set(bit, ctrl >> 14);
        self.in_override.set(bit, ctrl >> 16);
        self.irq_override.set(bit, ctrl >> 28);
        self.update_irq_levels();
    }

    fn update_irq_levels(&mut self) {
        let next = self.irq_override.apply(self.input);
        let mut changed = self.irq_level ^ next;
        self.irq_level = next;
        while changed != 0 {
            let pin = changed.trailing_zeros();
            changed &= changed - 1;
            let group = pin as usize / 8;
            let shift = (pin % 8) * 4;
            let level_and_edge = if next & (1 << pin) != 0 {
                0b1010
            } else {
                0b0101
            };
            let raw = &mut self.intr[group];
            *raw = (*raw & !(3 << shift)) | (level_and_edge << shift);
            self.update_summary(group);
        }
    }

    fn update_summary(&mut self, group: usize) {
        for (masks, summary) in self.irq.iter().zip(&mut self.summary) {
            let mut status = masks[group].status(self.intr[group]);
            let mut pins = 0u64;
            while status != 0 {
                let pin = status.trailing_zeros() / 4;
                pins |= 1 << pin;
                status &= !(15 << (pin * 4));
            }
            let shift = group * 8;
            *summary = (*summary & !(0xff << shift)) | pins << shift;
        }
    }

    pub(crate) fn high_input(&self, external: u32) -> u32 {
        (self.in_override.apply(u64::from(external) << 32) >> 32) as u32
    }

    fn status(&self, pin: usize) -> u32 {
        let bit = |word: u64| (word >> pin & 1) as u32;
        bit(self.out) << 9 | bit(self.oe) << 13 | bit(self.input) << 17 | bit(self.irq_level) << 26
    }

    fn interrupt_register(offset: u32) -> Option<(usize, usize, u32)> {
        let relative = offset.checked_sub(PROC0_INTE_OFFSET)?;
        let bank = relative / BANK_BYTES;
        let destination = (bank / 3) as usize;
        let group = (relative % BANK_BYTES / 4) as usize;
        (destination < DESTINATIONS).then_some((destination, group, bank % 3))
    }

    pub fn read32(&self, offset: u32) -> u32 {
        let pin = (offset / GPIO_STRIDE) as usize;
        if pin < GPIO_COUNT {
            return match offset % GPIO_STRIDE {
                GPIO_STATUS_OFFSET => self.status(pin),
                GPIO_CTRL_OFFSET => self.ctrl[pin],
                _ => 0,
            };
        }
        if (SUMMARY_OFFSET..INTR_OFFSET).contains(&offset) {
            // Secure routing is the reset state. ACCESSCTRL is not modelled.
            let dest = ((offset - SUMMARY_OFFSET) / 16) as usize;
            return match offset & 15 {
                0 => self.summary[dest] as u32,
                4 => (self.summary[dest] >> 32) as u32,
                _ => 0,
            };
        }
        if (INTR_OFFSET..PROC0_INTE_OFFSET).contains(&offset) {
            return self.intr[((offset - INTR_OFFSET) / 4) as usize];
        }
        let Some((dest, group, field)) = Self::interrupt_register(offset) else {
            return 0;
        };
        let mask = self.irq[dest][group];
        match field {
            0 => mask.enable,
            1 => mask.force,
            _ => mask.status(self.intr[group]),
        }
    }

    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        let pin = (offset / GPIO_STRIDE) as usize;
        if pin < GPIO_COUNT && offset % GPIO_STRIDE == GPIO_CTRL_OFFSET {
            self.set_ctrl(pin, value, alias);
        } else if (INTR_OFFSET..PROC0_INTE_OFFSET).contains(&offset) {
            // On A2, normal, XOR and CLR writes acknowledge edges. SET leaves them pending.
            let group = ((offset - INTR_OFFSET) / 4) as usize;
            if alias != 2 {
                self.intr[group] &= !(value & EDGE_BITS);
                self.update_summary(group);
            }
        } else if let Some((dest, group, field)) = Self::interrupt_register(offset) {
            let mask = &mut self.irq[dest][group];
            match field {
                0 => mask.write_enable(value, alias, u32::MAX),
                1 => mask.write_force(value, alias, u32::MAX),
                _ => return,
            }
            self.update_summary(group);
        }
    }
}

impl Default for IoBank0Regs {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gpio_ctrl_offset(pin: u32) -> u32 {
        pin * GPIO_STRIDE + GPIO_CTRL_OFFSET
    }

    fn gpio_status_offset(pin: u32) -> u32 {
        pin * GPIO_STRIDE + GPIO_STATUS_OFFSET
    }

    #[test]
    fn reset_disconnects_all_functions() {
        let b = IoBank0Regs::new();
        assert_eq!(b.ctrl, [31; GPIO_COUNT]);
    }

    #[test]
    fn gpio_ctrl_roundtrips_for_pin_0() {
        let mut b = IoBank0Regs::new();
        // FUNCSEL=2 (UART0) in the low 5 bits.
        b.write32(gpio_ctrl_offset(0), 0x0000_0002, 0);
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x0000_0002);
    }

    #[test]
    fn gpio_ctrl_roundtrips_for_last_pin() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(47), 0xDEAD_BEEF, 0);
        assert_eq!(b.read32(gpio_ctrl_offset(47)), 0x1001_b00f);
    }

    #[test]
    fn ctrl_bits_outside_the_register_read_zero() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(5), u32::MAX, 0);
        assert_eq!(b.read32(gpio_ctrl_offset(5)), 0x3003_f01f);
    }

    #[test]
    fn status_writes_dropped() {
        let mut b = IoBank0Regs::new();
        let before = b.read32(gpio_status_offset(0));
        b.write32(gpio_status_offset(0), 0xFFFF_FFFF, 0);
        assert_eq!(b.read32(gpio_status_offset(0)), before);
    }

    #[test]
    fn ctrl_bitset_alias() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(0), 0x1, 0);
        b.write32(gpio_ctrl_offset(0), 0x6, 2); // BITSET
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x7);
    }

    #[test]
    fn ctrl_bitclr_alias() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(0), 0x0000_000F, 0);
        b.write32(gpio_ctrl_offset(0), 0x0000_0006, 3); // BITCLR
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x0000_0009);
    }

    #[test]
    fn enable_and_force_roundtrip() {
        let mut b = IoBank0Regs::new();
        b.write32(PROC0_INTE_OFFSET, 0x1234, 0);
        assert_eq!(b.read32(PROC0_INTE_OFFSET), 0x1234);
        b.write32(0x2f0 + 4, 0x5678, 0);
        assert_eq!(b.read32(0x2f0 + 4), 0x5678);
    }

    #[test]
    fn isolation_holds_the_pad_while_status_tracks_the_new_signal() {
        let mut io = IoBank0Regs::new();
        let mut pads = PadsBank0Regs::new();
        io.write32(gpio_ctrl_offset(46), 5, 0);
        let bit = 1 << 46;
        let pad = 4 + 46 * 4;
        let empty = Pins::default();
        let mut drive = |value, pad_ctrl| {
            pads.write32(pad, pad_ctrl, 0);
            let sio = Pins { value, mask: bit };
            let input = io.sample(
                &mut pads,
                [empty, sio, empty, empty, empty],
                false,
                empty,
                empty,
            );
            (input, io.read32(gpio_status_offset(46)))
        };
        assert_eq!(drive(bit, 0x56), (bit, 0x0402_2200));
        assert_eq!(drive(0, 0x156), (bit, 0x0402_2000));
        assert_eq!(drive(0, 0x56), (0, 0x2000));
        assert_eq!(drive(bit, 0x156), (0, 0x2200));
    }

    #[test]
    fn independent_overrides_and_edge_latches() {
        let mut b = IoBank0Regs::new();
        let pin = gpio_ctrl_offset(46);
        let mut pad = PadsBank0Regs::new();
        b.write32(0x25c, 15 << 24, 0);
        b.write32(pin, 31 | 3 << 16, 0);
        let empty = Pins::default();
        let input = b.sample(&mut pad, [empty; 5], false, empty, empty);
        assert_eq!(input, 1 << 46);
        assert_eq!(b.read32(0x28c), 1 << 24);
        b.write32(pin, 31 | 3 << 28, 0);
        assert_eq!(b.read32(0x28c), 0xa << 24);
        assert_eq!(b.read32(0x204), 1 << 14);
        assert_eq!(b.read32(0x214), 0);
        b.write32(pin, 31, 0);
        assert_eq!(b.read32(0x28c), 0xd << 24);
        b.write32(0x244, 4 << 24, 0);
        assert_eq!(b.read32(0x28c), 9 << 24);
        b.write32(0x244, u32::MAX, 0);
        assert_eq!(b.read32(0x28c), 1 << 24);
    }
}
