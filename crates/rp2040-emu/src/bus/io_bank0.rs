//! IO_BANK0 GPIO function select (base 0x4001_4000).
//!
//! RP2040 datasheet §2.19.6. 30 GPIOs × 2 registers each (`GPIO_STATUS`,
//! `GPIO_CTRL`) = 240 bytes of per-pin state. Registers beyond the pin
//! block are the interrupts of the pins: [`IoBank0::see`] latches their
//! levels and edges. Those that wake a dormant chip are only stored.
//!
//! `GPIO_CTRL[4:0]` is FUNCSEL:
//! * 0 = XIP, 1 = SPI, 2 = UART, 3 = I2C, 4 = PWM, 5 = SIO,
//! * 6 = PIO0, 7 = PIO1, 8 = USB, 31 = NULL (Hi-Z).
//!
//! A UART, SPI or I2C on a pin does not show there; see `picoem_common::pins`.

/// Number of GPIOs on RP2040 (IO_BANK0 block).
pub(crate) const NUM_GPIOS: usize = 30;

const FUNC_SPI: usize = 1;
const FUNC_UART: usize = 2;
const FUNC_I2C: usize = 3;
const FUNC_PWM: usize = 4;
const FUNC_NULL: usize = 31;
/// The pins that a UART sends on: every fourth.
const UART_TX: u32 = 0x1111_1111;
const LOW_LEVELS: u32 = 0x1111_1111;
const EDGES: u32 = 0xCCCC_CCCC;

/// One of the four `xxOVER` fields of the pins.
#[derive(Clone, Copy, Default)]
struct Override {
    force: u32,
    invert: u32,
}

impl Override {
    fn set(&mut self, bit: u32, mode: u32) {
        self.force = self.force & !bit | if mode & 2 != 0 { bit } else { 0 };
        self.invert = self.invert & !bit | if mode & 1 != 0 { bit } else { 0 };
    }

    fn apply(self, value: u32) -> u32 {
        (value & !self.force) ^ self.invert
    }
}

/// Levels, and the pins that are driven to them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Pins {
    pub value: u32,
    pub mask: u32,
}

/// Per-pin register pair: CTRL / STATUS.
pub struct IoBank0 {
    /// GPIO_CTRL[pin] = FUNCSEL / OUTOVER / OEOVER / INOVER / IRQOVER.
    ctrl: [u32; NUM_GPIOS],
    /// The pins of each function.
    functions: [u32; 32],
    out_override: Override,
    oe_override: Override,
    in_override: Override,
    irq_override: Override,
    /// What the pins had last, for STATUS and the edges.
    out: Pins,
    input: u32,
    irq_level: u32,
    /// Four bits for each pin: low, high, has fallen, has risen.
    pub(crate) intr: [u32; 4],
    pub(crate) proc0_inte: [u32; 4],
    pub(crate) proc0_intf: [u32; 4],
    pub(crate) proc1_inte: [u32; 4],
    pub(crate) proc1_intf: [u32; 4],
    pub(crate) dormant_wake_inte: [u32; 4],
    pub(crate) dormant_wake_intf: [u32; 4],
    pub(crate) dormant_wake_ints: [u32; 4],
}

impl IoBank0 {
    pub fn new() -> Self {
        // FUNCSEL default for every pin is 31 (NULL / Hi-Z).
        let mut ctrl = [0u32; NUM_GPIOS];
        for c in ctrl.iter_mut() {
            *c = 0x0000_001F;
        }
        Self {
            ctrl,
            functions: std::array::from_fn(|f| if f == FUNC_NULL { u32::MAX } else { 0 }),
            out_override: Override::default(),
            oe_override: Override::default(),
            in_override: Override::default(),
            irq_override: Override::default(),
            out: Pins::default(),
            input: 0,
            irq_level: 0,
            intr: [LOW_LEVELS; 4],
            proc0_inte: [0; 4],
            proc0_intf: [0; 4],
            proc1_inte: [0; 4],
            proc1_intf: [0; 4],
            dormant_wake_inte: [0; 4],
            dormant_wake_intf: [0; 4],
            dormant_wake_ints: [0; 4],
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Returns the FUNCSEL (bits [4:0]) currently assigned to `pin`.
    #[inline]
    pub fn funcsel(&self, pin: usize) -> u32 {
        if pin < NUM_GPIOS {
            self.ctrl[pin] & 0x1F
        } else {
            0
        }
    }

    /// What the pins put out, of what the peripherals would have there. A pin
    /// without a function gets what SIO and PIO have: hosts that do without
    /// the firmware's set-up count on it.
    pub(crate) fn route(&mut self, sio: Pins, pio: [Pins; 2], pwm: Pins) -> Pins {
        let null = self.functions[FUNC_NULL];
        let mut out = Pins {
            value: sio.value & sio.mask & null,
            mask: sio.mask & null,
        };
        for pio in pio {
            let mask = pio.mask & null;
            out.value = out.value & !mask | pio.value & mask;
            out.mask |= mask;
        }
        for (i, source) in [pwm, sio, pio[0], pio[1]].into_iter().enumerate() {
            let mux = self.functions[FUNC_PWM + i];
            out.value |= source.value & mux;
            out.mask |= source.mask & mux;
        }
        out.value = self.out_override.apply(out.value);
        out.mask = self.oe_override.apply(out.mask);
        self.out = out;
        out
    }

    /// The pins that the firmware has given a function.
    pub(crate) fn in_use(&self) -> u32 {
        !self.functions[FUNC_NULL]
    }

    /// The pins with the function PWM.
    pub(crate) fn has_pwm(&self) -> u32 {
        self.functions[FUNC_PWM]
    }

    /// The pins that a UART sends on. Only their level at rest is modelled.
    pub(crate) fn uart_tx(&self) -> u32 {
        self.functions[FUNC_UART] & UART_TX
    }

    /// The pins of SPI `n`.
    pub(crate) fn spi_pins(&self, n: usize) -> picoem_common::SpiPins {
        picoem_common::spi_pins(n, self.functions[FUNC_SPI].into())
    }

    /// The data and the clock pins of I2C `n`.
    pub(crate) fn i2c_pins(&self, n: usize) -> (u64, u64) {
        picoem_common::i2c_pins(n, self.functions[FUNC_I2C].into())
    }

    /// The pins that UART `n` sends on, and those that it hears.
    pub(crate) fn uart_pins(&self, n: usize) -> (u64, u64) {
        picoem_common::uart_pins(n, self.functions[FUNC_UART].into())
    }

    /// The pins have these levels now. Gives them as the peripherals see them.
    pub(crate) fn see(&mut self, input: u32) -> u32 {
        self.input = input;
        let next = self.irq_override.apply(input);
        let mut changed = self.irq_level ^ next;
        self.irq_level = next;
        while changed != 0 {
            let pin = changed.trailing_zeros();
            changed &= changed - 1;
            let shift = pin % 8 * 4;
            let new = if next >> pin & 1 != 0 { 0b1010 } else { 0b0101 };
            let raw = &mut self.intr[pin as usize / 8];
            *raw = *raw & !(0b11 << shift) | new << shift;
        }
        self.in_override.apply(input)
    }

    /// The level of IO_IRQ_BANK0 for `core`.
    pub(crate) fn irq_pending(&self, core: usize) -> bool {
        (0..4).any(|group| self.ints(core, group) != 0)
    }

    fn ints(&self, core: usize, group: usize) -> u32 {
        let (enable, force) = match core {
            0 => (self.proc0_inte[group], self.proc0_intf[group]),
            _ => (self.proc1_inte[group], self.proc1_intf[group]),
        };
        self.intr[group] & enable | force
    }

    /// Read an IO_BANK0 register by byte offset.
    pub fn read32(&self, offset: u32) -> u32 {
        let off = offset & 0xFFF;
        // Per-pin status/ctrl at offsets 0x000..0x0EF (30 pins × 8 bytes).
        if off < (NUM_GPIOS as u32) * 8 {
            let pin = (off >> 3) as usize;
            return match off & 0x7 {
                0x0 => self.status_for(pin),
                0x4 => self.ctrl[pin],
                _ => 0,
            };
        }
        // Interrupt block starts at 0x0F0.
        match off {
            0x0F0 => self.intr[0],
            0x0F4 => self.intr[1],
            0x0F8 => self.intr[2],
            0x0FC => self.intr[3],
            0x100 => self.proc0_inte[0],
            0x104 => self.proc0_inte[1],
            0x108 => self.proc0_inte[2],
            0x10C => self.proc0_inte[3],
            0x110 => self.proc0_intf[0],
            0x114 => self.proc0_intf[1],
            0x118 => self.proc0_intf[2],
            0x11C => self.proc0_intf[3],
            0x120 => self.ints(0, 0),
            0x124 => self.ints(0, 1),
            0x128 => self.ints(0, 2),
            0x12C => self.ints(0, 3),
            0x130 => self.proc1_inte[0],
            0x134 => self.proc1_inte[1],
            0x138 => self.proc1_inte[2],
            0x13C => self.proc1_inte[3],
            0x140 => self.proc1_intf[0],
            0x144 => self.proc1_intf[1],
            0x148 => self.proc1_intf[2],
            0x14C => self.proc1_intf[3],
            0x150 => self.ints(1, 0),
            0x154 => self.ints(1, 1),
            0x158 => self.ints(1, 2),
            0x15C => self.ints(1, 3),
            0x160 => self.dormant_wake_inte[0],
            0x164 => self.dormant_wake_inte[1],
            0x168 => self.dormant_wake_inte[2],
            0x16C => self.dormant_wake_inte[3],
            0x170 => self.dormant_wake_intf[0],
            0x174 => self.dormant_wake_intf[1],
            0x178 => self.dormant_wake_intf[2],
            0x17C => self.dormant_wake_intf[3],
            0x180 => self.dormant_wake_ints[0],
            0x184 => self.dormant_wake_ints[1],
            0x188 => self.dormant_wake_ints[2],
            0x18C => self.dormant_wake_ints[3],
            _ => 0,
        }
    }

    /// Write an IO_BANK0 register with an alias-aware update.
    pub fn write32(&mut self, offset: u32, val: u32, alias: u32) {
        let off = offset & 0xFFF;
        let apply = |cur: u32, v: u32| match alias {
            0 => v,
            1 => cur ^ v,
            2 => cur | v,
            3 => cur & !v,
            _ => v,
        };
        if off < (NUM_GPIOS as u32) * 8 {
            let pin = (off >> 3) as usize;
            match off & 0x7 {
                0x0 => {} // STATUS read-only
                0x4 => {
                    let bit = 1 << pin;
                    self.functions[self.funcsel(pin) as usize] &= !bit;
                    let ctrl = apply(self.ctrl[pin], val);
                    self.ctrl[pin] = ctrl;
                    self.functions[self.funcsel(pin) as usize] |= bit;
                    self.out_override.set(bit, ctrl >> 8);
                    self.oe_override.set(bit, ctrl >> 12);
                    self.in_override.set(bit, ctrl >> 16);
                    self.irq_override.set(bit, ctrl >> 28);
                    self.see(self.input);
                }
                _ => {}
            }
            return;
        }
        // INTR (0x0F0) is W1C (write-1-to-clear), for the edges only.
        let idx = |o: u32| ((o & 0xF) >> 2) as usize;
        match off {
            0x0F0..=0x0FC => self.intr[idx(off)] &= !(val & EDGES),
            0x100..=0x10C => self.proc0_inte[idx(off)] = apply(self.proc0_inte[idx(off)], val),
            0x110..=0x11C => self.proc0_intf[idx(off)] = apply(self.proc0_intf[idx(off)], val),
            0x130..=0x13C => self.proc1_inte[idx(off)] = apply(self.proc1_inte[idx(off)], val),
            0x140..=0x14C => self.proc1_intf[idx(off)] = apply(self.proc1_intf[idx(off)], val),
            0x160..=0x16C => {
                self.dormant_wake_inte[idx(off)] = apply(self.dormant_wake_inte[idx(off)], val)
            }
            0x170..=0x17C => {
                self.dormant_wake_intf[idx(off)] = apply(self.dormant_wake_intf[idx(off)], val)
            }
            0x180..=0x18C => {
                self.dormant_wake_ints[idx(off)] = apply(self.dormant_wake_ints[idx(off)], val)
            }
            _ => {}
        }
    }

    /// GPIO_STATUS of `pin`: OUTTOPAD, OETOPAD, INFROMPAD and IRQTOPROC.
    fn status_for(&self, pin: usize) -> u32 {
        let bit = |word: u32| word >> pin & 1;
        bit(self.out.value) << 9
            | bit(self.out.mask) << 13
            | bit(self.input) << 17
            | bit(self.irq_level) << 26
    }
}

impl Default for IoBank0 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn funcsel_defaults_to_null() {
        let io = IoBank0::new();
        for pin in 0..NUM_GPIOS {
            assert_eq!(io.funcsel(pin), 0x1F);
        }
    }

    #[test]
    fn set_funcsel_via_ctrl_write() {
        let mut io = IoBank0::new();
        // GPIO25 CTRL is at offset 25 * 8 + 4 = 0xCC.
        io.write32(0xCC, 5, 0); // SIO
        assert_eq!(io.funcsel(25), 5);
    }

    #[test]
    fn status_readonly_ignores_write() {
        let mut io = IoBank0::new();
        let before = io.read32(0x00);
        io.write32(0x00, 0xFFFF_FFFF, 0);
        assert_eq!(io.read32(0x00), before);
    }

    #[test]
    fn an_edge_is_latched_until_it_is_acknowledged() {
        let mut io = IoBank0::new();
        assert_eq!(io.read32(0x0F4), 0x1111_1111, "all pins are low");
        io.write32(0x104, 0b1000 << 24, 0); // GPIO14 has risen, core 0
        assert!(!io.irq_pending(0));
        io.see(1 << 14);
        assert_eq!(io.read32(0x0F4) >> 24 & 15, 0b1010);
        assert_eq!(io.read32(0x124), 0b1000 << 24);
        assert!(io.irq_pending(0) && !io.irq_pending(1));
        io.write32(0x0F4, 0b1111 << 24, 0);
        assert!(!io.irq_pending(0));
        assert_eq!(io.read32(0x0F4) >> 24 & 15, 0b0010, "still high");
        io.see(0);
        assert_eq!(io.read32(0x0F4) >> 24 & 15, 0b0101);
    }

    #[test]
    fn only_the_function_of_a_pin_drives_it() {
        let mut io = IoBank0::new();
        let all = Pins {
            value: u32::MAX,
            mask: u32::MAX,
        };
        let none = Pins::default();
        io.write32(15 * 8 + 4, 4, 0);
        assert_eq!(io.route(all, [none; 2], none).mask >> 15 & 1, 0);
        assert_eq!(io.route(none, [none; 2], all).value, 1 << 15);
        io.write32(15 * 8 + 4, 4 | 1 << 8, 0); // OUTOVER: inverted
        assert_eq!(io.route(none, [none; 2], all).value, 0);
    }
}
