//! Transfers of I2C and SPI for a host that has the wires. A controller that
//! is wired hands them out one by one and goes on when it is told how each
//! ended; how the levels follow each other, and how long that takes, is the
//! host's.

/// One byte on an I2C bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2cOrder {
    /// A start, or a repeated start, with this address goes before it.
    pub start: Option<u8>,
    /// The byte comes from the device.
    pub read: bool,
    /// The byte for the device.
    pub byte: u8,
    /// A stop comes after it. After a refusal there is always one, and after
    /// the last byte that is read the controller does not acknowledge.
    pub stop: bool,
    /// Another byte is read after it, as far as is known by now.
    pub more: bool,
}

/// How that went.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cReply {
    Taken,
    Byte(u8),
    /// Nobody has answered to the address.
    Nobody,
    /// The device did not acknowledge the byte.
    Refused,
    /// The data line stayed low while the controller let it go: another one
    /// is at it, or nothing pulls it up. The controller lets go of the bus.
    Lost,
}

/// What a controller out there does to an I2C of ours that is the device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cServed {
    /// A start, or a repeated one, for whomever.
    Start,
    /// It has called our address, which is acknowledged.
    Called { read: bool },
    /// It does not want another byte: the last one it read.
    Ended,
    /// A stop, for whomever.
    Stop,
}

/// How an SPI puts a word on the wires.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpiFrame {
    pub bits: u8,
    /// CPOL: the clock rests high.
    pub rests_high: bool,
    /// CPHA: bits are taken at the second edge of the clock.
    pub second_edge: bool,
    /// Bits in a second.
    pub hz: u64,
}

/// The pins of one SPI, bit `n` for GPIO `n`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SpiPins {
    pub rx: u64,
    pub select: u64,
    pub clock: u64,
    pub tx: u64,
}

const EIGHTS: [u64; 2] = [0x00ff_00ff_00ff, 0xff00_ff00_ff00];

/// The pins of SPI `n` among those that are given to the SPIs.
pub fn spi_pins(n: usize, functions: u64) -> SpiPins {
    let of = |role: u32| functions & EIGHTS[n] & 0x1111_1111_1111 << role;
    SpiPins {
        rx: of(0),
        select: of(1),
        clock: of(2),
        tx: of(3),
    }
}

/// The data and the clock pins of I2C `n` among those that are given to the
/// I2Cs.
pub fn i2c_pins(n: usize, functions: u64) -> (u64, u64) {
    let data = 0x1111_1111_1111 << (2 * n);
    (functions & data, functions & data << 1)
}

/// The analog converter as far as the host is its wires: it gives the sample
/// of each conversion, which waits for that.
#[derive(Debug, Clone, Default)]
pub struct AdcHost {
    /// The sample of the conversion that runs.
    pub sample: Option<u16>,
    /// The host knows of that conversion.
    pub asked: bool,
    /// Clocks until the next one may begin by itself, in parts of 256.
    wait: u32,
}

impl AdcHost {
    /// Ends the conversion and gives its sample.
    pub fn take(&mut self) -> Option<u16> {
        self.asked = false;
        self.sample.take()
    }

    /// Whether a conversion may begin now; by itself only at the pace that
    /// `div` sets.
    pub fn starts(&mut self, once: bool, div: u32) -> bool {
        if once {
            return true;
        }
        if self.wait >= 256 {
            return false;
        }
        if div != 0 {
            self.wait += div + 256;
        }
        true
    }

    /// One clock of the converter.
    pub fn tick(&mut self) {
        self.wait = self.wait.saturating_sub(256);
    }
}
