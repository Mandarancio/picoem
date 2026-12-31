//! How a UART puts a byte on the wire.

/// A byte between its start and its stop bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartFrame {
    /// The bits of the byte, the lowest first.
    pub data: u8,
    /// The parity bit makes the ones even, or odd; `None`: there is none.
    pub even: Option<bool>,
    pub stops: u8,
}

impl UartFrame {
    /// How many bits it takes with all.
    pub fn bits(&self) -> u8 {
        1 + self.data + u8::from(self.even.is_some()) + self.stops
    }
}

/// The pins of `functions` that UART `n` sends on, and those that it hears.
/// `functions` has a bit for each GPIO that is given to the UARTs.
pub fn uart_pins(n: usize, functions: u64) -> (u64, u64) {
    let tx = [0x1001_1001_1001, 0x0110_0110_0110][n];
    (functions & tx, functions & tx << 1)
}
