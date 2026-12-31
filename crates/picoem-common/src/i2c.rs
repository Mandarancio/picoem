//! What is on the other end of an I2C bus.

/// The devices on one bus, as the controller meets them. Whoever has several
/// passes the calls on by the address.
pub trait I2cDevice: Send {
    /// A transfer begins, or goes on after a repeated start. False: nobody
    /// answers at the 7-bit `address`.
    fn start(&mut self, address: u8, read: bool) -> bool;

    /// The controller sends a byte. False: it is refused.
    fn write(&mut self, byte: u8) -> bool;

    /// The controller asks for a byte.
    fn read(&mut self) -> u8;

    /// The transfer is over.
    fn stop(&mut self) {}
}
