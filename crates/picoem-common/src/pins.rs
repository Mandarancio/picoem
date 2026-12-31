//! What a chip does with its pins, as something outside sees it.

/// Bit `n` of each word is GPIO `n`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PinState {
    /// The pins that the chip drives.
    pub driven: u64,
    /// The level that it drives them to. 0 for the others.
    pub high: u64,
    /// The pins with only the pull-up of the pad on.
    pub pull_up: u64,
    /// The pins with only the pull-down of the pad on.
    pub pull_down: u64,
}

/// The output of one PWM channel, by its registers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PwmWave {
    /// The part of the time that the pin is high, 0 to 1.
    pub duty: f64,
    pub hz: f64,
}
