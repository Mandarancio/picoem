//! RP2350 watchdog, clocked by TICKS.WATCHDOG (DS-4 §8.5 and §12.9).
//! A force or timeout requests a reset. PSM.WDSEL selects the affected blocks.
//! The eight scratch words survive a warm reset.

use super::apply_alias_rmw;

pub const WATCHDOG_BASE: u32 = 0x400D_8000;

const CTRL_OFFSET: u32 = 0x00;
const LOAD_OFFSET: u32 = 0x04;
const REASON_OFFSET: u32 = 0x08;
/// First SCRATCH offset. SCRATCH0..7 span `0x0C..=0x28`.
const SCRATCH0_OFFSET: u32 = 0x0C;
const SCRATCH_COUNT: usize = 8;

/// `CTRL.ENABLE` bit.
const CTRL_ENABLE_BIT: u32 = 1 << 30;
/// `CTRL.TRIGGER` (write-1 to force reset).
const CTRL_TRIGGER_BIT: u32 = 1 << 31;
/// Combined pause mask (`PAUSE_JTAG | PAUSE_DBG0 | PAUSE_DBG1`).
const CTRL_PAUSE_MASK: u32 = (1 << 24) | (1 << 25) | (1 << 26);
/// `TIME[23:0]` mirror field in CTRL (read-only).
const CTRL_TIME_MASK: u32 = 0x00FF_FFFF;

const CTRL_WRITABLE_MASK: u32 = CTRL_ENABLE_BIT | CTRL_PAUSE_MASK | CTRL_TRIGGER_BIT;
const REASON_TIMER: u32 = 1;
const REASON_FORCE: u32 = 2;

/// WATCHDOG register block.
pub struct WatchdogRegs {
    /// Stored CTRL bits — writable subset only (firmware can't set TIME).
    ctrl: u32,
    /// Current countdown value (24-bit).
    time: u32,
    reason: u32,
    /// The SDK keeps boot requests here across watchdog resets.
    scratch: [u32; SCRATCH_COUNT],
}

impl WatchdogRegs {
    pub fn new() -> Self {
        Self {
            ctrl: CTRL_PAUSE_MASK,
            time: 0,
            reason: 0,
            scratch: [0u32; SCRATCH_COUNT],
        }
    }

    /// Read a WATCHDOG register word.
    pub fn read32(&self, offset: u32) -> u32 {
        match offset {
            CTRL_OFFSET => (self.ctrl & CTRL_WRITABLE_MASK) | (self.time & CTRL_TIME_MASK),
            LOAD_OFFSET => 0,
            REASON_OFFSET => self.reason,
            _ if Self::is_scratch(offset) => {
                let idx = Self::scratch_index(offset);
                self.scratch[idx]
            }
            _ => 0,
        }
    }

    /// Write a WATCHDOG register word. Returns `true` if firmware
    /// requested an immediate reset via `CTRL.TRIGGER`.
    #[must_use]
    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) -> bool {
        match offset {
            CTRL_OFFSET => {
                // Only writable bits land; TIME is peripheral-owned.
                let mut staged = self.ctrl;
                apply_alias_rmw(&mut staged, value & CTRL_WRITABLE_MASK, alias);
                // TRIGGER is write-1-to-fire, self-clearing semantically.
                let trigger = (staged & CTRL_TRIGGER_BIT) != 0;
                self.ctrl = staged & !CTRL_TRIGGER_BIT;
                if trigger {
                    self.reason = REASON_FORCE;
                }
                trigger
            }
            LOAD_OFFSET => {
                self.time = value & CTRL_TIME_MASK;
                false
            }
            REASON_OFFSET => false,
            _ if Self::is_scratch(offset) => {
                let idx = Self::scratch_index(offset);
                apply_alias_rmw(&mut self.scratch[idx], value, alias);
                false
            }
            _ => false,
        }
    }

    pub(crate) fn is_enabled(&self) -> bool {
        self.ctrl & CTRL_ENABLE_BIT != 0
    }

    /// Advance one tick from the watchdog clock generator.
    #[must_use]
    pub fn tick(&mut self) -> bool {
        self.advance(1)
    }

    #[must_use]
    pub(crate) fn advance(&mut self, ticks: u32) -> bool {
        // PAUSE_DBG and PAUSE_JTAG require a debug event. The guest runs without a probe.
        if self.ctrl & CTRL_ENABLE_BIT == 0 || self.time == 0 {
            return false;
        }
        self.time = self.time.saturating_sub(ticks);
        if self.time == 0 {
            self.reason = REASON_TIMER;
            return true;
        }
        false
    }

    pub fn post_reset(&mut self) {
        self.watchdog_reset();
        self.reason = 0;
    }

    pub(crate) fn watchdog_reset(&mut self) {
        self.ctrl = CTRL_PAUSE_MASK;
        self.time = 0;
    }

    #[inline]
    fn is_scratch(offset: u32) -> bool {
        offset >= SCRATCH0_OFFSET
            && offset < SCRATCH0_OFFSET + 4 * SCRATCH_COUNT as u32
            && (offset - SCRATCH0_OFFSET).is_multiple_of(4)
    }

    #[inline]
    fn scratch_index(offset: u32) -> usize {
        ((offset - SCRATCH0_OFFSET) / 4) as usize
    }
}

impl Default for WatchdogRegs {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn load_seeds_countdown() {
        let mut wd = WatchdogRegs::new();
        let _ = wd.write32(LOAD_OFFSET, 100, 0);
        // TIME visible in CTRL[23:0].
        let ctrl = wd.read32(CTRL_OFFSET);
        assert_eq!(ctrl & CTRL_TIME_MASK, 100);
    }

    #[test]
    fn disabled_watchdog_does_not_advance() {
        let mut wd = WatchdogRegs::new();
        let _ = wd.write32(LOAD_OFFSET, 100, 0);
        for _ in 0..200 {
            assert!(!wd.tick(), "fire should not occur while ENABLE=0");
        }
        assert_eq!(wd.read32(CTRL_OFFSET) & CTRL_TIME_MASK, 100);
    }

    #[test]
    fn enabled_countdown_fires_within_130_cycles_of_load_100() {
        let mut wd = WatchdogRegs::new();
        let _ = wd.write32(LOAD_OFFSET, 100, 0);
        let _ = wd.write32(CTRL_OFFSET, CTRL_ENABLE_BIT, 0);
        let mut fired_at = None;
        for i in 1..=130 {
            if wd.tick() {
                fired_at = Some(i);
                break;
            }
        }
        let fired_at = fired_at.expect("watchdog must fire within 130 cycles at LOAD=100");
        assert!(
            (100..=130).contains(&fired_at),
            "fired at cycle {fired_at}, expected 100..=130"
        );
    }

    #[test]
    fn pause_on_debug_is_not_a_debug_event() {
        let mut wd = WatchdogRegs::new();
        assert_eq!(wd.read32(CTRL_OFFSET), 0x0700_0000);
        assert!(!wd.write32(LOAD_OFFSET, 100, 0));
        assert_eq!(wd.read32(LOAD_OFFSET), 0);
        assert!(!wd.write32(CTRL_OFFSET, CTRL_ENABLE_BIT, 2));
        assert!(!wd.advance(99));
        assert!(wd.advance(4));
        assert!(!wd.advance(1));
        wd.watchdog_reset();
        assert_eq!(wd.read32(REASON_OFFSET), REASON_TIMER);
        assert!(!wd.write32(REASON_OFFSET, u32::MAX, 0));
        assert_eq!(wd.read32(REASON_OFFSET), REASON_TIMER);
        wd.post_reset();
        assert_eq!(wd.read32(REASON_OFFSET), 0);
    }

    #[test]
    fn scratch_preserved_across_post_reset() {
        let mut wd = WatchdogRegs::new();
        for i in 0..SCRATCH_COUNT as u32 {
            let _ = wd.write32(SCRATCH0_OFFSET + 4 * i, 0x1000 + i, 0);
        }
        // Fire the watchdog.
        let _ = wd.write32(LOAD_OFFSET, 1, 0);
        let _ = wd.write32(CTRL_OFFSET, CTRL_ENABLE_BIT, 0);
        assert!(wd.tick());
        // Bus would clear flag + call post_reset.
        wd.post_reset();
        for i in 0..SCRATCH_COUNT as u32 {
            assert_eq!(
                wd.read32(SCRATCH0_OFFSET + 4 * i),
                0x1000 + i,
                "SCRATCH{} must survive watchdog reset",
                i
            );
        }
        // ENABLE cleared.
        assert_eq!(wd.read32(CTRL_OFFSET) & CTRL_ENABLE_BIT, 0);
    }

    #[test]
    fn trigger_write_fires_immediately() {
        let mut wd = WatchdogRegs::new();
        let fired = wd.write32(CTRL_OFFSET, CTRL_TRIGGER_BIT, 0);
        assert!(
            fired,
            "CTRL.TRIGGER write should request an immediate reset"
        );
        // TRIGGER is self-clearing.
        assert_eq!(wd.read32(CTRL_OFFSET) & CTRL_TRIGGER_BIT, 0);
        assert_eq!(wd.read32(REASON_OFFSET), REASON_FORCE);
    }
}
