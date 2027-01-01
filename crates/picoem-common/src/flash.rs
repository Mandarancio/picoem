//! The flash chip beside an RP2040 or RP2350, as it answers commands.

pub const WIP: u8 = 1;
pub const WEL: u8 = 2;

/// A NOR flash as Winbond's W25Q: 256-byte pages, 4 KB sectors.
#[derive(Default)]
pub struct Flash {
    /// The command and its bytes so far
    pub bytes: Vec<u8>,
    /// How many bytes were clocked
    pub count: usize,
    write_enabled: bool,
    pub status2: u8,
    pub busy_until: u64,
}

/// Typical times, in us: W25Q128JV, table 9.6
const PAGE_US: u64 = 400;
const SECTOR_US: u64 = 45_000;
const BLOCK32_US: u64 = 120_000;
const BLOCK64_US: u64 = 150_000;
const CHIP_US_PER_MB: u64 = 2_500_000;
const STATUS_US: u64 = 10_000;

impl Flash {
    pub fn busy(&self, now: u64) -> bool {
        now < self.busy_until
    }

    pub fn transfer(&mut self, out: Option<u8>, quad: bool, now: u64, flash: &[u8]) -> u8 {
        let n = self.count;
        self.count += 1;
        if n < 4 || matches!(self.bytes[0], 0x01 | 0x02 | 0x31 | 0x32) {
            self.bytes.push(out.unwrap_or(0xFF));
        }
        let command = self.bytes[0];
        if n == 0
            || self.busy(now) && !matches!(command, 0x05 | 0x35 | 0x15)
            || quad && command != 0x32
        {
            return 0xFF;
        }
        let id = [0xEF, 0x40, flash.len().ilog2() as u8];
        match command {
            0x05 => {
                (if self.busy(now) { WIP } else { 0 }) | (if self.write_enabled { WEL } else { 0 })
            }
            0x35 => self.status2,
            0x15 => 0,
            0x9F => id[(n - 1) % 3],
            0x90 if n >= 4 => [id[0], id[2] - 1][n % 2],
            0xAB if n >= 4 => id[2] - 1,
            0x4B if n >= 5 => 0xD0 | (n - 5) as u8 & 7,
            0x03 if n >= 4 => flash[(address(&self.bytes) + n - 4) % flash.len()],
            0x0B if n >= 5 => flash[(address(&self.bytes) + n - 5) % flash.len()],
            _ => 0xFF,
        }
    }

    /// The chip is no longer selected. True if the contents are others now.
    pub fn end(&mut self, now: u64, hz: u32, flash: &mut [u8]) -> bool {
        let bytes = std::mem::take(&mut self.bytes);
        self.count = 0;
        let Some(&command) = bytes.first() else {
            return false;
        };
        if flash.is_empty() || self.busy(now) {
            return false;
        }
        match command {
            0x06 | 0x50 => {
                self.write_enabled = true;
                return false;
            }
            0x04 | 0x99 => {
                self.write_enabled = false;
                return false;
            }
            _ => {}
        }
        let erase = match command {
            0x20 => (4 << 10, SECTOR_US),
            0x52 => (32 << 10, BLOCK32_US),
            0xD8 => (64 << 10, BLOCK64_US),
            0x60 | 0xC7 => (
                flash.len(),
                CHIP_US_PER_MB * (flash.len() as u64 >> 20).max(1),
            ),
            _ => (0, 0),
        };
        let whole_chip = erase.0 == flash.len();
        let us = match command {
            0x01 | 0x31 if self.write_enabled && bytes.len() >= 2 => {
                if command == 0x31 || bytes.len() > 2 {
                    self.status2 = bytes[bytes.len().min(3) - 1];
                }
                STATUS_US
            }
            0x02 | 0x32 if self.write_enabled && bytes.len() > 4 => {
                // Past the page's end it goes on at its start; of more than
                // 256 bytes the last count
                let at = address(&bytes) % flash.len();
                let data = &bytes[4..];
                let first = data.len().saturating_sub(256);
                for (i, b) in data.iter().enumerate().skip(first) {
                    flash[(at & !255) + ((at + i) & 255)] &= b;
                }
                PAGE_US
            }
            _ if erase.0 != 0 && self.write_enabled && (whole_chip || bytes.len() == 4) => {
                let at = if whole_chip {
                    0
                } else {
                    address(&bytes) % flash.len() & !(erase.0 - 1)
                };
                flash[at..at + erase.0].fill(0xFF);
                erase.1
            }
            _ => return false,
        };
        self.write_enabled = false;
        self.busy_until = now + us * hz as u64 / 1_000_000;
        !matches!(command, 0x01 | 0x31)
    }
}

fn address(bytes: &[u8]) -> usize {
    (bytes[1] as usize) << 16 | (bytes[2] as usize) << 8 | bytes[3] as usize
}
