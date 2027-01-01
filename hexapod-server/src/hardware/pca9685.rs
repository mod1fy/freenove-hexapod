//! The two PCA9685 chips that control the servos.

use std::io;
use std::thread;
use std::time::Duration;

use super::i2c::Bus;
use super::{Pulse, Servos};

/// Channels 0-15 and 16-31.
const ADDRESSES: [u8; 2] = [0x41, 0x40];
const CHANNELS: usize = 16;

const MODE1: u8 = 0x00;
const PRESCALE: u8 = 0xfe;
/// Each channel has four registers: "on" count, then "off" count, low byte
/// first.
const CHANNEL_0: u8 = 0x06;

const RESTART: u8 = 0x80;
/// Lets one write or read cover many registers.
const AUTO_INCREMENT: u8 = 0x20;
const SLEEP: u8 = 0x10;

/// 50 Hz: 25 MHz / 4096 / 50, minus 1.
const PRESCALE_50_HZ: u8 = 121;

/// All 32 channels.
pub struct ServoChips<B>(B);

impl<B: Bus> ServoChips<B> {
    /// Sets both chips to 50 Hz. Channels that are already on continue with the
    /// same pulse.
    pub fn new(mut bus: B) -> io::Result<Self> {
        for address in ADDRESSES {
            // The frequency can only be changed while the chip sleeps.
            bus.write(address, &[MODE1, AUTO_INCREMENT | SLEEP])?;
            bus.write(address, &[PRESCALE, PRESCALE_50_HZ])?;
            bus.write(address, &[MODE1, AUTO_INCREMENT])?;
            thread::sleep(Duration::from_millis(5));
            bus.write(address, &[MODE1, AUTO_INCREMENT | RESTART])?;
        }
        Ok(Self(bus))
    }

    /// The "off" counts that the chips hold now.
    pub fn read_back(&mut self) -> io::Result<[u16; 2 * CHANNELS]> {
        let mut counts = [0; 2 * CHANNELS];
        for (address, counts) in ADDRESSES.into_iter().zip(counts.chunks_mut(CHANNELS)) {
            let mut registers = [0; 4 * CHANNELS];
            self.0.write(address, &[CHANNEL_0])?;
            self.0.read(address, &mut registers)?;
            for (count, registers) in counts.iter_mut().zip(registers.as_chunks().0) {
                let [_, _, low, high] = *registers;
                *count = u16::from_le_bytes([low, high]);
            }
        }
        Ok(counts)
    }
}

impl<B: Bus> Servos for ServoChips<B> {
    /// Neighbouring channels share a write, so a leg frame takes four. An
    /// error does not keep the other writes from being tried.
    fn write(&mut self, pulses: &[Pulse]) -> io::Result<()> {
        let mut pulses = pulses.to_vec();
        pulses.sort_by_key(|&(channel, _)| channel);
        let mut result = Ok(());
        for block in pulses.chunk_by(|&(a, _), &(b, _)| b == a + 1 && !usize::from(b).is_multiple_of(CHANNELS)) {
            let first = usize::from(block[0].0);
            let Some(&address) = ADDRESSES.get(first / CHANNELS) else {
                result = result.and(Err(io::Error::other(format!("no servo channel {first}"))));
                continue;
            };
            let mut data = vec![CHANNEL_0 + 4 * (first % CHANNELS) as u8];
            for (_, count) in block {
                // The "off" count of 4096 also works as "always off".
                data.extend([0, 0]);
                data.extend(count.to_le_bytes());
            }
            // Once more, because the last frame before a pause or relaxing is
            // not followed by another one that would correct it.
            let written = self.0.write(address, &data).or_else(|_| self.0.write(address, &data));
            result = result.and(written);
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Log {
        writes: Vec<(u8, Vec<u8>)>,
        failures: usize,
    }

    impl Bus for Log {
        fn write(&mut self, address: u8, data: &[u8]) -> io::Result<()> {
            if self.failures > 0 {
                self.failures -= 1;
                return Err(io::Error::other("failed"));
            }
            self.writes.push((address, data.to_vec()));
            Ok(())
        }

        fn read(&mut self, _: u8, _: &mut [u8]) -> io::Result<()> {
            unreachable!()
        }
    }

    #[test]
    fn blocks() {
        let mut chips = ServoChips(Log::default());
        chips.write(&[(17, 0x123), (15, 4096), (16, 2), (14, 0x0fff), (31, 7)]).unwrap();
        let expected = [
            (0x41, vec![0x06 + 56, 0, 0, 0xff, 0x0f, 0, 0, 0x00, 0x10]),
            (0x40, vec![0x06, 0, 0, 2, 0, 0, 0, 0x23, 0x01]),
            (0x40, vec![0x06 + 60, 0, 0, 7, 0]),
        ];
        assert_eq!(chips.0.writes, expected);
    }

    #[test]
    fn failed_writes() {
        let mut chips = ServoChips(Log { failures: 1, ..Log::default() });
        chips.write(&[(0, 1), (16, 1)]).unwrap();
        assert_eq!(chips.0.writes.len(), 2);

        // The second block is still written.
        let mut chips = ServoChips(Log { failures: 2, ..Log::default() });
        chips.write(&[(0, 1), (16, 1)]).unwrap_err();
        assert_eq!(chips.0.writes.len(), 1);
    }
}
