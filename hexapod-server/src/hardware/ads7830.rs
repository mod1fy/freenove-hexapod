//! The ADS7830 chip that measures the battery voltages.

use std::io;

use super::Battery;
use super::i2c::Bus;

const ADDRESS: u8 = 0x48;
/// Commands that select channels 0 and 4.
const SELECT: [u8; 2] = [0x84, 0xa4];

/// How often to look for two equal readings in a row.
const ATTEMPTS: usize = 10;

pub struct BatterySensor<B>(pub B);

impl<B: Bus> Battery for BatterySensor<B> {
    fn read(&mut self) -> io::Result<[u8; 2]> {
        Ok([self.channel(SELECT[0])?, self.channel(SELECT[1])?])
    }
}

impl<B: Bus> BatterySensor<B> {
    fn channel(&mut self, select: u8) -> io::Result<u8> {
        self.0.write(ADDRESS, &[select])?;
        let mut value = 0;
        for _ in 0..ATTEMPTS {
            let first = self.byte()?;
            value = self.byte()?;
            if first == value {
                break;
            }
        }
        // Python tries forever. A voltage that changes all the time is still
        // better than none.
        Ok(value)
    }

    fn byte(&mut self) -> io::Result<u8> {
        let mut data = [0];
        self.0.read(ADDRESS, &mut data)?;
        Ok(data[0])
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use super::*;

    struct Readings {
        selected: Vec<u8>,
        values: VecDeque<u8>,
    }

    impl Bus for Readings {
        fn write(&mut self, address: u8, data: &[u8]) -> io::Result<()> {
            assert_eq!(address, 0x48);
            self.selected.extend(data);
            Ok(())
        }

        fn read(&mut self, address: u8, data: &mut [u8]) -> io::Result<()> {
            assert_eq!((address, data.len()), (0x48, 1));
            data[0] = self.values.pop_front().ok_or(io::ErrorKind::TimedOut)?;
            Ok(())
        }
    }

    fn sensor(values: impl IntoIterator<Item = u8>) -> BatterySensor<Readings> {
        BatterySensor(Readings { selected: Vec::new(), values: values.into_iter().collect() })
    }

    #[test]
    fn stable_readings() {
        // Equal values only count within a pair, as in Python.
        let mut battery = sensor([130, 133, 133, 134, 133, 133, 140, 140]);
        assert_eq!(battery.read().unwrap(), [133, 140]);
        assert_eq!(battery.0.selected, [0x84, 0xa4]);
        assert!(battery.0.values.is_empty());
    }

    #[test]
    fn never_stable() {
        let mut battery = sensor([1, 2].repeat(20));
        assert_eq!(battery.read().unwrap(), [2, 2]);
        assert_eq!(battery.0.values.len(), 0);
    }

    #[test]
    fn errors() {
        assert!(sensor([5, 5]).read().is_err());
    }
}
