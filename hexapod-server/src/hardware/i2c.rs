//! The I2C bus that the servos, the battery sensor and the IMU share.

use std::io;

use i2cdev::core::{I2CMessage, I2CTransfer};
use i2cdev::linux::{LinuxI2CBus, LinuxI2CMessage};

const DEVICE: &str = "/dev/i2c-1";

/// An I2C bus. Every call is one transaction, or one per direction.
pub trait Bus: Send {
    fn write(&mut self, address: u8, data: &[u8]) -> io::Result<()>;
    fn read(&mut self, address: u8, data: &mut [u8]) -> io::Result<()>;
}

/// The bus of the Raspberry Pi. Each part can open its own, because the kernel
/// carries out one transaction at a time.
pub struct PiBus(LinuxI2CBus);

impl PiBus {
    pub fn open() -> io::Result<Self> {
        super::check_board()?;
        let bus = LinuxI2CBus::new(DEVICE).map_err(io::Error::from);
        bus.map(Self).map_err(|error| io::Error::new(error.kind(), format!("{DEVICE}: {error}")))
    }
}

impl Bus for PiBus {
    fn write(&mut self, address: u8, data: &[u8]) -> io::Result<()> {
        let message = LinuxI2CMessage::write(data).with_address(address.into());
        self.0.transfer(&mut [message]).map_err(|error| describe(address, error.into()))?;
        Ok(())
    }

    fn read(&mut self, address: u8, data: &mut [u8]) -> io::Result<()> {
        let message = LinuxI2CMessage::read(data).with_address(address.into());
        self.0.transfer(&mut [message]).map_err(|error| describe(address, error.into()))?;
        Ok(())
    }
}

fn describe(address: u8, error: io::Error) -> io::Error {
    io::Error::new(error.kind(), format!("I2C device {address:#x}: {error}"))
}
