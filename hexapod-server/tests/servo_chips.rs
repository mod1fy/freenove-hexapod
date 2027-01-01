//! Writes the recorded movements to simulated servo chips. On the robot,
//! `examples/check_robot.rs` does the same with the real ones.

mod common;

use std::io;
use std::sync::{Arc, Mutex};

use hexapod_server::hardware::Servos;
use hexapod_server::hardware::i2c::Bus;
use hexapod_server::hardware::pca9685::ServoChips;
use hexapod_server::motion::servo;

/// Two PCA9685: `0x40` and `0x41`.
#[derive(Clone)]
struct Chips(Arc<Mutex<State>>);

struct State {
    registers: [[u8; 256]; 2],
    selected: [u8; 2],
    writes: usize,
}

const MODE1: usize = 0;
const PRESCALE: usize = 0xfe;

impl Chips {
    fn new() -> Self {
        let mut registers = [0; 256];
        registers[MODE1] = 0x11; // asleep
        registers[PRESCALE] = 0x1e;
        Self(Arc::new(Mutex::new(State { registers: [registers; 2], selected: [0; 2], writes: 0 })))
    }
}

impl Bus for Chips {
    fn write(&mut self, address: u8, data: &[u8]) -> io::Result<()> {
        let mut state = self.0.lock().unwrap();
        state.writes += 1;
        let chip = usize::from(address - 0x40);
        state.selected[chip] = data[0];
        let registers = &mut state.registers[chip];
        let increment = registers[MODE1] & 0x20 != 0;
        for (index, &value) in data[1..].iter().enumerate() {
            let register = usize::from(data[0]) + if increment { index } else { 0 };
            match register {
                // Writing 1 to the restart bit clears it.
                MODE1 => registers[MODE1] = value & 0x7f,
                PRESCALE if registers[MODE1] & 0x10 == 0 => {}
                _ => registers[register] = value,
            }
        }
        Ok(())
    }

    fn read(&mut self, address: u8, data: &mut [u8]) -> io::Result<()> {
        let state = self.0.lock().unwrap();
        let chip = usize::from(address - 0x40);
        let increment = state.registers[chip][MODE1] & 0x20 != 0;
        for (index, value) in data.iter_mut().enumerate() {
            let register = usize::from(state.selected[chip]) + if increment { index } else { 0 };
            *value = state.registers[chip][register];
        }
        Ok(())
    }
}

#[test]
fn start() {
    let chips = Chips::new();
    ServoChips::new(chips.clone()).unwrap();
    for registers in chips.0.lock().unwrap().registers {
        assert_eq!(registers[PRESCALE], 121);
        assert_eq!(registers[MODE1] & 0x10, 0, "still asleep");
    }
}

#[test]
fn recorded_movements() {
    let chips = Chips::new();
    let mut servos = ServoChips::new(chips.clone()).unwrap();
    let before = chips.0.lock().unwrap().writes;
    let mut frames = 0;
    common::check_registers(&mut servos, |_| {
        frames += 1;
        true
    })
    .unwrap();
    assert!(frames > 6000, "only {frames} frames");
    // Issue 14: 4 block writes per frame and one to read each chip, not 72.
    assert!(chips.0.lock().unwrap().writes - before <= frames * (4 + 2));
}

#[test]
fn relax() {
    let chips = Chips::new();
    let mut servos = ServoChips::new(chips.clone()).unwrap();
    servos.write(&servo::RELAX_CHANNELS.map(|channel| (channel as u8, servo::OFF)).collect::<Vec<_>>()).unwrap();
    for (channel, count) in servos.read_back().unwrap().into_iter().enumerate() {
        assert_eq!(count, if channel < 8 { 0 } else { 4096 }, "channel {channel}");
    }
}
