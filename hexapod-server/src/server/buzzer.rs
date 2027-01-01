use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

use super::errors::ErrorLog;
use crate::hardware::Switch;

const BEEPS: usize = 3;
const BEEP: Duration = Duration::from_millis(150);
const PAUSE: Duration = Duration::from_millis(100);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message {
    /// Turns the buzzer on or off, and ends a warning.
    Set(bool),
    /// Beeps three times. Ignored while already beeping.
    LowBattery,
}

/// Runs until all senders are gone, and leaves the buzzer off.
pub fn run(mut buzzer: Box<dyn Switch>, messages: &Receiver<Message>) {
    let mut errors = ErrorLog::new("buzzer");
    let mut set = |on| {
        errors.check(buzzer.set(on));
    };
    // What the client wants, apart from warnings.
    let mut wanted = false;
    let mut next = messages.recv().ok();
    while let Some(message) = next {
        next = match message {
            Message::Set(on) => {
                wanted = on;
                set(on);
                messages.recv().ok()
            }
            Message::LowBattery => match beep(&mut set, messages) {
                Interrupted::No => {
                    if wanted {
                        set(true);
                    }
                    messages.recv().ok()
                }
                Interrupted::By(message) => Some(message),
                Interrupted::End => None,
            },
        };
    }
    set(false);
}

enum Interrupted {
    No,
    By(Message),
    End,
}

fn beep(set: &mut impl FnMut(bool), messages: &Receiver<Message>) -> Interrupted {
    for _ in 0..BEEPS {
        for (on, duration) in [(true, BEEP), (false, PAUSE)] {
            set(on);
            let end = Instant::now() + duration;
            loop {
                match messages.recv_timeout(end.saturating_duration_since(Instant::now())) {
                    Ok(Message::LowBattery) => {}
                    Ok(message) => return Interrupted::By(message),
                    Err(RecvTimeoutError::Timeout) => break,
                    Err(RecvTimeoutError::Disconnected) => return Interrupted::End,
                }
            }
        }
    }
    Interrupted::No
}
