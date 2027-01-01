use std::io::{self, Write};
use std::net::TcpStream;
use std::sync::{Condvar, Mutex};
use std::thread;
use std::time::Duration;

use socket2::SockRef;

use super::errors::ErrorLog;
use super::port::Port;
use crate::hardware::Camera;

/// Limits how many frames wait inside the system: a slow client should skip
/// frames, not watch old ones.
const SEND_BUFFER: usize = 64 * 1024;

const CHECK_CLIENT: Duration = Duration::from_millis(500);
const RETRY_CAMERA: Duration = Duration::from_secs(1);

/// Serves video clients until the port is closed.
pub fn serve(port: &Port, mut camera: Box<dyn Camera>) {
    port.serve_each(|stream| {
        eprintln!("video client connected");
        let latest = Latest::default();
        let error = thread::scope(|scope| {
            scope.spawn(|| capture(camera.as_mut(), &latest));
            let result = send(stream, &latest);
            latest.stop();
            result.unwrap_err()
        });
        eprintln!("video client gone: {error}");
    });
}

/// The newest frame that was not sent yet.
#[derive(Default)]
struct Latest {
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Default)]
struct State {
    frame: Option<Vec<u8>>,
    stopped: bool,
}

impl Latest {
    fn put(&self, frame: Vec<u8>) {
        self.state.lock().unwrap().frame = Some(frame);
        self.changed.notify_all();
    }

    fn take(&self, timeout: Duration) -> Option<Vec<u8>> {
        let state = self.state.lock().unwrap();
        self.changed.wait_timeout_while(state, timeout, |state| state.frame.is_none()).unwrap().0.frame.take()
    }

    fn stop(&self) {
        self.state.lock().unwrap().stopped = true;
        self.changed.notify_all();
    }

    fn is_stopped(&self) -> bool {
        self.state.lock().unwrap().stopped
    }

    /// Waits, but not longer than until `stop()`.
    fn pause(&self, duration: Duration) {
        let state = self.state.lock().unwrap();
        let _ = self.changed.wait_timeout_while(state, duration, |state| !state.stopped).unwrap();
    }
}

fn capture(camera: &mut dyn Camera, latest: &Latest) {
    let mut errors = ErrorLog::new("camera");
    while !latest.is_stopped() {
        if errors.check(camera.start()).is_some() {
            while !latest.is_stopped() {
                let Some(frame) = errors.check(camera.frame()) else { break };
                latest.put(frame);
            }
        }
        camera.stop();
        latest.pause(RETRY_CAMERA);
    }
}

/// Sends frames until the client has gone.
fn send(mut stream: &TcpStream, latest: &Latest) -> io::Result<()> {
    SockRef::from(stream).set_send_buffer_size(SEND_BUFFER)?;
    loop {
        match latest.take(CHECK_CLIENT) {
            Some(frame) => {
                let length = u32::try_from(frame.len()).map_err(io::Error::other)?;
                stream.write_all(&length.to_le_bytes())?;
                stream.write_all(&frame)?;
            }
            // Without frames to send, this is the only way to notice.
            None => check_connected(stream)?,
        }
    }
}

fn check_connected(stream: &TcpStream) -> io::Result<()> {
    stream.set_nonblocking(true)?;
    let result = stream.peek(&mut [0]);
    stream.set_nonblocking(false)?;
    match result {
        Ok(0) => Err(io::ErrorKind::UnexpectedEof.into()),
        Err(error) if error.kind() != io::ErrorKind::WouldBlock => Err(error),
        _ => Ok(()),
    }
}
