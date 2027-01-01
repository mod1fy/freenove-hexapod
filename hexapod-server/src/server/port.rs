use std::io;
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::Mutex;
use std::thread;
use std::time::Duration;

use socket2::{SockRef, TcpKeepalive};

use super::LOST_AFTER;

/// A listening port that serves one client at a time. It stays open, so the
/// next client can connect at any time and is served when the current one has
/// gone.
pub struct Port {
    listener: TcpListener,
    address: SocketAddr,
    state: Mutex<State>,
}

#[derive(Default)]
struct State {
    closed: bool,
    client: Option<TcpStream>,
}

impl Port {
    pub fn open(address: SocketAddr) -> io::Result<Self> {
        let listener =
            TcpListener::bind(address).map_err(|error| io::Error::new(error.kind(), format!("{address}: {error}")))?;
        let address = listener.local_addr()?;
        Ok(Self { listener, address, state: Mutex::default() })
    }

    pub fn address(&self) -> SocketAddr {
        self.address
    }

    /// Calls `serve` for one client after another, until [`Self::close`].
    pub fn serve_each(&self, mut serve: impl FnMut(&TcpStream)) {
        loop {
            let accepted = self.listener.accept();
            if self.state.lock().unwrap().closed {
                return;
            }
            let client = accepted.and_then(|(stream, _)| {
                detect_lost_connection(&stream)?;
                Ok((stream.try_clone()?, stream))
            });
            match client {
                Ok((clone, stream)) => {
                    {
                        let mut state = self.state.lock().unwrap();
                        if state.closed {
                            return;
                        }
                        state.client = Some(clone);
                    }
                    serve(&stream);
                    self.state.lock().unwrap().client = None;
                    let _ = stream.shutdown(Shutdown::Both);
                }
                Err(error) => {
                    eprintln!("{}: cannot accept a client: {error}", self.address);
                    thread::sleep(Duration::from_millis(100));
                }
            }
        }
    }

    /// Disconnects the client and unblocks `serve_each`.
    pub fn close(&self) {
        let mut state = self.state.lock().unwrap();
        state.closed = true;
        if let Some(client) = state.client.take() {
            let _ = client.shutdown(Shutdown::Both);
        }
        // On Linux this ends a waiting accept().
        let _ = SockRef::from(&self.listener).shutdown(Shutdown::Both);
    }
}

/// Makes reads and writes fail when the other side has been unreachable for
/// [`LOST_AFTER`]. Keepalive covers an idle connection, the user timeout one
/// with data on its way. Neither needs anything from the client program.
fn detect_lost_connection(stream: &TcpStream) -> io::Result<()> {
    let second = Duration::from_secs(1);
    let retries = LOST_AFTER.as_secs() as u32 - 2;
    let socket = SockRef::from(stream);
    socket.set_tcp_keepalive(&TcpKeepalive::new().with_time(2 * second).with_interval(second).with_retries(retries))?;
    socket.set_tcp_user_timeout(Some(LOST_AFTER))?;
    // Also limits writes when the client is reachable but does not read.
    stream.set_write_timeout(Some(LOST_AFTER))?;
    stream.set_nodelay(true)
}
