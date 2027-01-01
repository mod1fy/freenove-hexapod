use std::fmt;

/// Longest accepted line in bytes. Real commands are far shorter.
pub const MAX_LINE: usize = 1024;

/// Joins TCP reads into lines, wherever the reads happen to be split.
#[derive(Debug, Default)]
pub struct LineBuffer {
    data: Vec<u8>,
    /// Skipping the rest of a line that was too long.
    discarding: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineError {
    TooLong,
    NotUtf8,
}

impl fmt::Display for LineError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self {
            Self::TooLong => "line too long",
            Self::NotUtf8 => "line is not valid UTF-8",
        })
    }
}

impl std::error::Error for LineError {}

impl LineBuffer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds received bytes and returns the lines they complete. Empty lines
    /// are left out. An error affects only its own line.
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Result<String, LineError>> {
        let mut lines = Vec::new();
        for part in bytes.split_inclusive(|&byte| byte == b'\n') {
            let (content, complete) = match part.strip_suffix(b"\n") {
                Some(content) => (content, true),
                None => (part, false),
            };
            if !self.discarding {
                if self.data.len() + content.len() > MAX_LINE {
                    lines.push(Err(LineError::TooLong));
                    self.data.clear();
                    self.discarding = true;
                } else {
                    self.data.extend_from_slice(content);
                }
            }
            if complete {
                let line = std::mem::take(&mut self.data);
                if !line.is_empty() {
                    lines.push(String::from_utf8(line).map_err(|_| LineError::NotUtf8));
                }
                self.discarding = false;
            }
        }
        lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(text: &str) -> Result<String, LineError> {
        Ok(text.to_owned())
    }

    #[test]
    fn joins_split_reads() {
        let mut buffer = LineBuffer::new();
        assert_eq!(buffer.push(b"CMD_POWER\nCMD_BUZ"), [line("CMD_POWER")]);
        assert_eq!(buffer.push(b"ZER#1"), []);
        assert_eq!(buffer.push(b"\n\nA\nB\n"), [line("CMD_BUZZER#1"), line("A"), line("B")]);
    }

    #[test]
    fn drops_only_the_bad_line() {
        let mut buffer = LineBuffer::new();
        assert_eq!(buffer.push(&[b'x'; MAX_LINE]), []);
        assert_eq!(buffer.push(b"x"), [Err(LineError::TooLong)]);
        assert_eq!(buffer.push(&[b'x'; MAX_LINE * 2]), []);
        assert_eq!(buffer.push(b"x\nA\n"), [line("A")]);
        assert_eq!(buffer.push(b"\xff\nB\n"), [Err(LineError::NotUtf8), line("B")]);
    }
}
