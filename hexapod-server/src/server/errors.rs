use std::fmt::Display;

/// Logs an error that may occur many times a second only when it starts, and
/// again when it is over.
pub struct ErrorLog {
    what: &'static str,
    failing: bool,
}

impl ErrorLog {
    pub fn new(what: &'static str) -> Self {
        Self { what, failing: false }
    }

    pub fn check<T, E: Display>(&mut self, result: Result<T, E>) -> Option<T> {
        match result {
            Ok(value) => {
                if self.failing {
                    eprintln!("{}: working again", self.what);
                }
                self.failing = false;
                Some(value)
            }
            Err(error) => {
                if !self.failing {
                    eprintln!("{}: {error}", self.what);
                }
                self.failing = true;
                None
            }
        }
    }
}
