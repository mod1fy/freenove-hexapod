use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;

use crate::motion::Calibration;

/// `point.txt`, which holds the calibration.
#[derive(Debug, Clone)]
pub struct PointsFile(pub PathBuf);

impl PointsFile {
    pub fn load(&self) -> io::Result<Calibration> {
        let describe = |error: &dyn std::fmt::Display| format!("{}: {error}", self.0.display());
        let text = fs::read_to_string(&self.0).map_err(|e| io::Error::new(e.kind(), describe(&e)))?;
        Calibration::from_text(&text).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, describe(&e)))
    }

    /// Replaces the file in one go, so that a power cut cannot leave half of it.
    pub fn save(&self, text: &str) -> io::Result<()> {
        let mut temporary = self.0.clone().into_os_string();
        temporary.push(".new");
        let mut file = fs::File::create(&temporary)?;
        file.write_all(text.as_bytes())?;
        file.sync_all()?;
        fs::rename(&temporary, &self.0)
    }
}
