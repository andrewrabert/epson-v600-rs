//! A scan the appliance keeps.

use std::fmt;
use std::str::FromStr;

use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use serde_with::{DeserializeFromStr, SerializeDisplay};

/// The file name of a scan: one path segment, safe on every file system the scans are shared to.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, SerializeDisplay, DeserializeFromStr)]
pub struct ScanName(String);

impl ScanName {
    const ILLEGAL: &[char] = &['/', '\\', '?', '%', '*', ':', '|', '"', '<', '>', ';', '=', '\0'];

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum ScanNameError {
    #[error("a scan name cannot be empty")]
    Empty,
    #[error("a scan name cannot contain '..'")]
    ParentPath,
    #[error("a scan name cannot contain {0:?}")]
    Illegal(char),
}

impl FromStr for ScanName {
    type Err = ScanNameError;

    fn from_str(name: &str) -> Result<Self, Self::Err> {
        if name.is_empty() {
            return Err(ScanNameError::Empty);
        }
        if name.contains("..") {
            return Err(ScanNameError::ParentPath);
        }
        match name.chars().find(|c| Self::ILLEGAL.contains(c)) {
            Some(illegal) => Err(ScanNameError::Illegal(illegal)),
            None => Ok(Self(name.to_owned())),
        }
    }
}

impl fmt::Display for ScanName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Scan {
    pub name: ScanName,
    /// In bytes.
    pub size: u64,
    pub modified: DateTime<Utc>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_name_that_leaves_the_archive_is_refused() {
        assert_eq!("".parse::<ScanName>(), Err(ScanNameError::Empty));
        assert_eq!("..".parse::<ScanName>(), Err(ScanNameError::ParentPath));
        assert_eq!(
            "../etc/passwd".parse::<ScanName>(),
            Err(ScanNameError::ParentPath)
        );
        assert_eq!("/absolute".parse::<ScanName>(), Err(ScanNameError::Illegal('/')));
        assert_eq!(
            "file\0name".parse::<ScanName>(),
            Err(ScanNameError::Illegal('\0'))
        );
    }

    #[test]
    fn an_illegal_character_is_refused() {
        for c in ['/', '\\', '?', '%', '*', ':', '|', '"', '<', '>', ';', '='] {
            assert_eq!(
                format!("scan{c}.jpg").parse::<ScanName>(),
                Err(ScanNameError::Illegal(c))
            );
        }
    }

    #[test]
    fn an_ordinary_name_is_kept_as_typed() {
        for name in ["scan_20220115_211429.jpg", "my scan (1).tif", "photo.jxl"] {
            assert_eq!(name.parse::<ScanName>().unwrap().as_str(), name);
        }
    }
}
