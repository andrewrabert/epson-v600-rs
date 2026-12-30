//! The typed edge to the appliance's scanimage command, which drives the scanner, writes a
//! scan and its thumbnail into the archive, and leaves a preview of the bed behind.

use std::io;
use std::path::PathBuf;
use std::process::Stdio;
use std::time::Duration;

use epson_v600::scan::{ScanName, ScanNameError};
use epson_v600::scanner::{Resolution, ScanSettings};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scanimage {
    command: PathBuf,
    /// The longest a pass of the scanner may take.
    timeout_secs: u64,
    /// The resolution a preview is scanned at, whatever the settings ask for.
    preview_resolution: Resolution,
    /// The file the command leaves its preview of the bed in.
    preview: PathBuf,
}

#[derive(Debug, thiserror::Error)]
pub enum ScanimageError {
    #[error("cannot run {}: {source}", command.display())]
    Run { command: PathBuf, source: io::Error },
    #[error("the scanner took longer than {0:?}")]
    TimedOut(Duration),
    #[error("scanimage failed ({status}): {stderr}")]
    Failed {
        status: std::process::ExitStatus,
        stderr: String,
    },
    #[error("scanimage reported no scan: {0}")]
    Report(#[from] serde_json::Error),
    #[error("scanimage reported a scan that is not in the archive: {}", .0.display())]
    Unarchived(PathBuf),
    #[error("scanimage reported a scan with an unusable name: {0}")]
    Named(#[from] ScanNameError),
    #[error("preview: {0}")]
    Preview(io::Error),
}

/// What a pass of the scanner is for.
enum Pass {
    Scan,
    Preview,
}

/// What the command prints once a scan is in the archive.
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Report {
    scan_path: PathBuf,
}

impl Scanimage {
    /// Scans into the archive and names the scan made.
    pub async fn scan(&self, settings: &ScanSettings) -> Result<ScanName, ScanimageError> {
        let report: Report = serde_json::from_slice(&self.pass(settings, Pass::Scan).await?)?;
        let name = report.scan_path.file_name().and_then(|name| name.to_str());
        match name {
            Some(name) => Ok(name.parse()?),
            None => Err(ScanimageError::Unarchived(report.scan_path)),
        }
    }

    /// Scans a new preview of the bed.
    pub async fn preview(&self, settings: &ScanSettings) -> Result<(), ScanimageError> {
        self.pass(settings, Pass::Preview).await.map(drop)
    }

    /// The preview the last pass left, a JPEG, if one is kept.
    pub async fn preview_image(&self) -> Result<Option<Vec<u8>>, ScanimageError> {
        match tokio::fs::read(&self.preview).await {
            Ok(image) => Ok(Some(image)),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(ScanimageError::Preview(error)),
        }
    }

    pub async fn clear_preview(&self) -> Result<(), ScanimageError> {
        match tokio::fs::remove_file(&self.preview).await {
            Err(error) if error.kind() != io::ErrorKind::NotFound => Err(ScanimageError::Preview(error)),
            _ => Ok(()),
        }
    }

    /// Runs the command for one pass of the scanner and returns what it printed.
    async fn pass(&self, settings: &ScanSettings, pass: Pass) -> Result<Vec<u8>, ScanimageError> {
        let area = settings.area;
        let mut command = tokio::process::Command::new(&self.command);
        command
            .args(["--source", &area.source().to_string()])
            .args(["-l", &area.left().to_string()])
            .args(["-t", &area.top().to_string()])
            .args(["-x", &area.width().to_string()])
            .args(["-y", &area.height().to_string()])
            .args(["--mode", &settings.mode.to_string()])
            .args(["--depth", &settings.depth.to_string()])
            .args(["--format", &settings.format.to_string()])
            .args(["--gamma-correction", &settings.gamma_correction.to_string()])
            .args(["--color-correction", &settings.color_correction.to_string()])
            .args(["--color-space", &settings.color_space.to_string()]);
        match pass {
            // The command names the scan itself; it only needs to be told to keep one.
            Pass::Scan => command.args(["--resolution", &settings.resolution.to_string(), "-o", "output"]),
            Pass::Preview => {
                command.args(["--resolution", &self.preview_resolution.to_string(), "--preview"])
            }
        };
        tracing::info!("running {:?}", command.as_std());

        let timeout = Duration::from_secs(self.timeout_secs);
        let output = command.stdin(Stdio::null()).kill_on_drop(true).output();
        let output = tokio::time::timeout(timeout, output)
            .await
            .map_err(|_| ScanimageError::TimedOut(timeout))?
            .map_err(|source| ScanimageError::Run {
                command: self.command.clone(),
                source,
            })?;
        match output.status.success() {
            true => Ok(output.stdout),
            false => Err(ScanimageError::Failed {
                status: output.status,
                stderr: String::from_utf8_lossy(&output.stderr).trim().to_owned(),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::os::unix::fs::PermissionsExt;

    use epson_v600::scanner::{Format, ScanArea, Source};

    use super::*;

    /// A stand-in for the command that records its arguments and prints `report`.
    fn scanimage(dir: &tempfile::TempDir, report: &str, exit: i32) -> Scanimage {
        let command = dir.path().join("scanimage");
        let args = dir.path().join("args");
        let script = format!(
            "#!/bin/sh\nprintf '%s\\n' \"$@\" > '{}'\necho '{report}'\necho broken >&2\nexit {exit}\n",
            args.display()
        );
        std::fs::write(&command, script).unwrap();
        std::fs::set_permissions(&command, std::fs::Permissions::from_mode(0o755)).unwrap();
        Scanimage {
            command,
            timeout_secs: 5,
            preview_resolution: Resolution::Dpi200,
            preview: dir.path().join("preview.jpg"),
        }
    }

    fn args(dir: &tempfile::TempDir) -> Vec<String> {
        let args = std::fs::read_to_string(dir.path().join("args")).unwrap();
        args.lines().map(str::to_owned).collect()
    }

    #[tokio::test]
    async fn a_scan_is_asked_for_in_the_scanners_words_and_named_by_the_command() {
        let dir = tempfile::tempdir().unwrap();
        let scanimage = scanimage(
            &dir,
            r#"{"scanPath": "/data/scans/scan_1.jxl", "previewPath": "/p"}"#,
            0,
        );
        let settings = ScanSettings {
            area: ScanArea::clamped(Source::TransparencyUnit, 1.5, 2.0, 30.0, 40.25),
            format: Format::JpegXl,
            ..ScanSettings::default()
        };

        let name = scanimage.scan(&settings).await.unwrap();

        assert_eq!(name.as_str(), "scan_1.jxl");
        assert_eq!(
            args(&dir),
            [
                "--source",
                "Transparency Unit",
                "-l",
                "1.5",
                "-t",
                "2",
                "-x",
                "30",
                "-y",
                "40.25",
                "--mode",
                "Color",
                "--depth",
                "8",
                "--format",
                "jpeg-xl",
                "--gamma-correction",
                "2.2",
                "--color-correction",
                "yes",
                "--color-space",
                "sRGB IEC61966-2.1",
                "--resolution",
                "400",
                "-o",
                "output",
            ]
        );
    }

    #[tokio::test]
    async fn a_preview_is_scanned_at_the_preview_resolution_and_keeps_no_scan() {
        let dir = tempfile::tempdir().unwrap();
        let scanimage = scanimage(&dir, "{}", 0);

        scanimage.preview(&ScanSettings::default()).await.unwrap();

        let args = args(&dir);
        assert_eq!(args[args.len() - 3..], ["--resolution", "200", "--preview"]);
    }

    #[tokio::test]
    async fn a_failed_pass_says_what_the_command_said() {
        let dir = tempfile::tempdir().unwrap();
        let scanimage = scanimage(&dir, "{}", 3);

        let failed = scanimage.scan(&ScanSettings::default()).await;

        assert!(matches!(failed, Err(ScanimageError::Failed { stderr, .. }) if stderr == "broken"));
    }

    #[tokio::test]
    async fn a_preview_is_kept_until_it_is_cleared() {
        let dir = tempfile::tempdir().unwrap();
        let scanimage = scanimage(&dir, "{}", 0);
        assert_eq!(scanimage.preview_image().await.unwrap(), None);

        std::fs::write(&scanimage.preview, b"jpeg").unwrap();
        assert_eq!(
            scanimage.preview_image().await.unwrap().as_deref(),
            Some(&b"jpeg"[..])
        );

        scanimage.clear_preview().await.unwrap();
        scanimage.clear_preview().await.unwrap();
        assert_eq!(scanimage.preview_image().await.unwrap(), None);
    }
}
