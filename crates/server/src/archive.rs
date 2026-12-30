//! The archive: the scans kept on disk, each beside its thumbnail of the same name.

use std::io;
use std::path::{Path, PathBuf};

use epson_v600::scan::{Scan, ScanName};

#[derive(Debug, Clone)]
pub struct Archive {
    scans: PathBuf,
    thumbnails: PathBuf,
}

#[derive(Debug, thiserror::Error)]
pub enum ArchiveError {
    #[error("scan '{0}' does not exist")]
    Missing(ScanName),
    #[error("a scan named '{0}' already exists")]
    Taken(ScanName),
    #[error("archive: {0}")]
    Io(#[from] io::Error),
}

impl ArchiveError {
    /// What a failure to reach the scan of this name means.
    fn reaching(name: &ScanName, error: io::Error) -> Self {
        match error.kind() {
            io::ErrorKind::NotFound => Self::Missing(name.clone()),
            _ => Self::Io(error),
        }
    }
}

impl Archive {
    pub fn new(scans: PathBuf, thumbnails: PathBuf) -> Self {
        Self { scans, thumbnails }
    }

    pub fn scans_dir(&self) -> &Path {
        &self.scans
    }

    pub fn thumbnails_dir(&self) -> &Path {
        &self.thumbnails
    }

    /// Every scan, newest first. A file whose name is no scan name is not a scan.
    pub async fn scans(&self) -> Result<Vec<Scan>, ArchiveError> {
        let mut scans = Vec::new();
        let mut entries = tokio::fs::read_dir(&self.scans).await?;
        while let Some(entry) = entries.next_entry().await? {
            let metadata = entry.metadata().await?;
            let name = entry.file_name().to_string_lossy().parse::<ScanName>();
            if let (true, Ok(name)) = (metadata.is_file(), name) {
                scans.push(Scan {
                    name,
                    size: metadata.len(),
                    modified: metadata.modified()?.into(),
                });
            }
        }
        scans.sort_by_key(|scan| std::cmp::Reverse(scan.modified));
        Ok(scans)
    }

    pub async fn scan(&self, name: &ScanName) -> Result<Scan, ArchiveError> {
        let metadata = tokio::fs::metadata(self.scans.join(name.as_str()))
            .await
            .map_err(|error| ArchiveError::reaching(name, error))?;
        Ok(Scan {
            name: name.clone(),
            size: metadata.len(),
            modified: metadata.modified()?.into(),
        })
    }

    /// The scan's file, to be read from its start.
    pub async fn open(&self, name: &ScanName) -> Result<tokio::fs::File, ArchiveError> {
        tokio::fs::File::open(self.scans.join(name.as_str()))
            .await
            .map_err(|error| ArchiveError::reaching(name, error))
    }

    /// The scan's thumbnail, a JPEG.
    pub async fn thumbnail(&self, name: &ScanName) -> Result<Vec<u8>, ArchiveError> {
        tokio::fs::read(self.thumbnails.join(name.as_str()))
            .await
            .map_err(|error| ArchiveError::reaching(name, error))
    }

    /// Renames a scan and its thumbnail. A name another scan has is never taken from it.
    pub async fn rename(&self, name: &ScanName, new_name: &ScanName) -> Result<(), ArchiveError> {
        let scan = self.scans.join(name.as_str());
        // A link fails where a rename would overwrite.
        tokio::fs::hard_link(&scan, self.scans.join(new_name.as_str()))
            .await
            .map_err(|error| match error.kind() {
                io::ErrorKind::AlreadyExists => ArchiveError::Taken(new_name.clone()),
                _ => ArchiveError::reaching(name, error),
            })?;
        tokio::fs::remove_file(scan).await?;
        match tokio::fs::rename(
            self.thumbnails.join(name.as_str()),
            self.thumbnails.join(new_name.as_str()),
        )
        .await
        {
            Err(error) if error.kind() != io::ErrorKind::NotFound => Err(error.into()),
            _ => Ok(()),
        }
    }

    /// Deletes a scan and its thumbnail.
    pub async fn remove(&self, name: &ScanName) -> Result<(), ArchiveError> {
        tokio::fs::remove_file(self.scans.join(name.as_str()))
            .await
            .map_err(|error| ArchiveError::reaching(name, error))?;
        match tokio::fs::remove_file(self.thumbnails.join(name.as_str())).await {
            Err(error) if error.kind() != io::ErrorKind::NotFound => Err(error.into()),
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn archive(dir: &tempfile::TempDir) -> Archive {
        let archive = Archive {
            scans: dir.path().join("scans"),
            thumbnails: dir.path().join("thumbnails"),
        };
        std::fs::create_dir_all(&archive.scans).unwrap();
        std::fs::create_dir_all(&archive.thumbnails).unwrap();
        archive
    }

    fn name(name: &str) -> ScanName {
        name.parse().unwrap()
    }

    #[tokio::test]
    async fn a_renamed_scan_takes_its_thumbnail_with_it() {
        let dir = tempfile::tempdir().unwrap();
        let archive = archive(&dir);
        std::fs::write(archive.scans.join("a.tif"), b"scan").unwrap();
        std::fs::write(archive.thumbnails.join("a.tif"), b"thumb").unwrap();

        archive.rename(&name("a.tif"), &name("b.tif")).await.unwrap();

        let scans = archive.scans().await.unwrap();
        assert_eq!(
            scans.iter().map(|scan| scan.name.as_str()).collect::<Vec<_>>(),
            ["b.tif"]
        );
        assert_eq!(scans[0].size, 4);
        assert_eq!(archive.thumbnail(&name("b.tif")).await.unwrap(), b"thumb");
        assert!(matches!(
            archive.thumbnail(&name("a.tif")).await,
            Err(ArchiveError::Missing(_))
        ));
    }

    #[tokio::test]
    async fn a_rename_never_takes_another_scans_name() {
        let dir = tempfile::tempdir().unwrap();
        let archive = archive(&dir);
        std::fs::write(archive.scans.join("a.tif"), b"a").unwrap();
        std::fs::write(archive.scans.join("b.tif"), b"bb").unwrap();

        let taken = archive.rename(&name("a.tif"), &name("b.tif")).await;

        assert!(matches!(taken, Err(ArchiveError::Taken(_))));
        assert_eq!(archive.scan(&name("a.tif")).await.unwrap().size, 1);
        assert_eq!(archive.scan(&name("b.tif")).await.unwrap().size, 2);
    }

    #[tokio::test]
    async fn a_removed_scan_is_gone_with_its_thumbnail() {
        let dir = tempfile::tempdir().unwrap();
        let archive = archive(&dir);
        std::fs::write(archive.scans.join("a.tif"), b"scan").unwrap();
        std::fs::write(archive.thumbnails.join("a.tif"), b"thumb").unwrap();

        archive.remove(&name("a.tif")).await.unwrap();

        assert!(archive.scans().await.unwrap().is_empty());
        assert!(!archive.thumbnails.join("a.tif").exists());
        assert!(matches!(
            archive.remove(&name("a.tif")).await,
            Err(ArchiveError::Missing(_))
        ));
    }
}
