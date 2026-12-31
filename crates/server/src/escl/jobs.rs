//! In-memory eSCL scan job lifecycle management.

use std::collections::VecDeque;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use crate::escl::xml::{EsclScanSettings, JobStatusSnapshot};

/// Unstarted pending jobs expire after this duration so abandoned clients never block the scanner.
const PENDING_JOB_TTL: Duration = Duration::from_secs(120);

/// Maximum number of jobs retained in history for `GET /{root}/ScannerStatus`.
const MAX_RETAINED_JOBS: usize = 32;

static JOB_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobState {
    Pending,
    Processing,
    Completed,
    Canceled,
    Aborted,
}

impl JobState {
    fn as_escl(self) -> &'static str {
        match self {
            Self::Pending => "Pending",
            Self::Processing => "Processing",
            Self::Completed => "Completed",
            Self::Canceled => "Canceled",
            Self::Aborted => "Aborted",
        }
    }

    fn is_terminal(self) -> bool {
        matches!(self, Self::Completed | Self::Canceled | Self::Aborted)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobReason {
    None,
    JobScanning,
    JobCompletedSuccessfully,
    JobCanceledByUser,
    JobTimedOut,
    AbortedBySystem,
}

impl JobReason {
    fn as_escl(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::JobScanning => "JobScanning",
            Self::JobCompletedSuccessfully => "JobCompletedSuccessfully",
            Self::JobCanceledByUser => "JobCanceledByUser",
            Self::JobTimedOut => "JobTimedOut",
            Self::AbortedBySystem => "AbortedBySystem",
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum JobError {
    #[error("scanner is busy with another scan")]
    Busy,
    #[error("scan job not found")]
    NotFound,
    #[error("no more documents in scan job")]
    NoMoreDocuments,
}

struct JobRecord {
    id: String,
    root: &'static str,
    settings: EsclScanSettings,
    state: JobState,
    reason: JobReason,
    images_completed: u32,
    images_to_transfer: u32,
    active_pass_id: Option<u64>,
    updated_at: Instant,
}

impl JobRecord {
    fn snapshot(&self, now: Instant) -> JobStatusSnapshot {
        JobStatusSnapshot {
            job_uri: format!("/{}/ScanJobs/{}", self.root, self.id),
            job_uuid: self.id.clone(),
            age_secs: now.saturating_duration_since(self.updated_at).as_secs(),
            images_completed: self.images_completed,
            images_to_transfer: self.images_to_transfer,
            state: self.state.as_escl(),
            reason: self.reason.as_escl(),
        }
    }
}

#[derive(Default)]
pub struct JobStore {
    inner: Mutex<VecDeque<JobRecord>>,
}

impl JobStore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a new `Pending` eSCL job, rejecting with [`JobError::Busy`] if the scanner
    /// is currently busy or another eSCL job is actively processing.
    pub fn create_job(
        &self,
        root: &'static str,
        settings: EsclScanSettings,
        scanner_busy: bool,
    ) -> Result<String, JobError> {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        let now = Instant::now();
        reap_expired(&mut jobs, now);

        if scanner_busy || jobs.iter().any(|j| j.state == JobState::Processing) {
            return Err(JobError::Busy);
        }

        let id = new_job_uuid();
        jobs.push_front(JobRecord {
            id: id.clone(),
            root,
            settings,
            state: JobState::Pending,
            reason: JobReason::None,
            images_completed: 0,
            images_to_transfer: 1,
            active_pass_id: None,
            updated_at: now,
        });
        trim_history(&mut jobs);
        Ok(id)
    }

    /// Transition a `Pending` job to `Processing` when `GET /{root}/ScanJobs/{id}/NextDocument`
    /// is called. Returns `NoMoreDocuments` (HTTP 404) once the platen page has already been
    /// delivered, per eSCL single-page flatbed semantics.
    pub fn begin_transfer(&self, root: &'static str, id: &str) -> Result<EsclScanSettings, JobError> {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        let now = Instant::now();
        reap_expired(&mut jobs, now);

        let Some(job) = jobs.iter_mut().find(|j| j.root == root && j.id == id) else {
            return Err(JobError::NotFound);
        };

        match job.state {
            JobState::Pending if job.images_to_transfer > 0 => {
                job.state = JobState::Processing;
                job.reason = JobReason::JobScanning;
                job.updated_at = now;
                Ok(job.settings.clone())
            }
            JobState::Processing => Err(JobError::Busy),
            JobState::Pending | JobState::Completed | JobState::Canceled | JobState::Aborted => {
                Err(JobError::NoMoreDocuments)
            }
        }
    }

    /// Revert a `Processing` job back to `Pending` if the hardware lock was contested at
    /// `start_stream_scan` time so the client can retry after receiving `503`.
    pub fn revert_to_pending(&self, root: &'static str, id: &str) {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        if let Some(job) = jobs.iter_mut().find(|j| j.root == root && j.id == id)
            && job.state == JobState::Processing
        {
            job.state = JobState::Pending;
            job.reason = JobReason::None;
            job.active_pass_id = None;
            job.updated_at = Instant::now();
        }
    }

    /// Associate the underlying `Scanner` pass ID with a `Processing` job so `DELETE` can cancel it.
    pub fn attach_pass_id(&self, root: &'static str, id: &str, pass_id: u64) {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        if let Some(job) = jobs.iter_mut().find(|j| j.root == root && j.id == id) {
            job.active_pass_id = Some(pass_id);
        }
    }

    /// Mark a job as `Completed`, `Canceled`, or `Aborted` once streaming finishes.
    pub fn finish_transfer(&self, root: &'static str, id: &str, outcome: Result<(), bool>) {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        if let Some(job) = jobs.iter_mut().find(|j| j.root == root && j.id == id) {
            job.active_pass_id = None;
            job.images_to_transfer = 0;
            job.updated_at = Instant::now();
            match outcome {
                Ok(()) => {
                    job.images_completed = 1;
                    job.state = JobState::Completed;
                    job.reason = JobReason::JobCompletedSuccessfully;
                }
                Err(true) => {
                    job.state = JobState::Canceled;
                    job.reason = JobReason::JobCanceledByUser;
                }
                Err(false) => {
                    if job.state != JobState::Canceled {
                        job.state = JobState::Aborted;
                        job.reason = JobReason::AbortedBySystem;
                    }
                }
            }
        }
    }

    /// Cancel a job (`DELETE /{root}/ScanJobs/{id}`), returning its active `Scanner` pass ID
    /// if a hardware pass needs to be cancelled.
    pub fn cancel_job(&self, root: &'static str, id: &str) -> Result<Option<u64>, JobError> {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        let now = Instant::now();
        reap_expired(&mut jobs, now);

        let Some(job) = jobs.iter_mut().find(|j| j.root == root && j.id == id) else {
            return Err(JobError::NotFound);
        };

        let pass_id = job.active_pass_id.take();
        if !job.state.is_terminal() {
            job.state = JobState::Canceled;
            job.reason = JobReason::JobCanceledByUser;
            job.images_to_transfer = 0;
            job.updated_at = now;
        }
        Ok(pass_id)
    }

    /// Snapshot all jobs belonging to `root` for `GET /{root}/ScannerStatus`.
    pub fn snapshots(&self, root: &'static str) -> Vec<JobStatusSnapshot> {
        let mut jobs = self.inner.lock().expect("eSCL job store mutex poisoned");
        let now = Instant::now();
        reap_expired(&mut jobs, now);
        jobs.iter()
            .filter(|j| j.root == root)
            .map(|j| j.snapshot(now))
            .collect()
    }
}

fn reap_expired(jobs: &mut VecDeque<JobRecord>, now: Instant) {
    for job in jobs.iter_mut() {
        if job.state == JobState::Pending && now.saturating_duration_since(job.updated_at) >= PENDING_JOB_TTL
        {
            job.state = JobState::Aborted;
            job.reason = JobReason::JobTimedOut;
            job.images_to_transfer = 0;
            job.updated_at = now;
        }
    }
}

fn trim_history(jobs: &mut VecDeque<JobRecord>) {
    while jobs.len() > MAX_RETAINED_JOBS {
        if let Some(pos) = jobs.iter().rposition(|j| j.state.is_terminal()) {
            jobs.remove(pos);
        } else {
            break;
        }
    }
}

/// Generate a unique RFC 4122 v4-formatted UUID string for a scan job.
fn new_job_uuid() -> String {
    let seq = JOB_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    let pid = u64::from(std::process::id());
    let hi = splitmix64(nanos ^ (pid << 32) ^ seq.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let lo = splitmix64(hi ^ seq ^ 0xBF58_476D_1CE4_E5B9);
    format_uuid_v4(hi, lo)
}

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

pub(crate) fn format_uuid_v4(hi: u64, lo: u64) -> String {
    let mut b = [0u8; 16];
    b[..8].copy_from_slice(&hi.to_be_bytes());
    b[8..].copy_from_slice(&lo.to_be_bytes());
    // RFC 4122 version 4 & variant 1 bits.
    b[6] = (b[6] & 0x0F) | 0x40;
    b[8] = (b[8] & 0x3F) | 0x80;
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]
    )
}
