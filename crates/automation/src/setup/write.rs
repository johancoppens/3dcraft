//! Reading a tool's configuration file with care, and replacing it whole.
//!
//! A file is read only when it is a plain file no larger than
//! [`MAX_BYTES`] that its owner has not made read-only; anything else
//! (a folder, a pipe, a link to nothing, a loop of links) is refused or
//! fails with why, and is never opened for writing. A symbolic link is
//! followed: the file it points to is written and the link stays a link.
//!
//! Writing: the file is read again and must hold the bytes that were
//! planned; before the first change of an existing file its bytes are
//! copied to `FILE.before-3dcraft` beside it (made new, never overwritten:
//! a copy that is there already holds the file from before 3DCraft first
//! changed it, and is kept); then the new bytes go to a temporary file in
//! the same folder, which is synced and renamed over the file, so a reader
//! sees the old file or the new one, never a part.

use std::ffi::OsString;
use std::fs::{self, File, OpenOptions};
use std::io::{ErrorKind, Read as _, Write as _};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

/// The largest configuration file read: a tool's MCP configuration is a
/// few kilobytes.
pub(super) const MAX_BYTES: u64 = 4 << 20;

/// Why a file is not read.
#[derive(Debug)]
pub(super) enum Problem {
    /// The file is of a kind or a state 3DCraft does not edit.
    Refused(String),
    /// Reading it failed.
    Failed(String),
}

/// A configuration file, read.
#[derive(Debug)]
pub(super) enum Read {
    /// There is no file (nor a link) at that path.
    Missing,
    /// Its bytes, and the file they are in (after a link).
    Bytes { target: PathBuf, bytes: Vec<u8> },
}

pub(super) fn read(file: &Path) -> Result<Read, Problem> {
    let shown = super::printable(&file.display().to_string());
    let link = match fs::symlink_metadata(file) {
        Ok(link) => link,
        Err(e) if e.kind() == ErrorKind::NotFound => return Ok(Read::Missing),
        Err(e) => return Err(Problem::Failed(format!("cannot read {shown}: {e}"))),
    };
    let meta = match fs::metadata(file) {
        Ok(meta) => meta,
        Err(e) if e.kind() == ErrorKind::NotFound => {
            return Err(Problem::Refused(
                "it is a link to a file that does not exist".to_string(),
            ));
        }
        Err(e) => return Err(Problem::Failed(format!("cannot read {shown}: {e}"))),
    };
    if meta.is_dir() {
        return Err(Problem::Refused("it is a folder, not a file".to_string()));
    }
    if !meta.is_file() {
        return Err(Problem::Refused("it is not a plain file".to_string()));
    }
    if meta.len() > MAX_BYTES {
        return Err(Problem::Refused(format!(
            "it is larger than {} MiB",
            MAX_BYTES >> 20
        )));
    }
    if meta.permissions().readonly() {
        return Err(Problem::Refused("it is read-only".to_string()));
    }
    let target = if link.file_type().is_symlink() {
        fs::canonicalize(file)
            .map_err(|e| Problem::Failed(format!("cannot follow the link {shown}: {e}")))?
    } else {
        file.to_path_buf()
    };
    let opened =
        File::open(&target).map_err(|e| Problem::Failed(format!("cannot read {shown}: {e}")))?;
    let mut bytes = Vec::new();
    opened
        .take(MAX_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| Problem::Failed(format!("cannot read {shown}: {e}")))?;
    if u64::try_from(bytes.len()).unwrap_or(u64::MAX) > MAX_BYTES {
        return Err(Problem::Refused(format!(
            "it is larger than {} MiB",
            MAX_BYTES >> 20
        )));
    }
    Ok(Read::Bytes { target, bytes })
}

/// A planned change of one file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Change {
    /// The file as the tool names it.
    pub file: PathBuf,
    /// The file written: `file`, or what its link points to.
    pub target: PathBuf,
    /// Its bytes when planned; `None` when there was no file.
    pub before: Option<Vec<u8>>,
    pub after: Vec<u8>,
}

/// The backup of `target`: `target` with `.before-3dcraft` after its name.
pub(super) fn backup_path(target: &Path) -> Option<PathBuf> {
    let mut name = OsString::from(target.file_name()?);
    name.push(super::BACKUP_SUFFIX);
    Some(target.with_file_name(name))
}

/// Writes `change`; the backup, when the file existed.
pub(super) fn commit(change: &Change) -> Result<Option<PathBuf>, String> {
    let shown = super::printable(&change.file.display().to_string());
    let unchanged = match (read(&change.file), &change.before) {
        (Ok(Read::Missing), None) => true,
        (Ok(Read::Bytes { target, bytes }), Some(before)) => {
            target == change.target && &bytes == before
        }
        (Err(Problem::Refused(why) | Problem::Failed(why)), _) => {
            return Err(format!("{shown}: {why}"));
        }
        _ => false,
    };
    if !unchanged {
        return Err(format!(
            "{shown} changed since it was read; nothing was written: run again"
        ));
    }
    let original = match &change.before {
        None => None,
        Some(_) => {
            Some(fs::metadata(&change.target).map_err(|e| format!("cannot read {shown}: {e}"))?)
        }
    };
    if original.is_some() {
        // Rename needs only the folder's permission; the file's own is
        // asked here, so a file this user may not write is not replaced.
        OpenOptions::new()
            .write(true)
            .open(&change.target)
            .map_err(|e| format!("cannot write {shown}: {e}"))?;
    }
    let backup = match (&change.before, &original) {
        (Some(before), Some(meta)) => Some(backup(&change.target, before, meta)?),
        _ => None,
    };
    replace(&change.target, &change.after, original.as_ref())?;
    Ok(backup)
}

/// Copies `bytes` to the backup of `target`, unless one is there.
fn backup(target: &Path, bytes: &[u8], meta: &fs::Metadata) -> Result<PathBuf, String> {
    let path = backup_path(target).ok_or_else(|| "the file has no name".to_string())?;
    let shown = super::printable(&path.display().to_string());
    match fs::symlink_metadata(&path) {
        // There already: the file from before 3DCraft first changed it.
        Ok(_) => return Ok(path),
        Err(e) if e.kind() == ErrorKind::NotFound => {}
        Err(e) => return Err(format!("cannot make the backup {shown}: {e}")),
    }
    let mut options = OpenOptions::new();
    // create_new: never overwrites, and never follows a link left there.
    options.write(true).create_new(true);
    keep_mode(&mut options, Some(meta));
    let mut file = match options.open(&path) {
        Ok(file) => file,
        Err(e) if e.kind() == ErrorKind::AlreadyExists => return Ok(path),
        Err(e) => return Err(format!("cannot make the backup {shown}: {e}")),
    };
    let written = file.write_all(bytes).and_then(|()| file.sync_all());
    if let Err(e) = written {
        drop(file);
        let _ = fs::remove_file(&path);
        return Err(format!("cannot write the backup {shown}: {e}"));
    }
    Ok(path)
}

/// Replaces `target` by `bytes` through a temporary file beside it, with
/// `original`'s permissions when it had a file.
fn replace(target: &Path, bytes: &[u8], original: Option<&fs::Metadata>) -> Result<(), String> {
    static COUNT: AtomicU32 = AtomicU32::new(0);
    let shown = super::printable(&target.display().to_string());
    let dir = target
        .parent()
        .ok_or_else(|| format!("{shown} has no folder"))?;
    let name = target
        .file_name()
        .ok_or_else(|| format!("{shown} has no name"))?;
    let mut temp_name = OsString::from(".");
    temp_name.push(name);
    temp_name.push(format!(
        ".3dcraft-{}-{}.tmp",
        std::process::id(),
        COUNT.fetch_add(1, Ordering::Relaxed)
    ));
    let temp = dir.join(temp_name);
    let mut options = OpenOptions::new();
    options.write(true).create_new(true);
    keep_mode(&mut options, original);
    let mut file = options
        .open(&temp)
        .map_err(|e| format!("cannot write in the folder of {shown}: {e}"))?;
    let mut written = file.write_all(bytes).and_then(|()| file.sync_all());
    drop(file);
    if written.is_ok()
        && let Some(meta) = original
    {
        written = fs::set_permissions(&temp, meta.permissions());
    }
    if written.is_ok() {
        written = fs::rename(&temp, target);
    }
    if let Err(e) = written {
        let _ = fs::remove_file(&temp);
        return Err(format!("cannot write {shown}: {e}"));
    }
    Ok(())
}

/// Makes `options` create the file with `meta`'s permission bits, so a
/// private file's copy is never readable by others, not even for a moment.
#[cfg(unix)]
fn keep_mode(options: &mut OpenOptions, meta: Option<&fs::Metadata>) {
    use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
    if let Some(meta) = meta {
        options.mode(meta.permissions().mode() & 0o777);
    }
}

#[cfg(not(unix))]
fn keep_mode(_options: &mut OpenOptions, _meta: Option<&fs::Metadata>) {}
