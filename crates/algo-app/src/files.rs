//! Files on the way to where the user wants them.

use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

/// The path a save panel gave, with the extension if it has none.
///
/// Not every panel adds it. Those that do not asked about replacing `tower`, never `tower.json`,
/// so a file of that name is left alone.
pub fn with_extension(mut path: PathBuf, extension: &str) -> Result<PathBuf, String> {
    if path.extension().is_none() {
        path.set_extension(extension);
        if path.exists() {
            let name = path.file_name().unwrap_or_default().to_string_lossy();
            return Err(format!(
                "There is a “{name}” in that folder already. Choose another name, or pick that file to replace it."
            ));
        }
    }
    Ok(path)
}

/// Write the contents of one file to another. `fs::copy` would also copy the mark macOS puts on
/// files from a web view, which makes programs warn about something from the internet.
pub fn copy_contents(from: &Path, to: &Path) -> io::Result<()> {
    io::copy(&mut File::open(from)?, &mut File::create(to)?).map(|_| ())
}

/// A new folder for one export.
pub fn temp_folder() -> io::Result<PathBuf> {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    loop {
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let folder = std::env::temp_dir().join(format!("locust-export-{}-{n}", std::process::id()));
        match create_private(&folder) {
            // Left by an app that was killed and had the same process number.
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {}
            made => return made.map(|()| folder),
        }
    }
}

/// Make a folder that only this user can look into: on Linux, the temporary folder is everyone's.
#[cfg(target_os = "linux")]
fn create_private(folder: &Path) -> io::Result<()> {
    use std::os::unix::fs::DirBuilderExt;
    fs::DirBuilder::new().mode(0o700).create(folder)
}

#[cfg(not(target_os = "linux"))]
fn create_private(folder: &Path) -> io::Result<()> {
    fs::create_dir(folder)
}

/// Remove an export's temporary file and its folder.
pub fn drop_temp(file: &Path) {
    let _ = fs::remove_file(file);
    if let Some(folder) = file.parent() {
        let _ = fs::remove_dir(folder);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_extension_never_replaces_a_file() {
        let folder = temp_folder().unwrap();
        let at = |name: &str| folder.join(name);
        assert_eq!(with_extension(at("tower"), "json"), Ok(at("tower.json")));
        fs::write(at("tower.json"), "mine").unwrap();
        assert!(
            with_extension(at("tower"), "json")
                .unwrap_err()
                .contains("tower.json")
        );
        // The panel asked about this one.
        assert_eq!(
            with_extension(at("tower.json"), "json"),
            Ok(at("tower.json"))
        );
        assert_eq!(with_extension(at("tower.v2"), "json"), Ok(at("tower.v2")));
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn exports_are_copied_and_cleared_away() {
        let (one, two) = (temp_folder().unwrap(), temp_folder().unwrap());
        assert_ne!(one, two);
        #[cfg(target_os = "linux")]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = fs::metadata(&one).unwrap().permissions().mode();
            assert_eq!(mode & 0o777, 0o700);
        }
        let (from, to) = (one.join("export"), two.join("model.glb"));
        fs::write(&from, "new").unwrap();
        fs::write(&to, "older and longer").unwrap();
        copy_contents(&from, &to).unwrap();
        assert_eq!(fs::read_to_string(&to).unwrap(), "new");
        drop_temp(&from);
        drop_temp(&to);
        assert!(!one.exists() && !two.exists());
    }
}
