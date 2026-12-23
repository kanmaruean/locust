//! Full paths as people write them, on Windows too.

use std::io;
use std::path::{Path, PathBuf};

/// The full path of a file that is there, with links followed. One file always gets one path.
///
/// On Windows `fs::canonicalize` answers `\\?\C:\graphs\a.json`, which people do not recognise and
/// the command prompt can't start in, so this answers `C:\graphs\a.json`.
pub fn canonicalize(path: &Path) -> io::Result<PathBuf> {
    let full = std::fs::canonicalize(path)?;
    let plain = full
        .to_str()
        .filter(|_| cfg!(windows))
        .and_then(plain)
        .map(PathBuf::from);
    Ok(plain.unwrap_or(full))
}

/// A `\\?\` path without that prefix: `C:\a` for `\\?\C:\a`, and `\\server\share\a` for
/// `\\?\UNC\server\share\a`. `None` where only the long form names the file: too long, or with a
/// name that ordinary paths change (`a.` is read as `a`) or keep for a device (`nul`).
fn plain(path: &str) -> Option<String> {
    /// Longest ordinary path, in UTF-16 units. Windows counts to 260 with the zero at the end.
    const LONGEST: usize = 259;
    let rest = path.strip_prefix(r"\\?\")?;
    let (short, names) = if let Some(share) = rest.strip_prefix(r"UNC\") {
        (format!(r"\\{share}"), share)
    } else {
        let names = rest.get(1..)?.strip_prefix(r":\")?;
        if !rest.starts_with(|c: char| c.is_ascii_alphabetic()) {
            return None;
        }
        (rest.to_string(), names)
    };
    let same = short.encode_utf16().count() <= LONGEST
        && (names.is_empty() || names.split('\\').all(is_ordinary));
    same.then_some(short)
}

/// Does this name mean the same in an ordinary path as after `\\?\`?
fn is_ordinary(name: &str) -> bool {
    let stem = name
        .split(['.', ':'])
        .next()
        .unwrap_or(name)
        .trim_end()
        .to_uppercase();
    let numbered = ["COM", "LPT"].iter().any(|port| {
        stem.strip_prefix(port).is_some_and(|n| {
            n.chars().count() == 1 && n.contains(|c: char| c.is_ascii_digit() || "¹²³".contains(c))
        })
    });
    let device =
        numbered || ["CON", "PRN", "AUX", "NUL", "CONIN$", "CONOUT$"].contains(&stem.as_str());
    !name.is_empty() && !device && !name.contains('/') && !name.ends_with(['.', ' '])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drives_and_shares_lose_the_prefix() {
        for (long, short) in [
            (r"\\?\C:\graphs\my tower.json", r"C:\graphs\my tower.json"),
            (r"\\?\d:\", r"d:\"),
            (r"\\?\UNC\server\share\a.json", r"\\server\share\a.json"),
            (
                r"\\?\C:\console\com10\nullable.json",
                r"C:\console\com10\nullable.json",
            ),
            (r"\\?\C:\กราฟ\é.json", r"C:\กราฟ\é.json"),
        ] {
            assert_eq!(plain(long).as_deref(), Some(short));
        }
    }

    /// Two files must never get one path.
    #[test]
    fn paths_that_would_name_another_file_stay_as_they_are() {
        for long in [
            r"\\?\C:\graphs\a.json.",
            r"\\?\C:\graphs \a.json",
            r"\\?\C:\graphs\nul.json",
            r"\\?\C:\Com1\a.json",
            r"\\?\C:\lpt².json",
            r"\\?\C:\a/b.json",
            r"\\?\Volume{b75e2c83-0000-0000-0000-602f00000000}\a.json",
            r"\\?\กC:\a.json",
            r"C:\a.json",
            "/graphs/a.json",
        ] {
            assert_eq!(plain(long), None, "{long}");
        }
        let long = |n: usize| format!(r"\\?\C:\{}", "a".repeat(n));
        assert!(plain(&long(256)).is_some());
        assert!(plain(&long(257)).is_none());
    }

    #[test]
    fn two_spellings_of_a_file_get_one_path() {
        let dir = std::env::temp_dir().join(format!("locust-paths-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("in")).unwrap();
        std::fs::write(dir.join("a.json"), "{}").unwrap();
        std::fs::write(dir.join("b.json"), "{}").unwrap();
        let path = |name: &str| canonicalize(&dir.join(name)).unwrap();
        assert_eq!(path("a.json"), path("in/../a.json"));
        assert_ne!(path("a.json"), path("b.json"));
        assert!(!path("a.json").to_string_lossy().starts_with(r"\\?\"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
