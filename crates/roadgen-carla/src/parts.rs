//! The files a model's file is not whole without.
//!
//! A `.glb` is one file. A `.gltf` may have its vertices in one beside it and its
//! pictures in others, and an `.obj` its colours in an `.mtl` that names pictures of its
//! own. Whoever moves the model has to move those too, and one of them written again is
//! another model.

use std::collections::{BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, SystemTime};
use std::{fs, io};

use sha2::{Digest, Sha256};

use crate::assets::{digest, extension_of, hex};

/// A file another names: how it is named, relative to that one, and where it is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Part {
    /// With `/` between folders, as the file has it but for the signs a URI escapes.
    pub name: String,
    pub path: PathBuf,
}

/// The files a model is in, and which ones they are.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Files {
    /// The digest of the file itself.
    pub own: String,
    /// The digest of the model: of its file alone if that is all of it, and of all of its
    /// files by their names if there are more. One that is not there has a say in it.
    pub whole: String,
    /// What the file names, in the order of their names, whether they are there or not.
    pub parts: Vec<Part>,
}

/// When a file was written and how long it is, if it is there.
pub(crate) type Written = Option<(SystemTime, u64)>;

pub(crate) fn written(path: &Path) -> Written {
    let data = fs::metadata(path).ok()?;
    Some((data.modified().ok()?, data.len()))
}

/// When each of a model's parts was written.
pub(crate) fn parts_written(parts: &[Part]) -> Vec<Written> {
    parts.iter().map(|part| written(&part.path)).collect()
}

/// How long after it was written a file's time is trusted to tell it from one written
/// again. A file's time moves on only with the clock's tick, of some milliseconds, or of
/// seconds on some disks: a file written again within one, to the same length, has the
/// same time and length as the one before it.
const SETTLING: Duration = Duration::from_secs(2);

/// What a model's files were when they were looked at, and when that was.
#[derive(Debug, Clone)]
pub(crate) struct Look {
    own: Written,
    parts: Vec<Written>,
    at: SystemTime,
}

impl Look {
    /// The file's own time is taken before it is read, so that one written meanwhile is
    /// read again; `parts` are those of what was read.
    pub(crate) fn before(path: &Path) -> (Written, SystemTime) {
        (written(path), SystemTime::now())
    }

    pub(crate) fn of((own, at): (Written, SystemTime), parts: &[Part]) -> Look {
        Look {
            own,
            parts: parts_written(parts),
            at,
        }
    }

    /// Whether the file and `parts` are still what they were, as far as can be told: a
    /// file that had been written too short a time before it was looked at may have been
    /// written again since, and is not taken to be.
    pub(crate) fn holds(&self, path: &Path, parts: &[Part]) -> bool {
        let settled = |written: &Written| match written {
            Some((time, _)) => time
                .checked_add(SETTLING)
                .is_some_and(|time| time <= self.at),
            None => true,
        };
        let own = written(path);
        own.is_some()
            && own == self.own
            && parts_written(parts) == self.parts
            && settled(&self.own)
            && self.parts.iter().all(settled)
    }
}

impl Files {
    /// Those of the model whose file has those bytes.
    pub fn of(path: &Path, bytes: &[u8]) -> Files {
        let own = digest(bytes);
        let parts = parts(path, bytes);
        if parts.is_empty() {
            return Files {
                whole: own.clone(),
                own,
                parts,
            };
        }
        let mut whole = Sha256::new();
        whole.update(&own);
        for part in &parts {
            let held = fs::read(&part.path).map_or_else(|_| "missing".to_owned(), |b| digest(&b));
            whole.update(format!("\n{held} {}", part.name));
        }
        Files {
            own,
            whole: hex(&whole.finalize()),
            parts,
        }
    }

    /// Those of the model in a file, which are looked at again only when one of them has
    /// been written since they last were.
    pub fn look(path: &Path) -> io::Result<Arc<Files>> {
        type Seen = HashMap<PathBuf, (Look, Arc<Files>)>;
        static SEEN: OnceLock<Mutex<Seen>> = OnceLock::new();
        let seen = || {
            let seen = SEEN.get_or_init(Mutex::default).lock();
            seen.expect("no thread panicked with it")
        };
        let path = std::path::absolute(path)?;
        let held = seen().get(&path).cloned();
        if let Some((look, files)) = held {
            if look.holds(&path, &files.parts) {
                return Ok(files);
            }
        }
        let before = Look::before(&path);
        let files = Arc::new(Files::of(&path, &fs::read(&path)?));
        let look = Look::of(before, &files.parts);
        seen().insert(path, (look, files.clone()));
        Ok(files)
    }
}

/// What a model's file names. Of a format this crate does not read, nothing is known.
fn parts(path: &Path, bytes: &[u8]) -> Vec<Part> {
    let folder = path.parent().unwrap_or(Path::new(""));
    let mut names = BTreeSet::new();
    match extension_of(path).as_str() {
        "glb" | "gltf" => {
            let Ok(document) = gltf::Gltf::from_slice(bytes) else {
                return Vec::new();
            };
            for buffer in document.buffers() {
                if let gltf::buffer::Source::Uri(uri) = buffer.source() {
                    names.extend(outside(uri));
                }
            }
            for image in document.images() {
                if let gltf::image::Source::Uri { uri, .. } = image.source() {
                    names.extend(outside(uri));
                }
            }
        }
        "obj" => {
            for library in said(&String::from_utf8_lossy(bytes)) {
                if let Ok(text) = fs::read(folder.join(&library)) {
                    let beside = beside(&library);
                    let pictures = said(&String::from_utf8_lossy(&text));
                    names.extend(pictures.iter().map(|name| under(beside, name)));
                }
                names.insert(library);
            }
        }
        _ => {}
    }
    names
        .into_iter()
        .map(|name| Part {
            path: folder.join(&name),
            name,
        })
        .collect()
}

/// A model's file, or one of its parts that names others, with other names for those that
/// `names` has, and which of them it named. `name` is what the model calls it, and empty
/// for its own file. Of a `.glb`, whose names are in with the rest, nothing is done.
pub fn renamed(
    path: &Path,
    bytes: &[u8],
    name: &str,
    names: &HashMap<String, String>,
) -> (Vec<u8>, BTreeSet<String>) {
    let mut found = BTreeSet::new();
    let mut other = |name: String| -> Option<String> {
        let new = names.get(&name)?.clone();
        found.insert(name);
        Some(new)
    };
    let mut out = bytes.to_vec();
    match extension_of(path).as_str() {
        "gltf" => {
            if let Ok(mut document) = serde_json::from_slice::<serde_json::Value>(bytes) {
                for list in ["buffers", "images"] {
                    let held = document.get_mut(list).and_then(|held| held.as_array_mut());
                    for uri in held.into_iter().flatten().filter_map(|x| x.get_mut("uri")) {
                        let new = uri.as_str().and_then(outside).and_then(&mut other);
                        if let Some(new) = new {
                            *uri = new.into();
                        }
                    }
                }
                if !found.is_empty() {
                    out = document.to_string().into_bytes();
                }
            }
        }
        "obj" | "mtl" => {
            let text = String::from_utf8_lossy(bytes);
            let mut lines = String::with_capacity(text.len());
            for line in text.split_inclusive('\n') {
                let new = file_in(line).and_then(|at| {
                    let new = other(under(beside(name), &file_name(&line[at..])))?;
                    Some(format!("{}{new}\n", &line[..at]))
                });
                lines.push_str(new.as_deref().unwrap_or(line));
            }
            if !found.is_empty() {
                out = lines.into_bytes();
            }
        }
        _ => {}
    }
    (out, found)
}

/// The folder of a name, up to its last `/`.
fn beside(name: &str) -> &str {
    name.rfind('/').map_or("", |at| &name[..=at])
}

/// A name that a file in that folder has, as one from where the folder is named.
fn under(folder: &str, name: &str) -> String {
    match name.starts_with('/') || Path::new(name).is_absolute() {
        true => name.to_owned(),
        false => format!("{folder}{name}"),
    }
}

/// The file a glTF's URI names, if it is one and not the data itself.
pub(crate) fn outside(uri: &str) -> Option<String> {
    if uri.starts_with("data:") {
        return None;
    }
    let mut out = Vec::with_capacity(uri.len());
    let mut rest = uri.as_bytes();
    while let [byte, after @ ..] = rest {
        let escaped = (*byte == b'%')
            .then(|| std::str::from_utf8(after.get(..2)?).ok())
            .flatten()
            .and_then(|two| u8::from_str_radix(two, 16).ok());
        out.push(escaped.unwrap_or(*byte));
        rest = &after[if escaped.is_some() { 2 } else { 0 }..];
    }
    Some(String::from_utf8_lossy(&out).into_owned())
}

/// The files that a Wavefront file, or its library, names.
fn said(text: &str) -> Vec<String> {
    let names = text.lines();
    names
        .filter_map(|line| file_in(line).map(|at| file_name(&line[at..])))
        .collect()
}

/// Where in a line the name of a file begins, if its keyword is one that has a file.
fn file_in(line: &str) -> Option<usize> {
    let start = line.len() - line.trim_start().len();
    let (word, rest) = line[start..].split_once(char::is_whitespace)?;
    let names = word.starts_with("map_")
        || matches!(word, "mtllib" | "bump" | "disp" | "norm" | "refl" | "decal");
    let at = line.len() - after_options(rest).len();
    (names && !line[at..].trim().is_empty()).then_some(at)
}

/// What is after the options: `wall.png` of `-bm 0.5 -s 1 1 1 wall.png`.
fn after_options(rest: &str) -> &str {
    let mut rest = rest.trim_start();
    while rest.starts_with('-') {
        let (option, mut after) = rest.split_once(char::is_whitespace).unwrap_or((rest, ""));
        // One value, or as many as are numbers up to that many.
        let most = match option {
            "-o" | "-s" | "-t" => 3,
            "-mm" => 2,
            _ => 1,
        };
        for count in 0..most {
            after = after.trim_start();
            let (value, then) = after.split_once(char::is_whitespace).unwrap_or((after, ""));
            if count > 0 && value.parse::<f64>().is_err() {
                break;
            }
            after = then;
        }
        rest = after.trim_start();
    }
    rest
}

fn file_name(text: &str) -> String {
    text.trim().replace('\\', "/")
}

/// The file of what follows a keyword of a Wavefront file that has one.
pub(crate) fn picture(rest: &str) -> String {
    file_name(after_options(rest))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_written_again_within_a_tick_of_the_clock_is_read_again() {
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("it.obj");
        // Written twice to the same length within one tick: the same time, the same length.
        fs::write(&path, "o stop\n").unwrap();
        let time = fs::metadata(&path).unwrap().modified().unwrap();
        let first = Files::look(&path).unwrap();
        fs::write(&path, "o lamp\n").unwrap();
        fs::File::options()
            .write(true)
            .open(&path)
            .unwrap()
            .set_modified(time)
            .unwrap();
        let second = Files::look(&path).unwrap();
        assert_ne!(first.own, second.own);
        assert_eq!(second.own, digest(b"o lamp\n"));
        // Once it has settled, it is not read again.
        let look = Look {
            at: time + SETTLING,
            ..Look::of((written(&path), time), &[])
        };
        assert!(look.holds(&path, &[]));
        assert!(!Look::of((written(&path), time), &[]).holds(&path, &[]));
    }

    #[test]
    fn a_uri_is_a_file_unless_it_is_the_data() {
        assert_eq!(outside("a%20b/%E9%81%93.png").unwrap(), "a b/道.png");
        assert_eq!(outside("100%.png").unwrap(), "100%.png");
        assert_eq!(outside("data:image/png;base64,AA=="), None);
    }

    #[test]
    fn a_picture_is_what_is_after_its_options() {
        assert_eq!(picture("wall one.png"), "wall one.png");
        assert_eq!(picture("-bm 0.5 -s 1 1 1 tex\\wall.png"), "tex/wall.png");
        assert_eq!(picture("-s 2 wall.png"), "wall.png");
        assert_eq!(picture("-clamp on -mm 0 1 wall.png"), "wall.png");
    }

    #[test]
    fn what_a_file_names_can_be_named_otherwise() {
        let names = HashMap::from([("/lib/a b.png".to_owned(), "part0.png".to_owned())]);
        let new = |path: &str, text: &str, name: &str| {
            let (out, found) = renamed(Path::new(path), text.as_bytes(), name, &names);
            (String::from_utf8(out).unwrap(), found.len())
        };
        let text = "newmtl /lib/a b.png\nmap_Kd -s 1 1 1 /lib/a b.png\r\nKd 1 1 1\n";
        let then = "newmtl /lib/a b.png\nmap_Kd -s 1 1 1 part0.png\nKd 1 1 1\n";
        assert_eq!(new("x.mtl", text, "x.mtl"), (then.to_owned(), 1));
        // By its name beside a library that was in that folder.
        let there = new("x.mtl", "map_Kd a b.png\n", "/lib/x.mtl");
        assert_eq!(there, ("map_Kd part0.png\n".to_owned(), 1));
        let text = r#"{"images":[{"uri":"/lib/a%20b.png"},{"uri":"c.png"}]}"#;
        let then = r#"{"images":[{"uri":"part0.png"},{"uri":"c.png"}]}"#;
        assert_eq!(new("x.gltf", text, ""), (then.to_owned(), 1));
        assert_eq!(new("x.gltf", "{ }", ""), ("{ }".to_owned(), 0));
    }
}
