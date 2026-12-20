//! What the reader's tests share.

/// Whether any one of the reader's notes says every one of `fragments`.
pub fn says(notes: &[String], fragments: &[&str]) -> bool {
    notes
        .iter()
        .any(|note| fragments.iter().all(|fragment| note.contains(fragment)))
}
