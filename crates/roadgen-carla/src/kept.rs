//! What is kept of generating a map until the next time.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use roadgen_core::terrain::TinError;

use crate::blocks::{Bare, Held, Place};
use crate::environment::tin::Triangulated;
use crate::scene::SceneMesh;
use crate::surfaces::Paving;
use crate::terrain::Made;

/// What came of generating a map, for the next time one is: whatever would come out the
/// same is taken from here. It makes no difference to what comes out, only to how long
/// it takes, whatever maps it was used for before.
#[derive(Debug, Default)]
pub struct Kept {
    pub(crate) paving: Mutex<Paving>,
    pub(crate) bare: Held<Place, Bare>,
    pub(crate) tin: Held<Place, Result<Triangulated, TinError>>,
    pub(crate) pieces: Held<Place, Made>,
    pub(crate) squares: Held<Place, Option<Arc<SceneMesh>>>,
    pub(crate) meshes: Held<String, Vec<Arc<SceneMesh>>>,
    spent: Mutex<Vec<(&'static str, Duration)>>,
}

impl Kept {
    /// Does something, and notes how long it took as `stage`'s time.
    pub fn time<T>(&self, stage: &'static str, work: impl FnOnce() -> T) -> T {
        let start = Instant::now();
        let out = work();
        let mut spent = self.spent.lock().expect("no thread panicked with it");
        spent.retain(|&(held, _)| held != stage);
        spent.push((stage, start.elapsed()));
        out
    }

    /// How long each stage took the last time it was gone through, the latest last.
    pub fn spent(&self) -> Vec<(&'static str, Duration)> {
        self.spent
            .lock()
            .expect("no thread panicked with it")
            .clone()
    }

    /// Of each thing that is kept in parts, how many parts there are, and how many of
    /// them were worked out the last time.
    pub fn renewed(&self) -> Vec<(&'static str, usize, usize)> {
        let of = |name, (parts, made)| (name, parts, made);
        let paving = self.paving.lock().expect("no thread panicked with it");
        vec![
            of("roads", paving.renewed()),
            of("country", self.bare.renewed()),
            of("land", self.tin.renewed()),
            of("land mesh", self.pieces.renewed()),
            of("land tiles", self.squares.renewed()),
            of("meshes", self.meshes.renewed()),
        ]
    }
}
