//! What each surface is grown from.
//!
//! Matsynth ships presets named after Poly Haven scans, and none of them is used here.
//! They were fitted to a scan's colours and spectrum by a search, not to what the scan
//! is of: its `asphalt_01` is a wall of faint blocks and its `sparse_grass` is purple.
//! Its engines are what is worth having, so each recipe below sets one up by hand.
//!
//! Lengths are metres and colours linear, except where Matsynth counts texels of a
//! 1024-texel tile (`joint_w`, `round_r`, `wobble`); [`texels`] converts to those.

use matsynth::field::{par_rows, Field};
use matsynth::ground::{self, Fall, GroundParams, Kind};
use matsynth::masonry::{self, Bond, MasonryParams};
use matsynth::material::Material;
use matsynth::noise::fbm;
use matsynth::preset::Finish;
use matsynth::rock::{self, JointSet, RockParams};

type Colour = [f32; 3];

/// Grows a surface `size` metres across, `n` texels.
type Recipe = fn(size: f32, n: usize, seed: u64) -> Material;

/// Every material of a package that has a picture, by its name.
pub const RECIPES: &[(&str, Recipe)] = &[
    ("M_Road_Asphalt", asphalt),
    ("M_Sidewalk_Concrete", paving),
    ("M_Curb_Concrete", kerb),
    ("M_Terrain_Grass", grass),
    ("M_Building_Brick", brick),
    ("M_Building_Plaster", plaster),
    ("M_Building_RoofTiles", roof_tiles),
    ("M_Road_Gravel", gravel),
    ("M_Terrain_Rock", rocks),
    ("M_Terrain_Riverbed", riverbed),
];

/// Metres as texels of a 1024-texel tile `size` metres across.
fn texels(metres: f32, size: f32) -> f32 {
    metres * 1024.0 / size
}

/// Broad patches of lighter and darker, and fine grain, over a grown material.
fn weathered(mut material: Material, seed: u64, patches: f32, amount: f32, grit: f32) -> Material {
    Finish {
        patina_amp: amount,
        patina_cells: patches,
        grit,
        ..Finish::default()
    }
    .apply(&mut material, seed);
    material
}

/// Dry asphalt: a centimetre of aggregate, level with the binder it is rolled into.
fn asphalt(size: f32, n: usize, seed: u64) -> Material {
    let material = masonry::grow(
        &MasonryParams {
            size_m: size,
            courses: size / 0.011,
            joint_w: texels(0.0008, size),
            round_r: texels(0.003, size),
            wobble: texels(0.002, size),
            wet: 0.0,
            stone: [
                [0.060, 0.060, 0.060],
                [0.095, 0.094, 0.091],
                [0.160, 0.156, 0.148],
            ],
            mortar: [0.040, 0.040, 0.041],
            ..masonry::asphalt(seed)
        },
        n,
    );
    weathered(material, seed, 4.0, 0.10, 0.10)
}

/// A smooth cast or rendered surface: gentle relief and faint mottling, as Matsynth
/// spreads lime plaster, without growing the wall it would hide.
fn cast(size: f32, n: usize, seed: u64, colour: Colour, relief: f32) -> Material {
    let hash = seed as u32;
    let noise = |x: usize, y: usize, cells: i32, octaves: u32, salt: u32| {
        let (u, v) = (x as f32 / n as f32, y as f32 / n as f32);
        fbm(u, v, cells, octaves, 0.6, hash ^ salt)
    };
    let mut albedo = vec![colour; n * n];
    par_rows(&mut albedo, n, |y, row| {
        for (x, texel) in row.iter_mut().enumerate() {
            let mottle = 1.0 + 0.12 * noise(x, y, 12, 5, 0x9C);
            *texel = colour.map(|channel| channel * mottle);
        }
    });
    Material {
        n,
        size_m: size,
        albedo,
        height: Field::from_fn(n, |x, y| 0.3 * relief * noise(x, y, 16, 4, 0x9B))
            .blur((0.6 * n as f32 / 1024.0) as usize + 1, 1),
        rough: Field::new(n, 0.93),
    }
}

fn paving(size: f32, n: usize, seed: u64) -> Material {
    let material = cast(size, n, seed, [0.33, 0.32, 0.30], 0.006);
    weathered(material, seed, 5.0, 0.16, 0.12)
}

fn kerb(size: f32, n: usize, seed: u64) -> Material {
    let material = cast(size, n, seed, [0.38, 0.37, 0.35], 0.005);
    weathered(material, seed, 4.0, 0.12, 0.10)
}

fn plaster(size: f32, n: usize, seed: u64) -> Material {
    let material = cast(size, n, seed, [0.60, 0.56, 0.48], 0.008);
    weathered(material, seed, 3.0, 0.08, 0.04)
}

/// Stretchers of 25 cm by 6.25 cm, joint included, so that a metre holds whole ones.
fn brick(size: f32, n: usize, seed: u64) -> Material {
    masonry::grow(
        &MasonryParams {
            size_m: size,
            bond: Bond::Setts,
            courses: (size / 0.0625).round(),
            aspect: 4.0,
            irregular: 0.03,
            joint_w: texels(0.0045, size),
            joint_d: 0.004,
            round_r: texels(0.004, size),
            // Matsynth takes no point to be further inside a brick than this, so it has to
            // clear the joint and the rounding or there is only mortar.
            corner: texels(0.010, size),
            wobble: texels(0.0015, size),
            dome: 0.0006,
            tilt: 0.0008,
            rough_amp: 0.0012,
            chip: 0.25,
            stone: [
                [0.17, 0.060, 0.040],
                [0.26, 0.090, 0.055],
                [0.34, 0.135, 0.080],
            ],
            mortar: [0.36, 0.34, 0.30],
            ..masonry::ashlar(seed)
        },
        n,
    )
}

/// Plain clay tiles, each row laid over half of the joints of the one below.
fn roof_tiles(size: f32, n: usize, seed: u64) -> Material {
    masonry::grow(
        &MasonryParams {
            size_m: size,
            bond: Bond::Setts,
            // An even number, so that the half offset meets itself across the tile.
            courses: 2.0 * (size / 0.25).round(),
            aspect: 1.5,
            irregular: 0.04,
            joint_w: texels(0.002, size),
            joint_d: 0.012,
            round_r: texels(0.012, size),
            corner: texels(0.018, size),
            wobble: texels(0.001, size),
            dome: 0.006,
            tilt: 0.004,
            rough_amp: 0.0012,
            chip: 0.10,
            stone: [
                [0.15, 0.055, 0.036],
                [0.23, 0.085, 0.052],
                [0.30, 0.125, 0.075],
            ],
            mortar: [0.035, 0.022, 0.018],
            ..masonry::ashlar(seed)
        },
        n,
    )
}

/// So many pieces a square metre, from `size.0` to `size.1` metres long.
fn fall(kind: Kind, per_m2: f32, size: (f32, f32), clump: f32, fresh: Colour, dry: Colour) -> Fall {
    Fall {
        kind,
        per_m2,
        size,
        age: (0.0, 0.2),
        clump,
        clump_m: 1.2,
        fresh,
        dry,
    }
}

fn stones(per_m2: f32, size: (f32, f32), clump: f32, colour: Colour) -> Fall {
    fall(Kind::Pebble, per_m2, size, clump, colour, colour)
}

/// A verge from standing height and further: tufts over soil, a stone here and there.
fn grass(size: f32, n: usize, seed: u64) -> Material {
    const DRY: Colour = [0.22, 0.19, 0.08];
    let material = ground::grow(
        &GroundParams {
            seed,
            size_m: size,
            soil: [0.085, 0.070, 0.038],
            soil_damp: [0.050, 0.045, 0.024],
            bed_relief: 0.05,
            soil_rough: 0.95,
            falls: vec![
                stones(1.5, (0.03, 0.10), 0.5, [0.24, 0.22, 0.19]),
                fall(
                    Kind::Tuft,
                    350.0,
                    (0.05, 0.12),
                    0.0,
                    [0.055, 0.095, 0.022],
                    DRY,
                ),
                fall(
                    Kind::Tuft,
                    250.0,
                    (0.05, 0.14),
                    0.5,
                    [0.085, 0.130, 0.030],
                    DRY,
                ),
            ],
        },
        n,
    );
    weathered(material, seed, 4.0, 0.15, 0.0)
}

/// A graded haul road: crushed stone pressed into grit.
fn gravel(size: f32, n: usize, seed: u64) -> Material {
    let material = ground::grow(
        &GroundParams {
            seed,
            size_m: size,
            soil: [0.20, 0.165, 0.125],
            soil_damp: [0.15, 0.122, 0.092],
            bed_relief: 0.012,
            soil_rough: 0.95,
            falls: vec![
                stones(6000.0, (0.004, 0.010), 0.0, [0.22, 0.185, 0.145]),
                stones(1200.0, (0.010, 0.025), 0.3, [0.27, 0.235, 0.190]),
                stones(90.0, (0.025, 0.060), 0.5, [0.25, 0.225, 0.190]),
            ],
        },
        n,
    );
    weathered(material, seed, 4.0, 0.12, 0.06)
}

/// Blasted rock seen over ten metres and more.
fn rocks(size: f32, n: usize, seed: u64) -> Material {
    rock::grow(
        &RockParams {
            size_m: size,
            sets: vec![
                JointSet {
                    angle: -0.72,
                    spread: 0.15,
                    count: 9,
                    length: 0.0,
                    aperture: 1.0,
                },
                JointSet {
                    angle: 0.75,
                    spread: 0.30,
                    count: 22,
                    length: 0.0,
                    aperture: 0.7,
                },
                JointSet {
                    angle: -0.2,
                    spread: 0.60,
                    count: 40,
                    length: 160.0,
                    aperture: 0.5,
                },
            ],
            block_step: 0.12,
            rough_amp: 0.10,
            round_d: 0.02,
            joint_d: 0.03,
            // Matsynth sizes chips in texels, so over a tile this wide each is a boulder.
            chips: 12.0,
            rock: [
                [0.12, 0.105, 0.085],
                [0.19, 0.165, 0.135],
                [0.27, 0.24, 0.20],
            ],
            chip: [[0.20, 0.175, 0.145], [0.28, 0.25, 0.21]],
            ..rock::rock_face(seed)
        },
        n,
    )
}

/// Rounded stones on a river's bed, sand between them.
fn riverbed(size: f32, n: usize, seed: u64) -> Material {
    ground::grow(
        &GroundParams {
            seed,
            size_m: size,
            soil: [0.15, 0.135, 0.105],
            soil_damp: [0.10, 0.092, 0.072],
            bed_relief: 0.02,
            soil_rough: 0.9,
            falls: vec![
                stones(6000.0, (0.005, 0.015), 0.0, [0.17, 0.155, 0.125]),
                stones(900.0, (0.02, 0.05), 0.0, [0.20, 0.190, 0.165]),
                stones(250.0, (0.04, 0.09), 0.2, [0.16, 0.160, 0.150]),
                stones(150.0, (0.03, 0.08), 0.2, [0.28, 0.255, 0.215]),
            ],
        },
        n,
    )
}
