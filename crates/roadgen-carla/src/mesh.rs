//! Triangles, and the two ways this exporter makes them.
//!
//! Everything CARLA receives is a triangle mesh, and everything the IR holds is a
//! curve, a width or a ring. Two constructions bridge them, and there are only two on
//! purpose — each answers a different question about *shading*, which is the only
//! reason a mesh generator ever needs more than one.
//!
//! **A strip** ([`Mesh::strip`]) is a ribbon between two rails: a road surface, a
//! painted line, a kerb face. Its vertices are shared from one rung to the next, so
//! the averaged normals run smoothly along it and a curving road is not faceted.
//!
//! **A face** ([`Mesh::face`]) is one flat polygon with vertices of its own: a wall,
//! a roof panel, a patch of ground. Nothing is shared with the face beside it, so the
//! crease between two walls of a building stays a crease.
//!
//! That is the whole of the shading model. There are no smoothing groups here,
//! because the choice of where an edge is hard has already been made by which of the
//! two constructions a surface was built with.
//!
//! # Coordinates
//!
//! A mesh holds the IR's own metres, in the IR's own right-handed frame — x east,
//! y north, z up. Nothing is flipped, scaled or re-based here. The single place that
//! happens is [`crate::fbx`], where the file is written, because that is where the
//! convention stops being roadgen's and starts being Unreal's.

use roadgen_core::geometry::{Point3, Vector3};

use crate::materials::{Texture, MATERIALS};
use crate::tags::Role;

/// How far a material without a texture tiles, metres per repeat.
///
/// Every surface here is textured by *projection* rather than by an unwrapped chart:
/// asphalt, grass and concrete are materials without a seam anyone can point at, so a
/// planar or along-the-strip projection at the texture's own real-world scale is both
/// what looks right and what a substitute texture can be dropped into without
/// re-authoring. A texture brings its scale ([`Texture::scale`]); a flat colour has
/// none, and gets this.
pub const TEXTURE_SCALE: f64 = 4.0;

/// One triangle mesh, named the way CARLA's classifier will read it.
#[derive(Debug, Clone, PartialEq)]
pub struct Mesh {
    /// The asset name, which is also the semantic class. See [`crate::tags`].
    pub name: String,
    pub role: Role,
    pub positions: Vec<Point3>,
    /// Texture coordinates, one per position.
    pub uvs: Vec<[f64; 2]>,
    /// Triangles, as indices into `positions`, anticlockwise seen from the front.
    pub triangles: Vec<[u32; 3]>,
    /// The materials this mesh carries, as indices into the export's material table.
    /// A mesh always has at least one.
    pub materials: Vec<usize>,
    /// Which of `materials` each triangle uses, by position in that list.
    ///
    /// Kept per-triangle rather than per-mesh because a lane marking has to carry its
    /// white and its yellow paint in one mesh: CARLA's `use_carla_materials` walks the
    /// *material slots* of a marking mesh and picks its yellow instance for the slot
    /// whose name holds `Yellow`, so the colours have to be slots of one mesh rather
    /// than two meshes of one colour.
    pub slots: Vec<usize>,
    /// The IR elements the mesh is made for, by their IDs, the most specific first:
    /// a lane and then its road, a building and then its parts. Empty for a surface
    /// no element of the IR states, which the land round an unstated terrain is.
    ///
    /// None of the files CARLA imports carries this; it is what
    /// [`crate::scene`] hands on so that a mesh can be found from the element it
    /// draws, and an element from whatever pixel shows it.
    pub elements: Vec<String>,
    /// Which of `elements` each triangle belongs to, parallel to `triangles`:
    /// the lines painted on a road are one mesh, and each is some lane's boundary.
    pub owners: Vec<Option<usize>>,
    /// Which part of its element each triangle is — a light's `pole`, its `arm` —
    /// by the names [`roadgen_core::asset::components_of`] has, and `""` for one
    /// that is no part in particular. Parallel to `triangles`.
    pub parts: Vec<&'static str>,
    /// The normals of the first so many vertices where they are known, and not to be had
    /// from the triangles here: those of a surface this is a tile of, whose triangles over
    /// the tile's edge have a say in them. See [`Mesh::normals`].
    pub(crate) shading: Vec<Vector3>,
    /// The element the next triangles pushed belong to.
    owner: Option<usize>,
    /// And the part of it.
    part: &'static str,
}

/// A corner of a piece of a triangle, with its texture coordinates.
pub(crate) type Corner = (Point3, [f64; 2]);

/// The place some part of the way from one corner to another.
pub(crate) fn between(from: Corner, to: Corner, t: f64) -> Corner {
    let along = |axis: usize| from.1[axis] + (to.1[axis] - from.1[axis]) * t;
    (from.0.lerp(to.0, t), [0, 1].map(along))
}

/// What of a convex piece is where `inside` is not less than nothing.
pub(crate) fn clip(piece: &[Corner], inside: impl Fn(&Corner) -> f64) -> Vec<Corner> {
    let mut out = Vec::with_capacity(piece.len() + 1);
    for (index, &corner) in piece.iter().enumerate() {
        let next = piece[(index + 1) % piece.len()];
        let (here, there) = (inside(&corner), inside(&next));
        if here >= 0.0 {
            out.push(corner);
        }
        if (here < 0.0) != (there < 0.0) {
            out.push(between(corner, next, here / (here - there)));
        }
    }
    out
}

impl Mesh {
    pub fn new(name: impl Into<String>, role: Role, material: usize) -> Mesh {
        Mesh {
            name: name.into(),
            role,
            positions: Vec::new(),
            uvs: Vec::new(),
            triangles: Vec::new(),
            materials: vec![material],
            slots: Vec::new(),
            elements: Vec::new(),
            owners: Vec::new(),
            parts: Vec::new(),
            shading: Vec::new(),
            owner: None,
            part: "",
        }
    }

    /// From here on, every triangle added is `element`'s, until the next call.
    pub fn begin(&mut self, element: impl ToString) {
        let element = element.to_string();
        let index = match self.elements.iter().position(|held| *held == element) {
            Some(index) => index,
            None => {
                self.elements.push(element);
                self.elements.len() - 1
            }
        };
        self.owner = Some(index);
    }

    /// From here on, every triangle added is this owner's, or nobody's.
    pub(crate) fn of(&mut self, owner: Option<usize>) {
        self.owner = owner;
    }

    /// From here on, every triangle added is this part of its element.
    pub fn part(&mut self, part: &'static str) {
        self.part = part;
    }

    /// Keeps the triangles `keep` says to, by their place, and the vertices they use.
    pub fn retain(&mut self, keep: impl Fn(&Mesh, usize) -> bool) {
        let kept: Vec<usize> = (0..self.triangles.len())
            .filter(|&index| keep(self, index))
            .collect();
        if kept.len() < self.triangles.len() {
            *self = self.of_triangles(&kept);
        }
    }

    /// The mesh of some of this one's triangles, in the order given, its vertices in
    /// the order they are come across.
    pub fn of_triangles(&self, triangles: &[usize]) -> Mesh {
        let mut mesh = Mesh {
            name: self.name.clone(),
            role: self.role,
            positions: Vec::new(),
            uvs: Vec::new(),
            triangles: Vec::with_capacity(triangles.len()),
            materials: self.materials.clone(),
            slots: Vec::with_capacity(triangles.len()),
            elements: self.elements.clone(),
            owners: Vec::with_capacity(triangles.len()),
            parts: Vec::with_capacity(triangles.len()),
            shading: Vec::new(),
            owner: self.owner,
            part: self.part,
        };
        let mut moved = std::collections::HashMap::with_capacity(triangles.len());
        // All that are known, or none: a vertex added since is on a cut, and has its own.
        let shading = (!self.shading.is_empty()).then(|| self.normals());
        for &index in triangles {
            mesh.triangles.push(self.triangles[index].map(|corner| {
                *moved.entry(corner).or_insert_with(|| {
                    if let Some(shading) = &shading {
                        mesh.shading.push(shading[corner as usize]);
                    }
                    mesh.positions.push(self.positions[corner as usize]);
                    mesh.uvs.push(self.uvs[corner as usize]);
                    mesh.positions.len() as u32 - 1
                })
            }));
            mesh.slots.push(self.slots[index]);
            mesh.owners.push(self.owners[index]);
            mesh.parts.push(self.parts[index]);
        }
        mesh
    }

    /// Adds a convex part of another mesh's triangle, by its corners and their texture
    /// coordinates, with the material, the element and the part of the whole.
    pub(crate) fn piece(&mut self, of: &Mesh, triangle: usize, corners: &[Corner]) {
        let base = self.positions.len() as u32;
        for (point, uv) in corners {
            self.positions.push(*point);
            self.uvs.push(*uv);
        }
        for k in 1..corners.len().saturating_sub(1) as u32 {
            self.triangles.push([base, base + k, base + k + 1]);
            self.slots.push(of.slots[triangle]);
            self.owners.push(of.owners[triangle]);
            self.parts.push(of.parts[triangle]);
        }
    }

    /// Adds all of another mesh to this one: its triangles, with their materials,
    /// elements and parts.
    pub fn absorb(&mut self, other: &Mesh) {
        let slots: Vec<usize> = other
            .materials
            .iter()
            .map(|&material| self.slot_for(material))
            .collect();
        for element in &other.elements {
            self.also(element);
        }
        let place = |element: &String| self.elements.iter().position(|held| held == element);
        let owners: Vec<Option<usize>> = other.elements.iter().map(place).collect();
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&other.positions);
        self.uvs.extend_from_slice(&other.uvs);
        for (index, triangle) in other.triangles.iter().enumerate() {
            self.triangles.push(triangle.map(|corner| base + corner));
            self.slots.push(slots[other.slots[index]]);
            self.owners
                .push(other.owners[index].and_then(|at| owners[at]));
            self.parts.push(other.parts[index]);
        }
    }

    /// Names another element the mesh is made for, which owns none of its
    /// triangles by itself: the road a lane's surface is part of.
    pub fn also(&mut self, element: impl ToString) {
        let element = element.to_string();
        if !self.elements.contains(&element) {
            self.elements.push(element);
        }
    }

    /// Makes the whole mesh `element`'s, whatever has been added to it already
    /// without an owner of its own.
    pub fn belongs_to(&mut self, element: impl ToString) {
        self.begin(element);
        let owner = self.owner;
        for held in &mut self.owners {
            if held.is_none() {
                *held = owner;
            }
        }
    }

    /// The mesh turned by `heading` about the vertical through its origin and then
    /// moved to `position`: a post's mesh, which is drawn round its own foot, where
    /// it stands.
    pub fn placed(&self, position: Point3, heading: f64) -> Mesh {
        let (sin, cos) = heading.sin_cos();
        let mut mesh = self.clone();
        mesh.shading.clear();
        for point in &mut mesh.positions {
            *point = Point3::new(
                position.x + point.x * cos - point.y * sin,
                position.y + point.x * sin + point.y * cos,
                position.z + point.z,
            );
        }
        mesh
    }

    /// Adds up everything there is of it but its name.
    pub(crate) fn read(&self, key: &mut crate::blocks::Keyed) {
        key.number(self.role as u64);
        key.points(&self.positions).plan(&self.uvs);
        for (index, [a, b, c]) in self.triangles.iter().enumerate() {
            let owner = self.owners[index].map_or(u32::MAX, |at| at as u32);
            key.number(u64::from(*a) << 32 | u64::from(*b));
            key.number(u64::from(*c) << 32 | u64::from(owner));
            key.number(self.slots[index] as u64);
        }
        for run in self.parts.chunk_by(|a, b| a == b) {
            key.number(run.len() as u64).text(run[0]);
        }
        for &material in &self.materials {
            key.number(material as u64);
        }
        for element in &self.elements {
            key.text(element);
        }
    }

    /// The corners of a triangle, by its place.
    pub fn corners(&self, triangle: usize) -> [Point3; 3] {
        self.triangles[triangle].map(|corner| self.positions[corner as usize])
    }

    /// Every triangle's.
    pub fn faces(&self) -> impl Iterator<Item = [Point3; 3]> + '_ {
        (0..self.triangles.len()).map(|triangle| self.corners(triangle))
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// The slot a material takes on this mesh, adding it if it is not there yet.
    pub fn slot_for(&mut self, material: usize) -> usize {
        match self.materials.iter().position(|&held| held == material) {
            Some(slot) => slot,
            None => {
                self.materials.push(material);
                self.materials.len() - 1
            }
        }
    }

    /// Adds a ribbon between two rails of equal length, with shared vertices.
    ///
    /// `left` and `right` are the two edges, sampled at the same stations. The `u`
    /// coordinate runs along the ribbon by real distance and the `v` across it, so a
    /// texture laid on a road follows the road rather than the compass, and a lane
    /// that widens stretches its paint rather than repeating it mid-line.
    ///
    /// `v` is zero on the left edge and grows towards it, negative across the
    /// ribbon: along and to the left turn the way `x` and `y` do seen from the
    /// side the ribbon faces, so a picture laid on it reads as drawn rather than
    /// mirrored. Measured the other way, from the left edge to the right, every
    /// image on a road came out as its mirror image, in Blender and in CARLA alike.
    ///
    /// A rung where the two rails coincide is kept: a lane that tapers to nothing
    /// ends in degenerate triangles, and dropping them would leave a hole where the
    /// taper met its neighbour.
    pub fn strip(&mut self, left: &[Point3], right: &[Point3], slot: usize) {
        let rungs = left.len().min(right.len());
        if rungs < 2 {
            return;
        }
        let base = self.positions.len() as u32;
        let scale = self.texture_scale(slot);

        let mut along = 0.0;
        for index in 0..rungs {
            if index > 0 {
                // Measured down the middle, so the two rails of a widening ribbon
                // agree about how far along they are.
                let previous = midpoint(left[index - 1], right[index - 1]);
                let current = midpoint(left[index], right[index]);
                along += previous.distance_to(current);
            }
            let across = left[index].distance_to(right[index]);
            let u = along / scale;
            self.positions.push(left[index]);
            self.uvs.push([u, 0.0]);
            self.positions.push(right[index]);
            self.uvs.push([u, -across / scale]);
        }

        for index in 0..rungs - 1 {
            let (a, b) = (base + index as u32 * 2, base + index as u32 * 2 + 1);
            let (c, d) = (a + 2, b + 2);
            // Anticlockwise seen from the side `left` is to the left of `right` on,
            // which is how every caller here builds a ribbon: from above for a road
            // surface, from the carriageway for a kerb face.
            self.push_triangle([a, d, c], slot);
            self.push_triangle([a, b, d], slot);
        }
    }

    /// Adds a ribbon cut across into columns: `rows` are its rungs, each the same
    /// number of points from the left edge to the right. A strip of one column is
    /// [`Mesh::strip`]; more than one lets the ribbon bend across as well as along,
    /// which a road surface with a rut or a pothole in it has to.
    ///
    /// Texture coordinates follow the ribbon as [`Mesh::strip`]'s do: `u` along
    /// its middle column, `v` across each rung by the distance from its left edge,
    /// negative towards the right as a strip's is, so a grid and a strip of the
    /// same road read the same.
    pub fn grid(&mut self, rows: &[Vec<Point3>], slot: usize) {
        self.grid_from(rows, slot, 0.0);
    }

    /// [`Mesh::grid`], with `u` starting `along` metres in rather than at zero, so
    /// that grids laid end to end read as one ribbon. Returns how far along the
    /// grid's last rung is.
    pub fn grid_from(&mut self, rows: &[Vec<Point3>], slot: usize, along: f64) -> f64 {
        let columns = rows.iter().map(Vec::len).min().unwrap_or(0);
        if rows.len() < 2 || columns < 2 {
            return along;
        }
        let base = self.positions.len() as u32;
        let scale = self.texture_scale(slot);
        let middle = columns / 2;
        let mut along = along;
        for (index, row) in rows.iter().enumerate() {
            if index > 0 {
                along += rows[index - 1][middle].distance_to(row[middle]);
            }
            let mut across = 0.0;
            for column in 0..columns {
                if column > 0 {
                    across += row[column - 1].distance_to(row[column]);
                }
                self.positions.push(row[column]);
                self.uvs.push([along / scale, -across / scale]);
            }
        }
        let at = |row: usize, column: usize| base + (row * columns + column) as u32;
        for row in 0..rows.len() - 1 {
            for column in 0..columns - 1 {
                let (a, b) = (at(row, column), at(row, column + 1));
                let (c, d) = (at(row + 1, column), at(row + 1, column + 1));
                // The same winding as a strip's: anticlockwise from above when
                // the first column is to the left.
                self.push_triangle([a, d, c], slot);
                self.push_triangle([a, b, d], slot);
            }
        }
        along
    }

    /// Adds one flat polygon with vertices of its own, fanned into triangles.
    ///
    /// The ring is taken in the order given: anticlockwise seen from the side the
    /// face is meant to be seen from. Texture coordinates are a planar projection
    /// onto the polygon's own plane, so a brick wall reads as brick at the scale it
    /// was authored at whichever way the wall faces.
    ///
    /// A fan is enough because every ring this exporter makes is convex — a wall
    /// quad, a roof panel, a rectangle of ground. A concave one would need an ear
    /// clip, and [`Mesh::face`] would be the wrong place to hide it.
    pub fn face(&mut self, ring: &[Point3], slot: usize) {
        if ring.len() < 3 {
            return;
        }
        let Some(normal) = ring_normal(ring) else {
            return;
        };
        let (u_axis, v_axis) = plane_axes(normal);
        let scale = self.texture_scale(slot);
        let base = self.positions.len() as u32;
        for point in ring {
            let vector = point.to_vector();
            self.positions.push(*point);
            self.uvs
                .push([vector.dot(u_axis) / scale, vector.dot(v_axis) / scale]);
        }
        for index in 1..ring.len() as u32 - 1 {
            self.push_triangle([base, base + index, base + index + 1], slot);
        }
    }

    /// Adds a surface already triangulated, with vertices shared as given.
    ///
    /// Texture coordinates are the map's own plan, `x` and `y` over the texture's
    /// scale: a surface that is not a ribbon has no along and across to follow, and
    /// the ground reads the same wherever two of its triangles meet.
    pub fn sheet(&mut self, positions: &[Point3], triangles: &[[u32; 3]], slot: usize) {
        let plan: Vec<[f64; 2]> = positions.iter().map(|p| [p.x, p.y]).collect();
        self.sheet_mapped(positions, triangles, &plan, slot);
    }

    /// Adds a surface already triangulated, as [`Mesh::sheet`] does, with each
    /// position's texture coordinates given — in metres, which the texture's
    /// scale turns into repeats — rather than taken from the plan.
    pub fn sheet_mapped(
        &mut self,
        positions: &[Point3],
        triangles: &[[u32; 3]],
        metres: &[[f64; 2]],
        slot: usize,
    ) {
        debug_assert_eq!(positions.len(), metres.len());
        let base = self.positions.len() as u32;
        let scale = self.texture_scale(slot);
        for (point, uv) in positions.iter().zip(metres) {
            self.positions.push(*point);
            self.uvs.push([uv[0] / scale, uv[1] / scale]);
        }
        for triangle in triangles {
            self.push_triangle(triangle.map(|index| base + index), slot);
        }
    }

    /// Adds triangles that are already mapped, their coordinates in repeats of the
    /// texture rather than in metres: a model's, which its file says.
    pub fn append(
        &mut self,
        positions: &[Point3],
        uvs: &[[f64; 2]],
        triangles: &[[u32; 3]],
        slot: usize,
    ) {
        debug_assert_eq!(positions.len(), uvs.len());
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(positions);
        self.uvs.extend_from_slice(uvs);
        for triangle in triangles {
            self.push_triangle(triangle.map(|index| base + index), slot);
        }
    }

    /// Metres of surface per repeat of the texture in `slot`, or [`TEXTURE_SCALE`]
    /// for a material without one.
    fn texture_scale(&self, slot: usize) -> f64 {
        self.materials
            .get(slot)
            .and_then(|&index| MATERIALS.get(index))
            .and_then(|material| material.texture)
            .map_or(TEXTURE_SCALE, |texture: Texture| texture.scale)
    }

    fn push_triangle(&mut self, triangle: [u32; 3], slot: usize) {
        self.triangles.push(triangle);
        self.slots.push(slot);
        self.owners.push(self.owner);
        self.parts.push(self.part);
    }

    /// Whether every triangle uses the same slot, which is what lets the FBX say so
    /// once rather than once per triangle.
    pub fn is_one_material(&self) -> bool {
        self.materials.len() == 1 || self.slots.windows(2).all(|pair| pair[0] == pair[1])
    }

    /// Area-weighted vertex normals, one per position.
    ///
    /// Area weighting rather than a plain average, so that a long thin triangle where
    /// a lane tapers away does not pull the normal of the vertex it shares. A vertex
    /// used by no triangle with area — the tip of a taper — keeps a normal pointing
    /// up rather than nothing, since a zero normal is what makes a renderer draw a
    /// black wedge.
    ///
    /// Of a tile they are the whole surface's, so that no light breaks at its edge.
    pub fn normals(&self) -> Vec<Vector3> {
        if self.shading.len() == self.positions.len() {
            return self.shading.clone();
        }
        self.normals_of(0..self.triangles.len())
    }

    /// The same, with the triangles added up in the order given.
    pub(crate) fn normals_of(&self, order: impl Iterator<Item = usize>) -> Vec<Vector3> {
        let mut normals = vec![Vector3::ZERO; self.positions.len()];
        for index in order {
            let triangle = &self.triangles[index];
            let [a, b, c] = triangle.map(|index| self.positions[index as usize]);
            // The cross product's length is twice the triangle's area, so using it
            // unnormalised *is* the area weighting.
            let weighted = (b - a).cross(c - a);
            for index in triangle {
                let normal = &mut normals[*index as usize];
                *normal = *normal + weighted;
            }
        }
        let known = self.shading.iter().copied();
        let rest = normals.into_iter().skip(self.shading.len());
        known.chain(rest.map(upright)).collect()
    }

    /// How many triangles, for a report.
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }
}

/// The direction of a sum of normals, and up where there is none.
pub(crate) fn upright(normal: Vector3) -> Vector3 {
    normal.normalize().map_or(Vector3::UP, |unit| unit.get())
}

fn midpoint(a: Point3, b: Point3) -> Point3 {
    a.lerp(b, 0.5)
}

/// The plane normal of a ring, by Newell's method.
///
/// Newell rather than one cross product of the first three vertices: three vertices
/// of a roof panel can be very nearly collinear, and the cross product of two nearly
/// parallel edges is noise. `None` when the ring encloses no area at all.
fn ring_normal(ring: &[Point3]) -> Option<Vector3> {
    let mut normal = Vector3::ZERO;
    for index in 0..ring.len() {
        let current = ring[index];
        let next = ring[(index + 1) % ring.len()];
        normal = normal
            + Vector3::new(
                (current.y - next.y) * (current.z + next.z),
                (current.z - next.z) * (current.x + next.x),
                (current.x - next.x) * (current.y + next.y),
            );
    }
    normal.normalize().ok().map(|unit| unit.get())
}

/// Two axes spanning the plane a normal stands on, for a planar texture projection.
///
/// The seed is whichever world axis the normal leans on least, so the cross product
/// is never taken between two nearly parallel vectors — the classic way a wall facing
/// exactly north ends up with its texture stretched to infinity.
fn plane_axes(normal: Vector3) -> (Vector3, Vector3) {
    let seed = if normal.z.abs() < 0.9 {
        Vector3::UP
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    };
    let u = normal
        .cross(seed)
        .normalize()
        .map(|unit| unit.get())
        .unwrap_or(Vector3::new(1.0, 0.0, 0.0));
    let v = normal
        .cross(u)
        .normalize()
        .map(|unit| unit.get())
        .unwrap_or(Vector3::new(0.0, 1.0, 0.0));
    (u, v)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rail(y: f64) -> Vec<Point3> {
        (0..4)
            .map(|index| Point3::new(index as f64 * 10.0, y, 0.0))
            .collect()
    }

    #[test]
    fn a_strip_shares_its_vertices_from_one_rung_to_the_next() {
        let mut mesh = Mesh::new("t", Role::Road, 0);
        mesh.strip(&rail(2.0), &rail(-2.0), 0);
        // Two vertices a rung, not four a quad: the sharing is what makes the
        // averaged normals run smoothly along a curving road.
        assert_eq!(mesh.positions.len(), 8);
        assert_eq!(mesh.triangles.len(), 6);
    }

    #[test]
    fn a_strip_faces_up_when_its_left_rail_is_on_the_left() {
        let mut mesh = Mesh::new("t", Role::Road, 0);
        mesh.strip(&rail(2.0), &rail(-2.0), 0);
        for normal in mesh.normals() {
            assert!(normal.z > 0.99, "a road surface pointing {normal:?}");
        }
    }

    #[test]
    fn a_strip_measures_its_texture_along_the_ground_it_covers() {
        let mut mesh = Mesh::new("t", Role::Road, crate::materials::ASPHALT);
        mesh.strip(&rail(2.0), &rail(-2.0), 0);
        // Thirty metres of road at the asphalt's three metres a repeat is ten
        // repeats, which is what stops a texture sliding as a lane widens.
        let scale = MATERIALS[crate::materials::ASPHALT].texture.unwrap().scale;
        let last = mesh.uvs.last().unwrap();
        assert!((last[0] - 30.0 / scale).abs() < 1e-9);
        assert!((last[1] + 4.0 / scale).abs() < 1e-9);
    }

    /// Twice the signed area of a triangle's texture coordinates: positive when
    /// they turn anticlockwise.
    fn turn_in_uv(mesh: &Mesh, [a, b, c]: [u32; 3]) -> f64 {
        let [a, b, c] = [a, b, c].map(|index| mesh.uvs[index as usize]);
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    }

    #[test]
    fn a_picture_on_a_strip_is_not_mirrored() {
        // Every triangle faces up and turns anticlockwise seen from above; its
        // texture coordinates have to turn the same way, or the picture is drawn
        // as its mirror image.
        let mut mesh = Mesh::new("t", Role::Road, 0);
        mesh.strip(&rail(2.0), &rail(-2.0), 0);
        for &triangle in &mesh.triangles {
            assert!(turn_in_uv(&mesh, triangle) > 0.0, "a mirrored triangle");
        }
    }

    #[test]
    fn a_picture_on_a_grid_is_not_mirrored() {
        let mut mesh = Mesh::new("t", Role::Road, 0);
        let rows: Vec<Vec<Point3>> = (0..4)
            .map(|x| {
                (0..3)
                    .map(|column| Point3::new(x as f64 * 10.0, 2.0 - column as f64 * 2.0, 0.0))
                    .collect()
            })
            .collect();
        mesh.grid(&rows, 0);
        for normal in mesh.normals() {
            assert!(normal.z > 0.99);
        }
        for &triangle in &mesh.triangles {
            assert!(turn_in_uv(&mesh, triangle) > 0.0, "a mirrored triangle");
        }
    }

    #[test]
    fn a_texture_tiles_at_the_size_it_was_scanned_at() {
        // The same wall in brick and in plaster: the brick was scanned over a metre
        // and the plaster over two, so the brick repeats twice as often.
        let wall = vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 4.0, 0.0),
            Point3::new(0.0, 4.0, 3.0),
            Point3::new(0.0, 0.0, 3.0),
        ];
        let mut brick = Mesh::new("b", Role::Building, crate::materials::BRICK);
        brick.face(&wall, 0);
        let mut plaster = Mesh::new("p", Role::Building, crate::materials::PLASTER);
        plaster.face(&wall, 0);
        let span = |mesh: &Mesh| {
            let us: Vec<f64> = mesh.uvs.iter().map(|uv| uv[0]).collect();
            us.iter().cloned().fold(f64::MIN, f64::max)
                - us.iter().cloned().fold(f64::MAX, f64::min)
        };
        assert!(
            (span(&brick) - 4.0).abs() < 1e-9,
            "brick spans {} repeats",
            span(&brick)
        );
        assert!(
            (span(&plaster) - 2.0).abs() < 1e-9,
            "plaster spans {} repeats",
            span(&plaster)
        );
    }

    #[test]
    fn a_face_keeps_its_own_vertices_so_a_corner_stays_a_corner() {
        let mut mesh = Mesh::new("t", Role::Building, 0);
        let wall = |x: f64| {
            vec![
                Point3::new(x, 0.0, 0.0),
                Point3::new(x, 4.0, 0.0),
                Point3::new(x, 4.0, 3.0),
                Point3::new(x, 0.0, 3.0),
            ]
        };
        mesh.face(&wall(0.0), 0);
        mesh.face(&wall(0.0), 0);
        assert_eq!(mesh.positions.len(), 8);
        // Both faces are the same plane, so every normal is that plane's: nothing was
        // averaged across the two.
        let normals = mesh.normals();
        assert!(normals.iter().all(|normal| normal.x.abs() > 0.99));
    }

    #[test]
    fn a_ring_that_encloses_nothing_adds_nothing() {
        let mut mesh = Mesh::new("t", Role::Terrain, 0);
        mesh.face(
            &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
            ],
            0,
        );
        assert!(mesh.is_empty());
    }

    #[test]
    fn a_taper_that_closes_keeps_a_normal_pointing_somewhere() {
        // Where a lane tapers to nothing the last rung is a single point, and the
        // triangles that reach it have no area. A zero normal there is a black wedge
        // in the render, so it becomes `up` instead.
        let mut mesh = Mesh::new("t", Role::Road, 0);
        let left = vec![Point3::new(0.0, 2.0, 0.0), Point3::new(10.0, 0.0, 0.0)];
        let right = vec![Point3::new(0.0, -2.0, 0.0), Point3::new(10.0, 0.0, 0.0)];
        mesh.strip(&left, &right, 0);
        for normal in mesh.normals() {
            assert!((normal.norm() - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_mesh_takes_a_second_slot_only_once() {
        let mut mesh = Mesh::new("t", Role::Marking, 3);
        assert_eq!(mesh.slot_for(3), 0);
        assert_eq!(mesh.slot_for(7), 1);
        assert_eq!(mesh.slot_for(7), 1);
        assert_eq!(mesh.materials, vec![3, 7]);
    }
}
