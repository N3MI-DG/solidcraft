//! Display levels of detail for triangle meshes (`scx_mesh::levels`), in SolidCraft's plain form
//! (positions, triangles, an error in mm). Display only: nothing measured, exported or picked
//! reads a simplified mesh.

use scx_mesh::{Report, TriMesh, Weld};
use scx_num::budget::{Budget, Stop};
use scx_num::units::Length;
use scx_num::vector3d::Point3;
use solidcraft_values::Vec3;

/// Most triangles [`levels`] simplifies (more: no levels).
pub const MAX_TRIANGLES: usize = scx_mesh::MAX_LEVEL_TRIANGLES;

/// The work one call may spend (scx budget units): ample for the largest mesh taken, so that it
/// bounds a runaway, never an ordinary simplification.
const WORK: u64 = 1 << 40;

/// How precisely a level's deviation is enclosed, as a share of the mesh's size.
const PRECISION_SHARE: f64 = 1e-3;

/// A simplified copy of a mesh.
#[derive(Clone, Debug, Default)]
pub struct Level {
    /// The vertices that remain.
    pub positions: Vec<Vec3>,
    /// The triangles that remain, as indices into `positions`.
    pub triangles: Vec<[u32; 3]>,
    /// How far (mm) the level lies from the original surface, at most: scx's certified bound
    /// on the Hausdorff distance, never below a finer level's.
    pub error: f64,
}

/// The mesh (`positions`, and `triangles` indexing them; corners at the same position are one
/// vertex, numbered by its first corner in facet order) simplified to each of `targets`
/// triangles in turn (largest first), one [`Level`] per target reached. Simplification stops
/// early when no edge can collapse any more; the levels made by then are returned, but none that
/// is not at least a fifth smaller than the one before it. Triangles with an index out of range,
/// a point not finite or two corners at one point are left out; an empty, oversized
/// ([`MAX_TRIANGLES`]) or non-manifold mesh has no levels, nor does a level whose deviation scx
/// could not bound.
pub fn levels(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    if triangles.is_empty() || triangles.len() > MAX_TRIANGLES {
        return Vec::new();
    }
    let finite = |p: &Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let point = |p: &Vec3| Point3::new(p.x + 0.0, p.y + 0.0, p.z + 0.0);
    let mut soup: Vec<[Point3; 3]> = Vec::new();
    if soup.try_reserve_exact(triangles.len()).is_err() {
        return Vec::new();
    }
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for t in triangles {
        let corner = |i: u32| positions.get(i as usize).filter(|p| finite(p)).map(point);
        let (Some(a), Some(b), Some(c)) = (corner(t[0]), corner(t[1]), corner(t[2])) else {
            continue;
        };
        if a == b || b == c || c == a {
            continue;
        }
        for p in [a, b, c] {
            for ((l, h), x) in low.iter_mut().zip(high.iter_mut()).zip([p.x, p.y, p.z]) {
                *l = l.min(x);
                *h = h.max(x);
            }
        }
        soup.push([a, b, c]);
    }
    if soup.is_empty() {
        return Vec::new();
    }
    let Ok(mesh) = scx_mesh::weld(&soup, Weld::Exact, &scx_brep::Document::default()) else {
        return Vec::new();
    };
    drop(soup);
    let size = low.iter().zip(&high).map(|(l, h)| (h - l) * (h - l)).sum::<f64>().sqrt();
    let within = Length::from_mm((size * PRECISION_SHARE).max(1e-9));
    let mut budget = Budget::new(WORK);
    let Ok(levels) = scx_mesh::levels(&mesh, targets, Report::Deviation { within }, &mut budget, &Stop::new()) else {
        return Vec::new();
    };
    levels.into_iter().filter_map(|level| Some(plain(&level.mesh, level.deviation?.mm()))).collect()
}

/// A level of scx's in SolidCraft's plain form.
fn plain(mesh: &TriMesh, error: f64) -> Level {
    Level {
        positions: mesh.positions().iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect(),
        triangles: mesh.triangles().iter().map(|t| t.map(|v| v.index() as u32)).collect(),
        error,
    }
}

/// Two triangles whose normals turn by more than this (cosine of 35°) meet at a crease, not on a
/// curved surface: [`Level::smoothed`] keeps that edge sharp. A display mesh's neighbouring
/// facets turn by 20° at most, so a curved face stays smooth.
const CREASE_COS: f64 = 0.819_152_044_288_991_8;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

/// The representative of `x`'s set in the union-find `parent` (halving the path as it goes).
fn root(parent: &mut [usize], mut x: usize) -> usize {
    while let Some(&p) = parent.get(x) {
        if p == x {
            break;
        }
        let up = parent.get(p).copied().unwrap_or(p);
        if let Some(slot) = parent.get_mut(x) {
            *slot = up;
        }
        x = up;
    }
    x
}

impl Level {
    /// This level as a mesh with a normal at each corner, for a level of a smooth mesh. At each
    /// vertex the triangles are split into smoothing fans: triangles that share an edge there
    /// and turn from each other by less than 35° belong to one fan. Every corner of a fan gets
    /// the one normal summed over the fan, so lighting is continuous across an edge that is not
    /// a crease, and a sharp edge stays sharp. A triangle with an index out of range, a point
    /// not finite or no area is left out; a small triangle with an area is kept.
    #[must_use]
    pub fn smoothed(&self) -> solidcraft_values::Mesh {
        // A vector's direction, however short (the general `normalized` cuts off at 1e-9).
        let unit = |v: Vec3| {
            let length = dot(v, v).sqrt();
            (length.is_finite() && length > 0.0).then(|| Vec3::new(v.x / length, v.y / length, v.z / length))
        };
        // Each triangle's corners, its area-weighted normal (twice its area long) and direction.
        let tris: Vec<Option<([Vec3; 3], Vec3, Vec3)>> = self
            .triangles
            .iter()
            .map(|t| {
                let [a, b, c] = [*self.positions.get(t[0] as usize)?, *self.positions.get(t[1] as usize)?, *self.positions.get(t[2] as usize)?];
                let n = cross(b - a, c - a);
                Some(([a, b, c], n, unit(n)?))
            })
            .collect();
        // The corner of triangle `i` at vertex `v` (corner `3 * i + k`) and its fan, by union-find.
        let corner = |i: usize, v: u32| {
            let t = self.triangles.get(i)?;
            Some(3 * i + t.iter().position(|x| *x == v)?)
        };
        let mut parent: Vec<usize> = (0..3 * self.triangles.len()).collect();
        let mut sides: Vec<(u32, u32, usize)> = Vec::new();
        for (i, t) in self.triangles.iter().enumerate() {
            if tris.get(i).is_some_and(Option::is_some) {
                for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                    sides.push((a.min(b), a.max(b), i));
                }
            }
        }
        sides.sort_unstable();
        for side in sides.chunk_by(|a, b| (a.0, a.1) == (b.0, b.1)) {
            // An edge more than a few triangles meet at is not a surface's: left unsmoothed.
            if side.len() > 16 {
                continue;
            }
            for (x, &(a, b, i)) in side.iter().enumerate() {
                for &(_, _, j) in side.iter().skip(x + 1) {
                    let (Some(Some((_, _, ui))), Some(Some((_, _, uj)))) = (tris.get(i), tris.get(j)) else {
                        continue;
                    };
                    if dot(*ui, *uj) < CREASE_COS {
                        continue;
                    }
                    for end in [a, b] {
                        if let (Some(p), Some(q)) = (corner(i, end), corner(j, end)) {
                            let (rp, rq) = (root(&mut parent, p), root(&mut parent, q));
                            if let Some(slot) = parent.get_mut(rp.max(rq)) {
                                *slot = rp.min(rq);
                            }
                        }
                    }
                }
            }
        }
        // One normal per fan: the sum of its triangles' area-weighted normals.
        let mut sums = vec![Vec3::new(0.0, 0.0, 0.0); parent.len()];
        for (i, tri) in tris.iter().enumerate() {
            let Some((_, n, _)) = tri else { continue };
            for k in 0..3 {
                let r = root(&mut parent, 3 * i + k);
                if let Some(sum) = sums.get_mut(r) {
                    *sum += *n;
                }
            }
        }
        // A normal along an axis is exactly along it: the viewport's studio lighting reads a
        // compass direction from what is left over, so rounding noise would shade each triangle
        // of a flat top differently.
        let clean = |n: Vec3| {
            // The cutoff: on a 10 mm cylinder's flat top the leftover was up to 3e-13, so 1e-9
            // clears it with room to spare. A real tilt that small (1e-9 radians) cannot be seen.
            let zero = |x: f64| if x.abs() < 1e-9 { 0.0 } else { x };
            Vec3::new(zero(n.x), zero(n.y), zero(n.z))
        };
        let mut out = solidcraft_values::Mesh::default();
        for (i, tri) in tris.iter().enumerate() {
            let Some((points, _, own)) = tri else {
                continue;
            };
            let base = u32::try_from(out.positions.len()).unwrap_or(u32::MAX);
            for (k, point) in points.iter().enumerate() {
                let r = root(&mut parent, 3 * i + k);
                out.positions.push(*point);
                let normal = sums.get(r).and_then(|s| unit(*s)).unwrap_or(*own);
                out.normals.push(clean(normal));
            }
            out.triangles.push([base, base + 1, base + 2]);
        }
        out
    }
}
