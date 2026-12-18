//! Whether a mesh the repair could not close is closed shells that touch along edges (main's
//! #10986076e9: Convert Mesh explains it rather than reporting holes). scx's repair report has no
//! such diagnosis, so it is made here, on the mesh as given.

use std::collections::{HashMap, HashSet, hash_map::Entry};

type V3 = [f64; 3];
type Tri = [u32; 3];

fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

fn sides([a, b, c]: Tri) -> [(u32, u32); 3] {
    [(a, b), (b, c), (c, a)]
}

fn root(group: &mut [usize], mut i: usize) -> usize {
    loop {
        let up = group.get(i).copied().unwrap_or(i);
        if up == i {
            return i;
        }
        let above = group.get(up).copied().unwrap_or(up);
        if let Some(slot) = group.get_mut(i) {
            *slot = above;
        }
        i = up;
    }
}

/// The edge-connected piece of each triangle, joining only across the sides `joins` allows.
fn pieces_joining(tris: &[Tri], joins: impl Fn((u32, u32)) -> bool) -> Vec<usize> {
    let mut group: Vec<usize> = (0..tris.len()).collect();
    let mut first: HashMap<(u32, u32), usize> = HashMap::new();
    for (index, t) in tris.iter().enumerate() {
        for (a, b) in sides(*t) {
            let side = key(a, b);
            if !joins(side) {
                continue;
            }
            if let Some(&other) = first.get(&side) {
                let (x, y) = (root(&mut group, index), root(&mut group, other));
                if let Some(slot) = group.get_mut(x) {
                    *slot = y;
                }
            } else {
                first.insert(side, index);
            }
        }
    }
    (0..tris.len()).map(|i| root(&mut group, i)).collect()
}

/// Exactly coincident corners as one: each corner's first index with the same coordinates.
fn same_points(positions: &[V3]) -> Option<Vec<u32>> {
    let mut first: HashMap<[u64; 3], u32> = HashMap::new();
    let mut out = Vec::new();
    out.try_reserve_exact(positions.len()).ok()?;
    for (i, p) in positions.iter().enumerate() {
        let i = u32::try_from(i).ok()?;
        out.push(*first.entry(p.map(|c| (c + 0.0).to_bits())).or_insert(i));
    }
    Some(out)
}

fn is_degenerate(points: &[V3], [a, b, c]: Tri) -> bool {
    let (Some(p), Some(q), Some(r)) = (points.get(a as usize), points.get(b as usize), points.get(c as usize)) else {
        return true;
    };
    let u = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
    let v = [r[0] - p[0], r[1] - p[1], r[2] - p[2]];
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    n == [0.0; 3]
}

fn sorted([a, b, c]: Tri) -> Tri {
    let mut t = [a, b, c];
    t.sort_unstable();
    t
}

/// A conservative diagnosis, not a repair: fuse only exactly coincident corners, as an STL gives
/// them, then follow facets across ordinary edges. Each resulting piece must close with opposite
/// edge uses even on the shared edges (used by four facets). An open mesh, an edge used an odd
/// number of times, a duplicate or degenerate facet, or a too large mesh is not diagnosed.
/// `None` when `cancelled` said stop.
pub fn shells_sharing_edges(positions: &[V3], triangles: &[Tri], cancelled: &dyn Fn() -> bool) -> Option<bool> {
    if cancelled() {
        return None;
    }
    let Some(same) = same_points(positions) else { return Some(false) };
    let mut exact = Vec::new();
    if exact.try_reserve_exact(triangles.len()).is_err() {
        return Some(false);
    }
    let mut uses = HashMap::<(u32, u32), u8>::new();
    for (i, t) in triangles.iter().enumerate() {
        if i % 1024 == 0 && cancelled() {
            return None;
        }
        let t = t.map(|c| same.get(c as usize).copied().unwrap_or(c));
        for (a, b) in sides(t) {
            let count = uses.entry(key(a, b)).or_default();
            if *count == 4 {
                return Some(false);
            }
            *count += 1;
        }
        exact.push(t);
    }
    if !uses.values().any(|&count| count == 4) || uses.values().any(|&count| !matches!(count, 2 | 4)) {
        return Some(false);
    }
    let mut groups = pieces_joining(&exact, |side| uses.get(&side) == Some(&2));
    // Removing a shared rim may also split a cap from the rest of its own shell. If two of a
    // shared edge's four facets already lie in one piece, only the other two may be joined.
    // Decide all these joins from the original groups before applying any.
    let mut contacts = HashMap::<(u32, u32), Vec<usize>>::new();
    for (&triangle, &group) in exact.iter().zip(&groups) {
        for (a, b) in sides(triangle) {
            let side = key(a, b);
            if uses.get(&side) == Some(&4) {
                contacts.entry(side).or_default().push(group);
            }
        }
    }
    for (i, mut at_edge) in contacts.into_values().enumerate() {
        if i % 1024 == 0 && cancelled() {
            return None;
        }
        at_edge.sort_unstable();
        let join = match at_edge.as_slice() {
            [a, b, c, d] if a == b && b != c && c == d => continue,
            [a, b, c, d] if a == b && b != c && c != d => (*c, *d),
            [a, b, c, d] if a != b && b == c && c != d => (*a, *d),
            [a, b, c, d] if a != b && b != c && c == d => (*a, *b),
            _ => return Some(false),
        };
        let (a, b) = (root(&mut groups, join.0), root(&mut groups, join.1));
        if let Some(parent) = groups.get_mut(a) {
            *parent = b;
        }
    }
    let mut facets = HashSet::new();
    let mut pairs = HashMap::new();
    for (i, &triangle) in exact.iter().enumerate() {
        if i % 1024 == 0 && cancelled() {
            return None;
        }
        let group = root(&mut groups, i);
        if is_degenerate(positions, triangle) || !facets.insert(sorted(triangle)) {
            return Some(false);
        }
        for (a, b) in sides(triangle) {
            let forward = a < b;
            match pairs.entry((key(a, b), group)) {
                Entry::Vacant(new) => {
                    new.insert(Some(forward));
                }
                Entry::Occupied(mut old) => {
                    if *old.get() != Some(!forward) {
                        return Some(false);
                    }
                    old.insert(None);
                }
            }
        }
    }
    Some(pairs.values().all(Option::is_none))
}

#[cfg(test)]
mod tests {
    use super::*;

    const NEVER: &dyn Fn() -> bool = &|| false;

    /// A closed box from `low` to `high`, facing out.
    fn cuboid(low: V3, high: V3) -> (Vec<V3>, Vec<Tri>) {
        let points = (0..8u32)
            .map(|i| {
                [if i & 1 == 0 { low[0] } else { high[0] }, if i & 2 == 0 { low[1] } else { high[1] }, if i & 4 == 0 { low[2] } else { high[2] }]
            })
            .collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let triangles = quads.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect();
        (points, triangles)
    }

    /// Main's case: a box plugs the square opening of a plate, touching its top rim with
    /// separate corners there, as an STL gives them. A genuinely open input and one with a
    /// duplicate facet are not diagnosed as shells.
    #[test]
    fn closed_shells_sharing_edges_are_told_from_holes() {
        let outer = [[-15., -15.], [15., -15.], [15., 15.], [-15., 15.]];
        let inner = [[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]];
        let mut points = Vec::new();
        for (ring, z) in [(outer, 0.), (outer, 10.), (inner, 0.), (inner, 10.)] {
            points.extend(ring.map(|[x, y]| [x, y, z]));
        }
        let mut triangles = Vec::new();
        let mut quad = |[a, b, c, d]: [u32; 4]| triangles.extend([[a, b, c], [a, c, d]]);
        for i in 0..4 {
            let j = (i + 1) % 4;
            quad([i, j, 4 + j, 4 + i]);
            quad([8 + j, 8 + i, 12 + i, 12 + j]);
            quad([4 + i, 4 + j, 12 + j, 12 + i]);
            quad([j, i, 8 + i, 8 + j]);
        }
        let (box_points, box_triangles) = cuboid([-5., -5., 10.], [5., 5., 20.]);
        points.extend(box_points);
        triangles.extend(box_triangles.into_iter().map(|t| t.map(|c| c + 16)));
        assert_eq!(shells_sharing_edges(&points, &triangles, NEVER), Some(true));
        assert_eq!(shells_sharing_edges(&points, &triangles[1..], NEVER), Some(false));
        triangles.push(triangles[0]);
        assert_eq!(shells_sharing_edges(&points, &triangles, NEVER), Some(false));
        assert_eq!(shells_sharing_edges(&points, &triangles, &|| true), None);
    }
}
