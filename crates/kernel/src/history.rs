//! Exact face and edge history: for each face and edge of an operation's result, what it came
//! from among the operation's operands, recorded by the code that built it (never sampled).
//!
//! Indices are positions in scx's live id order (the order of [`Body::edges`] and of a mesh's
//! edges). Operand numbers are positions in
//! the operation's own operand list, which each operation documents. A body made by an
//! operation carries its history (see [`Body::history`]); [`History::substitute`] composes an
//! operation with one that made one of its operands.
//!
//! This is what persistent names and face attachments stand on. The document composes each
//! feature's histories into face names (`F5:side:l1`, `F7:blend:…`, `F4:top@F6.2`, see
//! `solidcraft_doc::history_names`); a name is exact only when every operation on the way
//! reported its history. A flat face with an exact name takes a durable sketch attachment by that
//! name (`FaceCertificate::Lineage`, docs/face-attachments.md), so an operation that records its
//! history here gives its faces attachments with no attachment code of its own. An operation
//! that can't should leave its result without one (`Body::without_history`), never guess.

pub use solidcraft_kernel_api::history::{Change, EdgeOrigin, EdgeProv, FaceOrigin, FaceProv, History, Side};

use std::collections::HashMap;

use crate::body::{Body, FaceSource};
use crate::scx::Ids;
use crate::{KernelError, Result};

impl From<solidcraft_kernel_api::history::Failed> for KernelError {
    fn from(e: solidcraft_kernel_api::history::Failed) -> KernelError {
        KernelError::Failed(e.to_string())
    }
}

/// What a [`History`] needs a kernel body for: the history types belong to
/// `solidcraft_kernel_api::history`, so a kernel can report them without this crate.
pub trait BodyHistory {
    /// The history of an operation that keeps every face and edge of its one operand in place
    /// (a rigid move, a rebuild that keeps the topology's order).
    fn identity(body: &Body) -> History;
    /// Check that this history describes `result` made from `operands`: one entry per face and
    /// edge, and every origin within its operand's faces and edges.
    fn check(&self, result: &Body, operands: &[&Body]) -> Result<()>;
    /// The result's face sources, carried from its operands' through this history: a face
    /// kept, modified or split from one face keeps that face's source; a merged face keeps the
    /// source its origins share, if they share one; a generated face has none.
    fn face_sources(&self, operands: &[&Body]) -> Vec<Option<FaceSource>>;
}

impl BodyHistory for History {
    /// The history of an operation that keeps every face and edge of its one operand in place
    /// (a rigid move, a rebuild that keeps the topology's order).
    fn identity(body: &Body) -> History {
        let faces =
            (0..body.face_count()).map(|face| FaceProv { origins: vec![FaceOrigin::Face { operand: 0, face }], change: Change::Kept }).collect();
        let topology = body.topology();
        let edges = (0..topology.edge_count())
            .map(|edge| EdgeProv { faces: topology.edge_faces(edge), origins: vec![EdgeOrigin::Edge { operand: 0, edge }] })
            .collect();
        History { operands: 1, faces, edges }
    }

    /// Check that this history describes `result` made from `operands`: one entry per face and
    /// edge, and every origin within its operand's faces and edges.
    fn check(&self, result: &Body, operands: &[&Body]) -> Result<()> {
        let counts: Vec<(usize, usize)> = operands.iter().map(|b| (b.face_count(), b.edge_count())).collect();
        Ok(self.check_counts((result.face_count(), result.edge_count()), &counts)?)
    }

    /// The result's face sources, carried from its operands' through this history: a face
    /// kept, modified or split from one face keeps that face's source; a merged face keeps the
    /// source its origins share, if they share one; a generated face has none.
    fn face_sources(&self, operands: &[&Body]) -> Vec<Option<FaceSource>> {
        let source = |o: &FaceOrigin| match *o {
            FaceOrigin::Face { operand, face } => operands.get(operand).and_then(|b| b.face_sources()).and_then(|s| s.get(face)).cloned().flatten(),
            _ => None,
        };
        self.faces
            .iter()
            .map(|f| {
                if f.change == Change::Generated {
                    return None;
                }
                let mut sources = f.origins.iter().map(source);
                let first = sources.next().flatten()?;
                sources.all(|s| s.as_ref() == Some(&first)).then_some(first)
            })
            .collect()
    }
}

/// The faces each edge of `body` separates, in id order: each face it bounds, once, in the
/// order of the edge's fins.
pub fn edge_faces(body: &scx_brep::Brep) -> Vec<Vec<usize>> {
    let faces: HashMap<scx_brep::FaceId, usize> = body.faces().enumerate().map(|(i, f)| (f.id(), i)).collect();
    crate::scx::edges_of(body)
        .map(|e| {
            let mut out: Vec<usize> = Vec::with_capacity(2);
            for fin in e.fins() {
                if let Some(&f) = faces.get(&fin.face)
                    && !out.contains(&f)
                {
                    out.push(f);
                }
            }
            out
        })
        .collect()
}

/// The history of `part`, a part cut from operands (`Brep::part`, which keeps ids: no map) or a
/// compound joined of them (`Brep::compound`, each operand's ids moved by its map): every face
/// and edge of the part is its operand's own, kept. `operands`: each operand's ids and its map.
pub(crate) fn of_part(part: &scx_brep::Brep, operands: &[(&Ids, Option<&scx_brep::IdMap>)]) -> History {
    let mut faces_at: HashMap<scx_brep::FaceId, (usize, usize)> = HashMap::new();
    let mut edges_at: HashMap<scx_brep::EdgeId, (usize, usize)> = HashMap::new();
    for (operand, (ids, map)) in operands.iter().enumerate() {
        for (i, &f) in ids.faces.iter().enumerate() {
            if let Some(f) = map.map_or(Some(f), |m| m.face(f)) {
                faces_at.entry(f).or_insert((operand, i));
            }
        }
        for (i, &e) in ids.edges.iter().enumerate() {
            if let Some(e) = map.map_or(Some(e), |m| m.edge(e)) {
                edges_at.entry(e).or_insert((operand, i));
            }
        }
    }
    let faces = part
        .faces()
        .map(|f| FaceProv {
            origins: faces_at.get(&f.id()).map(|&(operand, face)| vec![FaceOrigin::Face { operand, face }]).unwrap_or_default(),
            change: Change::Kept,
        })
        .collect();
    let edges = crate::scx::edges_of(part)
        .zip(edge_faces(part))
        .map(|(e, faces)| EdgeProv {
            faces,
            origins: edges_at.get(&e.id()).map(|&(operand, edge)| vec![EdgeOrigin::Edge { operand, edge }]).unwrap_or_default(),
        })
        .collect();
    History { operands: operands.len(), faces, edges }
}

#[cfg(test)]
#[path = "history_tests.rs"]
mod tests;
