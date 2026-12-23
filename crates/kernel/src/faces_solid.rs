//! A closed solid given as its faces ([`faces::Solid`], made by Convert Mesh's Reconstruct fitting
//! in `solidcraft-feature-mesh-fit`) built into a body. For now its faces are written as STEP entities with
//! scx-p21's writer and read back with SolidCraft's own STEP import, so the body is made and
//! checked like any imported part; the kernel layer's own builder will replace that round trip.

use scx_p21::part42::geom::{BSplineCurve, Curve, CurveForm, KnotSpec, Logical, Placement, Surface, Vector};
use scx_p21::part42::write as geom;
use scx_p21::{Exchange, FileDescription, FileName, Header, Instance, Param, Record, Writer};
use solidcraft_kernel_api::faces::{self, Frame};

use crate::body::Body;
use crate::{KernelError, Result};

/// The body of `solid`.
///
/// # Errors
/// A solid that names an edge or vertex it does not have, has a coordinate that is not finite, does
/// not close, is too large for the round trip ([`fits_the_reader`]), that the STEP import does not
/// accept as one body, or that the kernel's check fails ([`usable`]).
pub fn solid_from_faces(solid: &faces::Solid) -> Result<Body> {
    let step = crate::guard("building a solid from its faces", || step_text(solid))?;
    fits_the_reader(step.len(), crate::step_max_bytes())?;
    let read = crate::step_in::step_import(&step)?;
    let mut bodies = read.bodies.into_iter();
    match (bodies.next(), bodies.next()) {
        (Some(one), None) if one.closed => usable(one.body),
        (Some(_), None) => Err(KernelError::Invalid("the solid's faces do not close: an edge is used by one face only".into())),
        (None, _) => Err(KernelError::Failed(format!("the solid's faces did not make a body: {}", read.warnings.join("; ")))),
        (Some(_), Some(_)) => Err(KernelError::Failed("the solid's faces made several bodies".into())),
    }
}

/// `body` when the kernel's check passes it (a pass with warnings is a pass) or does not run on it
/// (a check that cannot run is no failure: the import keeps such a part too). A body the check
/// fails (a face whose edges partly coincide, an edge beside a face's seam) is refused here, naming
/// the findings, with the Standard method as the way round: the modelling features after Convert
/// Mesh (a split, a cut), and Repair Part, refuse it anyway (#31225). Work that was stopped stops
/// here too.
fn usable(body: Body) -> Result<Body> {
    match crate::validation::failing_check(&body) {
        Ok(crate::validation::Checked::Failed(failure)) => Err(KernelError::Invalid(format!(
            "the reconstructed solid fails the kernel's check, so modelling features would refuse it ({failure}): convert the mesh with the Standard method instead"
        ))),
        Err(stopped) if crate::watch::cancelled() => Err(stopped),
        _ => Ok(body),
    }
}

/// The faces written out (`bytes` of STEP text) must fit what the STEP reader takes now, `limit`
/// ([`crate::step_max_bytes`]: the parser's default, or the larger Largest file to open). A dense
/// mesh's Reconstruct can fit more faces than that (#29105): the refusal says so in Convert Mesh's
/// terms, with the way round, rather than as a STEP file, since the user opened none. Main also
/// refuses more than 500,000 faces (#36314), its reader's limit in one solid; scx's has none.
fn fits_the_reader(bytes: usize, limit: usize) -> Result<()> {
    if bytes <= limit {
        return Ok(());
    }
    let mb = |b: usize| b.div_ceil(1 << 20);
    Err(KernelError::Failed(format!(
        "the reconstructed solid has too many faces to build ({} MB of faces, at most {} MB): reduce the mesh first (Reduce Mesh), then convert it",
        mb(bytes),
        mb(limit)
    )))
}

fn s(text: &str) -> Param {
    Param::Str(text.to_string())
}

fn r(id: u64) -> Param {
    Param::Ref(id)
}

fn refs(ids: &[u64]) -> Param {
    Param::List(ids.iter().map(|i| r(*i)).collect())
}

fn logical(v: bool) -> Param {
    Param::Enum(if v { "T" } else { "F" }.into())
}

fn placement(f: &Frame) -> Placement {
    Placement { origin: f.origin, axis: Some(f.axis), ref_direction: Some(f.ref_dir) }
}

fn curve(c: &faces::Curve) -> Curve {
    match c {
        faces::Curve::Line { origin, dir, length } => {
            Curve::Line { origin: *origin, vector: Vector { orientation: *dir, magnitude: *length, scale: [1.0; 3] } }
        }
        faces::Curve::Circle { frame, radius } => Curve::Circle { position: placement(frame), radius: *radius },
        faces::Curve::BSpline { degree, control, knots } => {
            // STEP lists each distinct knot once, with how many times it counts.
            let (mut distinct, mut multiplicities): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
            for &k in knots {
                match (distinct.last(), multiplicities.last_mut()) {
                    (Some(&last), Some(m)) if last == k => *m += 1,
                    _ => {
                        distinct.push(k);
                        multiplicities.push(1);
                    }
                }
            }
            Curve::BSpline(Box::new(BSplineCurve {
                degree: *degree,
                points: control.clone(),
                weights: None,
                knots: distinct,
                multiplicities,
                form: CurveForm::Unspecified,
                closed: Logical::False,
                self_intersect: Logical::False,
                knot_spec: KnotSpec::Unspecified,
            }))
        }
    }
}

fn surface(f: &faces::Surface) -> Surface {
    match f {
        faces::Surface::Plane { frame } => Surface::Plane { position: placement(frame) },
        faces::Surface::Cylinder { frame, radius } => Surface::Cylinder { position: placement(frame), radius: *radius },
        faces::Surface::Cone { frame, radius, half_angle } => Surface::Cone { position: placement(frame), radius: *radius, semi_angle: *half_angle },
        faces::Surface::Sphere { frame, radius } => Surface::Sphere { position: placement(frame), radius: *radius },
        faces::Surface::Torus { frame, major, minor } => Surface::Torus { position: placement(frame), major_radius: *major, minor_radius: *minor },
    }
}

/// The solid as an AP214 exchange file: one MANIFOLD_SOLID_BREP, every face an ADVANCED_FACE on
/// its surface, every edge an EDGE_CURVE on its line, circle or B-spline, in millimetres and
/// radians, with the solid's tolerance as the context's accuracy.
fn step_text(b: &faces::Solid) -> Result<String> {
    let broken = |what: &str| KernelError::Invalid(format!("the solid's faces {what}"));
    // A write the writer refuses: a coordinate that is not a finite number.
    let bad = |e: scx_p21::P21Error| KernelError::Invalid(format!("the solid's faces have a coordinate that is not a finite number ({e})"));
    let mut w = Writer::new();
    let add = |w: &mut Writer, name: &str, params: Vec<Param>| w.add_distinct(Instance::simple(name, params)).map_err(bad);
    let complex = |w: &mut Writer, parts: Vec<(&str, Vec<Param>)>| {
        w.add_distinct(Instance::complex(parts.into_iter().map(|(n, p)| Record::new(n, p)).collect())).map_err(bad)
    };
    let app = add(&mut w, "APPLICATION_CONTEXT", vec![s("automotive design")])?;
    add(&mut w, "APPLICATION_PROTOCOL_DEFINITION", vec![s("international standard"), s("automotive_design"), Param::Int(2000), r(app)])?;
    let pctx = add(&mut w, "PRODUCT_CONTEXT", vec![s(""), r(app), s("mechanical")])?;
    let pdctx = add(&mut w, "PRODUCT_DEFINITION_CONTEXT", vec![s("part definition"), r(app), s("design")])?;
    let prod = add(&mut w, "PRODUCT", vec![s("Solid"), s("Solid"), s(""), refs(&[pctx])])?;
    let pdf = add(&mut w, "PRODUCT_DEFINITION_FORMATION", vec![s(""), s(""), r(prod)])?;
    let pd = add(&mut w, "PRODUCT_DEFINITION", vec![s("design"), s(""), r(pdf), r(pdctx)])?;
    let pds = add(&mut w, "PRODUCT_DEFINITION_SHAPE", vec![s(""), s(""), r(pd)])?;
    let mm = complex(
        &mut w,
        vec![
            ("LENGTH_UNIT", vec![]),
            ("NAMED_UNIT", vec![Param::Derived]),
            ("SI_UNIT", vec![Param::Enum("MILLI".into()), Param::Enum("METRE".into())]),
        ],
    )?;
    let rad = complex(
        &mut w,
        vec![("NAMED_UNIT", vec![Param::Derived]), ("PLANE_ANGLE_UNIT", vec![]), ("SI_UNIT", vec![Param::Unset, Param::Enum("RADIAN".into())])],
    )?;
    let sr = complex(
        &mut w,
        vec![("NAMED_UNIT", vec![Param::Derived]), ("SI_UNIT", vec![Param::Unset, Param::Enum("STERADIAN".into())]), ("SOLID_ANGLE_UNIT", vec![])],
    )?;
    let unc = add(
        &mut w,
        "UNCERTAINTY_MEASURE_WITH_UNIT",
        vec![Param::typed("LENGTH_MEASURE", Param::Real(b.tolerance)), r(mm), s("distance_accuracy_value"), s("confusion accuracy")],
    )?;
    let ctx = complex(
        &mut w,
        vec![
            ("GEOMETRIC_REPRESENTATION_CONTEXT", vec![Param::Int(3)]),
            ("GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT", vec![refs(&[unc])]),
            ("GLOBAL_UNIT_ASSIGNED_CONTEXT", vec![refs(&[mm, rad, sr])]),
            ("REPRESENTATION_CONTEXT", vec![s("3D"), s("3D")]),
        ],
    )?;

    // Each vertex's entity, written when an edge first reaches it.
    let mut vertex = vec![None; b.vertices.len()];
    let mut edges = Vec::with_capacity(b.edges.len());
    for e in &b.edges {
        let mut ends = [0; 2];
        for (end, v) in ends.iter_mut().zip([e.start, e.end]) {
            let slot = vertex.get_mut(v).ok_or_else(|| broken("name a vertex they do not have"))?;
            *end = match *slot {
                Some(id) => id,
                None => {
                    let p = b.vertices.get(v).copied().ok_or_else(|| broken("name a vertex they do not have"))?;
                    let pt = geom::point(&mut w, p).map_err(bad)?;
                    let id = add(&mut w, "VERTEX_POINT", vec![s(""), r(pt)])?;
                    *slot = Some(id);
                    id
                }
            };
        }
        let c = geom::curve(&mut w, &curve(&e.curve)).map_err(bad)?;
        edges.push(add(&mut w, "EDGE_CURVE", vec![s(""), r(ends[0]), r(ends[1]), r(c), logical(true)])?);
    }
    let mut shell = Vec::with_capacity(b.faces.len());
    for f in &b.faces {
        let sf = geom::surface(&mut w, &surface(&f.surface)).map_err(bad)?;
        let mut bounds = Vec::with_capacity(f.loops.len());
        for lp in &f.loops {
            let mut oriented = Vec::with_capacity(lp.len());
            for &(e, forward) in lp {
                let edge = edges.get(e).copied().ok_or_else(|| broken("name an edge they do not have"))?;
                oriented.push(add(&mut w, "ORIENTED_EDGE", vec![s(""), Param::Derived, Param::Derived, r(edge), logical(forward)])?);
            }
            let lid = add(&mut w, "EDGE_LOOP", vec![s(""), refs(&oriented)])?;
            bounds.push(add(&mut w, "FACE_BOUND", vec![s(""), r(lid), logical(true)])?);
        }
        shell.push(add(&mut w, "ADVANCED_FACE", vec![s(""), refs(&bounds), r(sf), logical(f.same_sense)])?);
    }
    let closed = add(&mut w, "CLOSED_SHELL", vec![s(""), refs(&shell)])?;
    let solid = add(&mut w, "MANIFOLD_SOLID_BREP", vec![s(""), r(closed)])?;
    let origin =
        geom::placement(&mut w, &Placement { origin: [0.0; 3], axis: Some([0.0, 0.0, 1.0]), ref_direction: Some([1.0, 0.0, 0.0]) }).map_err(bad)?;
    let rep = add(&mut w, "ADVANCED_BREP_SHAPE_REPRESENTATION", vec![s(""), refs(&[solid, origin]), r(ctx)])?;
    add(&mut w, "SHAPE_DEFINITION_REPRESENTATION", vec![r(pds), r(rep)])?;
    let description = FileDescription { description: vec![String::new()], implementation_level: "2;1".to_owned() };
    let name = FileName { name: "Solid.step".to_owned(), ..FileName::default() };
    let header = Header::new(&description, &name, &["AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }".to_owned()]);
    scx_p21::write(&Exchange::new(header, w.finish(None))).map_err(|e| KernelError::Failed(format!("the solid's faces as STEP: {e}")))
}

#[cfg(test)]
#[path = "faces_solid_tests.rs"]
mod tests;
