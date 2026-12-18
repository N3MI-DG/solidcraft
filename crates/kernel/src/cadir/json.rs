//! scx's neutral model (`scx_cadir_model::Model`) as JSON, field by field, and read back
//! (decision 69). scx-cadir-model is plain data with no serialisation of its own (std only), so
//! this is the smallest faithful form of it: every field of every type, named as the model names
//! it, enums as `{"<variant>": {..}}` (a unit variant as its name), numbers as JSON numbers
//! (serde_json writes the shortest text that reads back to the same bits). Nothing is judged:
//! the reader checks the shape only; [`super::read`] checks the model.

use scx_cadir_model as x;
use serde_json::{Map, Value, json};

/// The JSON form's version, written as `"format"`.
pub const FORMAT: &str = "scx-cadir-model/1";

type R<T> = Result<T, String>;

/// `model` as JSON.
///
/// # Errors
/// A number that is not finite (JSON has none), naming where it is.
pub fn to_json(model: &x::Model) -> R<Value> {
    Ok(json!({
        "format": FORMAT,
        "units": units(&model.units)?,
        "tolerance": opt_num(model.tolerance)?,
        "description": model.description,
        "bodies": model.bodies.iter().map(body).collect::<R<Vec<_>>>()?,
        "regions": model.regions.iter().map(|r| json!({"id": r.id, "body": r.body, "shells": r.shells})).collect::<Vec<_>>(),
        "shells": model.shells.iter().map(|s| json!({
            "id": s.id, "region": s.region, "faces": s.faces, "wire_edges": s.wire_edges, "free_vertices": s.free_vertices,
        })).collect::<Vec<_>>(),
        "faces": model.faces.iter().map(face).collect::<R<Vec<_>>>()?,
        "loops": model.loops.iter().map(|l| json!({"id": l.id, "face": l.face, "boundary": match &l.boundary {
            x::Boundary::Vertex(v) => json!({"vertex": v}),
            x::Boundary::Ring(c) => json!({"ring": c}),
        }})).collect::<Vec<_>>(),
        "coedges": model.coedges.iter().map(coedge).collect::<R<Vec<_>>>()?,
        "edges": model.edges.iter().map(edge).collect::<R<Vec<_>>>()?,
        "vertices": model.vertices.iter().map(|v| Ok(json!({"id": v.id, "point": nums(&v.point)?, "tolerance": opt_num(v.tolerance)?}))).collect::<R<Vec<_>>>()?,
        "curves": model.curves.iter().map(|c| Ok(json!({"id": c.id, "carrier": curve(&c.carrier)?}))).collect::<R<Vec<_>>>()?,
        "surfaces": model.surfaces.iter().map(|s| Ok(json!({"id": s.id, "carrier": surface(&s.carrier)?}))).collect::<R<Vec<_>>>()?,
    }))
}

/// A model read from [`to_json`]'s form.
///
/// # Errors
/// A field missing or of the wrong kind, or another format, naming where.
pub fn from_json(v: &Value) -> R<x::Model> {
    let o = obj(v, "the model")?;
    match o.get("format").and_then(Value::as_str) {
        Some(FORMAT) => {}
        other => return Err(format!("not a {FORMAT} model (format {other:?})")),
    }
    Ok(x::Model {
        units: read_units(field(o, "units")?)?,
        tolerance: opt_f(o, "tolerance")?,
        description: strings(field(o, "description")?, "description")?,
        bodies: list(o, "bodies", read_body)?,
        regions: list(o, "regions", |r| {
            let r = obj(r, "a region")?;
            Ok(x::Region { id: s(r, "id")?, body: s(r, "body")?, shells: strings(field(r, "shells")?, "shells")? })
        })?,
        shells: list(o, "shells", |v| {
            let v = obj(v, "a shell")?;
            Ok(x::Shell {
                id: s(v, "id")?,
                region: s(v, "region")?,
                faces: strings(field(v, "faces")?, "faces")?,
                wire_edges: strings(field(v, "wire_edges")?, "wire_edges")?,
                free_vertices: strings(field(v, "free_vertices")?, "free_vertices")?,
            })
        })?,
        faces: list(o, "faces", read_face)?,
        loops: list(o, "loops", |v| {
            let v = obj(v, "a loop")?;
            let (tag, inner) = variant(field(v, "boundary")?, "a loop boundary")?;
            let boundary = match tag {
                "vertex" => x::Boundary::Vertex(string(inner, "a loop's vertex")?),
                "ring" => x::Boundary::Ring(strings(inner, "a loop's ring")?),
                t => return Err(format!("a loop boundary `{t}`")),
            };
            Ok(x::Loop { id: s(v, "id")?, face: s(v, "face")?, boundary })
        })?,
        coedges: list(o, "coedges", read_coedge)?,
        edges: list(o, "edges", read_edge)?,
        vertices: list(o, "vertices", |v| {
            let v = obj(v, "a vertex")?;
            Ok(x::Vertex { id: s(v, "id")?, point: arr3(field(v, "point")?)?, tolerance: opt_f(v, "tolerance")? })
        })?,
        curves: list(o, "curves", |v| {
            let v = obj(v, "a curve")?;
            Ok(x::Curve { id: s(v, "id")?, carrier: read_curve(field(v, "carrier")?)? })
        })?,
        surfaces: list(o, "surfaces", |v| {
            let v = obj(v, "a surface")?;
            Ok(x::Surface { id: s(v, "id")?, carrier: read_surface(field(v, "carrier")?)? })
        })?,
    })
}

// --- writing ---

fn num(f: f64) -> R<Value> {
    serde_json::Number::from_f64(f).map(Value::Number).ok_or_else(|| format!("the number {f} is not finite"))
}

fn opt_num(f: Option<f64>) -> R<Value> {
    f.map_or(Ok(Value::Null), num)
}

fn nums(fs: &[f64]) -> R<Value> {
    Ok(Value::Array(fs.iter().map(|f| num(*f)).collect::<R<_>>()?))
}

fn points<const N: usize>(ps: &[[f64; N]]) -> R<Value> {
    Ok(Value::Array(ps.iter().map(|p| nums(p)).collect::<R<_>>()?))
}

fn sense(s: x::Sense) -> &'static str {
    match s {
        x::Sense::Forward => "forward",
        x::Sense::Reversed => "reversed",
    }
}

fn units(u: &x::LengthUnit) -> R<Value> {
    Ok(match u {
        x::LengthUnit::Millimetre => json!("millimetre"),
        x::LengthUnit::Centimetre => json!("centimetre"),
        x::LengthUnit::Metre => json!("metre"),
        x::LengthUnit::Inch => json!("inch"),
        x::LengthUnit::Foot => json!("foot"),
        x::LengthUnit::Other { name, millimetres } => json!({"other": {"name": name, "millimetres": num(*millimetres)?}}),
    })
}

fn placement(p: &x::Placement) -> R<Value> {
    Ok(Value::Array(p.rows.iter().map(|r| nums(r)).collect::<R<_>>()?))
}

fn frame(f: &x::Frame) -> R<Value> {
    Ok(json!({"origin": nums(&f.origin)?, "axis": nums(&f.axis)?, "x": nums(&f.x)?}))
}

fn body(b: &x::Body) -> R<Value> {
    let kind = match b.kind {
        x::BodyKind::Solid => "solid",
        x::BodyKind::Sheet => "sheet",
        x::BodyKind::Wire => "wire",
        x::BodyKind::General => "general",
    };
    Ok(json!({
        "id": b.id, "name": b.name, "kind": kind, "regions": b.regions,
        "placement": b.placement.as_ref().map(placement).transpose()?,
    }))
}

fn face(f: &x::Face) -> R<Value> {
    let loops = match &f.loops {
        x::FaceLoops::Unspecified(l) => json!({"unspecified": l}),
        x::FaceLoops::Classified { outer, inner } => json!({"classified": {"outer": outer, "inner": inner}}),
    };
    Ok(json!({
        "id": f.id, "shell": f.shell, "surface": f.surface, "sense": sense(f.sense), "loops": loops,
        "tolerance": opt_num(f.tolerance)?,
    }))
}

fn coedge(c: &x::Coedge) -> R<Value> {
    let pcurve = match &c.pcurve {
        None => Value::Null,
        Some(x::Pcurve::Line { origin, direction }) => json!({"line": {"origin": nums(origin)?, "direction": nums(direction)?}}),
        Some(x::Pcurve::Circle { centre, x, radius, sense: s }) => {
            json!({"circle": {"centre": nums(centre)?, "x": nums(x)?, "radius": num(*radius)?, "sense": sense(*s)}})
        }
        Some(x::Pcurve::Ellipse { centre, x, major, minor, sense: s }) => json!({"ellipse": {
            "centre": nums(centre)?, "x": nums(x)?, "major": num(*major)?, "minor": num(*minor)?, "sense": sense(*s),
        }}),
        Some(x::Pcurve::Nurbs(n)) => json!({"nurbs": {
            "degree": n.degree, "knots": nums(&n.knots)?, "points": points(&n.points)?,
            "weights": n.weights.as_deref().map(nums).transpose()?,
        }}),
    };
    Ok(json!({"id": c.id, "owner_loop": c.owner_loop, "edge": c.edge, "sense": sense(c.sense), "pcurve": pcurve}))
}

fn edge(e: &x::Edge) -> R<Value> {
    let carrier = match &e.carrier {
        x::EdgeCarrier::Free => json!("free"),
        x::EdgeCarrier::Endpoints(t) => json!({"endpoints": nums(t)?}),
        x::EdgeCarrier::Curve(c) => json!({"curve": c}),
        x::EdgeCarrier::Bounded { curve, interval } => json!({"bounded": {"curve": curve, "interval": nums(interval)?}}),
    };
    Ok(json!({"id": e.id, "carrier": carrier, "start": e.start, "end": e.end, "tolerance": opt_num(e.tolerance)?}))
}

fn curve(c: &x::CurveCarrier) -> R<Value> {
    Ok(match c {
        x::CurveCarrier::Line { origin, direction } => json!({"line": {"origin": nums(origin)?, "direction": nums(direction)?}}),
        x::CurveCarrier::Circle { frame: f, radius } => json!({"circle": {"frame": frame(f)?, "radius": num(*radius)?}}),
        x::CurveCarrier::Ellipse { frame: f, major, minor } => {
            json!({"ellipse": {"frame": frame(f)?, "major": num(*major)?, "minor": num(*minor)?}})
        }
        x::CurveCarrier::Parabola { frame: f, focal } => json!({"parabola": {"frame": frame(f)?, "focal": num(*focal)?}}),
        x::CurveCarrier::Hyperbola { frame: f, major, minor } => {
            json!({"hyperbola": {"frame": frame(f)?, "major": num(*major)?, "minor": num(*minor)?}})
        }
        x::CurveCarrier::Nurbs(n) => json!({"nurbs": {
            "degree": n.degree, "knots": nums(&n.knots)?, "points": points(&n.points)?,
            "weights": n.weights.as_deref().map(nums).transpose()?, "periodic": n.periodic,
        }}),
        x::CurveCarrier::Polyline { points: p } => json!({"polyline": {"points": points(p)?}}),
        x::CurveCarrier::Degenerate { point } => json!({"degenerate": {"point": nums(point)?}}),
        x::CurveCarrier::Placed { basis, placement: p } => json!({"placed": {"basis": basis, "placement": placement(p)?}}),
        x::CurveCarrier::Other { kind } => json!({"other": {"kind": kind}}),
    })
}

fn surface(s: &x::SurfaceCarrier) -> R<Value> {
    Ok(match s {
        x::SurfaceCarrier::Plane { frame: f } => json!({"plane": {"frame": frame(f)?}}),
        x::SurfaceCarrier::Cylinder { frame: f, radius } => json!({"cylinder": {"frame": frame(f)?, "radius": num(*radius)?}}),
        x::SurfaceCarrier::Cone { frame: f, radius, half_angle } => {
            json!({"cone": {"frame": frame(f)?, "radius": num(*radius)?, "half_angle": num(*half_angle)?}})
        }
        x::SurfaceCarrier::Sphere { frame: f, radius } => json!({"sphere": {"frame": frame(f)?, "radius": num(*radius)?}}),
        x::SurfaceCarrier::Torus { frame: f, major, minor } => {
            json!({"torus": {"frame": frame(f)?, "major": num(*major)?, "minor": num(*minor)?}})
        }
        x::SurfaceCarrier::Nurbs(n) => json!({"nurbs": {
            "u_degree": n.u_degree, "v_degree": n.v_degree, "u_knots": nums(&n.u_knots)?, "v_knots": nums(&n.v_knots)?,
            "points": Value::Array(n.points.iter().map(|r| points(r)).collect::<R<_>>()?),
            "weights": n.weights.as_ref().map(|w| w.iter().map(|r| nums(r)).collect::<R<Vec<_>>>()).transpose()?,
            "u_periodic": n.u_periodic, "v_periodic": n.v_periodic,
        }}),
        x::SurfaceCarrier::Extrusion { profile, vector } => json!({"extrusion": {"profile": profile, "vector": nums(vector)?}}),
        x::SurfaceCarrier::Revolution { profile, origin, axis } => {
            json!({"revolution": {"profile": profile, "origin": nums(origin)?, "axis": nums(axis)?}})
        }
        x::SurfaceCarrier::Placed { basis, placement: p } => json!({"placed": {"basis": basis, "placement": placement(p)?}}),
        x::SurfaceCarrier::Other { kind } => json!({"other": {"kind": kind}}),
    })
}

// --- reading ---

fn obj<'a>(v: &'a Value, what: &str) -> R<&'a Map<String, Value>> {
    v.as_object().ok_or_else(|| format!("{what} is not an object"))
}

fn field<'a>(o: &'a Map<String, Value>, k: &str) -> R<&'a Value> {
    o.get(k).ok_or_else(|| format!("`{k}` is missing"))
}

fn f(v: &Value, what: &str) -> R<f64> {
    v.as_f64().ok_or_else(|| format!("{what} is not a number"))
}

fn fk(o: &Map<String, Value>, k: &str) -> R<f64> {
    f(field(o, k)?, k)
}

fn opt_f(o: &Map<String, Value>, k: &str) -> R<Option<f64>> {
    match o.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => f(v, k).map(Some),
    }
}

fn string(v: &Value, what: &str) -> R<String> {
    v.as_str().map(str::to_string).ok_or_else(|| format!("{what} is not a string"))
}

fn s(o: &Map<String, Value>, k: &str) -> R<String> {
    string(field(o, k)?, k)
}

fn strings(v: &Value, what: &str) -> R<Vec<String>> {
    v.as_array().ok_or_else(|| format!("{what} is not a list"))?.iter().map(|e| string(e, what)).collect()
}

fn boolean(o: &Map<String, Value>, k: &str) -> R<bool> {
    field(o, k)?.as_bool().ok_or_else(|| format!("`{k}` is not true or false"))
}

fn degree(o: &Map<String, Value>, k: &str) -> R<u32> {
    field(o, k)?.as_u64().and_then(|d| u32::try_from(d).ok()).ok_or_else(|| format!("`{k}` is not a degree"))
}

fn list<T>(o: &Map<String, Value>, k: &str, each: impl Fn(&Value) -> R<T>) -> R<Vec<T>> {
    field(o, k)?
        .as_array()
        .ok_or_else(|| format!("`{k}` is not a list"))?
        .iter()
        .enumerate()
        .map(|(i, v)| each(v).map_err(|e| format!("{k}[{i}]: {e}")))
        .collect()
}

fn floats(v: &Value, what: &str) -> R<Vec<f64>> {
    v.as_array().ok_or_else(|| format!("{what} is not a list"))?.iter().map(|e| f(e, what)).collect()
}

fn arr<const N: usize>(v: &Value) -> R<[f64; N]> {
    floats(v, "a point")?.try_into().map_err(|p: Vec<f64>| format!("{} numbers where {N} belong", p.len()))
}

fn arr3(v: &Value) -> R<[f64; 3]> {
    arr::<3>(v)
}

fn pts<const N: usize>(v: &Value) -> R<Vec<[f64; N]>> {
    v.as_array().ok_or_else(|| "points are not a list".to_string())?.iter().map(arr::<N>).collect()
}

/// The data of a kind written as its name alone.
static NOTHING: Value = Value::Null;

fn variant<'a>(v: &'a Value, what: &str) -> R<(&'a str, &'a Value)> {
    match v {
        Value::String(t) => Ok((t.as_str(), &NOTHING)),
        Value::Object(o) if o.len() == 1 => o.iter().next().map(|(k, v)| (k.as_str(), v)).ok_or_else(|| format!("{what} is empty")),
        _ => Err(format!("{what} is not one kind")),
    }
}

fn read_sense(v: &Value) -> R<x::Sense> {
    match v.as_str() {
        Some("forward") => Ok(x::Sense::Forward),
        Some("reversed") => Ok(x::Sense::Reversed),
        _ => Err(format!("a sense {v}")),
    }
}

fn read_units(v: &Value) -> R<x::LengthUnit> {
    let (tag, inner) = variant(v, "the units")?;
    Ok(match tag {
        "millimetre" => x::LengthUnit::Millimetre,
        "centimetre" => x::LengthUnit::Centimetre,
        "metre" => x::LengthUnit::Metre,
        "inch" => x::LengthUnit::Inch,
        "foot" => x::LengthUnit::Foot,
        "other" => {
            let o = obj(inner, "other units")?;
            x::LengthUnit::Other { name: s(o, "name")?, millimetres: fk(o, "millimetres")? }
        }
        t => return Err(format!("units `{t}`")),
    })
}

fn read_placement(v: &Value) -> R<x::Placement> {
    let rows = v.as_array().ok_or_else(|| "a placement is not a list".to_string())?.iter().map(arr::<4>).collect::<R<Vec<_>>>()?;
    let rows: [[f64; 4]; 3] = rows.try_into().map_err(|r: Vec<[f64; 4]>| format!("a placement of {} rows", r.len()))?;
    Ok(x::Placement { rows })
}

fn read_frame(o: &Map<String, Value>) -> R<x::Frame> {
    let f = obj(field(o, "frame")?, "a frame")?;
    Ok(x::Frame { origin: arr3(field(f, "origin")?)?, axis: arr3(field(f, "axis")?)?, x: arr3(field(f, "x")?)? })
}

fn read_body(v: &Value) -> R<x::Body> {
    let o = obj(v, "a body")?;
    let kind = match field(o, "kind")?.as_str() {
        Some("solid") => x::BodyKind::Solid,
        Some("sheet") => x::BodyKind::Sheet,
        Some("wire") => x::BodyKind::Wire,
        Some("general") => x::BodyKind::General,
        k => return Err(format!("a body kind {k:?}")),
    };
    let name = match o.get("name") {
        None | Some(Value::Null) => None,
        Some(n) => Some(string(n, "a body's name")?),
    };
    let placement = match o.get("placement") {
        None | Some(Value::Null) => None,
        Some(p) => Some(read_placement(p)?),
    };
    Ok(x::Body { id: s(o, "id")?, name, kind, regions: strings(field(o, "regions")?, "regions")?, placement })
}

fn read_face(v: &Value) -> R<x::Face> {
    let o = obj(v, "a face")?;
    let (tag, inner) = variant(field(o, "loops")?, "a face's loops")?;
    let loops = match tag {
        "unspecified" => x::FaceLoops::Unspecified(strings(inner, "loops")?),
        "classified" => {
            let c = obj(inner, "classified loops")?;
            x::FaceLoops::Classified { outer: s(c, "outer")?, inner: strings(field(c, "inner")?, "inner loops")? }
        }
        t => return Err(format!("face loops `{t}`")),
    };
    Ok(x::Face {
        id: s(o, "id")?,
        shell: s(o, "shell")?,
        surface: s(o, "surface")?,
        sense: read_sense(field(o, "sense")?)?,
        loops,
        tolerance: opt_f(o, "tolerance")?,
    })
}

fn opt_floats(o: &Map<String, Value>, k: &str) -> R<Option<Vec<f64>>> {
    match o.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => floats(v, k).map(Some),
    }
}

fn read_coedge(v: &Value) -> R<x::Coedge> {
    let o = obj(v, "a coedge")?;
    let pcurve = match o.get("pcurve") {
        None | Some(Value::Null) => None,
        Some(p) => {
            let (tag, inner) = variant(p, "a pcurve")?;
            let i = obj(inner, "a pcurve")?;
            Some(match tag {
                "line" => x::Pcurve::Line { origin: arr(field(i, "origin")?)?, direction: arr(field(i, "direction")?)? },
                "circle" => x::Pcurve::Circle {
                    centre: arr(field(i, "centre")?)?,
                    x: arr(field(i, "x")?)?,
                    radius: fk(i, "radius")?,
                    sense: read_sense(field(i, "sense")?)?,
                },
                "ellipse" => x::Pcurve::Ellipse {
                    centre: arr(field(i, "centre")?)?,
                    x: arr(field(i, "x")?)?,
                    major: fk(i, "major")?,
                    minor: fk(i, "minor")?,
                    sense: read_sense(field(i, "sense")?)?,
                },
                "nurbs" => x::Pcurve::Nurbs(x::NurbsPcurve {
                    degree: degree(i, "degree")?,
                    knots: floats(field(i, "knots")?, "knots")?,
                    points: pts::<2>(field(i, "points")?)?,
                    weights: opt_floats(i, "weights")?,
                }),
                t => return Err(format!("a pcurve `{t}`")),
            })
        }
    };
    Ok(x::Coedge { id: s(o, "id")?, owner_loop: s(o, "owner_loop")?, edge: s(o, "edge")?, sense: read_sense(field(o, "sense")?)?, pcurve })
}

fn read_edge(v: &Value) -> R<x::Edge> {
    let o = obj(v, "an edge")?;
    let (tag, inner) = variant(field(o, "carrier")?, "an edge's carrier")?;
    let carrier = match tag {
        "free" => x::EdgeCarrier::Free,
        "endpoints" => x::EdgeCarrier::Endpoints(arr(inner)?),
        "curve" => x::EdgeCarrier::Curve(string(inner, "an edge's curve")?),
        "bounded" => {
            let b = obj(inner, "a bounded carrier")?;
            x::EdgeCarrier::Bounded { curve: s(b, "curve")?, interval: arr(field(b, "interval")?)? }
        }
        t => return Err(format!("an edge carrier `{t}`")),
    };
    Ok(x::Edge { id: s(o, "id")?, carrier, start: s(o, "start")?, end: s(o, "end")?, tolerance: opt_f(o, "tolerance")? })
}

fn read_curve(v: &Value) -> R<x::CurveCarrier> {
    let (tag, inner) = variant(v, "a curve")?;
    let i = obj(inner, "a curve")?;
    Ok(match tag {
        "line" => x::CurveCarrier::Line { origin: arr3(field(i, "origin")?)?, direction: arr3(field(i, "direction")?)? },
        "circle" => x::CurveCarrier::Circle { frame: read_frame(i)?, radius: fk(i, "radius")? },
        "ellipse" => x::CurveCarrier::Ellipse { frame: read_frame(i)?, major: fk(i, "major")?, minor: fk(i, "minor")? },
        "parabola" => x::CurveCarrier::Parabola { frame: read_frame(i)?, focal: fk(i, "focal")? },
        "hyperbola" => x::CurveCarrier::Hyperbola { frame: read_frame(i)?, major: fk(i, "major")?, minor: fk(i, "minor")? },
        "nurbs" => x::CurveCarrier::Nurbs(x::NurbsCurve {
            degree: degree(i, "degree")?,
            knots: floats(field(i, "knots")?, "knots")?,
            points: pts::<3>(field(i, "points")?)?,
            weights: opt_floats(i, "weights")?,
            periodic: boolean(i, "periodic")?,
        }),
        "polyline" => x::CurveCarrier::Polyline { points: pts::<3>(field(i, "points")?)? },
        "degenerate" => x::CurveCarrier::Degenerate { point: arr3(field(i, "point")?)? },
        "placed" => x::CurveCarrier::Placed { basis: s(i, "basis")?, placement: read_placement(field(i, "placement")?)? },
        "other" => x::CurveCarrier::Other { kind: s(i, "kind")? },
        t => return Err(format!("a curve `{t}`")),
    })
}

fn read_surface(v: &Value) -> R<x::SurfaceCarrier> {
    let (tag, inner) = variant(v, "a surface")?;
    let i = obj(inner, "a surface")?;
    Ok(match tag {
        "plane" => x::SurfaceCarrier::Plane { frame: read_frame(i)? },
        "cylinder" => x::SurfaceCarrier::Cylinder { frame: read_frame(i)?, radius: fk(i, "radius")? },
        "cone" => x::SurfaceCarrier::Cone { frame: read_frame(i)?, radius: fk(i, "radius")?, half_angle: fk(i, "half_angle")? },
        "sphere" => x::SurfaceCarrier::Sphere { frame: read_frame(i)?, radius: fk(i, "radius")? },
        "torus" => x::SurfaceCarrier::Torus { frame: read_frame(i)?, major: fk(i, "major")?, minor: fk(i, "minor")? },
        "nurbs" => {
            let rows = field(i, "points")?.as_array().ok_or_else(|| "a net is not a list".to_string())?;
            let weights = match i.get("weights") {
                None | Some(Value::Null) => None,
                Some(w) => Some(
                    w.as_array().ok_or_else(|| "weights are not a list".to_string())?.iter().map(|r| floats(r, "weights")).collect::<R<Vec<_>>>()?,
                ),
            };
            x::SurfaceCarrier::Nurbs(x::NurbsSurface {
                u_degree: degree(i, "u_degree")?,
                v_degree: degree(i, "v_degree")?,
                u_knots: floats(field(i, "u_knots")?, "u_knots")?,
                v_knots: floats(field(i, "v_knots")?, "v_knots")?,
                points: rows.iter().map(pts::<3>).collect::<R<Vec<_>>>()?,
                weights,
                u_periodic: boolean(i, "u_periodic")?,
                v_periodic: boolean(i, "v_periodic")?,
            })
        }
        "extrusion" => x::SurfaceCarrier::Extrusion { profile: s(i, "profile")?, vector: arr3(field(i, "vector")?)? },
        "revolution" => {
            x::SurfaceCarrier::Revolution { profile: s(i, "profile")?, origin: arr3(field(i, "origin")?)?, axis: arr3(field(i, "axis")?)? }
        }
        "placed" => x::SurfaceCarrier::Placed { basis: s(i, "basis")?, placement: read_placement(field(i, "placement")?)? },
        "other" => x::SurfaceCarrier::Other { kind: s(i, "kind")? },
        t => return Err(format!("a surface `{t}`")),
    })
}
