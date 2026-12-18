//! What a held scx body answers from its own form (`crates/kernel/src/scx/queries.rs`), checked
//! against closed forms. `cargo test -p solidcraft-kernel --test scx_queries -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::too_many_lines)]

use solidcraft_math::det::DetMath as _;
use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_geom::prelude::*;
use solidcraft_kernel::scx::{NAME, ScxKernel};
use solidcraft_kernel::{Body, BoolOp, MeshTolerance, held_kernel};
use solidcraft_kernel_api::Vec3;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}

fn near3(a: Vec3, b: Vec3, tol: f64) -> bool {
    near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol)
}

/// Bodies scx holds, with their names and exact volumes.
fn bodies() -> Vec<(&'static str, Body, f64)> {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let ball = solidcraft_kernel::sphere(v(60.0, 40.0, 25.0), 10.0).unwrap();
        let cyl = solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 10.0, 20.0).unwrap();
        let tilted = solidcraft_kernel::cylinder(v(5.0, -3.0, 2.0), v(1.0, 1.0, 0.5), 4.0, 30.0).unwrap();
        let torus = solidcraft_kernel::torus(v(0.0, 0.0, 0.0), 20.0, 5.0).unwrap();
        let cut = solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap();
        let union = solidcraft_kernel::boolean(&block, &rod, BoolOp::Union).unwrap().unwrap();
        let corner = solidcraft_kernel::boolean(&block, &ball, BoolOp::Cut).unwrap().unwrap();
        let out = vec![
            ("box", block, 60.0 * 40.0 * 25.0),
            ("cylinder", cyl, PI * 100.0 * 20.0),
            ("tilted cylinder", tilted, PI * 16.0 * 30.0),
            ("sphere", ball, 4.0 / 3.0 * PI * 1000.0),
            ("torus", torus, 2.0 * PI * PI * 20.0 * 25.0),
            ("box minus rod", cut, 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0),
            ("box with rod", union, 60.0 * 40.0 * 25.0 + PI * 64.0 * 10.0),
            ("box minus a corner ball", corner, 60.0 * 40.0 * 25.0 - 4.0 / 3.0 * PI * 1000.0 / 8.0),
        ];
        for (name, b, _) in &out {
            assert!(on_scx(b), "{name}: scx holds it");
        }
        out
    })
}

#[test]
fn mass_and_bounds_come_from_scx() {
    for (name, b, volume) in bodies() {
        let m = solidcraft_kernel::measure_mass(&b).unwrap();
        let bounds = b.exact_bounds().unwrap();
        assert!(!b.is_surface(), "{name}: a solid");
        assert_eq!(m.measured_by, NAME, "{name}: scx measured it");
        println!("{name}: volume {:.9} (truth {volume:.9}), area {:.6}, box {:?}", m.volume, m.area, bounds);
        assert!(near(m.volume, volume, 1e-7), "{name}: volume {} vs {volume}", m.volume);
        assert!(bounds.min.x <= m.centroid.x && m.centroid.x <= bounds.max.x, "{name}: the centroid in the box");
    }
}

#[test]
fn meshes_come_from_scx_and_hold_together() {
    for (name, b, volume) in bodies() {
        let t = MeshTolerance::chord(0.01);
        let m = b.mesh(&t).unwrap();
        // The signed volume of the triangles: outward, closed.
        let vol: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        // Normals out of the material: along each triangle's own turn.
        let against = m
            .triangles
            .iter()
            .filter(|t| {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                let n = (b - a).cross(c - a);
                t.iter().any(|&i| m.normals[i as usize].dot(n) < 0.0)
            })
            .count();
        let mut faces: Vec<u32> = m.tri_face.clone();
        faces.sort_unstable();
        faces.dedup();
        println!("{name}: {} triangles, volume {vol:.4} (truth {volume:.4}), {against} against their normals", m.triangles.len());
        assert_eq!(b.unmeshed_faces(), 0, "{name}");
        assert!(near(vol, volume, 1e-2), "{name}: mesh volume {vol} vs {volume}");
        assert_eq!(against, 0, "{name}: normals out of the material");
        assert_eq!(faces.len(), b.face_count(), "{name}: every face meshed");
        assert_eq!(m.edges.len(), b.edge_count(), "{name}: every edge");
        for (e, p) in m.edges.iter().enumerate() {
            assert!(!p.is_empty(), "{name}: edge {e} has a polyline");
        }
    }
}

#[test]
fn rays_and_points_answer_on_scx() {
    for (name, b, _) in bodies() {
        let bb = b.exact_bounds().unwrap();
        let c = (bb.min + bb.max) * 0.5;
        // A ray through the middle of the box from outside: it enters and leaves, so it meets
        // the body an even number of times, nearest first.
        let hits = b.face_hits_by_ray([bb.min.x - 50.0, c.y + 0.37, c.z + 0.21], [1.0, 0.0, 0.0]).unwrap();
        assert!(hits.len().is_multiple_of(2), "{name}: {hits:?}");
        assert!(hits.windows(2).all(|w| w[0].distance <= w[1].distance), "{name}: nearest first");
        for h in &hits {
            assert!(h.face < b.face_count(), "{name}: a face of the body");
        }
        // Outside the box is outside the material.
        let out = v(bb.max.x + 5.0, bb.max.y + 5.0, bb.max.z + 5.0);
        assert_eq!(b.classify_point(out).unwrap(), solidcraft_kernel::PointClass::Outside, "{name}");
    }
}

#[test]
fn bodies_are_checked_stored_restored_and_moved_on_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        for (name, b, volume) in bodies() {
            solidcraft_kernel::check_kept(&b).unwrap();
            let bytes = solidcraft_kernel::encode_native_body(&b).unwrap();
            let back = solidcraft_kernel::decode_native_body(&bytes).unwrap();
            assert!(on_scx(&back), "{name}: restored on scx");
            assert_eq!((back.face_count(), back.edge_count()), (b.face_count(), b.edge_count()), "{name}");
            assert!(near(back.volume_at(1e-9).unwrap(), volume, 1e-7), "{name}: restored volume");
            // A rigid move: a turn about z and a shift.
            let (c, s) = (0.6_f64.det_cos(), 0.6_f64.det_sin());
            let m = [[c, s, 0.0, 0.0], [-s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [100.0, -20.0, 7.0, 1.0]];
            let moved = solidcraft_kernel::transform_matrix(&b, m).unwrap();
            assert!(near(moved.volume_at(1e-9).unwrap(), volume, 1e-7), "{name}: moved volume");
            assert_eq!(moved.face_count(), b.face_count(), "{name}");
            for vx in 0..b.vertex_count() {
                let p = b.vertex_point(vx).unwrap();
                let want = v(c * p.x - s * p.y + 100.0, s * p.x + c * p.y - 20.0, p.z + 7.0);
                assert!(near3(moved.vertex_point(vx).unwrap(), want, 1e-8), "{name}: moved vertex {vx}");
            }
        }
    });
}
