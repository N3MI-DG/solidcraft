//! The path and cage geometry behind a pipe feature, over scx's pipe networks
//! (`scx_forms::pipe`): main's `PipeGeometry` (kernel-api `pipe`), which solidcore's adapter
//! answered from `solidcore_ops::form_pipe`.

use solidcraft_kernel_api::Vec3;
use solidcraft_kernel_api::pipe::{CagePiece, JunctionPort, PipeGeometry, PipeRefused, PreparedPaths, SweptCage};

use super::ScxKernel;
use crate::scx_values::{of_point3, of_vector3, point3, vector3};
use scx_forms::pipe;
use scx_num::vector3d::Point3;

fn refused(error: impl std::fmt::Display) -> PipeRefused {
    PipeRefused(error.to_string())
}

fn points(p: &[Vec3]) -> Vec<Point3> {
    p.iter().copied().map(point3).collect()
}

fn of_points(p: Vec<Point3>) -> Vec<Vec3> {
    p.into_iter().map(of_point3).collect()
}

impl PipeGeometry for ScxKernel {
    fn prepare_network(&self, paths: &[&[Vec3]]) -> Result<PreparedPaths, PipeRefused> {
        let prepared = pipe::prepare_network(paths.iter().map(|p| points(p)).collect()).map_err(refused)?;
        Ok(PreparedPaths { paths: prepared.paths.into_iter().map(of_points).collect(), nodes: of_points(prepared.nodes), ends: prepared.ends })
    }

    fn sample(&self, paths: &[(&[Vec3], bool)], average: usize, minimum: usize) -> Result<Vec<Vec3>, PipeRefused> {
        let owned: Vec<(Vec<Point3>, bool)> = paths.iter().map(|(p, forward)| (points(p), *forward)).collect();
        let borrowed: Vec<(&[Point3], bool)> = owned.iter().map(|(p, forward)| (p.as_slice(), *forward)).collect();
        pipe::sample(&borrowed, average, minimum).map(of_points).map_err(refused)
    }

    fn clearance(&self, chords: &[([Vec3; 2], f64)]) -> Result<f64, PipeRefused> {
        let chords: Vec<([Point3; 2], f64)> = chords.iter().map(|([a, b], d)| ([point3(*a), point3(*b)], *d)).collect();
        pipe::clearance(&chords).map_err(refused)
    }

    fn trim(&self, points_in: &[Vec3], start: f64, end: f64) -> Result<Vec<Vec3>, PipeRefused> {
        pipe::trim(&points(points_in), start, end).map(of_points).map_err(refused)
    }

    fn sweep(&self, points_in: &[Vec3], radius: f64, density: usize, closed: bool, caps: [bool; 2]) -> Result<SweptCage, PipeRefused> {
        let sweep = pipe::sweep::tube(&points(points_in), radius, density, closed, caps).map_err(refused)?;
        Ok(SweptCage {
            cage: CagePiece { points: of_points(sweep.cage.points), faces: sweep.cage.faces },
            ends: sweep.ends,
            tangents: sweep.tangents.map(of_vector3),
        })
    }

    fn outward_port(&self, tangent: Vec3, end: usize) -> Result<Vec3, PipeRefused> {
        pipe::outward_port(vector3(tangent), end).map(of_vector3).map_err(refused)
    }

    fn junction(&self, points_in: &[Vec3], faces: usize, center: Vec3, ports: Vec<JunctionPort>, density: usize) -> Result<CagePiece, PipeRefused> {
        // scx's ports carry each ring control's coordinates beside its index.
        let ports = ports
            .into_iter()
            .map(|p| {
                let ring = p
                    .ring
                    .iter()
                    .map(|&i| {
                        points_in
                            .get(i)
                            .map(|v| (i, point3(*v)))
                            .ok_or_else(|| PipeRefused(format!("pipe junction ring control {i} is not in the cage")))
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                Ok(pipe::junction::Port { direction: vector3(p.direction), ring, radius: p.radius, reverse: p.reverse })
            })
            .collect::<Result<Vec<_>, PipeRefused>>()?;
        let cage = pipe::junction::append_geometry(points_in.len(), faces, point3(center), &ports, density).map_err(refused)?;
        Ok(CagePiece { points: of_points(cage.points), faces: cage.faces })
    }
}
