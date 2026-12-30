//! Cross-kernel cases use Truck topology and independent geometric expectations.
//! Run with `cargo kernel-test -E 'binary(kernel_reference)'` from the workspace.
#[path = "../common/mod.rs"]
mod common;
#[cfg(feature = "kernel-reference")]
mod crossings;
mod modeling;
mod occt;
mod prisms;
mod sections;
mod smlib;

use common::{assert_solid, modeling::*};
use std::f64::consts::{PI, TAU};
use truck_meshalgo::prelude::MeshableShape;
use truck_modeling::*;
use truck_shapeops::{try_and, try_or, try_subtract};

const TOL: f64 = 0.001;

fn check(solid: &Solid, volume: f64, genera: &[usize], tol: f64) {
    assert!(
        solid.is_geometric_consistent(),
        "inconsistent edge or face geometry"
    );
    assert_solid(solid, volume, genera, tol);
    if !genera.is_empty() {
        assert!(
            solid
                .triangulation(tol)
                .face_iter()
                .all(|f| f.surface().is_some()),
            "a face was dropped when meshing"
        );
    }
}

fn block(x: f64, y: f64, z: f64) -> Solid { cuboid(Point3::origin(), Point3::new(x, y, z)) }
