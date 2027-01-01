//! convert from truck shape json to step file.
//!
//! ### usage
//!
//! ```bash
//! shape-to-step <input shape file> [output shape file]
//! ```

use clap::Parser;
use std::error::Error;
use truck_modeling::*;
use truck_stepio::out::{self, StepDesign};
use truck_topology::compress::CompressedSolid;

/// convert from truck shape json to step file.
#[derive(Parser, Debug)]
pub struct Args {
    /// file name of truck shape json
    input_shape_file: String,
    /// step file name
    #[arg(default_value = "output.stp")]
    output_step_file: String,
    /// largest distance between a curve or surface without a STEP form and its fitted spline
    #[arg(long, default_value_t = 0.00005)]
    tolerance: f64,
}

fn main() {
    if let Err(e) = run(Args::parse()) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

pub fn run(args: Args) -> std::result::Result<(), Box<dyn Error>> {
    let Args {
        input_shape_file,
        output_step_file,
        tolerance,
    } = args;

    let shape_file = std::fs::read(input_shape_file)?;
    let compressed: CompressedSolid<Point3, Curve, Surface> = serde_json::from_slice(&shape_file)?;
    let prepared = out::prepare_for_step(&compressed, tolerance)
        .ok_or_else(|| format!("the shape cannot be fitted within {tolerance}"))?;
    let repr = StepDesign::from_model(out::StepModel::from(&prepared));
    let step_string = out::StepDisplay::new(
        out::StepHeaderDescriptor {
            organization_system: "shape-to-step".to_owned(),
            ..Default::default()
        },
        repr,
    )
    .to_string();
    ruststep::parser::parse(&step_string)?;
    std::fs::write(output_step_file, step_string)?;
    Ok(())
}
