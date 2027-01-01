//! Parse STEP data, extract shape, and meshing.
//!
//! Fails without writing a mesh when a part of the shape cannot be converted or meshed.

use clap::Parser;
use std::{error::Error, path::Path};
use truck_assembly::assy::*;
use truck_meshalgo::prelude::*;
use truck_stepio::r#in::{convert::*, *};
use truck_topology::compress::*;

type MeshedCShell = CompressedShell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

#[derive(Parser, Debug)]
pub struct Args {
    /// name of input step file
    input_step_file: String,
    /// name of output mesh file
    #[arg(default_value = "output.obj")]
    output_mesh_file: String,
    /// output only edge file
    /// Ignored when outputting obj files
    #[arg(long("only-edge"))]
    only_edge: bool,
    /// output the condition of meshes
    /// Ignored when outputting vtk files
    #[arg(long("condition-check"))]
    condition_check: bool,
}

fn main() {
    if let Err(e) = run(Args::parse()) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

pub fn run(args: Args) -> Result<(), Box<dyn Error>> {
    let Args {
        input_step_file,
        output_mesh_file,
        only_edge,
        condition_check,
    } = args;

    println!("reading file...");
    let step_file = std::fs::read_to_string(input_step_file)?;
    let table = Table::try_from_step(&step_file)?;
    println!("meshing...");
    let polyshells = step_to_mesh(&table)?;

    let path: &Path = output_mesh_file.as_ref();
    let extension = path.extension().and_then(|e| e.to_str());
    match extension {
        Some("obj") => output_obj(&polyshells, path, condition_check)?,
        Some("vtu") => match only_edge {
            true => output_vtk_edge(polyshells, path)?,
            false => output_vtk(polyshells, path)?,
        },
        _ => return Err("the mesh file has to end in .obj or .vtu".into()),
    }
    Ok(())
}

/// A thousandth of the size of the shape, and at least the least tolerance of the mesher.
fn mesh_tolerance(bdd: BoundingBox<Point3>) -> f64 { f64::max(bdd.diameter() * 0.001, TOLERANCE) }

/// Whether the face has triangles. Details below [`TOLERANCE`] can leave it without normals.
fn is_meshed(face: &CompressedFace<Option<PolygonMesh>>) -> bool {
    face.surface.as_ref().is_some_and(|mesh| {
        !mesh.faces().is_empty()
            && mesh.positions().iter().all(|p| p.is_finite())
            && mesh.normals().iter().all(|n| n.is_finite())
    })
}

fn step_to_mesh(table: &Table) -> Result<Vec<MeshedCShell>, Box<dyn Error>> {
    let (assy, skipped) = table.step_assy()?;
    if !skipped.is_empty() {
        let skipped: Vec<_> = skipped.iter().map(|s| format!("\n  {s}")).collect();
        let skipped = skipped.concat();
        return Err(format!("the shape cannot be converted completely:{skipped}").into());
    }

    for component in assy.all_edges() {
        Matrix4::try_from(component.matrix()).map_err(|e| {
            let name = &component.attrs().name;
            format!("the component \"{name}\" cannot be placed: {e}")
        })?;
    }

    let node_map = |ProductEntity { shape, attrs }: &ProductEntity| {
        let shape = shape
            .iter()
            .filter_map(|shape| {
                let shells = match shape {
                    ProductShape::Solid(solid) => &solid.boundaries,
                    ProductShape::Shells(shells) => shells,
                    _ => return None,
                };
                let meshed_shells = shells
                    .iter()
                    .map(|shell| {
                        let pre = shell.robust_triangulation(0.01);
                        // A face that fails to mesh still has edges.
                        let edges = pre.edges.iter().flat_map(|edge| edge.curve.iter());
                        let mesh = pre.to_polygon();
                        let bdd = mesh.positions().iter().chain(edges).collect();
                        shell.robust_triangulation(mesh_tolerance(bdd))
                    })
                    .collect::<Vec<_>>();
                Some(meshed_shells)
            })
            .collect::<Vec<_>>();
        NodeEntity {
            shape,
            attrs: attrs.clone(),
        }
    };
    let edge_map = |EdgeEntity { matrix: trans, .. }: &AssembleEntity| EdgeEntity {
        matrix: Matrix4::try_from(trans).expect("every placement is checked above"),
        attrs: (),
    };

    let meshed_assy = assy.par_map(node_map, edge_map);

    let polyshells: Vec<MeshedCShell> = meshed_assy
        .top_nodes()
        .flat_map(|top| meshed_assy.paths_iter(top.index()))
        .flat_map(|path| {
            let matrix = path.matrix();
            let shapes = path.terminal_node().shape().clone();
            shapes.into_iter().flatten().map(move |mut shell| {
                shell.vertices.iter_mut().for_each(|v| {
                    *v = matrix.transform_point(*v);
                });
                shell.edges.iter_mut().for_each(|edge| {
                    edge.curve.transform_by(matrix);
                });
                shell.faces.iter_mut().for_each(|face| {
                    if let Some(surface) = face.surface.as_mut() {
                        surface.transform_by(matrix);
                    }
                });
                shell
            })
        })
        .collect();
    if polyshells.is_empty() {
        return Err("no product of the file has a shape".into());
    }
    let faces = || polyshells.iter().flat_map(|shell| &shell.faces);
    let missing = faces().filter(|face| !is_meshed(face)).count();
    if missing > 0 {
        return Err(format!("{missing} of {} faces cannot be meshed", faces().count()).into());
    }
    Ok(polyshells)
}

fn output_obj(
    polyshells: &[MeshedCShell],
    path: &Path,
    condition_check: bool,
) -> Result<(), Box<dyn Error>> {
    let mut polymesh = PolygonMesh::default();
    for shell in polyshells {
        let mut poly = shell.to_polygon();
        let weld = f64::min(TOLERANCE * 50.0, mesh_tolerance(poly.bounding_box()));
        poly.put_together_same_attrs(weld)
            .remove_degenerate_faces()
            .remove_unused_attrs();
        if poly.faces().is_empty() {
            return Err(format!("a shell is too small to mesh within {TOLERANCE}").into());
        }
        if condition_check {
            println!("{:?}", poly.shell_condition());
        }
        polymesh.merge(poly);
    }
    // The writer buffers, and a buffer that is dropped loses its last error.
    let mut bytes = Vec::new();
    obj::write(&polymesh, &mut bytes)?;
    Ok(std::fs::write(path, bytes)?)
}

fn output_vtk(polyshells: Vec<MeshedCShell>, path: &Path) -> Result<(), Box<dyn Error>> {
    use vtkio::model::*;
    let pieces = polyshells
        .into_iter()
        .flat_map(
            |CompressedShell {
                 vertices,
                 edges,
                 faces,
             }| {
                let faces = faces
                    .into_iter()
                    .filter_map(|face| {
                        Some(CompressedFace {
                            boundaries: face.boundaries,
                            orientation: face.orientation,
                            surface: face.surface?,
                        })
                    })
                    .collect();
                let DataSet::UnstructuredGrid { pieces, .. } = CompressedShell {
                    vertices,
                    edges,
                    faces,
                }
                .to_data_set() else {
                    unreachable!()
                };
                pieces
            },
        )
        .collect::<Vec<_>>();
    write_vtk(pieces, path)
}

fn output_vtk_edge(polyshells: Vec<MeshedCShell>, path: &Path) -> Result<(), Box<dyn Error>> {
    use vtkio::model::*;
    let pieces = polyshells
        .into_iter()
        .flat_map(|shell| shell.edges)
        .map(|CompressedEdge { curve, .. }| {
            let points = curve
                .0
                .iter()
                .copied()
                .flat_map(Into::<[f64; 3]>::into)
                .collect::<Vec<_>>();
            let len = curve.0.len() as u64;
            let connectivity = (0..len).chain(vec![0, len - 1]).collect();
            Piece::Inline(Box::new(UnstructuredGridPiece {
                points: IOBuffer::F64(points),
                cells: Cells {
                    cell_verts: VertexNumbers::XML {
                        connectivity,
                        offsets: vec![len, len + 1, len + 2],
                    },
                    types: vec![CellType::PolyLine, CellType::Vertex, CellType::Vertex],
                },
                data: Default::default(),
            }))
        })
        .collect::<Vec<_>>();
    write_vtk(pieces, path)
}

fn write_vtk(
    pieces: Vec<vtkio::model::Piece<vtkio::model::UnstructuredGridPiece>>,
    path: &Path,
) -> Result<(), Box<dyn Error>> {
    use vtkio::model::*;
    let vtk = Vtk {
        version: (1, 0).into(),
        title: String::new(),
        byte_order: ByteOrder::LittleEndian,
        file_path: None,
        data: DataSet::UnstructuredGrid { meta: None, pieces },
    };
    let mut bytes = Vec::new();
    vtk.write_xml(&mut bytes)?;
    Ok(std::fs::write(path, bytes)?)
}
