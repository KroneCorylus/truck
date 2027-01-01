//! Replays a capture whose input is one shell instead of a solid.
//!
//! An open shell is blended as it is. A closed one bounds a solid, so it takes the operations on
//! solids, and the result is again compared as a shell.
use super::*;
use truck_base::diagnostics::Diagnostic;

/// The boundary of an open shell has nothing but the captured curves to lie on, and those only
/// follow the surfaces within the capture's tolerances. A tenth of what the comparison allows.
const SHELL_BUDGET: RepairBudget = RepairBudget {
    vertex: 1e-4,
    edge: 1e-4,
};

pub fn read_step(path: &str, budget: RepairBudget) -> Result<(Shell, Vec<Repaired>), String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let table = Table::from_step(&text).ok_or("STEP parse failed")?;
    let models: Vec<_> = table.shell_based_surface_model.values().collect();
    let [model] = models.as_slice() else {
        return Err("Shell replay requires one shell model".into());
    };
    if !table.manifold_solid_brep.is_empty() {
        return Err("Shell replay does not take solids".into());
    }
    let (shells, repairs) = table
        .to_repaired_shells(model, budget)
        .map_err(|e| e.to_string())?;
    let Ok([mut compressed]) = <[_; 1]>::try_from(shells) else {
        return Err("Shell replay requires one shell".into());
    };
    compressed.split_closed_edges_and_faces(TOL / 100.);
    let modeling = compressed
        .try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        )
        .ok_or("Unsupported imported geometry")?;
    let shell = Shell::extract(modeling).map_err(|e| format!("{e:?}"))?;
    Ok((shell, repairs))
}

pub fn replay(
    prefix: &str,
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
    step_tol: f64,
) -> Result<Value, String> {
    stage.set("import-and-preprocess");
    let (input, repairs) = match read_step(&format!("{prefix}.input.step"), SHELL_BUDGET) {
        Ok(imported) => imported,
        Err(error) => return Ok(json!({"status":"input-import-failed","error":error})),
    };
    stage.set("input-consistency");
    let condition = input.shell_condition();
    if !input.is_geometric_consistent()
        || !matches!(condition, ShellCondition::Oriented | ShellCondition::Closed)
    {
        let condition = format!("{condition:?}");
        return Ok(json!({"status":"input-inconsistent","condition":condition}));
    }
    let snapshot = |shell: &Shell| serde_json::to_string(&shell.compress());
    let before = snapshot(&input).map_err(|e| e.to_string())?;
    let closed = condition == ShellCondition::Closed;
    let attempt = if closed {
        blend_closed(&input, stage, task, schema)?
    } else {
        blend_open(&input, stage, task, schema)?
    };
    let unchanged = before == snapshot(&input).map_err(|e| e.to_string())?;
    let mut report = match attempt {
        Err(report) => report,
        Ok(Err(error)) => json!({
            "status":"operation-failed",
            "code":format!("{:?}", error.code),
            "error":error.to_string(),
        }),
        Ok(Ok(result)) => {
            stage.set("step-export");
            let prepared = prepare_shell_for_step(&result.compress(), step_tol);
            if let Some(prepared) = &prepared {
                let design = StepDesign::from_model(StepModel::from(prepared));
                let step = StepDisplay::new(Default::default(), design).to_string();
                std::fs::write(format!("{prefix}.truck.step"), step).map_err(|e| e.to_string())?;
            }
            stage.set("output-consistency");
            json!({
                "status":"operation-succeeded",
                "geometry_consistent":result.is_geometric_consistent(),
                "condition":format!("{:?}", result.shell_condition()),
                "free_loops":result.extract_boundaries().len(),
                "step_prepared":prepared.is_some(),
            })
        }
    };
    report["input_unchanged"] = json!(unchanged);
    report["input_closed"] = json!(closed);
    report["input_free_loops"] = json!(input.extract_boundaries().len());
    report["input_repairs"] = json!(repairs);
    report["contour"] = contour(&input, task);
    Ok(report)
}

/// How the captured contour ends, or null if it is not one unbranched wire.
fn contour(input: &Shell, task: &Value) -> Value {
    let contours = task["contours"].as_array().or(task["selection"].as_array());
    let members = contours.into_iter().flatten().flat_map(|contour| {
        let members = contour["edges"]
            .as_array()
            .or(contour["contour_edges"].as_array());
        members.into_iter().flatten()
    });
    let mut seen = HashSet::new();
    let edges: Vec<_> = members
        .filter_map(|member| match_selection(input, member).ok())
        .flatten()
        .filter(|edge| seen.insert(edge.id()))
        .collect();
    let Some(wire) = as_wire(&edges) else {
        return Value::Null;
    };
    let boundary = input.extract_boundaries();
    let free = |v: Option<&Vertex>| {
        boundary
            .iter()
            .any(|b| b.vertex_iter().any(|w| Some(&w) == v))
    };
    let free_ends = [wire.front_vertex(), wire.back_vertex()].map(free);
    let joints = wire.len() - usize::from(!wire.is_cyclic());
    let turn = |i: usize| {
        let [a, b] = [i, (i + 1) % wire.len()].map(|i| wire[i].oriented_curve());
        a.der(a.range_tuple().1).angle(b.der(b.range_tuple().0)).0
    };
    json!({
        "edges":wire.len(),
        "largest_turn":(0..joints).map(turn).fold(0., f64::max),
        "closed":wire.is_cyclic(),
        "ends_on_boundary":free_ends.iter().filter(|&&end| end).count(),
    })
}

/// What the operation returned, or a report if the capture does not reach one.
type Attempt = Result<Result<Shell, Diagnostic>, Value>;

fn blend_closed(
    input: &Shell,
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
) -> Result<Attempt, String> {
    let solid = Solid::try_new(vec![input.clone()]).map_err(|e| e.to_string())?;
    Ok(
        select_and_blend(stage, task, schema, &[], &solid)?.map(|blended| {
            blended.result.map(|result| {
                let mut shells = result.solid.into_boundaries();
                shells.swap_remove(0)
            })
        }),
    )
}

fn blend_open(
    input: &Shell,
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
) -> Result<Attempt, String> {
    let selection = task["selection"].as_array().ok_or("Missing selection")?;
    stage.set("physical-selection");
    let corner = || {
        let reason = "Shell replay supports one connected contour of one size";
        Ok(Err(json!({"status":"unhandled-intent","reason":reason})))
    };
    if task["operation"] == "chamfer" {
        let selected = match chamfer_selection(input, selection, schema == 2) {
            Ok(selected) => selected,
            Err(report) => return Ok(Err(report)),
        };
        let edges: Vec<_> = selected.iter().map(|(edge, _)| edge.clone()).collect();
        let wire = as_wire(&edges);
        let along = wire.and_then(|wire| Some((chamfer_size(input, &selected, &wire)?, wire)));
        stage.set("blend");
        if let Some((size, wire)) = along {
            let blended = try_chamfer_shell_along_wire(input, &wire, size, TOL);
            // Where the wire turns, its edges meet at a corner.
            if !matches!(&blended, Err(error) if error.stage == "validate_wire") {
                return Ok(Ok(blended));
            }
        }
        let sizes = selected.iter().map(|one| {
            let wire = Wire::from(vec![one.0.clone()]);
            Some((
                one.0.clone(),
                chamfer_size(input, std::slice::from_ref(one), &wire)?,
            ))
        });
        let Some(sizes) = sizes.collect::<Option<Vec<_>>>() else {
            return corner();
        };
        return Ok(Ok(try_chamfer_shell_edges(input, &sizes, TOL)));
    }
    if schema != 3 {
        return Err("Shell replay requires native fillet contours".into());
    }
    let selected = match fillet_contour_selection(input, task) {
        Ok(selected) => selected,
        Err(report) => return Ok(Err(report)),
    };
    let edges: Vec<_> = selected.iter().map(|(edge, _)| edge.clone()).collect();
    let radius = selected[0].1;
    stage.set("blend");
    let (Some(wire), true) = (as_wire(&edges), selected.iter().all(|(_, r)| *r == radius)) else {
        return Ok(Ok(try_fillet_shell_edges(input, &selected, TOL)));
    };
    Ok(Ok(try_fillet_shell_along_wire(input, &wire, radius, TOL)))
}

/// The one size of a chamfer along `wire`, if it has only one.
fn chamfer_size(
    input: &Shell,
    selected: &[(Edge, ChamferParameters)],
    wire: &Wire,
) -> Option<ChamferSize> {
    if let Some((reference, distance, angle)) = angle_request(input, selected, wire) {
        return Some(ChamferSize::Angle {
            reference,
            distance,
            angle: Rad(angle),
        });
    }
    let [d0, d1] = wire_distances(input, wire, &assignments(selected))?;
    Some(ChamferSize::Chords(d0, d1))
}
