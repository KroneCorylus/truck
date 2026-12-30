//! SMLib smMergeTest.cpp, intersections and unions near cylinder seams.
use super::*;

// smMergeTest.cpp places the seam along axis × Z. Moving it can hide the regression.
fn oblique(center: Point3, axis: Vector3, r: f64, length: f64) -> Solid {
    let axis = axis.normalize();
    let base = center - axis * length / 2.;
    let v = builder::vertex(base + axis.cross(Vector3::unit_z()).normalize() * r);
    let circle: Wire = builder::rsweep(&v, base, axis, Rad(TAU), 2);
    let disc = builder::try_attach_plane(&[circle]).unwrap();
    let part = builder::tsweep(&disc, axis * length);
    check(&part, common::cylinder_volume(r, length), &[0], TOL * r);
    part
}

fn three_cylinders(z: f64, scale: f64) {
    let center = Point3::new(0., 0., z);
    let [a, b, c] = [
        (
            [0.8125294085583865, -0.4061991306077065, -0.4180887782771766],
            2.8940659411391847,
        ),
        (
            [
                0.032653960795941794,
                -0.22561148457556757,
                -0.9736699527416595,
            ],
            4.095935322419835,
        ),
        (
            [-0.1237315814067512, 0.856280757814871, 0.5014715939697629],
            2.562768176564688,
        ),
    ]
    .map(|(axis, l)| oblique(center, axis.into(), 0.41593621183722235 * scale, l * scale));
    let tol = 0.0002 * scale;
    let ab = try_and(&a, &b, tol).expect("first pair of oblique cylinders");
    let result = try_and(&ab, &c, tol).expect("third oblique cylinder");
    // Integral of axial chord length over the first disk in my_test_intersect_three_oblique_cylinders.
    check(&result, 0.4001051 * scale.powi(3), &[0], tol);
}

#[test]
fn three_oblique_cylinders() { three_cylinders(247.37376413920163, 1.); }
#[test]
fn three_oblique_cylinders_at_origin() { three_cylinders(0., 1.); }
#[test]
fn three_oblique_cylinders_scaled() { three_cylinders(0., 10.); }

fn tee(x: f64, r: f64, half_last: bool) {
    let p = Point3::new(x, 0., 0.);
    let f = Vector3::new(-0.26981543125554447, 0.0804979443274036, 0.9595414081817661);
    let h = Vector3::new(
        -0.44120813261820285,
        0.25045711005722743,
        0.8617462618040997,
    );
    let t = Vector3::new(-0.733385537240107, 0.6626993933610391, -0.1515756174519844);
    let a = oblique(p, f, r, 8. * r);
    let half = oblique(p + h * (2. * r), h, r, 4. * r);
    let through = oblique(p, t, r, 8. * r);
    let (b, c) = if half_last {
        (through, half)
    } else {
        (half, through)
    };
    let ab = try_or(&a, &b, TOL * r).expect("first tee union");
    let result = try_or(&ab, &c, TOL * r).expect("second tee union");
    // Unit-radius inclusion-exclusion: 20π - FT - (FH + TH - FHT)/2.
    // Integrate the overlapping axial intervals over each disk, clipping at ±4.
    check(&result, 48.605917 * r.powi(3), &[0], TOL * r);
}

#[test]
fn tee_close_crossings() { tee(0., 1., false); }
#[test]
fn tee_half_last() { tee(0., 1., true); }
#[test]
fn translated_tee_close_crossings() { tee(193.26263695721582, 1.8380705301485614, false); }
#[test]
fn translated_tee_half_last() { tee(193.26263695721582, 1.8380705301485614, true); }

fn seam(half: bool, reverse: bool) {
    let p = Point3::origin();
    let (a, b, r, volume) = if half {
        let r = 0.13483236091034773;
        let u = Vector3::new(
            0.9762335512317968,
            -0.07478369409111199,
            -0.20340956847562985,
        );
        let v = Vector3::new(0.961793950750433, -0.06821007083249488, 0.26514106158213196);
        // The caps clip the intersection, so use the finite chord integral as for the tee.
        (
            oblique(p + u * (2. * r), u, r, 4. * r),
            oblique(p, v, r, 8. * r),
            r,
            31.849700,
        )
    } else {
        let r = 0.8421698760153901;
        let u = Vector3::new(-0.17811364649597453, 0.5427165326541424, 0.8208131907540062);
        let v = Vector3::new(
            -0.24910183490753426,
            0.7756323917337467,
            -0.5799505743932729,
        );
        (
            oblique(p, u, r, 8. * r),
            oblique(p, v, r, 8. * r),
            r,
            16. * PI - 16. / (3. * u.cross(v).magnitude()),
        )
    };
    let (a, b) = if reverse { (b, a) } else { (a, b) };
    check(
        &try_or(&a, &b, TOL * r).unwrap(),
        volume * r.powi(3),
        &[0],
        TOL * r,
    );
}

#[test]
fn seam_near_touch() { seam(false, false); }
#[test]
fn seam_near_touch_reversed() { seam(false, true); }
#[test]
fn half_seam_near_touch() { seam(true, false); }
#[test]
fn half_seam_near_touch_reversed() { seam(true, true); }
