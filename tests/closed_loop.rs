use dynibo::{
    BaseState, ClosureOptions, ConstraintKind, Error, Frame, IndexedLoad, Robot, Twist, Wrench,
    nalgebra::{DMatrix, DVector, Vector3},
};
const ANKLE: &str = include_str!("../examples/data/parallel_ankle.urdf");
const MOTORS: [&str; 2] = ["j_cranka", "j_crankb"];
const PR: [&str; 2] = ["j_pitch", "j_foot"];
const CIRCLE: &str = r#"<robot name="circle">
<link name="base"/><link name="slide"/><link name="tip">
<inertial><mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" iyz="0" ixz="0"/></inertial></link>
<joint name="x" type="prismatic"><parent link="base"/><child link="slide"/><axis xyz="1 0 0"/><limit lower="-3" upper="3" effort="10" velocity="10"/></joint>
<joint name="y" type="prismatic"><parent link="slide"/><child link="tip"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="10" velocity="10"/></joint>
<constraint name="circle" type="distance"><frame_a link="tip"/><frame_b link="base"/><distance value="1"/></constraint></robot>"#;
fn close(a: &[f64], b: &[f64], eps: f64) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() < eps, "{x} != {y}");
    }
}
#[test]
fn circle_closed_form_branches_and_failure_recovery() -> dynibo::Result<()> {
    let mut robot = Robot::from_urdf_str(CIRCLE)?;
    assert_eq!(
        robot.constraint(0),
        Some(("circle", ConstraintKind::Distance(1.)))
    );
    let mut r = robot.reduced_model(&["x"])?;
    let mut f = [0.; 2];
    assert!(matches!(
        r.expand_position(&[0.], &mut f),
        Err(Error::ConstraintSingular { .. })
    ));
    for sign in [1., -1.] {
        r.set_seed(&[0., sign])?;
        r.expand_position(&[0.6], &mut f)?;
        close(&f, &[0.6, sign * 0.8], 1e-10);
        let mut h = [0.; 2];
        robot.constraint_jacobian(&f, &mut h)?;
        close(&h, &f, 1e-12);
        let mut g = [0.];
        robot.constraint_bias(&f, &[0.8, -sign * 0.6], &mut g)?;
        close(&g, &[1.], 1e-12);
        r.expand_velocity(&[0.6], &[0.8], &mut f)?;
        close(&f, &[0.8, -sign * 0.6], 1e-10);
        r.expand_acceleration(&[0.6], &[0.8], &[0.], &mut f)?;
        close(&f, &[0., -sign * 1.25], 1e-9);
        let mut u = [0.];
        let mut l = [0.];
        r.inverse_dynamics_with_reactions(&[0.6], &[0.8], &[0.], &[], &mut u, &mut l)?;
        close(&l, &[-3.125], 1e-8);
        close(&u, &[1.875], 1e-8);
        r.mass_matrix(&[0.6], &mut u)?;
        close(&u, &[3.125], 1e-8);
        assert!(r.expand_position(&[1.5], &mut f).is_err());
        r.expand_position(&[0.6], &mut f)?;
        close(&f, &[0.6, sign * 0.8], 1e-10);
    }
    Ok(())
}

#[test]
fn ankle_geometry_and_derivatives() -> dynibo::Result<()> {
    let mut tree = Robot::from_urdf(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/examples/data/parallel_ankle.urdf"
    ))?;
    assert_eq!(
        (
            tree.joint_count(),
            tree.constraint_count(),
            tree.constraint_dimension()
        ),
        (8, 2, 6)
    );
    assert_eq!(
        tree.model().constraint(1),
        Some(("loop_b", ConstraintKind::Spherical))
    );
    let mut pr = tree.reduced_model(&PR)?;
    let mut ab = tree.reduced_model(&MOTORS)?;
    let mut q = [0.; 8];
    let mut recovered = q;
    for i in 0..100 {
        let x = [0.15 * (i as f64 * 0.3).cos(), 0.14 * (i as f64 * 0.7).sin()];
        pr.expand_position(&x, &mut q)?;
        ab.expand_position(&[q[1], q[2]], &mut recovered)?;
        close(&q, &recovered, 1e-8);
    }
    let mut h = DMatrix::zeros(6, 8);
    let mut n = DMatrix::zeros(8, 2);
    let x = [q[0], q[3]];
    pr.velocity_map(&x, n.as_mut_slice())?;
    tree.constraint_jacobian(&q, h.as_mut_slice())?;
    assert!((&h * &n).amax() < 1e-11);
    let mut g = [0.; 6];
    let v = [0.2, 0.4, -0.5, 0.7, -0.1, 0.65, 0.42, -0.3];
    tree.constraint_bias(&q, &v, &mut g)?;
    let e = 1e-5;
    let eval = |tree: &mut Robot, t: f64| {
        let qt: [f64; 8] = std::array::from_fn(|i| q[i] + t * v[i]);
        let mut residual = DVector::zeros(6);
        let mut jac = DMatrix::zeros(6, 8);
        tree.constraint_residual(&qt, residual.as_mut_slice())
            .unwrap();
        tree.constraint_jacobian(&qt, jac.as_mut_slice()).unwrap();
        (residual, jac)
    };
    let (fp, jp) = eval(&mut tree, e);
    let (fm, jm) = eval(&mut tree, -e);
    let vel = DVector::from_column_slice(&v);
    close(
        ((fp - fm) / (2. * e)).as_slice(),
        (h * &vel).as_slice(),
        1e-9,
    );
    close(&g, ((jp - jm) * vel / (2. * e)).as_slice(), 1e-9);
    let foot = tree.link_id("foot")?;
    let mut j = DMatrix::zeros(6, 8);
    let mut jr = DMatrix::zeros(6, 2);
    tree.jacobian(&q, foot, j.as_mut_slice())?;
    pr.jacobian(&x, foot, jr.as_mut_slice())?;
    assert!((j * n - jr).amax() < 1e-9);
    Ok(())
}

#[test]
fn ankle_projection_kkt_and_regressor() -> dynibo::Result<()> {
    let tree = Robot::from_urdf_str(ANKLE)?;
    let mut r = tree.reduced_model(&MOTORS)?;
    let foot = tree.link_id("foot")?;
    let load = IndexedLoad {
        link: foot,
        wrench: Wrench::new(Vector3::new(0.5, 0.2, -0.1), Vector3::new(0.3, -0.3, 1.2)),
    };
    let x = [0.09, -0.13];
    let v = [0.34, 0.15];
    let a = [-0.6, 0.51];
    let mut u = [0.; 2];
    let mut l = [0.; 6];
    let mut af = [0.; 8];
    let mut expected = af;
    let mut lf = l;
    r.expand_acceleration(&x, &v, &a, &mut expected)?;
    for loads in [&[load][..], &[][..]] {
        r.inverse_dynamics_with_reactions(&x, &v, &a, loads, &mut u, &mut l)?;
        let mut f = [0.; 8];
        f[1] = u[0];
        f[2] = u[1];
        r.constrained_forward_dynamics(&x, &v, &f, loads, &mut af, &mut lf)?;
        close(&af, &expected, 1e-9);
        close(&lf, &l, 1e-9);
        let mut ar = [0.; 2];
        r.forward_dynamics(&x, &v, &u, loads, &mut ar)?;
        close(&ar, &a, 1e-9);
    }
    let mut pi = DVector::zeros(tree.inertial_parameter_count());
    let mut y = DMatrix::zeros(2, pi.len());
    tree.inertial_parameters(pi.as_mut_slice())?;
    r.inverse_dynamics_regressor(&x, &v, &a, y.as_mut_slice())?;
    close((y * pi).as_slice(), &u, 1e-10);
    Ok(())
}

#[test]
fn floating_with_nonzero_base_motion() -> dynibo::Result<()> {
    let tree = Robot::from_urdf_str(ANKLE)?.model().floating_robot()?;
    let mut r = tree.reduced_model(&PR)?;
    let b = BaseState::new(
        Frame::new(Vector3::new(0.5, 0.1, 1.), Vector3::new(0.2, -0.1, 0.5)),
        Twist::new(Vector3::x(), Vector3::y()),
        Twist::new(Vector3::z(), Vector3::x()),
    )?;
    let x = [0.09, -0.1];
    let v = [0.34, 0.15];
    let a = [-0.6, 0.51];
    let mut u = [0.; 8];
    let mut l = [0.; 6];
    let mut acc = [0.; 8];
    r.inverse_dynamics_with_reactions(&b, &x, &v, &a, &[], &mut u, &mut l)?;
    r.forward_dynamics(&b, &x, &v, &u, &[], &mut acc)?;
    close(&acc, &[0., 0., 1., 1., 0., 0., a[0], a[1]], 1e-9);
    let mut f = [0.; 14];
    f[..6].copy_from_slice(&u[..6]);
    f[6] = u[6];
    f[9] = u[7];
    let mut full = [0.; 14];
    let mut lf = [0.; 6];
    r.constrained_forward_dynamics(&b, &x, &v, &f, &[], &mut full, &mut lf)?;
    close(&lf, &l, 1e-9);
    close(&full[..6], &acc[..6], 1e-9);
    close(&[full[6], full[9]], &a, 1e-9);
    Ok(())
}

#[test]
fn errors_are_explicit() -> dynibo::Result<()> {
    for bad in [
        "type=\"bad\"",
        "type=\"spherical\"",
        "type=\"distance\" extra=\"x\"",
    ] {
        assert!(Robot::from_urdf_str(&CIRCLE.replace("type=\"distance\"", bad)).is_err());
    }
    for bad in ["0", "NaN", "-2", "inf", ""] {
        assert!(
            Robot::from_urdf_str(&CIRCLE.replace("value=\"1\"", &format!("value=\"{bad}\"")))
                .is_err()
        );
    }
    assert!(Robot::from_urdf_str(&ANKLE.replace("loop_b", "loop_a")).is_err());
    assert!(
        Robot::from_urdf_str(&ANKLE.replace("link=\"foot\" xyz", "link=\"unknown\" xyz")).is_err()
    );
    assert!(Robot::from_urdf_str(&ANKLE.replace("0.04 0.035 0", "0.1 0")).is_err());
    let mut tree = Robot::from_urdf_str(ANKLE)?;
    assert!(tree.reduced_model(&["j_pitch", "j_pitch"]).is_err());
    assert!(tree.reduced_model(&["j_pitch"]).is_err());
    assert!(tree.constraint_jacobian(&[0.; 8], &mut [0.; 6]).is_err());
    let mut r = tree.reduced_model(&PR)?;
    assert!(
        r.set_options(ClosureOptions {
            tolerance: f64::NAN,
            ..Default::default()
        })
        .is_err()
    );
    assert!(r.expand_position(&[0.; 2], &mut [0.; 7]).is_err());
    assert!(r.expand_position(&[0., f64::NAN], &mut [0.; 8]).is_err());
    r.set_options(ClosureOptions {
        max_iterations: 1,
        ..Default::default()
    })?;
    assert!(matches!(
        r.expand_position(&[0.15, 0.15], &mut [0.; 8]),
        Err(Error::ClosureNotConverged { .. })
    ));
    Ok(())
}

#[test]
fn kkt_accepts_singular_tree_inertia_and_rejects_bad_chart() -> dynibo::Result<()> {
    // The second axis is massless but constrained. The remaining tangent
    // direction has positive inertia, so both KKT and reduction are well posed.
    let xml=CIRCLE.replace("<link name=\"slide\"/>","<link name=\"slide\"><inertial><mass value=\"2\"/><inertia ixx=\"1\" iyy=\"1\" izz=\"1\" ixy=\"0\" iyz=\"0\" ixz=\"0\"/></inertial></link>").replace("<link name=\"tip\">\n<inertial><mass value=\"2\"/>","<link name=\"tip\">\n<inertial><mass value=\"0\"/>");
    let mut robot = Robot::from_urdf_str(&xml)?;
    let mut mass = [0.; 4];
    robot.mass_matrix(&[0., 1.], &mut mass)?;
    close(&mass, &[2., 0., 0., 0.], 1e-12);
    let mut r = robot.reduced_model(&["x"])?;
    r.set_seed(&[0., 1.])?;
    let mut a = [0.; 2];
    let mut l = [0.];
    r.constrained_forward_dynamics(&[0.], &[0.5], &[4., 3.], &[], &mut a, &mut l)?;
    close(&a, &[2., -0.25], 1e-11);
    close(&l, &[-3.], 1e-11);
    r.set_seed(&[1., 1e-12])?;
    assert!(matches!(
        r.expand_position(&[1.], &mut a),
        Err(Error::ConstraintSingular { .. })
    ));
    Ok(())
}
