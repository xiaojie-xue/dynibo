use approx::assert_relative_eq;
use dynibo::{
    BaseState, Error, Frame, INERTIAL_PARAMETERS_PER_LINK, IndexedLoad, LinkInertial, RobotModel,
    Twist, Wrench,
};
use nalgebra::{DMatrixView, DVectorView, Matrix3, Vector3};

const MIXED: &str = include_str!("data/oracle_mixed.urdf");

fn moving_base() -> BaseState {
    BaseState::new(
        Frame::new(Vector3::new(1., -0.3, 0.2), Vector3::new(0.5, -0.2, 0.4)),
        Twist::new(Vector3::new(0.4, 0.7, -0.2), Vector3::new(0.1, -0.2, 0.35)),
        Twist::new(Vector3::new(-0.6, 0.2, 0.14), Vector3::new(1.2, -0.7, 0.25)),
    )
    .unwrap()
}

fn check_product(y: &[f64], pi: &[f64], tau: &[f64]) {
    let matrix = DMatrixView::from_slice(y, tau.len(), pi.len());
    let predicted = matrix * DVectorView::from_slice(pi, pi.len());
    assert_relative_eq!(
        predicted.as_slice(),
        tau,
        epsilon = 1e-10,
        max_relative = 1e-10
    );
}

#[test]
fn unloaded_force_equals_regressor_product_in_both_base_modes() {
    for xml in [
        MIXED,
        include_str!("data/test_tree_7.urdf"),
        include_str!("data/test_arm_40.urdf"),
        include_str!("data/small_floating_base.urdf"),
    ] {
        let model = RobotModel::from_urdf_str(xml).unwrap();
        let mut fixed = model.robot();
        let mut floating = model.floating_robot().unwrap();
        let base = moving_base();
        let g = Vector3::new(0.43, 0.82, -8.12);
        fixed.set_gravity(g).unwrap();
        fixed.set_base_frame(*base.frame()).unwrap();
        floating.set_gravity(g).unwrap();
        let n = model.joint_count();
        let p = model.inertial_parameter_count();
        assert_eq!(p, 10 * model.link_count());
        let mut pi = vec![f64::NAN; p];
        model.inertial_parameters(&mut pi).unwrap();
        let mut fixed_y = vec![f64::NAN; n * p];
        let mut floating_y = vec![f64::NAN; (n + 6) * p];
        let mut tau = vec![0.; n + 6];
        for s in 1..=3 {
            let sample = |phase: f64| {
                (0..n)
                    .map(|i| ((i + 1) as f64 * 0.41 * s as f64 + phase).sin())
                    .collect::<Vec<_>>()
            };
            let (q, v, a) = (sample(0.), sample(1.), sample(2.));
            fixed
                .inverse_dynamics_regressor(&q, &v, &a, &mut fixed_y)
                .unwrap();
            fixed
                .inverse_dynamics(&q, &v, &a, &[], &mut tau[..n])
                .unwrap();
            assert!(fixed_y[..10 * n].iter().all(|v| *v == 0.));
            check_product(&fixed_y, &pi, &tau[..n]);
            let mut cached = vec![f64::NAN; n * p];
            fixed
                .state(&q, &v)
                .unwrap()
                .inverse_dynamics_regressor(&a, &mut cached)
                .unwrap();
            assert_eq!(cached, fixed_y);
            floating
                .inverse_dynamics_regressor(&base, &q, &v, &a, &mut floating_y)
                .unwrap();
            let mut state = floating.state(&base, &q, &v).unwrap();
            cached.resize((n + 6) * p, f64::NAN);
            state.inverse_dynamics_regressor(&a, &mut cached).unwrap();
            assert_eq!(cached, floating_y);
            state.inverse_dynamics(&a, &[], &mut tau).unwrap();
            check_product(&floating_y, &pi, &tau);
            for col in floating_y.chunks_exact(n + 6).take(10) {
                assert!(col[6..].iter().all(|v| *v == 0.));
            }
        }
    }
}

// Invert the standard coordinates for a physical perturbation around m=1, I=identity.
// Compare each column separately, including entries that vanish in the URDF.
fn inertial(p: &[f64; 10]) -> LinkInertial {
    let m = p[0];
    let c = Vector3::new(p[1], p[2], p[3]) / m;
    let i = Matrix3::new(p[4], p[5], p[6], p[5], p[7], p[8], p[6], p[8], p[9]);
    LinkInertial {
        mass: m,
        center_of_mass: c,
        inertia_at_com: i - m * (c.norm_squared() * Matrix3::identity() - c * c.transpose()),
    }
}

#[test]
fn each_column_matches_an_independent_inertia_perturbation() {
    let model = RobotModel::from_urdf_str(MIXED).unwrap();
    let mut robot = model.floating_robot().unwrap();
    let mut candidate = model.parameters();
    let base = moving_base();
    let (q, v, a) = ([0.2, 0.1, -0.5], [1.1, -0.3, 0.5], [0.31, 0.74, -0.42]);
    let rows = robot.generalized_count();
    let mut y = vec![0.; rows * robot.inertial_parameter_count()];
    robot
        .inverse_dynamics_regressor(&base, &q, &v, &a, &mut y)
        .unwrap();
    let mut pi = vec![0.; model.inertial_parameter_count()];
    let mut reference = vec![0.; rows];
    let mut tau = vec![0.; rows];
    robot.update_parameters(&candidate).unwrap();
    let nominal = [1., 0., 0., 0., 1., 0., 0., 1., 0., 1.];
    for l in 0..model.link_count() {
        let id = model.link_id_at(l).unwrap();
        candidate.set_link_inertial(id, inertial(&nominal)).unwrap();
        robot.try_update_parameters_in_place(&candidate).unwrap();
        robot
            .inverse_dynamics(&base, &q, &v, &a, &[], &mut reference)
            .unwrap();
        for k in 0..INERTIAL_PARAMETERS_PER_LINK {
            let mut params = nominal;
            params[k] += 0.01;
            candidate.set_link_inertial(id, inertial(&params)).unwrap();
            robot.try_update_parameters_in_place(&candidate).unwrap();
            robot.inertial_parameters(&mut pi).unwrap();
            assert_relative_eq!(&pi[l * 10..l * 10 + 10], params.as_slice(), epsilon = 1e-14);
            robot
                .inverse_dynamics(&base, &q, &v, &a, &[], &mut tau)
                .unwrap();
            for i in 0..rows {
                assert_relative_eq!(
                    tau[i] - reference[i],
                    0.01 * y[(l * 10 + k) * rows + i],
                    epsilon = 1e-12
                );
            }
        }
    }
    let mut after = vec![f64::NAN; y.len()];
    robot
        .inverse_dynamics_regressor(&base, &q, &v, &a, &mut after)
        .unwrap();
    assert_eq!(after, y);
}

#[test]
fn branches_zero_mass_and_external_loads() {
    let model = RobotModel::from_urdf_str(include_str!("data/test_tree_7.urdf")).unwrap();
    let mut robot = model.robot();
    let n = robot.joint_count();
    let p = robot.inertial_parameter_count();
    let mut y = vec![f64::NAN; p * n];
    let q = vec![0.3; n];
    robot
        .inverse_dynamics_regressor(&q, &q, &q, &mut y)
        .unwrap();
    let left = model.link_id("left_tool").unwrap();
    let right = model
        .joint_info(model.joint_id("right_shoulder").unwrap())
        .unwrap()
        .dof_index
        .unwrap();
    let i = (0..model.link_count())
        .position(|i| model.link_id_at(i).unwrap() == left)
        .unwrap();
    for col in y.chunks_exact(n).skip(10 * i).take(10) {
        assert_eq!(col[right], 0.);
    }
    let mut params = model.parameters();
    params
        .set_link_inertial(
            left,
            LinkInertial {
                mass: 0.,
                center_of_mass: Vector3::zeros(),
                inertia_at_com: Matrix3::zeros(),
            },
        )
        .unwrap();
    robot.update_parameters(&params).unwrap();
    let mut after = vec![0.; y.len()];
    robot
        .inverse_dynamics_regressor(&q, &q, &q, &mut after)
        .unwrap();
    assert_eq!(after, y);
    assert!(
        y[10 * i * n..10 * (i + 1) * n]
            .iter()
            .any(|x| x.abs() > 1e-4)
    );
    let mut pi = vec![0.; p];
    robot.inertial_parameters(&mut pi).unwrap();
    let loads = [IndexedLoad {
        link: left,
        wrench: Wrench::new(Vector3::x(), Vector3::z()),
    }];
    let mut tau = vec![0.; n];
    let mut external = vec![0.; n];
    robot
        .inverse_dynamics(&q, &q, &q, &loads, &mut tau)
        .unwrap();
    robot.set_gravity(Vector3::zeros()).unwrap();
    let zero = vec![0.; n];
    robot
        .inverse_dynamics(&q, &zero, &zero, &loads, &mut external)
        .unwrap();
    for (value, load) in tau.iter_mut().zip(external) {
        *value -= load;
    }
    check_product(&y, &pi, &tau);
}

#[test]
fn checks_shapes_and_finiteness_then_recovers() {
    let mut r = RobotModel::from_urdf_str(MIXED).unwrap().robot();
    let q = [0.; 3];
    let mut y = vec![0.; r.generalized_count() * r.inertial_parameter_count()];
    assert!(r.inertial_parameters(&mut y).is_err());
    assert!(
        r.inverse_dynamics_regressor(&q, &q, &q, &mut y[1..])
            .is_err()
    );
    for bad in [&[0.][..], &[0., f64::NAN, 0.]] {
        assert!(r.inverse_dynamics_regressor(bad, &q, &q, &mut y).is_err());
        assert!(r.inverse_dynamics_regressor(&q, bad, &q, &mut y).is_err());
        assert!(r.inverse_dynamics_regressor(&q, &q, bad, &mut y).is_err());
        assert!(
            r.state(&q, &q)
                .unwrap()
                .inverse_dynamics_regressor(bad, &mut y)
                .is_err()
        );
    }
    assert!(matches!(
        r.inverse_dynamics_regressor(&q, &[1e250; 3], &q, &mut y),
        Err(Error::NumericalFailure { .. })
    ));
    r.inverse_dynamics_regressor(&q, &q, &q, &mut y).unwrap();
    assert!(y.iter().all(|v| v.is_finite()));
    let mut empty = RobotModel::from_urdf_str(include_str!("data/fixed_arm.urdf"))
        .unwrap()
        .robot();
    empty
        .inverse_dynamics_regressor(&[], &[], &[], &mut [])
        .unwrap();
    assert!(
        empty
            .inverse_dynamics_regressor(&[0.], &[], &[], &mut [])
            .is_err()
    );
}

#[test]
fn simple_revolute_and_prismatic_columns_have_the_expected_units_and_signs() {
    // The hinge rotates about +Y. At q=0, gravity couples only to hx,
    // and angular acceleration couples only to Iyy at the link origin.
    let mut arm = RobotModel::from_urdf_str(include_str!("data/single_revolute.urdf"))
        .unwrap()
        .robot();
    let mut y = [f64::NAN; 20];
    arm.inverse_dynamics_regressor(&[0.], &[0.7], &[2.], &mut y)
        .unwrap();
    let mut expected = [0.; 20];
    expected[11] = -9.80665;
    expected[17] = 2.;
    assert_relative_eq!(y.as_slice(), expected.as_slice(), epsilon = 1e-14);
    let mut pi = [0.; 20];
    arm.inertial_parameters(&mut pi).unwrap();
    assert_relative_eq!(pi[11], 0.6, epsilon = 1e-14);
    assert_relative_eq!(pi[17], 0.05 + 2.0 * 0.3 * 0.3, epsilon = 1e-14);

    // A vertical slider after a fixed mount senses only its own mass.
    let mut slider = RobotModel::from_urdf_str(include_str!("data/fixed_mount_slider.urdf"))
        .unwrap()
        .robot();
    let mut y = [f64::NAN; 30];
    slider
        .inverse_dynamics_regressor(&[0.12], &[0.7], &[-1.], &mut y)
        .unwrap();
    let mut expected = [0.; 30];
    expected[20] = 9.80665 - 1.;
    assert_relative_eq!(y.as_slice(), expected.as_slice(), epsilon = 1e-14);
}

#[test]
fn rigid_prefix_and_pure_moments_are_projected_only_onto_relevant_rows() {
    // The fixed mount has no active ancestor. In floating mode its moments
    // still reach the root, even though the slider cannot observe them.
    let mut fixed =
        dynibo::Robot::from_urdf_str(include_str!("data/fixed_mount_slider.urdf")).unwrap();
    let mut p = fixed.parameters();
    let root = fixed.root_link_id();
    let mut inertia = p.link_inertial(root).unwrap();
    inertia.mass = 1.0;
    p.set_link_inertial(root, inertia).unwrap();
    fixed.try_update_parameters_in_place(&p).unwrap();
    let mut floating = fixed.model().floating_robot().unwrap();
    let mut y = [f64::NAN; 30];
    let rows = floating.generalized_count();
    let block_len = rows * INERTIAL_PARAMETERS_PER_LINK;
    let mut yf = [f64::NAN; 7 * 30];
    let (q, v, a) = ([0.1], [-0.2], [0.7]);
    let base = moving_base();
    for _ in 0..2 {
        // Other computations reuse the same scratch paths.
        let target = fixed.link_id("slider").unwrap();
        fixed.forward_kinematics(&q, target).unwrap();
        fixed
            .inverse_dynamics_regressor(&q, &v, &a, &mut y)
            .unwrap();
        assert!(y[..20].iter().all(|&x| x == 0.));
        floating
            .inverse_dynamics_regressor(&base, &q, &v, &a, &mut yf)
            .unwrap();
        for block in yf.chunks_exact(block_len) {
            let moments = &block[4 * rows..];
            assert!(moments.iter().any(|x| x.abs() > 1e-6));
            for col in moments.chunks_exact(rows) {
                assert_eq!(&col[3..], &[0.; 4]);
            }
        }
        assert!(
            yf[..2 * block_len]
                .chunks_exact(rows)
                .all(|col| col[6] == 0.)
        );
    }
}
