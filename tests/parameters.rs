use approx::assert_relative_eq;
use dynibo::{
    BaseState, Error, ErrorCategory, Frame, JointType, LinkInertial, Robot, RobotModel, Wrench,
};
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};

const XML: &str = include_str!("data/oracle_mixed.urdf");

#[test]
fn joint_handles_include_fixed_connections_and_preserve_dof_order() {
    let model = RobotModel::from_urdf_str(XML).unwrap();
    let file = RobotModel::from_urdf(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/data/oracle_mixed.urdf"
    ))
    .unwrap();
    assert!(RobotModel::from_urdf_str("invalid").is_err());
    assert_eq!(model.model_joint_count(), 4);
    assert_eq!(model.joint_count(), 3);
    for i in 0..4 {
        let id = model.joint_id_at(i).unwrap();
        let j = model.joint_info(id).unwrap();
        assert_eq!(model.joint_id(j.name).unwrap(), id);
        assert_eq!(j.parent, model.link_id_at(i).unwrap());
        assert_eq!(j.child, model.link_id_at(i + 1).unwrap());
        assert_eq!(
            file.joint_info(file.joint_id_at(i).unwrap())
                .unwrap()
                .origin,
            j.origin
        );
        assert_eq!(j.dof_index, [Some(0), None, Some(1), Some(2)][i]);
        if let Some(d) = j.dof_index {
            assert_eq!(j.name, model.joint_name(d).unwrap());
            assert_eq!(j.joint_type, model.joint_type(d).unwrap());
            assert_relative_eq!(j.axis.unwrap().norm(), 1.0);
        } else {
            assert_eq!(j.joint_type, JointType::Fixed);
            assert_eq!(j.axis, None);
        }
        assert!(matches!(file.joint_info(id), Err(Error::InvalidJointId)));
    }
    assert!(matches!(
        model.joint_id("missing"),
        Err(Error::UnknownJoint { .. })
    ));
    assert!(matches!(model.joint_id_at(4), Err(Error::InvalidJointId)));
}

fn calculations(robot: &mut Robot) -> Vec<f64> {
    let id = robot.link_id("tool").unwrap();
    let q = [0.17, -0.12, 0.31];
    let v = [-0.71, 0.11, 0.24];
    let a = [0.6, -0.4, 0.7];
    let frame = robot.forward_kinematics(&q, id).unwrap();
    let mut values = frame.translation.vector.as_slice().to_vec();
    values.extend_from_slice(frame.rotation.coords.as_slice());
    let mut jac = [0.; 18];
    let mut mass = [0.; 9];
    let mut forces = [0.; 3];
    let mut acc = [0.; 3];
    let mut state = robot.state(&q, &v).unwrap();
    assert_eq!(frame, state.forward_kinematics(id).unwrap());
    state.jacobian(id, &mut jac).unwrap();
    state.mass_matrix(&mut mass).unwrap();
    state.inverse_dynamics(&a, &[], &mut forces).unwrap();
    state
        .forward_dynamics(&[1.1, 0.3, -0.7], &[], &mut acc)
        .unwrap();
    values.extend(jac);
    values.extend(mass);
    values.extend(forces);
    values.extend(acc);
    values
}

#[test]
fn geometry_and_inertia_commit_matches_rebuilt_urdf_and_isolates_snapshots() {
    let model = RobotModel::from_urdf_str(XML).unwrap();
    let mut robot = model.robot();
    let g = Vector3::new(0.1, 0.7, -8.2);
    let base = Frame::new(Vector3::x(), Vector3::new(0.1, 0.2, 0.3));
    robot.set_gravity(g).unwrap();
    robot.set_base_frame(base).unwrap();
    let mut fork = robot.fork();
    let original = calculations(&mut robot);
    let nominal = model.parameters();
    let mut candidate = nominal.clone();
    let joint = model.joint_id("rigid_mount").unwrap();
    let slider = model.joint_id("slider").unwrap();
    let link = model.link_id("mounted_link").unwrap();
    let mut loads = model.load_buffer();
    loads.set(link, Wrench::zeros()).unwrap();
    let mut origin = candidate.joint_origin(joint).unwrap();
    origin.translation.vector.x = 0.38;
    candidate.set_joint_origin(joint, origin).unwrap();
    candidate
        .set_joint_axis(slider, Vector3::new(1.0, -3.0, 2.0))
        .unwrap();
    let mut inertia = candidate.link_inertial(link).unwrap();
    inertia.mass = 1.3;
    inertia.center_of_mass.z = 0.09;
    inertia.inertia_at_com = Matrix3::from_diagonal(&Vector3::new(0.15, 0.2, 0.25));
    candidate.set_link_inertial(link, inertia).unwrap();
    assert!(matches!(
        robot.try_update_parameters_in_place(&candidate),
        Err(Error::SharedModel)
    ));
    assert_eq!(original, calculations(&mut robot));
    robot.update_parameters(&candidate).unwrap();
    assert_eq!(robot.gravity_vector(), &g);
    assert_eq!(robot.base_frame(), &base);
    assert_eq!(robot.joint_info(joint).unwrap().origin, origin);
    assert_eq!(
        robot.joint_info(slider).unwrap().axis,
        candidate.joint_axis(slider).unwrap()
    );
    assert_eq!(robot.link_mass(link).unwrap(), inertia.mass);
    assert_eq!(
        robot.link_center_of_mass(link).unwrap(),
        inertia.center_of_mass
    );
    assert_eq!(robot.link_inertia(link).unwrap(), inertia.inertia_at_com);
    robot
        .gravity(&[0.; 3], loads.as_slice(), &mut [0.; 3])
        .unwrap();
    let mut urdf = urdf_rs::read_from_string(XML).unwrap();
    urdf.joints[1].origin.xyz[0] = 0.38;
    urdf.joints[2].axis.xyz.0 = [1.0, -3.0, 2.0];
    let i = &mut urdf.links[2].inertial;
    i.mass.value = 1.3;
    i.origin.xyz[2] = 0.09;
    i.origin.rpy.0 = [0.; 3];
    i.inertia = urdf_rs::Inertia {
        ixx: 0.15,
        iyy: 0.2,
        izz: 0.25,
        ..Default::default()
    };
    let mut rebuilt = RobotModel::from_urdf_str(&urdf_rs::write_to_string(&urdf).unwrap())
        .unwrap()
        .robot();
    rebuilt.set_gravity(g).unwrap();
    rebuilt.set_base_frame(base).unwrap();
    let updated = calculations(&mut robot);
    assert_ne!(updated, original);
    assert_relative_eq!(
        updated.as_slice(),
        calculations(&mut rebuilt).as_slice(),
        epsilon = 1e-11
    );
    assert_eq!(original, calculations(&mut fork));
    assert_ne!(model.link_mass(link).unwrap(), inertia.mass);
    let snapshot = robot.model();
    candidate.copy_from(&nominal).unwrap();
    assert!(matches!(
        robot.try_update_parameters_in_place(&candidate),
        Err(Error::SharedModel)
    ));
    robot.update_parameters(&candidate).unwrap();
    assert_eq!(snapshot.link_mass(link).unwrap(), 1.3);
    assert_eq!(original, calculations(&mut robot));
}

#[test]
fn foreign_handles_cannot_read_or_overwrite_the_same_slots() {
    // Identical XML guarantees the foreign handles point at valid indices.
    let model = RobotModel::from_urdf_str(XML).unwrap();
    let other = RobotModel::from_urdf_str(XML).unwrap();
    let joint = model.joint_id("shoulder").unwrap();
    let foreign = other.joint_id("shoulder").unwrap();
    let root = model.root_link_id();
    let mut candidate = model.parameters();
    let origin = candidate.joint_origin(joint).unwrap();
    let axis = candidate.joint_axis(joint).unwrap();
    let inertial = candidate.link_inertial(root).unwrap();

    assert!(matches!(
        candidate.joint_origin(foreign),
        Err(Error::InvalidJointId)
    ));
    assert!(matches!(
        candidate.joint_axis(foreign),
        Err(Error::InvalidJointId)
    ));
    assert!(matches!(
        candidate.set_joint_origin(foreign, Frame::identity()),
        Err(Error::InvalidJointId)
    ));
    assert!(matches!(
        candidate.set_joint_axis(foreign, Vector3::x()),
        Err(Error::InvalidJointId)
    ));
    assert!(matches!(
        candidate.link_inertial(other.root_link_id()),
        Err(Error::InvalidLinkId)
    ));
    assert!(matches!(
        candidate.set_link_inertial(
            other.root_link_id(),
            LinkInertial {
                mass: 2.0,
                ..inertial
            }
        ),
        Err(Error::InvalidLinkId)
    ));
    assert_eq!(candidate.joint_origin(joint).unwrap(), origin);
    assert_eq!(candidate.joint_axis(joint).unwrap(), axis);
    assert_eq!(candidate.link_inertial(root).unwrap(), inertial);
}

#[test]
fn invalid_candidates_are_rejected_without_partial_writes() {
    let m = RobotModel::from_urdf_str(XML).unwrap();
    let other = RobotModel::from_urdf_str(XML).unwrap();
    let mut p = m.parameters();
    let id = m.joint_id("shoulder").unwrap();
    let link = m.root_link_id();
    let initial = p.joint_origin(id).unwrap();
    assert!(matches!(
        p.copy_from(&other.parameters()),
        Err(Error::ParameterModelMismatch)
    ));
    assert!(matches!(
        other.robot().update_parameters(&p),
        Err(Error::ParameterModelMismatch)
    ));
    let mut invalid = initial;
    for w in [0., 2., 1e200, f64::NAN, 1.0 + 1e-12] {
        invalid.rotation = UnitQuaternion::new_unchecked(Quaternion::new(w, 0., 0., 0.));
        assert!(p.set_joint_origin(id, invalid).is_err());
        assert_eq!(p.joint_origin(id).unwrap(), initial);
    }
    assert!(
        p.set_joint_origin(id, Frame::translation(f64::NAN, 0., 0.))
            .is_err()
    );
    assert_eq!(p.joint_origin(id).unwrap(), initial);
    let fixed = m.joint_id("rigid_mount").unwrap();
    assert!(p.set_joint_axis(fixed, Vector3::x()).is_err());
    assert!(p.joint_axis(fixed).unwrap().is_none());
    let axis = p.joint_axis(id).unwrap();
    for v in [0., 1e-12, f64::NAN, f64::INFINITY] {
        assert!(p.set_joint_axis(id, Vector3::new(v, 0., 0.)).is_err());
        assert_eq!(p.joint_axis(id).unwrap(), axis);
    }
    p.set_joint_axis(id, Vector3::repeat(f64::MAX)).unwrap();
    assert_relative_eq!(
        p.joint_axis(id).unwrap().unwrap().norm(),
        1.,
        epsilon = 1e-14
    );
    let old = p.link_inertial(link).unwrap();
    let mut asym = Matrix3::identity();
    asym[(2, 0)] = 0.5;
    for bad in [
        LinkInertial { mass: -1., ..old },
        LinkInertial {
            mass: f64::NAN,
            ..old
        },
        LinkInertial {
            center_of_mass: Vector3::repeat(f64::INFINITY),
            ..old
        },
        LinkInertial {
            center_of_mass: Vector3::repeat(1e210),
            ..old
        },
        LinkInertial {
            inertia_at_com: asym,
            ..old
        },
        LinkInertial {
            inertia_at_com: Matrix3::repeat(f64::NAN),
            ..old
        },
        LinkInertial {
            inertia_at_com: -Matrix3::identity() * 1e-200,
            ..old
        },
    ] {
        let err = p.set_link_inertial(link, bad).unwrap_err();
        assert_eq!(err.category(), ErrorCategory::Model);
        assert!(err.to_string().contains("link index 0"));
        if !bad.center_of_mass[0].is_finite() {
            assert!(err.to_string().contains("center_of_mass"));
        }
        assert_eq!(p.link_inertial(link).unwrap(), old);
    }
    let mut floating = m.floating_robot().unwrap();
    floating.update_parameters(&p).unwrap();
    p.set_joint_origin(id, Frame::identity()).unwrap();
    p.set_link_inertial(link, LinkInertial { mass: 0., ..old })
        .unwrap();
    assert!(floating.try_update_parameters_in_place(&p).is_err());
    assert_eq!(floating.joint_info(id).unwrap().origin, initial);
    assert_eq!(floating.link_mass(link).unwrap(), old.mass);
    let mut fixed = m.robot();
    fixed.update_parameters(&p).unwrap();
    assert!(fixed.model().floating_robot().is_err());
    p.copy_from(&m.parameters()).unwrap();
    floating.try_update_parameters_in_place(&p).unwrap();
    assert_eq!(floating.joint_info(id).unwrap().axis, axis);
    floating
        .mass_matrix(
            &BaseState::stationary(Frame::identity()).unwrap(),
            &[0.; 3],
            &mut [0.; 81],
        )
        .unwrap();
}

#[test]
fn accepted_rotation_drift_does_not_accumulate_along_the_chain() {
    let model = RobotModel::from_urdf_str(include_str!("data/test_arm_40.urdf")).unwrap();
    let mut params = model.parameters();
    let scale = (1.0_f64 + 9e-13).sqrt();
    for i in 0..model.model_joint_count() {
        let id = model.joint_id_at(i).unwrap();
        let mut origin = params.joint_origin(id).unwrap();
        origin.rotation = UnitQuaternion::new_unchecked(origin.rotation.into_inner() * scale);
        params.set_joint_origin(id, origin).unwrap();
        assert!(
            (params
                .joint_origin(id)
                .unwrap()
                .rotation
                .coords
                .norm_squared()
                - 1.)
                .abs()
                < 1e-15
        );
    }
    let mut robot = model.robot();
    robot.update_parameters(&params).unwrap();
    let tool = model.link_id("test_link_40").unwrap();
    let pose = robot.forward_kinematics(&[0.06; 40], tool).unwrap();
    let r = pose.rotation.to_rotation_matrix().into_inner();
    assert!((r.transpose() * r - Matrix3::identity()).amax() < 1e-13);
}

#[test]
fn roundoff_asymmetry_is_averaged_before_deriving_origin_inertia() {
    let model = RobotModel::from_urdf_str(XML).unwrap();
    let mut trial = model.parameters();
    let id = model.root_link_id();
    let mut inertia = Matrix3::identity();
    inertia[(0, 2)] = 0.125;
    inertia[(2, 0)] = 0.125 + 32.0 * f64::EPSILON;
    let expected = 0.125 + 16.0 * f64::EPSILON;
    trial
        .set_link_inertial(
            id,
            LinkInertial {
                mass: 1.0,
                center_of_mass: Vector3::zeros(),
                inertia_at_com: inertia,
            },
        )
        .unwrap();
    let stored = trial.link_inertial(id).unwrap().inertia_at_com;
    assert_eq!(stored[(0, 2)], expected);
    assert_eq!(stored[(2, 0)], expected);
    let mut robot = model.robot();
    robot.update_parameters(&trial).unwrap();
    let mut pi = vec![0.0; robot.inertial_parameter_count()];
    robot.inertial_parameters(&mut pi).unwrap();
    assert_eq!(pi[6], expected); // Ixz precedes Iyy in Dynibo.
    assert_eq!(pi[7], 1.0);
}

#[test]
fn floating_geometry_and_inertia_match_rebuilt_urdf_without_changing_fork() {
    use dynibo::{FloatingRobot, Twist};
    let base = BaseState::new(
        Frame::new(Vector3::x(), Vector3::new(0.1, 0.2, 0.3)),
        Twist::new(Vector3::new(0.7, 0.5, -0.2), Vector3::y()),
        Twist::new(Vector3::z(), Vector3::new(-0.2, 0.3, 0.6)),
    )
    .unwrap();
    let evaluate = |robot: &mut FloatingRobot| {
        let tool = robot.link_id("tool").unwrap();
        let mut state = robot
            .state(&base, &[0.4, -0.1, 0.9], &[-0.2, 0.13, 0.4])
            .unwrap();
        let pose = state.forward_kinematics(tool).unwrap();
        let mut values = pose.translation.vector.as_slice().to_vec();
        values.extend_from_slice(pose.rotation.coords.as_slice());
        let mut jac = [0.; 54];
        let mut mass = [0.; 81];
        let mut tau = [0.; 9];
        let mut acc = [0.; 9];
        state.jacobian(tool, &mut jac).unwrap();
        state.mass_matrix(&mut mass).unwrap();
        state
            .inverse_dynamics(&[0.3, -0.4, 0.7], &[], &mut tau)
            .unwrap();
        state.forward_dynamics(&[0.25; 9], &[], &mut acc).unwrap();
        values.extend(jac);
        values.extend(mass);
        values.extend(tau);
        values.extend(acc);
        values
    };
    let model = RobotModel::from_urdf_str(XML).unwrap();
    let mut robot = model.floating_robot().unwrap();
    let mut fork = robot.fork();
    let original = evaluate(&mut robot);
    let shoulder = model.joint_id("shoulder").unwrap();
    let link = model.link_id("link_a").unwrap();
    let mut candidate = model.parameters();
    let mut origin = candidate.joint_origin(shoulder).unwrap();
    origin.rotation = UnitQuaternion::from_euler_angles(-0.3, 0.2, 0.1);
    candidate.set_joint_origin(shoulder, origin).unwrap();
    candidate
        .set_joint_axis(shoulder, Vector3::new(-1., 2., 3.))
        .unwrap();
    let mut inertia = candidate.link_inertial(link).unwrap();
    inertia.mass = 2.3;
    inertia.center_of_mass.x = 0.17;
    inertia.inertia_at_com =
        Matrix3::new(0.1, -0.003, 0.002, -0.003, 0.11, 0.001, 0.002, 0.001, 0.12);
    candidate.set_link_inertial(link, inertia).unwrap();
    assert!(matches!(
        robot.try_update_parameters_in_place(&candidate),
        Err(Error::SharedModel)
    ));
    robot.update_parameters(&candidate).unwrap();

    let mut urdf = urdf_rs::read_from_string(XML).unwrap();
    urdf.joints[0].origin.rpy.0 = [-0.3, 0.2, 0.1];
    urdf.joints[0].axis.xyz.0 = [-1., 2., 3.];
    let i = &mut urdf.links[1].inertial;
    i.origin.rpy.0 = [0.; 3];
    i.origin.xyz[0] = 0.17;
    i.mass.value = 2.3;
    i.inertia = urdf_rs::Inertia {
        ixx: 0.1,
        ixy: -0.003,
        ixz: 0.002,
        iyy: 0.11,
        iyz: 0.001,
        izz: 0.12,
    };
    let mut rebuilt = RobotModel::from_urdf_str(&urdf_rs::write_to_string(&urdf).unwrap())
        .unwrap()
        .floating_robot()
        .unwrap();
    let updated = evaluate(&mut robot);
    assert_ne!(updated, original);
    assert_relative_eq!(
        updated.as_slice(),
        evaluate(&mut rebuilt).as_slice(),
        epsilon = 1e-11
    );
    assert_eq!(evaluate(&mut fork), original);
    robot
        .try_update_parameters_in_place(&model.parameters())
        .unwrap();
    assert_eq!(evaluate(&mut robot), original);
}

#[test]
fn robot_string_constructors_validate_the_base_mode() {
    use dynibo::FloatingRobot;
    let fixed = Robot::from_urdf_str(XML).unwrap();
    let floating = FloatingRobot::from_urdf_str(XML).unwrap();
    assert_eq!(fixed.joint_count(), floating.joint_count());
    assert_ne!(fixed.root_link_id(), floating.root_link_id());
    assert!(Robot::from_urdf_str("invalid").is_err());
    assert!(FloatingRobot::from_urdf_str("invalid").is_err());
    let zero_root = include_str!("data/fixed_arm.urdf");
    assert!(Robot::from_urdf_str(zero_root).is_ok());
    assert!(FloatingRobot::from_urdf_str(zero_root).is_err());
}

#[test]
fn export_uncommitted_inertias_without_touching_the_robot() {
    let mut robot = Robot::from_urdf_str(XML).unwrap();
    let mut p = robot.parameters();
    let link = robot.link_id("link_a").unwrap();
    let mut inertia = p.link_inertial(link).unwrap();
    inertia.mass += 0.25;
    inertia.center_of_mass.z += 0.01;
    let count = p.inertial_parameter_count();
    assert_eq!(count, robot.inertial_parameter_count());
    let mut original = vec![0.; count];
    robot.inertial_parameters(&mut original).unwrap();
    let mut candidate = vec![f64::NAN; count];
    p.set_link_inertial(link, inertia).unwrap();
    assert!(matches!(
        p.inertial_parameters(&mut candidate[1..]),
        Err(Error::WrongSliceLength { .. })
    ));
    assert!(candidate.iter().all(|v| v.is_nan()));
    p.inertial_parameters(&mut candidate).unwrap();
    assert_ne!(candidate, original);
    let mut observed = vec![0.; count];
    robot.inertial_parameters(&mut observed).unwrap();
    assert_eq!(observed, original);
    robot.try_update_parameters_in_place(&p).unwrap();
    robot.inertial_parameters(&mut observed).unwrap();
    assert_eq!(observed, candidate);
}
