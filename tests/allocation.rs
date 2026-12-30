use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
    hint::black_box,
    path::PathBuf,
};

use dynibo::{FloatingRobot, Frame, InverseKinematicsOptions, Robot};

struct CountingAllocator;

thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

fn record_allocation() {
    COUNTING.with(|counting| {
        if counting.get() {
            ALLOCATIONS.with(|allocations| allocations.set(allocations.get() + 1));
        }
    });
}

fn reset_allocation_count() {
    ALLOCATIONS.with(|allocations| allocations.set(0));
}

fn set_counting(enabled: bool) {
    COUNTING.with(|counting| counting.set(enabled));
}

fn allocation_count() -> usize {
    ALLOCATIONS.with(Cell::get)
}

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record_allocation();
        // SAFETY: Delegates the unchanged layout to the system allocator.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        // SAFETY: Delegates the pointer and layout supplied by the caller.
        unsafe { System.dealloc(pointer, layout) }
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        record_allocation();
        // SAFETY: Delegates the caller-supplied allocation to the system allocator.
        unsafe { System.realloc(pointer, layout, new_size) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record_allocation();
        // SAFETY: Delegates the unchanged layout to the system allocator.
        unsafe { System.alloc_zeroed(layout) }
    }
}

#[test]
fn floating_calculations_do_not_allocate_after_robot_creation() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data/floating_arm.urdf");
    let mut robot = FloatingRobot::from_urdf(path).unwrap();
    let target = robot.link_id("tool").unwrap();
    let q = [0.2, 0.1];
    let qd = [-0.3, 0.4];
    let qdd = [0.5, -0.2];
    let base = dynibo::BaseState::new(
        Frame::identity(),
        dynibo::Twist::zeros(),
        dynibo::Twist::zeros(),
    )
    .unwrap();
    let mut jacobian = [0.0; 48];
    let mut derivative = [0.0; 48];
    let mut matrix = [0.0; 64];
    let mut output = [0.0; 8];
    let mut forward_output = [0.0; 8];
    let mut poses = vec![Frame::identity(); robot.link_count()];
    let mut loads = robot.load_buffer();
    let wrench = dynibo::Wrench::zeros();

    reset_allocation_count();
    set_counting(true);
    for _ in 0..10 {
        loads.set(target, wrench).unwrap();
        loads.add(target, wrench).unwrap();
        robot.forward_kinematics_all(&base, &q, &mut poses).unwrap();
        robot
            .gravity(&base, &q, loads.as_slice(), &mut output)
            .unwrap();
        loads.remove(target).unwrap();
        loads.clear();
        black_box(robot.forward_kinematics(&base, &q, target).unwrap());
        robot.jacobian(&base, &q, target, &mut jacobian).unwrap();
        robot
            .jacobian_derivative(&base, &q, &qd, target, &mut derivative)
            .unwrap();
        black_box(
            robot
                .forward_velocity_kinematics(&base, &q, &qd, target, &Frame::identity())
                .unwrap(),
        );
        black_box(
            robot
                .forward_acceleration_kinematics(&base, &q, &qd, &qdd, target)
                .unwrap(),
        );
        robot.mass_matrix(&base, &q, &mut matrix).unwrap();
        robot
            .velocity_product_forces(&base, &q, &qd, &mut output)
            .unwrap();
        robot.gravity(&base, &q, &[], &mut output).unwrap();
        robot
            .inverse_dynamics(&base, &q, &qd, &qdd, &[], &mut output)
            .unwrap();
        robot
            .forward_dynamics(&base, &q, &qd, &output, &[], &mut forward_output)
            .unwrap();
        {
            let mut state = robot.state(&base, &q, &qd).unwrap();
            black_box(state.forward_kinematics(target).unwrap());
            state.forward_kinematics_all(&mut poses).unwrap();
            black_box(
                state
                    .forward_velocity_kinematics(target, &Frame::identity())
                    .unwrap(),
            );
            black_box(state.forward_acceleration_kinematics(&qdd, target).unwrap());
            state.jacobian(target, &mut jacobian).unwrap();
            state.jacobian_derivative(target, &mut derivative).unwrap();
            state.mass_matrix(&mut matrix).unwrap();
            state.velocity_product_forces(&mut output).unwrap();
            state.gravity(&[], &mut output).unwrap();
            state.inverse_dynamics(&qdd, &[], &mut output).unwrap();
            state
                .forward_dynamics(&output, &[], &mut forward_output)
                .unwrap();
        }
        black_box((&jacobian, &derivative, &matrix, &output));
    }
    set_counting(false);
    assert_eq!(allocation_count(), 0);
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[test]
fn shared_model_handles_and_metadata_do_not_allocate() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data/test_arm.urdf");
    let model = dynibo::RobotModel::from_urdf(path).unwrap();
    let fixed = model.robot();
    let floating = model.floating_robot().unwrap();
    reset_allocation_count();
    set_counting(true);
    for _ in 0..10 {
        let shared = black_box(model.clone());
        black_box(fixed.model());
        black_box(floating.model());
        shared.validate_floating_base().unwrap();
        black_box(shared.name());
        black_box(shared.joint_name(0).unwrap());
        black_box(shared.link_mass(shared.root_link_id()).unwrap());
    }
    set_counting(false);
    assert_eq!(allocation_count(), 0);
}

#[test]
fn dynamic_calculations_do_not_allocate_after_robot_creation() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data/test_arm.urdf");
    let mut robot = Robot::from_urdf(path).unwrap();
    let target_id = robot.link_id("test_link_4").unwrap();
    let q = [0.1, 0.8, -0.6, 0.3];
    let qd = [-0.2, 0.4, -0.1, 0.5];
    let qdd = [0.3, -0.2, 0.4, -0.1];
    let initial = [0.0; 4];
    let mut jacobian = [0.0; 24];
    let mut jacobian_derivative = [0.0; 24];
    let mut mass = [0.0; 16];
    let mut velocity_product = [0.0; 4];
    let mut output = [0.0; 4];
    let mut forward_output = [0.0; 4];
    let mut poses = vec![Frame::identity(); robot.link_count()];
    let mut loads = robot.load_buffer();
    let wrench = dynibo::Wrench::zeros();
    let desired = robot.forward_kinematics(&q, target_id).unwrap();

    robot.jacobian(&q, target_id, &mut jacobian).unwrap();
    robot
        .inverse_kinematics(
            &initial,
            target_id,
            &desired,
            InverseKinematicsOptions::default(),
            &mut output,
        )
        .unwrap();

    reset_allocation_count();
    set_counting(true);
    for _ in 0..10 {
        loads.set(target_id, wrench).unwrap();
        loads.add(target_id, wrench).unwrap();
        robot.forward_kinematics_all(&q, &mut poses).unwrap();
        robot.gravity(&q, loads.as_slice(), &mut output).unwrap();
        loads.remove(target_id).unwrap();
        loads.clear();
        black_box(robot.forward_kinematics(&q, target_id).unwrap());
        robot.jacobian(&q, target_id, &mut jacobian).unwrap();
        robot.mass_matrix(&q, &mut mass).unwrap();
        robot
            .velocity_product_forces(&q, &qd, &mut velocity_product)
            .unwrap();
        robot
            .jacobian_derivative(&q, &qd, target_id, &mut jacobian_derivative)
            .unwrap();
        black_box(
            robot
                .forward_velocity_kinematics(&q, &qd, target_id, &Frame::identity())
                .unwrap(),
        );
        black_box(
            robot
                .forward_acceleration_kinematics(&q, &qd, &qdd, target_id)
                .unwrap(),
        );
        robot.gravity(&q, &[], &mut output).unwrap();
        robot
            .inverse_dynamics(&q, &qd, &qdd, &[], &mut output)
            .unwrap();
        robot
            .forward_dynamics(&q, &qd, &output, &[], &mut forward_output)
            .unwrap();
        robot
            .inverse_kinematics(
                &initial,
                target_id,
                &desired,
                InverseKinematicsOptions::default(),
                &mut output,
            )
            .unwrap();
        {
            let mut state = robot.state(&q, &qd).unwrap();
            black_box(state.forward_kinematics(target_id).unwrap());
            state.forward_kinematics_all(&mut poses).unwrap();
            black_box(
                state
                    .forward_velocity_kinematics(target_id, &Frame::identity())
                    .unwrap(),
            );
            black_box(
                state
                    .forward_acceleration_kinematics(&qdd, target_id)
                    .unwrap(),
            );
            state.jacobian(target_id, &mut jacobian).unwrap();
            state
                .jacobian_derivative(target_id, &mut jacobian_derivative)
                .unwrap();
            state.mass_matrix(&mut mass).unwrap();
            state
                .velocity_product_forces(&mut velocity_product)
                .unwrap();
            state.gravity(&[], &mut output).unwrap();
            state.inverse_dynamics(&qdd, &[], &mut output).unwrap();
            state
                .forward_dynamics(&output, &[], &mut forward_output)
                .unwrap();
        }
        black_box((&jacobian, &output));
    }
    set_counting(false);

    assert_eq!(allocation_count(), 0);
}

#[test]
fn private_parameter_updates_and_regressors_reuse_all_storage() {
    use dynibo::nalgebra::Vector3;
    let model = dynibo::RobotModel::from_urdf_str(include_str!("data/floating_arm.urdf")).unwrap();
    let mut fixed = model.robot();
    let mut floating = model.floating_robot().unwrap();
    let nominal = model.parameters();
    let mut candidate = nominal.clone();
    let joint = model.joint_id("shoulder").unwrap();
    let link = model.link_id("tool").unwrap();
    let base = dynibo::BaseState::stationary(Frame::identity()).unwrap();
    let mut pi = vec![0.; model.inertial_parameter_count()];
    let mut y = vec![0.; fixed.generalized_count() * pi.len()];
    let mut yf = vec![0.; floating.generalized_count() * pi.len()];
    fixed.update_parameters(&nominal).unwrap();
    floating.update_parameters(&nominal).unwrap();
    let q = [0.5, 0.1];
    reset_allocation_count();
    set_counting(true);
    for i in 0..10 {
        candidate.copy_from(&nominal).unwrap();
        let mut pose = candidate.joint_origin(joint).unwrap();
        pose.translation.vector.x += 0.01 * i as f64;
        candidate.set_joint_origin(joint, pose).unwrap();
        candidate
            .set_joint_axis(joint, Vector3::new(0.3, 0.4, 0.6))
            .unwrap();
        let mut props = candidate.link_inertial(link).unwrap();
        props.mass += 0.1 * i as f64;
        candidate.set_link_inertial(link, props).unwrap();
        candidate.inertial_parameters(black_box(&mut pi)).unwrap();
        black_box(&pi);
        fixed.try_update_parameters_in_place(&candidate).unwrap();
        floating.try_update_parameters_in_place(&candidate).unwrap();
        fixed.update_parameters(&candidate).unwrap();
        fixed.inertial_parameters(&mut pi).unwrap();
        fixed
            .inverse_dynamics_regressor(&q, &q, &q, &mut y)
            .unwrap();
        floating
            .inverse_dynamics_regressor(&base, &q, &q, &q, &mut yf)
            .unwrap();
        black_box((&y, &yf, &pi));
        fixed
            .state(&q, &q)
            .unwrap()
            .inverse_dynamics_regressor(&q, &mut y)
            .unwrap();
        floating
            .state(&base, &q, &q)
            .unwrap()
            .inverse_dynamics_regressor(&q, &mut yf)
            .unwrap();
        black_box((&y, &yf));
    }
    set_counting(false);
    assert_eq!(allocation_count(), 0);
}

#[test]
fn closed_loop_calculations_reuse_all_scratch() -> dynibo::Result<()> {
    let mut tree = Robot::from_urdf_str(include_str!("../examples/data/parallel_ankle.urdf"))?;
    let mut r = tree.reduced_model(&["j_cranka", "j_crankb"])?;
    let mut full = [0.; 8];
    let mut reactions = [0.; 6];
    let mut tau = [0.; 2];
    let mut y = vec![0.; tree.inertial_parameter_count() * 2];
    let foot = tree.link_id("foot")?;
    reset_allocation_count();
    set_counting(true);
    for sign in [1., -1.] {
        let x = [0.09 * sign, -0.05];
        let v = [0.3, -0.1];
        let a = [-0.6, 0.4];
        r.expand_position(&x, &mut full)?;
        tree.constraint_residual(&full, &mut reactions)?;
        tree.constraint_jacobian(&full, &mut [0.; 48])?;
        tree.constraint_bias(&full, &[0.; 8], &mut reactions)?;
        r.jacobian(&x, foot, &mut [0.; 12])?;
        r.mass_matrix(&x, &mut [0.; 4])?;
        r.inverse_dynamics_with_reactions(&x, &v, &a, &[], &mut tau, &mut reactions)?;
        r.forward_dynamics(&x, &v, &tau, &[], &mut [0.; 2])?;
        r.constrained_forward_dynamics(&x, &v, &[0.; 8], &[], &mut full, &mut reactions)?;
        r.inverse_dynamics_regressor(&x, &v, &a, &mut y)?;
    }
    set_counting(false);
    assert_eq!(allocation_count(), 0);
    Ok(())
}
