//! Modify geometry and mass without reloading a URDF. Check Y * pi against RNEA.
use dynibo::{
    RobotModel,
    nalgebra::{DMatrix, DVector},
};

fn main() -> dynibo::Result<()> {
    let model = RobotModel::from_urdf_str(include_str!("../data/franka/franka_fer.urdf"))?;
    let mount = model.joint_id("fer_joint8")?; // Fixed joint, no q index.
    let flange = model.joint_info(mount)?.child;
    let link = model.link_id("fer_link7")?;
    let nominal = model.parameters();
    let mut candidate = nominal.clone();
    let mut robot = model.robot();
    robot.update_parameters(&nominal)?; // Detach once from the shared model.

    let q = [0.0, -0.3, 0.0, -1.8, 0.0, 1.5, 0.7];
    let qd = [0.10, -0.20, 0.15, 0.05, -0.10, 0.20, -0.05];
    let qdd = [0.20, 0.10, -0.10, 0.05, 0.10, -0.05, 0.15];
    let mut pi = DVector::zeros(model.inertial_parameter_count());
    let mut y = DMatrix::zeros(robot.generalized_count(), pi.len());
    let mut tau = DVector::zeros(robot.generalized_count());
    let mut predicted = tau.clone();
    for (shift, added_mass) in [(0.0, 0.0), (0.001, 0.05)] {
        candidate.copy_from(&nominal)?;
        let mut origin = candidate.joint_origin(mount)?;
        origin.translation.vector.x += shift;
        candidate.set_joint_origin(mount, origin)?;
        let mut inertia = candidate.link_inertial(link)?;
        inertia.mass += added_mass;
        candidate.set_link_inertial(link, inertia)?;
        robot.try_update_parameters_in_place(&candidate)?;

        robot.inertial_parameters(pi.as_mut_slice())?;
        let mut state = robot.state(&q, &qd)?;
        let pose = state.forward_kinematics(flange)?;
        state.inverse_dynamics_regressor(&qdd, y.as_mut_slice())?;
        state.inverse_dynamics(&qdd, &[], tau.as_mut_slice())?;
        predicted.gemv(1.0, &y, &pi, 0.0);
        predicted -= &tau;
        let error = predicted.amax();
        assert!(error < 1e-10);
        println!(
            "flange {:?}, Y {} x {}, maximum force error {error:.3e}",
            pose.translation.vector.as_slice(),
            y.nrows(),
            y.ncols()
        );
    }
    Ok(())
}
