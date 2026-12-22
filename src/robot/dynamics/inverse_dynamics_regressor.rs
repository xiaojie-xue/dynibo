//! Analytical regressor for rigid-body inverse dynamics, without external loads.
use nalgebra::Vector3;

use crate::{BaseState, Error, JointType, Result, Wrench, spatial::transform::force_to_parent};

use super::super::{
    BaseKind, BaseMotion, Fixed, Floating, FloatingRobot, INERTIAL_PARAMETERS_PER_LINK, Model,
    Robot, StateCache, Workspace, generalized_count, topology::incoming_joint_index,
};
use super::{inverse_dynamics::propagate_motion, write_world_wrench};

impl Robot {
    /// Writes the rigid-body inverse dynamics regressor Y in column-major order.
    ///
    /// With no external loads, `Y * pi` equals [`Self::inverse_dynamics`], where
    /// `pi` is written by [`Self::inertial_parameters`]. Supply exactly
    /// `generalized_count() * inertial_parameter_count()` elements. Each link
    /// contributes ten consecutive columns, including zero-mass links and
    /// fixed-joint children. The fixed root's ten columns are zero.
    ///
    /// Changing inertias alone leaves Y unchanged. Changes in geometry, gravity,
    /// base orientation or joint state require recomputation. No heap allocation.
    ///
    /// # Errors
    /// Returns an error for invalid input, output length or non-finite results.
    pub fn inverse_dynamics_regressor(
        &mut self,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        output: &mut [f64],
    ) -> Result<()> {
        self.model.inverse_dynamics_regressor::<Fixed>(
            BaseMotion::stationary(&self.world_from_root),
            self.world_gravity,
            RegressorInput::Direct { q, qd },
            qdd,
            &mut self.workspace,
            output,
        )
    }
}

impl FloatingRobot {
    /// Writes Y such that `Y * pi` equals the unloaded [`Self::inverse_dynamics`].
    ///
    /// The column order matches [`Self::inertial_parameters`]. Each column has
    /// `generalized_count()` entries: world torque and force at the root origin,
    /// then joint forces. The root link contributes to the first six rows only.
    /// Supply exactly `generalized_count() * inertial_parameter_count()` elements.
    /// Uses the entire base state. No heap allocation.
    ///
    /// # Errors
    /// Returns an error for invalid input, output length or non-finite results.
    pub fn inverse_dynamics_regressor(
        &mut self,
        base: &BaseState,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        output: &mut [f64],
    ) -> Result<()> {
        self.model.inverse_dynamics_regressor::<Floating>(
            BaseMotion::from_state(base),
            self.world_gravity,
            RegressorInput::Direct { q, qd },
            qdd,
            &mut self.workspace,
            output,
        )
    }
}

pub(in crate::robot) enum RegressorInput<'a> {
    Direct { q: &'a [f64], qd: &'a [f64] },
    Cached(&'a StateCache),
}

/// Wrench coefficient of one standard parameter at this link's origin:
/// n = h × a + I α + ω × (I ω), f = m a + α × h + ω × (ω × h).
#[inline]
fn wrench_column(k: usize, omega: Vector3<f64>, alpha: Vector3<f64>, a: Vector3<f64>) -> Wrench {
    match k {
        0 => Wrench::new(Vector3::zeros(), a),
        1..=3 => {
            let h = Vector3::ith(k - 1, 1.0);
            Wrench::new(h.cross(&a), alpha.cross(&h) + omega.cross(&omega.cross(&h)))
        }
        _ => {
            // Ixx, Ixy, Ixz, Iyy, Iyz, Izz. An off-diagonal coefficient
            // affects BOTH symmetric entries. A diagonal is assigned only once.
            let (i, j) = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)][k - 4];
            let apply = |v: Vector3<f64>| {
                let mut product = Vector3::zeros();
                product[i] = v[j];
                product[j] = v[i];
                product
            };
            Wrench::new(apply(alpha) + omega.cross(&apply(omega)), Vector3::zeros())
        }
    }
}

impl Model {
    pub(in crate::robot) fn inverse_dynamics_regressor<B: BaseKind>(
        &self,
        base: BaseMotion<'_>,
        gravity: Vector3<f64>,
        input: RegressorInput<'_>,
        qdd: &[f64],
        work: &mut Workspace,
        output: &mut [f64],
    ) -> Result<()> {
        let rows = generalized_count::<B>(self);
        let cols = self.link_count() * INERTIAL_PARAMETERS_PER_LINK;
        let len = rows.checked_mul(cols).ok_or(Error::NumericalFailure {
            operation: "regressor dimensions",
        })?;
        self.validate_slice_length("inverse dynamics regressor output", output.len(), len)?;
        self.validate_slice("qdd", qdd)?;
        let (frames, qd) = match input {
            RegressorInput::Direct { q, qd } => {
                self.validate_slice("q", q)?;
                self.validate_slice("qd", qd)?;
                self.populate_parent_from_child(q, &mut work.frames)?;
                (work.frames.as_slice(), qd)
            }
            RegressorInput::Cached(cache) => {
                (cache.parent_from_child.as_slice(), cache.qd.as_slice())
            }
        };
        if rows == 0 {
            return Ok(());
        }
        output.fill(0.0);
        let inv = base.frame.rotation.inverse();
        let root = (
            inv * base.velocity.angular,
            inv * base.acceleration.angular,
            inv * (base.acceleration.linear - gravity),
        );

        // Tree order guarantees all parent accelerations are available when
        // constructing the block for a child, even across fixed connections.
        for (link, block) in output
            .chunks_exact_mut(rows * INERTIAL_PARAMETERS_PER_LINK)
            .enumerate()
        {
            let (omega, alpha, acceleration) = if link == 0 {
                if !B::IS_FLOATING {
                    continue;
                }
                root
            } else {
                let j = incoming_joint_index(link);
                let parent = self.parent_link_indices[j];
                let (w, b, a) = if parent == 0 {
                    root
                } else {
                    let p = incoming_joint_index(parent);
                    (
                        work.angular_velocities[p],
                        work.angular_accelerations[p],
                        work.origin_accelerations[p],
                    )
                };
                let motion = propagate_motion(
                    &self.joint_kinematics[j],
                    &frames[j],
                    w,
                    b,
                    a,
                    self.joint_value(qd, j),
                    self.joint_value(qdd, j),
                );
                work.angular_velocities[j] = motion.0;
                work.angular_accelerations[j] = motion.1;
                work.origin_accelerations[j] = motion.2;
                motion
            };

            // Only ancestors see this link's wrench. Project before changing
            // frames, and leave all unrelated branches exactly zero.
            for (k, col) in block.chunks_exact_mut(rows).enumerate() {
                let mut wrench = wrench_column(k, omega, alpha, acceleration);
                let mut cur = link;
                while cur != 0 {
                    let j = incoming_joint_index(cur);
                    if let Some(dof) = self.joint_dof_indices[j] {
                        let joint = &self.joint_kinematics[j];
                        let component = match joint.joint_type {
                            JointType::Revolute => wrench.torque,
                            JointType::Prismatic => wrench.force,
                            JointType::Fixed => unreachable!("fixed joint has no DOF"),
                        };
                        col[B::DOF + dof] = component.dot(joint.axis.as_ref());
                    }
                    cur = self.parent_link_indices[j];
                    if cur != 0 || B::IS_FLOATING {
                        wrench = force_to_parent(&frames[j], wrench);
                    }
                }
                if B::IS_FLOATING {
                    write_world_wrench(base.frame, wrench, col);
                }
            }
        }
        Self::validate_numerical_result("inverse dynamics regressor", output.iter())
    }
}
