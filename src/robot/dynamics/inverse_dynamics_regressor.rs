//! Analytical regressor for rigid-body inverse dynamics, without external loads.
use nalgebra::{Rotation3, Vector3};

use crate::{BaseState, Error, Frame, JointType, Result};

use super::super::{
    BaseKind, BaseMotion, Fixed, Floating, FloatingRobot, INERTIAL_PARAMETERS_PER_LINK, Model,
    Robot, StateCache, Workspace, generalized_count, topology::incoming_joint_index,
};
use super::inverse_dynamics::propagate_motion;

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

/// Coefficients of the local wrench about a link origin:
/// n = h × a + I α + ω × (I ω), f = m a + α × h + ω × (ω × h).
/// Only mass and first moments can produce force. The six inertia columns
/// remain pure moments under any sequence of frame changes.
struct WrenchBlock {
    torque: [Vector3<f64>; INERTIAL_PARAMETERS_PER_LINK],
    force: [Vector3<f64>; 4],
}

impl WrenchBlock {
    #[inline]
    fn new(omega: Vector3<f64>, alpha: Vector3<f64>, a: Vector3<f64>) -> Self {
        let mut torque = [Vector3::zeros(); INERTIAL_PARAMETERS_PER_LINK];
        let mut force = [Vector3::zeros(); 4];
        force[0] = a;
        for i in 0..3 {
            let h = Vector3::ith(i, 1.0);
            torque[i + 1] = h.cross(&a);
            force[i + 1] = alpha.cross(&h) + omega.cross(&omega.cross(&h));
        }
        // Ixx, Ixy, Ixz, Iyy, Iyz, Izz. Both symmetric entries of an
        // off-diagonal parameter contribute to I * v.
        let indices = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)];
        for (column, (i, j)) in torque[4..].iter_mut().zip(indices) {
            let apply = |v: Vector3<f64>| {
                let mut product = Vector3::zeros();
                product[i] = v[j];
                product[j] = v[i];
                product
            };
            *column = apply(alpha) + omega.cross(&apply(omega));
        }
        Self { torque, force }
    }

    #[inline]
    fn transform_to_parent(&mut self, frame: &Frame) {
        let rotation = frame.rotation.to_rotation_matrix();
        for n in &mut self.torque {
            *n = rotation * *n;
        }
        for (f, n) in self.force.iter_mut().zip(&mut self.torque) {
            *f = rotation * *f;
            *n += frame.translation.vector.cross(f);
        }
    }

    fn write_base(&self, rotation: &Rotation3<f64>, output: &mut [f64], rows: usize) {
        for (col, n) in output.chunks_exact_mut(rows).zip(&self.torque) {
            col[..3].copy_from_slice((rotation * n).as_slice());
        }
        for (col, f) in output.chunks_exact_mut(rows).zip(&self.force) {
            col[3..6].copy_from_slice((rotation * f).as_slice());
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
        let base_rotation = base.frame.rotation.to_rotation_matrix();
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
                // Reuse the path buffer as one flag per joint. Rigid mounts
                // above the first DOF still pass motion down to their children,
                // but have no generalized force row to receive their wrench.
                if !B::IS_FLOATING {
                    let active = self.joint_dof_indices[j].is_some()
                        || (parent != 0 && work.ancestor_path[incoming_joint_index(parent)] != 0);
                    work.ancestor_path[j] = usize::from(active);
                    if !active {
                        continue;
                    }
                }
                motion
            };

            // Walk the ancestor path once per link. Project about each joint
            // origin before transporting the whole block to its parent.
            let mut wrench = WrenchBlock::new(omega, alpha, acceleration);
            let mut cur = link;
            while cur != 0 {
                let j = incoming_joint_index(cur);
                if let Some(dof) = self.joint_dof_indices[j] {
                    let joint = &self.joint_kinematics[j];
                    let components: &[Vector3<f64>] = match joint.joint_type {
                        JointType::Revolute => &wrench.torque,
                        JointType::Prismatic => &wrench.force,
                        JointType::Fixed => unreachable!("fixed joint has no DOF"),
                    };
                    for (col, component) in block.chunks_exact_mut(rows).zip(components) {
                        col[B::DOF + dof] = component.dot(joint.axis.as_ref());
                    }
                }
                cur = self.parent_link_indices[j];
                if !B::IS_FLOATING
                    && (cur == 0 || work.ancestor_path[incoming_joint_index(cur)] == 0)
                {
                    break;
                }
                wrench.transform_to_parent(&frames[j]);
            }
            if B::IS_FLOATING {
                wrench.write_base(&base_rotation, block, rows);
            }
        }
        Self::validate_numerical_result("inverse dynamics regressor", output.iter())
    }
}
