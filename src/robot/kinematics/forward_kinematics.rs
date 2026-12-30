use nalgebra::Vector3;

use crate::{BaseState, Frame, JointType, Result, Twist};

use super::super::topology::{child_link_index, incoming_joint_index};
use super::super::{FloatingRobot, LinkId, Model, Robot, Workspace};

impl Robot {
    /// Writes all world link poses, including the root, in [`Robot::link_id_at`] order.
    ///
    /// `output` must contain exactly [`Robot::link_count`] poses. The traversal is
    /// linear in the number of model links and allocates no memory.
    pub fn forward_kinematics_all(&mut self, q: &[f64], output: &mut [Frame]) -> Result<()> {
        self.model
            .forward_kinematics_all(&self.world_from_root, q, &mut self.workspace, output)
    }

    /// Computes the world frame of a target link.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_kinematics(&mut self, q: &[f64], target: LinkId) -> Result<Frame> {
        self.model
            .forward_kinematics(&self.world_from_root, q, target, &mut self.workspace)
    }

    /// Computes the world-expressed spatial velocity of a target-link point.
    ///
    /// `tool` selects a point rigidly attached to the target link.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_velocity_kinematics(
        &mut self,
        q: &[f64],
        qd: &[f64],
        target: LinkId,
        tool: &Frame,
    ) -> Result<Twist> {
        self.model.forward_velocity_kinematics(
            &self.world_from_root,
            Twist::zeros(),
            q,
            qd,
            target,
            tool,
            &mut self.workspace,
        )
    }

    /// Computes the world-expressed spatial acceleration of a target-link origin.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_acceleration_kinematics(
        &mut self,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        target: LinkId,
    ) -> Result<Twist> {
        self.model.forward_acceleration_kinematics(
            &self.world_from_root,
            Twist::zeros(),
            Twist::zeros(),
            q,
            qd,
            qdd,
            target,
            &mut self.workspace,
        )
    }
}

impl FloatingRobot {
    /// Writes every world link pose, including the root, in link enumeration order.
    ///
    /// `output` must contain exactly [`FloatingRobot::link_count`] poses. Only the
    /// pose component of `base` is used; no memory is allocated.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid output length, or a non-finite numerical result.
    pub fn forward_kinematics_all(
        &mut self,
        base: &BaseState,
        q: &[f64],
        output: &mut [Frame],
    ) -> Result<()> {
        self.model
            .forward_kinematics_all(base.frame(), q, &mut self.workspace, output)
    }

    /// Computes the world frame of a target link using `base.frame()`.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_kinematics(
        &mut self,
        base: &BaseState,
        q: &[f64],
        target: LinkId,
    ) -> Result<Frame> {
        self.model
            .forward_kinematics(base.frame(), q, target, &mut self.workspace)
    }

    /// Computes the world-expressed classical velocity of a target-link point.
    ///
    /// `tool` selects a point rigidly attached to the target link. Uses
    /// `base.frame()` and `base.velocity()`.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_velocity_kinematics(
        &mut self,
        base: &BaseState,
        q: &[f64],
        qd: &[f64],
        target: LinkId,
        tool: &Frame,
    ) -> Result<Twist> {
        self.model.forward_velocity_kinematics(
            base.frame(),
            base.velocity(),
            q,
            qd,
            target,
            tool,
            &mut self.workspace,
        )
    }

    /// Computes the world-expressed classical acceleration of a target-link origin.
    ///
    /// Uses `base.frame()`, `base.velocity()`, and `base.acceleration()`.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    pub fn forward_acceleration_kinematics(
        &mut self,
        base: &BaseState,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        target: LinkId,
    ) -> Result<Twist> {
        self.model.forward_acceleration_kinematics(
            base.frame(),
            base.velocity(),
            base.acceleration(),
            q,
            qd,
            qdd,
            target,
            &mut self.workspace,
        )
    }
}

impl Model {
    fn forward_kinematics_all(
        &self,
        base: &Frame,
        q: &[f64],
        workspace: &mut Workspace,
        output: &mut [Frame],
    ) -> Result<()> {
        self.validate_slice("q", q)?;
        self.validate_slice_length("all link poses output", output.len(), self.link_count())?;
        let root_from_link = &mut workspace.frames;
        output[0] = *base;
        // Keep intermediates root-local, as in single-target FK. Adding the
        // world translation only once avoids accumulating rounding at large
        // world offsets and preserves the scratch coordinate convention.
        for joint_index in 0..self.model_joint_count() {
            let parent_link_index = self.parent_link_indices[joint_index];
            let parent_frame = if parent_link_index == 0 {
                Frame::identity()
            } else {
                root_from_link[incoming_joint_index(parent_link_index)]
            };
            let local = parent_frame
                * self.joint_kinematics[joint_index].frame(self.joint_value(q, joint_index));
            root_from_link[joint_index] = local;
            output[child_link_index(joint_index)] = *base * local;
        }
        Self::validate_numerical_result(
            "forward kinematics",
            output.iter().flat_map(|frame| {
                frame
                    .translation
                    .vector
                    .iter()
                    .chain(frame.rotation.coords.iter())
            }),
        )
    }

    /// Computes a target link frame using runtime-sized input and workspace.
    ///
    /// For the joints on the root-to-target path, the returned world pose is
    ///
    /// $$
    /// {}^W T_{\mathrm{target}}(q) = {}^W T_{\mathrm{base}}
    /// \prod_{i \in \mathrm{path}} {}^{i-1}T_i(q_i).
    /// $$
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input, an invalid link ID, or a non-finite numerical result.
    fn forward_kinematics(
        &self,
        base_frame: &Frame,
        q: &[f64],
        target: LinkId,
        workspace: &mut Workspace,
    ) -> Result<Frame> {
        self.validate_slice("q", q)?;
        let target_index = self.validate_link_id(target)?;
        let depth = self.prepare_ancestor_path(target_index, &mut workspace.ancestor_path);
        let result = *base_frame * self.target_frame_kernel(q, &workspace.ancestor_path[..depth]);
        Self::validate_numerical_result(
            "forward kinematics",
            result
                .translation
                .vector
                .iter()
                .chain(result.rotation.coords.iter()),
        )?;
        Ok(result)
    }

    /// Computes runtime-sized spatial velocity at a point on a target link.
    ///
    /// The supplied base state provides root motion; `tool` selects a point
    /// rigidly attached to the target link. The returned angular-first twist is
    /// expressed in the world frame at that selected point.
    ///
    /// $$
    /// V_{\mathrm{tool}} = J_{\mathrm{tool}}(q) \nu.
    /// $$
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input lengths or link ID.
    #[allow(clippy::too_many_arguments)]
    fn forward_velocity_kinematics(
        &self,
        base_frame: &Frame,
        base_velocity: Twist,
        q: &[f64],
        qd: &[f64],
        target: LinkId,
        tool: &Frame,
        workspace: &mut Workspace,
    ) -> Result<Twist> {
        self.validate_slice("q", q)?;
        self.validate_slice("qd", qd)?;
        if !tool
            .translation
            .vector
            .iter()
            .chain(tool.rotation.coords.iter())
            .all(|v| v.is_finite())
        {
            return Err(crate::Error::NonFiniteInput {
                input: "tool frame",
            });
        }
        let target_index = self.validate_link_id(target)?;
        let result = self.forward_velocity_for_base(
            q,
            qd,
            target_index,
            tool,
            base_frame,
            base_velocity,
            &mut workspace.ancestor_path,
        );
        Self::validate_numerical_result(
            "forward velocity kinematics",
            result.angular.iter().chain(result.linear.iter()),
        )?;
        Ok(result)
    }

    /// Computes world-expressed spatial acceleration of a target link origin.
    ///
    /// The returned angular-first acceleration is
    ///
    /// $$
    /// A_{\mathrm{target}} = J(q) \dot\nu + \dot J(q, \nu) \nu.
    /// $$
    ///
    /// # Errors
    ///
    /// Returns an error for invalid input lengths or link ID.
    #[allow(clippy::too_many_arguments)]
    fn forward_acceleration_kinematics(
        &self,
        base_frame: &Frame,
        base_velocity: Twist,
        base_acceleration: Twist,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        target: LinkId,
        workspace: &mut Workspace,
    ) -> Result<Twist> {
        self.validate_slice("q", q)?;
        self.validate_slice("qd", qd)?;
        self.validate_slice("qdd", qdd)?;
        let target_index = self.validate_link_id(target)?;
        let depth = self.prepare_ancestor_path(target_index, &mut workspace.ancestor_path);
        let (local_target, relative_velocity, relative_acceleration) = self.motion_for_joints(
            q,
            qd,
            qdd,
            workspace.ancestor_path[..depth].iter().rev().copied(),
        );
        let rotation = base_frame.rotation;
        let offset = rotation * local_target.translation.vector;
        let relative_angular = rotation * relative_velocity.angular;
        let relative_linear = rotation * relative_velocity.linear;
        let result = Twist::new(
            base_acceleration.angular
                + base_velocity.angular.cross(&relative_angular)
                + rotation * relative_acceleration.angular,
            base_acceleration.linear
                + base_acceleration.angular.cross(&offset)
                + base_velocity
                    .angular
                    .cross(&base_velocity.angular.cross(&offset))
                + 2.0 * base_velocity.angular.cross(&relative_linear)
                + rotation * relative_acceleration.linear,
        );
        Self::validate_numerical_result(
            "forward acceleration kinematics",
            result.angular.iter().chain(result.linear.iter()),
        )?;
        Ok(result)
    }

    fn target_frame_kernel(&self, q: &[f64], path: &[usize]) -> Frame {
        let mut frame = Frame::identity();
        for &joint_index in path.iter().rev() {
            frame *= self.joint_kinematics[joint_index].frame(self.joint_value(q, joint_index));
        }
        frame
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn forward_velocity_for_base(
        &self,
        q: &[f64],
        qd: &[f64],
        target_index: usize,
        tool: &Frame,
        base_frame: &Frame,
        base_velocity: Twist,
        path: &mut [usize],
    ) -> Twist {
        let depth = self.prepare_ancestor_path(target_index, path);
        let (local_target, local_velocity) =
            self.velocity_for_joints(q, qd, path[..depth].iter().rev().copied(), tool);
        let offset = base_frame.rotation
            * (local_target.translation.vector + local_target.rotation * tool.translation.vector);
        let relative_angular = base_frame.rotation * local_velocity.angular;
        let relative_linear = base_frame.rotation * local_velocity.linear;
        Twist::new(
            base_velocity.angular + relative_angular,
            base_velocity.linear + base_velocity.angular.cross(&offset) + relative_linear,
        )
    }

    #[inline]
    fn velocity_for_joints(
        &self,
        q: &[f64],
        qd: &[f64],
        joint_indices: impl Iterator<Item = usize>,
        tool: &Frame,
    ) -> (Frame, Twist) {
        let mut frame = Frame::identity();
        let mut angular = Vector3::zeros();
        let mut linear = Vector3::zeros();
        for joint_index in joint_indices {
            let parent_position = frame.translation.vector;
            let joint = self.joint_kinematics[joint_index];
            frame *= joint.frame(self.joint_value(q, joint_index));
            linear += angular.cross(&(frame.translation.vector - parent_position));
            let axis = frame.rotation * joint.axis.as_ref();
            let velocity = self.joint_value(qd, joint_index);
            match joint.joint_type {
                JointType::Revolute => angular += axis * velocity,
                JointType::Prismatic => linear += axis * velocity,
                JointType::Fixed => {}
            }
        }
        linear += angular.cross(&(frame.rotation * tool.translation.vector));
        (frame, Twist::new(angular, linear))
    }

    #[inline]
    pub(in crate::robot) fn motion_for_joints(
        &self,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        joint_indices: impl Iterator<Item = usize>,
    ) -> (Frame, Twist, Twist) {
        let mut frame = Frame::identity();
        let mut omega = Vector3::zeros();
        let mut velocity = Vector3::zeros();
        let mut alpha = Vector3::zeros();
        let mut acceleration = Vector3::zeros();
        for joint_index in joint_indices {
            let parent_position = frame.translation.vector;
            let joint = self.joint_kinematics[joint_index];
            frame *= joint.frame(self.joint_value(q, joint_index));
            let offset = frame.translation.vector - parent_position;
            let mut child_omega = omega;
            let mut child_velocity = velocity + omega.cross(&offset);
            let mut child_alpha = alpha;
            let mut child_acceleration =
                acceleration + alpha.cross(&offset) + omega.cross(&omega.cross(&offset));
            let axis = frame.rotation * joint.axis.as_ref();
            let joint_velocity = self.joint_value(qd, joint_index);
            let acceleration_value = self.joint_value(qdd, joint_index);
            match joint.joint_type {
                JointType::Revolute => {
                    child_alpha += axis * acceleration_value + omega.cross(&axis) * joint_velocity;
                    child_omega += axis * joint_velocity;
                }
                JointType::Prismatic => {
                    child_velocity += axis * joint_velocity;
                    child_acceleration +=
                        axis * acceleration_value + 2.0 * joint_velocity * omega.cross(&axis);
                }
                JointType::Fixed => {}
            }
            omega = child_omega;
            velocity = child_velocity;
            alpha = child_alpha;
            acceleration = child_acceleration;
        }
        (
            frame,
            Twist::new(omega, velocity),
            Twist::new(alpha, acceleration),
        )
    }
}
