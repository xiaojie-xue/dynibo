//! Candidate parameters are independent of the Arc that owns a model snapshot.
use std::sync::Arc;

use nalgebra::{Matrix3, Vector3};

use crate::{
    Error, Frame, JointType, Result,
    model::{JointKinematics, LinkDynamics},
};

use super::{FloatingRobot, JointId, LinkId, Model, Robot, topology::child_link_index};

/// Width of a link block in the standard inertial parameter vector and regressor.
pub const INERTIAL_PARAMETERS_PER_LINK: usize = 10;

/// A joint in the model tree, including fixed connections.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointInfo<'a> {
    /// URDF joint name.
    pub name: &'a str,
    /// Motion type. Continuous joints are revolute with unbounded position.
    pub joint_type: JointType,
    /// Parent link.
    pub parent: LinkId,
    /// Child link.
    pub child: LinkId,
    /// Index in the joint coordinate vector, absent for fixed joints.
    pub dof_index: Option<usize>,
    /// Parent-from-joint transform before applying the joint motion.
    pub origin: Frame,
    /// Normalized motion axis in joint coordinates, absent for fixed joints.
    pub axis: Option<Vector3<f64>>,
}

/// Physical input for a single link, expressed in link axes.
///
/// The tensor here is about the **center of mass**. The standard parameters
/// exported by [`crate::RobotModel::inertial_parameters`] use the link origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkInertial {
    /// Mass in kg.
    pub mass: f64,
    /// Center of mass relative to the link origin, in metres.
    pub center_of_mass: Vector3<f64>,
    /// Symmetric rotational inertia about the center of mass in kg m².
    pub inertia_at_com: Matrix3<f64>,
}

/// Owned, editable geometry and inertias for one loaded topology.
///
/// Construct with [`crate::RobotModel::parameters`]. Cloning copies the numeric
/// arrays. Use [`Self::copy_from`] to restore a candidate without allocating.
/// Setters take absolute values and leave the selected entry intact on error.
/// Changes take effect only after [`Robot::update_parameters`] or its floating
/// counterpart. Joint types, limits, names, topology and DOF order stay fixed.
#[derive(Clone, Debug)]
pub struct ModelParameters {
    model_id: u64,
    joints: Box<[JointKinematics]>,
    links: Box<[LinkDynamics]>,
}

fn axis(joint: &JointKinematics) -> Option<Vector3<f64>> {
    (joint.joint_type != JointType::Fixed).then_some(*joint.axis.as_ref())
}

impl Model {
    pub(super) fn joint_info(&self, id: JointId) -> Result<JointInfo<'_>> {
        if id.model_id != self.model_id || id.index >= self.model_joint_count() {
            return Err(Error::InvalidJointId);
        }
        let joint = &self.joint_kinematics[id.index];
        Ok(JointInfo {
            name: self.joints[id.index].name(),
            joint_type: joint.joint_type,
            parent: LinkId::new(self.model_id, self.parent_link_indices[id.index]),
            child: LinkId::new(self.model_id, child_link_index(id.index)),
            dof_index: self.joint_dof_indices[id.index],
            origin: joint.origin,
            axis: axis(joint),
        })
    }

    pub(super) fn parameters(&self) -> ModelParameters {
        ModelParameters {
            model_id: self.model_id,
            joints: self.joint_kinematics.clone(),
            links: self.link_dynamics.clone(),
        }
    }

    pub(super) fn inertial_parameters(&self, output: &mut [f64]) -> Result<()> {
        write_inertial_parameters(&self.link_dynamics, output)
    }
}

fn write_inertial_parameters(links: &[LinkDynamics], output: &mut [f64]) -> Result<()> {
    let expected = links.len() * INERTIAL_PARAMETERS_PER_LINK;
    if output.len() != expected {
        return Err(Error::WrongSliceLength {
            slice: "inertial parameters",
            expected,
            actual: output.len(),
        });
    }
    for (link, block) in links
        .iter()
        .zip(output.chunks_exact_mut(INERTIAL_PARAMETERS_PER_LINK))
    {
        let inertia = &link.spatial_inertia;
        let h = inertia.first_moment;
        let i = &inertia.origin_inertia;
        block.copy_from_slice(&[
            inertia.mass,
            h.x,
            h.y,
            h.z,
            i[(0, 0)],
            i[(0, 1)],
            i[(0, 2)],
            i[(1, 1)],
            i[(1, 2)],
            i[(2, 2)],
        ]);
    }
    Ok(())
}

impl ModelParameters {
    /// Number of standard inertial parameters, including the root link.
    pub fn inertial_parameter_count(&self) -> usize {
        self.links.len() * INERTIAL_PARAMETERS_PER_LINK
    }

    /// Exports this candidate's standard parameters without updating any robot.
    ///
    /// The layout matches [`crate::RobotModel::inertial_parameters`]. If only
    /// inertias change, reuse the regressor computed for the same motion and
    /// geometry. A geometry edit requires a new regressor.
    ///
    /// # Errors
    ///
    /// Returns [`Error::WrongSliceLength`] unless the buffer has exactly
    /// [`Self::inertial_parameter_count`] elements.
    pub fn inertial_parameters(&self, output: &mut [f64]) -> Result<()> {
        write_inertial_parameters(&self.links, output)
    }

    /// Copies a complete candidate from the same model scope without allocating.
    ///
    /// # Errors
    ///
    /// Returns [`Error::ParameterModelMismatch`] for independently loaded models.
    pub fn copy_from(&mut self, source: &Self) -> Result<()> {
        if self.model_id != source.model_id {
            return Err(Error::ParameterModelMismatch);
        }
        self.joints.copy_from_slice(&source.joints);
        self.links.copy_from_slice(&source.links);
        Ok(())
    }

    fn joint_index(&self, id: JointId) -> Result<usize> {
        if id.model_id != self.model_id || id.index >= self.joints.len() {
            return Err(Error::InvalidJointId);
        }
        Ok(id.index)
    }

    fn link_index(&self, id: LinkId) -> Result<usize> {
        if id.model_id != self.model_id || id.index >= self.links.len() {
            return Err(Error::InvalidLinkId);
        }
        Ok(id.index)
    }

    /// Returns the parent-from-joint transform, including for fixed joints.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidJointId`] for a joint from another model load.
    pub fn joint_origin(&self, id: JointId) -> Result<Frame> {
        Ok(self.joints[self.joint_index(id)?].origin)
    }

    /// Replaces the zero-position transform. Requires finite translation and a unit quaternion.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidJointId`] for a foreign joint or [`Error::InvalidModel`]
    /// for non-finite data or a squared quaternion norm differing from one by
    /// more than `1e-12`. Accepted norm drift above `4 * f64::EPSILON` is corrected.
    pub fn set_joint_origin(&mut self, id: JointId, mut origin: Frame) -> Result<()> {
        let index = self.joint_index(id)?;
        let norm_sq = origin.rotation.coords.norm_squared();
        if !origin.translation.vector.iter().all(|x| x.is_finite())
            || !norm_sq.is_finite()
            || (norm_sq - 1.0).abs() > 1e-12
        {
            return Err(Error::InvalidModel(
                "joint origin requires a finite translation and a unit rotation".into(),
            ));
        }
        // Avoid compounding accepted norm drift down a chain, while preserving
        // ordinary input rotations bit for bit through parameter round trips.
        if (norm_sq - 1.0).abs() > 4.0 * f64::EPSILON {
            origin.rotation.renormalize();
        }
        self.joints[index].origin = origin;
        Ok(())
    }

    /// Returns the normalized axis in joint coordinates, or None for a fixed joint.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidJointId`] for a joint from another model load.
    pub fn joint_axis(&self, id: JointId) -> Result<Option<Vector3<f64>>> {
        Ok(axis(&self.joints[self.joint_index(id)?]))
    }

    /// Sets a moving joint's axis, normalizing it using the URDF loader's norm threshold.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidJointId`] for a foreign joint or [`Error::InvalidModel`]
    /// for a fixed joint, non-finite components or a norm at most `1e-12`.
    pub fn set_joint_axis(&mut self, id: JointId, value: Vector3<f64>) -> Result<()> {
        let index = self.joint_index(id)?;
        let joint = &mut self.joints[index];
        if joint.joint_type == JointType::Fixed {
            return Err(Error::InvalidModel(
                "fixed joints have no motion axis".into(),
            ));
        }
        joint.axis = JointKinematics::normalize_axis(value).ok_or_else(|| {
            Error::InvalidModel("joint axis must be finite with norm above 1e-12".into())
        })?;
        Ok(())
    }

    /// Reads this candidate's mass, center of mass and inertia about that center.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLinkId`] for a link from another model load.
    pub fn link_inertial(&self, id: LinkId) -> Result<LinkInertial> {
        let d = &self.links[self.link_index(id)?];
        Ok(LinkInertial {
            mass: d.mass,
            center_of_mass: d.center_of_mass,
            inertia_at_com: d.inertia,
        })
    }

    /// Replaces a link's inertial properties together, recomputing its spatial inertia.
    ///
    /// Requires finite data, nonnegative mass, a symmetric positive semidefinite
    /// tensor and finite derived quantities. Floating roots need positive mass at
    /// commit. As for URDF loading, triangle inequalities are not imposed.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLinkId`] for a foreign link or [`Error::InvalidModel`]
    /// if validation fails. The previous entry remains intact.
    pub fn set_link_inertial(&mut self, id: LinkId, value: LinkInertial) -> Result<()> {
        let index = self.link_index(id)?;
        let mut inertia = value.inertia_at_com;
        LinkDynamics::scaled_inertia(format_args!("index {index}"), inertia)?;
        // Average only round-off asymmetry, without a scale round trip that
        // would discard small entries of a high-dynamic-range tensor.
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            let v = inertia[(i, j)].midpoint(inertia[(j, i)]);
            inertia[(i, j)] = v;
            inertia[(j, i)] = v;
        }
        self.links[index] = LinkDynamics::new(
            format_args!("index {index}"),
            value.mass,
            value.center_of_mass,
            inertia,
        )?;
        Ok(())
    }

    fn commit(&self, target: &mut Arc<Model>, floating: bool, in_place: bool) -> Result<()> {
        // All fallible checks precede detachment and writes. The private
        // candidate fields ensure the original topology and validated values.
        if self.model_id != target.model_id
            || self.joints.len() != target.model_joint_count()
            || self.links.len() != target.link_count()
        {
            return Err(Error::ParameterModelMismatch);
        }
        if floating && self.links[0].mass <= 0.0 {
            return Err(Error::InvalidModel(
                "floating-base root must have positive mass".into(),
            ));
        }
        let model = if in_place {
            Arc::get_mut(target).ok_or(Error::SharedModel)?
        } else {
            Arc::make_mut(target)
        };
        // Keep the compact computation arrays and metadata queries in sync.
        model.joint_kinematics.copy_from_slice(&self.joints);
        model.link_dynamics.copy_from_slice(&self.links);
        for (joint, &k) in model.joints.iter_mut().zip(self.joints.iter()) {
            joint.set_kinematics(k);
        }
        for (link, &d) in model.links.iter_mut().zip(self.links.iter()) {
            link.set_dynamics(d);
        }
        Ok(())
    }
}

macro_rules! parameter_updates {
    ($robot:ty, $floating:expr) => {
        impl $robot {
            /// Applies validated parameters from this model's topology in O(link count).
            ///
            /// If shared, copies the model once, leaving older model handles and forks
            /// unchanged. Link and joint IDs, load buffers, base settings and workspace
            /// remain valid. Call outside an allocation-sensitive loop to detach first.
            ///
            /// # Errors
            ///
            /// Returns [`Error::ParameterModelMismatch`] for a different model load or
            /// [`Error::InvalidModel`] for a nonpositive floating root mass.
            pub fn update_parameters(&mut self, parameters: &ModelParameters) -> Result<()> {
                parameters.commit(&mut self.model, $floating, false)
            }

            /// Applies parameters without copying the model or allocating on success.
            ///
            /// # Errors
            ///
            /// Returns the errors of [`Self::update_parameters`] or [`Error::SharedModel`]
            /// if a fork or model handle still shares this snapshot. On error the
            /// model is unchanged.
            pub fn try_update_parameters_in_place(
                &mut self,
                parameters: &ModelParameters,
            ) -> Result<()> {
                parameters.commit(&mut self.model, $floating, true)
            }
        }
    };
}
parameter_updates!(Robot, false);
parameter_updates!(FloatingRobot, true);
