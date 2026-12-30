//! Internal loop equations in root axes. Rigid motion of the whole tree cancels.
mod dynamics;
mod linear;
mod reduction;
pub use reduction::{ClosureOptions, ReducedRobot};

use super::{FloatingRobot, Model, Robot, Workspace};
use crate::{ConstraintKind, Frame, JointType, Result, model::Anchor};
use nalgebra::Vector3;

impl Model {
    // One tree traversal shared by all endpoint pairs. Root has no frame slot.
    fn closure_frames(&self, q: &[f64], ws: &mut Workspace) -> Result<()> {
        self.validate_slice("q", q)?;
        for (j, joint) in self.joint_kinematics.iter().enumerate() {
            let local = joint.frame(self.joint_value(q, j));
            let parent = self.parent_link_indices[j];
            ws.frames[j] = if parent == 0 {
                local
            } else {
                ws.frames[parent - 1] * local
            };
        }
        Ok(())
    }

    fn point(anchor: Anchor, frames: &[Frame]) -> Vector3<f64> {
        if anchor.link == 0 {
            return anchor.offset;
        }
        let f = frames[anchor.link - 1];
        f.translation.vector + f.rotation * anchor.offset
    }

    fn residual(&self, q: &[f64], ws: &mut Workspace, out: &mut [f64]) -> Result<f64> {
        self.validate_slice_length("constraint residual", out.len(), self.constraint_dimension)?;
        self.closure_frames(q, ws)?;
        let mut row = 0;
        let mut worst = 0.0_f64;
        for c in &self.constraints {
            let d = Self::point(c.a, &ws.frames) - Self::point(c.b, &ws.frames);
            let error = match c.kind {
                ConstraintKind::Spherical => {
                    out[row..row + 3].copy_from_slice(d.as_slice());
                    d.norm()
                }
                ConstraintKind::Distance(l) => {
                    out[row] = 0.5 * (d.norm_squared() - l * l);
                    (d.norm() - l).abs()
                }
            };
            worst = worst.max(error);
            row += c.kind.dimension();
        }
        Self::validate_numerical_result("constraint residual", out.iter().chain([&worst]))?;
        Ok(worst)
    }

    fn closure_jacobian(&self, q: &[f64], ws: &mut Workspace, out: &mut [f64]) -> Result<()> {
        let m = self.constraint_dimension;
        self.validate_slice_length("constraint Jacobian", out.len(), m * self.joint_count())?;
        self.closure_frames(q, ws)?;
        self.closure_jacobian_from_frames(ws, out)
    }

    fn closure_jacobian_from_frames(&self, ws: &Workspace, out: &mut [f64]) -> Result<()> {
        let m = self.constraint_dimension;
        out.fill(0.);
        let mut row = 0;
        for c in &self.constraints {
            let a = Self::point(c.a, &ws.frames);
            let b = Self::point(c.b, &ws.frames);
            for (mut link, p, sign) in [(c.a.link, a, 1.), (c.b.link, b, -1.)] {
                while link != 0 {
                    let j = link - 1;
                    link = self.parent_link_indices[j];
                    let Some(col) = self.joint_dof_indices[j] else {
                        continue;
                    };
                    let frame = ws.frames[j];
                    let joint = self.joint_kinematics[j];
                    let axis = frame.rotation * joint.axis.as_ref();
                    let dp = match joint.joint_type {
                        JointType::Revolute => axis.cross(&(p - frame.translation.vector)),
                        JointType::Prismatic => axis,
                        JointType::Fixed => unreachable!(),
                    } * sign;
                    let start = col * m + row;
                    match c.kind {
                        ConstraintKind::Spherical => {
                            for k in 0..3 {
                                out[start + k] += dp[k]
                            }
                        }
                        ConstraintKind::Distance(_) => out[start] += (a - b).dot(&dp),
                    }
                }
            }
            row += c.kind.dimension();
        }
        Self::validate_numerical_result("constraint Jacobian", out.iter())
    }

    fn point_motion(
        &self,
        q: &[f64],
        v: &[f64],
        ws: &mut Workspace,
        p: Anchor,
    ) -> [Vector3<f64>; 3] {
        let n = self.prepare_ancestor_path(p.link, &mut ws.ancestor_path);
        let (frame, vel, acc) =
            self.motion_for_joints(q, v, &ws.step, ws.ancestor_path[..n].iter().rev().copied());
        let r = frame.rotation * p.offset;
        let spin = vel.angular.cross(&r);
        [
            frame.translation.vector + r,
            vel.linear + spin,
            acc.linear + acc.angular.cross(&r) + vel.angular.cross(&spin),
        ]
    }

    fn closure_bias(
        &self,
        q: &[f64],
        v: &[f64],
        ws: &mut Workspace,
        out: &mut [f64],
    ) -> Result<()> {
        self.validate_slice("q", q)?;
        self.validate_slice("qd", v)?;
        self.validate_slice_length("constraint bias", out.len(), self.constraint_dimension)?;
        ws.step.fill(0.);
        let mut row = 0;
        for c in &self.constraints {
            let [pa, va, aa] = self.point_motion(q, v, ws, c.a);
            let [pb, vb, ab] = self.point_motion(q, v, ws, c.b);
            match c.kind {
                ConstraintKind::Spherical => {
                    out[row..row + 3].copy_from_slice((aa - ab).as_slice())
                }
                ConstraintKind::Distance(_) => {
                    out[row] = (va - vb).norm_squared() + (pa - pb).dot(&(aa - ab))
                }
            }
            row += c.kind.dimension();
        }
        Self::validate_numerical_result("constraint bias", out.iter())
    }
}

macro_rules! constraint_api {
    ($robot:ty) => {
        impl $robot {
            /// Writes closure residuals in root axes. Distance rows use (d²−L²)/2.
            pub fn constraint_residual(&mut self, q: &[f64], out: &mut [f64]) -> Result<()> {
                self.model.residual(q, &mut self.workspace, out).map(|_| ())
            }
            /// Column-major constraint_dimension × joint_count matrix in root axes.
            /// Floating-base columns are identically zero and omitted.
            pub fn constraint_jacobian(&mut self, q: &[f64], out: &mut [f64]) -> Result<()> {
                self.model.closure_jacobian(q, &mut self.workspace, out)
            }
            /// Writes H-dot times joint velocity for the acceleration closure H qdd + bias = 0.
            pub fn constraint_bias(
                &mut self,
                q: &[f64],
                qd: &[f64],
                out: &mut [f64],
            ) -> Result<()> {
                self.model.closure_bias(q, qd, &mut self.workspace, out)
            }
            /// Creates an independent solver with coordinates ordered by the supplied names.
            /// The original tree methods retain their full-coordinate, unconstrained meaning.
            pub fn reduced_model(&self, independent_joints: &[&str]) -> Result<ReducedRobot<Self>> {
                ReducedRobot::new(
                    self.fork(),
                    &self.model,
                    independent_joints,
                    self.generalized_count(),
                )
            }
        }
    };
}
constraint_api!(Robot);
constraint_api!(FloatingRobot);
