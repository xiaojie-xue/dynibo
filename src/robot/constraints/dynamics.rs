//! Project tree kernels onto independent coordinates, or solve the full
//! acceleration/reaction system without assuming invertible tree inertia.
use super::{
    FloatingRobot, Model, ReducedRobot, Robot,
    linear::LinearSystem,
    reduction::{Reduction, input, length},
};
use crate::{BaseState, Frame, IndexedLoad, LinkId, Result, Twist};

#[derive(Debug)]
pub(super) struct Dynamics {
    mass: Vec<f64>,
    reduced_mass: Vec<f64>,
    forces: Vec<f64>,
    zero: Vec<f64>,
    scratch: Vec<f64>,
    reduced: LinearSystem,
    kkt: LinearSystem,
    rhs: Vec<f64>,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    debug_assert_eq!(a.len(), b.len());
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

// out = P^T X, all matrices column-major.
fn project(g: usize, p: &[f64], x: &[f64], out: &mut [f64]) -> Result<()> {
    let k = p.len() / g;
    debug_assert_eq!(x.len() / g, out.len() / k);
    for (col, target) in x.chunks_exact(g).zip(out.chunks_exact_mut(k)) {
        for (basis, y) in p.chunks_exact(g).zip(target) {
            *y = dot(basis, col);
        }
    }
    Model::validate_numerical_result("reduced projection", out.iter())
}

impl Dynamics {
    pub fn new(g: usize, m: usize, parameters: usize) -> Self {
        Self {
            mass: vec![0.; g * g],
            reduced_mass: vec![0.; (g - m) * (g - m)],
            forces: vec![0.; g],
            zero: vec![0.; g],
            scratch: vec![0.; g * parameters.max(g).max(6)],
            reduced: LinearSystem::new(g - m),
            kkt: LinearSystem::new(g + m),
            rhs: vec![0.; g + m],
        }
    }

    fn reduce_mass(&mut self, s: &Reduction) -> Result<()> {
        let g = self.forces.len();
        // Symmetry of M lets us use contiguous columns as rows.
        let mp = &mut self.scratch[..s.p.len()];
        for (col, y) in s.p.chunks_exact(g).zip(mp.chunks_exact_mut(g)) {
            for (row, z) in self.mass.chunks_exact(g).zip(y) {
                *z = dot(row, col);
            }
        }
        project(g, &s.p, mp, &mut self.reduced_mass)
    }

    fn solve_full(
        &mut self,
        s: &Reduction,
        forces: &[f64],
        acc: &mut [f64],
        lambda: &mut [f64],
    ) -> Result<()> {
        let g = self.forces.len();
        let m = s.gamma.len();
        let h = |i: usize, j: usize| {
            if j < s.base {
                0.
            } else {
                s.h[(j - s.base) * m + i]
            }
        };
        self.kkt
            .factor("constrained inertia", |i, j| match (i < g, j < g) {
                (true, true) => self.mass[j * g + i],
                (true, false) => -h(j - g, i),
                (false, true) => -h(i - g, j),
                _ => 0.,
            })?;
        for (i, force) in forces.iter().enumerate() {
            self.rhs[i] = force - self.forces[i];
        }
        self.rhs[g..].copy_from_slice(&s.gamma);
        self.kkt.solve(&mut self.rhs)?;
        acc.copy_from_slice(&self.rhs[..g]);
        lambda.copy_from_slice(&self.rhs[g..]);
        Ok(())
    }
}

macro_rules! reduced_api {
    ($tree:ty $(, $base:ident)?) => {
        #[allow(clippy::too_many_arguments)]
        impl ReducedRobot<$tree> {
            /// World pose after closure. Use link IDs from the original model.
            pub fn forward_kinematics(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                target: LinkId,
            ) -> Result<Frame> {
                self.prepare(q, None, None)?;
                self.tree
                    .forward_kinematics($($base,)? &self.state.q, target)
            }

            /// Column-major 6 × generalized_count world Jacobian J P.
            pub fn jacobian(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                target: LinkId,
                out: &mut [f64],
            ) -> Result<()> {
                length("reduced Jacobian", out, 6 * self.generalized_count())?;
                self.prepare(q, None, None)?;
                let g = self.tree.generalized_count();
                let jac = &mut self.dynamics.scratch[..6 * g];
                self.tree.jacobian($($base,)? &self.state.q, target, jac)?;
                for (basis, col) in self.state.p.chunks_exact(g).zip(out.chunks_exact_mut(6)) {
                    col.fill(0.);
                    for (x, j) in basis.iter().zip(jac.chunks_exact(6)) {
                        for i in 0..6 {
                            col[i] += x * j[i];
                        }
                    }
                }
                Model::validate_numerical_result("reduced Jacobian", out.iter())
            }

            /// Writes Pᵀ M P in column-major order.
            pub fn mass_matrix(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                out: &mut [f64],
            ) -> Result<()> {
                length("reduced mass", out, self.dynamics.reduced_mass.len())?;
                self.prepare(q, None, None)?;
                self.tree
                    .mass_matrix($($base,)? &self.state.q, &mut self.dynamics.mass)?;
                self.dynamics.reduce_mass(&self.state)?;
                out.copy_from_slice(&self.dynamics.reduced_mass);
                Ok(())
            }

            /// Writes reduced generalized forces. They are motor torques only
            /// when the independent coordinates are the actual driven joints.
            pub fn inverse_dynamics(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                qd: &[f64],
                qdd: &[f64],
                loads: &[IndexedLoad],
                out: &mut [f64],
            ) -> Result<()> {
                length("reduced forces", out, self.generalized_count())?;
                self.prepare(q, Some(qd), Some(qdd))?;
                let s = &self.state;
                let f = &mut self.dynamics.forces;
                self.tree
                    .inverse_dynamics($($base,)? &s.q, &s.v, &s.a, loads, f)?;
                project(f.len(), &s.p, f, out)
            }

            /// Also returns multipliers assuming zero applied effort on all dependent DOFs.
            /// Spherical multipliers are forces at A in root axes. Distance multipliers
            /// must be multiplied by the A-minus-B displacement to obtain forces.
            pub fn inverse_dynamics_with_reactions(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                qd: &[f64],
                qdd: &[f64],
                loads: &[IndexedLoad],
                out: &mut [f64],
                lambda: &mut [f64],
            ) -> Result<()> {
                let m = self.state.gamma.len();
                length("constraint multipliers", lambda, m)?;
                self.inverse_dynamics($($base,)? q, qd, qdd, loads, out)?;
                let s = &mut self.state;
                s.lu.factor("reaction forces", |i, j| s.h[s.dependent[i] * m + j])?;
                for (x, &j) in lambda.iter_mut().zip(&s.dependent) {
                    *x = self.dynamics.forces[s.base + j];
                }
                s.lu.solve(lambda)
            }

            /// Writes PᵀY for the full tree's inertial parameters, without loads.
            pub fn inverse_dynamics_regressor(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                qd: &[f64],
                qdd: &[f64],
                out: &mut [f64],
            ) -> Result<()> {
                let cols = self.tree.inertial_parameter_count();
                let g = self.tree.generalized_count();
                length("reduced regressor", out, self.generalized_count() * cols)?;
                self.prepare(q, Some(qd), Some(qdd))?;
                let s = &self.state;
                let y = &mut self.dynamics.scratch[..g * cols];
                self.tree
                    .inverse_dynamics_regressor($($base,)? &s.q, &s.v, &s.a, y)?;
                project(g, &s.p, y, out)
            }

            /// Solves for reduced generalized accelerations. Any input base acceleration is ignored.
            pub fn forward_dynamics(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                qd: &[f64],
                forces: &[f64],
                loads: &[IndexedLoad],
                out: &mut [f64],
            ) -> Result<()> {
                let k = self.generalized_count();
                input("reduced forces", forces, k)?;
                length("reduced acceleration", out, k)?;
                self.prepare(q, Some(qd), None)?;
                $(let $base = &BaseState::new(*$base.frame(), $base.velocity(), Twist::zeros())?;)?
                let s = &self.state;
                let d = &mut self.dynamics;
                // With zero independent accelerations s.a is the closure bias b.
                self.tree
                    .inverse_dynamics($($base,)? &s.q, &s.v, &s.a, loads, &mut d.forces)?;
                self.tree.mass_matrix($($base,)? &s.q, &mut d.mass)?;
                d.reduce_mass(s)?;
                d.reduced
                    .factor("reduced inertia", |i, j| d.reduced_mass[j * k + i])?;
                project(d.forces.len(), &s.p, &d.forces, out)?;
                for (x, f) in out.iter_mut().zip(forces) {
                    *x = f - *x;
                }
                d.reduced.solve(out)
            }

            /// Full KKT solve at reduced q, qd. Forces and output accelerations
            /// use full tree generalized order. The final buffer receives multipliers.
            pub fn constrained_forward_dynamics(
                &mut self,
                $($base: &BaseState,)?
                q: &[f64],
                qd: &[f64],
                forces: &[f64],
                loads: &[IndexedLoad],
                out: &mut [f64],
                lambda: &mut [f64],
            ) -> Result<()> {
                let g = self.tree.generalized_count();
                input("full forces", forces, g)?;
                length("full acceleration", out, g)?;
                length("constraint multipliers", lambda, self.state.gamma.len())?;
                self.prepare(q, Some(qd), None)?;
                $(let $base = &BaseState::new(*$base.frame(), $base.velocity(), Twist::zeros())?;)?
                let s = &self.state;
                let d = &mut self.dynamics;
                self.tree.mass_matrix($($base,)? &s.q, &mut d.mass)?;
                self.tree.inverse_dynamics(
                    $($base,)?
                    &s.q,
                    &s.v,
                    &d.zero[..s.q.len()],
                    loads,
                    &mut d.forces,
                )?;
                d.solve_full(s, forces, out, lambda)
            }
        }
    }
}
reduced_api!(Robot);
reduced_api!(FloatingRobot, base);
