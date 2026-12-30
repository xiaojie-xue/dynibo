use super::{FloatingRobot, Model, Robot, Workspace, dynamics::Dynamics, linear::LinearSystem};
use crate::{Error, INERTIAL_PARAMETERS_PER_LINK, Result};

/// Newton iteration controls. Accepted steps use backtracking.
#[derive(Debug, Clone, Copy)]
pub struct ClosureOptions {
    /// Maximum number of Newton updates.
    pub max_iterations: usize,
    /// Maximum point or length error in metres.
    pub tolerance: f64,
    /// Maximum absolute update per dependent coordinate (rad or metres).
    pub max_step: f64,
}

impl Default for ClosureOptions {
    fn default() -> Self {
        Self {
            max_iterations: 40,
            tolerance: 1e-11,
            max_step: 0.4,
        }
    }
}

/// Local coordinate chart of a closed mechanism. Construct via
/// [Robot::reduced_model] or [FloatingRobot::reduced_model].
/// The last converged full position seeds subsequent solves.
#[derive(Debug)]
pub struct ReducedRobot<R = Robot> {
    pub(super) tree: R,
    pub(super) state: Reduction,
    pub(super) dynamics: Dynamics,
}

#[derive(Debug)]
pub(super) struct Reduction {
    options: ClosureOptions,
    independent: Vec<usize>,
    pub dependent: Vec<usize>,
    seed: Vec<f64>,
    trial: Vec<f64>,
    pub q: Vec<f64>,
    pub v: Vec<f64>,
    pub a: Vec<f64>,
    // P = diag(I_base, N), stored by columns.
    pub p: Vec<f64>,
    pub h: Vec<f64>,
    pub gamma: Vec<f64>,
    rhs: Vec<f64>,
    residual: Vec<f64>,
    pub lu: LinearSystem,
    pub base: usize,
}

pub(super) fn length(name: &'static str, values: &[f64], expected: usize) -> Result<()> {
    if values.len() != expected {
        return Err(Error::WrongSliceLength {
            slice: name,
            expected,
            actual: values.len(),
        });
    }
    Ok(())
}
pub(super) fn input(name: &'static str, values: &[f64], expected: usize) -> Result<()> {
    length(name, values, expected)?;
    if !values.iter().all(|v| v.is_finite()) {
        return Err(Error::NonFiniteInput { input: name });
    }
    Ok(())
}

impl<R> ReducedRobot<R> {
    pub(in crate::robot::constraints) fn new(
        tree: R,
        model: &Model,
        names: &[&str],
        g: usize,
    ) -> Result<Self> {
        let n = model.joint_count();
        let m = model.constraint_dimension;
        if m == 0 || m >= n || names.len() != n - m {
            return Err(Error::InvalidReduction(
                "expected constraints and joint_count - constraint_dimension > 0 independent joints",
            ));
        }
        let mut independent = Vec::with_capacity(names.len());
        for &name in names {
            let j = model
                .active_joint_indices
                .iter()
                .position(|&j| model.joints[j].name() == name)
                .ok_or(Error::InvalidReduction(
                    "unknown or fixed independent joint",
                ))?;
            if independent.contains(&j) {
                return Err(Error::InvalidReduction("duplicate independent joint"));
            }
            independent.push(j);
        }
        let dependent = (0..n).filter(|i| !independent.contains(i)).collect();
        let mut p = vec![0.; g * (g - m)];
        for i in 0..g - n {
            p[i * g + i] = 1.;
        }
        Ok(Self {
            tree,
            state: Reduction {
                options: ClosureOptions::default(),
                independent,
                dependent,
                seed: vec![0.; n],
                trial: vec![0.; n],
                q: vec![0.; n],
                v: vec![0.; n],
                a: vec![0.; n],
                p,
                h: vec![0.; m * n],
                gamma: vec![0.; m],
                rhs: vec![0.; m],
                residual: vec![0.; m],
                lu: LinearSystem::new(m),
                base: g - n,
            },
            dynamics: Dynamics::new(g, m, model.link_count() * INERTIAL_PARAMETERS_PER_LINK),
        })
    }

    /// Number of independent joint coordinates, excluding base motion.
    pub fn joint_count(&self) -> usize {
        self.state.independent.len()
    }
    /// Number of reduced generalized velocities, including floating-base motion.
    pub fn generalized_count(&self) -> usize {
        self.state.base + self.joint_count()
    }
    /// Number of tree joints including dependent coordinates.
    pub fn full_joint_count(&self) -> usize {
        self.state.q.len()
    }
    /// Tree DOF indices in the requested order.
    pub fn independent_indices(&self) -> &[usize] {
        &self.state.independent
    }
    /// Sets a full tree position seed to choose a local assembly branch.
    pub fn set_seed(&mut self, seed: &[f64]) -> Result<()> {
        input("closure seed", seed, self.full_joint_count())?;
        self.state.seed.copy_from_slice(seed);
        Ok(())
    }
    /// Configures future solves. All controls must be positive and finite.
    pub fn set_options(&mut self, options: ClosureOptions) -> Result<()> {
        if options.max_iterations == 0
            || ![options.tolerance, options.max_step]
                .iter()
                .all(|x| x.is_finite() && *x > 0.)
        {
            return Err(Error::InvalidReduction("invalid closure options"));
        }
        self.state.options = options;
        Ok(())
    }
}

impl Reduction {
    fn close(&mut self, model: &Model, ws: &mut Workspace, x: &[f64]) -> Result<()> {
        let m = self.dependent.len();
        let opts = self.options;
        self.q.copy_from_slice(&self.seed);
        for (&i, &value) in self.independent.iter().zip(x) {
            self.q[i] = value;
        }
        let mut error = model.residual(&self.q, ws, &mut self.residual)?;
        for iteration in 0..=opts.max_iterations {
            // The latest accepted residual already populated the tree frames.
            model.closure_jacobian_from_frames(ws, &mut self.h)?;
            // Row equilibration alone hides a vanishing dependent derivative
            // (in particular a one-row distance constraint near a dead centre).
            for row in 0..m {
                let all = self
                    .h
                    .chunks_exact(m)
                    .map(|col| col[row].abs())
                    .fold(0., f64::max);
                let dep = self
                    .dependent
                    .iter()
                    .map(|&j| self.h[j * m + row].abs())
                    .fold(0., f64::max);
                if dep <= f64::EPSILON.sqrt() * all {
                    return Err(Error::ConstraintSingular {
                        operation: "dependent Jacobian",
                    });
                }
            }
            // Check invertibility even at an already closed seed.
            self.lu.factor("dependent Jacobian", |i, j| {
                self.h[self.dependent[j] * m + i]
            })?;
            if error <= opts.tolerance {
                model.validate_inverse_kinematics_solution(&self.q)?;
                self.seed.copy_from_slice(&self.q);
                return Ok(());
            }
            if iteration == opts.max_iterations {
                break;
            }
            for (r, &f) in self.rhs.iter_mut().zip(&self.residual) {
                *r = -f;
            }
            self.lu.solve(&mut self.rhs)?;
            let max = self.rhs.iter().fold(0.0_f64, |a, x| a.max(x.abs()));
            let mut scale = (opts.max_step / max).min(1.);
            self.trial.copy_from_slice(&self.q);
            let mut accepted = false;
            for _ in 0..16 {
                for (&i, &step) in self.dependent.iter().zip(&self.rhs) {
                    self.trial[i] = self.q[i] + step * scale;
                }
                let next = model.residual(&self.trial, ws, &mut self.residual)?;
                if next < error {
                    error = next;
                    self.q.copy_from_slice(&self.trial);
                    accepted = true;
                    break;
                }
                scale *= 0.5;
            }
            if !accepted {
                return Err(Error::ClosureNotConverged {
                    iterations: iteration + 1,
                    residual: error,
                });
            }
        }
        Err(Error::ClosureNotConverged {
            iterations: opts.max_iterations,
            residual: error,
        })
    }

    pub fn prepare(
        &mut self,
        model: &Model,
        ws: &mut Workspace,
        x: &[f64],
        v: Option<&[f64]>,
        a: Option<&[f64]>,
    ) -> Result<()> {
        let k = self.independent.len();
        let m = self.dependent.len();
        let g = self.q.len() + self.base;
        input("independent q", x, k)?;
        if let Some(v) = v {
            input("independent qd", v, k)?;
        }
        if let Some(a) = a {
            input("independent qdd", a, k)?;
        }
        self.close(model, ws, x)?;
        for (col, &i) in self.independent.iter().enumerate() {
            let offset = (col + self.base) * g + self.base;
            self.p[offset + i] = 1.;
            for (row, r) in self.rhs.iter_mut().enumerate() {
                *r = -self.h[i * m + row];
            }
            self.lu.solve(&mut self.rhs)?;
            for (&j, &d) in self.dependent.iter().zip(&self.rhs) {
                self.p[offset + j] = d;
            }
        }
        if let Some(v) = v {
            self.v.fill(0.);
            self.a.fill(0.);
            for col in 0..k {
                let start = (col + self.base) * g + self.base;
                for row in 0..self.q.len() {
                    let z = self.p[start + row];
                    self.v[row] += z * v[col];
                    if let Some(a) = a {
                        self.a[row] += z * a[col];
                    }
                }
            }
            Model::validate_numerical_result("expanded velocity", self.v.iter())?;
            model.closure_bias(&self.q, &self.v, ws, &mut self.gamma)?;
            for (r, &bias) in self.rhs.iter_mut().zip(&self.gamma) {
                *r = -bias;
            }
            self.lu.solve(&mut self.rhs)?;
            for (&j, &b) in self.dependent.iter().zip(&self.rhs) {
                self.a[j] += b;
            }
            Model::validate_numerical_result("expanded acceleration", self.a.iter())?;
        }
        Ok(())
    }
}

macro_rules! expansion_api {
    ($tree:ty) => {
        impl ReducedRobot<$tree> {
            pub(super) fn prepare(
                &mut self,
                q: &[f64],
                v: Option<&[f64]>,
                a: Option<&[f64]>,
            ) -> Result<()> {
                self.state
                    .prepare(&self.tree.model, &mut self.tree.workspace, q, v, a)
            }
            /// Solves position closure, writing the full tree joint vector.
            pub fn expand_position(&mut self, q: &[f64], out: &mut [f64]) -> Result<()> {
                length("expanded position", out, self.full_joint_count())?;
                self.prepare(q, None, None)?;
                out.copy_from_slice(&self.state.q);
                Ok(())
            }
            /// Writes joint velocities in tree order.
            pub fn expand_velocity(
                &mut self,
                q: &[f64],
                qd: &[f64],
                out: &mut [f64],
            ) -> Result<()> {
                length("expanded velocity", out, self.full_joint_count())?;
                self.prepare(q, Some(qd), None)?;
                out.copy_from_slice(&self.state.v);
                Ok(())
            }
            /// Writes full joint accelerations including the nonlinear bias.
            pub fn expand_acceleration(
                &mut self,
                q: &[f64],
                qd: &[f64],
                qdd: &[f64],
                out: &mut [f64],
            ) -> Result<()> {
                length("expanded acceleration", out, self.full_joint_count())?;
                self.prepare(q, Some(qd), Some(qdd))?;
                out.copy_from_slice(&self.state.a);
                Ok(())
            }
            /// Writes P (full × reduced generalized velocity dimensions, column-major).
            pub fn velocity_map(&mut self, q: &[f64], out: &mut [f64]) -> Result<()> {
                length("velocity map", out, self.state.p.len())?;
                self.prepare(q, None, None)?;
                out.copy_from_slice(&self.state.p);
                Ok(())
            }
        }
    };
}
expansion_api!(Robot);
expansion_api!(FloatingRobot);
