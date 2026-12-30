//! Closed-loop views own a model fork and reuse the parent link table.
use crate::{
    arrays::{prepare_input, run_with_loads_and_output, run_with_output, validate_output},
    calculation::{Calculation, with_robot},
    errors::core_error,
    loads::target_link,
    values::{PyBaseState, PyPose},
};
use dynibo::{ClosureOptions, FloatingRobot, ReducedRobot, Robot};
use dynibo_binding_support::LinkTable;
use numpy::PyArray1;
use pyo3::{prelude::*, types::PySlice};
use std::sync::Mutex;

type Array<'py> = Bound<'py, PyArray1<f64>>;

fn split<'py>(
    py: Python<'py>,
    values: Array<'py>,
    at: usize,
) -> PyResult<(Array<'py>, Array<'py>)> {
    let slice = |start, end| {
        values
            .get_item(PySlice::new(py, start, end, 1))?
            .cast_into::<PyArray1<f64>>()
            .map_err(PyErr::from)
    };
    Ok((slice(0, at as isize)?, slice(at as isize, isize::MAX)?))
}

macro_rules! reduced_class {
    ($class:ident, $name:literal, $core:ty $(, $base:ident)?) => {
        #[pyclass(name = $name, module = "dynibo")]
        pub(super) struct $class {
            inner: Mutex<Option<Calculation<ReducedRobot<$core>>>>,
            links: LinkTable,
            #[pyo3(get)]
            joint_count: usize,
            #[pyo3(get)]
            generalized_count: usize,
            #[pyo3(get)]
            full_joint_count: usize,
            #[pyo3(get)]
            constraint_dimension: usize,
            #[pyo3(get)]
            independent_indices: Vec<usize>,
            parameters: usize,
        }

        impl $class {
            pub fn create(tree: &$core, names: &[String], links: &LinkTable) -> PyResult<Self> {
                let refs: Vec<_> = names.iter().map(String::as_str).collect();
                let robot = tree.reduced_model(&refs).map_err(core_error)?;
                Ok(Self {
                    joint_count: robot.joint_count(),
                    generalized_count: robot.generalized_count(),
                    full_joint_count: tree.joint_count(),
                    constraint_dimension: tree.constraint_dimension(),
                    independent_indices: robot.independent_indices().to_vec(),
                    parameters: tree.inertial_parameter_count(),
                    inner: Mutex::new(Some(Calculation::new(
                        robot,
                        tree.link_count(),
                        tree.generalized_count(),
                    ))),
                    links: links.clone(),
                })
            }
        }

        #[pymethods]
        #[allow(clippy::too_many_arguments)]
        impl $class {
            fn set_seed(&self, py: Python<'_>, seed: &Bound<'_, PyAny>) -> PyResult<()> {
                let seed = prepare_input(seed)?.into_vec();
                with_robot(&self.inner, py, |robot| {
                    robot.set_seed(&seed).map_err(core_error)
                })
            }

            #[pyo3(signature=(max_iterations=40, tolerance=1e-11, max_step=0.4))]
            fn set_options(
                &self,
                py: Python<'_>,
                max_iterations: usize,
                tolerance: f64,
                max_step: f64,
            ) -> PyResult<()> {
                with_robot(&self.inner, py, |robot| {
                    robot
                        .set_options(ClosureOptions {
                            max_iterations,
                            tolerance,
                            max_step,
                        })
                        .map_err(core_error)
                })
            }

            #[pyo3(signature=(q,out=None))]
            fn expand_position<'py>(
                &self,
                py: Python<'py>,
                q: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                let q = prepare_input(q)?;
                let output = validate_output(self.full_joint_count, out)?;
                let q = q.into_vec();
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot.expand_position(&q, y)
                })
            }

            #[pyo3(signature=(q,qd,out=None))]
            fn expand_velocity<'py>(
                &self,
                py: Python<'py>,
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                let (q, v) = (prepare_input(q)?, prepare_input(qd)?);
                let output = validate_output(self.full_joint_count, out)?;
                let (q, v) = (q.into_vec(), v.into_vec());
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot.expand_velocity(&q, &v, y)
                })
            }

            #[pyo3(signature=(q,qd,qdd,out=None))]
            fn expand_acceleration<'py>(
                &self,
                py: Python<'py>,
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                qdd: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                let (q, v, a) = (prepare_input(q)?, prepare_input(qd)?, prepare_input(qdd)?);
                let output = validate_output(self.full_joint_count, out)?;
                let (q, v, a) = (q.into_vec(), v.into_vec(), a.into_vec());
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot.expand_acceleration(&q, &v, &a, y)
                })
            }

            #[pyo3(signature=(q,out=None))]
            fn velocity_map<'py>(
                &self,
                py: Python<'py>,
                q: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                let q = prepare_input(q)?;
                let g = self.generalized_count;
                let output = validate_output((g + self.constraint_dimension) * g, out)?;
                let q = q.into_vec();
                run_with_output(py, &self.inner, output, |s, y| s.robot.velocity_map(&q, y))
            }

            fn forward_kinematics(
                &self,
                py: Python<'_>,
                $($base: PyRef<'_, PyBaseState>,)?
                q: &Bound<'_, PyAny>,
                target: &Bound<'_, PyAny>,
            ) -> PyResult<PyPose> {
                $(let $base = $base.to_core()?;)?
                let q = prepare_input(q)?.into_vec();
                let id = target_link(py, &self.links, target)?;
                with_robot(&self.inner, py, |r| {
                    py.detach(|| r.forward_kinematics($(&$base,)? &q, id))
                        .map(|p| PyPose::from_frame(&p))
                        .map_err(core_error)
                })
            }

            #[pyo3(signature=($($base,)? q,target,out=None))]
            fn jacobian<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                target: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                $(let $base = $base.to_core()?;)?
                let q = prepare_input(q)?;
                let id = target_link(py, &self.links, target)?;
                let output = validate_output(6 * self.generalized_count, out)?;
                let q = q.into_vec();
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot.jacobian($(&$base,)? &q, id, y)
                })
            }

            #[pyo3(signature=($($base,)? q,out=None))]
            fn mass_matrix<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                $(let $base = $base.to_core()?;)?
                let q = prepare_input(q)?;
                let output = validate_output(self.generalized_count.pow(2), out)?;
                let q = q.into_vec();
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot.mass_matrix($(&$base,)? &q, y)
                })
            }

            #[pyo3(signature=($($base,)? q,qd,qdd,out=None))]
            fn inverse_dynamics_regressor<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                qdd: &Bound<'py, PyAny>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                $(let $base = $base.to_core()?;)?
                let (q, v, a) = (prepare_input(q)?, prepare_input(qd)?, prepare_input(qdd)?);
                let output = validate_output(self.generalized_count * self.parameters, out)?;
                let (q, v, a) = (q.into_vec(), v.into_vec(), a.into_vec());
                run_with_output(py, &self.inner, output, |s, y| {
                    s.robot
                        .inverse_dynamics_regressor($(&$base,)? &q, &v, &a, y)
                })
            }

            #[pyo3(signature=($($base,)? q,qd,qdd,loads=None,out=None))]
            fn inverse_dynamics<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                qdd: &Bound<'py, PyAny>,
                loads: Option<&Bound<'py, PyAny>>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                $(let $base = $base.to_core()?;)?
                let (q, v, a) = (prepare_input(q)?, prepare_input(qd)?, prepare_input(qdd)?);
                let output = validate_output(self.generalized_count, out)?;
                let (q, v, a) = (q.into_vec(), v.into_vec(), a.into_vec());
                run_with_loads_and_output(py, &self.inner, &self.links, loads, output, |r, l, y| {
                    r.inverse_dynamics($(&$base,)? &q, &v, &a, l, y)
                })
            }

            #[pyo3(signature=($($base,)? q,qd,forces,loads=None,out=None))]
            fn forward_dynamics<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                forces: &Bound<'py, PyAny>,
                loads: Option<&Bound<'py, PyAny>>,
                out: Option<Array<'py>>,
            ) -> PyResult<Array<'py>> {
                $(let $base = $base.to_core()?;)?
                let (q, v, f) = (
                    prepare_input(q)?,
                    prepare_input(qd)?,
                    prepare_input(forces)?,
                );
                let output = validate_output(self.generalized_count, out)?;
                let (q, v, f) = (q.into_vec(), v.into_vec(), f.into_vec());
                run_with_loads_and_output(py, &self.inner, &self.links, loads, output, |r, l, y| {
                    r.forward_dynamics($(&$base,)? &q, &v, &f, l, y)
                })
            }

            #[pyo3(signature=($($base,)? q,qd,qdd,loads=None))]
            fn inverse_dynamics_with_reactions<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                qdd: &Bound<'py, PyAny>,
                loads: Option<&Bound<'py, PyAny>>,
            ) -> PyResult<(Array<'py>, Array<'py>)> {
                $(let $base = $base.to_core()?;)?
                let q = prepare_input(q)?.into_vec();
                let v = prepare_input(qd)?.into_vec();
                let a = prepare_input(qdd)?.into_vec();
                let k = self.generalized_count;
                let output = validate_output(k + self.constraint_dimension, None)?;
                let combined = run_with_loads_and_output(
                    py,
                    &self.inner,
                    &self.links,
                    loads,
                    output,
                    |r, l, y| {
                        let (u, lambda) = y.split_at_mut(k);
                        r.inverse_dynamics_with_reactions($(&$base,)? &q, &v, &a, l, u, lambda)
                    },
                )?;
                split(py, combined, k)
            }

            #[pyo3(signature=($($base,)? q,qd,forces,loads=None))]
            fn constrained_forward_dynamics<'py>(
                &self,
                py: Python<'py>,
                $($base: PyRef<'py, PyBaseState>,)?
                q: &Bound<'py, PyAny>,
                qd: &Bound<'py, PyAny>,
                forces: &Bound<'py, PyAny>,
                loads: Option<&Bound<'py, PyAny>>,
            ) -> PyResult<(Array<'py>, Array<'py>)> {
                $(let $base = $base.to_core()?;)?
                let q = prepare_input(q)?.into_vec();
                let v = prepare_input(qd)?.into_vec();
                let f = prepare_input(forces)?.into_vec();
                let g = self.generalized_count + self.constraint_dimension;
                let output = validate_output(g + self.constraint_dimension, None)?;
                let combined = run_with_loads_and_output(
                    py,
                    &self.inner,
                    &self.links,
                    loads,
                    output,
                    |r, l, y| {
                        let (a, lambda) = y.split_at_mut(g);
                        r.constrained_forward_dynamics($(&$base,)? &q, &v, &f, l, a, lambda)
                    },
                )?;
                split(py, combined, g)
            }
        }
    };
}
reduced_class!(PyReducedRobot, "ReducedRobot", Robot);
reduced_class!(
    PyReducedFloatingRobot,
    "ReducedFloatingRobot",
    FloatingRobot,
    base
);
