//! Python FloatingRobot interface, keeping the class layout and construction local.
use crate::arrays::{
    prepare_input, regressor_len, require_same_length, run_with_loads_and_output, run_with_output,
    validate_output, write_poses,
};
use crate::calculation::{
    Calculation, close_calculation, ensure_open, lock_calculation, with_robot,
};
use crate::errors::core_error;
use crate::loads::{PyLoadBuffer, make_py_link_id, target_link};
use crate::parameters::{PyJointId, PyJointInfo, PyModelParameters};
use crate::values::{PyBaseState, PyPose, PyTwist};
use dynibo::{FloatingRobot as CoreFloatingRobot, Frame};
use dynibo_binding_support::LinkTable;
use nalgebra::Vector3;
use numpy::PyArray1;
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyAny, PyType},
};
use std::{
    path::PathBuf,
    sync::{Mutex, atomic::AtomicBool},
};

#[pyclass(name = "FloatingRobot", module = "dynibo")]
pub(super) struct PyFloatingRobot {
    inner: Mutex<Option<Calculation<CoreFloatingRobot>>>,
    closed: AtomicBool,
    name: String,
    joint_count: usize,
    model_joint_count: usize,
    generalized_count: usize,
    link_count: usize,
    links: LinkTable,
}

impl PyFloatingRobot {
    fn load(path: PathBuf) -> PyResult<Self> {
        Ok(Self::from_core(
            CoreFloatingRobot::from_urdf(path).map_err(core_error)?,
        ))
    }

    fn from_core(robot: CoreFloatingRobot) -> Self {
        let links = LinkTable::from_floating_robot(&robot);
        let link_count = robot.link_count();
        let generalized_count = robot.generalized_count();
        Self {
            name: robot.name().to_owned(),
            joint_count: robot.joint_count(),
            model_joint_count: robot.model_joint_count(),
            generalized_count,
            link_count,
            links,
            closed: AtomicBool::new(false),
            inner: Mutex::new(Some(Calculation::new(robot, link_count, generalized_count))),
        }
    }
}

#[pymethods]
impl PyFloatingRobot {
    #[new]
    fn new(path: PathBuf) -> PyResult<Self> {
        Self::load(path)
    }

    #[classmethod]
    fn from_urdf(_class: &Bound<'_, PyType>, path: PathBuf) -> PyResult<Self> {
        Self::load(path)
    }

    #[classmethod]
    fn from_urdf_str(_class: &Bound<'_, PyType>, xml: &str) -> PyResult<Self> {
        Ok(Self::from_core(
            CoreFloatingRobot::from_urdf_str(xml).map_err(core_error)?,
        ))
    }

    #[getter]
    fn model_joint_count(&self) -> PyResult<usize> {
        ensure_open(&self.closed)?;
        Ok(self.model_joint_count)
    }

    fn joint_id(&self, py: Python<'_>, name: &str) -> PyResult<PyJointId> {
        with_robot(&self.inner, py, |robot| {
            let inner = robot.joint_id(name).map_err(core_error)?;
            let info = robot.joint_info(inner).expect("joint from this robot");
            let index = self.links.index_of(info.child).expect("joint child") - 1;
            Ok(PyJointId { inner, index })
        })
    }

    fn joint_id_at(&self, py: Python<'_>, index: usize) -> PyResult<PyJointId> {
        with_robot(&self.inner, py, |robot| {
            let inner = robot.joint_id_at(index).map_err(core_error)?;
            Ok(PyJointId { inner, index })
        })
    }

    fn joint_info(&self, py: Python<'_>, joint: PyRef<'_, PyJointId>) -> PyResult<PyJointInfo> {
        with_robot(&self.inner, py, |robot| {
            let info = robot.joint_info(joint.inner).map_err(core_error)?;
            Ok(PyJointInfo::new(info, &self.links))
        })
    }

    fn parameters(&self, py: Python<'_>) -> PyResult<PyModelParameters> {
        with_robot(&self.inner, py, |robot| {
            Ok(PyModelParameters {
                inner: robot.parameters(),
                links: self.links.clone(),
            })
        })
    }

    fn update_parameters(
        &self,
        py: Python<'_>,
        parameters: PyRef<'_, PyModelParameters>,
    ) -> PyResult<()> {
        with_robot(&self.inner, py, |robot| {
            robot
                .update_parameters(&parameters.inner)
                .map_err(core_error)
        })
    }

    fn try_update_parameters_in_place(
        &self,
        py: Python<'_>,
        parameters: PyRef<'_, PyModelParameters>,
    ) -> PyResult<()> {
        with_robot(&self.inner, py, |robot| {
            robot
                .try_update_parameters_in_place(&parameters.inner)
                .map_err(core_error)
        })
    }

    #[getter]
    fn inertial_parameter_count(&self) -> PyResult<usize> {
        ensure_open(&self.closed)?;
        Ok(self.link_count * dynibo::INERTIAL_PARAMETERS_PER_LINK)
    }

    #[pyo3(signature = (out=None))]
    fn inertial_parameters<'py>(
        &self,
        py: Python<'py>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let output = validate_output(self.inertial_parameter_count()?, out)?;
        run_with_output(py, &self.inner, output, |state, scratch| {
            state.robot.inertial_parameters(scratch)
        })
    }

    #[getter]
    fn constraint_count(&self, py: Python<'_>) -> PyResult<usize> {
        with_robot(&self.inner, py, |r| Ok(r.constraint_count()))
    }

    #[getter]
    fn constraint_dimension(&self, py: Python<'_>) -> PyResult<usize> {
        with_robot(&self.inner, py, |r| Ok(r.constraint_dimension()))
    }

    fn reduced_model(
        &self,
        py: Python<'_>,
        independent_joints: Vec<String>,
    ) -> PyResult<crate::reduced::PyReducedFloatingRobot> {
        with_robot(&self.inner, py, |r| {
            crate::reduced::PyReducedFloatingRobot::create(r, &independent_joints, &self.links)
        })
    }

    #[pyo3(signature=(q,out=None))]
    fn constraint_residual<'py>(
        &self,
        py: Python<'py>,
        q: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let q = prepare_input(q)?;
        let output = validate_output(self.constraint_dimension(py)?, out)?;
        let q = q.into_vec();
        run_with_output(py, &self.inner, output, |s, y| {
            s.robot.constraint_residual(&q, y)
        })
    }

    #[pyo3(signature=(q,out=None))]
    fn constraint_jacobian<'py>(
        &self,
        py: Python<'py>,
        q: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let q = prepare_input(q)?;
        let output = validate_output(self.constraint_dimension(py)? * self.joint_count, out)?;
        let q = q.into_vec();
        run_with_output(py, &self.inner, output, |s, y| {
            s.robot.constraint_jacobian(&q, y)
        })
    }

    #[pyo3(signature=(q,qd,out=None))]
    fn constraint_bias<'py>(
        &self,
        py: Python<'py>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let (q, v) = (prepare_input(q)?, prepare_input(qd)?);
        let output = validate_output(self.constraint_dimension(py)?, out)?;
        let (q, v) = (q.into_vec(), v.into_vec());
        run_with_output(py, &self.inner, output, |s, y| {
            s.robot.constraint_bias(&q, &v, y)
        })
    }

    fn fork(&self, py: Python<'_>) -> PyResult<Self> {
        with_robot(&self.inner, py, |robot| {
            Ok(Self {
                inner: Mutex::new(Some(Calculation::new(
                    robot.fork(),
                    self.link_count,
                    self.generalized_count,
                ))),
                closed: AtomicBool::new(false),
                name: self.name.clone(),
                joint_count: self.joint_count,
                model_joint_count: self.model_joint_count,
                generalized_count: self.generalized_count,
                link_count: self.link_count,
                links: self.links.clone(),
            })
        })
    }

    fn load_buffer(&self, py: Python<'_>) -> PyResult<PyLoadBuffer> {
        with_robot(&self.inner, py, |robot| {
            Ok(PyLoadBuffer {
                inner: robot.load_buffer(),
                links: self.links.clone(),
            })
        })
    }

    fn close(&self, py: Python<'_>) -> PyResult<()> {
        close_calculation(&self.inner, &self.closed, py)
    }

    fn __enter__<'py>(slf: PyRef<'py, Self>, py: Python<'py>) -> PyResult<PyRef<'py, Self>> {
        drop(lock_calculation(&slf.inner, py)?);
        Ok(slf)
    }

    fn __exit__(
        &self,
        py: Python<'_>,
        _exc_type: &Bound<'_, PyAny>,
        _exc_value: &Bound<'_, PyAny>,
        _traceback: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        self.close(py)
    }

    #[getter]
    fn name(&self) -> PyResult<String> {
        ensure_open(&self.closed)?;
        Ok(self.name.clone())
    }

    #[getter]
    fn joint_count(&self) -> PyResult<usize> {
        ensure_open(&self.closed)?;
        Ok(self.joint_count)
    }

    #[getter]
    fn generalized_count(&self) -> PyResult<usize> {
        ensure_open(&self.closed)?;
        Ok(self.generalized_count)
    }

    #[getter]
    fn link_count(&self) -> PyResult<usize> {
        ensure_open(&self.closed)?;
        Ok(self.link_count)
    }

    fn link_id(&self, py: Python<'_>, name: &str) -> PyResult<Py<PyAny>> {
        let index = with_robot(&self.inner, py, |robot| {
            let id = robot.link_id(name).map_err(core_error)?;
            self.links
                .index_of(id)
                .ok_or_else(|| PyValueError::new_err("link does not belong to this robot"))
        })?;
        make_py_link_id(py, &self.links, index)
    }

    fn link_id_at(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        ensure_open(&self.closed)?;
        if index >= self.link_count {
            return Err(PyValueError::new_err(format!("invalid link id {index}")));
        }
        make_py_link_id(py, &self.links, index)
    }

    #[getter]
    fn gravity_vector(&self, py: Python<'_>) -> PyResult<(f64, f64, f64)> {
        with_robot(&self.inner, py, |robot| {
            let g = robot.gravity_vector();
            Ok((g.x, g.y, g.z))
        })
    }

    fn set_gravity(&self, py: Python<'_>, gravity: [f64; 3]) -> PyResult<()> {
        with_robot(&self.inner, py, |robot| {
            robot
                .set_gravity(Vector3::from(gravity))
                .map_err(core_error)
        })
    }

    #[pyo3(signature = (base, q, out=None))]
    fn forward_kinematics_all<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let output = validate_output(7 * self.link_count, out)?;
        let q = q.into_vec();
        run_with_output(py, &self.inner, output, |state, scratch| {
            state
                .robot
                .forward_kinematics_all(&base, &q, &mut state.poses)?;
            write_poses(&state.poses, scratch);
            Ok(())
        })
    }

    fn forward_kinematics(
        &self,
        py: Python<'_>,
        base: PyRef<'_, PyBaseState>,
        q: &Bound<'_, PyAny>,
        target: &Bound<'_, PyAny>,
    ) -> PyResult<PyPose> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?.into_vec();
        let target = target_link(py, &self.links, target)?;
        with_robot(&self.inner, py, |robot| {
            py.detach(|| robot.forward_kinematics(&base, &q, target))
                .map(|frame| PyPose::from_frame(&frame))
                .map_err(core_error)
        })
    }

    #[pyo3(signature = (base, q, target, out=None))]
    fn jacobian<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        target: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let target = target_link(py, &self.links, target)?;
        let output = validate_output(6 * self.generalized_count, out)?;
        let q = q.into_vec();
        run_with_output(py, &self.inner, output, |state, scratch| {
            state.robot.jacobian(&base, &q, target, scratch)
        })
    }

    #[pyo3(signature = (base, q, qd, target, out=None))]
    fn jacobian_derivative<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        target: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let qd = prepare_input(qd)?;
        require_same_length(q.as_slice(), qd.as_slice(), "qd")?;
        let target = target_link(py, &self.links, target)?;
        let output = validate_output(6 * self.generalized_count, out)?;
        let (q, qd) = (q.into_vec(), qd.into_vec());
        run_with_output(py, &self.inner, output, |state, scratch| {
            state
                .robot
                .jacobian_derivative(&base, &q, &qd, target, scratch)
        })
    }

    #[pyo3(signature = (base, q, qd, target, tool=None))]
    fn forward_velocity_kinematics(
        &self,
        py: Python<'_>,
        base: PyRef<'_, PyBaseState>,
        q: &Bound<'_, PyAny>,
        qd: &Bound<'_, PyAny>,
        target: &Bound<'_, PyAny>,
        tool: Option<PyRef<'_, PyPose>>,
    ) -> PyResult<PyTwist> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?.into_vec();
        let qd = prepare_input(qd)?.into_vec();
        require_same_length(&q, &qd, "qd")?;
        let target = target_link(py, &self.links, target)?;
        let tool = tool.map_or_else(|| Ok(Frame::identity()), |value| value.to_frame())?;
        with_robot(&self.inner, py, |robot| {
            py.detach(|| robot.forward_velocity_kinematics(&base, &q, &qd, target, &tool))
                .map(PyTwist::from_core)
                .map_err(core_error)
        })
    }

    fn forward_acceleration_kinematics(
        &self,
        py: Python<'_>,
        base: PyRef<'_, PyBaseState>,
        q: &Bound<'_, PyAny>,
        qd: &Bound<'_, PyAny>,
        qdd: &Bound<'_, PyAny>,
        target: &Bound<'_, PyAny>,
    ) -> PyResult<PyTwist> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?.into_vec();
        let qd = prepare_input(qd)?.into_vec();
        let qdd = prepare_input(qdd)?.into_vec();
        require_same_length(&q, &qd, "qd")?;
        require_same_length(&q, &qdd, "qdd")?;
        let target = target_link(py, &self.links, target)?;
        with_robot(&self.inner, py, |robot| {
            py.detach(|| robot.forward_acceleration_kinematics(&base, &q, &qd, &qdd, target))
                .map(PyTwist::from_core)
                .map_err(core_error)
        })
    }

    #[pyo3(signature = (base, q, loads=None, out=None))]
    fn gravity<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        loads: Option<Bound<'py, PyAny>>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let output = validate_output(self.generalized_count, out)?;
        let q = q.into_vec();
        run_with_loads_and_output(
            py,
            &self.inner,
            &self.links,
            loads.as_ref(),
            output,
            |robot, loads, scratch| robot.gravity(&base, &q, loads, scratch),
        )
    }

    #[pyo3(signature = (base, q, qd, qdd, out=None))]
    #[allow(clippy::too_many_arguments)]
    fn inverse_dynamics_regressor<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        qdd: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let columns = self.inertial_parameter_count()?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let qd = prepare_input(qd)?;
        let qdd = prepare_input(qdd)?;
        require_same_length(q.as_slice(), qd.as_slice(), "qd")?;
        require_same_length(q.as_slice(), qdd.as_slice(), "qdd")?;
        let output = validate_output(regressor_len(self.generalized_count, columns)?, out)?;
        let (q, qd, qdd) = (q.into_vec(), qd.into_vec(), qdd.into_vec());
        run_with_output(py, &self.inner, output, |state, scratch| {
            state
                .robot
                .inverse_dynamics_regressor(&base, &q, &qd, &qdd, scratch)
        })
    }

    #[pyo3(signature = (base, q, qd, qdd, loads=None, out=None))]
    #[allow(clippy::too_many_arguments)]
    fn inverse_dynamics<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        qdd: &Bound<'py, PyAny>,
        loads: Option<Bound<'py, PyAny>>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let qd = prepare_input(qd)?;
        let qdd = prepare_input(qdd)?;
        require_same_length(q.as_slice(), qd.as_slice(), "qd")?;
        require_same_length(q.as_slice(), qdd.as_slice(), "qdd")?;
        let output = validate_output(self.generalized_count, out)?;
        let (q, qd, qdd) = (q.into_vec(), qd.into_vec(), qdd.into_vec());
        run_with_loads_and_output(
            py,
            &self.inner,
            &self.links,
            loads.as_ref(),
            output,
            |robot, loads, scratch| robot.inverse_dynamics(&base, &q, &qd, &qdd, loads, scratch),
        )
    }

    #[pyo3(signature = (base, q, qd, forces, loads=None, out=None))]
    #[allow(clippy::too_many_arguments)]
    fn forward_dynamics<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        forces: &Bound<'py, PyAny>,
        loads: Option<Bound<'py, PyAny>>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let qd = prepare_input(qd)?;
        let forces = prepare_input(forces)?;
        require_same_length(q.as_slice(), qd.as_slice(), "qd")?;
        let output = validate_output(self.generalized_count, out)?;
        let (q, qd, forces) = (q.into_vec(), qd.into_vec(), forces.into_vec());
        run_with_loads_and_output(
            py,
            &self.inner,
            &self.links,
            loads.as_ref(),
            output,
            |robot, loads, scratch| robot.forward_dynamics(&base, &q, &qd, &forces, loads, scratch),
        )
    }

    #[pyo3(signature = (base, q, out=None))]
    fn mass_matrix<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let output = validate_output(self.generalized_count * self.generalized_count, out)?;
        let q = q.into_vec();
        run_with_output(py, &self.inner, output, |state, scratch| {
            state.robot.mass_matrix(&base, &q, scratch)
        })
    }

    #[pyo3(signature = (base, q, qd, out=None))]
    fn velocity_product_forces<'py>(
        &self,
        py: Python<'py>,
        base: PyRef<'py, PyBaseState>,
        q: &Bound<'py, PyAny>,
        qd: &Bound<'py, PyAny>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        ensure_open(&self.closed)?;
        let base = base.to_core()?;
        let q = prepare_input(q)?;
        let qd = prepare_input(qd)?;
        require_same_length(q.as_slice(), qd.as_slice(), "qd")?;
        let output = validate_output(self.generalized_count, out)?;
        let (q, qd) = (q.into_vec(), qd.into_vec());
        run_with_output(py, &self.inner, output, |state, scratch| {
            state.robot.velocity_product_forces(&base, &q, &qd, scratch)
        })
    }
}
