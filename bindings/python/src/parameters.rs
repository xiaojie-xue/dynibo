//! Owned geometry snapshots and editable model parameters.
use crate::errors::core_error;
use crate::loads::{make_py_link_id, target_link};
use crate::values::PyPose;
use dynibo::{JointId, JointInfo, JointType, LinkInertial, ModelParameters};
use dynibo_binding_support::LinkTable;
use nalgebra::Matrix3;
use numpy::{PyArray1, PyArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

type Triple = (f64, f64, f64);

/// Model-scoped joint handle, including fixed joints.
#[pyclass(
    name = "JointId",
    module = "dynibo",
    frozen,
    eq,
    hash,
    skip_from_py_object
)]
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct PyJointId {
    pub(super) inner: JointId,
    #[pyo3(get)]
    pub(super) index: usize,
}

/// Immutable snapshot of the joint at the time of the query.
#[pyclass(name = "JointInfo", module = "dynibo", frozen, eq)]
pub(super) struct PyJointInfo {
    #[pyo3(get)]
    name: String,
    #[pyo3(get)]
    joint_type: &'static str,
    #[pyo3(get)]
    dof_index: Option<usize>,
    #[pyo3(get)]
    origin: PyPose,
    #[pyo3(get)]
    axis: Option<Triple>,
    links: LinkTable,
    parent: usize,
    child: usize,
}

impl PartialEq for PyJointInfo {
    fn eq(&self, other: &Self) -> bool {
        self.links.same_model(&other.links)
            && self.parent == other.parent
            && self.child == other.child
            && self.name == other.name
            && self.joint_type == other.joint_type
            && self.dof_index == other.dof_index
            && self.origin == other.origin
            && self.axis == other.axis
    }
}

impl PyJointInfo {
    pub(super) fn new(info: JointInfo<'_>, links: &LinkTable) -> Self {
        Self {
            name: info.name.to_owned(),
            joint_type: match info.joint_type {
                JointType::Fixed => "fixed",
                JointType::Prismatic => "prismatic",
                JointType::Revolute => "revolute",
            },
            dof_index: info.dof_index,
            origin: PyPose::from_frame(&info.origin),
            axis: info.axis.map(|v| (v.x, v.y, v.z)),
            parent: links.index_of(info.parent).expect("joint parent"),
            child: links.index_of(info.child).expect("joint child"),
            links: links.clone(),
        }
    }
}

#[pymethods]
impl PyJointInfo {
    #[getter]
    fn parent(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        make_py_link_id(py, &self.links, self.parent)
    }

    #[getter]
    fn child(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        make_py_link_id(py, &self.links, self.child)
    }
}

/// Mass, center of mass, and a 3 x 3 tensor about that center in link axes.
#[pyclass(
    name = "LinkInertial",
    module = "dynibo",
    frozen,
    eq,
    skip_from_py_object
)]
#[derive(Clone, Copy, PartialEq)]
pub(super) struct PyLinkInertial(LinkInertial);

#[pymethods]
impl PyLinkInertial {
    #[new]
    fn new(mass: f64, center_of_mass: [f64; 3], inertia_at_com: [[f64; 3]; 3]) -> Self {
        Self(LinkInertial {
            mass,
            center_of_mass: center_of_mass.into(),
            inertia_at_com: Matrix3::from_fn(|i, j| inertia_at_com[i][j]),
        })
    }

    #[getter]
    fn mass(&self) -> f64 {
        self.0.mass
    }

    #[getter]
    fn center_of_mass(&self) -> Triple {
        let v = self.0.center_of_mass;
        (v.x, v.y, v.z)
    }

    #[getter]
    fn inertia_at_com(&self) -> (Triple, Triple, Triple) {
        let m = &self.0.inertia_at_com;
        let row = |i: usize| (m[(i, 0)], m[(i, 1)], m[(i, 2)]);
        (row(0), row(1), row(2))
    }
}

/// Independent editable parameters. Apply with robot.update_parameters().
#[pyclass(name = "ModelParameters", module = "dynibo")]
pub(super) struct PyModelParameters {
    pub(super) inner: ModelParameters,
    pub(super) links: LinkTable,
}

#[pymethods]
impl PyModelParameters {
    /// Create an independent candidate including all uncommitted edits.
    fn copy(&self) -> Self {
        Self {
            inner: self.inner.clone(),
            links: self.links.clone(),
        }
    }

    fn copy_from(slf: &Bound<'_, Self>, source: &Bound<'_, Self>) -> PyResult<()> {
        // Check identity before PyO3 borrows the same object twice.
        if slf.is(source) {
            return Ok(());
        }
        let source = source.try_borrow()?;
        slf.try_borrow_mut()?
            .inner
            .copy_from(&source.inner)
            .map_err(core_error)
    }

    #[getter]
    fn inertial_parameter_count(&self) -> usize {
        self.inner.inertial_parameter_count()
    }

    #[pyo3(signature = (out=None))]
    fn inertial_parameters<'py>(
        &self,
        py: Python<'py>,
        out: Option<Bound<'py, PyArray1<f64>>>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        // No robot lock or detached calculation. Write directly to the borrowed
        // NumPy slice. The core checks its exact length before any writes.
        let array =
            out.unwrap_or_else(|| PyArray1::zeros(py, self.inertial_parameter_count(), false));
        {
            let mut writable = array
                .try_readwrite()
                .map_err(|error| PyValueError::new_err(error.to_string()))?;
            let values = writable
                .as_slice_mut()
                .map_err(|_| PyValueError::new_err("out must be a contiguous float64 array"))?;
            self.inner.inertial_parameters(values).map_err(core_error)?;
        }
        Ok(array)
    }

    fn joint_origin(&self, joint: PyRef<'_, PyJointId>) -> PyResult<PyPose> {
        let frame = self.inner.joint_origin(joint.inner).map_err(core_error)?;
        Ok(PyPose::from_frame(&frame))
    }

    fn set_joint_origin(
        &mut self,
        joint: PyRef<'_, PyJointId>,
        origin: PyRef<'_, PyPose>,
    ) -> PyResult<()> {
        self.inner
            .set_joint_origin(joint.inner, origin.to_frame()?)
            .map_err(core_error)
    }

    fn joint_axis(&self, joint: PyRef<'_, PyJointId>) -> PyResult<Option<Triple>> {
        let axis = self.inner.joint_axis(joint.inner).map_err(core_error)?;
        Ok(axis.map(|v| (v.x, v.y, v.z)))
    }

    fn set_joint_axis(&mut self, joint: PyRef<'_, PyJointId>, axis: [f64; 3]) -> PyResult<()> {
        self.inner
            .set_joint_axis(joint.inner, axis.into())
            .map_err(core_error)
    }

    fn link_inertial(&self, py: Python<'_>, link: &Bound<'_, PyAny>) -> PyResult<PyLinkInertial> {
        let id = target_link(py, &self.links, link)?;
        self.inner
            .link_inertial(id)
            .map(PyLinkInertial)
            .map_err(core_error)
    }

    fn set_link_inertial(
        &mut self,
        py: Python<'_>,
        link: &Bound<'_, PyAny>,
        inertial: PyRef<'_, PyLinkInertial>,
    ) -> PyResult<()> {
        let id = target_link(py, &self.links, link)?;
        self.inner
            .set_link_inertial(id, inertial.0)
            .map_err(core_error)
    }
}
