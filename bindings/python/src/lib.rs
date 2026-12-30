//! Python module registration; implementation lives in the responsibility modules.
#![cfg_attr(coverage_nightly, feature(coverage_attribute))]
mod arrays;
mod calculation;
mod errors;
mod floating_robot;
mod loads;
mod parameters;
mod reduced;
mod robot;
mod values;

#[cfg(test)]
#[cfg_attr(coverage_nightly, coverage(off))]
mod tests;

use errors::{DyniboError, ModelError, PanicError, SolverError};
use floating_robot::PyFloatingRobot;
use loads::{PyLoad, PyLoadBuffer, PyModelTag};
use pyo3::{prelude::*, types::PyModule};
use robot::PyRobot;
use values::{PyBaseState, PyIkOptions, PyPose, PyTwist};

#[pymodule]
fn _dynibo(py: Python<'_>, module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyPose>()?;
    module.add_class::<PyTwist>()?;
    module.add_class::<PyBaseState>()?;
    module.add_class::<PyModelTag>()?;
    module.add_class::<PyLoad>()?;
    module.add_class::<PyLoadBuffer>()?;
    module.add_class::<PyIkOptions>()?;
    module.add_class::<parameters::PyJointId>()?;
    module.add_class::<parameters::PyJointInfo>()?;
    module.add_class::<parameters::PyLinkInertial>()?;
    module.add_class::<parameters::PyModelParameters>()?;
    module.add_class::<PyRobot>()?;
    module.add_class::<reduced::PyReducedRobot>()?;
    module.add_class::<reduced::PyReducedFloatingRobot>()?;
    module.add_class::<PyFloatingRobot>()?;
    module.add("DyniboError", py.get_type::<DyniboError>())?;
    module.add("ModelError", py.get_type::<ModelError>())?;
    module.add("SolverError", py.get_type::<SolverError>())?;
    module.add("PanicError", py.get_type::<PanicError>())?;
    module.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
