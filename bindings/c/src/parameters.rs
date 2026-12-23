//! Model-scoped candidates and workspace-local parameter updates.
use crate::boundary::{
    CResult, DyniboStatus, call, core_error, create_handle, invalid, output_slice, required_mut,
    required_ref, write_output,
};
use crate::handles::{
    DyniboFloatingRobot, DyniboFloatingWorkspace, DyniboRobot, DyniboWorkspace, link, utf8,
};
use crate::types::{DyniboPose, frame_from_pose, pose_from_frame};
use dynibo::{JointId, JointInfo, JointType, LinkInertial, ModelParameters, RobotModel};
use dynibo_binding_support::LinkTable;
use nalgebra::Matrix3;
use std::{ffi::c_char, ptr};

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DyniboJointType {
    Fixed = 0,
    Revolute = 1,
    Prismatic = 2,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct DyniboJointInfo {
    pub name: *const c_char,
    pub name_len: usize,
    pub joint_type: DyniboJointType,
    pub parent: usize,
    pub child: usize,
    pub dof_index: usize,
    pub origin: DyniboPose,
    pub axis: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct DyniboLinkInertial {
    pub mass: f64,
    pub center_of_mass: [f64; 3],
    pub inertia_at_com: [f64; 9],
}

#[derive(Clone)]
pub struct DyniboModelParameters {
    inner: ModelParameters,
    links: LinkTable,
    joints: Box<[JointId]>,
}

impl DyniboModelParameters {
    fn new(model: &RobotModel, links: &LinkTable, inner: ModelParameters) -> Self {
        let joints = (0..model.model_joint_count())
            .map(|i| model.joint_id_at(i).expect("enumerated joint"))
            .collect();
        Self {
            inner,
            links: links.clone(),
            joints,
        }
    }
    fn joint(&self, index: usize) -> CResult<JointId> {
        self.joints
            .get(index)
            .copied()
            .ok_or_else(|| core_error(dynibo::Error::InvalidJointId))
    }
}

fn joint_index(model: &RobotModel, links: &LinkTable, name: &str) -> CResult<usize> {
    let id = model.joint_id(name).map_err(core_error)?;
    let info = model.joint_info(id).expect("joint from this model");
    Ok(links.index_of(info.child).expect("child belongs to model") - 1)
}

fn joint_info(links: &LinkTable, name: &str, info: JointInfo<'_>) -> DyniboJointInfo {
    DyniboJointInfo {
        name: name.as_ptr().cast(),
        name_len: name.len(),
        joint_type: match info.joint_type {
            JointType::Fixed => DyniboJointType::Fixed,
            JointType::Prismatic => DyniboJointType::Prismatic,
            JointType::Revolute => DyniboJointType::Revolute,
        },
        parent: links
            .index_of(info.parent)
            .expect("parent belongs to model"),
        child: links.index_of(info.child).expect("child belongs to model"),
        dof_index: info.dof_index.unwrap_or(usize::MAX),
        origin: pose_from_frame(&info.origin),
        axis: info.axis.unwrap_or_default().into(),
    }
}

unsafe fn inertial_output<'a>(out: *mut f64, n: usize, expected: usize) -> CResult<&'a mut [f64]> {
    if n != expected {
        return Err(core_error(dynibo::Error::WrongSliceLength {
            slice: "inertial parameters",
            expected,
            actual: n,
        }));
    }
    unsafe { output_slice(out, n, "output") }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_robot_model_joint_count(r: *const DyniboRobot) -> usize {
    unsafe { r.as_ref() }.map_or(0, |r| r.inner.model_joint_count())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_robot_inertial_parameter_count(r: *const DyniboRobot) -> usize {
    unsafe { r.as_ref() }.map_or(0, |r| r.inner.inertial_parameter_count())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_robot_joint_id(
    r: *const DyniboRobot,
    name: *const c_char,
    out: *mut usize,
) -> DyniboStatus {
    call(|| {
        let r = unsafe { required_ref(r, "robot") }?;
        let index = joint_index(&r.inner, &r.link_ids, unsafe { utf8(name, "name") }?)?;
        unsafe { write_output(out, index) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_joint_info(
    r: *const DyniboRobot,
    w: *const DyniboWorkspace,
    index: usize,
    out: *mut DyniboJointInfo,
) -> DyniboStatus {
    call(|| {
        let r = unsafe { required_ref(r, "robot") }?;
        let w = unsafe { required_ref(w, "workspace") }?;
        let id = r.inner.joint_id_at(index).map_err(core_error)?;
        let current = w.inner.joint_info(id).map_err(core_error)?;
        // Workspace edits may detach the model. Borrow the name from the robot.
        let name = r.inner.joint_info(id).expect("joint from this robot").name;
        let info = joint_info(&r.link_ids, name, current);
        unsafe { write_output(out, info) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_create(
    r: *const DyniboRobot,
    w: *const DyniboWorkspace,
    out: *mut *mut DyniboModelParameters,
) -> DyniboStatus {
    let create = || {
        let r = unsafe { required_ref(r, "robot") }?;
        let w = unsafe { required_ref(w, "workspace") }?;
        if r.inner.root_link_id() != w.inner.root_link_id() {
            return Err(invalid("workspace does not belong to this robot model"));
        }
        Ok(DyniboModelParameters::new(
            &r.inner,
            &r.link_ids,
            w.inner.parameters(),
        ))
    };
    unsafe { create_handle(out, create) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_workspace_inertial_parameters(
    w: *const DyniboWorkspace,
    out: *mut f64,
    n: usize,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_ref(w, "workspace") }?;
        let out = unsafe { inertial_output(out, n, w.inner.inertial_parameter_count()) }?;
        w.inner.inertial_parameters(out).map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_workspace_update_parameters(
    w: *mut DyniboWorkspace,
    parameters: *const DyniboModelParameters,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_mut(w, "workspace") }?;
        let parameters = unsafe { required_ref(parameters, "parameters") }?;
        w.inner
            .update_parameters(&parameters.inner)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_workspace_try_update_parameters_in_place(
    w: *mut DyniboWorkspace,
    parameters: *const DyniboModelParameters,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_mut(w, "workspace") }?;
        let parameters = unsafe { required_ref(parameters, "parameters") }?;
        w.inner
            .try_update_parameters_in_place(&parameters.inner)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_robot_model_joint_count(
    r: *const DyniboFloatingRobot,
) -> usize {
    unsafe { r.as_ref() }.map_or(0, |r| r.inner.model_joint_count())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_robot_inertial_parameter_count(
    r: *const DyniboFloatingRobot,
) -> usize {
    unsafe { r.as_ref() }.map_or(0, |r| r.inner.inertial_parameter_count())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_robot_joint_id(
    r: *const DyniboFloatingRobot,
    name: *const c_char,
    out: *mut usize,
) -> DyniboStatus {
    call(|| {
        let r = unsafe { required_ref(r, "robot") }?;
        let index = joint_index(&r.inner, &r.link_ids, unsafe { utf8(name, "name") }?)?;
        unsafe { write_output(out, index) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_joint_info(
    r: *const DyniboFloatingRobot,
    w: *const DyniboFloatingWorkspace,
    index: usize,
    out: *mut DyniboJointInfo,
) -> DyniboStatus {
    call(|| {
        let r = unsafe { required_ref(r, "robot") }?;
        let w = unsafe { required_ref(w, "workspace") }?;
        let id = r.inner.joint_id_at(index).map_err(core_error)?;
        let current = w.inner.joint_info(id).map_err(core_error)?;
        // Workspace edits may detach the model. Borrow the name from the robot.
        let name = r.inner.joint_info(id).expect("joint from this robot").name;
        let info = joint_info(&r.link_ids, name, current);
        unsafe { write_output(out, info) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_parameters_create(
    r: *const DyniboFloatingRobot,
    w: *const DyniboFloatingWorkspace,
    out: *mut *mut DyniboModelParameters,
) -> DyniboStatus {
    let create = || {
        let r = unsafe { required_ref(r, "robot") }?;
        let w = unsafe { required_ref(w, "workspace") }?;
        if r.inner.root_link_id() != w.inner.root_link_id() {
            return Err(invalid("workspace does not belong to this robot model"));
        }
        Ok(DyniboModelParameters::new(
            &r.inner,
            &r.link_ids,
            w.inner.parameters(),
        ))
    };
    unsafe { create_handle(out, create) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_workspace_inertial_parameters(
    w: *const DyniboFloatingWorkspace,
    out: *mut f64,
    n: usize,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_ref(w, "workspace") }?;
        let out = unsafe { inertial_output(out, n, w.inner.inertial_parameter_count()) }?;
        w.inner.inertial_parameters(out).map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_workspace_update_parameters(
    w: *mut DyniboFloatingWorkspace,
    parameters: *const DyniboModelParameters,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_mut(w, "workspace") }?;
        let parameters = unsafe { required_ref(parameters, "parameters") }?;
        w.inner
            .update_parameters(&parameters.inner)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_workspace_try_update_parameters_in_place(
    w: *mut DyniboFloatingWorkspace,
    parameters: *const DyniboModelParameters,
) -> DyniboStatus {
    call(|| {
        let w = unsafe { required_mut(w, "workspace") }?;
        let parameters = unsafe { required_ref(parameters, "parameters") }?;
        w.inner
            .try_update_parameters_in_place(&parameters.inner)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_clone(
    source: *const DyniboModelParameters,
    out: *mut *mut DyniboModelParameters,
) -> DyniboStatus {
    let create = || unsafe { required_ref(source, "source") }.cloned();
    unsafe { create_handle(out, create) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_destroy(p: *mut DyniboModelParameters) {
    if !p.is_null() {
        drop(unsafe { Box::from_raw(p) });
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_copy_from(
    p: *mut DyniboModelParameters,
    source: *const DyniboModelParameters,
) -> DyniboStatus {
    call(|| {
        let target = unsafe { required_mut(p, "parameters") }?;
        if ptr::eq(p, source) {
            return Ok(());
        }
        let source = unsafe { required_ref(source, "source") }?;
        target.inner.copy_from(&source.inner).map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_inertial_parameter_count(
    p: *const DyniboModelParameters,
) -> usize {
    unsafe { p.as_ref() }.map_or(0, |p| p.inner.inertial_parameter_count())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_inertial_parameters(
    p: *const DyniboModelParameters,
    out: *mut f64,
    n: usize,
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_ref(p, "parameters") }?;
        let out = unsafe { inertial_output(out, n, p.inner.inertial_parameter_count()) }?;
        p.inner.inertial_parameters(out).map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_joint_origin(
    p: *const DyniboModelParameters,
    index: usize,
    out: *mut DyniboPose,
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_ref(p, "parameters") }?;
        let frame = p.inner.joint_origin(p.joint(index)?).map_err(core_error)?;
        unsafe { write_output(out, pose_from_frame(&frame)) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_set_joint_origin(
    p: *mut DyniboModelParameters,
    index: usize,
    origin: *const DyniboPose,
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_mut(p, "parameters") }?;
        let frame = frame_from_pose(unsafe { required_ref(origin, "origin") }?)?;
        p.inner
            .set_joint_origin(p.joint(index)?, frame)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_joint_axis(
    p: *const DyniboModelParameters,
    index: usize,
    out: *mut [f64; 3],
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_ref(p, "parameters") }?;
        let axis = p.inner.joint_axis(p.joint(index)?).map_err(core_error)?;
        unsafe { write_output(out, axis.unwrap_or_default().into()) }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_set_joint_axis(
    p: *mut DyniboModelParameters,
    index: usize,
    axis: *const [f64; 3],
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_mut(p, "parameters") }?;
        let value = *unsafe { required_ref(axis, "axis") }?;
        p.inner
            .set_joint_axis(p.joint(index)?, value.into())
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_link_inertial(
    p: *const DyniboModelParameters,
    index: usize,
    out: *mut DyniboLinkInertial,
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_ref(p, "parameters") }?;
        let value = p
            .inner
            .link_inertial(link(&p.links, index)?)
            .map_err(core_error)?;
        let mut inertia_at_com = [0.; 9];
        inertia_at_com.copy_from_slice(value.inertia_at_com.as_slice());
        unsafe {
            write_output(
                out,
                DyniboLinkInertial {
                    mass: value.mass,
                    center_of_mass: value.center_of_mass.into(),
                    inertia_at_com,
                },
            )
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_parameters_set_link_inertial(
    p: *mut DyniboModelParameters,
    index: usize,
    input: *const DyniboLinkInertial,
) -> DyniboStatus {
    call(|| {
        let p = unsafe { required_mut(p, "parameters") }?;
        let value = unsafe { required_ref(input, "inertial") }?;
        p.inner
            .set_link_inertial(
                link(&p.links, index)?,
                LinkInertial {
                    mass: value.mass,
                    center_of_mass: value.center_of_mass.into(),
                    inertia_at_com: Matrix3::from_column_slice(&value.inertia_at_com),
                },
            )
            .map_err(core_error)
    })
}
