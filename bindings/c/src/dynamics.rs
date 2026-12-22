//! C entry points for generalized forces, inertia, and accelerations.
use crate::boundary::{
    CResult, DyniboStatus, call, core_error, input_slice, invalid, output_slice,
    reject_byte_overlap, reject_output_overlap, required_ref,
};
use crate::handles::{
    DyniboFloatingRobot, DyniboFloatingWorkspace, DyniboRobot, DyniboWorkspace, fixed_parts,
    floating_parts, loads,
};
use crate::types::{DyniboBaseState, DyniboLoad, base_from_c};

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_mass_matrix(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (_, w) = unsafe { fixed_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q");
        let q = unsafe { input_slice(q, n, "q") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner.mass_matrix(q, out).map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_mass_matrix(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (_, w) = unsafe { floating_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q");
        let b = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner.mass_matrix(&b, q, out).map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_velocity_product_forces(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    qd: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (_, w) = unsafe { fixed_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd");
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .velocity_product_forces(q, qd, out)
            .map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_velocity_product_forces(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    qd: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (_, w) = unsafe { floating_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd");
        let b = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .velocity_product_forces(&b, q, qd, out)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_gravity(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    n: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { fixed_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q");
        let q = unsafe { input_slice(q, n, "q") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner.gravity(q, ls, out).map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_gravity(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    n: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { floating_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q");
        let b = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner.gravity(&b, q, ls, out).map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_inverse_dynamics(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    qd: *const f64,
    qdd: *const f64,
    n: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { fixed_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; qdd, n, "qdd");
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let qdd = unsafe { input_slice(qdd, n, "qdd") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .inverse_dynamics(q, qd, qdd, ls, out)
            .map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_inverse_dynamics(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    qd: *const f64,
    qdd: *const f64,
    n: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { floating_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; qdd, n, "qdd");
        let b = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let qdd = unsafe { input_slice(qdd, n, "qdd") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .inverse_dynamics(&b, q, qd, qdd, ls, out)
            .map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_forward_dynamics(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    qd: *const f64,
    n: usize,
    f: *const f64,
    fn_: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { fixed_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; f, fn_, "generalized_forces");
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let f = unsafe { input_slice(f, fn_, "generalized_forces") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .forward_dynamics(q, qd, f, ls, out)
            .map_err(core_error)
    })
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_forward_dynamics(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    qd: *const f64,
    n: usize,
    f: *const f64,
    fn_: usize,
    lp: *const DyniboLoad,
    ln: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        // SAFETY: The C caller supplies live handles and exclusive workspace access.
        let (r, w) = unsafe { floating_parts(r, w) }?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; f, fn_, "generalized_forces");
        let b = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let f = unsafe { input_slice(f, fn_, "generalized_forces") }?;
        // SAFETY: The C caller supplies a readable load array for this call.
        let ls = unsafe { loads(&r.link_ids, &mut w.loads, lp, ln) }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .forward_dynamics(&b, q, qd, f, ls, out)
            .map_err(core_error)
    })
}

fn validate_regressor_lengths(
    n: usize,
    on: usize,
    joints: usize,
    rows: usize,
    columns: usize,
) -> CResult<()> {
    if n != joints {
        return Err(invalid("wrong joint count"));
    }
    if rows.checked_mul(columns) != Some(on) || on > isize::MAX as usize / size_of::<f64>() {
        return Err(invalid("wrong regressor output length"));
    }
    Ok(())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_inverse_dynamics_regressor(
    r: *const DyniboRobot,
    w: *mut DyniboWorkspace,
    q: *const f64,
    qd: *const f64,
    qdd: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        let (_, w) = unsafe { fixed_parts(r, w) }?;
        validate_regressor_lengths(
            n,
            on,
            w.inner.joint_count(),
            w.inner.generalized_count(),
            w.inner.inertial_parameter_count(),
        )?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; qdd, n, "qdd");

        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let qdd = unsafe { input_slice(qdd, n, "qdd") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .inverse_dynamics_regressor(q, qd, qdd, out)
            .map_err(core_error)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn dynibo_floating_inverse_dynamics_regressor(
    r: *const DyniboFloatingRobot,
    w: *mut DyniboFloatingWorkspace,
    b: *const DyniboBaseState,
    q: *const f64,
    qd: *const f64,
    qdd: *const f64,
    n: usize,
    out: *mut f64,
    on: usize,
) -> DyniboStatus {
    call(|| {
        let (_, w) = unsafe { floating_parts(r, w) }?;
        validate_regressor_lengths(
            n,
            on,
            w.inner.joint_count(),
            w.inner.generalized_count(),
            w.inner.inertial_parameter_count(),
        )?;
        reject_output_overlap!(out, on; q, n, "q"; qd, n, "qd"; qdd, n, "qdd");
        reject_byte_overlap(
            b.cast(),
            size_of::<DyniboBaseState>(),
            "base",
            out.cast(),
            on * size_of::<f64>(),
        )?;
        let base = base_from_c(unsafe { required_ref(b, "base") }?)?;
        let q = unsafe { input_slice(q, n, "q") }?;
        let qd = unsafe { input_slice(qd, n, "qd") }?;
        let qdd = unsafe { input_slice(qdd, n, "qdd") }?;
        let out = unsafe { output_slice(out, on, "output") }?;
        w.inner
            .inverse_dynamics_regressor(&base, q, qd, qdd, out)
            .map_err(core_error)
    })
}
