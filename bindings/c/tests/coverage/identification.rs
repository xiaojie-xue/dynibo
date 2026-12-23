use super::*;
use DyniboStatus::{InvalidArgument, ModelError, Ok};
use std::mem::MaybeUninit;

fn fixture_xml() -> CString {
    let xml = include_str!("../../../../tests/data/floating_arm.urdf");
    CString::new(xml.replace(
        "</robot>",
        r#"
        <link name="tip"/>
        <joint name="mount" type="fixed"><parent link="tool"/><child link="tip"/></joint>
        </robot>"#,
    ))
    .unwrap()
}

#[test]
fn cloned_candidate_retains_edits_and_scope_after_source_destruction() {
    unsafe {
        let handles = Handles::new();
        let mut source = ptr::null_mut();
        let mut trial = ptr::null_mut();
        assert_eq!(
            dynibo_parameters_create(handles.fixed, handles.fixed_workspace, &mut source),
            Ok
        );
        assert_eq!(
            dynibo_parameters_clone(source, ptr::null_mut()),
            InvalidArgument
        );
        assert_eq!(
            dynibo_parameters_clone(ptr::null(), &mut trial),
            InvalidArgument
        );
        assert!(trial.is_null());
        assert_eq!(
            dynibo_parameters_set_joint_axis(source, 0, &[1., 0., 0.]),
            Ok
        );
        assert_eq!(dynibo_parameters_clone(source, &mut trial), Ok);
        assert_ne!(trial, source);
        assert_eq!(
            dynibo_parameters_set_joint_axis(source, 0, &[0., 1., 0.]),
            Ok
        );
        dynibo_parameters_destroy(source);
        let mut axis = [0.; 3];
        assert_eq!(dynibo_parameters_joint_axis(trial, 0, &mut axis), Ok);
        assert_eq!(axis, [1., 0., 0.]);
        assert_eq!(
            dynibo_workspace_update_parameters(handles.fixed_workspace, trial),
            Ok
        );
        drop(handles);
        let mut saved = ptr::null_mut();
        assert_eq!(dynibo_parameters_clone(trial, &mut saved), Ok);
        dynibo_parameters_destroy(trial);
        assert_eq!(dynibo_parameters_joint_axis(saved, 0, &mut axis), Ok);
        assert_eq!(axis, [1., 0., 0.]);
        dynibo_parameters_destroy(saved);
    }
}

#[test]
fn candidates_detach_only_the_updated_workspace() {
    unsafe {
        let mut r = ptr::null_mut();
        assert_eq!(
            dynibo_robot_from_urdf_str(fixture_xml().as_ptr(), &mut r),
            Ok
        );
        let (mut w, mut sibling) = (ptr::null_mut(), ptr::null_mut());
        assert_eq!(dynibo_workspace_create(r, &mut w), Ok);
        assert_eq!(dynibo_workspace_create(r, &mut sibling), Ok);
        assert_eq!(dynibo_robot_model_joint_count(r), 3);
        assert_eq!(dynibo_robot_inertial_parameter_count(r), 40);
        let other = Handles::new();
        let foreign = other.fixed_workspace;
        let mut p = ptr::null_mut();
        assert_eq!(
            dynibo_parameters_create(r, foreign, &mut p),
            InvalidArgument
        );
        assert!(p.is_null());
        assert_eq!(dynibo_parameters_create(r, w, &mut p), Ok);
        let mut saved = ptr::null_mut();
        assert_eq!(dynibo_parameters_create(r, w, &mut saved), Ok);
        assert_eq!(dynibo_parameters_inertial_parameter_count(p), 40);
        assert_eq!(dynibo_parameters_copy_from(p, p), Ok);
        assert_eq!(
            dynibo_workspace_update_parameters(foreign, p),
            InvalidArgument
        );
        assert_eq!(
            dynibo_workspace_try_update_parameters_in_place(w, p),
            InvalidArgument
        );
        let mut joint = 0;
        assert_eq!(dynibo_robot_joint_id(r, c"mount".as_ptr(), &mut joint), Ok);
        let mut info = MaybeUninit::uninit();
        assert_eq!(dynibo_joint_info(r, w, joint, info.as_mut_ptr()), Ok);
        let info = info.assume_init();
        assert_eq!(
            (info.joint_type, info.dof_index, info.parent, info.child),
            (DyniboJointType::Fixed, usize::MAX, 2, 3)
        );
        let mut origin = DyniboPose::default();
        assert_eq!(dynibo_parameters_joint_origin(p, joint, &mut origin), Ok);
        origin.translation[2] = 0.35;
        assert_eq!(dynibo_parameters_set_joint_origin(p, joint, &origin), Ok);
        let mut axis = [0.; 3];
        assert_eq!(dynibo_parameters_joint_axis(p, joint, &mut axis), Ok);
        assert_eq!(axis, [0.; 3]);
        assert_eq!(
            dynibo_parameters_set_joint_axis(p, joint, &[1., 0., 0.]),
            ModelError
        );
        assert_eq!(dynibo_parameters_set_joint_axis(p, 0, &[0., 2., 0.]), Ok);
        assert_eq!(dynibo_parameters_joint_axis(p, 0, &mut axis), Ok);
        assert_eq!(axis, [0., 1., 0.]);
        assert_eq!(
            dynibo_parameters_joint_axis(p, 99, &mut axis),
            InvalidArgument
        );
        assert_eq!(
            dynibo_parameters_joint_axis(p, 0, ptr::null_mut()),
            InvalidArgument
        );
        let mut value = DyniboLinkInertial::default();
        assert_eq!(dynibo_parameters_link_inertial(p, 1, &mut value), Ok);
        value.mass += 1.;
        assert_eq!(dynibo_parameters_set_link_inertial(p, 1, &value), Ok);
        let mut pi = [0.; 40];
        assert_eq!(
            dynibo_parameters_inertial_parameters(p, pi.as_mut_ptr(), 39),
            InvalidArgument
        );
        assert_eq!(
            dynibo_parameters_inertial_parameters(p, pi.as_mut_ptr(), 40),
            Ok
        );
        assert_eq!(pi[10], value.mass);
        assert_eq!(dynibo_workspace_update_parameters(w, p), Ok);
        assert_eq!(
            std::slice::from_raw_parts(info.name.cast::<u8>(), info.name_len),
            b"mount"
        );
        let mut updated = info;
        assert_eq!(dynibo_joint_info(r, w, joint, &mut updated), Ok);
        assert_eq!(updated.origin.translation, origin.translation);
        let mut actual = [0.; 40];
        assert_eq!(
            dynibo_workspace_inertial_parameters(w, actual.as_mut_ptr(), 40),
            Ok
        );
        assert_eq!(actual, pi);
        assert_eq!(
            dynibo_workspace_inertial_parameters(sibling, actual.as_mut_ptr(), 40),
            Ok
        );
        assert_ne!(actual, pi);
        assert_eq!(dynibo_parameters_copy_from(p, saved), Ok);
        assert_eq!(dynibo_workspace_try_update_parameters_in_place(w, p), Ok);
        assert_eq!(
            dynibo_workspace_inertial_parameters(w, pi.as_mut_ptr(), 40),
            Ok
        );
        assert_eq!(actual, pi);

        dynibo_workspace_destroy(sibling);
        dynibo_workspace_destroy(w);
        dynibo_robot_destroy(r);
        assert_eq!(dynibo_parameters_joint_origin(p, joint, &mut origin), Ok);
        dynibo_parameters_destroy(p);
        dynibo_parameters_destroy(saved);
        dynibo_parameters_destroy(ptr::null_mut());
    }
}

#[test]
fn floating_geometry_and_root_validation() {
    unsafe {
        let mut r = ptr::null_mut();
        assert_eq!(
            dynibo_floating_robot_from_urdf_str(fixture_xml().as_ptr(), &mut r),
            Ok
        );
        let mut w = ptr::null_mut();
        assert_eq!(dynibo_floating_workspace_create(r, &mut w), Ok);
        assert_eq!(dynibo_floating_robot_model_joint_count(r), 3);
        let mut joint = 0;
        assert_eq!(
            dynibo_floating_robot_joint_id(r, c"slider".as_ptr(), &mut joint),
            Ok
        );
        let mut info = MaybeUninit::uninit();
        assert_eq!(
            dynibo_floating_joint_info(r, w, joint, info.as_mut_ptr()),
            Ok
        );
        assert_eq!(info.assume_init().joint_type, DyniboJointType::Prismatic);
        assert_eq!(dynibo_floating_joint_info(r, w, 0, info.as_mut_ptr()), Ok);
        assert_eq!(info.assume_init().joint_type, DyniboJointType::Revolute);
        let other = Handles::new();
        let foreign = other.floating_workspace;
        let mut p = ptr::null_mut();
        assert_eq!(
            dynibo_floating_parameters_create(r, foreign, &mut p),
            InvalidArgument
        );
        assert_eq!(dynibo_floating_parameters_create(r, w, &mut p), Ok);
        assert_eq!(
            dynibo_parameters_set_link_inertial(p, 0, &DyniboLinkInertial::default()),
            Ok
        );
        assert_eq!(
            dynibo_floating_workspace_update_parameters(w, p),
            ModelError
        );
        let mut pi = [0.; 40];
        assert_eq!(
            dynibo_floating_workspace_inertial_parameters(w, pi.as_mut_ptr(), 40),
            Ok
        );
        assert!(pi[0] > 0.);
        dynibo_parameters_destroy(p);

        dynibo_floating_workspace_destroy(w);
        dynibo_floating_robot_destroy(r);
    }
}

#[test]
fn bad_lengths_and_overlap_are_rejected_before_writing() {
    unsafe {
        let handles = Handles::new();
        let (r, w) = (handles.fixed, handles.fixed_workspace);
        let q = [0.; 4];
        let mut y = [12.; 200];
        for (n, on) in [(3, 200), (4, 199), (4, usize::MAX)] {
            assert_eq!(
                dynibo_inverse_dynamics_regressor(
                    r,
                    w,
                    q.as_ptr(),
                    q.as_ptr(),
                    q.as_ptr(),
                    n,
                    y.as_mut_ptr(),
                    on
                ),
                InvalidArgument
            );
        }
        assert_eq!(
            dynibo_inverse_dynamics_regressor(
                r,
                w,
                q.as_ptr(),
                y.as_ptr().add(1),
                q.as_ptr(),
                4,
                y.as_mut_ptr(),
                200
            ),
            InvalidArgument
        );
        assert_eq!(y, [12.; 200]);

        let (r, w) = (handles.floating, handles.floating_workspace);
        let mut y = [12.; 500];
        assert_eq!(
            dynibo_floating_inverse_dynamics_regressor(
                r,
                w,
                y.as_ptr().cast(),
                q.as_ptr(),
                q.as_ptr(),
                q.as_ptr(),
                4,
                y.as_mut_ptr(),
                500
            ),
            InvalidArgument
        );
        assert_eq!(y, [12.; 500]);
    }
}

#[test]
fn invalid_parameter_arguments_are_recoverable() {
    let h = Handles::new();
    let other = Handles::new();
    let mut id = 0;
    let mut p = ptr::null_mut();
    let mut info = MaybeUninit::uninit();
    let mut origin = DyniboPose::default();
    let mut inertia = DyniboLinkInertial::default();
    let mut pi = [0.; 50];
    let mut axis = [1., 0., 0.];
    let bad_pose = DyniboPose {
        rotation_xyzw: [0.; 4],
        ..origin
    };
    let name = c"unknown".as_ptr();
    use ptr::{null, null_mut};
    unsafe {
        assert_eq!(
            dynibo_robot_from_urdf_str(null(), &mut null_mut()),
            InvalidArgument
        );
        assert_eq!(
            dynibo_floating_robot_from_urdf_str(null(), &mut null_mut()),
            InvalidArgument
        );
        // Both robot families must reject the same invalid handle combinations.
        macro_rules! check_handles {
            ($r:expr, $w:expr, $foreign:expr, $id:ident, $info:ident,
             $create:ident, $export:ident, $update:ident, $in_place:ident) => {{
                let (r, w) = ($r, $w);
                assert_eq!($id(null(), name, &mut id), InvalidArgument);
                assert_eq!($id(r, null(), &mut id), InvalidArgument);
                assert_eq!($id(r, name, &mut id), InvalidArgument);
                let out = info.as_mut_ptr();
                assert_eq!($info(null(), w, 0, out), InvalidArgument);
                assert_eq!($info(r, null(), 0, out), InvalidArgument);
                assert_eq!($info(r, w, 99, out), InvalidArgument);
                assert_eq!($info(r, $foreign, 0, out), InvalidArgument);
                assert_eq!($create(r, w, null_mut()), InvalidArgument);
                assert_eq!($create(null(), w, &mut p), InvalidArgument);
                assert_eq!($create(r, null(), &mut p), InvalidArgument);
                assert!(p.is_null());
                assert_eq!($export(null(), pi.as_mut_ptr(), 50), InvalidArgument);
                assert_eq!($export(w, null_mut(), 50), InvalidArgument);
                for update in [$update, $in_place] {
                    assert_eq!(update(null_mut(), null()), InvalidArgument);
                    assert_eq!(update(w, null()), InvalidArgument);
                }
            }};
        }
        check_handles!(
            h.fixed,
            h.fixed_workspace,
            other.fixed_workspace,
            dynibo_robot_joint_id,
            dynibo_joint_info,
            dynibo_parameters_create,
            dynibo_workspace_inertial_parameters,
            dynibo_workspace_update_parameters,
            dynibo_workspace_try_update_parameters_in_place
        );
        check_handles!(
            h.floating,
            h.floating_workspace,
            other.floating_workspace,
            dynibo_floating_robot_joint_id,
            dynibo_floating_joint_info,
            dynibo_floating_parameters_create,
            dynibo_floating_workspace_inertial_parameters,
            dynibo_floating_workspace_update_parameters,
            dynibo_floating_workspace_try_update_parameters_in_place
        );
        assert_eq!(
            dynibo_parameters_create(h.fixed, h.fixed_workspace, &mut p),
            Ok
        );
        for status in [
            dynibo_parameters_copy_from(null_mut(), p),
            dynibo_parameters_copy_from(p, null()),
            dynibo_parameters_inertial_parameters(null(), pi.as_mut_ptr(), 50),
            dynibo_parameters_joint_origin(null(), 0, &mut origin),
            dynibo_parameters_joint_origin(p, 99, &mut origin),
            dynibo_parameters_set_joint_origin(null_mut(), 0, &origin),
            dynibo_parameters_set_joint_origin(p, 0, null()),
            dynibo_parameters_set_joint_origin(p, 99, &origin),
            dynibo_parameters_set_joint_origin(p, 0, &bad_pose),
            dynibo_parameters_joint_axis(null(), 0, &mut axis),
            dynibo_parameters_set_joint_axis(null_mut(), 0, &axis),
            dynibo_parameters_set_joint_axis(p, 0, null()),
            dynibo_parameters_set_joint_axis(p, 99, &axis),
            dynibo_parameters_link_inertial(null(), 0, &mut inertia),
            dynibo_parameters_link_inertial(p, 99, &mut inertia),
            dynibo_parameters_set_link_inertial(null_mut(), 0, &inertia),
            dynibo_parameters_set_link_inertial(p, 0, null()),
            dynibo_parameters_set_link_inertial(p, 99, &inertia),
        ] {
            assert_eq!(status, InvalidArgument);
        }
        assert_eq!(
            dynibo_parameters_inertial_parameters(p, pi.as_mut_ptr(), 50),
            Ok
        );
        assert_eq!(pi[0], 1.);
        dynibo_parameters_destroy(p);
    }
}

#[test]
fn regressors_reject_null_buffers_and_invalid_base() {
    let h = Handles::new();
    let q = [0.; 4];
    let base = DyniboBaseState::default();
    let mut bad = base;
    bad.frame.rotation_xyzw = [0.; 4];
    let mut y = [7.; 500];
    unsafe {
        for missing in 0..5 {
            let input = |i| {
                if missing == i {
                    ptr::null()
                } else {
                    q.as_ptr()
                }
            };
            let out = if missing == 3 {
                ptr::null_mut()
            } else {
                y.as_mut_ptr()
            };
            let fixed = if missing == 4 { ptr::null() } else { h.fixed };
            let floating = if missing == 4 {
                ptr::null()
            } else {
                h.floating
            };
            assert_eq!(
                dynibo_inverse_dynamics_regressor(
                    fixed,
                    h.fixed_workspace,
                    input(0),
                    input(1),
                    input(2),
                    4,
                    out,
                    200
                ),
                InvalidArgument
            );
            assert_eq!(
                dynibo_floating_inverse_dynamics_regressor(
                    floating,
                    h.floating_workspace,
                    &base,
                    input(0),
                    input(1),
                    input(2),
                    4,
                    out,
                    500
                ),
                InvalidArgument
            );
        }
        for (b, len) in [(ptr::null(), 500), (&bad, 500), (&base, 499)] {
            assert_eq!(
                dynibo_floating_inverse_dynamics_regressor(
                    h.floating,
                    h.floating_workspace,
                    b,
                    q.as_ptr(),
                    q.as_ptr(),
                    q.as_ptr(),
                    4,
                    y.as_mut_ptr(),
                    len
                ),
                InvalidArgument
            );
        }
        assert_eq!(y, [7.; 500]);
    }
}
