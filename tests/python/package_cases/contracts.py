from __future__ import annotations

import unittest
import dynibo
import numpy as np

from .support import URDF, reference, motion_base


class BindingContractTests(unittest.TestCase):
    def test_array_copy_failures_preserve_outputs_and_allow_recovery(self) -> None:
        class StridedCopy(np.ndarray):
            def __array_finalize__(self, source):
                if getattr(source, "strided_copy", False):
                    self.strides = (0,)

        q, qd, qdd = (np.asarray(reference(key)) for key in ("q", "qd", "qdd"))
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                target = robot.link_id("test_link_4")
                forces = robot.inverse_dynamics(*prefix, q, qd, qdd)
                calls = {
                    "forward_kinematics_all": (q,),
                    "forward_kinematics": (q, target),
                    "forward_velocity_kinematics": (q, qd, target),
                    "forward_acceleration_kinematics": (q, qd, qdd, target),
                    "jacobian": (q, target),
                    "jacobian_derivative": (q, qd, target),
                    "mass_matrix": (q,),
                    "gravity": (q,),
                    "velocity_product_forces": (q, qd),
                    "inverse_dynamics": (q, qd, qdd),
                    "inverse_dynamics_regressor": (q, qd, qdd),
                    "forward_dynamics": (q, qd, forces),
                }
                if robot_type is dynibo.Robot:
                    calls["inverse_kinematics"] = (
                        q, target, robot.forward_kinematics(q, target),
                    )
                for name, args in calls.items():
                    method = getattr(robot, name)
                    expected = method(*prefix, *args)
                    for index, value in enumerate(args):
                        if not isinstance(value, np.ndarray):
                            continue
                        with self.subTest(
                            robot=robot_type.__name__, operation=name, argument=index,
                        ):
                            invalid = np.repeat(value, 2)[::2].view(StridedCopy)
                            invalid.strided_copy = True
                            adapted = args[:index] + (invalid,) + args[index + 1:]
                            kwargs = {}
                            if isinstance(expected, np.ndarray):
                                out = np.full_like(expected, 123.0)
                                kwargs["out"] = out
                            with self.assertRaisesRegex(ValueError, "not contiguous"):
                                method(*prefix, *adapted, **kwargs)
                            if kwargs:
                                np.testing.assert_array_equal(out, 123.0)
                            recovered = method(*prefix, *args, **kwargs)
                            if kwargs:
                                self.assertIs(recovered, out)
                                np.testing.assert_allclose(
                                    recovered, expected, atol=1.0e-11, rtol=1.0e-10,
                                )
                            else:
                                self.assertEqual(recovered, expected)

    def test_byte_strides_and_unaligned_inputs_match_contiguous_copies(self) -> None:
        def layouts(values):
            for name, stride, offset in (
                ("byte_stride", 9, 0),
                ("negative_byte_stride", -9, 9 * (len(values) - 1)),
                ("unaligned", 8, 1),
                ("negative_stride", -8, 8 * (len(values) - 1)),
            ):
                size = offset + 8 + max(0, stride * (len(values) - 1))
                array = np.ndarray(
                    (len(values),), dtype=np.float64,
                    buffer=bytearray(size), offset=offset, strides=(stride,),
                )
                array[:] = values
                yield name, array

        def numbers(value):
            if isinstance(value, dynibo.Pose):
                return value.translation + value.rotation_xyzw
            if isinstance(value, dynibo.Twist):
                return value.angular + value.linear
            return value

        q, qd, qdd = (np.asarray(reference(key)) for key in ("q", "qd", "qdd"))
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                target = robot.link_id("test_link_4")
                forces = robot.inverse_dynamics(*prefix, q, qd, qdd)
                calls = {
                    "forward_kinematics_all": (q,),
                    "forward_kinematics": (q, target),
                    "forward_velocity_kinematics": (q, qd, target),
                    "forward_acceleration_kinematics": (q, qd, qdd, target),
                    "jacobian": (q, target),
                    "jacobian_derivative": (q, qd, target),
                    "mass_matrix": (q,),
                    "gravity": (q,),
                    "velocity_product_forces": (q, qd),
                    "inverse_dynamics": (q, qd, qdd),
                    "inverse_dynamics_regressor": (q, qd, qdd),
                    "forward_dynamics": (q, qd, forces),
                }
                if robot_type is dynibo.Robot:
                    calls["inverse_kinematics"] = (
                        q, target, robot.forward_kinematics(q, target),
                    )
                for name, args in calls.items():
                    method = getattr(robot, name)
                    expected = numbers(method(*prefix, *args))
                    for index, value in enumerate(args):
                        if not isinstance(value, np.ndarray):
                            continue
                        for layout, array in layouts(value):
                            with self.subTest(
                                robot=robot_type.__name__, operation=name,
                                argument=index, layout=layout,
                            ):
                                adapted = args[:index] + (array,) + args[index + 1:]
                                np.testing.assert_allclose(
                                    numbers(method(*prefix, *adapted)), expected,
                                    atol=1.0e-11, rtol=1.0e-10,
                                )

    def test_finite_overflow_reports_solver_error_and_recovers(self) -> None:
        q = np.zeros(4)
        huge_velocity = np.full(4, 1.0e308)
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                out = np.empty(robot.generalized_count)
                expected = robot.inverse_dynamics(*prefix, q, q, q)
                for name, args in (
                    ("velocity_product_forces", (q, huge_velocity)),
                    ("inverse_dynamics", (q, huge_velocity, q)),
                    ("forward_dynamics", (q, huge_velocity, np.zeros_like(out))),
                ):
                    with self.subTest(robot=robot_type.__name__, operation=name):
                        out.fill(123.0)
                        with self.assertRaises(dynibo.SolverError):
                            getattr(robot, name)(*prefix, *args, out=out)
                        np.testing.assert_array_equal(out, 123.0)
                        self.assertIs(robot.inverse_dynamics(*prefix, q, q, q, out=out), out)
                        np.testing.assert_allclose(out, expected, atol=1.0e-11, rtol=1.0e-10)

                with self.subTest(robot=robot_type.__name__, operation="inverse_dynamics_regressor"):
                    regressor = robot.inverse_dynamics_regressor
                    expected_y = regressor(*prefix, q, q, q)
                    y = np.full_like(expected_y, 123.0)
                    with self.assertRaises(dynibo.SolverError):
                        regressor(*prefix, q, huge_velocity, q, out=y)
                    np.testing.assert_array_equal(y, 123.0)
                    self.assertIs(regressor(*prefix, q, q, q, out=y), y)
                    np.testing.assert_allclose(y, expected_y, atol=1.0e-11, rtol=1.0e-10)

    def test_constructors_and_lifecycle(self) -> None:
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with self.subTest(robot=robot_type.__name__):
                with robot_type(URDF) as direct, robot_type.from_urdf(URDF) as factory:
                    for name, expected in (
                        ("name", "test_arm"),
                        ("joint_count", 4),
                        ("link_count", 5),
                        ("generalized_count", 10 if robot_type is dynibo.FloatingRobot else 4),
                    ):
                        self.assertEqual(getattr(direct, name), expected)
                        self.assertEqual(getattr(factory, name), expected)
                    prefix = (dynibo.BaseState(),) if robot_type is dynibo.FloatingRobot else ()
                    direct_target = direct.link_id("test_link_4")
                    factory_target = factory.link_id("test_link_4")
                    args = prefix + (reference("q"), direct_target)
                    self.assertEqual(
                        direct.forward_kinematics(*args),
                        factory.forward_kinematics(*(prefix + (reference("q"), factory_target))),
                    )
                direct.close()
                for name in ("name", "joint_count", "generalized_count", "link_count"):
                    with self.assertRaisesRegex(RuntimeError, "robot is closed"):
                        getattr(direct, name)
                with self.assertRaisesRegex(RuntimeError, "robot is closed"):
                    direct.forward_kinematics(*args)
                with self.assertRaisesRegex(RuntimeError, "robot is closed"):
                    direct.__enter__()
                with self.assertRaisesRegex(RuntimeError, "context-body-error"):
                    with robot_type(URDF) as interrupted:
                        raise RuntimeError("context-body-error")
                with self.assertRaisesRegex(RuntimeError, "robot is closed"):
                    interrupted.link_id("test_link_4")
                for constructor in (robot_type, robot_type.from_urdf):
                    with self.assertRaises(dynibo.ModelError):
                        constructor(URDF.with_name("missing-model.urdf"))

    def test_array_inputs_and_output_reuse(self) -> None:
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                target = robot.link_id("test_link_4")
                buffers = {}
                for shift in (0.0, 0.1):
                    values = np.asarray(reference("q")) + shift
                    for kind, q in (
                        ("list", values.tolist()),
                        ("contiguous", values),
                        ("strided", np.repeat(values, 2)[::2]),
                    ):
                        qd, qdd = np.asarray(reference("qd")), np.asarray(reference("qdd"))
                        forces = robot.inverse_dynamics(*prefix, q, qd, qdd)
                        calls = {
                            "jacobian": (q, target),
                            "jacobian_derivative": (q, qd, target),
                            "mass_matrix": (q,),
                            "gravity": (q,),
                            "velocity_product_forces": (q, qd),
                            "inverse_dynamics": (q, qd, qdd),
                            "inverse_dynamics_regressor": (q, qd, qdd),
                            "forward_dynamics": (q, qd, forces),
                        }
                        if robot_type is dynibo.Robot:
                            calls["inverse_kinematics"] = (
                                q,
                                target,
                                robot.forward_kinematics(q, target),
                            )
                        for name, args in calls.items():
                            with self.subTest(
                                robot=robot_type.__name__, operation=name, shift=shift, input=kind
                            ):
                                method = getattr(robot, name)
                                expected = method(*prefix, *args)
                                canonical_args = (values.tolist(),) + args[1:]
                                np.testing.assert_allclose(
                                    expected,
                                    method(*prefix, *canonical_args),
                                    atol=1.0e-11,
                                    rtol=1.0e-10,
                                )
                                self.assertEqual(expected.dtype, np.float64)
                                out = buffers.setdefault(name, np.empty_like(expected))
                                out.fill(np.nan)
                                self.assertIs(method(*prefix, *args, out=out), out)
                                self.assertTrue(np.isfinite(out).all())
                                np.testing.assert_allclose(
                                    out, expected, atol=1.0e-11, rtol=1.0e-10
                                )

    def test_invalid_outputs_and_recovery(self) -> None:
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                q = np.asarray(reference("q"))
                expected = robot.gravity(*prefix, q)
                n = robot.generalized_count
                readonly = np.empty(n)
                readonly.setflags(write=False)
                # Both the short q view and full out view refer to the same storage.
                storage = np.asarray(list(q) + [0.0] * (n - len(q)))
                cases = (
                    ("length", q, np.empty(n - 1)),
                    ("dtype", q, np.empty(n, dtype=np.float32)),
                    ("readonly", q, readonly),
                    ("strided", q, np.empty(2 * n)[::2]),
                    ("overlap", storage[: len(q)], storage),
                )
                for name, input_q, out in cases:
                    with self.subTest(robot=robot_type.__name__, case=name):
                        with self.assertRaises((TypeError, ValueError)):
                            robot.gravity(*prefix, input_q, out=out)
                        recovered = np.full(n, np.nan)
                        self.assertIs(robot.gravity(*prefix, q, out=recovered), recovered)
                        np.testing.assert_allclose(recovered, expected, atol=1.0e-11, rtol=1.0e-10)

    def test_invalid_arguments_and_recovery(self) -> None:
        q, qd, qdd = reference("q"), reference("qd"), reference("qdd")
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                target = robot.link_id("test_link_4")
                expected = robot.mass_matrix(*prefix, q)
                forces = robot.inverse_dynamics(*prefix, q, qd, qdd)
                calls = (
                    ("jacobian_derivative", (q, qd[:-1], target)),
                    ("forward_velocity_kinematics", (q, qd[:-1], target)),
                    ("forward_acceleration_kinematics", (q, qd[:-1], qdd, target)),
                    ("forward_acceleration_kinematics", (q, qd, qdd[:-1], target)),
                    ("inverse_dynamics", (q, qd[:-1], qdd)),
                    ("inverse_dynamics", (q, qd, qdd[:-1])),
                    ("forward_dynamics", (q, qd[:-1], forces)),
                    ("forward_dynamics", (q, qd, forces[:-1])),
                    ("velocity_product_forces", (q, qd[:-1])),
                    ("mass_matrix", (q[:-1],)),
                    ("forward_kinematics", (q, robot.link_count)),
                    ("jacobian", (q, robot.link_count)),
                    ("jacobian_derivative", (q, qd, robot.link_count)),
                    ("forward_velocity_kinematics", (q, qd, robot.link_count)),
                    ("forward_acceleration_kinematics", (q, qd, qdd, robot.link_count)),
                )
                for name, args in calls:
                    with self.subTest(robot=robot_type.__name__, operation=name, args=args):
                        with self.assertRaises(ValueError):
                            getattr(robot, name)(*prefix, *args)
                        np.testing.assert_allclose(
                            robot.mass_matrix(*prefix, q), expected, atol=1.0e-11, rtol=1.0e-10
                        )
                with self.assertRaisesRegex(ValueError, "does not exist"):
                    robot.link_id("missing")
                with self.assertRaisesRegex(ValueError, "invalid link id"):
                    robot.gravity(*prefix, q, loads=[dynibo.Load(robot.link_count)])
                for bad_array in (
                    np.array([True, False, True, False]),
                    np.array([1.0 + 2.0j, 0.0, 0.0, 0.0]),
                    np.array(["0.1", "0.2", "0.3", "0.4"]),
                    np.array([0.1, 0.2, 0.3, 0.4], dtype=object),
                ):
                    with self.assertRaises(TypeError):
                        robot.mass_matrix(*prefix, bad_array)
                for invalid in (float("nan"), float("inf"), float("-inf")):
                    bad = (invalid,) + q[1:]
                    for name, args in (
                        ("mass_matrix", (bad,)),
                        ("velocity_product_forces", (q, bad)),
                        ("inverse_dynamics", (q, qd, bad)),
                    ):
                        with self.subTest(
                            robot=robot_type.__name__, operation=name, invalid=invalid
                        ):
                            with self.assertRaises(ValueError):
                                getattr(robot, name)(*prefix, *args)
                np.testing.assert_allclose(
                    robot.mass_matrix(*prefix, q), expected, atol=1.0e-11, rtol=1.0e-10
                )

    def test_nonfinite_loads_are_rejected_before_writing_output(self) -> None:
        q, qd, qdd = reference("q"), reference("qd"), reference("qdd")
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                target = robot.link_id("test_link_4")
                valid_load = dynibo.Load(target, torque=(0.2, -0.1, 0.3), force=(-0.4, 0.6, 0.5))
                forces = robot.inverse_dynamics(*prefix, q, qd, qdd, loads=[valid_load])
                for name, args in (
                    ("gravity", (q,)),
                    ("inverse_dynamics", (q, qd, qdd)),
                    ("forward_dynamics", (q, qd, forces)),
                ):
                    method = getattr(robot, name)
                    expected = method(*prefix, *args, loads=[valid_load])
                    out = np.empty_like(expected)
                    for component in ("torque", "force"):
                        for axis in range(3):
                            for invalid in (float("nan"), float("inf"), float("-inf")):
                                values = [0.0, 0.0, 0.0]
                                values[axis] = invalid
                                load = dynibo.Load(target, **{component: values})
                                with self.subTest(
                                    robot=robot_type.__name__,
                                    operation=name,
                                    component=component,
                                    axis=axis,
                                    invalid=invalid,
                                ):
                                    out.fill(123.0)
                                    with self.assertRaisesRegex(
                                        ValueError, "load contains a non-finite value"
                                    ):
                                        method(*prefix, *args, loads=[valid_load, load], out=out)
                                    np.testing.assert_array_equal(out, np.full_like(out, 123.0))
                                    self.assertIs(
                                        method(*prefix, *args, loads=[valid_load], out=out), out
                                    )
                                    np.testing.assert_allclose(
                                        out, expected, atol=1.0e-11, rtol=1.0e-10
                                    )

    def test_nonfinite_forces_and_load_overflow_allow_recovery(self) -> None:
        for robot_type in (dynibo.Robot, dynibo.FloatingRobot):
            with robot_type(URDF) as robot:
                prefix = (motion_base(),) if robot_type is dynibo.FloatingRobot else ()
                q = np.zeros(robot.joint_count)
                out = np.full(robot.generalized_count, 123.0)
                for invalid in (float("nan"), float("inf"), float("-inf")):
                    with self.assertRaisesRegex(ValueError, "generalized forces"):
                        robot.forward_dynamics(*prefix, q, q,
                            np.full(robot.generalized_count, invalid), out=out)
                    np.testing.assert_array_equal(out, 123.0)
                huge = dynibo.Load(robot.link_id("test_link_4"), torque=(1.7e308, 0.0, 0.0))
                with self.assertRaisesRegex(dynibo.SolverError, "load aggregation"):
                    robot.gravity(*prefix, q, loads=[huge, huge], out=out)
                np.testing.assert_array_equal(out, 123.0)
                expected = robot.gravity(*prefix, q)
                robot.gravity(*prefix, q, out=out)
                np.testing.assert_array_equal(out, expected)

    def test_invalid_frames_base_states_and_ik_options(self) -> None:
        q = reference("q")
        invalid_poses = (
            dynibo.Pose(rotation_xyzw=(0.0,) * 4),
            dynibo.Pose(rotation_xyzw=(float("inf"), 0.0, 0.0, 1.0)),
            dynibo.Pose(translation=(float("nan"), 0.0, 0.0)),
        )
        with dynibo.Robot(URDF) as fixed, dynibo.FloatingRobot(URDF) as floating:
            target = fixed.link_id("test_link_4")
            floating_target = floating.link_id("test_link_4")
            expected = fixed.forward_kinematics(q, target)
            for pose in invalid_poses:
                with self.assertRaisesRegex(ValueError, "pose contains"):
                    fixed.set_base_frame(pose)
                with self.assertRaisesRegex(ValueError, "pose contains"):
                    floating.forward_kinematics(dynibo.BaseState(frame=pose), q, floating_target)
                for robot, prefix, link in (
                    (fixed, (), target),
                    (floating, (motion_base(),), floating_target),
                ):
                    with self.assertRaisesRegex(ValueError, "pose contains"):
                        robot.forward_velocity_kinematics(
                            *prefix, q, reference("qd"), link, tool=pose
                        )
            for name in ("velocity", "acceleration"):
                for component in ("angular", "linear"):
                    twist = dynibo.Twist(**{component: (float("nan"), 0.0, 0.0)})
                    with self.subTest(state=name, component=component):
                        with self.assertRaises(ValueError):
                            floating.mass_matrix(dynibo.BaseState(**{name: twist}), q)
            for name in ("translation_tolerance", "rotation_tolerance", "damping", "max_step_norm"):
                for invalid in (-1.0, float("nan"), float("inf")):
                    with self.subTest(option=name, invalid=invalid):
                        options = dynibo.IkOptions(**{name: invalid})
                        with self.assertRaises(ValueError):
                            fixed.inverse_kinematics(q, target, expected, options)
            self.assertEqual(fixed.forward_kinematics(q, target), expected)
            np.testing.assert_allclose(
                fixed.inverse_kinematics(q, target, expected), q, atol=1.0e-12, rtol=0
            )
