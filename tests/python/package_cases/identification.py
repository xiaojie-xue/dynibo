"""Identification API, exercised through the installed extension."""

import unittest

import dynibo
import numpy as np

from .support import URDF, motion_base, reference

ROBOTS = (dynibo.Robot, dynibo.FloatingRobot)
XML = URDF.read_text(encoding="utf-8").replace(
    "</robot>",
    """
    <link name="mount"/>
    <joint name="flange" type="fixed">
      <parent link="test_link_4"/><child link="mount"/>
    </joint>
    <link name="slide"/>
    <joint name="rail" type="prismatic">
      <parent link="mount"/><child link="slide"/>
      <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
    </joint>
    </robot>""",
)


class IdentificationTests(unittest.TestCase):
    def test_self_copy_numpy_inputs_and_joint_snapshot_equality(self):
        for cls in ROBOTS:
            with self.subTest(cls=cls), cls(URDF) as robot, robot.fork() as sibling:
                joint = robot.joint_id("test_joint_2")
                before = robot.joint_info(joint)
                self.assertEqual(robot.model_joint_count, sibling.model_joint_count)
                self.assertEqual(before, robot.joint_info(joint))
                self.assertEqual(before, sibling.joint_info(joint))
                self.assertNotEqual(before, robot.joint_info(robot.joint_id_at(0)))
                with cls(URDF) as other:
                    self.assertNotEqual(before, other.joint_info(other.joint_id(before.name)))

                params = robot.parameters()
                params.set_joint_axis(joint, np.array([2.0, 0.0, 0.0]))
                inertia = dynibo.LinkInertial(2.0, np.zeros(3), np.eye(3))
                params.set_link_inertial(before.child, inertia)
                self.assertIsNone(params.copy_from(params))
                self.assertEqual(params.link_inertial(before.child), inertia)
                self.assertEqual(params.joint_axis(joint), (1.0, 0.0, 0.0))
                robot.update_parameters(params)
                self.assertNotEqual(before, robot.joint_info(joint))
                self.assertEqual(before, sibling.joint_info(joint))

    def test_copy_preserves_pending_edits_without_sharing_values(self):
        for cls in ROBOTS:
            with self.subTest(cls=cls), cls(URDF) as robot:
                joint = robot.joint_id_at(0)
                link = robot.joint_info(joint).child
                source = robot.parameters()
                source.set_joint_axis(joint, (1, 0, 0))
                trial = source.copy()
                self.assertEqual(trial.joint_axis(joint), (1, 0, 0))
                source.set_joint_axis(joint, (0, 1, 0))
                original = source.link_inertial(link)
                trial.set_link_inertial(link, dynibo.LinkInertial(1, np.zeros(3), np.eye(3)))
                self.assertEqual(source.link_inertial(link), original)
                robot.try_update_parameters_in_place(trial)
                self.assertEqual(robot.joint_info(joint).axis, (1, 0, 0))
                robot.close()
                del source
                self.assertEqual(trial.link_inertial(link).mass, 1)

    def test_regression_and_candidate_updates(self):
        q, qd, qdd = (np.asarray(reference(k)) for k in ("q", "qd", "qdd"))
        for cls in ROBOTS:
            with self.subTest(cls=cls), cls(URDF) as robot, robot.fork() as sibling:
                args = (q, qd, qdd)
                if cls is dynibo.FloatingRobot:
                    args = (motion_base(), *args)
                g, p = robot.generalized_count, robot.inertial_parameter_count
                self.assertEqual(p, 10 * robot.link_count)
                buf = np.empty(g * p)
                self.assertIs(robot.inverse_dynamics_regressor(*args, out=buf), buf)
                y = buf.reshape((g, p), order="F")
                initial = robot.inertial_parameters()
                np.testing.assert_allclose(y @ initial, robot.inverse_dynamics(*args), atol=1e-11)
                if cls is dynibo.Robot:
                    np.testing.assert_array_equal(y[:, :10], 0)

                params = robot.parameters()
                saved = robot.parameters()
                self.assertEqual(params.inertial_parameter_count, p)
                link = robot.link_id("test_link_3")
                old = params.link_inertial(link)
                changed = dynibo.LinkInertial(old.mass + 2, old.center_of_mass, old.inertia_at_com)
                params.set_link_inertial(link, changed)
                self.assertEqual(params.link_inertial(link), changed)
                pi = np.empty(p)
                self.assertIs(params.inertial_parameters(out=pi), pi)
                self.assertEqual(pi[10 * link], changed.mass)
                np.testing.assert_array_equal(robot.inertial_parameters(), initial)
                with self.assertRaises(ValueError):
                    robot.try_update_parameters_in_place(params)
                robot.update_parameters(params)
                np.testing.assert_allclose(y @ pi, robot.inverse_dynamics(*args), atol=1e-11)
                self.assertIs(robot.inertial_parameters(out=pi), pi)
                np.testing.assert_array_equal(pi, params.inertial_parameters())
                np.testing.assert_array_equal(sibling.inertial_parameters(), initial)

                joint = robot.joint_id("test_joint_2")
                params.set_joint_axis(joint, [2, 0, 0])
                self.assertEqual(params.joint_axis(joint), (1, 0, 0))
                robot.try_update_parameters_in_place(params)
                self.assertEqual(robot.joint_info(joint).axis, (1, 0, 0))
                new_y = robot.inverse_dynamics_regressor(*args).reshape((g, p), order="F")
                self.assertFalse(np.allclose(y, new_y))
                np.testing.assert_allclose(new_y @ pi, robot.inverse_dynamics(*args), atol=1e-11)
                params.copy_from(saved)
                robot.update_parameters(params)
                np.testing.assert_array_equal(robot.inertial_parameters(), initial)
                np.testing.assert_array_equal(robot.inverse_dynamics_regressor(*args), buf)

    def test_geometry_and_scoped_ids(self):
        for cls in ROBOTS:
            load = cls.from_urdf_str
            with self.subTest(cls=cls), load(XML) as robot, load(XML) as other:
                self.assertEqual(robot.model_joint_count, robot.joint_count + 1)
                fixed = robot.joint_id("flange")
                self.assertEqual(fixed, robot.joint_id_at(fixed.index))
                self.assertEqual(
                    len({fixed, robot.joint_id_at(fixed.index), other.joint_id_at(fixed.index)}), 2
                )
                info = robot.joint_info(fixed)
                self.assertEqual(info.name, "flange")
                self.assertEqual(info.joint_type, "fixed")
                self.assertEqual(info.parent, robot.link_id("test_link_4"))
                self.assertEqual(info.child, robot.link_id("mount"))
                self.assertIsNone(info.dof_index)
                self.assertIsNone(info.axis)
                rail = robot.joint_info(robot.joint_id("rail"))
                self.assertEqual(rail.joint_type, "prismatic")
                self.assertEqual(rail.dof_index, robot.joint_count - 1)
                params = robot.parameters()
                self.assertIsNone(params.joint_axis(fixed))
                with self.assertRaises(dynibo.ModelError):
                    params.set_joint_axis(fixed, (1, 0, 0))
                pose = dynibo.Pose((1, 2, 3))
                params.set_joint_origin(fixed, dynibo.Pose(pose.translation, (0, 0, 0, 2)))
                with self.assertRaises(ValueError):
                    params.set_joint_origin(fixed, dynibo.Pose(rotation_xyzw=(0, 0, 0, 1e-14)))
                self.assertEqual(params.joint_origin(fixed), pose)
                self.assertEqual(robot.joint_info(fixed).origin, info.origin)
                robot.try_update_parameters_in_place(params)
                self.assertEqual(robot.joint_info(fixed).origin, pose)
                with self.assertRaises(ValueError):
                    other.joint_info(fixed)
                with self.assertRaises(ValueError):
                    params.joint_origin(other.joint_id("flange"))
                with self.assertRaises(ValueError):
                    params.link_inertial(other.link_id("mount"))
                with self.assertRaises(ValueError):
                    params.copy_from(other.parameters())
                with self.assertRaises(ValueError):
                    other.update_parameters(params)
                with self.assertRaises(ValueError):
                    robot.joint_id_at(robot.model_joint_count)
                with self.assertRaises(ValueError):
                    robot.joint_id("unknown")
                with self.assertRaises(ValueError):
                    params.joint_axis(other.joint_id("flange"))
                with self.assertRaises(ValueError):
                    params.set_joint_origin(fixed, dynibo.Pose(rotation_xyzw=[0] * 4))
                with self.assertRaises(ValueError):
                    params.set_link_inertial(
                        other.link_id("mount"), params.link_inertial(info.child)
                    )
                robot.close()
                with self.assertRaises(RuntimeError):
                    _ = robot.model_joint_count
                with self.assertRaises(RuntimeError):
                    robot.inertial_parameters()
                with self.assertRaises(RuntimeError):
                    prefix = (motion_base(),) if cls is dynibo.FloatingRobot else ()
                    robot.inverse_dynamics_regressor(*prefix, [], [], [])
                with self.assertRaises(RuntimeError):
                    robot.parameters()
                self.assertEqual(params.joint_origin(fixed), pose)

    def test_invalid_inputs_preserve_results(self):
        for cls in ROBOTS:
            with self.assertRaises(dynibo.ModelError):
                cls.from_urdf_str("<robot>")
            with self.subTest(cls=cls), cls(URDF) as robot:
                prefix = (motion_base(),) if cls is dynibo.FloatingRobot else ()
                p = robot.inertial_parameter_count
                out = np.full(robot.generalized_count * p, 7.0)
                q = np.zeros(robot.joint_count)
                with self.assertRaises(ValueError):
                    robot.inverse_dynamics_regressor(*prefix, q, q[:-1], q)
                if cls is dynibo.FloatingRobot:
                    with self.assertRaises(ValueError):
                        robot.inverse_dynamics_regressor(
                            dynibo.BaseState(dynibo.Pose(rotation_xyzw=[0] * 4)), q, q, q
                        )
                for bad in [q[:-1], q + np.nan, out[: len(q)]]:
                    with self.assertRaises(ValueError):
                        robot.inverse_dynamics_regressor(*prefix, q, q, bad, out=out)
                with self.assertRaises(ValueError):
                    robot.inverse_dynamics_regressor(*prefix, q, q, q, out=out[:-1])
                np.testing.assert_array_equal(out, 7)
                params = robot.parameters()
                initial = robot.inertial_parameters()
                for target in [robot, params]:
                    readonly = np.empty(p)
                    readonly.flags.writeable = False
                    for bad in [np.empty(p - 1), np.empty(2 * p)[::2], readonly]:
                        with self.assertRaises(ValueError):
                            target.inertial_parameters(out=bad)
                root = robot.link_id_at(0)
                with self.assertRaises(dynibo.ModelError):
                    params.set_link_inertial(root, dynibo.LinkInertial(-1, [0] * 3, np.eye(3)))
                np.testing.assert_array_equal(params.inertial_parameters(), initial)
                if cls is dynibo.FloatingRobot:
                    params.set_link_inertial(root, dynibo.LinkInertial(0, [0] * 3, np.eye(3)))
                    with self.assertRaises(dynibo.ModelError):
                        robot.update_parameters(params)
                    np.testing.assert_array_equal(robot.inertial_parameters(), initial)
