"""Verify native closure and reduced coordinates through the installed wheel."""

from pathlib import Path
import unittest

import dynibo
import numpy as np

from .support import motion_base

ANKLE = Path(__file__).resolve().parents[3] / "examples/data/parallel_ankle.urdf"


class ClosedLoopTests(unittest.TestCase):
    def test_coordinates_and_reactions(self):
        for cls, args in [(dynibo.Robot, ()), (dynibo.FloatingRobot, (motion_base(),))]:
            with self.subTest(cls=cls), cls.from_urdf(ANKLE) as tree:
                self.assertEqual(
                    (tree.constraint_count, tree.constraint_dimension), (2, 6)
                )
                with self.assertRaises(ValueError):
                    tree.reduced_model(["j_pitch", "j_pitch"])
                r = tree.reduced_model(["j_cranka", "j_crankb"])
                r.set_seed(np.zeros(8))
                r.set_options(tolerance=1e-12)
                x, v, a = [0.11, -0.03], [-0.1, 0.25], [0.4, 0.07]
                self.assertEqual(r.independent_indices, [1, 2])
                q = np.empty(8)
                self.assertIs(r.expand_position(x, out=q), q)
                full_v = r.expand_velocity(x, v)
                full_a = r.expand_acceleration(x, v, a)
                jac = tree.constraint_jacobian(q).reshape(6, 8, order="F")
                np.testing.assert_allclose(tree.constraint_residual(q), 0, atol=1e-11)
                np.testing.assert_allclose(jac @ full_v, 0, atol=1e-11)
                np.testing.assert_allclose(
                    jac @ full_a + tree.constraint_bias(q, full_v), 0, atol=1e-11
                )
                k, g = r.generalized_count, tree.generalized_count
                p = r.velocity_map(x).reshape(g, k, order="F")
                mass = tree.mass_matrix(*args, q).reshape(g, g, order="F")
                np.testing.assert_allclose(
                    r.mass_matrix(*args, x).reshape(k, k, order="F"),
                    p.T @ mass @ p,
                    atol=1e-11,
                )
                foot = tree.link_id("foot")
                self.assertEqual(r.jacobian(*args, x, foot).size, 6 * k)
                self.assertEqual(
                    r.inverse_dynamics_regressor(*args, x, v, a).size,
                    10 * tree.link_count * k,
                )
                u, lam = r.inverse_dynamics_with_reactions(*args, x, v, a)
                np.testing.assert_allclose(r.inverse_dynamics(*args, x, v, a), u)
                np.testing.assert_allclose(
                    r.forward_dynamics(*args, x, v, u)[-2:], a, atol=1e-10
                )
                force = np.zeros(g)
                force[: k - 2] = u[:-2]
                force[g - 8 + np.array(r.independent_indices)] = u[-2:]
                solved, reaction = r.constrained_forward_dynamics(*args, x, v, force)
                np.testing.assert_allclose(solved[-8:], full_a, atol=1e-10)
                np.testing.assert_allclose(reaction, lam, atol=1e-10)
                with self.assertRaises(ValueError):
                    r.expand_position(q[:2], out=q)
                with self.assertRaises(ValueError):
                    r.expand_position([0])
                pose = r.forward_kinematics(*args, x, foot)
                np.testing.assert_allclose(
                    pose.translation,
                    tree.forward_kinematics(*args, q, foot).translation,
                )
