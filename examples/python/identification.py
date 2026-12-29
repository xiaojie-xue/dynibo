"""Reuse a Franka inverse dynamics regressor for several mass candidates."""

from pathlib import Path

import numpy as np
from dynibo import LinkInertial, Robot


def main() -> None:
    urdf = Path(__file__).resolve().parents[1] / "data" / "franka" / "franka_fer.urdf"
    q = [0.0, -0.3, 0.0, -1.8, 0.0, 1.5, 0.7]
    qd = [0.10, -0.20, 0.15, 0.05, -0.10, 0.20, -0.05]
    qdd = [0.20, 0.10, -0.10, 0.05, 0.10, -0.05, 0.15]

    with Robot.from_urdf_str(urdf.read_text(encoding="utf-8")) as robot:
        link = robot.link_id("fer_link7")
        candidate = robot.parameters()
        nominal = candidate.link_inertial(link)
        pi = np.empty(robot.inertial_parameter_count)
        y = robot.inverse_dynamics_regressor(q, qd, qdd).reshape(
            (robot.generalized_count, pi.size), order="F"
        )
        for extra_mass in (0.0, 0.05, 0.1):
            candidate.set_link_inertial(
                link,
                LinkInertial(
                    nominal.mass + extra_mass, nominal.center_of_mass, nominal.inertia_at_com
                ),
            )
            # Motion and joint geometry are constant, so only pi changes.
            predicted = y @ candidate.inertial_parameters(out=pi)
            robot.try_update_parameters_in_place(candidate)
            actual = robot.inverse_dynamics(q, qd, qdd)
            error = np.max(np.abs(predicted - actual))
            np.testing.assert_allclose(predicted, actual, atol=1e-10, rtol=0)
            print(f"added mass {extra_mass:.2f} kg, Y {y.shape}, max error {error:.3e}")


if __name__ == "__main__":
    main()
