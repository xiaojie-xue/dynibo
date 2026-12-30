"""Solve a synthetic two-motor ankle in output and motor coordinates."""

from pathlib import Path

import numpy as np
from dynibo import Robot


def main() -> None:
    path = Path(__file__).resolve().parents[1] / "data/parallel_ankle.urdf"
    with Robot.from_urdf(path) as tree:
        output = tree.reduced_model(["j_pitch", "j_foot"])
        motors = tree.reduced_model(["j_cranka", "j_crankb"])
        q = output.expand_position([0.10, -0.08])
        angles = q[motors.independent_indices]
        np.testing.assert_allclose(motors.expand_position(angles), q, atol=1e-9)
        velocity, acceleration = [0.1, -0.2], [0.4, 0.3]
        torque, reactions = motors.inverse_dynamics_with_reactions(
            angles, velocity, acceleration
        )
        np.testing.assert_allclose(
            motors.forward_dynamics(angles, velocity, torque), acceleration, atol=1e-9
        )
        print("Motor angles [rad]", angles)
        print("Motor torque [N m]", torque)
        print("Forces at rod ends in shin axes [N]", reactions.reshape(2, 3))


if __name__ == "__main__":
    main()
