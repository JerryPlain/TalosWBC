"""The second physics engine: the same robot, and a floor that carries it. Skipped when MuJoCo is not installed."""

import numpy as np
import pinocchio as pin
import pytest

from taloswbc import experiments, sim
from taloswbc.experiments import Push
from taloswbc.model import load_talos


def test_both_engines_move_the_same_robot():
    """In the air both have to do the same: fall, turn, bend, take a push, and end every joint at its stop."""
    pytest.importorskip("mujoco")
    from taloswbc import sim_mujoco

    talos = load_talos()
    low, high = talos.model.lowerPositionLimit[7:], talos.model.upperPositionLimit[7:]
    q = talos.q_home.copy()
    q[2] += 2.0
    q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(0.2, -0.3, 0.5)).coeffs()
    before, beyond = [], []
    for engine in (sim, sim_mujoco):
        simulator = engine.Simulator(talos)
        simulator.reset(q)
        states = []
        for _ in range(200):
            simulator.step(0.01 * talos.effort_limit, np.array([100.0, -200.0, 50.0]))
            states.append(np.concatenate(simulator.state()))
        simulator.close()
        angles = np.array(states)[:, 7:37]
        before.append(states[74])  # the first joint is at its stop 8 ms later
        beyond.append(np.maximum(low - angles, angles - high).max())
    assert np.abs(before[0][7:37] - q[7:]).max() > 0.4
    np.testing.assert_allclose(*before, atol=1e-3)
    assert 0.0 < min(beyond) and max(beyond) < 0.02


def test_it_takes_a_push_and_the_floor_carries_its_weight():
    pytest.importorskip("mujoco")
    run = experiments.stand(Push(250), duration=4.0, engine="mujoco")
    assert not run.fell
    assert run["load"][-1].sum() == pytest.approx(load_talos().mass * 9.81, abs=2.0)
    np.testing.assert_allclose(run["zmp"][-1], run["com"][-1, :2], atol=5e-3)
