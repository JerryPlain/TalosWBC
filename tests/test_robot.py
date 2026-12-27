"""The robot in the simulator: do both libraries mean the same thing, and does the robot stay on its feet?"""

import numpy as np
import pinocchio as pin
import pytest

from taloswbc import cli, experiments
from taloswbc.experiments import Push
from taloswbc.footsteps import Timing
from taloswbc.model import SIDES, load_talos
from taloswbc.sim import Simulator
from taloswbc.wbc import WholeBodyController


@pytest.fixture(scope="module")
def sim():
    sim = Simulator()
    yield sim
    sim.close()


def test_simulator_and_controller_agree(sim):
    """Same mass, same state, same centre of mass, in a crooked posture."""
    talos, rng = sim.talos, np.random.default_rng(0)
    q = talos.q_home.copy()
    q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(0.2, -0.3, 0.5)).coeffs()
    q[7:] += rng.normal(0, 0.2, len(q) - 7)
    sim.reset(q)
    np.testing.assert_allclose(sim.state()[0], q, atol=1e-6)

    links = range(-1, sim.pb.getNumJoints(sim.body))
    mass = np.array([sim.pb.getDynamicsInfo(sim.body, i)[0] for i in links])
    base = sim.pb.getBasePositionAndOrientation(sim.body)[0]
    where = [base] + [sim.pb.getLinkState(sim.body, i, computeForwardKinematics=1)[0] for i in links[1:]]
    assert mass.sum() == pytest.approx(talos.mass)
    com = pin.centerOfMass(talos.model, talos.model.createData(), q)
    np.testing.assert_allclose(mass @ np.array(where) / mass.sum(), com, atol=1e-6)


def test_velocity_is_the_derivative_of_the_position(sim):
    sim.reset(sim.talos.q_home + np.r_[0, 0, 1.0, np.zeros(34)])  # in free fall, with some torque
    torque = 0.1 * sim.effort
    for _ in range(50):
        sim.step(torque)
    q0, _ = sim.state()
    sim.step(torque)
    q1, v1 = sim.state()
    np.testing.assert_allclose(pin.difference(sim.talos.model, q0, q1) / sim.dt, v1, atol=2e-2)


def test_standing_still_needs_the_weight_and_no_more(sim):
    talos = load_talos()
    sim.reset(talos.q_home)
    wbc = WholeBodyController(talos)
    for _ in range(500):
        q, v = sim.state()
        command = wbc.update(sim.time, q, v)
        assert command.ok
        assert np.all(np.abs(command.torque) <= talos.effort_limit + 0.2)
        sim.step(command.torque)
    load = sum(c.force for c in sim.contacts().values())
    np.testing.assert_allclose(load, [0, 0, talos.mass * 9.81], atol=2.0)
    assert np.linalg.norm(wbc.com_velocity) < 1e-3


def test_feet_can_be_lifted_and_set_down_again():
    wbc = WholeBodyController(load_talos())
    for _ in range(3):
        for side in SIDES:
            wbc.remove_contact(side)
            assert not wbc.in_contact[side]
            wbc.add_contact(side)
    q = wbc.talos.q_home
    assert wbc.update(0.0, q, np.zeros(wbc.nv)).ok


def test_hips_help_where_ankles_fail():
    push = Push(250, angle=0)
    assert experiments.stand(push, ("ankle",), duration=3).fell
    run = experiments.stand(push, ("ankle", "hip"), duration=3)
    assert not run.fell and not run.footsteps


def test_a_step_helps_where_hips_fail():
    push = Push(400, angle=0)
    assert experiments.stand(push, ("ankle", "hip"), duration=3).fell
    run = experiments.stand(push, duration=5)
    assert not run.fell
    assert np.linalg.norm(run["com_velocity"][-1]) < 0.05


def test_one_leg():
    run = experiments.one_leg(duration=4)
    assert not run.fell
    assert run["foot"][-1, 1, 2] == pytest.approx(0.15, abs=0.01)
    assert run["load"][-1, 1] == 0


def test_squat():
    run = experiments.squat(duration=3)
    height = run["com"][:, 2]
    assert not run.fell
    assert height[0] - height.min() == pytest.approx(0.18, abs=0.02)


def test_walk_arrives():
    run = experiments.walking(steps=6, length=0.25, turn=8)
    assert not run.fell
    for planned, landed in zip(run.footsteps, run.landed):
        assert np.linalg.norm(planned.position - landed.position) < 0.03


def test_walk_turns_past_half_a_circle():
    """Where the angle of a foot jumps from +180 to -180 degrees, the foot must not turn all the way back."""
    run = experiments.walking(steps=11, length=0.1, turn=22, timing=Timing(single=0.5, double=0.1))
    assert run.footsteps[-1].yaw > np.pi
    assert not run.fell


def test_walk_takes_a_push():
    run = experiments.walking(Push(250, angle=180, at=2.3), steps=6)
    assert not run.fell


def test_command_line(tmp_path, capsys):
    file = tmp_path / "run.npz"
    assert cli.main(["squat", "--save", str(file)]) == 0
    assert "on its feet" in capsys.readouterr().out
    data = np.load(file)
    assert data["q"].shape == (len(data["t"]), 37)


def test_unknown_strategy():
    with pytest.raises(ValueError, match="wings"):
        experiments.stand(strategies=("ankle", "wings"))
