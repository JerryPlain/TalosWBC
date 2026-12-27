"""The robot in the simulator: do both libraries mean the same thing, and does the robot stay on its feet?"""

import numpy as np
import pinocchio as pin
import pytest

from taloswbc import cli, experiments
from taloswbc.experiments import Push
from taloswbc.model import SIDES, load_talos
from taloswbc.reality import Reality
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
    pressure = sum(c.moment for c in sim.contacts().values())
    np.testing.assert_allclose([-pressure[1], pressure[0]] / load[2], wbc.com[:2], atol=2e-3)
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


def test_it_takes_push_after_push():
    run = experiments.barrage([(500, 180), (350, 270), (500, 0)], pause=3.5)
    assert not run.fell
    for start in (0.5, 7.5):  # when pushed back and ahead, it lifts a foot
        soon = (run["t"] > start) & (run["t"] < start + 1.5)
        assert run["load"][soon].min() == 0


def test_one_leg_squats_while_the_hand_draws_circles():
    run = experiments.one_leg()
    assert not run.fell
    t, height, hand = run["t"], run["com"][:, 2], run["hand"][:, 1]
    up = (t > 3.0) & (t < 9.0)
    assert np.all(run["load"][up, 0] == 0)  # the left foot is in the air
    assert run["load"][-1].min() > 300  # and carries again at the end
    assert height[0] - height[up].min() == pytest.approx(0.18, abs=0.01)
    drawing = (t > 3.0) & (t < 9.8)
    radius = np.hypot(hand[drawing, 1] + 0.20, hand[drawing, 2] - 1.10)
    assert radius.min() > 0.17 and radius.max() < 0.21


def test_squat():
    run = experiments.squat()
    height = run["com"][:, 2]
    assert not run.fell
    assert height[0] - height.min() == pytest.approx(0.30, abs=0.02)
    assert height[-1] == pytest.approx(height[0], abs=0.01)


def test_walk_arrives():
    run = experiments.walking(steps=6, length=0.4, turn=8)
    assert not run.fell
    for planned, landed in zip(run.footsteps, run.landed):
        assert np.linalg.norm(planned.position - landed.position) < 0.04


def test_walk_turns_past_half_a_circle():
    """Where the angle of a foot jumps from +180 to -180 degrees, the foot must not turn all the way back."""
    run = experiments.walking(steps=11, length=0.1, turn=22)
    assert run.footsteps[-1].yaw > np.pi
    assert not run.fell


def test_walk_takes_a_push():
    run = experiments.walking(Push(250, angle=180, at=1.9), steps=6)
    assert not run.fell


def test_pilot_walks_at_the_speed_it_is_told():
    run = experiments.pilot("walk", [(0.2, "walk", (0.8,)), (4.2, "walk", ())], 8.0)
    assert not run.fell
    steady = (run["t"] > 2.7) & (run["t"] < 4.2)
    speed = np.ptp(run["com"][steady, 0]) / np.ptp(run["t"][steady])
    assert speed == pytest.approx(0.8, abs=0.04)
    assert np.linalg.norm(run["com_velocity"][-1]) < 0.02


def test_pilot_ends_one_thing_before_the_next():
    """Told to stand on one leg in the middle of a walk, and to walk while it stands on one leg."""
    cues = [(0.2, "walk", (0.5,)), (1.7, "balance", ("left",)), (8.0, "walk", (0.0, 0.15))]
    run = experiments.pilot("mixed", cues, 13.0)
    assert not run.fell
    t = run["t"]
    assert np.all(run["load"][(t > 6.5) & (t < 7.9), 1] == 0)
    assert run["com"][-1, 1] > 0.15


def test_joints_can_take_positions_too():
    assert not experiments.stand(Push(200), ("ankle",), duration=3, interface="position").fell


@pytest.mark.parametrize("reality", [Reality(delay=0.004), Reality(load=10.0), Reality(noise=0.02), Reality(floor=0.4)])
def test_walk_when_the_robot_is_not_quite_as_expected(reality):
    run = experiments.walking(steps=6, reality=reality)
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
