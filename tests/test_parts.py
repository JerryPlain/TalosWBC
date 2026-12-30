"""The parts on their own: geometry, footsteps, swing foot, MPC. No simulation."""

import numpy as np
import pinocchio as pin
import pytest

from taloswbc import balance
from taloswbc.footsteps import Footstep, Route, Schedule, Timing, walk
from taloswbc.model import Sole
from taloswbc.mpc import MPCConfig, WalkingMPC
from taloswbc.swing import Quintic, Smooth, SwingFoot, TallSwingFoot

HEIGHT = 0.84
TIMES = (0.9, 1.45, 2.35)  # at different moments of a step
LIFTED = 1.35  # a foot has just left the floor


@pytest.fixture
def feet():
    left, right = (pin.SE3(np.eye(3), np.array([0.0, y, 0.0])) for y in (0.085, -0.085))
    return walk(left, right, steps=8, length=0.25)


# --- balance ---


def test_zmp_is_where_a_single_force_acts():
    force, point = np.array([30.0, -20.0, 800.0]), np.array([0.05, -0.02, 0.0])
    np.testing.assert_allclose(balance.zmp(force, np.cross(point, force)), point[:2])


def test_cmp_is_the_zmp_when_nothing_turns():
    com, point = np.array([0.02, 0.01, 0.9]), np.array([0.05, -0.02, 0.0])
    force = 700.0 * (com - point)  # points through the centre of mass
    np.testing.assert_allclose(balance.cmp(com, force), balance.zmp(force, np.cross(point, force)))


def test_a_foot_on_the_dcm_stops_the_pendulum():
    com, velocity = np.array([0.0, 0.0, HEIGHT]), np.array([0.4, -0.1, 0.0])
    foot, w, dt = balance.dcm(com, velocity), balance.omega(HEIGHT), 1e-4
    x, v = com[:2].copy(), velocity[:2].copy()
    for _ in range(int(1.3 / dt)):  # not longer: the pendulum is unstable, and rounding errors grow
        v += dt * w**2 * (x - foot)
        x += dt * v
    np.testing.assert_allclose(x, foot, atol=3e-3)
    assert np.linalg.norm(v) < 1e-2


def test_polygon():
    square = balance.convex_hull(np.array([[0, 0], [2, 0], [2, 2], [0, 2], [1, 1], [1, 0]], dtype=float))
    assert len(square) == 4
    assert balance.margin(np.array([1.0, 0.5]), square) == pytest.approx(0.5)
    assert balance.margin(np.array([3.0, 3.0]), square) == pytest.approx(-np.sqrt(2))
    np.testing.assert_allclose(balance.project(np.array([3.0, 1.0]), square), [2.0, 1.0])
    np.testing.assert_allclose(balance.project(np.array([0.5, 0.5]), square), [0.5, 0.5])


# --- footsteps ---


def test_steps_alternate_and_end_side_by_side(feet):
    assert [f.side for f in feet] == ["left", "right"] * 5
    assert feet[-1].position[0] == pytest.approx(feet[-2].position[0])
    assert np.diff([f.position[0] for f in feet]).max() == pytest.approx(0.25)


def test_a_turn_keeps_the_feet_apart():
    left, right = (pin.SE3(np.eye(3), np.array([0.0, y, 0.0])) for y in (0.085, -0.085))
    feet = walk(left, right, steps=12, length=0.2, turn=0.2)
    for a, b in zip(feet[1:], feet[2:]):
        aside = (b.position - a.position) @ a.rotation[:, 1]
        assert aside * (1 if b.side == "left" else -1) > 0.12


def test_the_weight_is_always_carried(feet):
    schedule = Schedule(len(feet), Timing())
    for t in np.linspace(-1, schedule.end + 1, 300):
        w = schedule.weights(t)
        assert w.sum() == pytest.approx(1.0)
        swing = schedule.phase(t).swing
        assert swing is None or w[swing] == 0.0
    jumps = np.abs(np.diff(schedule.weights(np.arange(0, schedule.end, 0.001)), axis=0))
    assert jumps.max() < 0.02


def test_landing_sooner_moves_everything_after_it(feet):
    schedule = Schedule(len(feet), Timing())
    now = schedule.phases[3]
    t = now.start + 0.1
    sooner = schedule.sooner(t, 0.2)
    assert sooner.phase(t).end == pytest.approx(now.end - 0.2)
    assert sooner.end == pytest.approx(schedule.end - 0.2)
    assert schedule.phases[3] is now


def steps_of(route, count):
    """The first ``count`` steps that a robot makes when it walks along a route."""
    feet = [Footstep("left", np.array([0.0, 0.085])), Footstep("right", np.array([0.0, -0.085]))]
    while len(feet) < count + 2:
        plan = route.ahead(feet[-2], feet[-1])
        if len(plan) == 2:
            break
        feet.append(plan[2])
    return feet


@pytest.mark.parametrize("speed", [(0.8, 0, 0), (-0.4, 0, 0), (0, 0.15, 0), (0, -0.15, 0), (0.6, 0, 0.6), (0, 0, -1.0)])
def test_a_route_keeps_the_speed_and_the_feet_apart(speed):
    route = Route(0.17, Timing())
    route.wanted = np.array(speed)
    feet = steps_of(route, 24)
    period = route.timing.single + route.timing.double
    a, b = feet[-3], feet[-1]  # one stride
    turn = (b.yaw - a.yaw) / 2
    ahead, left = a.rotation.T @ (b.position - a.position) / (2 * period)
    assert turn / period == pytest.approx(speed[2])
    if not speed[2]:
        assert (ahead, left) == pytest.approx(speed[:2])
    for a, b in zip(feet[1:], feet[2:]):
        aside = (b.position - a.position) @ a.rotation[:, 1]
        assert aside * (1 if b.side == "left" else -1) > 0.10


def test_a_route_always_ends_at_rest():
    route = Route(0.17, Timing())
    route.wanted = np.array([0.8, 0.0, 0.0])
    before, last = steps_of(route, 7)[-2:]
    plan = route.ahead(before, last)
    assert plan[-1].position[0] == pytest.approx(plan[-2].position[0])
    route.wanted = np.zeros(3)
    for _ in range(9):
        plan = route.ahead(before, last)
        if len(plan) == 2:
            break
        before, last = plan[1:3]
    assert len(plan) == 2
    assert last.position[0] == pytest.approx(before.position[0])


# --- swing foot, hands ---


def test_smooth_gets_there_within_its_limits():
    point, goal, dt = Smooth([0.0, 0.0], 12.0, speed=0.8, acceleration=6.0), np.array([0.6, -0.3]), 1e-3
    path = [point.follow(goal, dt) for _ in range(2000)]
    assert max(np.linalg.norm(v) for _, v, _ in path) <= 0.8 + 1e-9
    assert max(np.linalg.norm(a) for _, _, a in path) <= 6.0 + 1e-9
    np.testing.assert_allclose(point.value, goal, atol=1e-4)
    assert max(np.linalg.norm(p) for p, _, _ in path) < np.linalg.norm(goal) + 1e-3  # and does not shoot past it


def test_quintic_meets_both_ends():
    start, end = ([0.1], [0.5], [-1.0]), ([0.4], [-0.2], [2.0])
    path = Quintic(start, end, 0.7)
    for t, want in ((0.0, start), (0.7, end)):
        np.testing.assert_allclose(path(t), want, atol=1e-9)


@pytest.mark.parametrize("kind", [SwingFoot, TallSwingFoot])
def test_foot_changes_its_mind_smoothly(kind):
    foot = kind([0, 0, 0], [0.3, 0, 0], 0.0, 0.6, height=0.06)
    assert foot(0.3)[0][2] == pytest.approx(0.06)
    before = foot(0.25)
    foot.replan(0.25, [0.4, 0.1, 0.0], 0.5)
    np.testing.assert_allclose(before, foot(0.25), atol=1e-9)
    position, velocity, _ = foot(0.5)
    np.testing.assert_allclose(position, [0.4, 0.1, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(velocity, 0.0, atol=1e-9)


@pytest.mark.parametrize("kind, highest", [(SwingFoot, 0.009), (TallSwingFoot, 0.06)])
def test_foot_that_is_hurried_right_after_lift_off(kind, highest):
    foot = kind([0, 0, 0], [0.4, 0, 0], 0.0, 0.4, height=0.06)
    foot.replan(0.02, [0.45, 0, 0], 0.28)
    times = np.linspace(0.02, 0.28, 2601)
    path, speed = (np.array([foot(t)[i][2] for t in times]) for i in (0, 1))
    assert path.max() == pytest.approx(highest, abs=1e-3)
    np.testing.assert_allclose(np.gradient(path, times)[2:-2], speed[2:-2], atol=1e-4)


# --- MPC ---


@pytest.fixture
def planner(feet):
    return WalkingMPC(Sole(), HEIGHT), Schedule(len(feet), Timing()), np.zeros((len(feet), 2))


def test_nothing_moves_when_all_goes_to_plan(feet, planner):
    mpc, schedule, still = planner
    for t in TIMES:
        plan = mpc.solve(t, mpc.reference(feet, schedule, t), feet, schedule, still)
        assert np.abs(plan.offsets).max() < 0.01


@pytest.mark.parametrize("push", [(0.06, 0.0), (-0.06, 0.0), (0.0, 0.05), (0.0, -0.05)])
def test_the_next_step_goes_to_where_the_robot_falls(feet, planner, push):
    mpc, schedule, still = planner
    push = np.array(push)
    plan = mpc.solve(LIFTED, mpc.reference(feet, schedule, LIFTED) + push, feet, schedule, still)
    j = schedule.phase(LIFTED).swing
    assert plan.offsets[j] @ push > 0
    assert np.all(plan.offsets[:j] == 0)


def test_the_zmp_stays_in_the_soles(feet, planner):
    mpc, schedule, still = planner
    plan = mpc.solve(LIFTED, mpc.reference(feet, schedule, LIFTED) + [0.1, 0.08], feet, schedule, still)
    times = LIFTED + (np.arange(len(plan.zmp)) + 0.5) * mpc.config.dt
    middle = schedule.weights(times) @ (np.array([f.position for f in feet]) + plan.offsets)
    limit = mpc.config.sole_margin * np.array([mpc.sole.front, mpc.sole.half_width])
    assert np.all(np.abs(plan.zmp - middle) <= limit + 1e-3)


def test_fixed_steps_stay_fixed(feet):
    mpc = WalkingMPC(Sole(), HEIGHT, MPCConfig(move_steps=False))
    schedule = Schedule(len(feet), Timing())
    plan = mpc.solve(LIFTED, mpc.reference(feet, schedule, LIFTED) + 0.05, feet, schedule, np.zeros((len(feet), 2)))
    assert np.all(plan.offsets == 0)
