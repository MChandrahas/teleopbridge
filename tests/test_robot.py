import math

import numpy as np
import pytest

from sim.robot import DT, ITEMS, TOTE_POS, WORKSPACE_HIGH, WORKSPACE_LOW, SimRobot


@pytest.fixture(scope="module")
def shared_robot():
    return SimRobot()


@pytest.fixture
def robot(shared_robot):
    shared_robot.reset()
    return shared_robot


def go(robot, goal, gripper="hold", speed=0.25):
    for _ in range(600):
        error = np.array(goal) - robot.pose()[:3]
        distance = np.linalg.norm(error)
        if distance < 0.005:
            return
        robot.step(error / distance * min(speed, distance * 5), 0, gripper)
    raise AssertionError(f"never reached {goal}, stuck at {robot.pose()}")


def wait(robot, seconds, gripper="hold"):
    for _ in range(round(seconds / DT)):
        robot.step([0, 0, 0], 0, gripper)


def test_holds_still_without_commands(robot):
    before = robot.pose()
    wait(robot, 2)
    assert math.dist(before[:3], robot.pose()[:3]) < 0.001


def test_first_command_does_not_jump(robot):
    before = robot.pose()
    robot.step([0.01, 0, 0], 0, "hold")
    assert math.dist(before[:3], robot.pose()[:3]) < 0.002


@pytest.mark.parametrize("axis,sign", [(0, 1), (0, -1), (1, 1), (1, -1), (2, -1)])
def test_moves_the_right_way_at_the_right_speed_and_stops_fast(robot, axis, sign):
    go(robot, [0.5, 0, 0.4])
    vel = np.zeros(3)
    vel[axis] = 0.25 * sign
    for _ in range(10):
        robot.step(vel, 0, "hold")
    start = np.array(robot.pose()[:3])
    for _ in range(20):
        robot.step(vel, 0, "hold")
    last = np.array(robot.pose()[:3])
    assert np.allclose((last - start) / (20 * DT), vel, atol=0.02)
    for cycle in range(25):  # still within 40 ms, and it stays still
        robot.step([0, 0, 0], 0, "hold")
        last, before = np.array(robot.pose()[:3]), last
        assert cycle < 2 or math.dist(last, before) / DT < 0.01, cycle


def test_yaw_turns_in_place(robot):
    before = robot.pose()
    for _ in range(50):
        robot.step([0, 0, 0], 0.5, "hold")
    after = robot.pose()
    assert after[3] == pytest.approx(0.5, abs=0.03) and math.dist(before[:3], after[:3]) < 0.005


def test_reaches_all_of_the_area_above_the_groceries_and_tote(robot):
    for x in (0.35, 0.65):
        for y in (-0.33, 0.35):
            for z in (0.2, 0.35):
                go(robot, [x, y, z])


@pytest.mark.parametrize("x", [WORKSPACE_LOW[0], WORKSPACE_HIGH[0]])
@pytest.mark.parametrize("y", [WORKSPACE_LOW[1], WORKSPACE_HIGH[1]])
@pytest.mark.parametrize("z", [0.25, WORKSPACE_HIGH[2]])
def test_pushing_past_the_edge_of_reach_never_flings_the_arm(robot, x, y, z):
    last = np.array(robot.pose()[:3])
    for _ in range(300):
        error = np.array([x, y, z]) - last
        robot.step(0.25 * error / max(np.linalg.norm(error), 1e-6), 1.0, "hold")
        now = np.array(robot.pose()[:3])
        assert np.linalg.norm(now - last) / DT < 0.35
        assert robot.data.site_xmat[robot._tcp][8] < -0.99  # still pointing down
        last = now
    robot.step([0, 0, 0], 0, "hold")
    go(robot, [0.5, 0, 0.35])  # and the operator can always drive back out


def test_pushing_into_the_table_does_not_wind_up(robot):
    go(robot, [0.35, 0.05, 0.05])
    for _ in range(150):
        robot.step([0, 0, -0.25], 0, "close")
    low = robot.pose()[2]
    for _ in range(10):
        robot.step([0, 0, 0.25], 0, "close")
    assert low > 0 and robot.pose()[2] > low + 0.03  # comes straight back up


@pytest.mark.parametrize("offset", [-0.02, -0.01, 0.01, 0.02])
def test_pressing_on_something_round_does_not_slide_or_fling_the_arm(robot, offset):
    _, _, (radius, half_height, _), (x, y), _ = next(item for item in ITEMS if item[0] == "soup_can")
    go(robot, [x + offset, y, 2 * half_height + 0.03], "close")
    robot.step([0, 0, 0], 0, "close")
    start = last = robot.pose()
    for _ in range(200):
        robot.step([0, 0, -0.15], 0, "close")
        pose = robot.pose()
        assert math.dist(start[:2], pose[:2]) < 0.02 and math.dist(last[:3], pose[:3]) / DT < 0.2
        last = pose


@pytest.mark.parametrize("item", ITEMS, ids=lambda item: item[0])
def test_each_item_can_be_packed(robot, item):
    name, _, size, (x, y), _ = item
    height = 2 * (size[1] if size[2] == 0 else size[2])
    grasp = height - 0.03  # the fingers are 37 mm deep, so deeper would press the palm on the item
    go(robot, [x, y, 0.25], "open")
    go(robot, [x, y, grasp])
    wait(robot, 0.5, "close")
    go(robot, [x, y, 0.28])
    assert robot.items_packed() == 0
    go(robot, [*TOTE_POS, 0.28])
    assert robot.items_packed() == 0  # over the tote but still held
    go(robot, [*TOTE_POS, grasp + 0.03])
    wait(robot, 1.0, "open")
    go(robot, [*TOTE_POS, 0.28])
    wait(robot, 1.0)
    assert robot.items_packed() == 1, name
