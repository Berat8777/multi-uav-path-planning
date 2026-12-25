"""A* ve RRT* için ortak testler: iki planlayıcı da aynı sınavdan geçer."""

import math
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest
from helpers import assert_valid, make_world

from uav_planner.astar import plan_astar
from uav_planner.planning import Status
from uav_planner.rrt_star import plan_rrt_star
from uav_planner.scenario import load_scenario, random_scenario
from uav_planner.world import Box

SCENARIO_DIR = Path(__file__).parents[1] / "scenarios"

pytestmark = pytest.mark.parametrize("plan", [plan_astar, plan_rrt_star])


def test_empty_map(plan):
    world = make_world()
    start, goal = (3.3, 7.1, 12.9), (91.7, 64.2, 33.8)
    assert_valid(world, start, goal, plan(world, start, goal))


def test_path_goes_through_the_only_gap_in_a_wall(plan):
    world = make_world(
        Box(lower=(50, 0, 0), upper=(52, 65, 50)), Box(lower=(50, 75, 0), upper=(52, 100, 50))
    )
    start, goal = (10, 10, 10), (90, 10, 10)
    result = plan(world, start, goal)
    assert_valid(world, start, goal, result)
    crossings = [
        a + (51 - a[0]) / (b[0] - a[0]) * (b - a)
        for a, b in pairwise(result.path)
        if min(a[0], b[0]) <= 51 < max(a[0], b[0])
    ]
    assert crossings
    assert all(65 < p[1] < 75 for p in crossings)


def test_wall_between_two_free_points_is_not_crossed(plan):
    """Duvar birbirine yakın iki serbest nokta arasında: üstünden dolaşmak gerekir."""
    world = make_world(Box(lower=(54, 0, 0), upper=(56, 100, 25)))
    start, goal = (50, 50, 10), (60, 50, 10)
    result = plan(world, start, goal)
    assert_valid(world, start, goal, result)
    assert result.path[:, 2].max() > 25


def test_goal_in_a_sealed_room_is_unreachable(plan):
    world = make_world(
        Box(lower=(55, 55, 0), upper=(58, 95, 50)),
        Box(lower=(92, 55, 0), upper=(95, 95, 50)),
        Box(lower=(55, 55, 0), upper=(95, 58, 50)),
        Box(lower=(55, 92, 0), upper=(95, 95, 50)),
    )
    result = plan(world, (10, 10, 10), (75, 75, 10))
    assert result.status is Status.NO_PATH
    assert not result.success
    assert result.path is None
    assert result.cost == math.inf
    assert result.explored > 0


@pytest.mark.parametrize(
    ("start", "goal", "status"),
    [
        ((50, 50, 10), (90, 90, 10), Status.START_BLOCKED),
        ((10, 10, 10), (50, 50, 10), Status.GOAL_BLOCKED),
        ((-1, 10, 10), (90, 90, 10), Status.START_BLOCKED),
        ((10, 10, 10), (90, 90, 51), Status.GOAL_BLOCKED),
    ],
)
def test_blocked_endpoints_are_reported(plan, start, goal, status):
    world = make_world(Box(lower=(40, 40, 0), upper=(60, 60, 50)))
    result = plan(world, start, goal)
    assert result.status is status
    assert result.path is None


def test_search_and_rescue_missions_are_solved(plan):
    scenario = load_scenario(SCENARIO_DIR / "arama_kurtarma.yaml")
    for mission in scenario.missions:
        result = plan(scenario.world, mission.start, mission.goal)
        assert_valid(scenario.world, mission.start, mission.goal, result)


@pytest.mark.parametrize("seed", range(5))
def test_paths_in_hard_random_scenarios_are_valid(plan, seed):
    scenario = random_scenario(seed, "hard")
    mission = scenario.missions[0]
    result = plan(scenario.world, mission.start, mission.goal)
    assert_valid(scenario.world, mission.start, mission.goal, result)


def test_result_is_repeatable(plan):
    scenario = random_scenario(3, "medium")
    mission = scenario.missions[0]
    first, second = (plan(scenario.world, mission.start, mission.goal) for _ in range(2))
    np.testing.assert_array_equal(first.path, second.path)
    assert first.explored == second.explored
