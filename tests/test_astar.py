import heapq
import itertools
import math
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from uav_planner.astar import plan_astar
from uav_planner.planning import CostModel, Status
from uav_planner.scenario import load_scenario, random_scenario
from uav_planner.world import Box, Cylinder, Hill, Terrain, World

SCENARIO_DIR = Path(__file__).parents[1] / "scenarios"
DISTANCE_ONLY = CostModel(climb_weight=0)


def make_world(*obstacles, resolution=10, **kwargs):
    return World(
        size=(100, 100), altitude=(0, 50), resolution=resolution, obstacles=obstacles, **kwargs
    )


def assert_valid(world, start, goal, result, cost_model=None):
    """Yol istenen uçlarda başlar ve biter, çarpışmasızdır, maliyeti doğru bildirilmiştir."""
    cost_model = cost_model or CostModel()
    assert result.status is Status.SUCCESS
    np.testing.assert_allclose(result.path[0], start)
    np.testing.assert_allclose(result.path[-1], goal)
    assert all(world.is_segment_free(a, b) for a, b in pairwise(result.path))
    assert result.cost == pytest.approx(cost_model.path(result.path))
    assert result.cost >= cost_model.edge(start, goal) - 1e-9


# --- Maliyet modeli --------------------------------------------------------


def test_climbing_costs_extra_but_descending_does_not():
    cost = CostModel(climb_weight=2)
    assert cost.edge((0, 0, 0), (3, 0, 4)) == pytest.approx(5 + 2 * 4)
    assert cost.edge((3, 0, 4), (0, 0, 0)) == pytest.approx(5)
    assert cost.path([(0, 0, 0), (3, 0, 4), (6, 0, 0)]) == pytest.approx(13 + 5)


@pytest.mark.parametrize("weight", [-1, math.nan, math.inf])
def test_invalid_climb_weight_is_rejected(weight):
    with pytest.raises(ValueError):
        CostModel(climb_weight=weight)


# --- Boş harita ------------------------------------------------------------


@pytest.mark.parametrize(
    ("start", "goal"),
    [
        ((0, 0, 0), (100, 0, 0)),  # eksen boyunca
        ((0, 0, 0), (100, 100, 0)),  # yüzey köşegeni
        ((0, 0, 0), (50, 50, 50)),  # hacim köşegeni
        ((50, 50, 50), (50, 50, 0)),  # dikey alçalma
    ],
)
def test_empty_map_gives_a_straight_line_along_grid_directions(start, goal):
    world = make_world()
    result = plan_astar(world, start, goal)
    assert_valid(world, start, goal, result)
    assert result.cost == pytest.approx(CostModel().edge(start, goal))


def test_start_and_goal_do_not_have_to_be_grid_nodes():
    world = make_world()
    start, goal = (3.3, 7.1, 12.9), (91.7, 64.2, 33.8)
    assert_valid(world, start, goal, plan_astar(world, start, goal))


def test_start_and_goal_in_the_same_cell_are_joined_directly():
    world = make_world()
    assert len(plan_astar(world, (1, 1, 1), (4, 5, 1)).path) == 2
    assert plan_astar(world, (1, 1, 1), (1, 1, 1)).cost == 0


# --- Engelli harita --------------------------------------------------------


def test_path_goes_through_the_only_gap_in_a_wall():
    world = make_world(
        Box(lower=(50, 0, 0), upper=(52, 65, 50)), Box(lower=(50, 75, 0), upper=(52, 100, 50))
    )
    start, goal = (10, 10, 10), (90, 10, 10)
    result = plan_astar(world, start, goal)
    assert_valid(world, start, goal, result)
    crossing = [p for p in result.path if 50 <= p[0] <= 52]
    assert crossing
    assert all(65 < p[1] < 75 for p in crossing)


def test_wall_between_two_free_nodes_is_not_crossed():
    """Duvar iki ızgara düğümünün arasında: düğümler serbest, aradaki adım değil."""
    wall = Box(lower=(54, 0, 0), upper=(56, 100, 25))
    world = make_world(wall)
    start, goal = (50, 50, 10), (60, 50, 10)
    result = plan_astar(world, start, goal)
    assert_valid(world, start, goal, result)
    assert result.path[:, 2].max() >= 30


def test_climb_weight_decides_between_over_and_around():
    """Alçak ve geniş bina: tırmanmak ucuzsa üstünden, pahalıysa yanından geçilir."""
    world = make_world(Box(lower=(35, 15, 0), upper=(65, 85, 15)))
    start, goal = (0, 50, 10), (100, 50, 10)
    diagonal = math.hypot(10, 10)

    over = plan_astar(world, start, goal, DISTANCE_ONLY)
    assert_valid(world, start, goal, over, DISTANCE_ONLY)
    assert over.cost == pytest.approx(80 + 2 * diagonal)
    assert over.path[:, 2].max() == 20

    expensive_climb = CostModel(climb_weight=10)
    around = plan_astar(world, start, goal, expensive_climb)
    assert_valid(world, start, goal, around, expensive_climb)
    assert around.path[:, 2].max() == 10
    assert around.path[:, 1].min() == 10 or around.path[:, 1].max() == 90


# --- Çözümsüz ve geçersiz durumlar -----------------------------------------


def test_goal_in_a_sealed_room_is_unreachable():
    world = make_world(
        Box(lower=(55, 55, 0), upper=(58, 95, 50)),
        Box(lower=(92, 55, 0), upper=(95, 95, 50)),
        Box(lower=(55, 55, 0), upper=(95, 58, 50)),
        Box(lower=(55, 92, 0), upper=(95, 95, 50)),
    )
    result = plan_astar(world, (10, 10, 10), (75, 75, 10))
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
def test_blocked_endpoints_are_reported(start, goal, status):
    world = make_world(Box(lower=(40, 40, 0), upper=(60, 60, 50)))
    result = plan_astar(world, start, goal)
    assert result.status is status
    assert result.path is None


def test_gap_narrower_than_the_grid_needs_a_finer_grid():
    """Bilinen sınır: ızgara düğümü düşmeyen bir geçidi A* göremez."""
    walls = [
        Box(lower=(48, 0, 0), upper=(52, 43, 50)),
        Box(lower=(48, 47, 0), upper=(52, 100, 50)),
    ]
    start, goal = (10, 45, 10), (90, 45, 10)
    assert make_world(*walls).is_segment_free(start, goal)
    assert plan_astar(make_world(*walls, resolution=10), start, goal).status is Status.NO_PATH
    assert plan_astar(make_world(*walls, resolution=5), start, goal).success


# --- En iyilik: bağımsız Dijkstra ile karşılaştırma ------------------------


def random_small_world(rng):
    obstacles = []
    for _ in range(4):
        corner = rng.uniform(0, 75, size=2)
        size = rng.uniform(10, 30, size=2)
        obstacles.append(
            Box((*corner.tolist(), 0), (*(corner + size).tolist(), rng.uniform(15, 60)))
        )
    obstacles.append(Cylinder(tuple(rng.uniform(20, 80, size=2).tolist()), radius=12))
    hill = Hill(tuple(rng.uniform(0, 100, size=2).tolist()), height=30, sigma=15)
    terrain = Terrain.from_hills((100, 100), cell_size=10, hills=[hill])
    return make_world(*obstacles, terrain=terrain, safety_margin=1)


def dijkstra_costs(world, start, cost_model):
    """``start`` noktasından bütün ızgara düğümlerine en düşük maliyet, sezgisel olmadan."""
    points = {
        index: world.index_to_point(index).tolist()
        for index in itertools.product(*(range(n) for n in world.grid_shape))
    }
    costs = {}
    queue = [
        (cost_model.edge(start, p), n)
        for n, p in points.items()
        if np.abs(np.subtract(p, start)).max() < world.resolution
        and world.is_segment_free(start, p)
    ]
    heapq.heapify(queue)
    while queue:
        cost, node = heapq.heappop(queue)
        if node in costs:
            continue
        costs[node] = cost
        for offset in itertools.product((-1, 0, 1), repeat=3):
            other = tuple(n + o for n, o in zip(node, offset, strict=True))
            if other in points and other not in costs:
                if world.is_segment_free(points[node], points[other]):
                    step = cost_model.edge(points[node], points[other])
                    heapq.heappush(queue, (cost + step, other))
    return {n: (points[n], c) for n, c in costs.items()}


@pytest.mark.parametrize("climb_weight", [0, 1, 5])
@pytest.mark.parametrize("seed", [0, 1])
def test_cost_is_optimal_on_the_grid(seed, climb_weight):
    rng = np.random.default_rng(seed)
    world = random_small_world(rng)
    cost_model = CostModel(climb_weight)

    def free_point():
        while True:
            point = rng.uniform(world.lower, world.upper)
            if world.is_free(point):
                return point.tolist()

    start = free_point()
    reachable = dijkstra_costs(world, start, cost_model)
    assert reachable
    compared = 0
    for _ in range(25):
        goal = free_point()
        if math.dist(start, goal) <= world.resolution:
            continue
        expected = min(
            (
                cost + cost_model.edge(point, goal)
                for point, cost in reachable.values()
                if np.abs(np.subtract(point, goal)).max() < world.resolution
                and world.is_segment_free(point, goal)
            ),
            default=math.inf,
        )
        result = plan_astar(world, start, goal, cost_model)
        assert result.cost == pytest.approx(expected)
        if result.success:
            assert_valid(world, start, goal, result, cost_model)
            compared += 1
    assert compared >= 15


def test_heuristic_reduces_the_search():
    """Düz bir hatta A*, haritadaki 726 düğümün yalnızca küçük bir kısmını açmalı."""
    world = make_world()
    assert math.prod(world.grid_shape) == 726
    assert plan_astar(world, (0, 50, 20), (100, 50, 20)).explored < 30


# --- Gerçek senaryolar -----------------------------------------------------


def test_search_and_rescue_missions_are_solved():
    scenario = load_scenario(SCENARIO_DIR / "arama_kurtarma.yaml")
    for mission in scenario.missions:
        result = plan_astar(scenario.world, mission.start, mission.goal)
        assert_valid(scenario.world, mission.start, mission.goal, result)


@pytest.mark.parametrize("seed", range(5))
def test_paths_in_hard_random_scenarios_are_valid(seed):
    scenario = random_scenario(seed, "hard")
    mission = scenario.missions[0]
    result = plan_astar(scenario.world, mission.start, mission.goal)
    assert_valid(scenario.world, mission.start, mission.goal, result)


def test_result_is_repeatable():
    scenario = random_scenario(3, "medium")
    mission = scenario.missions[0]
    first, second = (plan_astar(scenario.world, mission.start, mission.goal) for _ in range(2))
    np.testing.assert_array_equal(first.path, second.path)
    assert first.explored == second.explored
