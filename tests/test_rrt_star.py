import math
from itertools import pairwise

import numpy as np
import pytest
from helpers import assert_valid, make_world

from uav_planner.planning import CostModel, Status
from uav_planner.rrt_star import RRTStarConfig, _steer, _Tree, plan_rrt_star
from uav_planner.scenario import random_scenario
from uav_planner.world import Box


def test_steer_is_limited_by_the_step_size():
    assert _steer((0, 0, 0), (30, 0, 40), step_size=10) == pytest.approx((6, 0, 8))
    assert _steer((0, 0, 0), (3, 0, 4), step_size=10) == (3, 0, 4)


@pytest.mark.parametrize(
    "settings",
    [
        {"max_iterations": 0},
        {"step_size": 0},
        {"step_size": math.inf},
        {"goal_bias": -0.1},
        {"goal_bias": 1},
    ],
)
def test_invalid_settings_are_rejected(settings):
    with pytest.raises(ValueError):
        RRTStarConfig(**settings)


# --- Ağacın değişmezleri ---------------------------------------------------


def test_every_insertion_keeps_the_tree_locally_optimal():
    """Ebeveyn seçimi ve yeniden bağlama, her eklemeden sonra doğrudan sınanır."""
    world = make_world(Box(lower=(40, 20, 0), upper=(60, 80, 30)))
    cost_model = CostModel(climb_weight=3)  # Yön hatası maliyette açıkça görünsün.
    config = RRTStarConfig(max_iterations=300, step_size=30)
    tree = _Tree(world, cost_model, config, (5.0, 5.0, 5.0))
    rng = np.random.default_rng(0)
    rewired = 0

    for _ in range(config.max_iterations):
        nearest = tree.nearest(target := tuple(rng.uniform(world.lower, world.upper).tolist()))
        distances = [math.dist(target, p) for p in tree.points]
        assert distances[nearest] == min(distances)

        point = _steer(tree.points[nearest], target, config.step_size)
        if not world.is_segment_free(tree.points[nearest], point):
            continue
        near = tree._near(point)
        parents_before = list(tree.parent)
        node = tree.insert(point, nearest)
        rewired += tree.parent[:node] != parents_before

        for other in near:
            if world.is_segment_free(tree.points[other], point):
                through_other = tree.cost[other] + cost_model.edge(tree.points[other], point)
                assert tree.cost[node] <= through_other + 1e-9
            if world.is_segment_free(point, tree.points[other]):
                through_node = tree.cost[node] + cost_model.edge(point, tree.points[other])
                assert tree.cost[other] <= through_node + 1e-9

    assert rewired > 20
    # Maliyetler, taşınan alt ağaçlarda da kökten itibaren doğru kalmalı.
    for node in range(len(tree.points)):
        path = tree.path_to(node)
        assert path[0] == (5.0, 5.0, 5.0)
        assert tree.cost[node] == pytest.approx(cost_model.path(path))
        assert all(world.is_segment_free(a, b) for a, b in pairwise(path))


def test_connection_radius_shrinks_but_never_exceeds_the_step():
    tree = _Tree(make_world(), CostModel(), RRTStarConfig(5000, step_size=30), (50.0, 50.0, 25.0))
    rng = np.random.default_rng(0)
    farthest = []
    for count in (10, 5000):
        while len(tree.points) < count:
            tree.insert(tuple(rng.uniform((0, 0, 0), (100, 100, 50)).tolist()), 0)
        near = tree._near((50.0, 50.0, 25.0))
        farthest.append(max(math.dist(tree.points[n], (50, 50, 25)) for n in near))
    # Karaman ve Frazzoli formülü, elle: V = 100*100*50, n = 5001.
    volume_term = 100 * 100 * 50 / (4 / 3 * math.pi)
    expected = 2 * (4 / 3 * volume_term * math.log(5001) / 5001) ** (1 / 3)
    assert farthest[0] <= 30
    assert 0.9 * expected < farthest[1] <= expected


# --- Planlayıcı davranışı --------------------------------------------------


def test_seed_controls_the_result():
    world = make_world(Box(lower=(40, 20, 0), upper=(60, 80, 50)))
    config = RRTStarConfig(max_iterations=300, step_size=30)
    paths = [
        plan_rrt_star(world, (5, 50, 10), (95, 50, 10), config=config, seed=s).path
        for s in (1, 1, 2)
    ]
    np.testing.assert_array_equal(paths[0], paths[1])
    assert not np.array_equal(paths[0], paths[2])


def test_more_iterations_never_make_the_path_worse():
    scenario = random_scenario(0, "medium")
    mission = scenario.missions[0]
    costs = [
        plan_rrt_star(
            scenario.world, mission.start, mission.goal, config=RRTStarConfig(max_iterations=n)
        ).cost
        for n in (250, 500, 1000, 2000)
    ]
    assert all(later <= earlier + 1e-9 for earlier, later in pairwise(costs))
    assert costs[-1] < costs[0]


def test_cost_approaches_the_optimum_on_an_empty_map():
    """Boş haritada en iyi yol bellidir: düz çizgi."""
    world = make_world()
    start, goal = (5, 10, 10), (95, 70, 30)
    config = RRTStarConfig(max_iterations=3000, step_size=25)
    optimum = CostModel().edge(start, goal)
    for seed in range(3):
        result = plan_rrt_star(world, start, goal, config=config, seed=seed)
        assert_valid(world, start, goal, result)
        assert result.cost < 1.03 * optimum


def test_path_segments_are_not_longer_than_the_step():
    world = make_world()
    config = RRTStarConfig(max_iterations=500, step_size=20)
    path = plan_rrt_star(world, (5, 5, 5), (95, 95, 45), config=config).path
    assert np.linalg.norm(np.diff(path, axis=0), axis=1).max() <= 20 + 1e-9


def test_goal_within_one_step_is_joined_before_sampling():
    """İlk örnek hangi yöne düşerse düşsün, yakındaki hedefe doğrudan bağlanılır."""
    config = RRTStarConfig(max_iterations=1, step_size=12, goal_bias=0)
    for seed in range(10):
        result = plan_rrt_star(make_world(), (50, 50, 10), (60, 50, 10), config=config, seed=seed)
        assert result.cost == pytest.approx(10)


def test_goal_bias_finds_a_first_path_sooner():
    world = make_world()

    def solved(goal_bias):
        config = RRTStarConfig(max_iterations=15, step_size=15, goal_bias=goal_bias)
        return sum(
            plan_rrt_star(world, (5, 5, 5), (95, 95, 45), config=config, seed=s).success
            for s in range(30)
        )

    assert solved(0.0) < 10 < 25 < solved(0.7)


def test_too_few_iterations_can_miss_an_existing_path():
    """Bilinen sınır: NO_PATH, yolun olmadığını kanıtlamaz."""
    world = make_world(
        Box(lower=(50, 0, 0), upper=(52, 65, 50)), Box(lower=(50, 75, 0), upper=(52, 100, 50))
    )
    start, goal = (10, 10, 10), (90, 10, 10)
    few, many = (
        plan_rrt_star(world, start, goal, config=RRTStarConfig(max_iterations=n)) for n in (5, 3000)
    )
    assert few.status is Status.NO_PATH
    assert many.success
