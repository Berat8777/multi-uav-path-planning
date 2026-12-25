import itertools
import math
from itertools import pairwise

import numpy as np
import pytest
from helpers import make_world

from uav_planner.astar import plan_astar
from uav_planner.planning import CostModel
from uav_planner.rrt_star import plan_rrt_star
from uav_planner.scenario import random_scenario
from uav_planner.smoothing import coordinated_turn_radius, round_corners, shortcut, smooth_path
from uav_planner.world import Box

RIGHT_ANGLE = [(10, 50, 10), (50, 50, 10), (50, 90, 10)]


def is_free(world, path):
    return all(world.is_segment_free(a, b) for a, b in pairwise(path))


def circle_radius(a, b, c):
    """Üç noktadan geçen çemberin yarıçapı: üç kenarın çarpımı / (4 * üçgenin alanı)."""
    double_area = np.linalg.norm(np.cross(b - a, c - a))
    return math.dist(a, b) * math.dist(b, c) * math.dist(a, c) / (2 * double_area)


# --- Kestirme --------------------------------------------------------------


def test_points_on_a_straight_line_are_dropped():
    path = [(x, 50, 10) for x in range(0, 101, 10)]
    assert shortcut(make_world(), path).tolist() == [[0, 50, 10], [100, 50, 10]]


def test_shortcut_does_not_cut_through_an_obstacle():
    world = make_world(Box(lower=(40, 40, 0), upper=(60, 100, 50)))
    path = [(10, 60, 10), (10, 40, 10), (30, 30, 10), (70, 30, 10), (90, 40, 10), (90, 60, 10)]
    result = shortcut(world, path)
    assert result.tolist() == [[10, 60, 10], [30, 30, 10], [70, 30, 10], [90, 60, 10]]


@pytest.mark.parametrize("seed", range(8))
def test_shortcut_finds_the_cheapest_subset(seed):
    """Sonuç, bütün alt kümeleri tek tek deneyen kaba kuvvetle aynı maliyette olmalı."""
    world = make_world(
        Box(lower=(30, 0, 0), upper=(40, 60, 35)), Box(lower=(60, 40, 0), upper=(70, 100, 35))
    )
    cost_model = CostModel(climb_weight=2)
    rng = np.random.default_rng(seed)
    path = [rng.uniform(world.lower, world.upper)]
    while not world.is_free(path[0]):
        path = [rng.uniform(world.lower, world.upper)]
    while len(path) < 9:
        point = rng.uniform(world.lower, world.upper)
        if world.is_segment_free(path[-1], point):
            path.append(point)

    subsets = (
        [path[0], *middle, path[-1]]
        for size in range(8)
        for middle in itertools.combinations(path[1:-1], size)
    )
    cheapest = min(cost_model.path(s) for s in subsets if is_free(world, s))
    result = shortcut(world, path, cost_model)
    assert is_free(world, result)
    assert cost_model.path(result) == pytest.approx(cheapest)


# --- Köşe yuvarlama --------------------------------------------------------


def test_right_angle_becomes_a_tangent_arc():
    result = round_corners(make_world(), RIGHT_ANGLE, radius=20)
    assert result.corner_radii == (20,)
    path = result.path
    # 90 derecede teğet noktası köşeden tam yarıçap kadar uzaktadır.
    expected_ends = [(10, 50, 10), (30, 50, 10), (50, 70, 10), (50, 90, 10)]
    np.testing.assert_allclose(path[[0, 1, -2, -1]], expected_ends)
    center = np.array([30, 70, 10])
    arc = path[1:-1]
    np.testing.assert_allclose(np.linalg.norm(arc - center, axis=1), 20)
    # Kirişlerin yaydan sapması toleransı aşmamalı.
    middles = (arc[:-1] + arc[1:]) / 2
    assert np.linalg.norm(middles - center, axis=1).min() >= 20 - 0.1


@pytest.mark.parametrize("seed", range(5))
def test_reported_radius_matches_the_measured_one_in_3d(seed):
    rng = np.random.default_rng(seed)
    radius = 0
    while radius != 8:  # Yayın iki yanında da düz parça kalan bir köşe seç.
        path = rng.uniform((0, 0, 0), (100, 100, 50), size=(3, 3))
        result = round_corners(make_world(), path, radius=8)
        radius = result.min_turn_radius
    arc = result.path[1:-1]
    assert len(arc) >= 3
    for a, b, c in zip(arc, arc[1:], arc[2:], strict=False):
        assert circle_radius(a, b, c) == pytest.approx(result.min_turn_radius)
    # Teğetlik: düz parça ile ilk kiriş arasındaki açı kiriş adımının yarısıdır. 0.1 m
    # toleransta bu açının kosinüsü en az 1 - 0.1/r olur.
    for (a, b), (c, d) in (((path[0], arc[0]), arc[:2]), (arc[-2:], (arc[-1], path[2]))):
        cosine = np.dot(b - a, d - c) / (math.dist(a, b) * math.dist(c, d))
        assert cosine >= 1 - 0.1 / result.min_turn_radius - 1e-9


def test_radius_is_limited_by_the_room_on_the_segments():
    # Tek köşe: 40 metrelik parçaların tamamı kullanılabilir, 90 derecede r = 40.
    assert round_corners(make_world(), RIGHT_ANGLE, 1000).corner_radii == pytest.approx((40,))
    # İki köşe ortadaki 40 metreyi paylaşır, her birine 20 metre düşer.
    path = [(10, 10, 10), (50, 10, 10), (50, 50, 10), (90, 50, 10)]
    result = round_corners(make_world(), path, 1000)
    assert result.corner_radii == pytest.approx((20, 20))
    # Yaylar ortada birleşir ve orada yapay bir kısa parça kalmaz.
    assert np.linalg.norm(np.diff(result.path, axis=0), axis=1).min() > 1
    assert result.max_climb_angle == 0


def test_tightest_corner_determines_the_turn_radius():
    path = [(10, 10, 10), (50, 10, 10), (50, 90, 10), (60, 90, 10)]
    result = round_corners(make_world(), path, 1000)
    assert result.corner_radii == pytest.approx((40, 10))
    assert result.min_turn_radius == pytest.approx(10)


def test_arc_hitting_an_obstacle_is_tightened():
    """Köşeler serbest ama yay iç taraftaki binaya çarpıyor: yarıçap küçülmeli."""
    building = Box(lower=(20, 56, 0), upper=(44, 80, 50))
    world = make_world(building)
    assert is_free(world, RIGHT_ANGLE)
    assert not is_free(world, round_corners(make_world(), RIGHT_ANGLE, radius=30).path)
    result = round_corners(world, RIGHT_ANGLE, radius=30)
    assert is_free(world, result.path)
    assert 5 < result.min_turn_radius < 30


def test_corner_is_left_sharp_when_no_arc_fits():
    world = make_world(Box(lower=(20, 50.05, 0), upper=(49.95, 80, 50)))
    result = round_corners(world, RIGHT_ANGLE, radius=30)
    assert result.min_turn_radius == 0
    np.testing.assert_allclose(result.path, RIGHT_ANGLE)


def test_reversing_direction_is_reported_as_a_sharp_corner():
    result = round_corners(make_world(), [(10, 50, 10), (60, 50, 10), (20, 50, 10)], radius=30)
    assert result.min_turn_radius == 0


def test_repeated_points_do_not_hide_a_corner():
    repeated = [RIGHT_ANGLE[0], RIGHT_ANGLE[1], RIGHT_ANGLE[1], RIGHT_ANGLE[2]]
    expected = round_corners(make_world(), RIGHT_ANGLE, radius=20)
    result = round_corners(make_world(), repeated, radius=20)
    assert result.corner_radii == expected.corner_radii
    np.testing.assert_allclose(result.path, expected.path)


def test_straight_path_has_no_turn():
    path = [(0, 50, 10), (40, 50, 10), (100, 50, 10)]
    result = round_corners(make_world(), path, radius=20)
    assert result.path.tolist() == [list(p) for p in path]
    assert result.min_turn_radius == math.inf


def test_start_equal_to_goal_keeps_both_ends():
    assert len(round_corners(make_world(), [(1, 1, 1), (1, 1, 1)], radius=20).path) == 2


# --- Uçulabilirlik ölçüleri ------------------------------------------------


def test_climb_angle_ignores_descent():
    up_and_down = [(0, 50, 10), (40, 50, 20), (50, 50, 0)]
    result = round_corners(make_world(), up_and_down, radius=0.5)
    assert result.max_climb_angle == pytest.approx(math.degrees(math.atan2(10, 40)))


def test_coordinated_turn_radius():
    # tan(45) = 1: yarıçap doğrudan v^2 / g.
    assert coordinated_turn_radius(speed=20, bank_angle=45) == pytest.approx(400 / 9.81)
    assert coordinated_turn_radius(40, 45) == pytest.approx(4 * coordinated_turn_radius(20, 45))


@pytest.mark.parametrize("speed, bank_angle", [(0, 30), (20, 0), (20, 90)])
def test_invalid_turn_is_rejected(speed, bank_angle):
    with pytest.raises(ValueError):
        coordinated_turn_radius(speed, bank_angle)


@pytest.mark.parametrize("radius", [0, -5, math.inf, math.nan])
def test_invalid_radius_is_rejected(radius):
    with pytest.raises(ValueError):
        smooth_path(make_world(), RIGHT_ANGLE, radius)


# --- Gerçek yollar ---------------------------------------------------------


@pytest.mark.parametrize("plan", [plan_astar, plan_rrt_star])
@pytest.mark.parametrize("seed", range(6))
def test_smoothed_paths_stay_free_and_do_not_get_costlier(plan, seed):
    scenario = random_scenario(seed, "hard")
    mission = scenario.missions[0]
    planned = plan(scenario.world, mission.start, mission.goal)
    result = smooth_path(scenario.world, planned.path, radius=70)
    assert is_free(scenario.world, result.path)
    np.testing.assert_allclose(result.path[0], mission.start)
    np.testing.assert_allclose(result.path[-1], mission.goal)
    assert CostModel().path(result.path) <= planned.cost + 1e-6
    assert result.min_turn_radius <= 70 or result.min_turn_radius == math.inf
