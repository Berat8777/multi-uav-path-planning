import math

import numpy as np
import pytest

from uav_planner.scenario import random_scenario
from uav_planner.world import Box, Cylinder, Hill, Terrain, World


def make_world(*obstacles, margin=0.0, terrain=None):
    return World(
        size=(100, 100),
        altitude=(0, 50),
        resolution=10,
        safety_margin=margin,
        obstacles=obstacles,
        terrain=terrain,
    )


BUILDING = Box(lower=(40, 40, 0), upper=(60, 60, 30))
ZONE = Cylinder(center=(50, 50), radius=10)
LOW_ZONE = Cylinder(center=(50, 50), radius=10, z_max=20)


# --- is_free ---------------------------------------------------------------


@pytest.mark.parametrize(
    ("point", "expected"),
    [
        ((0, 0, 0), True),  # sınır içeridedir
        ((100, 100, 50), True),
        ((-0.1, 50, 10), False),
        ((50, 100.1, 10), False),
        ((50, 50, 50.1), False),
        ((math.nan, 50, 10), False),
    ],
)
def test_bounds(point, expected):
    assert make_world().is_free(point) is expected


@pytest.mark.parametrize(
    ("obstacle", "point", "expected"),
    [
        (BUILDING, (50, 50, 10), False),
        (BUILDING, (50, 50, 34.9), False),  # çatının üstü ama payın içinde
        (BUILDING, (50, 50, 35.1), True),
        (BUILDING, (35.1, 50, 10), False),
        (BUILDING, (34.9, 50, 10), True),
        (BUILDING, (35, 50, 10), False),  # tam sınır dolu sayılır
        (ZONE, (50, 50, 50), False),  # üst sınırı olmayan bölge
        (ZONE, (64.9, 50, 10), False),
        (ZONE, (65.1, 50, 10), True),
        (ZONE, (61, 61, 10), True),  # dairenin dışı, çevreleyen karenin içi
        (LOW_ZONE, (50, 50, 24.9), False),
        (LOW_ZONE, (50, 50, 25.1), True),
    ],
)
def test_obstacles_are_inflated_by_margin(obstacle, point, expected):
    assert make_world(obstacle, margin=5).is_free(point) is expected


# --- is_segment_free -------------------------------------------------------


@pytest.mark.parametrize(
    ("obstacle", "a", "b", "expected"),
    [
        (BUILDING, (0, 50, 10), (100, 50, 10), False),  # içinden geçer
        (BUILDING, (0, 50, 40), (100, 50, 40), True),  # üstünden geçer
        (BUILDING, (0, 50, 10), (30, 50, 10), True),  # önünde durur
        (BUILDING, (50, 50, 50), (50, 50, 31), True),  # dikey, çatıya değmez
        (BUILDING, (50, 50, 50), (50, 50, 10), False),  # dikey, çatıyı deler
        (BUILDING, (30, 45, 10), (45, 30, 10), True),  # köşeyi dışarıdan geçer
        (BUILDING, (35, 50, 10), (50, 35, 10), False),  # köşeyi keser
        (BUILDING, (0, 50, 0), (100, 50, 50), False),  # tırmanır ama yetişemez
        (ZONE, (0, 50, 10), (100, 50, 10), False),
        (ZONE, (0, 60.1, 10), (100, 60.1, 10), True),
        (ZONE, (50, 50, 0), (50, 50, 50), False),  # merkezde dikey
        (ZONE, (70, 50, 0), (70, 50, 50), True),  # dışarıda dikey
        (LOW_ZONE, (0, 50, 21), (100, 50, 21), True),
        (LOW_ZONE, (0, 50, 0), (100, 50, 50), False),  # yandan girer, üstten çıkar
        (LOW_ZONE, (0, 50, 10), (100, 50, 50), True),  # varmadan üstüne tırmanır
        (LOW_ZONE, (50, 50, 50), (50, 50, 10), False),
    ],
)
def test_segment_against_one_obstacle(obstacle, a, b, expected):
    world = make_world(obstacle)
    assert world.is_segment_free(a, b) is expected
    assert world.is_segment_free(b, a) is expected


def test_wall_thinner_than_any_sampling_step_is_not_missed():
    world = make_world(Box(lower=(50, 0, 0), upper=(50.0001, 100, 50)))
    assert world.is_free((49, 50, 10)) and world.is_free((51, 50, 10))
    assert not world.is_segment_free((0, 50, 10), (100, 50, 10))


def test_segment_leaving_the_map_is_blocked():
    assert not make_world().is_segment_free((50, 50, 10), (50, 101, 10))


def test_malformed_point_is_rejected():
    with pytest.raises(ValueError, match="x, y, z"):
        make_world().is_free((1, 2))


# --- Arazi -----------------------------------------------------------------


def test_terrain_interpolates_between_grid_heights():
    terrain = Terrain([[0, 0], [10, 20]], cell_size=10)
    assert terrain.height_at(0, 5) == pytest.approx(0)
    assert terrain.height_at(10, 5) == pytest.approx(15)
    assert terrain.height_at(5, 5) == pytest.approx(7.5)


def test_terrain_margin_is_height_above_ground():
    world = make_world(margin=5, terrain=Terrain(np.full((2, 2), 20.0), cell_size=100))
    assert not world.is_free((50, 50, 25))
    assert world.is_free((50, 50, 25.1))


def test_segment_hits_ridge_between_free_endpoints():
    heights = np.zeros((11, 11))
    heights[5, :] = 30  # x = 50 boyunca bir sırt
    world = make_world(terrain=Terrain(heights, cell_size=10))
    assert not world.is_segment_free((0, 50, 20), (100, 50, 20))
    assert world.is_segment_free((0, 50, 31), (100, 50, 31))


def test_clearance_minimum_inside_a_cell_is_found():
    # h(x, y) = x*y/100 yüzeyinde (0,10) -> (10,0) köşegeni: h, tam ortada 0.25*tepe.
    terrain = Terrain([[0, 0], [0, 40]], cell_size=10)
    a, b = np.array([0.0, 10.0, 12.0]), np.array([10.0, 0.0, 12.0])
    assert terrain.min_clearance(a, b) == pytest.approx(2.0)
    # Eğimli uçuşta en küçük değer ortada değildir: f(t) = 12 + 4t - 40t(1 - t).
    b[2] = 16.0
    assert terrain.min_clearance(a, b) == pytest.approx(12 - 36**2 / 160)


# --- Bağımsız yöntemle karşılaştırma ---------------------------------------


@pytest.mark.parametrize("difficulty", ["easy", "medium", "hard"])
def test_exact_segment_check_agrees_with_dense_sampling(difficulty):
    """Analitik sonuç, parçanın sık örneklenmesiyle iki yönde de tutarlı olmalı.

    Örneklemede çarpışma varsa analitik kontrol de bulmalı. Tersi yönde analitik
    çarpışma, örnekler arasına düşen bir sıyırma olabilir; bu yüzden payı biraz
    büyütülmüş dünyada örneklemenin de çarpışma görmesi beklenir.
    """
    world = random_scenario(seed=1, difficulty=difficulty).world
    slack = 2.0
    wider = World(
        size=tuple(world.upper[:2]),
        altitude=(world.lower[2], world.upper[2]),
        resolution=world.resolution,
        safety_margin=world.safety_margin + slack,
        obstacles=world.obstacles,
        terrain=world.terrain,
    )
    rng = np.random.default_rng(0)
    outcomes = []
    for _ in range(150):
        a = rng.uniform(world.lower, world.upper)
        step = rng.normal(size=3) * (120, 120, 30)
        b = np.clip(a + step, world.lower, world.upper)
        count = math.ceil(np.linalg.norm(b - a)) + 1  # örnek aralığı en çok 1 m
        samples = [a + t * (b - a) for t in np.linspace(0, 1, count)]
        free = world.is_segment_free(a, b)
        outcomes.append(free)
        if free:
            assert all(world.is_free(p) for p in samples)
        else:
            assert not all(wider.is_free(p) for p in samples)
    assert 10 < sum(outcomes) < 140  # iki durum da gerçekten sınanmış olmalı


def test_zero_length_segment_matches_point_check():
    world = random_scenario(seed=2, difficulty="hard").world
    rng = np.random.default_rng(0)
    results = set()
    for point in rng.uniform(world.lower, world.upper, size=(300, 3)):
        assert world.is_segment_free(point, point) is world.is_free(point)
        results.add(world.is_free(point))
    assert results == {True, False}


# --- Izgara ----------------------------------------------------------------


def test_grid_covers_the_map_including_both_ends():
    world = World(size=(100, 60), altitude=(30, 50), resolution=10)
    assert world.grid_shape == (11, 7, 3)
    assert world.index_to_point((0, 0, 0)).tolist() == [0, 0, 30]
    assert world.index_to_point((10, 6, 2)).tolist() == [100, 60, 50]


def test_grid_size_survives_floating_point_rounding():
    # 0.3 / 0.1 kayan noktalı sayılarla 2.999... çıkar; son düğüm kaybolmamalı.
    world = World(size=(0.3, 0.3), altitude=(0, 0.3), resolution=0.1)
    assert world.grid_shape == (4, 4, 4)


def test_grid_stays_inside_when_resolution_does_not_divide_the_size():
    world = World(size=(95, 95), altitude=(0, 45), resolution=10)
    assert world.grid_shape == (10, 10, 5)
    assert world.point_to_index((95, 95, 45)) == (9, 9, 4)


@pytest.mark.parametrize("resolution", [0.1, 0.3, 0.7, 7, 20])
def test_index_and_point_conversions_are_inverse(resolution):
    world = World(size=(21, 21), altitude=(2.1, 21), resolution=resolution)
    last = tuple(n - 1 for n in world.grid_shape)
    for index in ((0, 0, 0), last):
        point = world.index_to_point(index)
        assert world.in_bounds(point)
        assert world.point_to_index(point) == index


def test_point_outside_the_map_has_no_index():
    with pytest.raises(ValueError, match="harita dışında"):
        make_world().point_to_index((0, 0, 51))


# --- Geçersiz girdiler -----------------------------------------------------


@pytest.mark.parametrize(
    "build",
    [
        lambda: Box(lower=(0, 0, 10), upper=(10, 10, 10)),
        lambda: Cylinder(center=(0, 0), radius=0),
        lambda: Cylinder(center=(0, math.nan), radius=5),
        lambda: Cylinder(center=(0, 0), radius=5, z_min=10, z_max=5),
        lambda: Hill(center=(0, 0), height=10, sigma=0),
        lambda: Terrain([[1.0]], cell_size=10),
        lambda: Terrain([[0, math.nan], [0, 0]], cell_size=10),
        lambda: World(size=(0, 10), altitude=(0, 10), resolution=1),
        lambda: World(size=(10, 10), altitude=(10, 10), resolution=1),
        lambda: World(size=(10, 10), altitude=(0, 10), resolution=0),
        lambda: World(size=(10, 10), altitude=(0, 10), resolution=1, safety_margin=-1),
        lambda: make_world(terrain=Terrain(np.zeros((2, 2)), cell_size=50)),
    ],
)
def test_invalid_input_is_rejected(build):
    with pytest.raises(ValueError):
        build()
