import heapq
import itertools
import math
from functools import cache
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from uav_planner.astar import plan_astar
from uav_planner.multi_uav import (
    Decision,
    Failure,
    FleetConfig,
    FleetPlan,
    FleetPlanner,
    ReservationTable,
    Trajectory,
    closest_approach,
)
from uav_planner.planning import CostModel
from uav_planner.scenario import Mission, load_scenario, random_scenario
from uav_planner.world import Box, World

SCENARIO_DIR = Path(__file__).parents[1] / "scenarios"


def fly(*stops):
    """(tik, nokta) çiftlerinden bir saniyelik tiklerle yörünge kurar."""
    ticks, points = zip(*stops, strict=True)
    return Trajectory(ticks, np.array(points, dtype=float), tick_duration=1.0)


def open_world(**kwargs):
    return World(size=(200, 200), altitude=(0, 100), resolution=20, **kwargs)


def sampled_separation(plans):
    """Ayrımı, planlayıcının formülünden bağımsız olarak 0,01 saniyelik örneklerle ölçer."""
    flown = [p.trajectory for p in plans if p.success]
    end = max(t.arrival_time for t in flown) + 1
    times = np.arange(0, end, 0.01)
    tracks = [
        np.stack([np.interp(times, t.times, axis, left=np.nan) for axis in t.points.T], axis=1)
        for t in flown
    ]
    distances = [np.linalg.norm(a - b, axis=1) for a, b in itertools.combinations(tracks, 2)]
    return min(np.nanmin(d) for d in distances)


def assert_safe(world, missions, plan, config):
    """Uçan her İHA engellerden, hız sınırından ve diğerlerinden yana güvende olmalı."""
    for mission, uav in zip(missions, plan.plans, strict=True):
        if not uav.success:
            continue
        points, times = uav.trajectory.points, uav.trajectory.times
        np.testing.assert_allclose(points[0], mission.start)
        np.testing.assert_allclose(points[-1][:2], mission.goal[:2])
        assert all(world.is_segment_free(a, b) for a, b in pairwise(points))
        speeds = np.linalg.norm(np.diff(points, axis=0), axis=1) / np.diff(times)
        assert speeds.max() <= config.speed + 1e-9
    if sum(p.success for p in plan.plans) > 1:
        assert plan.min_separation >= config.min_separation - 1e-6
        assert sampled_separation(plan.plans) >= config.min_separation - 1e-6


# --- En yakın geçiş --------------------------------------------------------


@pytest.mark.parametrize(
    ("a", "b", "expected"),
    [
        # Kafa kafaya: tam ortada çarpışırlar, oysa tik anlarında aralarında 10 m var.
        (fly((0, (0, 0, 0)), (1, (10, 0, 0))), fly((0, (10, 0, 0)), (1, (0, 0, 0))), 0),
        # Paralel uçuş.
        (fly((0, (0, 0, 0)), (4, (40, 0, 0))), fly((0, (0, 7, 0)), (4, (40, 7, 0))), 7),
        # Aynı noktadan farklı anlarda geçiş: b, a'nın 10 m gerisinden dik keser.
        (fly((0, (0, 0, 0)), (4, (40, 0, 0))), fly((0, (20, -30, 0)), (4, (20, 10, 0))), 50**0.5),
        # Varan İHA yerinde asılı kalır, diğeri sonradan 3 m üstünden geçer.
        (fly((0, (0, 0, 0)), (1, (10, 0, 0))), fly((0, (90, 0, 3)), (9, (0, 0, 3))), 3),
        # b kalktığında a çoktan uzaktadır; kalkıştan önce b yerde sayılır.
        (fly((0, (0, 0, 0)), (5, (50, 0, 0))), fly((5, (0, 0, 0)), (6, (0, 10, 0))), 50),
    ],
)
def test_closest_approach(a, b, expected):
    assert closest_approach(a, b) == pytest.approx(expected)
    assert closest_approach(b, a) == pytest.approx(expected)


def test_position_is_unknown_before_takeoff_and_fixed_after_arrival():
    trajectory = fly((2, (0, 0, 0)), (4, (20, 0, 0)))
    positions = trajectory.positions([1, 3, 9])
    assert np.isnan(positions[0]).all()
    assert positions[1:].tolist() == [[10, 0, 0], [20, 0, 0]]


# --- Rezervasyon tablosu ---------------------------------------------------


def test_swap_between_ticks_is_rejected():
    """İki İHA yer değiştiriyor: hiçbir tik anında yakın değiller ama yolda çarpışırlar."""
    table = ReservationTable(min_separation=10)
    a, b = (0, 0, 0), (20, 0, 0)
    table.add(fly((0, a), (1, b), (2, (40, 0, 0))))
    assert not table.is_move_safe(b, a, tick=0, duration=1)
    assert table.is_move_safe(b, (20, 20, 0), tick=2, duration=1)


def test_reservations_exist_only_after_takeoff_and_stay_after_arrival():
    table = ReservationTable(min_separation=10)
    here, there = (0, 0, 0), (50, 0, 0)
    table.add(fly((3, here), (8, there)))
    assert table.is_move_safe(here, here, tick=2, duration=1) is False  # 3. tikte kalkar
    assert table.is_move_safe(here, here, tick=1, duration=1)
    assert not table.is_move_safe(there, there, tick=100, duration=1)
    assert table.is_parked_near((50, 9, 0)) and not table.is_parked_near((50, 10, 0))
    assert table.first_safe_tick(here, 0) == 0
    assert table.first_safe_tick(here, 3) == 4
    assert table.first_safe_tick(there, 8) is None
    # Nokta şimdi boş, ama ileride oraya biri gelecek.
    assert not table.is_free_forever(there, 0)
    assert table.is_free_forever(here, 4)


def test_earlier_reservations_survive_a_longer_one():
    table = ReservationTable(min_separation=10)
    table.add(fly((0, (0, 0, 0)), (1, (10, 0, 0))))
    table.add(fly((0, (0, 90, 0)), (9, (90, 90, 0))))
    assert table.last_tick == 9
    assert not table.is_move_safe((10, 0, 0), (10, 0, 0), tick=7, duration=1)
    assert not table.is_move_safe((90, 90, 0), (90, 90, 0), tick=7, duration=3)


# --- Zaman-uzay A* ---------------------------------------------------------


@pytest.mark.parametrize("seed", range(4))
def test_alone_in_the_air_it_matches_plain_astar(seed):
    """Başka İHA yokken, ayrı yazılmış iki A* aynı maliyeti bulmalı ve hiç beklememeli."""
    scenario = random_scenario(seed, "medium")
    mission = scenario.missions[0]
    plan = FleetPlanner(scenario.world).plan([mission]).plans[0]
    assert plan.decision is Decision.GO
    expected = plan_astar(scenario.world, mission.start, mission.goal).cost
    assert CostModel().path(plan.trajectory.points) == pytest.approx(expected)
    assert np.linalg.norm(np.diff(plan.trajectory.points, axis=0), axis=1).min() > 0


def test_endpoints_on_grid_nodes_do_not_waste_time():
    mission = Mission("a", (0, 0, 0), (100, 0, 0))
    trajectory = FleetPlanner(open_world()).plan([mission]).plans[0].trajectory
    assert trajectory.arrival_time == pytest.approx(100 / 20)
    assert (np.diff(trajectory.ticks) > 0).all()


def test_guidance_cost_charges_climb_in_the_flight_direction():
    planner = FleetPlanner(open_world(), cost_model=CostModel(climb_weight=2))
    below, above = (5, 5, 0), (5, 5, 5)
    assert planner._costs_to((100.0, 100.0, 80.0))[below] == pytest.approx(80 + 2 * 80)
    assert planner._costs_to((100.0, 100.0, 20.0))[above] == pytest.approx(80)


def test_goal_is_not_occupied_before_a_later_passage():
    """b hedefine 4 saniyede varabilir, ama a 8. saniyede oradan geçecektir."""
    world = open_world()
    missions = [
        Mission("a", (0, 100, 40), (200, 100, 40)),
        Mission("b", (160, 20, 40), (160, 100, 40)),
    ]
    plan = FleetPlanner(world).plan(missions)
    assert plan.success
    assert plan.plans[1].trajectory.arrival_time > 8
    assert_safe(world, missions, plan, FleetConfig())


def brute_force_cost(world, start, goal, table, horizon):
    """Tek katlı küçük dünyada, sezgisel ve durum indirgemesi olmadan zaman-uzay Dijkstra."""
    nx, ny, _ = world.grid_shape
    half = world.resolution / 2
    queue, done = [(0.0, 0, start)], set()
    while queue:
        cost, tick, node = heapq.heappop(queue)
        if (tick, node) in done:
            continue
        done.add((tick, node))
        here = world.index_to_point(node)
        if node == goal and table.is_free_forever(here, tick):
            return cost
        for dx, dy in itertools.product((-1, 0, 1), repeat=2):
            other = (node[0] + dx, node[1] + dy, 0)
            if not (0 <= other[0] < nx and 0 <= other[1] < ny):
                continue
            there = world.index_to_point(other)
            length = math.dist(here, there)
            duration = {0: 1, 1: 2, 2: 3}[abs(dx) + abs(dy)]
            if (
                tick + duration <= horizon
                and world.is_segment_free(here, there)
                and table.is_move_safe(tuple(here), tuple(there), tick, duration)
            ):
                heapq.heappush(queue, (cost + (length or half), tick + duration, other))
    return math.inf


@pytest.mark.parametrize("seed", range(12))
def test_route_around_traffic_is_optimal(seed):
    """Kaba kuvvetle aynı sonuç: ya aynı maliyetli rota ya da rotanın olmadığı bilgisi.

    Tohum 1, 9 ve 11'de çözüm yoktur; diğerlerinde vardır.
    """
    rng = np.random.default_rng(seed)
    world = World(
        size=(120, 120),
        altitude=(0, 5),
        resolution=20,
        obstacles=[Box((50, 50, 0), (70, 70, 5))],
    )
    planner = FleetPlanner(world, FleetConfig(speed=10, min_separation=25))
    table = ReservationTable(25)
    for y in (20.0, 100.0):
        stops = [(0, (120.0, y, 0)), (int(rng.integers(8, 16)), (0.0, y, 0))]
        ticks, points = zip(*stops, strict=True)
        table.add(Trajectory(ticks, np.array(points), planner.tick_duration))
    start, goal = (int(rng.integers(1, 5)), 0, 0), (int(rng.integers(1, 5)), 6, 0)
    a, b = (tuple(world.index_to_point(n).tolist()) for n in (start, goal))

    result = planner._search(a, b, 0, table)
    expected = brute_force_cost(world, start, goal, table, horizon=40)
    assert math.isfinite(expected) == (seed not in (1, 9, 11))
    if math.isinf(expected):
        assert result is Failure.NO_ROUTE
        return
    moves = np.linalg.norm(np.diff(result.points, axis=0), axis=1)
    assert np.where(moves > 0, moves, world.resolution / 2).sum() == pytest.approx(expected)


# --- Filo ------------------------------------------------------------------


@cache
def shared_gap():
    """Planlayıcı bir kez kurulur ve hesaplarını sıralar arasında paylaşır."""
    scenario = load_scenario(SCENARIO_DIR / "ortak_gecit.yaml")
    return scenario, FleetPlanner(scenario.world)


@pytest.mark.parametrize("order", list(itertools.permutations(range(3))))
def test_shared_gap_is_crossed_safely_in_every_order(order):
    scenario, planner = shared_gap()
    plan = planner.plan(scenario.missions, order)
    assert plan.success
    assert [p.name for p in plan.plans] == [m.name for m in scenario.missions]
    assert_safe(scenario.world, scenario.missions, plan, planner.config)


def test_without_coordination_the_shared_gap_is_a_collision():
    """Senaryonun gerçekten bir çatışma içerdiğini kanıtlar; yoksa üstteki test boşa geçerdi."""
    scenario, planner = shared_gap()
    alone = FleetPlan(tuple(planner.plan([m]).plans[0] for m in scenario.missions))
    assert alone.min_separation == pytest.approx(0, abs=1e-6)
    assert sampled_separation(alone.plans) < 1


def test_search_and_rescue_fleet_reaches_every_goal():
    scenario = load_scenario(SCENARIO_DIR / "arama_kurtarma.yaml")
    planner = FleetPlanner(scenario.world)
    plan = planner.plan(scenario.missions)
    assert plan.success
    assert_safe(scenario.world, scenario.missions, plan, planner.config)
    for mission, uav in zip(scenario.missions, plan.plans, strict=True):
        np.testing.assert_allclose(uav.trajectory.points[-1], mission.goal)


@pytest.mark.parametrize("separation", [10, 25, 60])
def test_separation_is_configurable(separation):
    world = open_world()
    missions = [
        Mission("a", (0, 100, 50), (200, 100, 50)),
        Mission("b", (200, 100, 50), (0, 100, 50)),
    ]
    config = FleetConfig(min_separation=separation)
    plan = FleetPlanner(world, config).plan(missions)
    assert plan.success
    assert_safe(world, missions, plan, config)
    # Gereğinden çok da uzaklaşılmaz: ızgara 20 m olduğu için pay bununla sınırlıdır.
    assert plan.min_separation < separation + 20


@pytest.mark.parametrize("difficulty", ["medium", "hard"])
@pytest.mark.parametrize("seed", range(3))
def test_random_fleets_are_safe(seed, difficulty):
    scenario = random_scenario(seed, difficulty)
    config = FleetConfig(min_separation=60)
    plan = FleetPlanner(scenario.world, config).plan(scenario.missions)
    assert plan.success
    assert_safe(scenario.world, scenario.missions, plan, config)


# --- Kurallar --------------------------------------------------------------


def test_rule_busy_pad_means_wait():
    world = open_world()
    pad = (100, 100, 40)
    missions = [Mission("a", pad, (200, 100, 40)), Mission("b", pad, (0, 100, 40))]
    plan = FleetPlanner(world).plan(missions)
    first, second = plan.plans
    assert first.decision is Decision.GO
    assert second.decision is Decision.WAIT
    # a, 20 m/s ile 30 m uzaklaşınca (1,5 s) nokta boşalır.
    assert second.trajectory.times[0] == pytest.approx(1.5)
    assert "kalkış noktası dolu" in second.log[0]
    assert_safe(world, missions, plan, FleetConfig())


def test_rule_occupied_goal_means_another_altitude():
    world = open_world()
    goal = (100, 100, 50)
    missions = [
        Mission(name, start, goal)
        for name, start in (("a", (0, 0, 50)), ("b", (200, 0, 50)), ("c", (0, 200, 50)))
    ]
    plan = FleetPlanner(world).plan(missions)
    assert [p.decision for p in plan.plans] == [
        Decision.GO,
        Decision.CHANGE_ALTITUDE,
        Decision.CHANGE_ALTITUDE,
    ]
    assert [p.trajectory.points[-1][2] for p in plan.plans] == [50, 80, 20]
    # Hedefteki İHA hiç ayrılmayacağı için beklemek denenmez, hemen kalkılır.
    assert [p.trajectory.times[0] for p in plan.plans] == [0, 0, 0]
    assert_safe(world, missions, plan, FleetConfig())


def test_rule_unreachable_goal_means_return_without_disturbing_others():
    walls = [
        Box((100, 100, 0), (110, 200, 100)),
        Box((100, 100, 0), (200, 110, 100)),
    ]
    world = open_world(obstacles=walls)
    missions = [
        Mission("a", (20, 20, 50), (160, 160, 50)),
        Mission("b", (20, 20, 50), (160, 20, 50)),
    ]
    plan = FleetPlanner(world).plan(missions)
    assert not plan.success
    assert plan.plans[0].decision is Decision.RETURN
    assert plan.plans[0].trajectory is None
    assert plan.plans[0].log == ("engeller yüzünden hedefe yol yok -> geri dön",)
    # Görevi iptal olan İHA yerde kalır, aynı pistten kalkan b'yi bekletmez.
    assert plan.plans[1].decision is Decision.GO


def test_rule_no_route_means_wait_until_the_others_have_arrived():
    """a dar koridorda b'nin kalkış noktasının üstünden geçer; b'nin kaçacak yeri yoktur."""
    corridor = World(
        size=(400, 40),
        altitude=(0, 10),
        resolution=20,
        obstacles=[Box((150, 0, 0), (170, 5, 10))],
    )
    missions = [
        Mission("a", (0, 20, 0), (400, 20, 0)),
        Mission("b", (200, 20, 0), (0, 20, 0)),
    ]
    config = FleetConfig(min_separation=30)
    plan = FleetPlanner(corridor, config).plan(missions)
    assert plan.plans[1].decision is Decision.WAIT
    assert plan.plans[1].log[0].startswith("diğer İHA'lardan kaçınan rota bulunamadı")
    assert plan.plans[1].trajectory.times[0] == plan.plans[0].trajectory.arrival_time
    assert_safe(corridor, missions, plan, config)


def test_priority_order_can_decide_between_success_and_failure():
    """Bilinen zayıflık: çözüm vardır ama öncelikli planlama onu yalnızca bir sırada bulur."""
    scenario = load_scenario(SCENARIO_DIR / "dar_koridor.yaml")
    planner = FleetPlanner(scenario.world)

    bad = planner.plan(scenario.missions, order=(0, 1))
    assert bad.plans[0].decision is Decision.GO
    assert bad.plans[1].decision is Decision.RETURN

    good = planner.plan(scenario.missions, order=(1, 0))
    assert good.success
    assert_safe(scenario.world, scenario.missions, good, planner.config)


# --- Arayüz ----------------------------------------------------------------


@pytest.mark.parametrize("order", [(0,), (0, 0), (0, 2)])
def test_invalid_order_is_rejected(order):
    missions = [Mission("a", (0, 0, 0), (9, 9, 9)), Mission("b", (90, 0, 0), (99, 9, 9))]
    with pytest.raises(ValueError, match="sıra"):
        FleetPlanner(open_world()).plan(missions, order)


@pytest.mark.parametrize(
    "settings",
    [{"speed": 0}, {"min_separation": 0}, {"min_separation": math.nan}, {"max_expansions": 0}],
)
def test_invalid_settings_are_rejected(settings):
    with pytest.raises(ValueError):
        FleetConfig(**settings)
