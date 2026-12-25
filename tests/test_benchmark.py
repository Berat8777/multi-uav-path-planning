"""Karşılaştırma betiğinin özetleri elle hesaplanmış küçük verilerle sınanır."""

import math

import numpy as np
import pytest
import run_benchmark as bench

from uav_planner.multi_uav import FleetPlan, FleetPlanner
from uav_planner.scenario import random_scenario


def single(scenario, algorithm, seed, success, length, seconds=math.nan, radius=99, climb=0):
    value = length if success else math.nan
    return {
        "difficulty": "easy",
        "scenario": scenario,
        "algorithm": algorithm,
        "seed": seed,
        "seconds": seconds,
        "success": int(success),
        "length": value,
        "smooth_length": value,
        "turn": value,
        "smooth_turn": value,
        "min_turn_radius": radius if success else math.nan,
        "climb_angle": climb if success else math.nan,
    }


def cells_of(table, name):
    line = next(line for line in table.splitlines() if line.startswith(f"| {name} |"))
    return [cell.strip() for cell in line.split("|")[2:-1]]


def test_quality_is_compared_only_on_commonly_solved_scenarios():
    rows = [
        single(1, "A*", 0, True, 100, seconds=1),
        single(2, "A*", 0, True, 900, seconds=3),
        single(1, "RRT*", 0, True, 90, seconds=2),
        single(1, "RRT*", 1, True, 110),
        single(2, "RRT*", 0, False, 0, seconds=8),
        single(2, "RRT*", 1, True, 500),
    ]
    table = bench.summarize_single(rows)
    assert cells_of(table, "Başarı") == ["2/2 (%100.0)", "3/4 (%75.0)"]
    # 2. senaryo bir koşuda çözülemedi; A*'ın 900 metresi ortalamaya girmemeli.
    assert cells_of(table, "Ortalama yol uzunluğu") == ["100 m", "100 ± 14 m"]
    # Süreye başarısız koşular da girer, süresi ölçülmeyen koşular girmez.
    assert cells_of(table, "Ortalama süre") == ["2.00 s", "5.00 s"]
    assert cells_of(table, "En kötü süre") == ["3.00 s", "8.00 s"]


def test_flyability_is_counted_over_found_paths():
    rows = [
        single(1, "A*", 0, True, 100, seconds=1, radius=math.inf, climb=5),
        single(2, "A*", 0, True, 100, seconds=1, radius=70.6, climb=20),
        single(3, "A*", 0, True, 100, seconds=1, radius=40, climb=0),
        single(4, "A*", 0, False, 0, seconds=1),
    ]
    table = bench.summarize_single(rows)
    assert cells_of(table, "Dönüşleri en az 70.6 m olan yol") == ["2/3 (%66.7)"]
    assert cells_of(table, "Ayrıca tırmanışı en çok 15° olan") == ["1/3 (%33.3)"]


def test_fleet_summary_counts_conflicts_and_order_effects():
    def row(scenario, order, success, separation, arrival):
        return {
            "difficulty": "hard",
            "scenario": scenario,
            "order": order,
            "success": success,
            "min_separation": separation,
            "total_arrival": arrival,
        }

    rows = [
        row(1, "habersiz", 1, 5.0, 60),
        row(1, "123", 1, 31.0, 62),
        row(1, "213", 0, math.inf, 40),
        row(2, "habersiz", 1, 80.0, 50),
        row(2, "123", 1, 80.0, 50),
        row(2, "213", 1, 80.0, 50),
    ]
    table = bench.summarize_fleet(rows, min_separation=30)
    assert cells_of(table, "Habersiz planlansa ayrımı bozan senaryo") == ["1/2"]
    assert cells_of(table, "Habersizken en küçük mesafe") == ["5.0 m"]
    assert cells_of(table, "Başarı, varsayılan sıra") == ["2/2 (%100.0)"]
    assert cells_of(table, "Başarı, altı sıranın hepsi") == ["3/4 (%75.0)"]
    assert cells_of(table, "Gerçekleşen en küçük mesafe") == ["31.0 m"]
    assert cells_of(table, "Sırayla başarısı değişen senaryo") == ["1/2"]
    assert cells_of(table, "Sırayla varış süresi değişen senaryo") == ["1/2"]


def test_resolution_summary_averages_cost_where_every_grid_succeeds():
    def row(scenario, resolution, success, cost, seconds):
        return {
            "scenario": scenario,
            "resolution": resolution,
            "nodes": 10,
            "seconds": seconds,
            "success": success,
            "cost": cost,
        }

    rows = [row(1, 40, 1, 200, 1), row(1, 20, 1, 100, 2), row(2, 40, 0, math.nan, 3)]
    rows.append(row(2, 20, 1, 700, 6))
    lines = bench.summarize_resolution(rows).splitlines()
    assert lines[2] == "| 40 m | 10 | 1/2 (%50.0) | 2.00 s | 3.00 s | 200 |"
    assert lines[3] == "| 20 m | 10 | 2/2 (%100.0) | 4.00 s | 6.00 s | 100 |"


@pytest.mark.parametrize("algorithm, iterations", [("A*", 0), ("RRT*", 500)])
def test_single_run_reports_consistent_measurements(algorithm, iterations):
    row = bench.run_single(("easy", 1, algorithm, iterations, 0))
    assert row["success"] == 1
    assert row["seconds"] > 0
    assert row["smooth_length"] - 1e-6 <= row["length"] <= row["cost"] + 1e-6


def test_crossing_missions_really_conflict_without_coordination():
    world = random_scenario(1, "easy").world
    missions = bench.crossing_missions(world, np.random.default_rng(1))
    planner = FleetPlanner(world)
    alone = FleetPlan(tuple(planner.plan([m]).plans[0] for m in missions))
    assert alone.success
    assert alone.min_separation < 30


def test_decimal_commas_only_touch_numbers():
    assert bench._decimal_commas("1.5 s. Son. 2.25") == "1,5 s. Son. 2,25"


def test_csv_round_trip_keeps_types_and_measured_seconds(tmp_path):
    quality = [
        {"difficulty": "easy", "scenario": 1, "algorithm": "A*", "seed": 0, "length": 812.5},
        {
            "difficulty": "easy",
            "scenario": 1,
            "algorithm": "RRT* (500)",
            "seed": 1,
            "length": math.nan,
        },
    ]
    bench.write_csv(tmp_path / "q.csv", quality)
    loaded = bench.read_csv(tmp_path / "q.csv")
    assert loaded[0] == quality[0]
    assert math.isnan(loaded[1]["length"])

    timing = [{"difficulty": "easy", "scenario": 1, "algorithm": "A*", "seed": 0, "seconds": 0.5}]
    merged = bench.with_seconds(loaded, timing)
    assert merged[0]["seconds"] == 0.5
    assert math.isnan(merged[1]["seconds"])

    bench.write_csv(tmp_path / "f.csv", [{"order": "123", "min_separation": math.inf}])
    assert bench.read_csv(tmp_path / "f.csv") == [{"order": "123", "min_separation": math.inf}]
