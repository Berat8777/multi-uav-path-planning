"""A* ve RRT* karşılaştırması, ızgara çözünürlüğü ve çoklu İHA ölçümleri.

Tek komut bütün ölçümleri yapar, ham veriyi CSV olarak, özeti Markdown tablosu olarak yazar:

    python benchmarks/run_benchmark.py

Aşamalar ayrı ayrı da çalıştırılabilir. Özet, klasördeki CSV dosyalarından üretilir:

    python benchmarks/run_benchmark.py --stage sure

Yöntem
------
* Süreler (``sure`` ve ``cozunurluk`` aşamaları) tek süreçte, sırayla ölçülür. Paralel veya
  arka planda çalışan işler ölçümü bozar, bu aşamalar makine boşken çalıştırılmalıdır.
* Süreye bağlı olmayan aşamalar (``kalite`` ve ``coklu``) paralel çalışır.
* RRT* ayarları 1000-1007 tohumlu senaryolarda seçildi. Buradaki senaryolar farklıdır.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import math
import os
import platform
import re
import statistics
import time
from collections import defaultdict
from collections.abc import Iterable
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from uav_planner.astar import plan_astar
from uav_planner.metrics import path_length, total_turn_angle
from uav_planner.multi_uav import FleetConfig, FleetPlan, FleetPlanner
from uav_planner.planning import PlanResult
from uav_planner.rrt_star import RRTStarConfig, plan_rrt_star
from uav_planner.scenario import DIFFICULTIES, Mission, random_scenario
from uav_planner.smoothing import smooth_path
from uav_planner.world import World

FIRST_SEED = 2000
ITERATIONS = (500, 3000)
TURN_RADIUS = 70.6  # 20 m/s hız ve 30 derece yatış.
CLIMB_LIMIT = 15.0  # Sabit kanatlı için varsayılan en dik tırmanış (derece).
TIMING_ROUNDS = 3
RESOLUTIONS = (40, 30, 20, 15, 10)
STAGES = ("kalite", "sure", "cozunurluk", "coklu")
LABELS = {"easy": "Az engel", "medium": "Orta", "hard": "Çok engel"}

Row = dict[str, object]


# --- Tek İHA ---------------------------------------------------------------


def run_single(job: tuple[str, int, str, int, int]) -> Row:
    """Bir senaryonun ilk görevini bir algoritmayla çözer ve ölçer."""
    difficulty, scenario_seed, algorithm, iterations, seed = job
    scenario = random_scenario(scenario_seed, difficulty)
    world, mission = scenario.world, scenario.missions[0]
    config = RRTStarConfig(max_iterations=iterations) if iterations else None

    started = time.perf_counter()
    if algorithm == "A*":
        result = plan_astar(world, mission.start, mission.goal)
    else:
        result = plan_rrt_star(world, mission.start, mission.goal, config=config, seed=seed)
    seconds = time.perf_counter() - started

    return {
        "difficulty": difficulty,
        "scenario": scenario_seed,
        "algorithm": f"{algorithm} ({iterations})" if iterations else algorithm,
        "seed": seed,
        "seconds": seconds,
        **_quality(world, result),
    }


def _quality(world: World, result: PlanResult) -> Row:
    if not result.success:
        nothing = math.nan
        return {
            "success": 0,
            "cost": nothing,
            "length": nothing,
            "turn": nothing,
            "smooth_length": nothing,
            "smooth_turn": nothing,
            "min_turn_radius": nothing,
            "climb_angle": nothing,
        }
    smooth = smooth_path(world, result.path, TURN_RADIUS)
    return {
        "success": 1,
        "cost": result.cost,
        "length": path_length(result.path),
        "turn": total_turn_angle(result.path),
        "smooth_length": path_length(smooth.path),
        "smooth_turn": total_turn_angle(smooth.path),
        "min_turn_radius": smooth.min_turn_radius,
        "climb_angle": smooth.max_climb_angle,
    }


def _cases(scenarios: int) -> list[tuple[str, int]]:
    return [(d, FIRST_SEED + i) for d in DIFFICULTIES for i in range(scenarios)]


def benchmark_quality(scenarios: int, rrt_seeds: int, workers: int) -> list[Row]:
    """Başarı, uzunluk ve dönüş. Süreler burada yazılmaz, çünkü koşular paraleldir."""
    jobs = [(*case, "A*", 0, 0) for case in _cases(scenarios)]
    jobs += [
        (*case, "RRT*", n, seed)
        for case in _cases(scenarios)
        for n in ITERATIONS
        for seed in range(rrt_seeds)
    ]
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(run_single, jobs, chunksize=4))
    return [{k: v for k, v in row.items() if k != "seconds"} for row in rows]


def benchmark_timing(scenarios: int) -> list[Row]:
    """Her senaryoda her algoritmanın süresi, tek süreçte (RRT* için tohum 0).

    Tek ölçüm, o anda çalışan başka işler yüzünden katlarca sapabilir. Bütün liste üç kez
    baştan sona ölçülür ve her koşunun medyanı alınır; geçici bir yavaşlama böylece aynı
    koşunun üç ölçümüne birden denk gelmez.
    """
    jobs = []
    for case in _cases(scenarios):
        jobs += [(*case, "A*", 0, 0), *((*case, "RRT*", n, 0) for n in ITERATIONS)]
    run_single(jobs[0])  # Isınma: ilk çağrıdaki yükleme süresi ölçüme girmesin.
    rounds = [[run_single(job) for job in jobs] for _ in range(TIMING_ROUNDS)]
    keys = ("difficulty", "scenario", "algorithm", "seed")
    return [
        {**{k: runs[0][k] for k in keys}, "seconds": statistics.median(r["seconds"] for r in runs)}
        for runs in zip(*rounds, strict=True)
    ]


def with_seconds(quality: list[Row], timing: list[Row]) -> list[Row]:
    """Kalite satırlarına ölçülen süreyi ekler; ölçülmeyen koşularda NaN kalır."""
    keys = ("difficulty", "scenario", "algorithm", "seed")
    seconds = {tuple(r[k] for k in keys): r["seconds"] for r in timing}
    return [{**r, "seconds": seconds.get(tuple(r[k] for k in keys), math.nan)} for r in quality]


# --- Izgara çözünürlüğü ----------------------------------------------------


def benchmark_resolution(scenarios: int) -> list[Row]:
    """Aynı görevler, farklı ızgara aralıkları. Süre ölçüldüğü için sırayla çalışır."""
    rows = []
    for i in range(scenarios):
        scenario = random_scenario(FIRST_SEED + i, "medium")
        base, mission = scenario.world, scenario.missions[0]
        for resolution in RESOLUTIONS:
            world = World(
                size=tuple(base.upper[:2]),
                altitude=(base.lower[2], base.upper[2]),
                resolution=resolution,
                safety_margin=base.safety_margin,
                obstacles=base.obstacles,
                terrain=base.terrain,
            )
            seconds = []
            for _ in range(TIMING_ROUNDS):
                started = time.perf_counter()
                result = plan_astar(world, mission.start, mission.goal)
                seconds.append(time.perf_counter() - started)
            rows.append(
                {
                    "scenario": FIRST_SEED + i,
                    "resolution": resolution,
                    "nodes": math.prod(world.grid_shape),
                    "explored": result.explored,
                    "seconds": statistics.median(seconds),
                    "success": int(result.success),
                    "cost": result.cost if result.success else math.nan,
                }
            )
    return rows


# --- Çoklu İHA -------------------------------------------------------------


def crossing_missions(world: World, rng: np.random.Generator) -> tuple[Mission, ...]:
    """Haritanın ortasında, aynı irtifada ve aynı anda kesişen üç görev.

    Rastgele görevler nadiren karşılaşır. Burada başlangıçlar 400 m yarıçaplı bir çember
    üzerindedir, her İHA karşı tarafa uçar.
    """
    center, radius = (world.lower + world.upper)[:2] / 2, 400.0
    for _ in range(10_000):
        altitude = rng.uniform(world.lower[2], world.upper[2])
        angles = rng.uniform(0, 2 * math.pi) + np.radians([0, 60, 120])
        angles = angles + np.radians(rng.uniform(-15, 15, size=3))
        ends = []
        for angle in angles:
            offset = radius * np.array([math.cos(angle), math.sin(angle)])
            ends.append([(*(center + k * offset).tolist(), float(altitude)) for k in (1, -1)])
        if all(world.is_free(point) for pair in ends for point in pair):
            return tuple(Mission(f"IHA-{i + 1}", *pair) for i, pair in enumerate(ends))
    raise RuntimeError("kesişen görevler için serbest noktalar bulunamadı")


def run_fleet(job: tuple[str, int, str]) -> list[Row]:
    """Bir senaryoyu önce habersiz, sonra bütün öncelik sıralarıyla planlar."""
    difficulty, seed, kind = job
    scenario = random_scenario(seed, difficulty)
    missions = scenario.missions
    if kind == "crossing":
        missions = crossing_missions(scenario.world, np.random.default_rng(seed))
    planner = FleetPlanner(scenario.world, FleetConfig())
    alone = FleetPlan(tuple(planner.plan([m]).plans[0] for m in missions))
    plans = {"habersiz": alone}
    for order in itertools.permutations(range(len(missions))):
        plans["".join(str(i + 1) for i in order)] = planner.plan(missions, order)
    return [
        {
            "missions": kind,
            "difficulty": difficulty,
            "scenario": seed,
            "order": order,
            "success": int(plan.success),
            "min_separation": plan.min_separation,
            "total_arrival": sum(p.trajectory.arrival_time for p in plan.plans if p.trajectory),
            "decisions": "/".join(p.decision.name for p in plan.plans),
        }
        for order, plan in plans.items()
    ]


def benchmark_fleet(scenarios: int, workers: int) -> list[Row]:
    seeds = range(FIRST_SEED, FIRST_SEED + scenarios)
    jobs = [(d, s, kind) for kind in ("random", "crossing") for d in DIFFICULTIES for s in seeds]
    with ProcessPoolExecutor(workers) as pool:
        return [row for rows in pool.map(run_fleet, jobs) for row in rows]


# --- Özet ------------------------------------------------------------------


def _select(rows: Iterable[Row], **conditions: object) -> list[Row]:
    return [r for r in rows if all(r[k] == v for k, v in conditions.items())]


def summarize_single(rows: list[Row]) -> str:
    """Zorluk başına A* ve RRT* tablosu.

    Uzunluk, dönüş ve maliyet yalnızca bütün koşuların başarılı olduğu senaryolarda
    karşılaştırılır. Yoksa zor senaryoda başarısız olan algoritma daha kısa görünürdü.
    """
    algorithms = list(dict.fromkeys(r["algorithm"] for r in rows))
    lines = []
    for difficulty in dict.fromkeys(r["difficulty"] for r in rows):
        level = _select(rows, difficulty=difficulty)
        failed = {r["scenario"] for r in level if not r["success"]}
        common = [r for r in level if r["scenario"] not in failed]
        shared = len({r["scenario"] for r in common})
        lines += [
            f"**{LABELS[difficulty]}** ({len({r['scenario'] for r in level})} senaryo, "
            f"uzunluk ve dönüş {shared} ortak çözülen senaryoda)",
            "",
            "| Ölçü | " + " | ".join(algorithms) + " |",
            "|---|" + "---|" * len(algorithms),
        ]
        cells = defaultdict(list)
        for algorithm in algorithms:
            runs = _select(level, algorithm=algorithm)
            solved = _select(common, algorithm=algorithm)
            seconds = [r["seconds"] for r in runs if not math.isnan(r["seconds"])]
            cells["Başarı"].append(_rate(runs))
            for name, key, unit, digits in (
                ("Ortalama yol uzunluğu", "length", " m", 0),
                ("Yumuşatma sonrası uzunluk", "smooth_length", " m", 0),
                ("Toplam dönüş açısı", "turn", "°", 0),
                ("Yumuşatma sonrası dönüş", "smooth_turn", "°", 0),
            ):
                cells[name].append(_mean_and_seed_std(solved, key, unit, digits))
            paths = [r for r in runs if r["success"]]
            wide = [r for r in paths if r["min_turn_radius"] >= TURN_RADIUS - 1e-3]
            flyable = [r for r in wide if r["climb_angle"] <= CLIMB_LIMIT]
            cells[f"Dönüşleri en az {TURN_RADIUS} m olan yol"].append(_share(wide, paths))
            cells[f"Ayrıca tırmanışı en çok {CLIMB_LIMIT:g}° olan"].append(_share(flyable, paths))
            cells["Ortalama süre"].append(f"{statistics.mean(seconds):.2f} s")
            cells["En kötü süre"].append(f"{max(seconds):.2f} s")
        lines += [f"| {name} | " + " | ".join(values) + " |" for name, values in cells.items()]
        lines.append("")
    return "\n".join(lines)


def _rate(rows: list[Row]) -> str:
    return _share([r for r in rows if r["success"]], rows)


def _share(part: list[Row], whole: list[Row]) -> str:
    return f"{len(part)}/{len(whole)} (%{100 * len(part) / len(whole):.1f})"


def _mean_and_seed_std(rows: list[Row], key: str, unit: str, digits: int) -> str:
    """Senaryo ortalamalarının ortalaması ± tohumlar arası standart sapmanın ortalaması."""
    by_scenario = defaultdict(list)
    for row in rows:
        by_scenario[row["scenario"]].append(row[key])
    if not by_scenario:
        return "ölçülemedi"
    text = f"{statistics.mean(map(statistics.mean, by_scenario.values())):.{digits}f}"
    if all(len(v) > 1 for v in by_scenario.values()):
        text += f" ± {statistics.mean(map(statistics.stdev, by_scenario.values())):.{digits}f}"
    return text + unit


def summarize_resolution(rows: list[Row]) -> str:
    solved_everywhere = {r["scenario"] for r in rows} - {
        r["scenario"] for r in rows if not r["success"]
    }
    lines = [
        "| Aralık | Düğüm sayısı | Başarı | Ortalama süre | En kötü süre | Ortalama maliyet |",
        "|---|---|---|---|---|---|",
    ]
    for resolution in dict.fromkeys(r["resolution"] for r in rows):
        runs = _select(rows, resolution=resolution)
        costs = [r["cost"] for r in runs if r["scenario"] in solved_everywhere]
        seconds = [r["seconds"] for r in runs]
        cost = f"{statistics.mean(costs):.0f}" if costs else "ölçülemedi"
        lines.append(
            f"| {resolution} m | {runs[0]['nodes']} | {_rate(runs)} | "
            f"{statistics.mean(seconds):.2f} s | {max(seconds):.2f} s | {cost} |"
        )
    return "\n".join(lines) + "\n"


def summarize_fleet(rows: list[Row], min_separation: float) -> str:
    difficulties = list(dict.fromkeys(r["difficulty"] for r in rows))
    cells = defaultdict(list)
    for difficulty in difficulties:
        level = _select(rows, difficulty=difficulty)
        alone = _select(level, order="habersiz")
        planned = [r for r in level if r["order"] != "habersiz"]
        by_scenario = defaultdict(list)
        for row in planned:
            by_scenario[row["scenario"]].append(row)

        def count_differing(key: str, scenarios: dict = by_scenario) -> str:
            changed = sum(len({r[key] for r in runs}) > 1 for runs in scenarios.values())
            return f"{changed}/{len(scenarios)}"

        conflicts = sum(r["min_separation"] < min_separation for r in alone)
        cells["Habersiz planlansa ayrımı bozan senaryo"].append(f"{conflicts}/{len(alone)}")
        cells["Habersizken en küçük mesafe"].append(_smallest_separation(alone))
        cells["Başarı, varsayılan sıra"].append(_rate(_select(level, order="123")))
        cells["Başarı, altı sıranın hepsi"].append(_rate(planned))
        cells["Gerçekleşen en küçük mesafe"].append(_smallest_separation(planned))
        cells["Sırayla başarısı değişen senaryo"].append(count_differing("success"))
        cells["Sırayla varış süresi değişen senaryo"].append(count_differing("total_arrival"))
    lines = [
        "| Ölçü | " + " | ".join(LABELS[d] for d in difficulties) + " |",
        "|---|" + "---|" * len(difficulties),
    ]
    lines += [f"| {name} | " + " | ".join(values) + " |" for name, values in cells.items()]
    return "\n".join(lines) + "\n"


def _smallest_separation(rows: list[Row]) -> str:
    return f"{min(r['min_separation'] for r in rows):.1f} m"


def _decimal_commas(text: str) -> str:
    return re.sub(r"(\d)\.(\d)", r"\1,\2", text)


# --- Çıktı -----------------------------------------------------------------


def write_csv(path: Path, rows: list[Row]) -> None:
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f"{v:.6g}" if isinstance(v, float) else v for k, v in row.items()})


def read_csv(path: Path) -> list[Row]:
    def parse(text: str) -> object:
        for kind in (int, float):
            try:
                return kind(text)
            except ValueError:
                pass
        return text

    with path.open(newline="", encoding="utf-8") as file:
        # Öncelik sırası "123" bir sayı değil, etikettir.
        return [
            {k: v if k == "order" else parse(v) for k, v in row.items()}
            for row in csv.DictReader(file)
        ]


def plot_resolution(rows: list[Row], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    series, ink, muted = "#257de0", "#191919", "#666666"
    figure, axis = plt.subplots(figsize=(8, 5), facecolor="white")
    for scenario in dict.fromkeys(r["scenario"] for r in rows):
        runs = _select(rows, scenario=scenario)
        x, y = [r["resolution"] for r in runs], [r["seconds"] for r in runs]
        axis.plot(x, y, color=series, alpha=0.2, linewidth=1)
    means = [
        statistics.mean(r["seconds"] for r in _select(rows, resolution=res)) for res in RESOLUTIONS
    ]
    axis.plot(
        RESOLUTIONS, means, color=series, linewidth=2, marker="o", markersize=9,
        markeredgecolor="white", markeredgewidth=2,
    )  # fmt: skip
    for resolution, mean in zip(RESOLUTIONS, means, strict=True):
        axis.annotate(
            _decimal_commas(f"{mean:.2f} s"), (resolution, mean),
            xytext=(0, 12), textcoords="offset points",
            ha="center", color=ink, fontsize=10,
        )  # fmt: skip
    axis.set_xscale("log")
    axis.set_yscale("log")
    axis.set_xticks(RESOLUTIONS, [f"{r} m" for r in RESOLUTIONS])
    ticks = [0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50]
    low, high = min(r["seconds"] for r in rows), max(r["seconds"] for r in rows)
    ticks = [t for t in ticks if low / 2 <= t <= high * 2]
    axis.set_yticks(ticks, [_decimal_commas(f"{t:g} s") for t in ticks])
    axis.minorticks_off()
    axis.invert_xaxis()
    axis.set_xlabel("ızgara aralığı (sağa doğru sıklaşır, logaritmik)", color=muted)
    axis.set_ylabel("A* süresi (logaritmik)", color=muted)
    count = len({r["scenario"] for r in rows})
    axis.set_title(
        f"Izgara sıklaştıkça A* yavaşlar\nKalın çizgi {count} senaryonun ortalaması, "
        "soluk çizgiler tek tek senaryolar",
        color=ink, fontsize=11, loc="left",
    )  # fmt: skip
    axis.grid(color="#e5e5e5", linewidth=1)
    axis.set_axisbelow(True)
    axis.tick_params(colors=muted)
    for side in ("top", "right"):
        axis.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        axis.spines[side].set_color("#d0d0d0")
    figure.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(figure)


def write_summary(output: Path, machine: str) -> None:
    quality, timing, resolution, fleet = (read_csv(output / f"{s}.csv") for s in STAGES)
    plot_resolution(resolution, output / "cozunurluk.png")
    seeds = sorted({r["scenario"] for r in quality})
    rrt_seeds = len({r["seed"] for r in quality})
    separation = FleetConfig().min_separation

    def fleet_table(kind: str) -> str:
        return _decimal_commas(summarize_fleet(_select(fleet, missions=kind), separation))

    summary = f"""# Karşılaştırma sonuçları

Bu dosyayı `benchmarks/run_benchmark.py` üretir. Ham veriler yanındaki CSV dosyalarındadır.

- Senaryo tohumları: {seeds[0]}-{seeds[-1]}, her zorlukta {len(seeds)} senaryo
- RRT*: parantez içinde iterasyon sayısı, senaryo başına {rrt_seeds} tohum; ± tohumlar arası
  standart sapmanın senaryo ortalamasıdır
- Süreler: tek süreçte, her koşunun {TIMING_ROUNDS} ölçümünün medyanı (RRT* için tohum 0)
- Dönüş yarıçapı ve tırmanış, yumuşatılmış yolda ve bulunan bütün yollar üzerinden sayılır
- Ortam: {machine}, {platform.system()} {platform.version()},
  Python {platform.python_version()}, NumPy {np.__version__}

## A* ve RRT*

{_decimal_commas(summarize_single(with_seconds(quality, timing)))}
## Izgara çözünürlüğü (orta zorluk, {len({r["scenario"] for r in resolution})} senaryo)

{_decimal_commas(summarize_resolution(resolution))}
## Çoklu İHA (3 İHA, 6 öncelik sırası, en küçük ayrım {separation:g} m)

Rastgele görevler:

{fleet_table("random")}
Harita ortasında kesişen görevler:

{fleet_table("crossing")}"""
    (output / "sonuclar.md").write_text(summary, encoding="utf-8", newline="\n")
    print(summary)


def main(arguments: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="A* ve RRT* karşılaştırması")
    parser.add_argument("--stage", choices=("hepsi", *STAGES), default="hepsi")
    parser.add_argument("--scenarios", type=int, default=40, help="zorluk başına senaryo sayısı")
    parser.add_argument("--rrt-seeds", type=int, default=5, help="senaryo başına RRT* tohumu")
    parser.add_argument("--resolution-scenarios", type=int, default=10)
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--machine", default=platform.processor(), help="rapora yazılacak işlemci")
    parser.add_argument("--output", type=Path, default=Path("docs/benchmark"))
    options = parser.parse_args(arguments)
    options.output.mkdir(parents=True, exist_ok=True)

    run = {
        "kalite": lambda: benchmark_quality(options.scenarios, options.rrt_seeds, options.workers),
        "sure": lambda: benchmark_timing(options.scenarios),
        "cozunurluk": lambda: benchmark_resolution(options.resolution_scenarios),
        "coklu": lambda: benchmark_fleet(options.scenarios, options.workers),
    }
    for stage in STAGES if options.stage == "hepsi" else (options.stage,):
        print(f"{stage} ölçülüyor", flush=True)
        write_csv(options.output / f"{stage}.csv", run[stage]())

    if all((options.output / f"{stage}.csv").exists() for stage in STAGES):
        write_summary(options.output, options.machine)


if __name__ == "__main__":
    main()
