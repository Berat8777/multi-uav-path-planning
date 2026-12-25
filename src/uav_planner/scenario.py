"""Senaryolar: YAML dosyasından okuma ve tohumlu rastgele üretim."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from uav_planner.world import Box, Cylinder, Hill, Obstacle, Terrain, World

Point = tuple[float, float, float]


class ScenarioError(ValueError):
    """Senaryo hatalı ya da üretilemiyor."""


@dataclass(frozen=True)
class Mission:
    """Tek bir İHA'nın görevi."""

    name: str
    start: Point
    goal: Point


@dataclass(frozen=True)
class Scenario:
    """Bir dünya ve o dünyada uçacak İHA'ların görevleri."""

    name: str
    world: World
    missions: tuple[Mission, ...]

    def __post_init__(self) -> None:
        if not self.missions:
            raise ScenarioError(f"{self.name}: en az bir İHA gerekli")
        names = [m.name for m in self.missions]
        if len(set(names)) != len(names):
            raise ScenarioError(f"{self.name}: İHA adları birbirinden farklı olmalı")
        for mission in self.missions:
            for label, point in (("başlangıcı", mission.start), ("hedefi", mission.goal)):
                if not self.world.is_free(point):
                    raise ScenarioError(
                        f"{self.name}: {mission.name} {label} {point} serbest değil "
                        "(engelin, güvenlik payının veya arazinin içinde ya da harita dışında)"
                    )


# --- YAML ------------------------------------------------------------------


def load_scenario(path: str | Path) -> Scenario:
    """Senaryoyu YAML dosyasından okur. Bilinmeyen veya eksik alan hatadır."""
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        return _parse_scenario(data)
    except (yaml.YAMLError, ValueError, TypeError) as error:
        raise ScenarioError(f"{path.name}: {error}") from error


def _parse_scenario(data: Any) -> Scenario:
    _check_keys(data, "senaryo", required={"name", "world", "uavs"})
    missions = []
    for item in _as_list(data["uavs"], "uavs"):
        _check_keys(item, "uavs", required={"name", "start", "goal"})
        missions.append(
            Mission(
                name=str(item["name"]),
                start=_numbers(item["start"], 3, "start"),
                goal=_numbers(item["goal"], 3, "goal"),
            )
        )
    return Scenario(str(data["name"]), _parse_world(data["world"]), tuple(missions))


def _parse_world(data: Any) -> World:
    _check_keys(
        data,
        "world",
        required={"size", "altitude", "resolution", "safety_margin"},
        optional={"obstacles", "terrain"},
    )
    size = _numbers(data["size"], 2, "size")
    terrain = None
    if data.get("terrain") is not None:
        terrain = _parse_terrain(data["terrain"], size)
    return World(
        size=size,
        altitude=_numbers(data["altitude"], 2, "altitude"),
        resolution=_number(data["resolution"], "resolution"),
        safety_margin=_number(data["safety_margin"], "safety_margin"),
        obstacles=[_parse_obstacle(o) for o in _as_list(data.get("obstacles", []), "obstacles")],
        terrain=terrain,
    )


def _parse_obstacle(data: Any) -> Obstacle:
    kind = data.get("type") if isinstance(data, dict) else None
    if kind == "box":
        _check_keys(data, "box", required={"type", "lower", "upper"}, optional={"name"})
        return Box(
            lower=_numbers(data["lower"], 3, "lower"),
            upper=_numbers(data["upper"], 3, "upper"),
            name=str(data.get("name", "bina")),
        )
    if kind == "cylinder":
        _check_keys(
            data,
            "cylinder",
            required={"type", "center", "radius"},
            optional={"name", "z_min", "z_max"},
        )
        limits = {key: _number(data[key], key) for key in ("z_min", "z_max") if key in data}
        return Cylinder(
            center=_numbers(data["center"], 2, "center"),
            radius=_number(data["radius"], "radius"),
            name=str(data.get("name", "yasak bölge")),
            **limits,
        )
    raise ScenarioError(f"engel türü 'box' veya 'cylinder' olmalı, gelen: {kind!r}")


def _parse_terrain(data: Any, size: tuple[float, ...]) -> Terrain:
    _check_keys(data, "terrain", required={"cell_size", "hills"}, optional={"base"})
    hills = []
    for item in _as_list(data["hills"], "hills"):
        _check_keys(item, "hills", required={"center", "height", "sigma"})
        hills.append(
            Hill(
                center=_numbers(item["center"], 2, "center"),
                height=_number(item["height"], "height"),
                sigma=_number(item["sigma"], "sigma"),
            )
        )
    return Terrain.from_hills(
        size, _number(data["cell_size"], "cell_size"), hills, _number(data.get("base", 0), "base")
    )


def _check_keys(
    data: Any, where: str, required: set[str], optional: frozenset[str] | set[str] = frozenset()
) -> None:
    if not isinstance(data, dict):
        raise ScenarioError(f"{where}: anahtar-değer yapısı bekleniyor")
    if missing := required - data.keys():
        raise ScenarioError(f"{where}: eksik alan: {', '.join(sorted(missing))}")
    if unknown := data.keys() - required - optional:
        raise ScenarioError(f"{where}: bilinmeyen alan: {', '.join(sorted(map(str, unknown)))}")


def _as_list(value: Any, where: str) -> list[Any]:
    if not isinstance(value, list):
        raise ScenarioError(f"{where}: liste bekleniyor")
    return value


def _number(value: Any, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScenarioError(f"{where}: sayı bekleniyor, gelen: {value!r}")
    if not np.isfinite(value):
        raise ScenarioError(f"{where}: sonlu bir sayı bekleniyor")
    return float(value)


def _numbers(value: Any, count: int, where: str) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) != count:
        raise ScenarioError(f"{where}: {count} sayılık liste bekleniyor, gelen: {value!r}")
    return tuple(_number(v, where) for v in value)


# --- Rastgele üretim -------------------------------------------------------


@dataclass(frozen=True)
class Difficulty:
    """Bir zorluk seviyesindeki engel sayıları."""

    buildings: int
    no_fly_zones: int
    hills: int


DIFFICULTIES: dict[str, Difficulty] = {
    "easy": Difficulty(buildings=8, no_fly_zones=2, hills=2),
    "medium": Difficulty(buildings=20, no_fly_zones=4, hills=3),
    "hard": Difficulty(buildings=40, no_fly_zones=6, hills=4),
}

_SIZE = (1000.0, 1000.0)
_ALTITUDE = (30.0, 150.0)
_RESOLUTION = 20.0
_SAFETY_MARGIN = 10.0
_TERRAIN_CELL = 50.0
_MIN_MISSION_LENGTH = 600.0  # Başlangıç-hedef arası; görevler önemsiz kısalıkta olmasın.
_MIN_POINT_SPACING = 60.0  # İHA'ların başlangıçları (ve hedefleri) arası.
_MAX_ATTEMPTS = 10_000


def random_scenario(seed: int, difficulty: str = "medium", uav_count: int = 3) -> Scenario:
    """Tohumdan rastgele senaryo üretir. Aynı girdi her zaman aynı senaryoyu verir.

    Başlangıç ve hedeflerin serbest olması garantidir. Aralarında bir yol
    bulunması garanti **değildir**; bunu bilmek için planlama yapmak gerekir.
    """
    if difficulty not in DIFFICULTIES:
        raise ScenarioError(f"zorluk {', '.join(DIFFICULTIES)} değerlerinden biri olmalı")
    if uav_count < 1:
        raise ScenarioError("en az bir İHA gerekli")
    level = DIFFICULTIES[difficulty]
    rng = np.random.default_rng(seed)

    obstacles: list[Obstacle] = [
        _random_building(rng, f"bina-{i + 1}") for i in range(level.buildings)
    ]
    obstacles += [_random_no_fly_zone(rng, f"yasak-{i + 1}") for i in range(level.no_fly_zones)]
    hills = [
        Hill(
            center=(rng.uniform(0, _SIZE[0]), rng.uniform(0, _SIZE[1])),
            height=rng.uniform(30, 90),
            sigma=rng.uniform(60, 120),
        )
        for _ in range(level.hills)
    ]
    world = World(
        size=_SIZE,
        altitude=_ALTITUDE,
        resolution=_RESOLUTION,
        safety_margin=_SAFETY_MARGIN,
        obstacles=obstacles,
        terrain=Terrain.from_hills(_SIZE, _TERRAIN_CELL, hills),
    )
    return Scenario(
        name=f"rastgele-{difficulty}-{seed}",
        world=world,
        missions=_random_missions(rng, world, uav_count),
    )


def _random_building(rng: np.random.Generator, name: str) -> Box:
    width, depth = rng.uniform(40, 120, size=2)
    x, y = rng.uniform(0, _SIZE[0] - width), rng.uniform(0, _SIZE[1] - depth)
    height = rng.uniform(50, 160)
    return Box(
        lower=(float(x), float(y), 0.0),
        upper=(float(x + width), float(y + depth), float(height)),
        name=name,
    )


def _random_no_fly_zone(rng: np.random.Generator, name: str) -> Cylinder:
    x, y = rng.uniform(0, _SIZE[0]), rng.uniform(0, _SIZE[1])
    return Cylinder(center=(float(x), float(y)), radius=float(rng.uniform(50, 110)), name=name)


def _random_missions(rng: np.random.Generator, world: World, count: int) -> tuple[Mission, ...]:
    missions: list[Mission] = []
    for _ in range(_MAX_ATTEMPTS):
        start, goal = rng.uniform(world.lower, world.upper, size=(2, 3))
        if (
            np.linalg.norm(goal - start) >= _MIN_MISSION_LENGTH
            and world.is_free(start)
            and world.is_free(goal)
            and all(
                np.linalg.norm(start - m.start) >= _MIN_POINT_SPACING
                and np.linalg.norm(goal - m.goal) >= _MIN_POINT_SPACING
                for m in missions
            )
        ):
            missions.append(
                Mission(f"IHA-{len(missions) + 1}", tuple(start.tolist()), tuple(goal.tolist()))
            )
            if len(missions) == count:
                return tuple(missions)
    raise ScenarioError(f"{count} İHA için uygun başlangıç ve hedef bulunamadı")
