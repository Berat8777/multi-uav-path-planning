import itertools
from pathlib import Path

import numpy as np
import pytest

from uav_planner.scenario import (
    DIFFICULTIES,
    ScenarioError,
    load_scenario,
    random_scenario,
)
from uav_planner.world import Box, Cylinder

SCENARIO_DIR = Path(__file__).parents[1] / "scenarios"

VALID = """
name: deneme
world:
  size: [100, 80]
  altitude: [10, 50]
  resolution: 5
  safety_margin: 2
  obstacles:
    - {type: box, name: ev, lower: [40, 40, 0], upper: [50, 50, 20]}
    - {type: cylinder, center: [70, 20], radius: 8}
uavs:
  - {name: IHA-1, start: [5, 5, 20], goal: [90, 70, 30]}
"""


def write(tmp_path, text):
    path = tmp_path / "senaryo.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def test_yaml_values_reach_the_world(tmp_path):
    scenario = load_scenario(write(tmp_path, VALID))
    world = scenario.world
    assert scenario.name == "deneme"
    assert world.lower.tolist() == [0, 0, 10]
    assert world.upper.tolist() == [100, 80, 50]
    assert (world.resolution, world.safety_margin) == (5, 2)
    assert world.obstacles == (
        Box(lower=(40, 40, 0), upper=(50, 50, 20), name="ev"),
        Cylinder(center=(70, 20), radius=8),
    )
    assert world.terrain is None
    assert scenario.missions[0].goal == (90, 70, 30)


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ("safety_margin: 2", "safety_marjin: 2", "eksik alan: safety_margin"),
        ("resolution: 5", "resolution: 5\n  ruzgar: 3", "bilinmeyen alan: ruzgar"),
        ("resolution: 5", "resolution: hızlı", "sayı bekleniyor"),
        ("resolution: 5", "resolution: .nan", "sonlu"),
        ("size: [100, 80]", "size: [100]", "2 sayılık liste"),
        ("type: box", "type: koni", "engel türü"),
        ("upper: [50, 50, 20]", "upper: [30, 50, 20]", "ev: kutunun alt köşesi"),
        ("start: [5, 5, 20]", "start: [45, 45, 15]", "IHA-1 başlangıcı"),
        ("goal: [90, 70, 30]", "goal: [90, 90, 30]", "IHA-1 hedefi"),
        ("name: deneme", "name: [deneme", "senaryo.yaml"),
    ],
)
def test_broken_yaml_gives_a_clear_error(tmp_path, old, new, message):
    assert old in VALID
    with pytest.raises(ScenarioError, match=message):
        load_scenario(write(tmp_path, VALID.replace(old, new)))


def test_empty_file_is_rejected(tmp_path):
    with pytest.raises(ScenarioError, match="anahtar-değer"):
        load_scenario(write(tmp_path, ""))


@pytest.mark.parametrize("path", sorted(SCENARIO_DIR.glob("*.yaml")), ids=lambda p: p.stem)
def test_bundled_scenarios_load(path):
    assert load_scenario(path).missions


def test_search_and_rescue_needs_real_planning():
    """Örnek senaryoda hiçbir İHA hedefine düz çizgide gidememeli."""
    scenario = load_scenario(SCENARIO_DIR / "arama_kurtarma.yaml")
    assert len(scenario.missions) == 3
    for mission in scenario.missions:
        assert not scenario.world.is_segment_free(mission.start, mission.goal)


# --- Rastgele üretim -------------------------------------------------------


def fingerprint(scenario):
    return (
        scenario.world.obstacles,
        scenario.world.terrain.heights.tobytes(),
        scenario.missions,
    )


def test_same_seed_gives_the_same_scenario():
    assert fingerprint(random_scenario(7)) == fingerprint(random_scenario(7))


def test_different_seeds_give_different_scenarios():
    assert fingerprint(random_scenario(7)) != fingerprint(random_scenario(8))


@pytest.mark.parametrize("difficulty", DIFFICULTIES)
def test_random_scenarios_keep_their_promises(difficulty):
    level = DIFFICULTIES[difficulty]
    for seed in range(40):
        scenario = random_scenario(seed, difficulty)
        obstacles = scenario.world.obstacles
        assert sum(isinstance(o, Box) for o in obstacles) == level.buildings
        assert sum(isinstance(o, Cylinder) for o in obstacles) == level.no_fly_zones
        # Uçların serbestliğini Scenario kurucusu denetler; burada aralıklar sınanır.
        assert len(scenario.missions) == 3
        for m in scenario.missions:
            assert np.linalg.norm(np.subtract(m.goal, m.start)) >= 600
        for m, n in itertools.combinations(scenario.missions, 2):
            assert np.linalg.norm(np.subtract(m.start, n.start)) >= 60
            assert np.linalg.norm(np.subtract(m.goal, n.goal)) >= 60


def test_unknown_difficulty_is_rejected():
    with pytest.raises(ScenarioError, match="zorluk"):
        random_scenario(0, "imkansız")
