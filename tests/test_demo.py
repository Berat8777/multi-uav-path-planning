"""Komut satırı, görseller ve README örnekleri."""

import re
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from uav_planner import visualize
from uav_planner.__main__ import main
from uav_planner.multi_uav import FleetPlan, FleetPlanner
from uav_planner.scenario import load_scenario
from uav_planner.world import Cylinder

ROOT = Path(__file__).parents[1]
SHARED_GAP = str(ROOT / "scenarios" / "ortak_gecit.yaml")
CORRIDOR = str(ROOT / "scenarios" / "dar_koridor.yaml")


def test_command_reports_every_uav_and_the_separation(capsys):
    assert main([SHARED_GAP]) == 0
    output = capsys.readouterr().out
    assert all(f"IHA-{i}: doğrudan git" in output for i in (1, 2, 3))
    separation = float(re.search(r"En küçük mesafe: ([\d.]+) m", output)[1])
    assert separation >= 30


def test_order_option_is_one_based_and_failure_sets_the_exit_code(capsys):
    assert main([CORRIDOR, "--order", "1", "2"]) == 1
    assert "geri dön" in capsys.readouterr().out
    assert main([CORRIDOR, "--order", "2", "1"]) == 0


@pytest.mark.parametrize(
    "arguments",
    [["yok.yaml"], [CORRIDOR, "--order", "1", "1"], [CORRIDOR, "--separation", "-5"]],
)
def test_bad_input_gives_a_message_instead_of_a_traceback(arguments, capsys):
    with pytest.raises(SystemExit) as error:
        main(arguments)
    assert error.value.code == 2
    assert "error:" in capsys.readouterr().err


def test_animation_and_comparison_are_written(tmp_path):
    scenario = load_scenario(CORRIDOR)
    planner = FleetPlanner(scenario.world)
    # Kötü sıra: IHA-2 hiç kalkmaz, çizim bunu da kaldırabilmeli.
    plan = planner.plan(scenario.missions)
    assert not plan.success
    visualize.animate(scenario.world, plan, tmp_path / "a.gif", "deneme", frames=4, fps=2)
    with Image.open(tmp_path / "a.gif") as gif:
        assert gif.n_frames >= 3

    before = planner.plan_independently(scenario.missions)
    after = planner.plan(scenario.missions, order=(1, 0))
    visualize.compare(scenario.world, before, after, 30, tmp_path / "b.png")
    with Image.open(tmp_path / "b.png") as image:
        assert min(image.size) > 500


def test_plotted_separation_agrees_with_the_plan():
    scenario = load_scenario(SHARED_GAP)
    plan = FleetPlanner(scenario.world).plan(scenario.missions)
    times = np.arange(0, 30, 0.01)
    plotted = visualize._separation_over_time(plan, times)
    assert plotted.min() == pytest.approx(plan.min_separation, abs=0.05)
    assert np.isinf(visualize._separation_over_time(FleetPlan(plan.plans[:1]), times)).all()


def test_unbounded_zone_is_drawn_up_to_the_ceiling():
    faces = visualize._faces(Cylinder(center=(0, 0), radius=5), ceiling=90)
    assert max(z for face in faces for _, _, z in face) == 90


def test_readme_examples_run():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    examples = re.findall(r"```python\n(.*?)```", readme, re.DOTALL)
    assert len(examples) >= 4
    names = {}
    for example in examples:
        exec(example.replace('"scenarios/', f'r"{ROOT}/scenarios/'), names)
    assert names["fleet"].success


def test_readme_links_point_to_existing_files():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    targets = re.findall(r"\]\((?!https?:|#)([^)#]+)", readme)
    assert targets
    assert [t for t in targets if not (ROOT / t).exists()] == []
