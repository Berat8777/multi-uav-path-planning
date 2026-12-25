"""Komut satırından filo planlama.

python -m uav_planner scenarios/arama_kurtarma.yaml --gif outputs/demo.gif
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from uav_planner.multi_uav import FleetConfig, FleetPlan, FleetPlanner
from uav_planner.scenario import Scenario, ScenarioError, load_scenario


def main(arguments: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m uav_planner", description="Bir senaryodaki İHA filosunu planlar."
    )
    parser.add_argument("scenario", type=Path, help="YAML senaryo dosyası")
    parser.add_argument("--gif", type=Path, help="uçuş animasyonunun yazılacağı dosya")
    parser.add_argument("--compare", type=Path, help="önce/sonra görselinin yazılacağı dosya")
    parser.add_argument("--separation", type=float, default=30.0, help="en küçük ayrım (m)")
    parser.add_argument("--speed", type=float, default=20.0, help="azami hız (m/s)")
    parser.add_argument(
        "--order", type=int, nargs="+", help="öncelik sırası, 1'den başlayarak (örnek: 2 1 3)"
    )
    options = parser.parse_args(arguments)
    try:
        scenario = load_scenario(options.scenario)
        config = FleetConfig(speed=options.speed, min_separation=options.separation)
        planner = FleetPlanner(scenario.world, config)
        order = None if options.order is None else [i - 1 for i in options.order]
        plan = planner.plan(scenario.missions, order)
    except (ScenarioError, ValueError, OSError) as error:
        parser.error(str(error))

    print(_report(scenario, plan, config))
    if options.gif or options.compare:
        from uav_planner import visualize  # Matplotlib yalnızca çizim istenince yüklenir.

        if options.gif:
            visualize.animate(scenario.world, plan, options.gif, title=scenario.name)
            print(f"Animasyon: {options.gif}")
        if options.compare:
            before = planner.plan_independently(scenario.missions)
            visualize.compare(scenario.world, before, plan, config.min_separation, options.compare)
            print(f"Karşılaştırma: {options.compare}")
    return 0 if plan.success else 1


def _report(scenario: Scenario, plan: FleetPlan, config: FleetConfig) -> str:
    lines = [f"Senaryo: {scenario.name}"]
    for uav in plan.plans:
        line = f"  {uav.name}: {uav.decision.value}"
        if uav.trajectory is not None:
            line += f", {uav.trajectory.arrival_time:.1f} s sonra hedefte"
        lines.append(line)
        lines += [f"      {reason}" for reason in uav.log]
    if math.isfinite(plan.min_separation):
        lines.append(
            f"En küçük mesafe: {plan.min_separation:.1f} m (sınır {config.min_separation:g} m)"
        )
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
