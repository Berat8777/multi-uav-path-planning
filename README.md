# 3D path planning for multiple UAVs

🇹🇷 [Türkçe oku](README.tr.md)

[![CI](https://github.com/Berat8777/multi-uav-path-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/Berat8777/multi-uav-path-planning/actions/workflows/ci.yml)

A simulation that plans collision-free routes for several UAVs on a 3D map with no-fly zones,
buildings and terrain. A* and RRT* are written from scratch and compared under the same conditions.

![Three UAVs flying between obstacles to their search points](docs/arama_kurtarma.gif)

*Search and rescue scenario. Gray boxes are buildings, red areas are no-fly zones, green hills are
terrain. In the 3D view on the left, paths are drawn in front of obstacles; see the top view on the
right for where they actually pass. Figure labels, code comments and program output are in Turkish.*

**Key results**

- A* solved all 120 random scenarios. RRT* with 3000 iterations solved 599 of 600 runs.
- RRT* gives the shorter path before smoothing, A* after smoothing. [Comparison](#comparison)
- In 91 of 120 missions where three UAVs cross at the center of the map, UAVs planned without
  knowledge of each other break the 30 m separation. With space-time reservation, every UAV reaches
  its goal in all six priority orders and the distance never drops below 30 m.
- The case where the method fails is also in the repo:
  [order dependence](#known-weakness-order-dependence).

## Setup and usage

Requires Python 3.11 or later. The commands are for Windows PowerShell.
On Linux and macOS, write `.venv/bin/python` instead of `.venv\Scripts\python`.

```powershell
git clone https://github.com/Berat8777/multi-uav-path-planning.git
cd multi-uav-path-planning
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

To generate the animation above:

```powershell
.venv\Scripts\python -m uav_planner scenarios/arama_kurtarma.yaml --gif outputs/demo.gif
```

Tests and benchmark (the benchmark takes a few minutes; run it while the computer is idle):

```powershell
.venv\Scripts\python -m pytest
.venv\Scripts\python benchmarks/run_benchmark.py
```

## Problem and scenarios

Three UAVs fly to different search points in a search and rescue mission. Each route must:

- stay at least 10 m away from buildings, no-fly zones and terrain,
- stay between the minimum and maximum altitude,
- keep at least 30 m from the other UAVs at all times,
- be short and avoid unnecessary climbing.

| Scenario | What does it show? |
|---|---|
| [arama_kurtarma.yaml](scenarios/arama_kurtarma.yaml) | Search and rescue: three missions among terrain, buildings and no-fly zones |
| [ortak_gecit.yaml](scenarios/ortak_gecit.yaml) | Shared gap: three UAVs meeting at a single opening |
| [dar_koridor.yaml](scenarios/dar_koridor.yaml) | Narrow corridor: a case where prioritized planning can fail |

## Comparison

120 random scenarios, three difficulty levels, one mission per scenario. RRT* was run with 5 seeds
per scenario; the number in parentheses is the iteration count, and ± is the standard deviation
across seeds.

| Metric (few / medium / many obstacles) | A* | RRT* (500) | RRT* (3000) |
|---|---|---|---|
| Success rate | 100.0% / 100.0% / 100.0% | 100.0% / 99.5% / 93.5% | 100.0% / 100.0% / 99.5% |
| Mean path length (m) | 865 / 857 / 869 | 852 ± 17 / 847 ± 26 / 894 ± 47 | 833 ± 7 / 821 ± 8 / 841 ± 12 |
| Length after smoothing (m) | 814 / 803 / 819 | 829 ± 10 / 825 ± 16 / 865 ± 33 | 818 ± 3 / 808 ± 5 / 828 ± 10 |
| Total turning angle (°) | 624 / 618 / 535 | 100 ± 30 / 107 ± 33 / 146 ± 57 | 109 ± 33 / 115 ± 35 / 126 ± 37 |
| Turning after smoothing (°) | 26 / 39 / 68 | 36 ± 11 / 55 ± 18 / 98 ± 36 | 28 ± 6 / 43 ± 11 / 70 ± 19 |
| Mean time (s) | 0.13 / 0.13 / 0.13 | 0.05 / 0.05 / 0.05 | 0.34 / 0.36 / 0.37 |
| Worst time (s) | 0.29 / 0.39 / 0.47 | 0.05 / 0.06 / 0.06 | 0.37 / 0.42 / 0.44 |

Length and turning are compared only on scenarios solved by every run (40 / 39 / 31). Times are the
median of three measurements on an Intel Core i5-13500H with pure Python code. Detailed tables and
raw data (in Turkish): [docs/benchmark](docs/benchmark/sonuclar.md).

**Which one would I choose, and when?**

- **A\*:** My first choice when the map is known and the grid has a reasonable size. It solved all
  120 scenarios, always returns the same path for the same input, and gives the shortest path on
  average after smoothing. Its raw path is long and jagged and should not be used without smoothing.
- **RRT\* (500 iterations):** When a quick first path is needed. It is the fastest, but with many
  obstacles some runs found no path, and its paths are longer.
- **RRT\* (3000 iterations):** For a fixed-wing UAV that needs wide turns. In this test it is slower
  than A* on average. Since it has no grid, it should also have an advantage on very large maps, but
  that was not measured here.

The running time of RRT* is set by the iteration count, so the time comparison depends on that choice.

### Grid resolution

![A* running time grows as the grid spacing shrinks](docs/benchmark/cozunurluk.png)

Reducing the spacing from 20 m to 10 m increases the number of nodes by a factor of 7.3 and the mean
time by a factor of about 6, while lowering the path cost by only about 1% (911 -> 904).

### Multi-UAV results

Missions where three UAVs cross at the center of the map at the same time, in all six priority orders:

| Metric | Few obstacles | Medium | Many obstacles |
|---|---|---|---|
| Scenarios that would break separation if planned independently | 32/40 | 31/40 | 28/40 |
| Minimum distance when planned independently | 0.0 m | 0.0 m | 0.0 m |
| Success, default order | 40/40 (100.0%) | 40/40 (100.0%) | 40/40 (100.0%) |
| Success, all six orders | 240/240 (100.0%) | 240/240 (100.0%) | 240/240 (100.0%) |
| Actual minimum distance | 30.0 m | 30.0 m | 30.0 m |
| Scenarios where the order changes success | 0/40 | 0/40 | 0/40 |
| Scenarios where the order changes arrival time | 21/40 | 25/40 | 24/40 |

These missions were generated separately because UAVs rarely meet in random missions. The order
changed the arrival time in more than half of the scenarios but never changed success: in open space
there is room to get out of the way. For a case where success does change, see the
[narrow corridor example](#known-weakness-order-dependence).

## How does it work?

### World model

| Element | Representation | Safety margin |
|---|---|---|
| Building | Axis-aligned box | In every direction |
| No-fly zone | Vertical cylinder, optional upper limit | In radius and height |
| Terrain | Height map, bilinear interpolation | Vertical (minimum height above ground) |

All planners check collisions through the same two functions:

```python
from uav_planner.scenario import load_scenario, random_scenario

scenario = load_scenario("scenarios/arama_kurtarma.yaml")
world, mission = scenario.world, scenario.missions[0]

world.is_free(mission.start)  # True
world.is_segment_free(mission.start, mission.goal)  # False: the straight line hits an obstacle

random_scenario(seed=7, difficulty="hard")  # same seed, same scenario
```

`is_segment_free` does not sample the segment; it solves the intersection analytically. Testing
points at fixed intervals can miss an obstacle thinner than the interval. Here, for each obstacle,
the `t` interval in which the segment lies inside the obstacle is computed and checked for overlap
with `[0, 1]`.

Before the exact computation, a cheap test discards obstacles that do not touch the bounding box of
the segment. This does not change the result and speeds up all planners equally.

### A*

```python
from uav_planner.astar import plan_astar
from uav_planner.planning import CostModel

result = plan_astar(world, mission.start, mission.goal, CostModel(climb_weight=1.0))
result.path  # array of shape (n, 3), meters
```

Each grid node has 26 neighbors. The start and goal are not rounded to the grid; they are connected
to the corners of their cells with straight segments. It is not enough for two nodes to be free: the
step between them is also tested with `is_segment_free`.

**Cost:** the cost of flying straight from point `a` to point `b` is

```text
c(a, b) = |b - a| + w * max(0, b_z - a_z)
```

Climbing adds cost because it uses energy; descending does not. With `w = 1`, every meter climbed
counts as one extra meter of straight flight. This is a design choice, not a value measured from
aircraft data.

**Heuristic:** `h(n) = c(n, goal)`, the cost of flying straight as if there were no obstacles. It can
never exceed the true cost, for two reasons:

1. No path is shorter than the straight line between two points.
2. The total climb of any path is at least the net height difference between start and goal.

The same two reasons hold for every intermediate node: `h(n) <= c(n, m) + h(m)`. The heuristic is
therefore consistent, and a closed node never has to be reopened. The "octile" distance, which counts
grid steps, would be a tighter estimate, but since the goal does not have to be a grid node, it could
exceed the true cost on the last segment.

The tests compare the resulting cost with a separate Dijkstra implementation that uses no heuristic.

### RRT*

```python
from uav_planner.rrt_star import RRTStarConfig, plan_rrt_star

config = RRTStarConfig(max_iterations=3000, step_size=250, goal_bias=0.05)
result = plan_rrt_star(world, mission.start, mission.goal, config=config, seed=0)
```

It uses the same collision checking, cost and result type as A*, but has no grid. In each iteration:

1. **Sample:** Pick a random point in the flight volume. Until the goal is reached, pick the goal
   itself with probability `goal_bias`.
2. **Steer:** Move from the nearest node of the tree toward that point by at most `step_size`.
3. **Choose parent:** Connect the new node to the nearby node that reaches it at the lowest cost.
4. **Rewire:** Move neighbors to the new node if they become cheaper through it.

RRT has no steps 3 and 4, so the first path it finds never improves. In RRT*, the cost approaches the
optimum as iterations increase (asymptotic optimality). For this, the neighborhood radius shrinks as
`min(gamma * (ln n / n)^(1/3), step_size)`. `gamma` is computed from the lower bound given by Karaman
and Frazzoli.

The nearest node is found by checking all nodes. In a hard scenario this search took 9% of the time
(3000 iterations) and 12% (10,000 iterations). A KD-tree was not added because it could save at most
that share.

### Path smoothing

```python
from uav_planner.smoothing import coordinated_turn_radius, smooth_path

radius = coordinated_turn_radius(speed=20, bank_angle=30)  # 70.6 m
smooth = smooth_path(world, result.path, radius)
smooth.min_turn_radius, smooth.max_climb_angle
```

1. **Shortcutting:** Dynamic programming selects the subset of path points that gives the cheapest
   collision-free path. This is where the jagged steps of A* disappear.
2. **Rounding:** Each remaining corner is replaced by a circular arc tangent to both segments.
3. **Rechecking:** The arc passes on the inside of the corner, where there may be an obstacle. If it
   collides, the radius is reduced by 20% and tried again. If no arc fits down to 1 meter, the corner
   stays sharp and its radius is reported as 0.

Arcs are used because their radius is directly the turning radius of the UAV.

**Can a fixed-wing UAV fly this path?** A rotary-wing UAV can turn in place, but a fixed-wing one
cannot turn tighter than `v^2 / (g * tan(bank))`. For 20 m/s and a 30 degree bank, the limit is
70.6 meters. Measured on 120 random scenarios (seeds 2000-2039):

| Among the paths found (few / medium / many obstacles) | A* | RRT* (3000) |
|---|---|---|
| All turns at least 70.6 m | 87.5% / 87.5% / 65.0% | 97.0% / 95.5% / 81.4% |
| Climb also at most 15° | 87.5% / 82.5% / 55.0% | 95.5% / 92.5% / 66.3% |

So the answer is "usually, but not always", and it gets harder as obstacles increase. The 15 degree
climb limit is an assumption.

### Multiple UAVs

```python
from uav_planner.multi_uav import FleetConfig, FleetPlanner

planner = FleetPlanner(world, FleetConfig(speed=20, min_separation=30))
fleet = planner.plan(scenario.missions, order=(0, 1, 2))
fleet.success, fleet.min_separation
[(p.name, p.decision.value, p.log) for p in fleet.plans]
```

**Prioritized planning:** UAVs are planned one after another. The position of each planned UAV is
reserved over time and becomes a moving obstacle for the ones after it.

**Space-time A\*:** The state is no longer just a position but a (node, time) pair. In addition to the
26 neighbors, waiting in place is also a move. The heuristic is the true cost computed backward from
the goal as if the other UAVs did not exist. Since other UAVs can only make a path longer, this value
never exceeds the true cost.

**Separation check:** The relative position of two UAVs changes linearly during a move, so the moment
they are closest is found with a formula. Checking only the start of each step would not be enough:
two UAVs swapping places are far apart at the start of each step but collide on the way.

**Rules:** If no route is found, a rule is applied depending on the reason, and planning is retried.
Every decision is recorded together with its reason.

| Reason | Rule |
|---|---|
| Takeoff point is occupied | Wait on the ground until it is free |
| No route | Wait on the ground until the others arrive; if there is still none, change the goal altitude |
| Another UAV is hovering at the goal | Change the goal altitude (waiting does not help) |
| Obstacles block the goal, or no options are left | Return: cancel the mission and stay at base |

In `scenarios/ortak_gecit.yaml`, three UAVs have to pass through a single opening. When planned
without knowledge of each other, their minimum distance is 0 m, so they collide. With reservation, all
three reach their goals in all six priority orders and the distance never drops below 30 meters.

![Comparison of the independent plan and the plan with reservation](docs/once_sonra.png)

#### Known weakness: order dependence

Prioritized planning may fail to find a solution even when one exists. `scenarios/dar_koridor.yaml`
shows this. The goal of IHA-1 is inside a narrow corridor, and IHA-2 has to pass through the same
corridor. (IHA is Turkish for UAV.)

| Order | IHA-1 | IHA-2 |
|---|---|---|
| IHA-1 first | Reaches its goal | Returns because the corridor is blocked |
| IHA-2 first | Reaches its goal | Reaches its goal |

The UAV planned first does not consider the next one, and its plan never changes afterward. Methods
such as CBS (Conflict-Based Search) handle conflicts jointly and do not have this problem, but they
are more expensive.

## Repository structure

```text
src/uav_planner/
  world.py         map, obstacles, terrain and collision checking
  scenario.py      YAML loading and random scenario generation
  planning.py      shared cost model and result type
  astar.py         26-neighbor A*
  rrt_star.py      RRT*
  smoothing.py     shortcutting and corner rounding
  multi_uav.py     space-time reservation and rule layer
  metrics.py       path length and turning angle
  visualize.py     animation and comparison figure
scenarios/         YAML scenarios
benchmarks/        benchmark script
docs/              figures, result tables and raw data
tests/             tests
```

## Limitations

- Obstacles are static and known in advance. There is no wind and no flight dynamics.
- Boxes can only be axis-aligned.
- At box corners, the safety margin blocks slightly more space than necessary.
- The terrain margin is measured vertically. On a steep slope, the true distance to the terrain can be
  smaller than the margin.
- In random scenarios the start and goal are free, but a path between them is not guaranteed.
- The A* path is optimal only on the grid. Because motion is limited to 26 directions, even in empty
  space the path can be up to about 13% longer than the straight line.
- A* cannot see a narrow gap that contains no grid node. The resolution has to be increased.
- When RRT* reports that no path was found, this does not prove that none exists, only that it was not
  found within the given iterations. For an enclosed goal it uses up all iterations.
- The RRT* settings were chosen for a 1000 x 1000 meter map and must be tuned again for other scales.
- Smoothing does not guarantee the turning radius; it looks for the largest radius that fits and
  reports the result. The exact solution for fixed-wing UAVs is to include the constraint in planning
  (for example with Dubins curves).
- Curvature changes instantly when entering an arc. A real aircraft needs time to bank.
- In the multi-UAV part, UAVs are assumed to be rotary-wing: they can hover and fly vertically.
- Multi-UAV routes are not smoothed. Smoothing changes the timing, so separation would have to be
  checked again.
- All plans are made before takeoff. There is no replanning during flight.

## Next steps

- CBS, or a layer on top that tries different orders, to remove the order dependence
- Including turn and climb limits in planning (Dubins curves for fixed-wing UAVs)
- Smoothing multi-UAV routes and checking separation again
- Replanning during flight (for example D* Lite) and moving obstacles
- V formation with a leader-follower approach

## References

- A*: P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of
  Minimum Cost Paths", IEEE Transactions on Systems Science and Cybernetics, 1968.
- RRT*: S. Karaman, E. Frazzoli, "Sampling-based Algorithms for Optimal Motion Planning",
  The International Journal of Robotics Research, 2011.
- Prioritized planning and space-time A*: D. Silver, "Cooperative Pathfinding", AIIDE, 2005.
- CBS: G. Sharon, R. Stern, A. Felner, N. R. Sturtevant, "Conflict-Based Search for Optimal
  Multi-Agent Pathfinding", Artificial Intelligence, 2015.
- Box intersection (slab method): T. L. Kay, J. T. Kajiya, "Ray Tracing Complex Scenes", SIGGRAPH 1986.
- Libraries: NumPy, Matplotlib, PyYAML, pytest, Ruff.

## License

[MIT](LICENSE)
