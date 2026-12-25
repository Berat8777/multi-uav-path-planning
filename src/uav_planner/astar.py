"""26 komşulu, 3 boyutlu A*.

Izgara düğümleri :class:`World` tarafından tanımlanır. Başlangıç ve hedef ızgaraya
yuvarlanmaz: ikisi de içinde bulundukları ızgara hücresinin köşelerine düz birer
parçayla bağlanan ek düğümlerdir. Böylece yol tam istenen noktada başlar ve biter.
"""

from __future__ import annotations

import heapq
import itertools
import math

import numpy as np
from numpy.typing import ArrayLike

from uav_planner.planning import CostModel, PlanResult, Status
from uav_planner.world import GridIndex, World

Coordinates = tuple[float, float, float]

# Izgarada karşılığı olmayan iki ek düğüm. Gerçek indisler negatif olamaz.
_START: GridIndex = (-1, -1, -1)
_GOAL: GridIndex = (-2, -2, -2)

_NEIGHBOUR_OFFSETS = [o for o in itertools.product((-1, 0, 1), repeat=3) if o != (0, 0, 0)]


def plan_astar(
    world: World, start: ArrayLike, goal: ArrayLike, cost_model: CostModel | None = None
) -> PlanResult:
    """``start`` ile ``goal`` arasında ızgara üzerindeki en düşük maliyetli yolu bulur.

    Sezgisel fonksiyon, düğümden hedefe engelsiz düz uçuşun maliyetidir. Gerçek
    maliyeti aşmaz ve tutarlıdır; bu yüzden kapatılan bir düğüm yeniden açılmaz.
    """
    cost_model = cost_model or CostModel()
    if not world.is_free(start):
        return PlanResult(Status.START_BLOCKED)
    if not world.is_free(goal):
        return PlanResult(Status.GOAL_BLOCKED)

    start_point, goal_point = _coordinates(start), _coordinates(goal)
    points: dict[GridIndex, Coordinates] = {_START: start_point, _GOAL: goal_point}
    shape, edge = world.grid_shape, cost_model.edge
    steps = [
        (offset, edge((0.0, 0.0, 0.0), tuple(world.resolution * o for o in offset)))
        for offset in _NEIGHBOUR_OFFSETS
    ]
    start_corners = _surrounding_nodes(world, start_point)
    goal_corners = set(_surrounding_nodes(world, goal_point))

    def point_of(node: GridIndex) -> Coordinates:
        if node not in points:
            points[node] = _coordinates(world.index_to_point(node))
        return points[node]

    def neighbours(node: GridIndex):
        """Komşu düğümler ve onlara gitmenin maliyeti (çarpışmaya bakmadan)."""
        if node == _START:
            for corner in start_corners:
                yield corner, edge(start_point, point_of(corner))
            if math.dist(start_point, goal_point) <= world.resolution:
                yield _GOAL, edge(start_point, goal_point)
            return
        i, j, k = node
        for (di, dj, dk), step_cost in steps:
            ni, nj, nk = i + di, j + dj, k + dk
            if 0 <= ni < shape[0] and 0 <= nj < shape[1] and 0 <= nk < shape[2]:
                yield (ni, nj, nk), step_cost
        if node in goal_corners:
            yield _GOAL, edge(point_of(node), goal_point)

    best_cost = {_START: 0.0}
    parent: dict[GridIndex, GridIndex] = {}
    closed: set[GridIndex] = set()
    node_is_free = {_GOAL: True}
    # Kuyruk (f, h, düğüm) tutar. f eşitse hedefe daha yakın görünen önce açılır.
    h_start = edge(start_point, goal_point)
    queue = [(h_start, h_start, _START)]

    while queue:
        _, _, node = heapq.heappop(queue)
        if node in closed:
            continue  # Daha ucuz bir yolla zaten açılmış eski kayıt.
        closed.add(node)
        if node == _GOAL:
            path = np.array([points[n] for n in _backtrack(parent)])
            return PlanResult(Status.SUCCESS, path, best_cost[_GOAL], len(closed))

        for neighbour, step_cost in neighbours(node):
            if neighbour in closed:
                continue
            new_cost = best_cost[node] + step_cost
            if new_cost >= best_cost.get(neighbour, math.inf):
                continue
            # Pahalı olan çarpışma kontrolü, yalnızca yol iyileşecekse yapılır.
            if neighbour not in node_is_free:
                node_is_free[neighbour] = world.is_free(point_of(neighbour))
            if not node_is_free[neighbour] or not world.is_segment_free(
                point_of(node), point_of(neighbour)
            ):
                continue
            best_cost[neighbour] = new_cost
            parent[neighbour] = node
            h = edge(point_of(neighbour), goal_point)
            heapq.heappush(queue, (new_cost + h, h, neighbour))

    return PlanResult(Status.NO_PATH, explored=len(closed))


def _surrounding_nodes(world: World, point: Coordinates) -> list[GridIndex]:
    """Noktanın içinde bulunduğu ızgara hücresinin (harita içindeki) köşeleri."""
    base = np.floor((np.array(point) - world.lower) / world.resolution).astype(int).tolist()
    corners = itertools.product(*((b, b + 1) for b in base))
    return [c for c in corners if all(i < n for i, n in zip(c, world.grid_shape, strict=True))]


def _backtrack(parent: dict[GridIndex, GridIndex]) -> list[GridIndex]:
    nodes = [_GOAL]
    while nodes[-1] != _START:
        nodes.append(parent[nodes[-1]])
    return nodes[::-1]


def _coordinates(point: ArrayLike) -> Coordinates:
    x, y, z = np.asarray(point, dtype=float).tolist()
    return x, y, z
