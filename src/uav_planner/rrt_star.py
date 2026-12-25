"""3 boyutlu RRT*: rastgele örneklemeyle büyüyen ve kendini iyileştiren ağaç.

Her adımda rastgele bir nokta seçilir, ağacın ona en yakın düğümünden o yöne sınırlı
bir adım atılır. Yeni düğüm, yakınındaki düğümler arasından kendisini en ucuza getiren
ebeveyne bağlanır. Ardından yakındaki düğümler, yeni düğüm üzerinden daha ucuza
geliyorsa ona taşınır (rewire). RRT'yi RRT* yapan bu son iki adımdır.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike

from uav_planner.planning import Coordinates, CostModel, PlanResult, Status, as_coordinates
from uav_planner.world import FloatArray, World


@dataclass(frozen=True)
class RRTStarConfig:
    """RRT* ayarları.

    ``max_iterations`` örnekleme sayısıdır. Hedefe ulaşınca durulmaz, kalan
    örnekler yolu iyileştirmek için kullanılır.
    ``step_size`` ağacın tek seferde uzayabileceği en büyük mesafedir (m).
    ``goal_bias`` hedefe ulaşılana kadar, rastgele nokta yerine hedefin seçilme olasılığıdır.

    Varsayılanlar 1000 x 1000 metrelik rastgele senaryolarda (tohum 1000-1007) ölçülerek
    seçildi. Adım boyu haritanın ölçeğine bağlıdır, küçük haritada küçültülmelidir.
    """

    max_iterations: int = 3000
    step_size: float = 250.0
    goal_bias: float = 0.05

    def __post_init__(self) -> None:
        if self.max_iterations < 1:
            raise ValueError("iterasyon sayısı en az 1 olmalı")
        if not (math.isfinite(self.step_size) and self.step_size > 0):
            raise ValueError("adım boyu pozitif olmalı")
        if not 0 <= self.goal_bias < 1:
            raise ValueError("hedef yanlılığı 0 ile 1 arasında olmalı (1 hariç)")


def plan_rrt_star(
    world: World,
    start: ArrayLike,
    goal: ArrayLike,
    cost_model: CostModel | None = None,
    config: RRTStarConfig | None = None,
    seed: int = 0,
) -> PlanResult:
    """``start`` ile ``goal`` arasında RRT* ile yol arar. Aynı tohum aynı yolu verir.

    ``NO_PATH``, yol olmadığı anlamına gelmez; verilen iterasyonla bulunamadığını söyler.
    """
    cost_model = cost_model or CostModel()
    config = config or RRTStarConfig()
    if not world.is_free(start):
        return PlanResult(Status.START_BLOCKED)
    if not world.is_free(goal):
        return PlanResult(Status.GOAL_BLOCKED)

    rng = np.random.default_rng(seed)
    goal_point = as_coordinates(goal)
    tree = _Tree(world, cost_model, config, as_coordinates(start))
    goal_node = tree.try_to_reach(goal_point, from_node=0)

    for _ in range(config.max_iterations):
        if goal_node is None and rng.random() < config.goal_bias:
            target = goal_point
        else:
            target = as_coordinates(rng.uniform(world.lower, world.upper))
        nearest = tree.nearest(target)
        new_point = _steer(tree.points[nearest], target, config.step_size)
        if not world.is_segment_free(tree.points[nearest], new_point):
            continue
        new_node = tree.insert(new_point, nearest)
        if goal_node is None:
            goal_node = tree.try_to_reach(goal_point, from_node=new_node)

    if goal_node is None:
        return PlanResult(Status.NO_PATH, explored=len(tree.points))
    path = np.array(tree.path_to(goal_node))
    return PlanResult(Status.SUCCESS, path, cost_model.path(path), len(tree.points))


class _Tree:
    """Kökü başlangıç noktası olan arama ağacı."""

    def __init__(
        self, world: World, cost_model: CostModel, config: RRTStarConfig, root: Coordinates
    ) -> None:
        self._world = world
        self._edge_cost = cost_model.edge
        self._step_size = config.step_size
        # RRT*'ın en iyiye yakınsaması için bağlantı yarıçapındaki katsayının alt sınırı
        # (Karaman ve Frazzoli, 2011, d = 3). Serbest hacim yerine ondan küçük olamayacak
        # olan bütün uçuş hacmi kullanılır; bu, katsayıyı yalnızca büyütür.
        volume = float(np.prod(world.upper - world.lower))
        unit_ball = 4.0 / 3.0 * math.pi
        self._gamma = 2.0 * (1.0 + 1.0 / 3.0) ** (1 / 3) * (volume / unit_ball) ** (1 / 3)

        self.points: list[Coordinates] = [root]
        self.parent = [-1]
        self.cost = [0.0]
        self._children: list[list[int]] = [[]]
        # Aynı noktaların dizi hali: uzaklıklar tek NumPy işlemiyle hesaplanır.
        self._array: FloatArray = np.empty((config.max_iterations + 2, 3))
        self._array[0] = root

    def nearest(self, point: Coordinates) -> int:
        return int(np.argmin(self._squared_distances(point)))

    def insert(self, point: Coordinates, nearest: int) -> int:
        """Noktayı en ucuz ebeveyne bağlar, sonra çevresini yeniden bağlar.

        ``nearest`` ile nokta arasının serbest olduğu önceden bilinmelidir.
        """
        near = self._near(point)
        parent, cost = self._choose_parent(point, near, nearest)
        node = len(self.points)
        self._array[node] = point
        self.points.append(point)
        self.parent.append(parent)
        self.cost.append(cost)
        self._children.append([])
        self._children[parent].append(node)
        self._rewire(node, near)
        return node

    def try_to_reach(self, goal: Coordinates, from_node: int) -> int | None:
        """Hedef bir adım uzaktaysa ve arası açıksa onu ağaca ekler."""
        point = self.points[from_node]
        if math.dist(point, goal) > self._step_size:
            return None
        if not self._world.is_segment_free(point, goal):
            return None
        return self.insert(goal, from_node)

    def path_to(self, node: int) -> list[Coordinates]:
        path = []
        while node != -1:
            path.append(self.points[node])
            node = self.parent[node]
        return path[::-1]

    def _squared_distances(self, point: Coordinates) -> FloatArray:
        difference = self._array[: len(self.points)] - point
        return np.einsum("ij,ij->i", difference, difference)

    def _near(self, point: Coordinates) -> list[int]:
        """Yakınlık yarıçapındaki düğümler. Ağaç sıklaştıkça yarıçap küçülür."""
        count = len(self.points) + 1
        radius = min(self._gamma * (math.log(count) / count) ** (1 / 3), self._step_size)
        return np.flatnonzero(self._squared_distances(point) <= radius**2).tolist()

    def _choose_parent(
        self, point: Coordinates, near: list[int], nearest: int
    ) -> tuple[int, float]:
        best = self.cost[nearest] + self._edge_cost(self.points[nearest], point)
        candidates = sorted(
            (self.cost[n] + self._edge_cost(self.points[n], point), n) for n in near
        )
        # Ucuzdan pahalıya gidildiği için çarpışmasız ilk aday en iyisidir.
        for cost, node in candidates:
            if cost >= best:
                break
            if self._world.is_segment_free(self.points[node], point):
                return node, cost
        return nearest, best

    def _rewire(self, node: int, near: list[int]) -> None:
        """Yakındaki düğümleri, yeni düğüm üzerinden daha ucuza geliyorlarsa ona bağlar."""
        point = self.points[node]
        for other in near:
            # Maliyet yöne bağlıdır: burada yeni düğümden diğerine gidiş gerekir.
            cost = self.cost[node] + self._edge_cost(point, self.points[other])
            if cost < self.cost[other] and self._world.is_segment_free(point, self.points[other]):
                self._children[self.parent[other]].remove(other)
                self._children[node].append(other)
                self.parent[other] = node
                self._update_costs(other, cost)

    def _update_costs(self, node: int, cost: float) -> None:
        """Ucuzlayan düğümün altındaki bütün düğümlerin maliyetini günceller."""
        self.cost[node] = cost
        stack = [node]
        while stack:
            parent = stack.pop()
            for child in self._children[parent]:
                self.cost[child] = self.cost[parent] + self._edge_cost(
                    self.points[parent], self.points[child]
                )
                stack.append(child)


def _steer(origin: Coordinates, target: Coordinates, step_size: float) -> Coordinates:
    """``origin`` noktasından ``target`` yönüne en fazla ``step_size`` kadar ilerler."""
    distance = math.dist(origin, target)
    if distance <= step_size:
        return target
    ratio = step_size / distance
    x, y, z = (o + ratio * (t - o) for o, t in zip(origin, target, strict=True))
    return x, y, z
