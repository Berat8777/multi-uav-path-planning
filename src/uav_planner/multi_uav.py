"""Çoklu İHA: öncelikli planlama, zaman-uzay rezervasyonu ve kural tabanlı kararlar.

İHA'lar sırayla planlanır. Planlanan her İHA'nın konumu zamanla birlikte ayrılır ve
sonrakiler için hareketli bir engele dönüşür. Sonraki İHA, durumu (düğüm, zaman) olan
bir A* ile hem engellerden hem de ayrılmış konumlardan kaçınarak planlanır.

Kabuller
--------
* Zaman eşit adımlara (tik) bölünür. Bir tikte en çok yarım ızgara aralığı uçulur; düz,
  yüzey köşegeni ve hacim köşegeni hamleleri 2, 3 ve 4 tik sürer. Hız ``speed`` değerini
  hiç aşmaz.
* İHA havada asılı bekleyebilir, yani döner kanatlıdır.
* Kalkıştan önce İHA yerdedir ve hava sahasında yer kaplamaz. Hedefe varınca orada asılı
  kalır ve yerini sonsuza kadar ayırır.
"""

from __future__ import annotations

import heapq
import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum
from itertools import pairwise

import numpy as np

from uav_planner.planning import Coordinates, CostModel, as_coordinates
from uav_planner.scenario import Mission
from uav_planner.world import FloatArray, GridIndex, World

# Izgarada karşılığı olmayan iki ek düğüm. Gerçek indisler negatif olamaz.
_START: GridIndex = (-1, -1, -1)
_GOAL: GridIndex = (-2, -2, -2)

_NEIGHBOUR_OFFSETS = [o for o in itertools.product((-1, 0, 1), repeat=3) if o != (0, 0, 0)]


@dataclass(frozen=True)
class FleetConfig:
    """Filo ayarları.

    ``speed`` azami uçuş hızıdır (m/s). ``min_separation`` iki İHA'nın hiçbir anda
    altına inemeyeceği uzaklıktır (m). ``max_expansions`` tek bir zaman-uzay aramasında
    açılabilecek en çok durum sayısıdır; aşılırsa rota yok sayılır.
    """

    speed: float = 20.0
    min_separation: float = 30.0
    max_expansions: int = 20_000

    def __post_init__(self) -> None:
        if not (math.isfinite(self.speed) and self.speed > 0):
            raise ValueError("hız pozitif olmalı")
        if not (math.isfinite(self.min_separation) and self.min_separation > 0):
            raise ValueError("en küçük ayrım pozitif olmalı")
        if self.max_expansions < 1:
            raise ValueError("açılacak durum sayısı en az 1 olmalı")


@dataclass(frozen=True)
class Trajectory:
    """Zaman damgalı yol. İki nokta arasında hız sabittir, son noktada asılı kalınır."""

    ticks: tuple[int, ...]
    points: FloatArray
    tick_duration: float

    @property
    def times(self) -> FloatArray:
        return np.array(self.ticks) * self.tick_duration

    @property
    def arrival_time(self) -> float:
        return self.ticks[-1] * self.tick_duration

    def positions(self, times: FloatArray) -> FloatArray:
        """Verilen anlardaki konumlar. Kalkıştan önce İHA havada değildir, değer NaN olur."""
        times = np.asarray(times, dtype=float)
        columns = [np.interp(times, self.times, axis, left=np.nan) for axis in self.points.T]
        return np.stack(columns, axis=-1)


class Decision(Enum):
    """Kural katmanının bir İHA için verdiği son karar."""

    GO = "doğrudan git"
    WAIT = "yerde bekle, sonra git"
    CHANGE_ALTITUDE = "hedefte başka irtifaya git"
    RETURN = "geri dön: görev iptal, üste kal"


class Failure(Enum):
    """Zaman-uzay aramasının neden başarısız olduğu. Kurallar buna göre seçilir."""

    START_BUSY = "kalkış noktası dolu"
    GOAL_BUSY = "hedefte başka bir İHA asılı"
    GOAL_BLOCKED = "hedef engelin içinde veya harita dışında"
    UNREACHABLE = "engeller yüzünden hedefe yol yok"
    NO_ROUTE = "diğer İHA'lardan kaçınan rota bulunamadı"


@dataclass(frozen=True)
class UavPlan:
    """Bir İHA'nın planı. ``log``, kuralların hangi nedenle ne yaptığını sırayla tutar."""

    name: str
    decision: Decision
    trajectory: Trajectory | None = None
    log: tuple[str, ...] = ()

    @property
    def success(self) -> bool:
        return self.trajectory is not None


@dataclass(frozen=True)
class FleetPlan:
    """Filonun planı. Planlar, öncelik sırasında değil görev listesindeki sıradadır."""

    plans: tuple[UavPlan, ...]

    @property
    def success(self) -> bool:
        """Bütün İHA'lar bir hedefe ulaşıyor mu?"""
        return all(p.success for p in self.plans)

    @property
    def min_separation(self) -> float:
        """Herhangi iki İHA'nın uçuş boyunca birbirine en çok yaklaştığı uzaklık (m)."""
        flown = [p.trajectory for p in self.plans if p.trajectory is not None]
        pairs = itertools.combinations(flown, 2)
        return min((closest_approach(a, b) for a, b in pairs), default=math.inf)


def closest_approach(a: Trajectory, b: Trajectory) -> float:
    """İki İHA'nın aynı anda havadayken birbirine en çok yaklaştığı uzaklık (m)."""
    first = max(a.times[0], b.times[0])
    # Bu anların arasında iki İHA da sabit hızla uçar. Sonuncudan sonra ikisi de durur.
    times = np.union1d(a.times, b.times)
    times = np.append(times[times >= first], times[-1] + 1.0)
    return float(_closest_distances(a.positions(times) - b.positions(times)).min())


def _closest_distances(relative: FloatArray) -> FloatArray:
    """Bağıl konum her adımda doğrusal değişirken, adım başına sıfıra en yakın uzaklık.

    ``relative`` boyutu (..., adım + 1, 3) dizidir. ``r(s) = r0 + s*d`` için ``|r(s)|``
    en küçük değerini ``s = -(r0 . d) / |d|^2`` noktasında alır, ``s`` [0, 1] ile sınırlanır.
    """
    start = relative[..., :-1, :]
    change = relative[..., 1:, :] - start
    length_sq = (change**2).sum(axis=-1)
    projection = -(start * change).sum(axis=-1)
    s = np.clip(projection / np.where(length_sq > 0, length_sq, 1.0), 0.0, 1.0)
    return np.linalg.norm(start + s[..., None] * change, axis=-1)


class ReservationTable:
    """Planlanmış İHA'ların her tikteki konumu."""

    def __init__(self, min_separation: float) -> None:
        self._min_separation = min_separation
        # (İHA, tik, 3). Kalkıştan önce NaN; varıştan sonra son konum tekrarlanır.
        self._positions: FloatArray = np.empty((0, 1, 3))

    @property
    def last_tick(self) -> int:
        """Bu tikten sonra ayrılmış konumlar artık değişmez."""
        return self._positions.shape[1] - 1

    def add(self, trajectory: Trajectory) -> None:
        last = max(self.last_tick, trajectory.ticks[-1])
        times = np.arange(last + 1) * trajectory.tick_duration
        padding = ((0, 0), (0, last - self.last_tick), (0, 0))
        extended = np.pad(self._positions, padding, mode="edge") if len(self._positions) else None
        added = trajectory.positions(times)[None]
        self._positions = added if extended is None else np.concatenate([extended, added])

    def is_move_safe(self, a: Coordinates, b: Coordinates, tick: int, duration: int) -> bool:
        """``tick`` anında başlayıp ``duration`` tik süren düz hamle ayrımı koruyor mu?

        Yalnızca tik anlarına değil hamlenin tamamına bakılır. Bu yüzden iki İHA'nın yer
        değiştirmesi (ikisi de tik anlarında uzakken yolda çarpışmaları) da yakalanır.
        """
        ticks = np.minimum(np.arange(tick, tick + duration + 1), self.last_tick)
        start, end = np.array(a), np.array(b)
        own = start + np.linspace(0.0, 1.0, duration + 1)[:, None] * (end - start)
        return self._is_separated(self._positions[:, ticks] - own)

    def is_free_forever(self, point: Coordinates, tick: int) -> bool:
        """``tick`` anından sonra noktada süresiz asılı kalmak ayrımı koruyor mu?"""
        rest = self._positions[:, min(tick, self.last_tick) :]
        return self._is_separated(rest - np.array(point))

    def is_parked_near(self, point: Coordinates) -> bool:
        """Noktanın yakınında, hedefine varmış ve hiç ayrılmayacak bir İHA var mı?"""
        return not self.is_free_forever(point, self.last_tick)

    def first_safe_tick(self, point: Coordinates, tick: int) -> int | None:
        """``tick`` veya sonrasında noktanın boş olduğu ilk an. Hiç boşalmıyorsa ``None``."""
        for candidate in range(tick, max(tick, self.last_tick) + 1):
            if self.is_move_safe(point, point, candidate, 1):
                return candidate
        return None

    def _is_separated(self, relative: FloatArray) -> bool:
        # NaN ile karşılaştırma yanlış döner: henüz kalkmamış İHA çatışma sayılmaz. Tik
        # anlarına ayrıca bakılır, çünkü kalkış anından önceki adımın başı NaN'dır.
        limit = self._min_separation - 1e-9
        at_ticks = np.linalg.norm(relative, axis=-1)
        return not ((at_ticks < limit).any() or (_closest_distances(relative) < limit).any())


@dataclass
class _StaticGraph:
    """Engellere göre ızgara. Çarpışma sonuçları bütün İHA'lar için bir kez hesaplanır."""

    world: World
    _points: dict[GridIndex, Coordinates] = field(default_factory=dict)
    _node_is_free: dict[GridIndex, bool] = field(default_factory=dict)
    _edge_is_free: dict[tuple[GridIndex, GridIndex], bool] = field(default_factory=dict)

    def point(self, node: GridIndex) -> Coordinates:
        if node not in self._points:
            self._points[node] = as_coordinates(self.world.index_to_point(node))
        return self._points[node]

    def neighbours(self, node: GridIndex) -> list[GridIndex]:
        """Harita içindeki komşular. Aradaki çarpışmaya ayrıca bakılmalıdır."""
        (i, j, k), (nx, ny, nz) = node, self.world.grid_shape
        return [
            (i + di, j + dj, k + dk)
            for di, dj, dk in _NEIGHBOUR_OFFSETS
            if 0 <= i + di < nx and 0 <= j + dj < ny and 0 <= k + dk < nz
        ]

    def is_edge_free(self, a: GridIndex, b: GridIndex) -> bool:
        for node in (a, b):
            if node not in self._node_is_free:
                self._node_is_free[node] = self.world.is_free(self.point(node))
            if not self._node_is_free[node]:
                return False
        key = (a, b) if a < b else (b, a)
        if key not in self._edge_is_free:
            self._edge_is_free[key] = self.world.is_segment_free(self.point(a), self.point(b))
        return self._edge_is_free[key]

    def links(self, point: Coordinates) -> list[GridIndex]:
        """Izgara dışı bir noktanın düz çizgiyle bağlanabildiği hücre köşeleri."""
        corners = self.world.surrounding_nodes(point)
        return [n for n in corners if self.world.is_segment_free(point, self.point(n))]


class FleetPlanner:
    """Bir dünyada filo planlar. Aynı nesne farklı sıraları denerken hesapları paylaşır."""

    def __init__(
        self,
        world: World,
        config: FleetConfig | None = None,
        cost_model: CostModel | None = None,
    ) -> None:
        self.world = world
        self.config = config or FleetConfig()
        self.cost_model = cost_model or CostModel()
        self._metres_per_tick = world.resolution / 2
        self.tick_duration = self._metres_per_tick / self.config.speed
        self._graph = _StaticGraph(world)
        self._cost_to_goal: dict[Coordinates, dict[GridIndex, float]] = {}

    def plan(self, missions: Sequence[Mission], order: Sequence[int] | None = None) -> FleetPlan:
        """Görevleri öncelik sırasıyla planlar. ``order[0]`` ilk planlanan görevin indisidir."""
        order = range(len(missions)) if order is None else order
        if sorted(order) != list(range(len(missions))):
            raise ValueError("sıra, her görevin indisini tam bir kez içermeli")
        table = ReservationTable(self.config.min_separation)
        plans: dict[int, UavPlan] = {}
        for index in order:
            plans[index] = self._plan_with_rules(missions[index], table)
            if plans[index].trajectory is not None:
                table.add(plans[index].trajectory)
        return FleetPlan(tuple(plans[i] for i in range(len(missions))))

    def plan_independently(self, missions: Sequence[Mission]) -> FleetPlan:
        """Her İHA'yı diğerlerinden habersiz planlar. Karşılaştırma içindir, çarpışabilirler."""
        return FleetPlan(tuple(self.plan([m]).plans[0] for m in missions))

    # --- Kural tabanlı karar katmanı ---------------------------------------

    def _plan_with_rules(self, mission: Mission, table: ReservationTable) -> UavPlan:
        """Rota aranır; bulunamazsa nedene uyan kural uygulanıp yeniden denenir.

        ==================  ======================================================
        Neden               Kural
        ==================  ======================================================
        Kalkış noktası dolu Nokta boşalana kadar yerde bekle.
        Rota yok            Diğerleri hedeflerine varana kadar yerde bekle. Zaten
                            beklendiyse hedef irtifasını değiştir.
        Hedef dolu          Beklemek işe yaramaz, hedef irtifasını değiştir.
        Engeller kapatıyor  Diğer İHA'larla ilgisi yok, geri dön.
        Seçenek kalmadı     Geri dön.
        ==================  ======================================================
        """
        start, goal = as_coordinates(mission.start), as_coordinates(mission.goal)
        step = self.config.min_separation
        altitude_changes = iter((step, -step, 2 * step, -2 * step))
        departure, altitude_change = 0, 0.0
        log: list[str] = []

        while True:
            target = (goal[0], goal[1], goal[2] + altitude_change)
            result = self._search(start, target, departure, table)
            if isinstance(result, Trajectory):
                decision = (
                    Decision.CHANGE_ALTITUDE
                    if altitude_change
                    else Decision.WAIT
                    if departure
                    else Decision.GO
                )
                return UavPlan(mission.name, decision, result, tuple(log))

            action = None
            if result is Failure.START_BUSY:
                free_from = table.first_safe_tick(start, departure)
                if free_from is not None:
                    departure = free_from
                    action = f"{departure * self.tick_duration:g}. saniyeye kadar yerde bekle"
            elif result is Failure.NO_ROUTE and departure < table.last_tick:
                departure = table.last_tick
                action = f"{departure * self.tick_duration:g}. saniyeye kadar yerde bekle"
            elif result is not Failure.UNREACHABLE or altitude_change:
                altitude_change = next(altitude_changes, None)
                if altitude_change is not None:
                    action = f"hedef irtifasını {altitude_change:+g} m değiştir"
            log.append(f"{result.value} -> {action or 'geri dön'}")
            if action is None:
                return UavPlan(mission.name, Decision.RETURN, log=tuple(log))

    # --- Zaman-uzay A* -----------------------------------------------------

    def _search(
        self, start: Coordinates, goal: Coordinates, departure: int, table: ReservationTable
    ) -> Trajectory | Failure:
        """Durumu (düğüm, tik) olan A*. Hamleler: 26 komşu ve yerinde bir tik beklemek."""
        if not self.world.is_free(goal):
            return Failure.GOAL_BLOCKED
        if table.is_parked_near(goal):
            return Failure.GOAL_BUSY
        cost_to_goal = self._costs_to(goal)
        start_moves = self._start_moves(start, goal, cost_to_goal)
        if not start_moves:
            return Failure.UNREACHABLE
        if not table.is_move_safe(start, start, departure, 1):
            return Failure.START_BUSY

        edge = self.cost_model.edge
        points = {_START: start, _GOAL: goal}
        goal_links = set(self._graph.links(goal))

        def point_of(node: GridIndex) -> Coordinates:
            return points[node] if node in points else self._graph.point(node)

        def heuristic(node: GridIndex) -> float:
            if node == _GOAL:
                return 0.0
            if node == _START:
                return min(edge(start, point_of(n)) + heuristic(n) for n in start_moves)
            return cost_to_goal[node]

        def moves(node: GridIndex):
            if node == _START:
                yield from start_moves
                return
            for other in self._graph.neighbours(node):
                if other in cost_to_goal and self._graph.is_edge_free(node, other):
                    yield other
            if node in goal_links:
                yield _GOAL

        # Son rezervasyondan sonra hava sahası değişmez. O andan sonraki bütün tikler tek
        # bir duruma indirilir; böylece durum sayısı sonlu kalır.
        def state_of(node: GridIndex, tick: int) -> tuple[GridIndex, int]:
            return node, min(tick, table.last_tick)

        first = state_of(_START, departure)
        best_cost = {first: 0.0}
        arrival = {first: departure}
        parent: dict = {}
        closed = set()
        h = heuristic(_START)
        queue = [(h, h, first)]

        while queue and len(closed) < self.config.max_expansions:
            _, _, state = heapq.heappop(queue)
            if state in closed:
                continue
            closed.add(state)
            node, tick = state[0], arrival[state]
            if node == _GOAL:
                return self._trajectory(state, parent, arrival, point_of)

            here = point_of(node)
            candidates = [(node, 1, self._metres_per_tick)]  # Yerinde beklemek.
            candidates += [
                (other, self._duration(here, point_of(other)), edge(here, point_of(other)))
                for other in moves(node)
            ]
            for other, duration, step_cost in candidates:
                next_state = state_of(other, tick + duration)
                new_cost = best_cost[state] + step_cost
                if next_state in closed or new_cost >= best_cost.get(next_state, math.inf):
                    continue
                if not table.is_move_safe(here, point_of(other), tick, duration):
                    continue
                if other == _GOAL and not table.is_free_forever(goal, tick + duration):
                    continue
                best_cost[next_state] = new_cost
                arrival[next_state] = tick + duration
                parent[next_state] = state
                h = heuristic(other)
                heapq.heappush(queue, (new_cost + h, h, next_state))
        return Failure.NO_ROUTE

    def _duration(self, a: Coordinates, b: Coordinates) -> int:
        """Düz uçuşun kaç tik sürdüğü. Yukarı yuvarlandığı için azami hız aşılmaz.

        Başlangıç veya hedef bir ızgara düğümüyle çakışıyorsa aradaki hamle 0 tik sürer.
        """
        return math.ceil(math.dist(a, b) / self._metres_per_tick - 1e-9)

    def _start_moves(
        self, start: Coordinates, goal: Coordinates, cost_to_goal: dict[GridIndex, float]
    ) -> list[GridIndex]:
        moves = [n for n in self._graph.links(start) if n in cost_to_goal]
        if math.dist(start, goal) <= self.world.resolution:
            if self.world.is_segment_free(start, goal):
                moves.append(_GOAL)
        return moves

    def _costs_to(self, goal: Coordinates) -> dict[GridIndex, float]:
        """Her düğümden hedefe, diğer İHA'lar yokmuş gibi en düşük maliyet.

        Hedeften geriye doğru Dijkstra'dır. Zaman-uzay A* bunu sezgisel olarak kullanır:
        diğer İHA'lar yolu ancak uzatabilir, bu yüzden gerçek maliyeti aşmaz.
        """
        if goal in self._cost_to_goal:
            return self._cost_to_goal[goal]
        graph, edge = self._graph, self.cost_model.edge
        best = {n: edge(graph.point(n), goal) for n in graph.links(goal)}
        queue = [(cost, node) for node, cost in best.items()]
        heapq.heapify(queue)
        closed: set[GridIndex] = set()
        while queue:
            cost, node = heapq.heappop(queue)
            if node in closed:
                continue
            closed.add(node)
            for other in graph.neighbours(node):
                if other in closed:
                    continue
                new_cost = cost + edge(graph.point(other), graph.point(node))
                if new_cost < best.get(other, math.inf) and graph.is_edge_free(other, node):
                    best[other] = new_cost
                    heapq.heappush(queue, (new_cost, other))
        self._cost_to_goal[goal] = best
        return best

    def _trajectory(self, state, parent: dict, arrival: dict, point_of) -> Trajectory:
        states = [state]
        while states[-1] in parent:
            states.append(parent[states[-1]])
        states.reverse()
        # 0 tik süren hamleler (çakışan noktalar) yörüngede tekrar oluşturmasın.
        states = [states[0]] + [b for a, b in pairwise(states) if arrival[a] != arrival[b]]
        return Trajectory(
            ticks=tuple(arrival[s] for s in states),
            points=np.array([point_of(s[0]) for s in states]),
            tick_duration=self.tick_duration,
        )
