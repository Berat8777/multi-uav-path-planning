"""3 boyutlu dünya modeli: harita sınırları, engeller, arazi ve çarpışma kontrolü.

Bütün planlayıcılar çarpışmayı yalnızca :meth:`World.is_free` ve
:meth:`World.is_segment_free` ile sorar. Böylece A* ve RRT* tam olarak aynı
geometriye karşı yarışır.

Kabuller
--------
* Birim metredir. ``x`` doğu, ``y`` kuzey, ``z`` irtifadır. ``z`` yerden değil,
  haritanın ortak sıfır düzleminden ölçülür.
* Doğru parçası kontrolü örnekleme yapmaz, kesişimi analitik olarak çözer. Bu
  yüzden ince bir engelin iki örnek noktası arasında gözden kaçması mümkün değildir.
* Şişirilmiş engelin yüzeyi engele dahildir: tam sınırdaki nokta dolu sayılır.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

FloatArray = NDArray[np.float64]
GridIndex = tuple[int, int, int]


@dataclass(frozen=True)
class Box:
    """Eksenlere paralel kutu. Binaları temsil eder."""

    lower: tuple[float, float, float]
    upper: tuple[float, float, float]
    name: str = "bina"

    def __post_init__(self) -> None:
        if len(self.lower) != 3 or len(self.upper) != 3:
            raise ValueError(f"{self.name}: kutunun köşeleri 3 boyutlu olmalı")
        if not all(lo < hi for lo, hi in zip(self.lower, self.upper, strict=True)):
            raise ValueError(
                f"{self.name}: kutunun alt köşesi her eksende üst köşeden küçük olmalı"
            )


@dataclass(frozen=True)
class Cylinder:
    """Dik silindir. Uçuşa yasak bölgeleri temsil eder.

    ``z_max`` verilmezse bölge yukarı doğru sınırsızdır, yani üstünden geçilemez.
    """

    center: tuple[float, float]
    radius: float
    z_min: float = 0.0
    z_max: float = math.inf
    name: str = "yasak bölge"

    def __post_init__(self) -> None:
        if len(self.center) != 2:
            raise ValueError(f"{self.name}: silindirin merkezi (x, y) olmalı")
        if not all(math.isfinite(c) for c in self.center):
            raise ValueError(f"{self.name}: silindirin merkezi sonlu olmalı")
        if not (math.isfinite(self.radius) and self.radius > 0):
            raise ValueError(f"{self.name}: yarıçap pozitif olmalı")
        if not self.z_min < self.z_max:
            raise ValueError(f"{self.name}: z_min, z_max değerinden küçük olmalı")


Obstacle = Box | Cylinder


@dataclass(frozen=True)
class Hill:
    """Gauss biçimli tepe. ``sigma`` tepenin yatay yayılımıdır."""

    center: tuple[float, float]
    height: float
    sigma: float

    def __post_init__(self) -> None:
        if len(self.center) != 2:
            raise ValueError("tepenin merkezi (x, y) olmalı")
        if not (self.height > 0 and self.sigma > 0):
            raise ValueError("tepenin yüksekliği ve sigma değeri pozitif olmalı")


class Terrain:
    """Düzgün aralıklı yükseklik haritası.

    ``heights[i, j]``, ``(i * cell_size, j * cell_size)`` noktasındaki yüksekliktir.
    Aradaki yükseklikler çift doğrusal (bilinear) enterpolasyonla bulunur.
    """

    def __init__(self, heights: ArrayLike, cell_size: float) -> None:
        self.heights: FloatArray = np.array(heights, dtype=float)
        self.cell_size = float(cell_size)
        if self.heights.ndim != 2 or min(self.heights.shape) < 2:
            raise ValueError("yükseklik haritası en az 2x2 olmalı")
        if not np.isfinite(self.heights).all():
            raise ValueError("yükseklik haritasında sonlu olmayan değer var")
        if not (math.isfinite(self.cell_size) and self.cell_size > 0):
            raise ValueError("arazi hücre boyutu pozitif olmalı")
        self.heights.setflags(write=False)

    @classmethod
    def from_hills(
        cls,
        size: tuple[float, float],
        cell_size: float,
        hills: Sequence[Hill],
        base: float = 0.0,
    ) -> Terrain:
        """Tepelerin toplamından, ``size`` alanını kaplayan bir yükseklik haritası üretir."""
        if not (math.isfinite(cell_size) and cell_size > 0):
            raise ValueError("arazi hücre boyutu pozitif olmalı")
        x = np.arange(math.ceil(size[0] / cell_size) + 1) * cell_size
        y = np.arange(math.ceil(size[1] / cell_size) + 1) * cell_size
        grid_x, grid_y = np.meshgrid(x, y, indexing="ij")
        heights = np.full(grid_x.shape, float(base))
        for hill in hills:
            distance_sq = (grid_x - hill.center[0]) ** 2 + (grid_y - hill.center[1]) ** 2
            heights += hill.height * np.exp(-distance_sq / (2.0 * hill.sigma**2))
        return cls(heights, cell_size)

    @property
    def extent(self) -> tuple[float, float]:
        """Yükseklik haritasının kapladığı alan (m)."""
        nx, ny = self.heights.shape
        return (nx - 1) * self.cell_size, (ny - 1) * self.cell_size

    def height_at(self, x: ArrayLike, y: ArrayLike) -> FloatArray:
        """Verilen konumlardaki arazi yüksekliği."""
        u = np.asarray(x, dtype=float) / self.cell_size
        v = np.asarray(y, dtype=float) / self.cell_size
        i = np.clip(np.floor(u).astype(int), 0, self.heights.shape[0] - 2)
        j = np.clip(np.floor(v).astype(int), 0, self.heights.shape[1] - 2)
        fu, fv = u - i, v - j
        h = self.heights
        return (
            h[i, j] * (1 - fu) * (1 - fv)
            + h[i + 1, j] * fu * (1 - fv)
            + h[i, j + 1] * (1 - fu) * fv
            + h[i + 1, j + 1] * fu * fv
        )

    def highest_between(self, low: FloatArray, high: FloatArray) -> float:
        """``low``-``high`` dikdörtgenindeki arazi yüksekliği için bir üst sınır.

        Çift doğrusal yüzey, hücresinin köşe yüksekliklerini aşamaz. Bu yüzden
        dikdörtgenin değdiği hücrelerin köşelerine bakmak yeterlidir.
        """
        cell, (nx, ny) = self.cell_size, self.heights.shape
        i = min(int(low[0] / cell), nx - 2)
        j = min(int(low[1] / cell), ny - 2)
        cells = self.heights[i : int(high[0] / cell) + 2, j : int(high[1] / cell) + 2]
        return float(cells.max())

    def min_clearance(self, a: FloatArray, b: FloatArray) -> float:
        """``a``-``b`` doğru parçasının araziden en küçük dikey yüksekliği.

        Parça, arazi hücrelerinin sınırlarından bölünür. Tek bir hücrenin içinde
        çift doğrusal yüzey, doğru boyunca ikinci dereceden bir polinomdur. Üç
        noktası bilinen parabolün en küçük değeri de kesin olarak hesaplanabilir.
        """
        breaks = [np.array([0.0, 1.0])]
        for axis in (0, 1):
            start, end = a[axis] / self.cell_size, b[axis] / self.cell_size
            if start != end:
                low, high = min(start, end), max(start, end)
                lines = np.arange(math.ceil(low), math.floor(high) + 1)
                breaks.append((lines - start) / (end - start))
        t = np.unique(np.clip(np.concatenate(breaks), 0.0, 1.0))

        def clearance(params: FloatArray) -> FloatArray:
            points = a + params[:, None] * (b - a)
            return points[:, 2] - self.height_at(points[:, 0], points[:, 1])

        at_breaks = clearance(t)
        first, last = at_breaks[:-1], at_breaks[1:]
        middle = clearance((t[:-1] + t[1:]) / 2)

        # Her aralıkta f(s) = first + linear*s + quadratic*s^2, s in [0, 1].
        quadratic = 2.0 * (first - 2.0 * middle + last)
        linear = 4.0 * middle - 3.0 * first - last
        lowest = float(at_breaks.min())
        has_vertex = (quadratic > 0) & (linear < 0) & (-linear < 2.0 * quadratic)
        if has_vertex.any():
            q, p = quadratic[has_vertex], linear[has_vertex]
            lowest = min(lowest, float((first[has_vertex] - p**2 / (4.0 * q)).min()))
        return lowest


class World:
    """Uçuş hacmi, engeller ve arazi.

    Güvenlik payı engellere kurulum sırasında bir kez uygulanır: kutular her yönde,
    silindirler yarıçapta ve yükseklikte ``safety_margin`` kadar büyütülür. Kutunun
    köşelerinde bu, gereğinden biraz fazla yer kapatır ama hiçbir zaman az kapatmaz.
    Araziye uygulanan pay dikeydir (yerden en az yükseklik).

    ``resolution`` yalnızca ızgara tabanlı planlayıcı içindir. Çarpışma kontrolü
    ızgaradan bağımsız, sürekli uzayda yapılır.
    """

    def __init__(
        self,
        size: tuple[float, float],
        altitude: tuple[float, float],
        resolution: float,
        safety_margin: float = 0.0,
        obstacles: Sequence[Obstacle] = (),
        terrain: Terrain | None = None,
    ) -> None:
        if len(size) != 2 or not all(math.isfinite(s) and s > 0 for s in size):
            raise ValueError("harita boyutu iki pozitif sayı olmalı")
        if (
            len(altitude) != 2
            or not all(math.isfinite(z) for z in altitude)
            or not altitude[0] < altitude[1]
        ):
            raise ValueError("en düşük irtifa en yüksek irtifadan küçük olmalı")
        if not (math.isfinite(resolution) and resolution > 0):
            raise ValueError("ızgara çözünürlüğü pozitif olmalı")
        if not (math.isfinite(safety_margin) and safety_margin >= 0):
            raise ValueError("güvenlik payı negatif olamaz")
        if terrain is not None and any(
            covered < needed * (1 - 1e-9)
            for covered, needed in zip(terrain.extent, size, strict=True)
        ):
            raise ValueError("yükseklik haritası bütün haritayı kaplamıyor")

        self.lower: FloatArray = np.array([0.0, 0.0, altitude[0]])
        self.upper: FloatArray = np.array([size[0], size[1], altitude[1]], dtype=float)
        self.resolution = float(resolution)
        self.safety_margin = float(safety_margin)
        self.obstacles = tuple(obstacles)
        self.terrain = terrain

        # Engeller, hepsi tek seferde sınanabilsin diye dizilere açılır.
        boxes = [o for o in self.obstacles if isinstance(o, Box)]
        cylinders = [o for o in self.obstacles if isinstance(o, Cylinder)]
        margin = self.safety_margin
        self._box_lower = np.array([o.lower for o in boxes], dtype=float).reshape(-1, 3) - margin
        self._box_upper = np.array([o.upper for o in boxes], dtype=float).reshape(-1, 3) + margin
        self._cyl_center = np.array([o.center for o in cylinders], dtype=float).reshape(-1, 2)
        self._cyl_radius_sq = np.array([o.radius + margin for o in cylinders], dtype=float) ** 2
        self._cyl_z_min = np.array([o.z_min for o in cylinders], dtype=float) - margin
        self._cyl_z_max = np.array([o.z_max for o in cylinders], dtype=float) + margin

        # Her şişirilmiş engeli çevreleyen kutu, uzaktaki engelleri ucuza elemek için.
        cyl_radius = np.sqrt(self._cyl_radius_sq)[:, None]
        cyl_lower = np.column_stack([self._cyl_center - cyl_radius, self._cyl_z_min])
        cyl_upper = np.column_stack([self._cyl_center + cyl_radius, self._cyl_z_max])
        self._bounds_lower = np.vstack([self._box_lower, cyl_lower])
        self._bounds_upper = np.vstack([self._box_upper, cyl_upper])

    # --- Çarpışma kontrolü -------------------------------------------------

    def in_bounds(self, point: ArrayLike) -> bool:
        """Nokta uçuş hacminin içinde mi? Sınırın kendisi içeridir."""
        p = _as_point(point)
        return bool(((p >= self.lower) & (p <= self.upper)).all())

    def is_free(self, point: ArrayLike) -> bool:
        """Nokta harita içinde, engellerden ve araziden güvenli uzaklıkta mı?"""
        p = _as_point(point)
        if not self.in_bounds(p):
            return False
        if ((p >= self._box_lower) & (p <= self._box_upper)).all(axis=1).any():
            return False
        offset = p[:2] - self._cyl_center
        in_circle = (offset**2).sum(axis=1) <= self._cyl_radius_sq
        if (in_circle & (p[2] >= self._cyl_z_min) & (p[2] <= self._cyl_z_max)).any():
            return False
        if self.terrain is None:
            return True
        return bool(p[2] - self.terrain.height_at(p[0], p[1]) > self.safety_margin)

    def is_segment_free(self, a: ArrayLike, b: ArrayLike) -> bool:
        """``a`` ile ``b`` arasındaki doğru parçasının tamamı serbest mi?

        Parça ``p(t) = a + t*(b - a)``, ``0 <= t <= 1`` olarak yazılır. Her engel
        için parçanın engelin içinde kaldığı ``t`` aralığı bulunur. Bu aralık
        ``[0, 1]`` ile kesişiyorsa çarpışma vardır.

        Kesin hesap pahalıdır. Önce parçayı çevreleyen kutunun, bir engeli çevreleyen
        kutuya değip değmediğine bakılır. Değmiyorsa çarpışma da olamaz.
        """
        a, b = _as_point(a), _as_point(b)
        # Uçuş hacmi dışbükeydir: iki uç içerideyse aradaki her nokta da içeridedir.
        if not (self.in_bounds(a) and self.in_bounds(b)):
            return False
        low, high = np.minimum(a, b), np.maximum(a, b)
        if ((high >= self._bounds_lower) & (low <= self._bounds_upper)).all(axis=1).any():
            direction = b - a
            if self._hits_box(a, direction) or self._hits_cylinder(a, direction):
                return False
        if self.terrain is None:
            return True
        if low[2] - self.terrain.highest_between(low, high) > self.safety_margin:
            return True
        return self.terrain.min_clearance(a, b) > self.safety_margin

    def _hits_box(self, a: FloatArray, direction: FloatArray) -> bool:
        enter, leave = _slab_interval(a, direction, self._box_lower, self._box_upper)
        return _any_overlap(enter.max(axis=1), leave.min(axis=1))

    def _hits_cylinder(self, a: FloatArray, direction: FloatArray) -> bool:
        # Yatay düzlemde |offset + t*d|^2 <= r^2 eşitsizliği: A*t^2 + 2*B*t + C <= 0.
        offset = a[:2] - self._cyl_center
        qa = float(direction[0] ** 2 + direction[1] ** 2)
        qc = (offset**2).sum(axis=1) - self._cyl_radius_sq
        if qa == 0.0:  # Dikey hareket: yatay konum hiç değişmez.
            enter = np.where(qc <= 0, -np.inf, np.inf)
            leave = -enter
        else:
            qb = offset @ direction[:2]
            discriminant = qb**2 - qa * qc
            root = np.sqrt(np.maximum(discriminant, 0.0))
            enter = np.where(discriminant >= 0, (-qb - root) / qa, np.inf)
            leave = np.where(discriminant >= 0, (-qb + root) / qa, -np.inf)
        z_enter, z_leave = _slab_interval(a[2], direction[2], self._cyl_z_min, self._cyl_z_max)
        return _any_overlap(np.maximum(enter, z_enter), np.minimum(leave, z_leave))

    # --- Izgara ------------------------------------------------------------

    @property
    def grid_shape(self) -> GridIndex:
        """Her eksendeki ızgara düğümü sayısı."""
        # Küçük pay, 0.3 / 0.1 = 2.9999... gibi yuvarlama hatalarını giderir.
        steps = np.floor((self.upper - self.lower) / self.resolution + 1e-9).astype(int)
        return int(steps[0]) + 1, int(steps[1]) + 1, int(steps[2]) + 1

    def index_to_point(self, index: GridIndex) -> FloatArray:
        """Izgara düğümünün metre cinsinden konumu."""
        point = self.lower + np.asarray(index, dtype=float) * self.resolution
        return np.minimum(point, self.upper)

    def point_to_index(self, point: ArrayLike) -> GridIndex:
        """Noktaya en yakın ızgara düğümü."""
        p = _as_point(point)
        if not self.in_bounds(p):
            raise ValueError(f"nokta harita dışında: {p.tolist()}")
        nearest = np.rint((p - self.lower) / self.resolution).astype(int)
        i, j, k = np.minimum(nearest, np.array(self.grid_shape) - 1)
        return int(i), int(j), int(k)

    def surrounding_nodes(self, point: ArrayLike) -> list[GridIndex]:
        """Noktanın içinde bulunduğu ızgara hücresinin (harita içindeki) köşeleri."""
        base = np.floor((_as_point(point) - self.lower) / self.resolution).astype(int).tolist()
        corners = itertools.product(*((b, b + 1) for b in base))
        shape = self.grid_shape
        return [c for c in corners if all(i < n for i, n in zip(c, shape, strict=True))]


def _as_point(value: ArrayLike) -> FloatArray:
    point = np.asarray(value, dtype=float)
    if point.shape != (3,):
        raise ValueError(f"nokta (x, y, z) biçiminde olmalı, gelen boyut: {point.shape}")
    return point


def _slab_interval(
    start: ArrayLike, direction: ArrayLike, lower: FloatArray, upper: FloatArray
) -> tuple[FloatArray, FloatArray]:
    """``lower <= start + t*direction <= upper`` koşulunu sağlayan ``t`` aralığı.

    Koşul hiç sağlanmıyorsa boş aralık (``+inf``, ``-inf``) döner.
    """
    start, direction = np.asarray(start), np.asarray(direction)
    moving = direction != 0
    safe = np.where(moving, direction, 1.0)
    t1, t2 = (lower - start) / safe, (upper - start) / safe
    inside = (start >= lower) & (start <= upper)
    enter = np.where(moving, np.minimum(t1, t2), np.where(inside, -np.inf, np.inf))
    leave = np.where(moving, np.maximum(t1, t2), np.where(inside, np.inf, -np.inf))
    return enter, leave


def _any_overlap(enter: FloatArray, leave: FloatArray) -> bool:
    """Aralıklardan en az biri ``[0, 1]`` ile kesişiyor mu?"""
    return bool((np.maximum(enter, 0.0) <= np.minimum(leave, 1.0)).any())
