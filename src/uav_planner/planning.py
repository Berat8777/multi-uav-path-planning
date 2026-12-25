"""Bütün planlayıcıların paylaştığı maliyet modeli ve sonuç tipi."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
from itertools import pairwise

import numpy as np
from numpy.typing import ArrayLike

from uav_planner.world import FloatArray

Coordinates = tuple[float, float, float]


def as_coordinates(point: ArrayLike) -> Coordinates:
    """Noktayı üç Python sayısına çevirir; tekil hesaplarda NumPy dizisinden hızlıdır."""
    x, y, z = np.asarray(point, dtype=float).tolist()
    return x, y, z


@dataclass(frozen=True)
class CostModel:
    """Uçuş maliyeti: gidilen yol ve tırmanma cezası.

    ``climb_weight = 1`` iken tırmanılan her metre, yolun kendisine ek olarak bir
    metre düz uçuş kadar maliyet getirir. Alçalma ek maliyet getirmez, geri de
    kazandırmaz. Ağırlık bir uçağın enerji ölçümünden değil, seçimden gelir.
    """

    climb_weight: float = 1.0

    def __post_init__(self) -> None:
        if not (math.isfinite(self.climb_weight) and self.climb_weight >= 0):
            raise ValueError("tırmanma ağırlığı negatif olamaz")

    def edge(self, a: Sequence[float], b: Sequence[float]) -> float:
        """``a`` noktasından ``b`` noktasına düz uçuşun maliyeti. Yöne bağlıdır."""
        return math.dist(a, b) + self.climb_weight * max(0.0, b[2] - a[2])

    def path(self, points: Sequence[Sequence[float]] | FloatArray) -> float:
        """Ardışık noktalardan oluşan yolun toplam maliyeti."""
        return sum(self.edge(a, b) for a, b in pairwise(points))


class Status(Enum):
    """Planlamanın nasıl bittiği."""

    SUCCESS = "yol bulundu"
    START_BLOCKED = "başlangıç serbest değil"
    GOAL_BLOCKED = "hedef serbest değil"
    NO_PATH = "yol bulunamadı"


@dataclass(frozen=True)
class PlanResult:
    """Planlayıcı çıktısı. ``path``, başlangıç ve hedef dahil (n, 3) dizidir."""

    status: Status
    path: FloatArray | None = None
    cost: float = math.inf
    explored: int = 0

    @property
    def success(self) -> bool:
        return self.status is Status.SUCCESS
