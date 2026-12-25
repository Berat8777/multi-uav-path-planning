"""Yol yumuşatma: gereksiz noktaları at, kalan köşeleri çember yayıyla yuvarla.

Köşe, iki parçaya teğet bir yayla değiştirilir. Yayın yarıçapı doğrudan İHA'nın dönüş
yarıçapıdır; bu yüzden yolun uçulabilir olup olmadığı ayrıca kestirilmez, bilinir.

Yay köşenin iç tarafından geçer ve orada bir engel olabilir. Bu yüzden her yay
çarpışmaya karşı yeniden sınanır, çarpıyorsa yarıçapı küçültülür.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from numpy.typing import ArrayLike

from uav_planner.planning import CostModel
from uav_planner.world import FloatArray, World

_GRAVITY = 9.81  # m/s^2
_ARC_TOLERANCE = 0.1  # Yay ile onu temsil eden kirişler arasındaki en büyük fark (m).
_SHRINK_FACTOR = 0.8
_SMALLEST_RADIUS = 1.0  # Bundan küçük yay denenmez, köşe keskin bırakılır (m).


@dataclass(frozen=True)
class SmoothPath:
    """Yumuşatılmış yol. ``corner_radii`` her köşenin dönüş yarıçapıdır, 0 keskin köşedir."""

    path: FloatArray
    corner_radii: tuple[float, ...]

    @property
    def min_turn_radius(self) -> float:
        """Yoldaki en dar dönüşün yarıçapı (m). Dönüş yoksa sonsuzdur."""
        return min(self.corner_radii, default=math.inf)

    @property
    def max_climb_angle(self) -> float:
        """Yoldaki en dik tırmanışın yatayla açısı (derece)."""
        steps = np.diff(self.path, axis=0)
        angles = np.arctan2(steps[:, 2], np.hypot(steps[:, 0], steps[:, 1]))
        return math.degrees(max(0.0, float(angles.max())))


def coordinated_turn_radius(speed: float, bank_angle: float) -> float:
    """Sabit irtifada, ``bank_angle`` derece yatışla dönen uçağın yarıçapı: v^2 / (g tan(yatış))."""
    if not speed > 0 or not 0 < bank_angle < 90:
        raise ValueError("hız pozitif, yatış açısı 0 ile 90 derece arasında olmalı")
    return speed**2 / (_GRAVITY * math.tan(math.radians(bank_angle)))


def smooth_path(
    world: World, path: ArrayLike, radius: float, cost_model: CostModel | None = None
) -> SmoothPath:
    """Çarpışmasız bir yolu kısaltır ve köşelerini en fazla ``radius`` yarıçapla yuvarlar."""
    if not (math.isfinite(radius) and radius > 0):
        raise ValueError("dönüş yarıçapı pozitif olmalı")
    return round_corners(world, shortcut(world, path, cost_model), radius)


def shortcut(world: World, path: ArrayLike, cost_model: CostModel | None = None) -> FloatArray:
    """Yolun noktalarından, en ucuz çarpışmasız yolu veren alt kümeyi seçer.

    ``best[j]``, j. noktaya ulaşmanın en düşük maliyetidir. Her nokta, kendisinden
    önceki bütün noktalara düz çizgiyle bağlanmayı dener (dinamik programlama).
    """
    edge = (cost_model or CostModel()).edge
    points = np.asarray(path, dtype=float).tolist()
    best = [0.0]
    previous = [-1]
    for j in range(1, len(points)):
        # Komşu nokta her zaman geçerlidir: verilen yolun kendisi çarpışmasızdır.
        cost, source = best[j - 1] + edge(points[j - 1], points[j]), j - 1
        for i in range(j - 1):
            candidate = best[i] + edge(points[i], points[j])
            # Eşitlikte erken nokta seçilir, böylece aynı doğru üzerindeki noktalar atılır.
            better = candidate < cost - 1e-9 or (candidate < cost + 1e-9 and i < source)
            if better and world.is_segment_free(points[i], points[j]):
                cost, source = candidate, i
        best.append(cost)
        previous.append(source)

    kept = [len(points) - 1]
    while kept[-1] != 0:
        kept.append(previous[kept[-1]])
    return np.array([points[i] for i in kept[::-1]])


def round_corners(world: World, path: ArrayLike, radius: float) -> SmoothPath:
    """Her köşeyi, iki komşu parçaya teğet ve en fazla ``radius`` yarıçaplı yayla değiştirir."""
    points = _without_repeats(np.asarray(path, dtype=float))
    result = [points[0]]
    radii = []
    last = len(points) - 1
    for i in range(1, last):
        before, corner, after = points[i - 1], points[i], points[i + 1]
        turn = _turn_angle(before, corner, after)
        if turn < 1e-6:  # Düz devam: dönüş yok, nokta olduğu gibi kalır.
            result.append(corner)
            continue
        # İki köşe arasındaki parça paylaşılır; uçtaki parçanın tamamı kullanılabilir.
        room_before = math.dist(before, corner) * (1.0 if i == 1 else 0.5)
        room_after = math.dist(corner, after) * (1.0 if i == last - 1 else 0.5)
        fitting = min(room_before, room_after) / math.tan(turn / 2)

        arc, arc_radius = [corner], 0.0
        candidate = min(radius, fitting)
        while candidate >= _SMALLEST_RADIUS:
            trial = _arc(before, corner, after, turn, candidate)
            if all(world.is_segment_free(a, b) for a, b in pairwise(trial)):
                arc, arc_radius = trial, candidate
                break
            candidate *= _SHRINK_FACTOR
        result.extend(arc)
        radii.append(arc_radius)
    result.append(points[-1])
    return SmoothPath(_without_repeats(np.array(result)), tuple(radii))


def _without_repeats(points: FloatArray) -> FloatArray:
    """Üst üste gelen ardışık noktaları teke indirir. İlk ve son nokta her zaman kalır.

    Aynı parçayı paylaşan iki yay tam ortada birleşebilir. Yuvarlama hatası orada,
    yönü anlamsız ve sıfıra yakın uzunlukta bir parça bırakır.
    """
    differs_from_next = np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9
    keep = np.append(differs_from_next, True)
    keep[0] = True
    return points[keep]


def _turn_angle(before: FloatArray, corner: FloatArray, after: FloatArray) -> float:
    """Köşede yönün değiştiği açı (radyan). Düz devam 0, geri dönüş pi'dir."""
    u, v = corner - before, after - corner
    return math.atan2(float(np.linalg.norm(np.cross(u, v))), float(u @ v))


def _arc(
    before: FloatArray, corner: FloatArray, after: FloatArray, turn: float, radius: float
) -> list[FloatArray]:
    """İki parçaya teğet yayın üzerindeki noktalar, teğet noktaları dahil."""
    u = (corner - before) / np.linalg.norm(corner - before)
    v = (after - corner) / np.linalg.norm(after - corner)
    entry = corner - radius * math.tan(turn / 2) * u
    # Yayın düzleminde, u yönüne dik ve dönüşün iç tarafına bakan birim vektör.
    inward = (v - math.cos(turn) * u) / math.sin(turn)
    # Kirişin yaydan en büyük uzaklığı r*(1 - cos(adım/2)) kadardır.
    largest_step = 2 * math.acos(max(0.0, 1 - _ARC_TOLERANCE / radius))
    count = math.ceil(turn / largest_step)
    angles = np.linspace(0.0, turn, count + 1)
    return [
        entry + radius * (math.sin(angle) * u + (1 - math.cos(angle)) * inward) for angle in angles
    ]
