"""Yol kalitesi ölçüleri."""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import ArrayLike


def path_length(path: ArrayLike) -> float:
    """Yolun toplam uzunluğu (m)."""
    return float(np.linalg.norm(np.diff(np.asarray(path, dtype=float), axis=0), axis=1).sum())


def total_turn_angle(path: ArrayLike) -> float:
    """Yol boyunca yönün toplam ne kadar değiştiği (derece), 3 boyutta."""
    steps = np.diff(np.asarray(path, dtype=float), axis=0)
    steps = steps[np.linalg.norm(steps, axis=1) > 0]  # Üst üste gelen noktaların yönü yoktur.
    cross = np.linalg.norm(np.cross(steps[:-1], steps[1:]), axis=1)
    dot = (steps[:-1] * steps[1:]).sum(axis=1)
    return math.degrees(float(np.arctan2(cross, dot).sum()))
