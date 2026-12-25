"""Planlayıcı testlerinin ortak parçaları."""

from itertools import pairwise

import numpy as np
import pytest

from uav_planner.planning import CostModel, Status
from uav_planner.world import World


def make_world(*obstacles, resolution=10, **kwargs):
    """100 x 100 x 50 metrelik küçük dünya."""
    return World(
        size=(100, 100), altitude=(0, 50), resolution=resolution, obstacles=obstacles, **kwargs
    )


def assert_valid(world, start, goal, result, cost_model=None):
    """Yol istenen uçlarda başlar ve biter, çarpışmasızdır, maliyeti doğru bildirilmiştir."""
    cost_model = cost_model or CostModel()
    assert result.status is Status.SUCCESS
    np.testing.assert_allclose(result.path[0], start)
    np.testing.assert_allclose(result.path[-1], goal)
    assert all(world.is_segment_free(a, b) for a, b in pairwise(result.path))
    assert result.cost == pytest.approx(cost_model.path(result.path))
    assert result.cost >= cost_model.edge(start, goal) - 1e-9
