import math

import pytest

from uav_planner.metrics import path_length, total_turn_angle


def test_path_length():
    assert path_length([(0, 0, 0), (3, 4, 0), (3, 4, 12)]) == pytest.approx(5 + 12)


@pytest.mark.parametrize(
    ("path", "expected"),
    [
        ([(0, 0, 0), (1, 0, 0), (5, 0, 0)], 0),
        ([(0, 0, 0), (1, 0, 0), (1, 1, 0)], 90),
        ([(0, 0, 0), (1, 0, 0), (1, 0, 1)], 90),  # dikey dönüş de sayılır
        ([(0, 0, 0), (1, 0, 0), (0, 0, 0)], 180),
        # Bir sağa bir sola dönüş birbirini götürmez, toplanır.
        ([(0, 0, 0), (1, 0, 0), (2, 1, 0), (3, 1, 0)], 90),
        ([(0, 0, 0), (1, 0, 0), (1, 0, 0), (1, 1, 0)], 90),  # tekrar eden nokta
        ([(0, 0, 0), (1, 0, 0)], 0),
    ],
)
def test_total_turn_angle(path, expected):
    assert total_turn_angle(path) == pytest.approx(expected)


def test_turn_angle_of_a_sampled_circle():
    circle = [(math.cos(t / 100), math.sin(t / 100), 0) for t in range(315)]
    assert total_turn_angle(circle) == pytest.approx(math.degrees(3.13))
