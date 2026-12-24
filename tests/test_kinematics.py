import math

import pytest

from diffdrive.kinematics import (
    forward,
    integrate_pose,
    inverse,
    odometry_from_ticks,
    saturate,
)

L = 0.30


def test_maju_lurus():
    v, w = forward(0.5, 0.5, L)

    assert v == pytest.approx(0.5)
    assert w == pytest.approx(0.0)


def test_putar_di_tempat():
    v, w = forward(-0.15, 0.15, L)

    assert v == pytest.approx(0.0)
    assert w == pytest.approx(1.0)


def test_integrasi_seperempat_lingkaran():
    x, y, theta = 0.0, 0.0, 0.0

    for _ in range(1000):
        x, y, theta = integrate_pose(
            x, y, theta,
            0.0, math.pi / 2,
            0.001,
        )

    assert theta == pytest.approx(math.pi / 2)

def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)

    assert v == pytest.approx(0.4)
    assert w == pytest.approx(0.8)

def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)

    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)
def test_odometry_kedua_roda_bergerak_lurus():
    delta_s, delta_theta = odometry_from_ticks(
        100, 100, 500, 0.05, L
    )

    assert delta_s == pytest.approx(0.062831853)
    assert delta_theta == pytest.approx(0.0)


def test_odometry_kedua_roda_berbeda():
    delta_s, delta_theta = odometry_from_ticks(
        100, 200, 500, 0.05, L
    )

    assert delta_s == pytest.approx(0.09424778)
    assert delta_theta == pytest.approx(0.20943951)
