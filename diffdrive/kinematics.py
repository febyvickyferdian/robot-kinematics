import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Menghitung kecepatan linear dan angular robot."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(
    x: float,
    y: float,
    theta: float,
    v: float,
    w: float,
    dt: float,
) -> tuple[float, float, float]:
    """Mengintegrasikan posisi robot berdasarkan kecepatan."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(
        math.sin(theta + w * dt),
        math.cos(theta + w * dt),
    )
    return x, y, theta
def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Menghitung kecepatan roda kiri dan kanan."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right

def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Membatasi kecepatan roda secara proporsional tanpa mengubah rasio."""
    peak = max(abs(v_left), abs(v_right))

    if peak <= v_max:
        return v_left, v_right

    k = v_max / peak
    return v_left * k, v_right * k

def odometry_from_ticks(
    ticks_l: int,
    ticks_r: int,
    ticks_per_rev: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Menghitung perpindahan linear dan angular dari tick encoder."""
    if ticks_per_rev <= 0:
        raise ValueError("ticks_per_rev harus lebih besar dari nol")
    if wheel_radius <= 0 or wheel_base <= 0:
        raise ValueError("wheel_radius dan wheel_base harus lebih besar dari nol")

    distance_l = (2.0 * math.pi * wheel_radius * ticks_l) / ticks_per_rev
    distance_r = (2.0 * math.pi * wheel_radius * ticks_r) / ticks_per_rev

    delta_s = (distance_l + distance_r) / 2.0
    delta_theta = (distance_r - distance_l) / wheel_base

    return delta_s, delta_theta
