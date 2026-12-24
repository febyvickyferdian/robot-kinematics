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
